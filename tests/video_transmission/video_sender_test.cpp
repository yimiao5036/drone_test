/**
 * @file video_sender_test.cpp
 * @brief 图传发送器（VideoSender）单元测试
 *
 * 通过注入 Mock 编码后端（backend_factory）验证不依赖真实 RTSP 目标的
 * 线程/发布/计数逻辑：
 * - 生命周期：Start/Stop 幂等
 * - 发送：注入有效帧 → 后端收到并计数 SentFrameCount
 * - 后端失败丢帧：EncodeFrame 返回 false → 计入 DroppedFrameCount
 * - 停机和重启
 *
 * 真实编码 + RTSP 推流链路（rkmpp 硬编/软件编码）依赖 FFmpeg 编码器与
 * 推流目标，留待香橙派实机 / RTSP 接收端联调验证。
 */
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <thread>

#include <gtest/gtest.h>

#include "video/video_frame_pool.h"
#include "video_transmission/video_sender.h"

namespace drone::video_transmission {
namespace {

using testing::Test;

/// Mock 编码后端：记录调用，可配置失败语义。
class MockBackend final : public IVideoEncoderBackend {
public:
    bool start_result = true;
    bool encode_result = true;
    std::uint64_t start_count = 0;
    std::uint64_t encode_count = 0;
    std::uint64_t stop_count = 0;
    std::uint64_t error_override = 0;

    bool Start() override {
        ++start_count;
        return start_result;
    }
    void Stop() override { ++stop_count; }
    bool IsRunning() const override { return start_count > 0 && stop_count == 0; }
    bool EncodeFrame(const video::FrameHandle&) override {
        ++encode_count;
        return encode_result;
    }
    std::uint64_t SentFrameCount() const override { return encode_count; }
    std::uint64_t ErrorCount() const override { return start_result ? error_override : 1; }
    common::LatencySummary FramePrepareLatency() const override { return {}; }
    common::LatencySummary PacketWriteLatency() const override { return {}; }
};

/// 轮询等待条件满足（带超时）。
bool WaitFor(const std::function<bool()>& condition, int timeout_ms = 3000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (condition()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return condition();
}

class VideoSenderTest : public Test {
protected:
    void SetUp() override {
        frame_tmpl.width = 64;
        frame_tmpl.height = 64;
        frame_tmpl.hor_stride = 64;
        frame_tmpl.ver_stride = 64;
        frame_tmpl.format = video::PixelFormat::kYuv420SpNv12;
        pool_ = std::make_shared<video::VideoFramePool>(4, frame_tmpl);
    }

    /// 构建 VideoSender，注入 Mock 后端；返回裸指针供测试读取。
    /// Mock 所有权在 Start() 时转移给 VideoSender（由 sender 销毁）。
    std::unique_ptr<VideoSender> MakeSender(MockBackend** mock_out,
                                            std::size_t input_queue = 2,
                                            std::function<std::thread(
                                                std::function<void()>)>
                                                thread_launcher = {}) {
        VideoSenderConfig config;
        config.encode.url = "rtsp://127.0.0.1:8554/drone_out";
        config.encode.width = 64;
        config.encode.height = 64;
        config.encode.fps = 25;
        config.input_queue = input_queue;
        config.thread_launcher = std::move(thread_launcher);

        auto mock = std::make_unique<MockBackend>();
        MockBackend* raw = mock.get();
        if (mock_out) {
            *mock_out = raw;
        }
        // 工厂返回所有权；Start 时 VideoSender 接手并最终销毁 mock。
        // 测试通过 raw 裸指针只读状态，不参与所有权。
        config.backend_factory = [raw]() -> std::unique_ptr<IVideoEncoderBackend> {
            return std::unique_ptr<IVideoEncoderBackend>(raw);
        };
        (void)mock.release();  // 所有权交给 lambda：Start 时由 VideoSender 管理

        auto sender = std::make_unique<VideoSender>(std::move(config));
        sender->SetInput(frame_topic_);
        return sender;
    }

    /// 发布一帧有效 NV12 帧。
    void PublishFrame() {
        auto handle = pool_->Acquire();
        ASSERT_TRUE(handle.Valid());
        std::memset(handle.Data(), 128, pool_->SlotSize());
        (void)frame_topic_.Emplace(std::move(handle));
    }

    void TearDown() override {
        // Mock 所有权由 Start 后 VideoSender 管理；局部 sender 出作用域即析构
    }

    std::shared_ptr<video::VideoFramePool> pool_;
    common::Topic<video::FrameHandle> frame_topic_;
    video::VideoFrameInfo frame_tmpl;
};

TEST_F(VideoSenderTest, StartStopLifecycle) {
    MockBackend* mock = nullptr;
    auto sender = MakeSender(&mock);
    EXPECT_FALSE(sender->IsRunning());
    EXPECT_TRUE(sender->Start());
    EXPECT_TRUE(sender->IsRunning());
    EXPECT_TRUE(sender->Start());  // 幂等
    sender->Stop();
    EXPECT_FALSE(sender->IsRunning());
    sender->Stop();
}

TEST_F(VideoSenderTest, SendsFramesToBackend) {
    MockBackend* mock = nullptr;
    auto sender = MakeSender(&mock);
    ASSERT_TRUE(sender->Start());

    PublishFrame();
    // 后端 EncodeFrame 返回后发送器还要累计时延、再 ++sent_count。只等
    // encode_count 会与下面的计数断言竞态（2026-11-12 全量跑偶发失败一次），
    // 这里把 sent_count 一并作为条件（它是最后一步，能覆盖时延统计）。
    EXPECT_TRUE(WaitFor([&] {
        return mock->encode_count == 1 && sender->SentFrameCount() == 1u;
    }));
    EXPECT_EQ(sender->SentFrameCount(), 1u);
    EXPECT_EQ(sender->EncodeAndPushLatency().total_count, 1u);
    EXPECT_EQ(sender->DroppedFrameCount(), 0u);

    sender->Stop();
}

TEST_F(VideoSenderTest, BackendFailureDropsFrameNoBackpressure) {
    MockBackend* mock = nullptr;
    auto sender = MakeSender(&mock);
    mock->encode_result = false;
    ASSERT_TRUE(sender->Start());

    PublishFrame();
    EXPECT_TRUE(WaitFor([&] { return sender->DroppedFrameCount() == 1; }));
    EXPECT_EQ(mock->encode_count, 1u);
    EXPECT_EQ(sender->SentFrameCount(), 0u);
    // 链路不中断：后端一直报失败会持续丢帧计数而非崩溃
    PublishFrame();
    EXPECT_TRUE(WaitFor([&] { return sender->DroppedFrameCount() == 2; }));
    sender->Stop();
}

TEST_F(VideoSenderTest, StopStopsSending) {
    MockBackend* mock = nullptr;
    auto sender = MakeSender(&mock);
    ASSERT_TRUE(sender->Start());

    PublishFrame();
    EXPECT_TRUE(WaitFor([mock] { return mock->encode_count == 1; }));

    sender->Stop();
    PublishFrame();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    EXPECT_EQ(mock->encode_count, 1u);
    EXPECT_FALSE(sender->IsRunning());
}

TEST_F(VideoSenderTest, RestartAfterStop) {
    MockBackend* mock = nullptr;
    auto sender = MakeSender(&mock);
    ASSERT_TRUE(sender->Start());
    sender->Stop();

    EXPECT_TRUE(sender->Start());
    EXPECT_TRUE(sender->IsRunning());
    PublishFrame();
    EXPECT_TRUE(WaitFor([mock] { return mock->encode_count == 1; }));
    sender->Stop();
}

TEST_F(VideoSenderTest, StartFailsWhenBackendFails) {
    MockBackend* mock = nullptr;
    auto sender = MakeSender(&mock);
    mock->start_result = false;
    EXPECT_FALSE(sender->Start());
    EXPECT_GT(sender->ErrorCount(), 0u);
    EXPECT_FALSE(sender->IsRunning());
}

TEST_F(VideoSenderTest, StartRollsBackBackendWhenThreadCreationThrows) {
    MockBackend* mock = nullptr;
    bool throw_on_launch = true;
    auto sender = MakeSender(
        &mock, 2,
        [&throw_on_launch](std::function<void()> body) -> std::thread {
            if (throw_on_launch) {
                throw std::runtime_error("模拟消费线程创建失败");
            }
            return std::thread(std::move(body));
        });
    ASSERT_NE(mock, nullptr);

    // backend->Start() 成功后线程创建抛异常：Start 必须返回 false 并回滚后端。
    EXPECT_FALSE(sender->Start());
    EXPECT_FALSE(sender->IsRunning());
    EXPECT_EQ(mock->start_count, 1u);
    EXPECT_EQ(mock->stop_count, 1u) << "线程创建失败必须停止已启动的后端";
    EXPECT_GT(sender->ErrorCount(), 0u);

    // 幂等：线程未创建的 Stop 与析构不得重复停止后端或残留运行状态。
    sender->Stop();
    EXPECT_FALSE(sender->IsRunning());
    EXPECT_EQ(mock->stop_count, 1u);

    // 线程创建恢复后同一实例可成功重启：复用后端、重新订阅输入并正常发送。
    throw_on_launch = false;
    ASSERT_TRUE(sender->Start());
    EXPECT_TRUE(sender->IsRunning());
    EXPECT_EQ(mock->start_count, 2u);
    PublishFrame();
    EXPECT_TRUE(WaitFor([&] {
        return mock->encode_count == 1u && sender->SentFrameCount() == 1u;
    }));
    EXPECT_EQ(sender->DroppedFrameCount(), 0u);

    sender->Stop();
    EXPECT_FALSE(sender->IsRunning());
    EXPECT_EQ(mock->stop_count, 2u);
}

// collect_detailed_latency=false：中间阶段（输入队列/编码推送）不统计，
// 只留 ingress→RTSP 端到端链（探针首尾模式）。
TEST_F(VideoSenderTest, DetailedLatencyDisabledCollectsOnlyIngress) {
    VideoSenderConfig config;
    config.encode.url = "rtsp://127.0.0.1:8554/drone_out";
    config.encode.width = 64;
    config.encode.height = 64;
    config.encode.fps = 25;
    config.collect_detailed_latency = false;
    config.backend_factory = [] { return std::make_unique<MockBackend>(); };
    auto sender = std::make_unique<VideoSender>(std::move(config));
    sender->SetInput(frame_topic_);

    ASSERT_TRUE(sender->Start());
    auto handle = pool_->Acquire();
    ASSERT_TRUE(handle.Valid());
    std::memset(handle.Data(), 0, pool_->SlotSize());
    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    handle.SetTiming(now_ms, now_ms);
    (void)frame_topic_.Emplace(std::move(handle));

    ASSERT_TRUE(WaitFor([&] { return sender->SentFrameCount() == 1; }));
    sender->Stop();

    EXPECT_EQ(sender->InputQueueLatency().total_count, 0u);
    EXPECT_EQ(sender->EncodeAndPushLatency().total_count, 0u);
    EXPECT_EQ(sender->IngressToRtspLatency().total_count, 1u);
}

}  // namespace
}  // namespace drone::video_transmission
