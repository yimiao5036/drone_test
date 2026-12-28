/**
 * @file video_encoder_integration_test.cpp
 * @brief 编码后端（FFmpeg）开发机集成验证
 *
 * 在开发机（无 rkmpp）用软件编码（libx264）将合成 NV12 帧编码到本地
 * MPEG-TS 文件，验证：编码器可打开、帧送入/取出、文件产出有效码流、计数正确。
 *
 * 说明：
 * - 本测试需要 FFmpeg 带 libx264 编码器（开发机已具备）。
 * - RTSP 推流、rkmpp 硬编码需真实图传目标/香橙派，留待实机验证。
 * - 输出文件写入 /tmp，测试自清理。
 */
#include <chrono>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <memory>
#include <thread>

#include <unistd.h>

#include <gtest/gtest.h>

#include "video/video_frame_pool.h"
#include "video_transmission/video_encoder.h"

namespace drone::video_transmission {
namespace {

using testing::Test;

class VideoEncoderIntegrationTest : public Test {
protected:
    void SetUp() override {
        // 编码输入帧池（NV12，128x128）
        video::VideoFrameInfo tmpl;
        tmpl.width = 128;
        tmpl.height = 128;
        tmpl.hor_stride = 128;
        tmpl.ver_stride = 128;
        tmpl.format = video::PixelFormat::kYuv420SpNv12;
        pool_ = std::make_shared<video::VideoFramePool>(4, tmpl);
    }

    /// 每个测试进程独立输出文件：ctest 并行时同套件多个用例是不同进程，
    /// 共用固定路径会在断言 fopen 前被其他用例 remove 掉（ASan/TSan 下更易命中）。
    std::string OutputPath() const {
        return "/tmp/video_encoder_itest_" + std::to_string(::getpid()) + ".ts";
    }

    std::shared_ptr<video::VideoFramePool> pool_;
};

TEST_F(VideoEncoderIntegrationTest, EncodesSyntheticFramesToTsFile) {
    EncoderBackendConfig config;
    config.url = OutputPath();
    config.output_url = OutputPath();
    config.output_format = "mpegts";   // 文件输出（开发机无 RTSP 服务器）
    config.codec = "h264";
    config.width = 128;
    config.height = 128;
    config.fps = 25;
    config.prefer_hardware = false;    // 开发机：软编码
    config.gop = 25;

    auto backend = CreateVideoEncoderBackend(config);
    ASSERT_NE(backend, nullptr);
    ASSERT_TRUE(backend->Start());
    EXPECT_TRUE(backend->IsRunning());

    // 送 20 帧合成 NV12
    for (int i = 0; i < 20; ++i) {
        auto handle = pool_->Acquire();
        ASSERT_TRUE(handle.Valid());
        std::memset(handle.Data(), static_cast<int>((i * 13) % 256),
                    pool_->SlotSize());
        EXPECT_TRUE(backend->EncodeFrame(handle));
    }

    backend->Stop();
    EXPECT_GT(backend->SentFrameCount(), 0u);
    EXPECT_EQ(backend->ErrorCount(), 0u);

    // 文件已生成且非空
    std::FILE* f = std::fopen(OutputPath().c_str(), "rb");
    ASSERT_NE(f, nullptr);
    std::fseek(f, 0, SEEK_END);
    long size = std::ftell(f);
    std::fclose(f);
    std::remove(OutputPath().c_str());
    EXPECT_GT(size, 0L);
}

// prefer_hardware=true 时的回退结构：开发机无 h264_rkmpp，应回退 libx264 正常编码；
// 香橙派上同一用例天然走真实硬编（h264_rkmpp 存在且可打开）。
TEST_F(VideoEncoderIntegrationTest, PreferHardwareFallsBackToSoftwareWhenNoRkmpp) {
    EncoderBackendConfig config;
    config.url = OutputPath();
    config.output_url = OutputPath();
    config.output_format = "mpegts";
    config.codec = "h264";
    config.width = 128;
    config.height = 128;
    config.fps = 25;
    config.prefer_hardware = true;     // 无 rkmpp 时必须自动回退软编
    config.gop = 25;

    auto backend = CreateVideoEncoderBackend(config);
    ASSERT_NE(backend, nullptr);
    ASSERT_TRUE(backend->Start());
    EXPECT_TRUE(backend->IsRunning());

    for (int i = 0; i < 10; ++i) {
        auto handle = pool_->Acquire();
        ASSERT_TRUE(handle.Valid());
        std::memset(handle.Data(), static_cast<int>((i * 29) % 256),
                    pool_->SlotSize());
        EXPECT_TRUE(backend->EncodeFrame(handle));
    }

    backend->Stop();
    EXPECT_GT(backend->SentFrameCount(), 0u);
    EXPECT_EQ(backend->ErrorCount(), 0u);

    std::FILE* f = std::fopen(OutputPath().c_str(), "rb");
    ASSERT_NE(f, nullptr);
    std::fseek(f, 0, SEEK_END);
    long size = std::ftell(f);
    std::fclose(f);
    std::remove(OutputPath().c_str());
    EXPECT_GT(size, 0L);
}

// collect_detailed_latency=false：编码后端不写帧准备/写包细分统计（探针首尾模式）。
TEST_F(VideoEncoderIntegrationTest, DetailedLatencyDisabledSkipsFrameStats) {
    EncoderBackendConfig config;
    config.url = OutputPath();
    config.output_url = OutputPath();
    config.output_format = "mpegts";
    config.codec = "h264";
    config.width = 128;
    config.height = 128;
    config.fps = 25;
    config.prefer_hardware = false;
    config.gop = 25;
    config.collect_detailed_latency = false;

    auto backend = CreateVideoEncoderBackend(config);
    ASSERT_NE(backend, nullptr);
    ASSERT_TRUE(backend->Start());

    for (int i = 0; i < 10; ++i) {
        auto handle = pool_->Acquire();
        ASSERT_TRUE(handle.Valid());
        std::memset(handle.Data(), static_cast<int>((i * 17) % 256),
                    pool_->SlotSize());
        EXPECT_TRUE(backend->EncodeFrame(handle));
    }

    backend->Stop();
    EXPECT_GT(backend->SentFrameCount(), 0u);
    EXPECT_EQ(backend->ErrorCount(), 0u);
    EXPECT_EQ(backend->FramePrepareLatency().total_count, 0u);
    EXPECT_EQ(backend->PacketWriteLatency().total_count, 0u);

    std::remove(OutputPath().c_str());
}

// Start 部分失败（输出路径不可打开）必须回滚已创建的 FFmpeg 编码器/封装/AVIO；
// 再次 Start 仍安全失败且不覆盖泄漏上下文，析构回收全部资源（ASan/LSan 验证）。
TEST_F(VideoEncoderIntegrationTest, FailedStartReleasesResourcesAndRetryIsSafe) {
    // 父目录不存在 → avformat 分配与编码器打开成功，但 avio_open 失败。
    const std::string missing_dir =
        "/tmp/drone_encoder_missing_" + std::to_string(::getpid());
    (void)std::remove(missing_dir.c_str());  // 清理可能残留的同名空目录
    const std::string bad_path = missing_dir + "/output.ts";

    EncoderBackendConfig config;
    config.url = bad_path;
    config.output_url = bad_path;
    config.output_format = "mpegts";
    config.codec = "h264";
    config.width = 128;
    config.height = 128;
    config.fps = 25;
    config.prefer_hardware = false;  // 开发机：软编码
    config.gop = 25;

    auto backend = CreateVideoEncoderBackend(config);
    ASSERT_NE(backend, nullptr);
    EXPECT_FALSE(backend->Start());
    EXPECT_FALSE(backend->IsRunning());
    const std::uint64_t errors_after_first = backend->ErrorCount();
    EXPECT_GE(errors_after_first, 1u);

    // 部分失败后再次 Start：必须先回到干净状态，不允许旧上下文被直接覆盖泄漏。
    EXPECT_FALSE(backend->Start());
    EXPECT_FALSE(backend->IsRunning());
    EXPECT_GT(backend->ErrorCount(), errors_after_first);

    // 析构（未显式 Stop）也必须释放 start 阶段已分配的全部 FFmpeg 资源。
    backend.reset();
    EXPECT_EQ(std::remove(bad_path.c_str()), -1) << "失败的 Start 不应创建输出文件";
}

}  // namespace
}  // namespace drone::video_transmission
