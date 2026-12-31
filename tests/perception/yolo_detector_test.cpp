/**
 * @file yolo_detector_test.cpp
 * @brief YOLO 检测器（YoloDetector）单元测试
 *
 * 通过注入 Mock 后端验证不依赖硬件的线程/发布/统计逻辑：
 * - 生命周期：Start/Stop 幂等、无后端启动失败
 * - 发布：检测结果字段（类别/置信度/框/中心/帧序号/推理耗时）、
 *   一帧多目标、无目标不发布、多帧帧序号关联
 * - 错误处理：后端抛异常计入 ErrorCount 且链路继续、无效帧跳过
 * - 停机：Stop 后不再消费新帧
 *
 * RKNN 真实推理（RGA + NPU）依赖香橙派硬件，在香橙派实机验证
 * （配合 rknn_detection_backend，DRONE_HAVE_RKNN 编译）。
 */
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <thread>

#include <gtest/gtest.h>

#include "perception/detection_backend.h"
#include "perception/yolo_detector.h"
#include "video/video_frame_pool.h"

namespace drone::perception {
namespace {

using testing::Test;

/// Mock 推理后端：记录调用，返回可配置检测结果。
class MockBackend final : public IDetectionBackend {
public:
    bool load_result = true;               ///< Load() 返回
    std::vector<BackendDetection> detections;  ///< Detect() 返回
    bool throw_on_detect = false;          ///< Detect() 抛异常（模拟后端故障）
    bool fail_on_detect = false;           ///< Detect() 返回 success=false（模拟 RGA/NPU 失败）
    int detect_delay_ms = 0;               ///< Detect() 模拟耗时（验证计时口径）
    std::uint64_t load_count = 0;
    std::uint64_t detect_count = 0;
    bool loaded = false;

    bool Load() override {
        ++load_count;
        loaded = load_result;
        return load_result;
    }
    void Unload() noexcept override { loaded = false; }
    bool IsLoaded() const override { return loaded; }
    DetectionBackendResult Detect(const video::FrameHandle&) override {
        ++detect_count;
        if (throw_on_detect) {
            throw std::runtime_error("mock detect failure");
        }
        if (detect_delay_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(detect_delay_ms));
        }
        DetectionBackendResult result;
        result.success = !fail_on_detect;
        if (result.success) {
            result.detections = detections;
        }
        return result;
    }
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

TEST(YoloDetectorConfigTest, RejectsInvalidNpuCoreMode) {
    YoloDetectorConfig config;
    config.npu_core_mode = "invalid";
    EXPECT_THROW(
        YoloDetector detector(config, std::make_unique<MockBackend>()),
        std::invalid_argument);
}

class YoloDetectorTest : public Test {
protected:
    void SetUp() override {
        video::VideoFrameInfo frame_template;
        frame_template.width = 64;
        frame_template.height = 64;
        frame_template.hor_stride = 64;
        frame_template.ver_stride = 64;
        frame_template.format = video::PixelFormat::kYuv420SpNv12;
        pool_ = std::make_shared<video::VideoFramePool>(4, frame_template);

        // YoloDetector 独占 Mock 后端所有权；裸指针仅用于测试读取状态
        mock_ = new MockBackend();
        // YoloDetector 独占 Mock 后端所有权；裸指针仅用于测试读取状态
        std::unique_ptr<IDetectionBackend> backend(mock_);
        YoloDetectorConfig config;
        config.input_queue_capacity = 2;
        detector_ = std::make_unique<YoloDetector>(config, std::move(backend));
        detector_->SetInput(frame_topic_);
        result_sub_ = detector_->DetectionOutput().Subscribe(8);
        observation_sub_ = detector_->ObservationOutput().Subscribe(8);
    }

    void TearDown() override {
        detector_->Stop();
        detector_.reset();  // 释放 YoloDetector（连带 Mock 后端）
    }

    /// 发布一帧有效 NV12 帧（数据全 0，内容不影响 Mock 后端）。
    void PublishFrame() {
        auto handle = pool_->Acquire();
        ASSERT_TRUE(handle.Valid());
        std::memset(handle.Data(), 0, pool_->SlotSize());
        (void)frame_topic_.Emplace(std::move(handle));
    }

    /// 发布一个空句柄（无效帧场景）。
    void PublishEmptyFrame() {
        (void)frame_topic_.Emplace(video::FrameHandle{});
    }

    /// 阻塞等待一条检测结果。
    bool WaitResult(common::DetectionResult* out, int timeout_ms = 3000) {
        auto message = result_sub_.WaitTakeFor(std::chrono::milliseconds(timeout_ms));
        if (message) {
            *out = **message;
            return true;
        }
        return false;
    }

    /// 阻塞等待一条帧级观测。
    bool WaitObservation(common::VisualTargetObservation* out, int timeout_ms = 3000) {
        auto message =
            observation_sub_.WaitTakeFor(std::chrono::milliseconds(timeout_ms));
        if (message) {
            *out = **message;
            return true;
        }
        return false;
    }

    std::shared_ptr<video::VideoFramePool> pool_;
    MockBackend* mock_ = nullptr;  // 所有权归 YoloDetector，裸指针仅测试读取
    std::unique_ptr<YoloDetector> detector_;
    common::Topic<video::FrameHandle> frame_topic_;
    common::Topic<common::DetectionResult>::Subscription result_sub_;
    common::Topic<common::VisualTargetObservation>::Subscription observation_sub_;
};

TEST_F(YoloDetectorTest, StartWithoutBackendFails) {
    // 无后端（开发机未编译 RKNN 且未注入）→ Start 失败并计入错误
    YoloDetectorConfig config;
    YoloDetector detector(config);
    EXPECT_FALSE(detector.Start());
    EXPECT_GT(detector.ErrorCount(), 0u);
    EXPECT_FALSE(detector.IsRunning());
    EXPECT_EQ(detector.ProcessedFrameCount(), 0u);
}

TEST_F(YoloDetectorTest, StartStopLifecycle) {
    EXPECT_FALSE(detector_->IsRunning());
    EXPECT_TRUE(detector_->Start());
    EXPECT_TRUE(detector_->IsRunning());
    EXPECT_EQ(mock_->load_count, 1u);

    // 已启动再次 Start 幂等
    EXPECT_TRUE(detector_->Start());
    EXPECT_EQ(mock_->load_count, 1u);

    detector_->Stop();
    EXPECT_FALSE(detector_->IsRunning());
    detector_->Stop();  // 幂等
    EXPECT_EQ(mock_->detect_count, 0u);
}

TEST_F(YoloDetectorTest, StartWithLoadFailureFails) {
    mock_->load_result = false;
    EXPECT_FALSE(detector_->Start());
    EXPECT_GT(detector_->ErrorCount(), 0u);
    EXPECT_FALSE(detector_->IsRunning());
    EXPECT_EQ(mock_->load_count, 1u);

    // 加载失败后不重复尝试（load_failed 防刷屏）
    EXPECT_FALSE(detector_->Start());
    EXPECT_EQ(mock_->load_count, 1u);
}

TEST_F(YoloDetectorTest, DetectPublishesResults) {
    mock_->detections = {
        {0, 0.9f, 10.f, 20.f, 110.f, 120.f},
        {1, 0.7f, 200.f, 200.f, 300.f, 300.f},
    };
    ASSERT_TRUE(detector_->Start());

    PublishFrame();

    common::DetectionResult r1;
    common::DetectionResult r2;
    ASSERT_TRUE(WaitResult(&r1));
    ASSERT_TRUE(WaitResult(&r2));

    // 第一个目标字段完整
    EXPECT_EQ(r1.class_id, 0u);
    EXPECT_NEAR(r1.confidence, 0.9f, 1e-6f);
    EXPECT_NEAR(r1.bbox_x, 10.f, 1e-6f);
    EXPECT_NEAR(r1.bbox_y, 20.f, 1e-6f);
    EXPECT_NEAR(r1.bbox_w, 100.f, 1e-6f);
    EXPECT_NEAR(r1.bbox_h, 100.f, 1e-6f);
    EXPECT_NEAR(r1.center_pixel_x, 60.f, 1e-6f);
    EXPECT_NEAR(r1.center_pixel_y, 70.f, 1e-6f);
    EXPECT_EQ(r1.frame_sequence, 0u);  // 第一帧
    EXPECT_GT(r1.inference_time_ms, 0.f);
    EXPECT_GT(r1.header.sequence, 0u);
    EXPECT_GT(r1.header.source_time_ms, 0u);

    // 第二个目标：同一帧，序号递增
    EXPECT_EQ(r2.class_id, 1u);
    EXPECT_NEAR(r2.confidence, 0.7f, 1e-6f);
    EXPECT_EQ(r2.frame_sequence, r1.frame_sequence);
    EXPECT_GT(r2.header.sequence, r1.header.sequence);

    // 统计
    EXPECT_TRUE(WaitFor([this] { return detector_->ProcessedFrameCount() == 1; }));
    EXPECT_GT(detector_->InferenceTimeMsAvg(), 0.f);
    EXPECT_EQ(detector_->InferenceLatency().total_count, 1u);
    EXPECT_EQ(detector_->BackendLatencySnapshot().npu_run.total_count, 0u);
    EXPECT_EQ(mock_->detect_count, 1u);
}

TEST_F(YoloDetectorTest, NoDetectionsNoPublish) {
    mock_->detections = {};
    ASSERT_TRUE(detector_->Start());

    PublishFrame();

    EXPECT_TRUE(WaitFor([this] { return detector_->ProcessedFrameCount() == 1; }));
    EXPECT_EQ(result_sub_.PendingCount(), 0u);
    EXPECT_TRUE(result_sub_.TryTake() == std::nullopt);
}

TEST_F(YoloDetectorTest, EmptyFrameStillPublishesObservationAsFrameTick) {
    // 帧级契约的核心：本帧推理完成但没有目标时必须仍然发布一条观测，
    // 下游据此区分“本帧无目标”和“本帧还没推理完”。
    mock_->detections = {};
    ASSERT_TRUE(detector_->Start());

    PublishFrame();

    common::VisualTargetObservation observation;
    ASSERT_TRUE(WaitObservation(&observation));
    EXPECT_FALSE(observation.detected);
    EXPECT_EQ(observation.candidate_count, 0u);
    EXPECT_EQ(observation.frame_sequence, 0u);
    EXPECT_EQ(observation.frame_width, 64u);
    EXPECT_EQ(observation.frame_height, 64u);
    EXPECT_GT(observation.inference_time_ms, 0.f);

    // 检测结果侧仍保持“一帧无目标不发布”。
    EXPECT_EQ(result_sub_.PendingCount(), 0u);
    EXPECT_TRUE(WaitFor([this] { return detector_->ObservationCount() == 1; }));
    EXPECT_EQ(detector_->DetectedObservationCount(), 0u);
}

TEST_F(YoloDetectorTest, ObservationPicksHighestConfidenceSingleTarget) {
    mock_->detections = {
        {0, 0.62f, 10.f, 10.f, 30.f, 30.f},
        {0, 0.91f, 100.f, 40.f, 160.f, 100.f},
        {0, 0.75f, 200.f, 200.f, 240.f, 240.f},
    };
    ASSERT_TRUE(detector_->Start());

    PublishFrame();

    common::VisualTargetObservation observation;
    ASSERT_TRUE(WaitObservation(&observation));
    EXPECT_TRUE(observation.detected);
    EXPECT_EQ(observation.candidate_count, 3u);
    EXPECT_NEAR(observation.confidence, 0.91f, 1e-6f);
    EXPECT_NEAR(observation.bbox_x, 100.f, 1e-6f);
    EXPECT_NEAR(observation.bbox_w, 60.f, 1e-6f);
    EXPECT_NEAR(observation.center_pixel_x, 130.f, 1e-6f);
    EXPECT_NEAR(observation.center_pixel_y, 70.f, 1e-6f);
    EXPECT_TRUE(WaitFor([this] { return detector_->ObservationCount() == 1; }));
    EXPECT_EQ(detector_->DetectedObservationCount(), 1u);
}

TEST_F(YoloDetectorTest, ObservationPerFrameSharesFrameSequence) {
    mock_->detections = {{0, 0.8f, 1.f, 1.f, 5.f, 5.f}};
    ASSERT_TRUE(detector_->Start());

    PublishFrame();
    PublishFrame();

    common::VisualTargetObservation first;
    common::VisualTargetObservation second;
    ASSERT_TRUE(WaitObservation(&first));
    ASSERT_TRUE(WaitObservation(&second));
    EXPECT_TRUE(first.detected);
    EXPECT_TRUE(second.detected);
    // 每个推理帧恰好一条观测，帧序号随之推进且不重复。
    EXPECT_NE(first.frame_sequence, second.frame_sequence);
    EXPECT_GT(second.header.sequence, first.header.sequence);
    EXPECT_TRUE(WaitFor([this] { return detector_->ObservationCount() == 2; }));
}

TEST_F(YoloDetectorTest, BackendThrowCountsErrorAndContinues) {
    ASSERT_TRUE(detector_->Start());

    // 后端故障：抛异常 → 计入错误，帧不计入处理
    mock_->throw_on_detect = true;
    PublishFrame();
    EXPECT_TRUE(WaitFor([this] { return detector_->ErrorCount() == 1; }));
    EXPECT_EQ(detector_->ProcessedFrameCount(), 0u);

    // 恢复后链路继续
    mock_->throw_on_detect = false;
    mock_->detections = {{0, 0.5f, 0.f, 0.f, 10.f, 10.f}};
    PublishFrame();
    common::DetectionResult r;
    ASSERT_TRUE(WaitResult(&r));
    EXPECT_EQ(detector_->ProcessedFrameCount(), 1u);
    EXPECT_EQ(detector_->ErrorCount(), 1u);
}

TEST_F(YoloDetectorTest, InvalidFrameSkipped) {
    ASSERT_TRUE(detector_->Start());

    PublishEmptyFrame();

    EXPECT_TRUE(WaitFor([this] { return detector_->ErrorCount() == 1; }));
    EXPECT_EQ(detector_->ProcessedFrameCount(), 0u);
    EXPECT_EQ(result_sub_.PendingCount(), 0u);
}

TEST_F(YoloDetectorTest, MultipleFramesSequencing) {
    mock_->detections = {{0, 0.5f, 0.f, 0.f, 10.f, 10.f}};
    ASSERT_TRUE(detector_->Start());

    PublishFrame();
    PublishFrame();

    common::DetectionResult r1;
    common::DetectionResult r2;
    ASSERT_TRUE(WaitResult(&r1));
    ASSERT_TRUE(WaitResult(&r2));
    EXPECT_EQ(r1.frame_sequence, 0u);
    EXPECT_EQ(r2.frame_sequence, 1u);
    EXPECT_TRUE(WaitFor([this] { return detector_->ProcessedFrameCount() == 2; }));
    EXPECT_EQ(mock_->detect_count, 2u);
}

TEST_F(YoloDetectorTest, StopStopsConsuming) {
    mock_->detections = {{0, 0.5f, 0.f, 0.f, 10.f, 10.f}};
    ASSERT_TRUE(detector_->Start());

    PublishFrame();
    EXPECT_TRUE(WaitFor([this] { return detector_->ProcessedFrameCount() == 1; }));

    detector_->Stop();
    PublishFrame();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    EXPECT_FALSE(detector_->IsRunning());
    EXPECT_EQ(detector_->ProcessedFrameCount(), 1u);
    EXPECT_EQ(mock_->detect_count, 1u);
}

TEST_F(YoloDetectorTest, RestartAfterStop) {
    mock_->detections = {{0, 0.5f, 0.f, 0.f, 10.f, 10.f}};
    ASSERT_TRUE(detector_->Start());
    detector_->Stop();

    // 停止后重新启动：重新加载后端并恢复消费
    EXPECT_TRUE(detector_->Start());
    EXPECT_TRUE(detector_->IsRunning());
    EXPECT_EQ(mock_->load_count, 2u);

    PublishFrame();
    common::DetectionResult r;
    ASSERT_TRUE(WaitResult(&r));
    EXPECT_EQ(detector_->ProcessedFrameCount(), 1u);
    detector_->Stop();
}

TEST_F(YoloDetectorTest, DetailedLatencyDisabledCollectsOnlyIngress) {
    // 夹具 detector_ 用默认配置；本用例自建 detail=false 实例
    YoloDetectorConfig config;
    config.input_queue_capacity = 2;
    config.collect_detailed_latency = false;
    std::unique_ptr<IDetectionBackend> backend(new MockBackend());
    auto detector = std::make_unique<YoloDetector>(config, std::move(backend));
    detector->SetInput(frame_topic_);

    ASSERT_TRUE(detector->Start());
    auto handle = pool_->Acquire();
    ASSERT_TRUE(handle.Valid());
    std::memset(handle.Data(), 0, pool_->SlotSize());
    // 同时打帧时间戳与 ingress 时间戳，使队列/ingress 两条统计路径都走到
    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    handle.SetTiming(now_ms, now_ms);
    (void)frame_topic_.Emplace(std::move(handle));

    ASSERT_TRUE(WaitFor([&] { return detector->ProcessedFrameCount() == 1; }));
    detector->Stop();

    EXPECT_EQ(detector->InputQueueLatency().total_count, 0u);
    EXPECT_EQ(detector->InferenceLatency().total_count, 0u);
    EXPECT_EQ(detector->IngressToInferenceLatency().total_count, 1u);
}

TEST_F(YoloDetectorTest, BackendFailureSkipsTimingAndObservation) {
    // 后端失败（RGA/NPU 错误）不能伪装成“推理成功但无目标”：
    // 不计入处理帧/推理耗时、不发布帧级观测，只累计错误；恢复后统计继续。
    ASSERT_TRUE(detector_->Start());
    mock_->fail_on_detect = true;
    PublishFrame();

    EXPECT_TRUE(WaitFor([this] { return detector_->ErrorCount() == 1; }));
    EXPECT_EQ(detector_->ProcessedFrameCount(), 0u);
    EXPECT_EQ(detector_->ObservationCount(), 0u);
    EXPECT_EQ(detector_->InferenceLatency().total_count, 0u);
    EXPECT_EQ(detector_->IngressToInferenceLatency().total_count, 0u);
    EXPECT_FLOAT_EQ(detector_->InferenceTimeMsAvg(), 0.f);
    EXPECT_EQ(observation_sub_.PendingCount(), 0u);
    EXPECT_TRUE(observation_sub_.TryTake() == std::nullopt);

    mock_->fail_on_detect = false;
    mock_->detections = {};
    PublishFrame();
    common::VisualTargetObservation observation;
    ASSERT_TRUE(WaitObservation(&observation));
    EXPECT_FALSE(observation.detected);
    EXPECT_TRUE(WaitFor([this] { return detector_->ProcessedFrameCount() == 1; }));
    EXPECT_EQ(detector_->ErrorCount(), 1u);
    EXPECT_EQ(detector_->ObservationCount(), 1u);
    EXPECT_EQ(detector_->InferenceLatency().total_count, 1u);
    EXPECT_GT(observation.inference_time_ms, 0.f);
}

TEST_F(YoloDetectorTest, MissingIngressLeavesE2eUnset) {
    // 帧未携带 ingress 时间时，e2e_latency_ms 必须保持 0，
    // 不能用纯推理耗时冒充“入口→推理完成”。
    mock_->detections = {};
    ASSERT_TRUE(detector_->Start());
    PublishFrame();  // Acquire() 默认 pipeline_ingress_time_ms=0

    common::VisualTargetObservation observation;
    ASSERT_TRUE(WaitObservation(&observation));
    EXPECT_GT(observation.inference_time_ms, 0.f);
    EXPECT_FLOAT_EQ(observation.e2e_latency_ms, 0.f);
    EXPECT_EQ(detector_->IngressToInferenceLatency().total_count, 0u);
}

TEST_F(YoloDetectorTest, InferenceTimingSeparatesQueueWaitAndE2e) {
    // 队列等待/入口到完成的时间必须显著大于推理本身，证明三者口径分离：
    // 推理只包含后端调用耗时，队列等待不叠加进 inference_time_ms。
    mock_->detections = {};
    mock_->detect_delay_ms = 5;
    ASSERT_TRUE(detector_->Start());

    auto handle = pool_->Acquire();
    ASSERT_TRUE(handle.Valid());
    std::memset(handle.Data(), 0, pool_->SlotSize());
    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    // 发布时刻回拨 200ms，模拟该帧在队列中已等待较久。
    handle.SetTiming(now_ms - 200, now_ms - 200);
    (void)frame_topic_.Emplace(std::move(handle));

    common::VisualTargetObservation observation;
    ASSERT_TRUE(WaitObservation(&observation));
    EXPECT_GE(detector_->InputQueueLatency().average_ms, 150.0);
    EXPECT_GE(detector_->IngressToInferenceLatency().average_ms, 150.0);
    EXPECT_LT(observation.inference_time_ms, 100.f);
    EXPECT_GE(observation.e2e_latency_ms, 150.f);
}

}  // namespace
}  // namespace drone::perception
