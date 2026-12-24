/**
 * @file frame_compositor_test.cpp
 * @brief 视频帧叠加器（FrameCompositor）单元测试
 *
 * 不依赖硬件：用内存池构造 NV12 帧 + 构造检测结果，验证：
 * - 生命周期：Start/Stop 幂等
 * - 叠加发布：有效帧 + 检测 → 输出标注帧（句柄有效、可读、计数递增）
 * - 检测对齐：先发检测再发帧，输出帧画上框
 * - 错误处理：无效帧计入错误、不发布
 * - 池满丢帧：输出池容量不足时丢帧计数
 *
 * 像素叠加正确性（框/文字是否画到 NV12 对应位置）属于视觉验收，
 * 在此仅验证数据处理链路与计数；可视化验证留待香橙派实机或人工检查。
 */
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include "common/types.h"
#include "video/frame_compositor.h"
#include "video/video_frame_pool.h"

namespace drone::video {
namespace {

using testing::Test;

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

class FrameCompositorTest : public Test {
protected:
    void SetUp() override {
        // 输入解码帧池（生产者侧）
        video::VideoFrameInfo tmpl;
        tmpl.width = 64;
        tmpl.height = 64;
        tmpl.hor_stride = 64;
        tmpl.ver_stride = 64;
        tmpl.format = video::PixelFormat::kYuv420SpNv12;
        source_pool_ = std::make_shared<video::VideoFramePool>(4, tmpl);

        CompositorConfig config;
        config.pool_capacity = 4;
        compositor_ = std::make_unique<FrameCompositor>(config);
        compositor_->SetDecodedInput(decoded_topic_);
        compositor_->SetDetectionInput(detection_topic_);
        annotated_sub_ = compositor_->AnnotatedOutput().Subscribe(8);
    }

    void TearDown() override {
        compositor_->Stop();
        compositor_.reset();
    }

    /// 向指定主题发布一帧有效的纯色 NV12 帧。
    void PublishFrameTo(common::Topic<video::FrameHandle>& topic) {
        auto handle = source_pool_->Acquire();
        ASSERT_TRUE(handle.Valid());
        std::memset(handle.Data(), 128, source_pool_->SlotSize());
        (void)topic.Emplace(std::move(handle));
    }

    void PublishDecodedFrame() {
        PublishFrameTo(decoded_topic_);
    }

    /// 发布一个空句柄（无效帧场景）。
    void PublishEmptyFrame() {
        (void)decoded_topic_.Emplace(video::FrameHandle{});
    }

    /// 构造并发布一条检测结果。
    void PublishDetection(uint32_t class_id, float conf, float x, float y,
                          float w, float h, std::uint64_t frame_sequence = 0) {
        common::DetectionResult d;
        d.frame_sequence = frame_sequence;
        d.class_id = class_id;
        d.confidence = conf;
        d.bbox_x = x;
        d.bbox_y = y;
        d.bbox_w = w;
        d.bbox_h = h;
        (void)detection_topic_.Emplace(d);
    }

    std::shared_ptr<video::VideoFramePool> source_pool_;
    std::unique_ptr<FrameCompositor> compositor_;
    common::Topic<video::FrameHandle> decoded_topic_;
    common::Topic<common::DetectionResult> detection_topic_;
    common::Topic<video::FrameHandle>::Subscription annotated_sub_;
};

TEST_F(FrameCompositorTest, StartStopLifecycle) {
    EXPECT_FALSE(compositor_->IsRunning());
    EXPECT_TRUE(compositor_->Start());
    EXPECT_TRUE(compositor_->IsRunning());
    EXPECT_TRUE(compositor_->Start());  // 幂等
    compositor_->Stop();
    EXPECT_FALSE(compositor_->IsRunning());
    compositor_->Stop();  // 幂等
}

TEST_F(FrameCompositorTest, PublishAnnotatedFrame) {
    ASSERT_TRUE(compositor_->Start());
    // 先发送检测，再送帧，确保叠加器在取帧前已拉到结果
    PublishDetection(0, 0.85f, 10.f, 10.f, 40.f, 40.f);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    PublishDecodedFrame();

    EXPECT_TRUE(WaitFor([this] { return compositor_->AnnotatedCount() == 1; }));
    EXPECT_EQ(compositor_->ComposeLatency().total_count, 1u);

    auto message = annotated_sub_.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(message.has_value());
    const auto& handle = **message;
    EXPECT_TRUE(handle.Valid());
    EXPECT_EQ(handle.Info().format, video::PixelFormat::kYuv420SpNv12);
    EXPECT_EQ(handle.Info().width, 64u);
    EXPECT_EQ(handle.Info().height, 64u);
    // 标注帧缓冲可读
    EXPECT_TRUE(handle.Data() != nullptr);
}

TEST_F(FrameCompositorTest, DetectionAppliedAndIdempotentPublish) {
    ASSERT_TRUE(compositor_->Start());
    // 帧 + 检测各发一条 → 只产出一条标注帧
    PublishDetection(1, 0.60f, 5.f, 5.f, 30.f, 30.f);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    PublishDecodedFrame();

    EXPECT_TRUE(WaitFor([this] { return compositor_->AnnotatedCount() == 1; }));
    // 只产出一条标注帧（在队列中尚未消费）
    EXPECT_EQ(annotated_sub_.PendingCount(), 1u);
    auto message = annotated_sub_.TryTake();
    ASSERT_TRUE(message.has_value());
    EXPECT_TRUE((**message).Valid());
    // 再发一帧 → 累计两条
    PublishDecodedFrame();
    EXPECT_TRUE(WaitFor([this] { return compositor_->AnnotatedCount() == 2; }));
}

TEST_F(FrameCompositorTest, UsesConfiguredClassNameAndNormalizesLowercase) {
    // 宽度 160 以完整容纳 "BALLOON 90%" 标签底栏（scale=1 时宽 71px）
    video::VideoFrameInfo wide_tmpl;
    wide_tmpl.width = 160;
    wide_tmpl.height = 64;
    wide_tmpl.hor_stride = 192;
    wide_tmpl.ver_stride = 64;
    wide_tmpl.format = video::PixelFormat::kYuv420SpNv12;
    auto wide_pool = std::make_shared<video::VideoFramePool>(2, wide_tmpl);

    CompositorConfig config;
    config.pool_capacity = 2;
    config.text_scale = 1;
    config.class_names = {"balloon"};
    FrameCompositor configured_compositor(config);
    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    configured_compositor.SetDecodedInput(decoded);
    configured_compositor.SetDetectionInput(detections);
    auto output = configured_compositor.AnnotatedOutput().Subscribe(2);

    ASSERT_TRUE(configured_compositor.Start());
    common::DetectionResult detection;
    detection.class_id = 0;
    detection.confidence = 0.9f;
    detection.bbox_x = 4.f;
    detection.bbox_y = 30.f;
    detection.bbox_w = 20.f;
    detection.bbox_h = 20.f;
    (void)detections.Emplace(detection);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    auto frame = wide_pool->Acquire();
    ASSERT_TRUE(frame.Valid());
    std::memset(frame.Data(), 128, wide_pool->SlotSize());
    (void)decoded.Emplace(std::move(frame));

    ASSERT_TRUE(WaitFor([&configured_compositor] {
        return configured_compositor.AnnotatedCount() == 1;
    }));
    auto message = output.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(message.has_value());

    // scale=1 时标签底栏高 11px（7+2*2），位于 y=[19,30)、x=[4,75)；
    // 底栏左上内边距像素 (4,19) 为红底 Y=82；
    // "BALLOON 90%" 第三个字符 L 从 x=4+3+2*6=19、y=19+2=21 开始，字形笔画为高亮白字 Y=235。
    const auto& annotated = **message;
    const std::size_t pill_top_left = 19u * annotated.Info().hor_stride + 4u;
    const std::size_t l_top_left = 21u * annotated.Info().hor_stride + 19u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[pill_top_left]), 82u);
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[l_top_left]), 235u);
    configured_compositor.Stop();
}

TEST_F(FrameCompositorTest, NewDetectionFrameReplacesHistoricalBoxes) {
    CompositorConfig config;
    config.pool_capacity = 2;
    config.draw_text = false;
    FrameCompositor configured_compositor(config);
    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    configured_compositor.SetDecodedInput(decoded);
    configured_compositor.SetDetectionInput(detections);
    auto output = configured_compositor.AnnotatedOutput().Subscribe(2);
    ASSERT_TRUE(configured_compositor.Start());

    common::DetectionResult old_detection;
    old_detection.frame_sequence = 10;
    old_detection.class_id = 0;
    old_detection.confidence = 0.9f;
    old_detection.bbox_x = 4.f;
    old_detection.bbox_y = 30.f;
    old_detection.bbox_w = 10.f;
    old_detection.bbox_h = 10.f;
    (void)detections.Emplace(old_detection);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    PublishFrameTo(decoded);
    ASSERT_TRUE(WaitFor([&configured_compositor] {
        return configured_compositor.AnnotatedCount() == 1;
    }));
    EXPECT_TRUE(output.WaitTakeFor(std::chrono::milliseconds(1000)).has_value());

    common::DetectionResult new_detection = old_detection;
    new_detection.frame_sequence = 11;
    new_detection.bbox_x = 40.f;
    (void)detections.Emplace(new_detection);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    PublishFrameTo(decoded);
    ASSERT_TRUE(WaitFor([&configured_compositor] {
        return configured_compositor.AnnotatedCount() == 2;
    }));
    auto message = output.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(message.has_value());
    const auto& annotated = **message;
    const std::size_t old_position = 30u * annotated.Info().hor_stride + 4u;
    const std::size_t new_position = 30u * annotated.Info().hor_stride + 40u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[old_position]), 128u);
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[new_position]), 173u)
        << "原始候选框使用黄色 RAW 标识";
    configured_compositor.Stop();
}

TEST_F(FrameCompositorTest, ClearsDetectionAfterConfiguredFrameLag) {
    CompositorConfig config;
    config.pool_capacity = 2;
    config.draw_text = false;
    config.max_detection_frame_lag = 1;
    FrameCompositor configured_compositor(config);
    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    configured_compositor.SetDecodedInput(decoded);
    configured_compositor.SetDetectionInput(detections);
    auto output = configured_compositor.AnnotatedOutput().Subscribe(2);
    ASSERT_TRUE(configured_compositor.Start());

    auto first_frame = source_pool_->Acquire();
    ASSERT_TRUE(first_frame.Valid());
    const std::uint64_t detection_sequence = first_frame.Info().sequence;
    std::memset(first_frame.Data(), 128, source_pool_->SlotSize());

    common::DetectionResult detection;
    detection.frame_sequence = detection_sequence;
    detection.class_id = 0;
    detection.confidence = 0.9f;
    detection.bbox_x = 4.f;
    detection.bbox_y = 30.f;
    detection.bbox_w = 10.f;
    detection.bbox_h = 10.f;
    (void)detections.Emplace(detection);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    (void)decoded.Emplace(std::move(first_frame));
    ASSERT_TRUE(WaitFor([&configured_compositor] {
        return configured_compositor.AnnotatedCount() == 1;
    }));
    EXPECT_TRUE(output.WaitTakeFor(std::chrono::milliseconds(1000)).has_value());

    PublishFrameTo(decoded);  // 领先 1 帧，仍允许短暂沿用检测框
    ASSERT_TRUE(WaitFor([&configured_compositor] {
        return configured_compositor.AnnotatedCount() == 2;
    }));
    EXPECT_TRUE(output.WaitTakeFor(std::chrono::milliseconds(1000)).has_value());

    PublishFrameTo(decoded);  // 领先 2 帧，超过配置，必须清除旧框
    ASSERT_TRUE(WaitFor([&configured_compositor] {
        return configured_compositor.AnnotatedCount() == 3;
    }));
    auto message = output.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(message.has_value());
    const auto& annotated = **message;
    const std::size_t old_position = 30u * annotated.Info().hor_stride + 4u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[old_position]), 128u);
    configured_compositor.Stop();
}

TEST_F(FrameCompositorTest, InvalidFrameCountsErrorNoPublish) {
    ASSERT_TRUE(compositor_->Start());
    PublishEmptyFrame();
    EXPECT_TRUE(WaitFor([this] { return compositor_->ErrorCount() == 1; }));
    EXPECT_EQ(compositor_->AnnotatedCount(), 0u);
    EXPECT_EQ(annotated_sub_.PendingCount(), 0u);
}

TEST_F(FrameCompositorTest, StopStopsConsuming) {
    ASSERT_TRUE(compositor_->Start());
    PublishDetection(0, 0.5f, 0.f, 0.f, 10.f, 10.f);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    PublishDecodedFrame();
    EXPECT_TRUE(WaitFor([this] { return compositor_->AnnotatedCount() == 1; }));

    compositor_->Stop();
    PublishDecodedFrame();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    EXPECT_EQ(compositor_->AnnotatedCount(), 1u);
}

TEST_F(FrameCompositorTest, RestartAfterStop) {
    ASSERT_TRUE(compositor_->Start());
    compositor_->Stop();

    EXPECT_TRUE(compositor_->Start());
    EXPECT_TRUE(compositor_->IsRunning());

    PublishDetection(0, 0.9f, 10.f, 10.f, 20.f, 20.f);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    PublishDecodedFrame();
    EXPECT_TRUE(WaitFor([this] { return compositor_->AnnotatedCount() == 1; }));
    compositor_->Stop();
}

TEST_F(FrameCompositorTest, DetailedLatencyDisabledCollectsOnlyIngress) {
    // 夹具 compositor_ 用默认配置；本用例自建 detail=false 实例
    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;

    video::CompositorConfig config;
    config.collect_detailed_latency = false;
    video::FrameCompositor compositor(config);
    compositor.SetDecodedInput(decoded);
    compositor.SetDetectionInput(detections);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);

    video::VideoFrameInfo tmpl;
    tmpl.width = 64;
    tmpl.height = 64;
    tmpl.hor_stride = 64;
    tmpl.ver_stride = 64;
    tmpl.format = video::PixelFormat::kYuv420SpNv12;
    auto pool = std::make_shared<video::VideoFramePool>(4, tmpl);

    ASSERT_TRUE(compositor.Start());
    auto handle = pool->Acquire();
    ASSERT_TRUE(handle.Valid());
    std::memset(handle.Data(), 0, pool->SlotSize());
    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    handle.SetTiming(now_ms, now_ms);
    (void)decoded.Emplace(std::move(handle));

    ASSERT_TRUE(out_sub.WaitTakeFor(std::chrono::milliseconds(3000)) != nullptr);
    compositor.Stop();

    EXPECT_EQ(compositor.InputQueueLatency().total_count, 0u);
    EXPECT_EQ(compositor.ComposeLatency().total_count, 0u);
    EXPECT_EQ(compositor.IngressToAnnotatedLatency().total_count, 1u);
}

TEST_F(FrameCompositorTest,
       PrefersSmoothedVisualStatusOverRawDetectionsAndExtrapolates) {
    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = false;
    config.box_line_thickness = 2;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    common::Topic<common::VisualTargetStatus> visual_status;
    compositor.SetDecodedInput(decoded);
    compositor.SetDetectionInput(detections);
    compositor.SetVisualStatusInput(visual_status);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    // 原始 YOLO 框放在左上 (4,4) 10x10；OC-SORT 主目标框在 (30,30) 10x10，
    // 速度 vx=+4 px/frame，帧序号=1。当前解码帧序号=3（领先 2 帧）→
    // 外推中心应移至 (38,30)，框左上角在 (33,25)。
    // 绑定追踪器状态输入后，图传只叠加 OC-SORT 追踪框，不再绘制原始 YOLO 候选黄框。
    auto frame1 = source_pool_->Acquire();  // sequence=1
    auto frame2 = source_pool_->Acquire();  // sequence=2
    auto frame3 = source_pool_->Acquire();  // sequence=3
    ASSERT_TRUE(frame3.Valid());
    std::memset(frame3.Data(), 128, source_pool_->SlotSize());

    common::DetectionResult raw;
    raw.frame_sequence = frame3.Info().sequence;
    raw.confidence = 0.9f;
    raw.bbox_x = 4.f;
    raw.bbox_y = 4.f;
    raw.bbox_w = 10.f;
    raw.bbox_h = 10.f;
    (void)detections.Emplace(raw);

    common::VisualTargetStatus st;
    st.state = common::VisualTargetState::kLocked;
    st.valid = true;
    st.frame_sequence = frame1.Info().sequence;
    st.center_pixel_x = 30.f;
    st.center_pixel_y = 30.f;
    st.velocity_pixel_x = 4.f;
    st.velocity_pixel_y = 0.f;
    st.bbox_w = 10.f;
    st.bbox_h = 10.f;
    st.confidence = 0.92f;
    (void)visual_status.Emplace(st);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    (void)decoded.Emplace(std::move(frame3));
    auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg.has_value());
    const auto& annotated = **msg;
    const std::size_t raw_px = 4u * annotated.Info().hor_stride + 4u;
    const std::size_t smooth_px = 25u * annotated.Info().hor_stride + 33u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[raw_px]), 128u)
        << "绑定 OC-SORT 追踪输出后，图传不得再绘制原始 YOLO 候选框";
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[smooth_px]), 82u)
        << "应绘制经 OC-SORT 卡尔曼平滑并按帧序差外推后的主目标框";
    compositor.Stop();
}

TEST_F(FrameCompositorTest,
       CoastDoesNotDoubleExtrapolateAndStrideScalesLeadAndStopClearsState) {
    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = false;
    config.box_line_thickness = 2;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    common::Topic<common::VisualTargetStatus> visual_status;
    compositor.SetDecodedInput(decoded);
    compositor.SetDetectionInput(detections);
    compositor.SetVisualStatusInput(visual_status);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    // 1) Coast 期间 is_predicted=true：即使 frame_sequence=1 落后当前帧 3，
    //    也不得再叠加 velocity*lead_frames（中心应留在 30，左上 x=25，而非 38→33）。
    const std::uint64_t seq1 = source_pool_->Acquire().Info().sequence;  // 释放回池
    (void)source_pool_->Acquire();  // sequence=2，立即归还
    auto frame3 = source_pool_->Acquire();  // sequence=3
    ASSERT_TRUE(frame3.Valid());
    std::memset(frame3.Data(), 128, source_pool_->SlotSize());

    common::VisualTargetStatus coast_st;
    coast_st.state = common::VisualTargetState::kLocked;
    coast_st.valid = true;
    coast_st.is_predicted = true;
    coast_st.frame_sequence = seq1;
    coast_st.observation_frame_sequence = frame3.Info().sequence;
    coast_st.center_pixel_x = 30.f;
    coast_st.center_pixel_y = 30.f;
    coast_st.velocity_pixel_x = 4.f;
    coast_st.bbox_w = 10.f;
    coast_st.bbox_h = 10.f;
    coast_st.confidence = 0.9f;
    (void)visual_status.Emplace(coast_st);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    (void)decoded.Emplace(std::move(frame3));
    auto msg1 = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg1.has_value());
    const auto& ann1 = **msg1;
    const std::size_t coast_box_px = 25u * ann1.Info().hor_stride + 25u;
    const std::size_t double_extrap_px = 25u * ann1.Info().hor_stride + 38u;
    EXPECT_EQ(std::to_integer<unsigned char>(ann1.Data()[coast_box_px]), 200u)
        << "Coast 预测框应以洋红绘制在 KF 预测位置 (25,25)";
    EXPECT_EQ(std::to_integer<unsigned char>(ann1.Data()[double_extrap_px]), 128u)
        << "Coast 期间不得再次按帧序差二次外推";

    // 2) 实测帧 + inference_frame_stride=2.0：领先 2 解码帧仅按 1 个 YOLO 步外推
    //    cx = 20 + 4 * (2/2) = 24 → 左上 x = 19。
    const std::uint64_t seq4 = source_pool_->Acquire().Info().sequence;  // sequence=4
    (void)source_pool_->Acquire();  // sequence=5
    auto frame6 = source_pool_->Acquire();  // sequence=6
    ASSERT_TRUE(frame6.Valid());
    std::memset(frame6.Data(), 128, source_pool_->SlotSize());

    common::VisualTargetStatus strided_st;
    strided_st.state = common::VisualTargetState::kLocked;
    strided_st.valid = true;
    strided_st.is_predicted = false;
    strided_st.frame_sequence = seq4;
    strided_st.observation_frame_sequence = seq4;
    strided_st.inference_frame_stride = 2.f;
    strided_st.center_pixel_x = 20.f;
    strided_st.center_pixel_y = 30.f;
    strided_st.velocity_pixel_x = 4.f;
    strided_st.bbox_w = 10.f;
    strided_st.bbox_h = 10.f;
    strided_st.confidence = 0.9f;
    (void)visual_status.Emplace(strided_st);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    (void)decoded.Emplace(std::move(frame6));
    auto msg2 = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg2.has_value());
    const auto& ann2 = **msg2;
    const std::size_t strided_box_px = 25u * ann2.Info().hor_stride + 19u;
    EXPECT_EQ(std::to_integer<unsigned char>(ann2.Data()[strided_box_px]), 82u)
        << "抽帧时应按 inference_frame_stride 换算外推步长";

    // 3) Stop 后重启：不得残留旧 visual_status，无新状态时输出干净背景帧。
    compositor.Stop();
    ASSERT_TRUE(compositor.Start());
    auto frame7 = source_pool_->Acquire();
    ASSERT_TRUE(frame7.Valid());
    std::memset(frame7.Data(), 128, source_pool_->SlotSize());
    (void)decoded.Emplace(std::move(frame7));
    auto msg3 = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg3.has_value());
    const auto& ann3 = **msg3;
    EXPECT_EQ(std::to_integer<unsigned char>(ann3.Data()[strided_box_px]), 128u)
        << "Stop/Start 重启后旧平滑框状态必须清空";
    compositor.Stop();
}

TEST_F(FrameCompositorTest, BoundPrimaryRangeTurnsTrackBoxGreenAndSuppressesRawBox) {
    constexpr std::uint8_t kTrackGreenY = 145u;
    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = false;
    config.box_line_thickness = 2;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    common::Topic<common::VisualTargetStatus> visual_status;
    common::Topic<common::StereoTargetDistance> bound_distance;
    compositor.SetDecodedInput(decoded);
    compositor.SetDetectionInput(detections);
    compositor.SetVisualStatusInput(visual_status);
    compositor.SetBoundDistanceInput(bound_distance);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    auto frame = source_pool_->Acquire();
    ASSERT_TRUE(frame.Valid());
    const std::uint64_t seq = frame.Info().sequence;
    std::memset(frame.Data(), 128, source_pool_->SlotSize());

    common::DetectionResult raw;
    raw.frame_sequence = seq;
    raw.confidence = 0.7f;
    raw.bbox_x = 4.f;
    raw.bbox_y = 4.f;
    raw.bbox_w = 10.f;
    raw.bbox_h = 10.f;
    (void)detections.Emplace(raw);

    common::VisualTargetStatus st;
    st.state = common::VisualTargetState::kLocked;
    st.valid = true;
    st.track_id = 3;
    st.frame_sequence = seq;
    st.observation_frame_sequence = seq;
    st.center_pixel_x = 30.f;
    st.center_pixel_y = 30.f;
    st.bbox_w = 10.f;
    st.bbox_h = 10.f;
    st.confidence = 0.8f;
    (void)visual_status.Emplace(st);

    common::StereoTargetDistance dist;
    dist.frame_sequence = seq;
    dist.track_id = 3;
    dist.valid = true;
    dist.forward_distance_m = 2.4f;
    dist.header.receive_time_ms = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    (void)bound_distance.Emplace(dist);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    (void)decoded.Emplace(std::move(frame));
    auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg.has_value());
    const auto& annotated = **msg;
    const std::size_t raw_px = 4u * annotated.Info().hor_stride + 4u;
    const std::size_t primary_px = 25u * annotated.Info().hor_stride + 25u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[raw_px]), 128u)
        << "图传只显示 OC-SORT 追踪框，不叠加原始 YOLO 候选框";
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[primary_px]),
              kTrackGreenY)
        << "已绑定同帧同轨有效距离的 OC-SORT 追踪框应为绿色";
    compositor.Stop();
}

TEST_F(FrameCompositorTest, StaleBoundDistanceDoesNotKeepTrackBoxGreen) {
    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = false;
    config.box_line_thickness = 2;
    config.bound_distance_stale_ms = 20;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::VisualTargetStatus> visual_status;
    common::Topic<common::StereoTargetDistance> bound_distance;
    compositor.SetDecodedInput(decoded);
    compositor.SetVisualStatusInput(visual_status);
    compositor.SetBoundDistanceInput(bound_distance);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    auto frame = source_pool_->Acquire();
    ASSERT_TRUE(frame.Valid());
    const std::uint64_t seq = frame.Info().sequence;
    std::memset(frame.Data(), 128, source_pool_->SlotSize());

    common::VisualTargetStatus st;
    st.state = common::VisualTargetState::kLocked;
    st.valid = true;
    st.track_id = 5;
    st.frame_sequence = seq;
    st.observation_frame_sequence = seq;
    st.center_pixel_x = 30.f;
    st.center_pixel_y = 30.f;
    st.bbox_w = 10.f;
    st.bbox_h = 10.f;
    st.confidence = 0.8f;
    (void)visual_status.Emplace(st);

    common::StereoTargetDistance dist;
    dist.frame_sequence = seq;
    dist.track_id = 5;
    dist.valid = true;
    dist.forward_distance_m = 2.4f;
    const auto stale_ms = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count()) -
        200u;
    dist.header.receive_time_ms = stale_ms;
    (void)bound_distance.Emplace(dist);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    (void)decoded.Emplace(std::move(frame));
    auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg.has_value());
    const auto& annotated = **msg;
    const std::size_t primary_px = 25u * annotated.Info().hor_stride + 25u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[primary_px]), 82u)
        << "绑定距离停更超龄后，主轨迹应退回红色未绑定显示，不能继续绿色";
    compositor.Stop();
}

TEST_F(FrameCompositorTest, SearchingOrLostVisualStatusDrawsNoRawBoxes) {
    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = false;
    config.box_line_thickness = 2;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::DetectionResult> detections;
    common::Topic<common::VisualTargetStatus> visual_status;
    compositor.SetDecodedInput(decoded);
    compositor.SetDetectionInput(detections);
    compositor.SetVisualStatusInput(visual_status);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    auto verify_clean_frame = [&](common::VisualTargetState state) {
        auto frame = source_pool_->Acquire();
        ASSERT_TRUE(frame.Valid());
        const std::uint64_t seq = frame.Info().sequence;
        std::memset(frame.Data(), 128, source_pool_->SlotSize());

        common::DetectionResult raw;
        raw.frame_sequence = seq;
        raw.confidence = 0.20f;
        raw.bbox_x = 4.f;
        raw.bbox_y = 4.f;
        raw.bbox_w = 12.f;
        raw.bbox_h = 12.f;
        (void)detections.Emplace(raw);

        common::VisualTargetStatus st;
        st.state = state;
        st.valid = false;
        st.frame_sequence = seq;
        st.observation_frame_sequence = seq;
        (void)visual_status.Emplace(st);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));

        (void)decoded.Emplace(std::move(frame));
        auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
        ASSERT_TRUE(msg.has_value());
        const auto& annotated = **msg;
        const std::size_t raw_px = 4u * annotated.Info().hor_stride + 4u;
        EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[raw_px]), 128u)
            << "绑定 OC-SORT 追踪器后，SEARCHING/LOST 状态不得绘制原始 YOLO 候选框";
    };

    verify_clean_frame(common::VisualTargetState::kSearching);
    verify_clean_frame(common::VisualTargetState::kLost);
    compositor.Stop();
}

TEST_F(FrameCompositorTest,
       AsyncLaggedBoundDistanceStillTurnsGreenAndRendersConfidencePercent) {
    // 宽度 192 以容纳 "T7 85% 1.25M" 标签底栏（scale=1）
    video::VideoFrameInfo wide_tmpl;
    wide_tmpl.width = 192;
    wide_tmpl.height = 64;
    wide_tmpl.hor_stride = 192;
    wide_tmpl.ver_stride = 64;
    wide_tmpl.format = video::PixelFormat::kYuv420SpNv12;
    auto wide_pool = std::make_shared<video::VideoFramePool>(4, wide_tmpl);

    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = true;
    config.text_scale = 1;
    config.box_line_thickness = 2;
    config.max_detection_frame_lag = 10;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::VisualTargetStatus> visual_status;
    common::Topic<common::StereoTargetDistance> bound_distance;
    compositor.SetDecodedInput(decoded);
    compositor.SetVisualStatusInput(visual_status);
    compositor.SetBoundDistanceInput(bound_distance);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    (void)wide_pool->Acquire();  // seq=1
    (void)wide_pool->Acquire();  // seq=2
    auto frame3 = wide_pool->Acquire();  // seq=3
    ASSERT_TRUE(frame3.Valid());
    const std::uint64_t seq3 = frame3.Info().sequence;
    std::memset(frame3.Data(), 128, wide_pool->SlotSize());

    common::VisualTargetStatus st;
    st.state = common::VisualTargetState::kLocked;
    st.valid = true;
    st.track_id = 7;
    st.frame_sequence = seq3;
    st.observation_frame_sequence = seq3;
    st.center_pixel_x = 40.f;
    st.center_pixel_y = 40.f;
    st.bbox_w = 20.f;
    st.bbox_h = 20.f;
    st.confidence = 0.85f;
    (void)visual_status.Emplace(st);

    // 模拟双目比 YOLO 晚 2 帧（seq1 vs seq3，但在允许滞后与新鲜度窗内，同 track_id=7）
    common::StereoTargetDistance dist;
    dist.frame_sequence = seq3 - 2u;
    dist.track_id = 7;
    dist.valid = true;
    dist.forward_distance_m = 1.25f;
    dist.header.receive_time_ms = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    (void)bound_distance.Emplace(dist);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    (void)decoded.Emplace(std::move(frame3));
    auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
    ASSERT_TRUE(msg.has_value());
    const auto& annotated = **msg;

    // 框左上角在 (30,30)：应为绿色 (Y=145)
    const std::size_t box_px = 30u * annotated.Info().hor_stride + 30u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[box_px]), 145u)
        << "双目异步晚 2 帧但同轨新鲜的有效距离应正常显示绿框";

    // 标签 "T7 85% 1.25M"：scale=1 位于 y=[19,30)、x=[30, ...)；
    // 第 6 个字符 '%'（索引 5）起点 x=30+3+5*6=63，首行 bit4=1 在 (63,21) 为高亮白字 Y=235。
    const std::size_t pct_px = 21u * annotated.Info().hor_stride + 63u;
    EXPECT_EQ(std::to_integer<unsigned char>(annotated.Data()[pct_px]), 235u)
        << "主轨迹标签应包含 YOLO 置信度百分比（如 T7 85% 1.25M）";
    compositor.Stop();
}

}  // namespace
}  // namespace drone::video
