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

TEST_F(FrameCompositorTest, LowConfidenceOrTinyTrackedBoxIsNotOverlaid) {
    CompositorConfig config;
    config.pool_capacity = 4;
    config.draw_text = false;
    config.box_line_thickness = 2;
    FrameCompositor compositor(config);

    common::Topic<video::FrameHandle> decoded;
    common::Topic<common::VisualTargetStatus> visual_status;
    compositor.SetDecodedInput(decoded);
    compositor.SetVisualStatusInput(visual_status);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    auto verify = [&](float conf, float w, float h, bool expect_drawn) {
        auto frame = source_pool_->Acquire();
        ASSERT_TRUE(frame.Valid());
        const std::uint64_t seq = frame.Info().sequence;
        std::memset(frame.Data(), 128, source_pool_->SlotSize());
        common::VisualTargetStatus st;
        st.state = common::VisualTargetState::kLocked;
        st.valid = true;
        st.track_id = 9;
        st.frame_sequence = seq;
        st.observation_frame_sequence = seq;
        st.center_pixel_x = 40.f;
        st.center_pixel_y = 32.f;
        st.bbox_w = w;
        st.bbox_h = h;
        st.confidence = conf;
        st.raw_match_valid = true;
        st.raw_bbox_w = w;
        st.raw_bbox_h = h;
        (void)visual_status.Emplace(st);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        (void)decoded.Emplace(std::move(frame));
        auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(1000));
        ASSERT_TRUE(msg.has_value());
        const auto& annotated = **msg;
        const std::size_t x0 = static_cast<std::size_t>(40.f - w * 0.5f);
        const std::size_t y0 = static_cast<std::size_t>(32.f - h * 0.5f);
        const std::size_t px = y0 * annotated.Info().hor_stride + x0;
        const auto y = std::to_integer<unsigned char>(annotated.Data()[px]);
        if (expect_drawn) {
            EXPECT_EQ(y, 82u) << "高置信足够尺寸框应按主目标红色框绘制";
        } else {
            EXPECT_EQ(y, 128u) << "低置信/极小框不得在图传上画成锁定框";
        }
    };

    verify(0.20f, 20.f, 20.f, false);  // 低置信（BYTE 续命/背景误锁）
    verify(0.80f, 6.f, 6.f, false);    // 框短边 <10px（天空小框）
    verify(0.80f, 20.f, 20.f, true);   // 正常目标仍绘制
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

/// 构造指定布局的 NV12 输入池：hor_stride 可与 width 不同，用于验证逐行拷贝。
std::shared_ptr<video::VideoFramePool> MakeNv12Pool(std::uint32_t width,
                                                     std::uint32_t height,
                                                     std::uint32_t hor_stride) {
    video::VideoFrameInfo tmpl;
    tmpl.width = width;
    tmpl.height = height;
    tmpl.hor_stride = hor_stride;
    tmpl.ver_stride = height;
    tmpl.format = video::PixelFormat::kYuv420SpNv12;
    return std::make_shared<video::VideoFramePool>(2, tmpl);
}

/// 按行写入可校验的 NV12 图案（Y 与 UV 使用不同公式），行尾对齐填充一并初始化为
/// 已知值，方便断言输出按新的 stride/高度重新排布。
void FillNv12Pattern(std::byte* data, std::uint32_t height,
                     std::uint32_t hor_stride) {
    for (std::uint32_t y = 0; y < height; ++y) {
        for (std::uint32_t x = 0; x < hor_stride; ++x) {
            data[static_cast<std::size_t>(y) * hor_stride + x] =
                static_cast<std::byte>((y * 3u + x + 1u) & 0xFFu);
        }
    }
    std::byte* uv = data + static_cast<std::size_t>(hor_stride) * height;
    for (std::uint32_t y = 0; y < height / 2; ++y) {
        for (std::uint32_t x = 0; x < hor_stride; ++x) {
            uv[static_cast<std::size_t>(y) * hor_stride + x] =
                static_cast<std::byte>((y * 5u + x + 7u) & 0xFFu);
        }
    }
}

/// 统计输出帧中与期望图案不符的像素数（覆盖 Y 平面有效宽与 UV 平面整个半平面）。
std::uint32_t CountNv12PatternMismatches(const std::byte* data,
                                         std::uint32_t width,
                                         std::uint32_t height,
                                         std::uint32_t hor_stride) {
    std::uint32_t mismatches = 0;
    for (std::uint32_t y = 0; y < height; ++y) {
        for (std::uint32_t x = 0; x < width; ++x) {
            if (data[static_cast<std::size_t>(y) * hor_stride + x] !=
                static_cast<std::byte>((y * 3u + x + 1u) & 0xFFu)) {
                ++mismatches;
            }
        }
    }
    const std::byte* uv = data + static_cast<std::size_t>(hor_stride) * height;
    for (std::uint32_t y = 0; y < height / 2; ++y) {
        for (std::uint32_t x = 0; x < width; ++x) {
            if (uv[static_cast<std::size_t>(y) * hor_stride + x] !=
                static_cast<std::byte>((y * 5u + x + 7u) & 0xFFu)) {
                ++mismatches;
            }
        }
    }
    return mismatches;
}

TEST(FrameCompositorResizeTest, RebuildsOutputPoolAndCopiesWithNewLayout) {
    // pool_capacity=1：旧实现复用旧池时容量/stride 均按旧尺寸，放大分辨率会越界写。
    CompositorConfig config;
    config.pool_capacity = 1;
    config.draw_text = false;
    FrameCompositor compositor(config);
    common::Topic<video::FrameHandle> decoded;
    compositor.SetDecodedInput(decoded);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    struct ResizeCase {
        std::uint32_t width;
        std::uint32_t height;
        std::uint32_t source_stride;
    };
    // 依次覆盖原尺寸 → 加宽减高（源 stride 还有行尾对齐）→ 同尺寸复用 → 加大高度 →
    // 缩回宽扁尺寸；不同分辨率之间必须重建输出池。
    const ResizeCase cases[] = {
        {64, 64, 64},   {256, 96, 320}, {256, 96, 320},
        {256, 256, 256}, {256, 96, 320},
    };
    std::uint32_t last_width = 0;
    std::uint32_t last_height = 0;
    std::uint64_t expected_output_sequence = 0;
    std::uint64_t expected_annotated = 0;
    for (const auto& c : cases) {
        const bool resolution_changed =
            c.width != last_width || c.height != last_height;
        if (last_width != 0 && !resolution_changed) {
            // 同尺寸复用同一输出池：槽位序号在池内递增（若每帧重建会回到 0）。
            ++expected_output_sequence;
        } else {
            expected_output_sequence = 0;
        }

        auto source_pool = MakeNv12Pool(c.width, c.height, c.source_stride);
        auto frame = source_pool->Acquire();
        ASSERT_TRUE(frame.Valid());
        FillNv12Pattern(frame.Data(), c.height, c.source_stride);
        ASSERT_TRUE(decoded.Emplace(std::move(frame)).accepted);

        auto msg = out_sub.WaitTakeFor(std::chrono::milliseconds(3000));
        ASSERT_TRUE(msg.has_value())
            << "分辨率切换后应产出标注帧: " << c.width << "x" << c.height;
        ++expected_annotated;
        // 发布在计数递增前完成，等到计数追上再核对，避免读取时序抖动。
        ASSERT_TRUE(WaitFor([&compositor, expected_annotated] {
            return compositor.AnnotatedCount() == expected_annotated;
        }, 1000));
        const auto& out = **msg;
        ASSERT_TRUE(out.Valid());
        const auto& info = out.Info();
        const std::uint32_t expected_stride =
            (c.width + config.stride_alignment - 1u) /
            config.stride_alignment * config.stride_alignment;
        EXPECT_EQ(info.width, c.width);
        EXPECT_EQ(info.height, c.height);
        EXPECT_EQ(info.ver_stride, c.height);
        EXPECT_EQ(info.hor_stride, expected_stride);
        EXPECT_EQ(info.format, video::PixelFormat::kYuv420SpNv12);
        EXPECT_EQ(info.sequence, expected_output_sequence)
            << "同分辨率应复用输出池，仅分辨率变化时重建";
        EXPECT_GE(out.Capacity(), static_cast<std::size_t>(expected_stride) *
                                      (c.height + c.height / 2u));
        // 按新 stride/高度逐像素核对 Y 与 UV 平面，确认真实拷贝布局已切换。
        EXPECT_EQ(CountNv12PatternMismatches(out.Data(), c.width, c.height,
                                             expected_stride),
                  0u)
            << "输出内容/stride 与输入 分辨率=" << c.width << "x" << c.height
            << " 源stride=" << c.source_stride << " 不一致";
        last_width = c.width;
        last_height = c.height;
    }
    compositor.Stop();
}

TEST(FrameCompositorResizeTest, KeepsOldPoolAliveViaInflightFrameAfterResize) {
    CompositorConfig config;
    config.pool_capacity = 1;
    config.draw_text = false;
    FrameCompositor compositor(config);
    common::Topic<video::FrameHandle> decoded;
    compositor.SetDecodedInput(decoded);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(4);
    ASSERT_TRUE(compositor.Start());

    auto small_pool = MakeNv12Pool(64, 64, 64);
    auto small_frame = small_pool->Acquire();
    ASSERT_TRUE(small_frame.Valid());
    FillNv12Pattern(small_frame.Data(), 64, 64);
    ASSERT_TRUE(decoded.Emplace(std::move(small_frame)).accepted);
    auto small_msg = out_sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(small_msg.has_value());
    // 故意持有旧分辨率输出句柄不释放：输出池容量为 1，若不重建新池，大尺寸帧将
    // 因旧池无空闲槽位被丢弃；同时验证旧池由在途句柄保活。
    auto held_small = *small_msg;
    ASSERT_TRUE(held_small->Valid());
    ASSERT_EQ(held_small->Info().width, 64u);

    auto large_pool = MakeNv12Pool(256, 96, 256);
    auto large_frame = large_pool->Acquire();
    ASSERT_TRUE(large_frame.Valid());
    FillNv12Pattern(large_frame.Data(), 96, 256);
    ASSERT_TRUE(decoded.Emplace(std::move(large_frame)).accepted);
    auto large_msg = out_sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(large_msg.has_value())
        << "分辨率变化必须重建新输出池，不能被旧池在途句柄阻塞";
    const auto& large_out = **large_msg;
    EXPECT_EQ(large_out.Info().width, 256u);
    EXPECT_EQ(large_out.Info().height, 96u);
    EXPECT_EQ(CountNv12PatternMismatches(large_out.Data(), 256, 96,
                                         large_out.Info().hor_stride),
              0u);
    // 旧池仍被 held_small 保活：旧句柄与像素内容都不得被释放/改写。
    ASSERT_TRUE(held_small->Valid());
    EXPECT_EQ(held_small->Info().width, 64u);
    EXPECT_EQ(held_small->Info().height, 64u);
    EXPECT_EQ(CountNv12PatternMismatches(held_small->Data(), 64, 64,
                                         held_small->Info().hor_stride),
              0u);
    held_small.reset();
    compositor.Stop();
}

TEST(FrameCompositorResizeTest, RejectsSourceFrameWithInsufficientBuffer) {
    CompositorConfig config;
    config.pool_capacity = 1;
    FrameCompositor compositor(config);
    common::Topic<video::FrameHandle> decoded;
    compositor.SetDecodedInput(decoded);
    auto out_sub = compositor.AnnotatedOutput().Subscribe(2);
    ASSERT_TRUE(compositor.Start());

    // 元数据声称 64x64 NV12，但实际缓冲只有 Y 平面大小（UV 半平面缺失）。
    video::VideoFrameInfo info;
    info.width = 64;
    info.height = 64;
    info.hor_stride = 64;
    info.ver_stride = 64;
    info.format = video::PixelFormat::kYuv420SpNv12;
    auto storage = std::make_unique<std::byte[]>(64u * 64u);
    auto buffer = std::make_shared<video::FrameBuffer>(
        info, storage.get(), 64u * 64u, nullptr, 0);
    (void)decoded.Emplace(video::FrameHandle(std::move(buffer)));

    EXPECT_TRUE(WaitFor([&compositor] { return compositor.ErrorCount() == 1; },
                        1000));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(compositor.AnnotatedCount(), 0u);
    EXPECT_EQ(out_sub.PendingCount(), 0u);
    compositor.Stop();
}

}  // namespace
}  // namespace drone::video
