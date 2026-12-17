/**
 * @file visual_target_monitor_test.cpp
 * @brief 单目标视觉稳定性判定（VisualTargetMonitor）单元测试
 *
 * 不依赖硬件，直接注入帧级观测验证状态机与线程行为：
 * - 配置校验：非法帧数、周期与平滑系数拒绝构造
 * - 生命周期：未绑定输入时拒绝启动、Start/Stop 幂等、重启复位状态
 * - 锁定：连续检测达到 acquire_lock_frames 进入 LOCKED，之前为 ACQUIRING
 * - 丢失：锁定后短时漏检保持 LOCKED，达到 lost_frames 进入 LOST
 * - 搜索：从未检测时保持 SEARCHING
 * - 观测超时：有观测后流中断判定 LOST（区别于“本帧无目标”）
 * - 多目标候选：按置信度最高者处理并计入错误计数
 * - 摘要静默抑制：无目标期不打印摘要，LOCKED 后恢复（故障排查手册 §19）
 */
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include "../common/log_capture.h"
#include "common/logger.h"
#include "common/topic.h"
#include "common/types.h"
#include "perception/visual_target_monitor.h"

namespace drone::perception {
namespace {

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

common::VisualTargetObservation MakeObservation(uint64_t sequence, bool detected,
                                                float center_x = 100.f,
                                                float center_y = 60.f,
                                                float confidence = 0.9f,
                                                uint32_t candidates = 1) {
    common::VisualTargetObservation observation;
    observation.header.sequence = sequence;
    observation.header.source_time_ms = 1;
    observation.frame_sequence = sequence;
    observation.detected = detected;
    observation.candidate_count = candidates;
    observation.frame_width = 1280;
    observation.frame_height = 720;
    observation.confidence = confidence;
    observation.center_pixel_x = center_x;
    observation.center_pixel_y = center_y;
    observation.bbox_x = center_x - 10.f;
    observation.bbox_y = center_y - 10.f;
    observation.bbox_w = 20.f;
    observation.bbox_h = 20.f;
    return observation;
}

/// 测试用配置：门限小、发布快、不平滑，便于确定性断言。
VisualTargetMonitorConfig MakeConfig() {
    VisualTargetMonitorConfig config;
    config.input_queue_capacity = 32;
    config.publish_interval = std::chrono::milliseconds(10);
    config.observation_timeout = std::chrono::seconds(5);
    config.acquire_lock_frames = 3;
    config.lost_frames = 3;
    config.smoothing_alpha = 1.0;
    return config;
}

class VisualTargetMonitorTest : public testing::Test {
protected:
    void SetUp() override {
        monitor_ = std::make_unique<VisualTargetMonitor>(MakeConfig());
        monitor_->SetInput(observation_topic_);
    }

    void TearDown() override {
        if (monitor_ != nullptr) {
            monitor_->Stop();
        }
    }

    void Publish(const common::VisualTargetObservation& observation) {
        (void)observation_topic_.Publish(
            std::make_shared<const common::VisualTargetObservation>(observation));
    }

    std::unique_ptr<VisualTargetMonitor> monitor_;
    common::Topic<common::VisualTargetObservation> observation_topic_;
};

TEST(VisualTargetMonitorConfigTest, RejectsInvalidValues) {
    VisualTargetMonitorConfig zero_lock;
    zero_lock.acquire_lock_frames = 0;
    EXPECT_THROW(VisualTargetMonitor monitor(zero_lock), std::invalid_argument);

    VisualTargetMonitorConfig zero_lost;
    zero_lost.lost_frames = 0;
    EXPECT_THROW(VisualTargetMonitor monitor(zero_lost), std::invalid_argument);

    VisualTargetMonitorConfig zero_alpha;
    zero_alpha.smoothing_alpha = 0.0;
    EXPECT_THROW(VisualTargetMonitor monitor(zero_alpha), std::invalid_argument);

    VisualTargetMonitorConfig big_alpha;
    big_alpha.smoothing_alpha = 1.5;
    EXPECT_THROW(VisualTargetMonitor monitor(big_alpha), std::invalid_argument);

    VisualTargetMonitorConfig zero_queue;
    zero_queue.input_queue_capacity = 0;
    EXPECT_THROW(VisualTargetMonitor monitor(zero_queue), std::invalid_argument);
}

TEST(VisualTargetMonitorLifecycleTest, StartWithoutInputFails) {
    VisualTargetMonitor monitor(MakeConfig());
    EXPECT_FALSE(monitor.Start());
    EXPECT_FALSE(monitor.IsRunning());
    EXPECT_EQ(monitor.ErrorCount(), 1u);
}

TEST_F(VisualTargetMonitorTest, StartStopIsIdempotent) {
    ASSERT_TRUE(monitor_->Start());
    EXPECT_TRUE(monitor_->IsRunning());
    EXPECT_TRUE(monitor_->Start());  // 幂等
    monitor_->Stop();
    EXPECT_FALSE(monitor_->IsRunning());
    monitor_->Stop();  // 幂等
}

TEST_F(VisualTargetMonitorTest, NeverDetectedStaysSearching) {
    ASSERT_TRUE(monitor_->Start());
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().header.sequence > 0;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kSearching);
    EXPECT_FALSE(monitor_->LastStatus().valid);
    EXPECT_EQ(monitor_->ObservationCount(), 0u);
}

TEST_F(VisualTargetMonitorTest, ConsecutiveDetectionsLockAfterThreshold) {
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true));
    Publish(MakeObservation(2, true));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 2; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kAcquiring;
    }));

    Publish(MakeObservation(3, true));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 3; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    EXPECT_TRUE(monitor_->LastStatus().valid);
    EXPECT_EQ(monitor_->LastStatus().consecutive_detected_frames, 3);
    EXPECT_EQ(monitor_->LastStatus().frame_sequence, 3u);
    EXPECT_EQ(monitor_->LastStatus().frame_width, 1280u);
    EXPECT_EQ(monitor_->LastStatus().frame_height, 720u);
}

TEST_F(VisualTargetMonitorTest, LockedToleratesBriefMissesThenGoesLost) {
    ASSERT_TRUE(monitor_->Start());
    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true));
    }
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 3; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));

    // 短时漏检（未达丢失门限）应继续保持锁定，容忍YOLO偶发漏检。
    Publish(MakeObservation(4, false));
    Publish(MakeObservation(5, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 5; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().consecutive_missed_frames == 2;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kLocked);

    // 达到丢失门限 → LOST。
    Publish(MakeObservation(6, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 6; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLost;
    }));
    EXPECT_FALSE(monitor_->LastStatus().valid);
    EXPECT_EQ(monitor_->LastStatus().consecutive_detected_frames, 0);
}

TEST_F(VisualTargetMonitorTest, MissFromUnlockedGoesBackToSearching) {
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 1; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kAcquiring;
    }));

    // 未锁定时的漏检立即退回 SEARCHING（仍在丢失门限内）。
    Publish(MakeObservation(2, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 2; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kSearching;
    }));
}

TEST(VisualTargetMonitorLifecycleTest, ObservationTimeoutMarksLost) {
    VisualTargetMonitorConfig config = MakeConfig();
    config.observation_timeout = std::chrono::milliseconds(100);
    VisualTargetMonitor monitor(config);
    common::Topic<common::VisualTargetObservation> topic;
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    (void)topic.Publish(
        std::make_shared<const common::VisualTargetObservation>(MakeObservation(1, true)));
    ASSERT_TRUE(WaitFor([&] { return monitor.ObservationCount() == 1; }));

    // 观测流中断超过超时门限 → LOST（区别于“本帧无目标”）。
    EXPECT_TRUE(WaitFor([&] {
        return monitor.LastStatus().state == common::VisualTargetState::kLost;
    }, 2000));
    EXPECT_GT(monitor.ErrorCount(), 0u);
    monitor.Stop();
}

TEST_F(VisualTargetMonitorTest, MultipleCandidatesUseHighestConfidenceAndCountError) {
    ASSERT_TRUE(monitor_->Start());

    // 观测层已按单目标约定给出唯一目标；多候选只作为诊断计数。
    Publish(MakeObservation(1, true, 100.f, 60.f, 0.8f, 3));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 1; }));
    EXPECT_TRUE(WaitFor([this] { return monitor_->ErrorCount() == 1u; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().consecutive_detected_frames == 1;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kAcquiring);
}

TEST_F(VisualTargetMonitorTest, LockedSurvivesSingleMissAndReDetection) {
    // 回归用例：锁定后单帧漏检再恢复，必须继续锁定。
    // 早期实现在漏检后的首个检测帧按 consecutive_detected 重新计门限，
    // 导致“连续检测321帧、漏1帧就掉回 ACQUIRING”的频繁抖动。
    ASSERT_TRUE(monitor_->Start());
    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true));
    }
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 3; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const uint64_t transitions_after_lock = monitor_->StateTransitionCount();

    Publish(MakeObservation(4, false));  // 单帧漏检
    Publish(MakeObservation(5, true));   // 立即恢复检测
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 5; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().consecutive_detected_frames == 1;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kLocked);
    EXPECT_EQ(monitor_->StateTransitionCount(), transitions_after_lock);
}

TEST_F(VisualTargetMonitorTest, CountsOnlyRealStateTransitions) {
    // 计数只反映真实状态变化，而不是逐帧推进，便于通过累计转换数发现检测抖动。
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true));   // ACQUIRING
    Publish(MakeObservation(2, true));   // 仍为 ACQUIRING
    Publish(MakeObservation(3, true));   // LOCKED
    Publish(MakeObservation(4, false));  // 锁定容忍，仍为 LOCKED
    Publish(MakeObservation(5, false));  // 仍为 LOCKED
    Publish(MakeObservation(6, false));  // LOST

    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 6; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLost;
    }));
    EXPECT_EQ(monitor_->StateTransitionCount(), 3u);
}

TEST_F(VisualTargetMonitorTest, RestartResetsStabilityState) {
    ASSERT_TRUE(monitor_->Start());
    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true));
    }
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 3; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));

    monitor_->Stop();
    ASSERT_TRUE(monitor_->Start());

    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kSearching;
    }));
    EXPECT_EQ(monitor_->LastStatus().consecutive_detected_frames, 0);
    EXPECT_EQ(monitor_->LastStatus().consecutive_missed_frames, 0);
    EXPECT_FALSE(monitor_->LastStatus().valid);
}

// ---------------------------------------------------------------------------
// 摘要静默抑制（故障排查手册 §19）：无目标期不重复刷屏；LOCKED 后即使本窗口
// 无检测也照常打印（连续丢失增长是掉锁前兆，必须可观测）。
// ---------------------------------------------------------------------------
TEST(VisualTargetMonitorSummaryTest, SuppressedDuringSilenceResumesWhenLocked) {
    drone::test::LogCapture capture;  // 须在组件启动前构造（见 log_capture.h）
    VisualTargetMonitorConfig config = MakeConfig();
    config.status_log_interval = std::chrono::milliseconds(100);
    config.acquire_lock_frames = 1;    // 单帧检测即锁定
    config.lost_frames = 100;  // 观察期内保持 LOCKED
    VisualTargetMonitor monitor(config);
    common::Topic<common::VisualTargetObservation> topic;
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    // 启动后首个窗口打印一次（确认组件活着），随后清空开始断言。
    ASSERT_TRUE(WaitFor([&capture] { return capture.Count("视觉稳定性摘要") >= 1; }));
    capture.Clear();

    // 静默期（观测照常到达但全部 detected=false）≈4 个窗口：不再打印。
    uint64_t sequence = 1;
    for (int i = 0; i < 20; ++i) {
        (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(
            MakeObservation(sequence++, false)));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_EQ(monitor.LastStatus().state, common::VisualTargetState::kSearching);
    EXPECT_EQ(capture.Count("视觉稳定性摘要"), 0);

    // 目标出现 → 锁定；此后即使窗口内无检测，摘要仍按窗口打印。
    (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(
        MakeObservation(sequence++, true)));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().state == common::VisualTargetState::kLocked;
    }));
    EXPECT_TRUE(WaitFor(
        [&capture] { return capture.Count("视觉稳定性摘要") >= 2; }))
        << "LOCKED 后摘要未恢复打印";
    monitor.Stop();
}

// 回归（P1-01）：
// 1) LOCKED 漏检宽限期内空帧不得推进 frame_sequence，且定时发布不得用 now_ms 伪造新鲜度；
// 2) 进入 LOST 后必须清空平滑器，新目标捕获首帧直接取新坐标，不残留旧目标坐标。
TEST(VisualTargetMonitorTest_P1,
     SmoothingResetsAfterLostAndMissedFrameDoesNotAdvanceSequenceOrFreshness) {
    VisualTargetMonitorConfig config = MakeConfig();
    config.acquire_lock_frames = 2;
    config.lost_frames = 3;
    config.smoothing_alpha = 0.2;
    config.publish_interval = std::chrono::milliseconds(15);

    common::Topic<common::VisualTargetObservation> topic;
    VisualTargetMonitor monitor(config);
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    auto send = [&](const common::VisualTargetObservation& obs) {
        ASSERT_TRUE(
            topic.Publish(
                     std::make_shared<const common::VisualTargetObservation>(obs))
                .accepted);
    };

    // 1) 在 (100, 100) 连续 2 帧检出 → LOCKED，记录 frame_sequence=2 与 last_seen_ms。
    send(MakeObservation(1, true, 100.f, 100.f, 0.9f));
    send(MakeObservation(2, true, 100.f, 100.f, 0.9f));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().state == common::VisualTargetState::kLocked &&
               monitor.LastStatus().frame_sequence == 2u;
    }));
    const uint64_t seen_ms_at_lock = monitor.LastStatus().last_seen_ms;
    ASSERT_GT(seen_ms_at_lock, 0u);
    EXPECT_EQ(monitor.LastStatus().header.receive_time_ms, seen_ms_at_lock);

    // 2) 漏检 1 帧（宽限期内仍保持 LOCKED）并等待多个定时发布周期：
    //    frame_sequence 不得推进到 3，header.receive_time_ms 不得随定时器推进。
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    send(MakeObservation(3, false));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().consecutive_missed_frames == 1;
    }));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    const auto grace_status = monitor.LastStatus();
    EXPECT_EQ(grace_status.state, common::VisualTargetState::kLocked);
    EXPECT_EQ(grace_status.frame_sequence, 2u)
        << "漏检宽限期内空帧不得推进 frame_sequence";
    EXPECT_EQ(grace_status.header.receive_time_ms, seen_ms_at_lock)
        << "定时重发不得用 now_ms 伪造 LOCKED 新鲜度";

    // 3) 再漏检 2 帧进入 LOST，随后在 (1000, 600) 捕获新目标：
    //    首帧不得混入旧目标 100（若未复位会变成 100*0.8 + 1000*0.2 = 280）。
    send(MakeObservation(4, false));
    send(MakeObservation(5, false));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().state == common::VisualTargetState::kLost;
    }));
    send(MakeObservation(6, true, 1000.f, 600.f, 0.95f));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().frame_sequence == 6u;
    }));
    EXPECT_NEAR(monitor.LastStatus().center_pixel_x, 1000.f, 1e-2f)
        << "LOST 后重新捕获新目标首帧必须重置平滑器，不得混入旧目标坐标";
    EXPECT_NEAR(monitor.LastStatus().center_pixel_y, 600.f, 1e-2f);
    monitor.Stop();
}

// 2026-12-04 TargetTracker 接入验证：
// 1) 多目标帧级观测下，主目标锁定后不被远处更高置信度干扰框抢占。
TEST_F(VisualTargetMonitorTest,
       LockedTargetNotHijackedByHigherConfidenceDistractor) {
    ASSERT_TRUE(monitor_->Start());

    auto make_multi = [](uint64_t seq,
                         const std::vector<common::VisualDetectionBox>& boxes) {
        common::VisualTargetObservation obs;
        obs.header.sequence = seq;
        obs.header.source_time_ms = 1;
        obs.frame_sequence = seq;
        obs.frame_width = 1280;
        obs.frame_height = 720;
        obs.candidate_count = static_cast<uint32_t>(boxes.size());
        obs.detections = boxes;
        obs.detected = !boxes.empty();
        if (!boxes.empty()) {
            const auto& b = boxes.front();
            obs.confidence = b.confidence;
            obs.bbox_x = b.x1;
            obs.bbox_y = b.y1;
            obs.bbox_w = b.x2 - b.x1;
            obs.bbox_h = b.y2 - b.y1;
            obs.center_pixel_x = (b.x1 + b.x2) * 0.5f;
            obs.center_pixel_y = (b.y1 + b.y2) * 0.5f;
        }
        return obs;
    };

    const common::VisualDetectionBox target_a{0, 0.75f, 90.f, 90.f, 110.f, 110.f};
    const common::VisualDetectionBox distractor_b{0, 0.99f, 890.f, 490.f, 910.f, 510.f};

    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(make_multi(i, {target_a}));
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const int32_t locked_id = monitor_->LastStatus().track_id;
    ASSERT_GE(locked_id, 0);

    // 第 4 帧同时出现远处高置信度干扰目标 B：主目标必须继续锁定 A。
    Publish(make_multi(4, {distractor_b, target_a}));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 4; }));
    ASSERT_TRUE(WaitFor([this] { return monitor_->LastStatus().frame_sequence == 4u; }));
    const auto status = monitor_->LastStatus();
    EXPECT_EQ(status.state, common::VisualTargetState::kLocked);
    EXPECT_EQ(status.track_id, locked_id);
    EXPECT_FALSE(status.is_predicted);
    EXPECT_TRUE(status.raw_match_valid);
    EXPECT_FLOAT_EQ(status.raw_bbox_x, 90.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_y, 90.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_w, 20.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_h, 20.f);
    EXPECT_NEAR(status.center_pixel_x, 100.f, 5.f);
    EXPECT_NEAR(status.center_pixel_y, 100.f, 5.f);
}

// 2) 运动目标锁定后短时漏检进入 Coast：输出 is_predicted=true 与前向预测位置/速度。
TEST_F(VisualTargetMonitorTest,
       CoastOutputsPredictedPositionAndVelocityDuringBriefMiss) {
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true, 100.f, 200.f, 0.9f));
    Publish(MakeObservation(2, true, 120.f, 200.f, 0.9f));
    Publish(MakeObservation(3, true, 140.f, 200.f, 0.9f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked &&
               monitor_->LastStatus().frame_sequence == 3u;
    }));
    EXPECT_FALSE(monitor_->LastStatus().is_predicted);
    EXPECT_TRUE(monitor_->LastStatus().raw_match_valid);
    EXPECT_FLOAT_EQ(monitor_->LastStatus().raw_bbox_x, 130.f);
    EXPECT_FLOAT_EQ(monitor_->LastStatus().raw_bbox_y, 190.f);
    EXPECT_GT(monitor_->LastStatus().velocity_pixel_x, 5.f);

    // 第 4 帧空检测 → 保持 LOCKED 且进入 Coast（is_predicted=true），中心继续向右外推。
    Publish(MakeObservation(4, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 4; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().consecutive_missed_frames == 1;
    }));
    const auto coast = monitor_->LastStatus();
    EXPECT_EQ(coast.state, common::VisualTargetState::kLocked);
    EXPECT_TRUE(coast.is_predicted);
    EXPECT_FALSE(coast.raw_match_valid)
        << "预测帧没有本帧实测原始框，不得把平滑/外推框当原始框交给测距绑定";
    EXPECT_GT(coast.center_pixel_x, 140.f);
    EXPECT_GT(coast.velocity_pixel_x, 5.f);
    EXPECT_EQ(coast.observation_frame_sequence, 4u);
    EXPECT_GE(coast.last_observation_ms, coast.last_seen_ms);
}

TEST(VisualTargetMonitorImmediatePublishTest,
     PublishesImmediatelyOnObservationAndTracksStrideClassAndCsvColumns) {
    // 回归用例（2026-12-07）：
    // 1) 即使 publish_interval=5000ms，收到观测也必须立即发布，消除 100ms 人为延迟与 10Hz 跳步；
    // 2) 正确输出 inference_frame_stride、class_id、observation_frame_sequence、last_observation_ms；
    // 3) monitor CSV 行列数与 36 列表头严格一致。
    std::ostringstream csv_stream;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(csv_stream);
    auto csv_logger = std::make_shared<spdlog::logger>(
        common::kVisualTelemetryCsvLoggerName, sink);
    csv_logger->set_pattern("%v");
    csv_logger->set_level(spdlog::level::info);
    spdlog::drop(common::kVisualTelemetryCsvLoggerName);
    spdlog::register_logger(csv_logger);
    struct LoggerGuard {
        ~LoggerGuard() {
            spdlog::drop(common::kVisualTelemetryCsvLoggerName);
        }
    } guard;

    VisualTargetMonitorConfig config = MakeConfig();
    config.publish_interval = std::chrono::milliseconds(5000);
    config.acquire_lock_frames = 2;
    VisualTargetMonitor monitor(config);
    common::Topic<common::VisualTargetObservation> topic;
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    auto obs1 = MakeObservation(10, true, 200.f, 150.f, 0.9f);
    obs1.class_id = 1;
    auto obs2 = MakeObservation(12, true, 210.f, 150.f, 0.9f);
    obs2.class_id = 1;
    (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(obs1));
    (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(obs2));

    // 500ms 内即可收到最新状态（远小于 publish_interval=5000ms）
    ASSERT_TRUE(WaitFor(
        [&monitor] {
            return monitor.LastStatus().state == common::VisualTargetState::kLocked &&
                   monitor.LastStatus().frame_sequence == 12u;
        },
        500));
    const auto st = monitor.LastStatus();
    EXPECT_EQ(st.class_id, 1u);
    EXPECT_EQ(st.observation_frame_sequence, 12u);
    EXPECT_GT(st.last_observation_ms, 0u);
    EXPECT_GT(st.inference_frame_stride, 1.0f);
    monitor.Stop();

    auto count_cols = [](const std::string& line) {
        std::size_t count = 1;
        for (char c : line) {
            if (c == ',') ++count;
        }
        return count;
    };
    const std::size_t expected_cols = count_cols(common::kVisualTelemetryCsvHeader);
    ASSERT_EQ(expected_cols, 36u);
    std::istringstream lines(csv_stream.str());
    std::string line;
    int rows = 0;
    while (std::getline(lines, line)) {
        if (line.empty()) continue;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        EXPECT_EQ(count_cols(line), expected_cols) << "monitor CSV 列数不匹配: " << line;
        ++rows;
    }
    EXPECT_GE(rows, 2);
}

}  // namespace
}  // namespace drone::perception
