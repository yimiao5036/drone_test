/**
 * @file visual_target_monitor_test.cpp
 * @brief 基于 OC-SORT 的视觉目标追踪与稳定性判定（VisualTargetMonitor）单元测试
 *
 * 不依赖硬件，直接注入帧级观测验证状态机、OC-SORT 锁定/BYTE/Coasting 与线程行为：
 * - 配置校验：非法 OC-SORT / Lock / Adapter / 周期与队列参数拒绝构造
 * - 生命周期：未绑定输入时拒绝启动、Start/Stop 幂等、重启复位状态
 * - 锁定：连续检测创建 + min_hits 命中进入 LOCKED，之前为 ACQUIRING
 * - BYTE 低分续命：已锁定目标置信度落入 [low_det_thresh, det_thresh) 持续保持 LOCKED
 * - 丢失与 Coasting：锁定后短时漏检进入 LOCKED+is_predicted=true（外推位置与像素速度、
 *   raw_match_valid=false、不推进 frame_sequence/last_seen_ms），超过 max_lost_frames 进入 LOST
 * - 抗抢占：锁定主目标后不被远处更高置信度干扰框抢占
 * - 观测超时：有观测后流中断判定 LOST
 * - 摘要静默抑制与即时发布 / 43 列遥测 CSV 对齐
 * - 时间戳语义：每帧覆盖 capture/e2e（缺失即 0）、观测超时清 0
 */
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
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
                                                float center_x = 640.f,
                                                float center_y = 360.f,
                                                float confidence = 0.9f,
                                                uint32_t candidates = 1,
                                                uint32_t class_id = 0) {
    common::VisualTargetObservation observation;
    observation.header.sequence = sequence;
    observation.header.source_time_ms = 1;
    observation.frame_sequence = sequence;
    observation.detected = detected;
    observation.class_id = class_id;
    observation.candidate_count = detected ? candidates : 0u;
    observation.frame_width = 1280;
    observation.frame_height = 720;
    observation.confidence = confidence;
    observation.center_pixel_x = center_x;
    observation.center_pixel_y = center_y;
    observation.bbox_x = center_x - 20.f;
    observation.bbox_y = center_y - 20.f;
    observation.bbox_w = 40.f;
    observation.bbox_h = 40.f;
    return observation;
}

common::VisualTargetObservation MakeSizedObservation(
    uint64_t sequence, bool detected, float center_x, float center_y,
    float box_w, float box_h, float confidence = 0.9f) {
    common::VisualTargetObservation observation =
        MakeObservation(sequence, detected, center_x, center_y, confidence);
    observation.bbox_x = center_x - 0.5f * box_w;
    observation.bbox_y = center_y - 0.5f * box_h;
    observation.bbox_w = box_w;
    observation.bbox_h = box_h;
    return observation;
}

/// 测试用配置：min_hits=3（连续 3 帧高分即锁定）、max_lost_frames=2（第 3 帧丢失进入 LOST）。
VisualTargetMonitorConfig MakeConfig() {
    VisualTargetMonitorConfig config;
    config.input_queue_capacity = 32;
    config.publish_interval = std::chrono::milliseconds(10);
    config.observation_timeout = std::chrono::seconds(5);
    config.ocsort.min_hits = 3;
    config.ocsort.max_age = 15;
    config.lock.max_lost_frames = 2;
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
    VisualTargetMonitorConfig bad_hits;
    bad_hits.ocsort.min_hits = 0;
    EXPECT_THROW(VisualTargetMonitor monitor(bad_hits), std::invalid_argument);

    VisualTargetMonitorConfig bad_lost;
    bad_lost.lock.max_lost_frames = -1;
    EXPECT_THROW(VisualTargetMonitor monitor(bad_lost), std::invalid_argument);

    VisualTargetMonitorConfig bad_byte;
    bad_byte.ocsort.use_byte = true;
    bad_byte.ocsort.det_thresh = 0.45;
    bad_byte.ocsort.low_det_thresh = 0.50;
    EXPECT_THROW(VisualTargetMonitor monitor(bad_byte), std::invalid_argument);

    VisualTargetMonitorConfig bad_adapter;
    bad_adapter.adapter.target_class_id = -2;
    EXPECT_THROW(VisualTargetMonitor monitor(bad_adapter), std::invalid_argument);

    VisualTargetMonitorConfig zero_queue;
    zero_queue.input_queue_capacity = 0;
    EXPECT_THROW(VisualTargetMonitor monitor(zero_queue), std::invalid_argument);

    VisualTargetMonitorConfig bad_gate;
    bad_gate.ocsort.gate_max_center_mahalanobis_sq = 0.0;
    EXPECT_THROW(VisualTargetMonitor monitor(bad_gate), std::invalid_argument);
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
    EXPECT_TRUE(monitor_->Start());
    monitor_->Stop();
    EXPECT_FALSE(monitor_->IsRunning());
    monitor_->Stop();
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

TEST_F(VisualTargetMonitorTest, ConsecutiveDetectionsLockAfterMinHits) {
    ASSERT_TRUE(monitor_->Start());

    // min_hits=2：第 1 帧建轨、第 2 帧 hit_streak=1 → ACQUIRING；第 3 帧 mature → LOCKED。
    Publish(MakeObservation(1, true));
    Publish(MakeObservation(2, true));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 2; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kAcquiring;
    }));
    EXPECT_FALSE(monitor_->LastStatus().valid);

    Publish(MakeObservation(3, true));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 3; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const auto st = monitor_->LastStatus();
    EXPECT_TRUE(st.valid);
    EXPECT_FALSE(st.is_predicted);
    EXPECT_EQ(st.track_id, 1);
    EXPECT_TRUE(st.raw_match_valid);
    EXPECT_EQ(st.frame_sequence, 3u);
    EXPECT_EQ(st.frame_width, 1280u);
    EXPECT_EQ(st.frame_height, 720u);
}

TEST_F(VisualTargetMonitorTest, PropagatesCaptureTimestampAndE2eLatency) {
    ASSERT_TRUE(monitor_->Start());
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        auto observation = MakeObservation(seq, true);
        observation.header.source_time_ms = 12345;
        observation.e2e_latency_ms = 42.5f;
        Publish(observation);
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state ==
               common::VisualTargetState::kLocked;
    }));
    const auto st = monitor_->LastStatus();
    EXPECT_EQ(st.capture_time_ms, 12345u);
    EXPECT_FLOAT_EQ(st.e2e_latency_ms, 42.5f);
}

TEST_F(VisualTargetMonitorTest, ByteLowScoreKeepsLockedWithoutCoasting) {
    ASSERT_TRUE(monitor_->Start());
    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true, 640.f, 360.f, 0.85f));
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const int32_t locked_id = monitor_->LastStatus().track_id;

    // 置信度骤降到 0.18（低于 det_thresh=0.45 但 >= low_det_thresh=0.10）：
    // BYTE 二次关联应继续维持同一 ID 的 LOCKED 实测态，不掉进 Coasting。
    Publish(MakeObservation(4, true, 642.f, 360.f, 0.18f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().frame_sequence == 4u;
    }));
    const auto st = monitor_->LastStatus();
    EXPECT_EQ(st.state, common::VisualTargetState::kLocked);
    EXPECT_EQ(st.track_id, locked_id);
    EXPECT_FALSE(st.is_predicted);
    EXPECT_TRUE(st.raw_match_valid);
    EXPECT_NEAR(st.confidence, 0.18f, 1e-3f);
}

TEST_F(VisualTargetMonitorTest, LockedToleratesBriefMissesThenGoesLost) {
    ASSERT_TRUE(monitor_->Start());
    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true));
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));

    // 连续 2 帧漏检（<= max_lost_frames=2）：保持 LOCKED + is_predicted=true（COASTING）。
    Publish(MakeObservation(4, false));
    Publish(MakeObservation(5, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 5; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().consecutive_missed_frames == 2;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kLocked);
    EXPECT_TRUE(monitor_->LastStatus().is_predicted);
    EXPECT_FALSE(monitor_->LastStatus().raw_match_valid);

    // 第 3 帧漏检（> max_lost_frames=2）→ 超时进入 LOST。
    Publish(MakeObservation(6, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 6; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLost;
    }));
    EXPECT_FALSE(monitor_->LastStatus().valid);
    EXPECT_EQ(monitor_->LastStatus().track_id, -1);
    EXPECT_EQ(monitor_->LastStatus().consecutive_detected_frames, 0);
}

TEST_F(VisualTargetMonitorTest, MissFromUnlockedGoesBackToSearching) {
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 1; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kAcquiring;
    }));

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

    EXPECT_TRUE(WaitFor([&] {
        return monitor.LastStatus().state == common::VisualTargetState::kLost;
    }, 2000));
    EXPECT_GT(monitor.ErrorCount(), 0u);
    monitor.Stop();
}

TEST_F(VisualTargetMonitorTest, MultipleCandidatesCountErrorAndStayAcquiring) {
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true, 640.f, 360.f, 0.8f, 3));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 1; }));
    EXPECT_TRUE(WaitFor([this] { return monitor_->ErrorCount() == 1u; }));
    EXPECT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kAcquiring;
    }));
}

TEST_F(VisualTargetMonitorTest, LockedSurvivesBriefMissAndReconnectsWithSameId) {
    // 回归 0049：min_hits=3 锁定时，短时漏检 1 帧后只要 1 帧实测（含 BYTE 低分 0.18）
    // 即立刻恢复实测 LOCKED（is_predicted=false, raw_match_valid=true），无需重凑 3 帧。
    VisualTargetMonitorConfig config = MakeConfig();
    config.ocsort.min_hits = 3;
    config.lock.max_lost_frames = 4;
    monitor_->Stop();
    monitor_ = std::make_unique<VisualTargetMonitor>(config);
    monitor_->SetInput(observation_topic_);
    ASSERT_TRUE(monitor_->Start());

    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true, 640.f, 360.f, 0.85f));
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const int32_t locked_id = monitor_->LastStatus().track_id;
    const uint64_t transitions_after_lock = monitor_->StateTransitionCount();

    Publish(MakeObservation(4, false));  // 漏检进入 Coasting（仍为 LOCKED）
    ASSERT_TRUE(WaitFor([this] { return monitor_->LastStatus().is_predicted; }));

    // 单帧 BYTE 低分命中 → 当帧立即恢复实测 LOCKED + raw_match_valid=true
    Publish(MakeObservation(5, true, 642.f, 360.f, 0.18f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().frame_sequence == 5u;
    }));
    const auto st = monitor_->LastStatus();
    EXPECT_EQ(st.state, common::VisualTargetState::kLocked);
    EXPECT_EQ(st.track_id, locked_id);
    EXPECT_FALSE(st.is_predicted);
    EXPECT_TRUE(st.raw_match_valid);
    EXPECT_EQ(monitor_->StateTransitionCount(), transitions_after_lock);
}

TEST_F(VisualTargetMonitorTest, CountsOnlyRealStateTransitions) {
    ASSERT_TRUE(monitor_->Start());

    Publish(MakeObservation(1, true));   // SEARCHING -> ACQUIRING (1)
    Publish(MakeObservation(2, true));   // ACQUIRING
    Publish(MakeObservation(3, true));   // ACQUIRING -> LOCKED (2)
    Publish(MakeObservation(4, false));  // LOCKED (Coasting 1)
    Publish(MakeObservation(5, false));  // LOCKED (Coasting 2)
    Publish(MakeObservation(6, false));  // LOCKED -> LOST (3)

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

TEST(VisualTargetMonitorSummaryTest, SuppressedDuringSilenceResumesWhenLocked) {
    drone::test::LogCapture capture;
    VisualTargetMonitorConfig config = MakeConfig();
    config.status_log_interval = std::chrono::milliseconds(100);
    config.ocsort.min_hits = 1;
    config.lock.max_lost_frames = 100;
    VisualTargetMonitor monitor(config);
    common::Topic<common::VisualTargetObservation> topic;
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    ASSERT_TRUE(WaitFor([&capture] { return capture.Count("视觉稳定性摘要") >= 1; }));
    capture.Clear();

    uint64_t sequence = 1;
    for (int i = 0; i < 20; ++i) {
        (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(
            MakeObservation(sequence++, false)));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_EQ(monitor.LastStatus().state, common::VisualTargetState::kSearching);
    EXPECT_EQ(capture.Count("视觉稳定性摘要"), 0);

    (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(
        MakeObservation(sequence++, true)));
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
// 2) 进入 LOST 后新位置捕获新目标（新轨道 ID），坐标直接取新目标，不残留旧目标坐标。
TEST(VisualTargetMonitorTest_P1,
     NewTargetAfterLostHasNoOldResidueAndCoastingDoesNotAdvanceFreshness) {
    VisualTargetMonitorConfig config = MakeConfig();
    config.ocsort.min_hits = 2;
    config.lock.max_lost_frames = 2;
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

    send(MakeObservation(1, true, 100.f, 100.f, 0.9f));
    send(MakeObservation(2, true, 100.f, 100.f, 0.9f));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().state == common::VisualTargetState::kLocked &&
               monitor.LastStatus().frame_sequence == 2u;
    }));
    const uint64_t seen_ms_at_lock = monitor.LastStatus().last_seen_ms;
    const int32_t old_track_id = monitor.LastStatus().track_id;
    ASSERT_GT(seen_ms_at_lock, 0u);
    EXPECT_EQ(monitor.LastStatus().header.receive_time_ms, seen_ms_at_lock);

    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    send(MakeObservation(3, false));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().consecutive_missed_frames == 1;
    }));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    const auto grace_status = monitor.LastStatus();
    EXPECT_EQ(grace_status.state, common::VisualTargetState::kLocked);
    EXPECT_TRUE(grace_status.is_predicted);
    EXPECT_EQ(grace_status.frame_sequence, 2u)
        << "漏检宽限期内空帧不得推进 frame_sequence";
    EXPECT_EQ(grace_status.header.receive_time_ms, seen_ms_at_lock)
        << "定时重发不得用 now_ms 伪造 LOCKED 新鲜度";

    // 再漏检 2 帧超时进入 LOST，随后在 (1000, 600) 捕获新目标。
    send(MakeObservation(4, false));
    send(MakeObservation(5, false));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().state == common::VisualTargetState::kLost;
    }));
    send(MakeObservation(6, true, 1000.f, 600.f, 0.95f));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().frame_sequence == 6u;
    }));
    EXPECT_NE(monitor.LastStatus().track_id, old_track_id);
    EXPECT_NEAR(monitor.LastStatus().center_pixel_x, 1000.f, 1e-2f)
        << "LOST 后捕获新目标首帧不得混入旧目标坐标";
    EXPECT_NEAR(monitor.LastStatus().center_pixel_y, 600.f, 1e-2f);
    monitor.Stop();
}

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

    const common::VisualDetectionBox target_a{0, 0.75f, 90.f, 90.f, 130.f, 130.f};
    const common::VisualDetectionBox distractor_b{0, 0.99f, 890.f, 490.f, 930.f, 530.f};

    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(make_multi(i, {target_a}));
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const int32_t locked_id = monitor_->LastStatus().track_id;
    ASSERT_GE(locked_id, 1);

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
    EXPECT_FLOAT_EQ(status.raw_bbox_w, 40.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_h, 40.f);
    EXPECT_NEAR(status.center_pixel_x, 110.f, 5.f);
    EXPECT_NEAR(status.center_pixel_y, 110.f, 5.f);
}

TEST_F(VisualTargetMonitorTest,
       SingleFrameLargeMisassociationCoastsLockedTargetWithoutKfJump) {
    ASSERT_TRUE(monitor_->Start());

    // 160x160 框：+55/-35 跳变与原预测框 IoU≈0.345 > 0.2，旧逻辑会直接更新 KF。
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        Publish(MakeSizedObservation(seq, true, 640.f, 360.f, 160.f, 160.f,
                                     0.9f));
    }
    ASSERT_TRUE(WaitFor([this] {
        const auto status = monitor_->LastStatus();
        return status.state == common::VisualTargetState::kLocked &&
               status.frame_sequence == 3u;
    }));
    const auto before = monitor_->LastStatus();
    const int32_t original_id = before.track_id;
    ASSERT_EQ(original_id, 1);
    const uint64_t transitions_after_lock = monitor_->StateTransitionCount();

    // 第 4 帧单帧大误关联：锁定轨迹必须保持 Coast 预测（is_predicted=true,
    // raw_match_valid=false），state_box 中心不得被拉到 (695,325)。
    Publish(MakeSizedObservation(4, true, 695.f, 325.f, 160.f, 160.f, 0.9f));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 4; }));
    ASSERT_TRUE(WaitFor([this] { return monitor_->LastStatus().is_predicted; }));
    auto status = monitor_->LastStatus();
    EXPECT_EQ(status.state, common::VisualTargetState::kLocked);
    EXPECT_TRUE(status.is_predicted);
    EXPECT_FALSE(status.raw_match_valid);
    EXPECT_EQ(status.track_id, original_id);
    EXPECT_EQ(status.frame_sequence, 3u);
    EXPECT_NEAR(status.center_pixel_x, before.center_pixel_x, 1.f);
    EXPECT_NEAR(status.center_pixel_y, before.center_pixel_y, 1.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_x, 0.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_y, 0.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_w, 0.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_h, 0.f);

    // 第 5 帧真观测回到原位：同 ID 恢复实测 LOCKED，raw_match_valid 与原始框
    // 重新对应当前帧真实检测框，供双目同框绑定。
    Publish(MakeSizedObservation(5, true, 640.f, 360.f, 160.f, 160.f, 0.9f));
    ASSERT_TRUE(WaitFor([this] {
        const auto latest = monitor_->LastStatus();
        return latest.frame_sequence == 5u && latest.raw_match_valid;
    }));
    status = monitor_->LastStatus();
    EXPECT_EQ(status.state, common::VisualTargetState::kLocked);
    EXPECT_FALSE(status.is_predicted);
    EXPECT_TRUE(status.raw_match_valid);
    EXPECT_EQ(status.track_id, original_id);
    EXPECT_FLOAT_EQ(status.raw_bbox_x, 560.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_y, 280.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_w, 160.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_h, 160.f);
    EXPECT_NEAR(status.center_pixel_x, 640.f, 1.f);
    EXPECT_NEAR(status.center_pixel_y, 360.f, 1.f);
    EXPECT_NEAR(status.velocity_pixel_x, 0.f, 1.f);
    EXPECT_NEAR(status.velocity_pixel_y, 0.f, 1.f);
    EXPECT_EQ(monitor_->StateTransitionCount(), transitions_after_lock);
}

TEST_F(VisualTargetMonitorTest,
       SustainedFastManeuverFormsNewTrackAndRelocksAtNewPosition) {
    ASSERT_TRUE(monitor_->Start());

    for (uint64_t seq = 1; seq <= 3; ++seq) {
        Publish(MakeSizedObservation(seq, true, 640.f, 360.f, 160.f, 160.f,
                                     0.9f));
    }
    ASSERT_TRUE(WaitFor([this] {
        const auto status = monitor_->LastStatus();
        return status.state == common::VisualTargetState::kLocked &&
               status.frame_sequence == 3u;
    }));
    const int32_t original_id = monitor_->LastStatus().track_id;

    // 第 4~7 帧目标持续出现在 +55/-35 新位置：单帧门控先让它形成新轨迹，
    // 连续命中 min_hits=3 帧确认后，锁定状态机在宽限期超时后重新锁定新位置。
    for (uint64_t seq = 4; seq <= 7; ++seq) {
        Publish(MakeSizedObservation(seq, true, 695.f, 325.f, 160.f, 160.f,
                                     0.9f));
    }
    ASSERT_TRUE(WaitFor(
        [this] {
            const auto status = monitor_->LastStatus();
            return status.frame_sequence == 7u &&
                   status.state == common::VisualTargetState::kLocked &&
                   status.raw_match_valid;
        },
        3000));
    const auto status = monitor_->LastStatus();
    EXPECT_EQ(status.state, common::VisualTargetState::kLocked);
    EXPECT_FALSE(status.is_predicted);
    EXPECT_TRUE(status.raw_match_valid);
    EXPECT_NE(status.track_id, original_id);
    EXPECT_GE(status.track_id, 2);
    EXPECT_FLOAT_EQ(status.raw_bbox_x, 615.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_y, 245.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_w, 160.f);
    EXPECT_FLOAT_EQ(status.raw_bbox_h, 160.f);
    EXPECT_NEAR(status.center_pixel_x, 695.f, 3.f);
    EXPECT_NEAR(status.center_pixel_y, 325.f, 3.f);
}

TEST_F(VisualTargetMonitorTest,
       CoastOutputsPredictedPositionAndPixelVelocityDuringBriefMiss) {
    ASSERT_TRUE(monitor_->Start());

    // 框宽 40px、每帧右移 10px（相邻帧 IoU = 30/50 = 0.6 > 0.2），确保稳定关联与建立正向速度。
    Publish(MakeObservation(1, true, 100.f, 200.f, 0.9f));
    Publish(MakeObservation(2, true, 110.f, 200.f, 0.9f));
    Publish(MakeObservation(3, true, 120.f, 200.f, 0.9f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked &&
               monitor_->LastStatus().frame_sequence == 3u;
    }));
    EXPECT_FALSE(monitor_->LastStatus().is_predicted);
    EXPECT_TRUE(monitor_->LastStatus().raw_match_valid);
    EXPECT_FLOAT_EQ(monitor_->LastStatus().raw_bbox_x, 100.f);
    EXPECT_FLOAT_EQ(monitor_->LastStatus().raw_bbox_y, 180.f);
    EXPECT_GT(monitor_->LastStatus().velocity_pixel_x, 3.f);

    // 第 4 帧空检测 → 保持 LOCKED 且进入 Coasting（is_predicted=true），中心继续向右外推。
    Publish(MakeObservation(4, false));
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 4; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().consecutive_missed_frames == 1;
    }));
    const auto coast = monitor_->LastStatus();
    EXPECT_EQ(coast.state, common::VisualTargetState::kLocked);
    EXPECT_TRUE(coast.is_predicted);
    EXPECT_FALSE(coast.raw_match_valid)
        << "预测帧没有本帧实测原始框，不得把外推框当原始框交给测距绑定";
    EXPECT_GT(coast.center_pixel_x, 120.f);
    EXPECT_GT(coast.velocity_pixel_x, 3.f);
    EXPECT_EQ(coast.observation_frame_sequence, 4u);
    EXPECT_GE(coast.last_observation_ms, coast.last_seen_ms);
}

TEST(VisualTargetMonitorImmediatePublishTest,
     PublishesImmediatelyOnObservationAndTracksStrideClassAndCsvColumns) {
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
    config.ocsort.min_hits = 2;
    config.adapter.target_class_id = -1;  // 允许任意类别透传 class_id
    VisualTargetMonitor monitor(config);
    common::Topic<common::VisualTargetObservation> topic;
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    auto obs1 = MakeObservation(10, true, 200.f, 150.f, 0.9f, 1, 1);
    auto obs2 = MakeObservation(12, true, 205.f, 150.f, 0.9f, 1, 1);
    (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(obs1));
    (void)topic.Publish(std::make_shared<const common::VisualTargetObservation>(obs2));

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
    ASSERT_EQ(expected_cols, 43u);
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

TEST_F(VisualTargetMonitorTest, OruPreservesTrackIdAfterTimeoutLostWithinMaxAge) {
    // 默认测试夹具：min_hits=3、max_lost_frames=2、max_age=15。
    // 目标锁定后连续漏检超过 max_lost_frames 进入 LOST，但在 max_age 窗口内重新出现时，
    // 由于进入 LOST 不粗暴重置 OcSort，ORU 应沿用原 track_id 经 ACQUIRING 重新进入 LOCKED，
    // 且 ACQUIRING 的连续检测计数为当前 hit_streak（不再误用累计 hits）。
    ASSERT_TRUE(monitor_->Start());

    for (uint64_t i = 1; i <= 3; ++i) {
        Publish(MakeObservation(i, true, 640.f, 360.f, 0.85f));
    }
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLocked;
    }));
    const int32_t original_id = monitor_->LastStatus().track_id;
    ASSERT_EQ(original_id, 1);

    // 连续漏检 4 帧（> max_lost_frames=2，但远小于 max_age=15）→ 进入 LOST。
    for (uint64_t i = 4; i <= 7; ++i) {
        Publish(MakeObservation(i, false));
    }
    ASSERT_TRUE(WaitFor([this] { return monitor_->ObservationCount() == 7; }));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().state == common::VisualTargetState::kLost;
    }));
    EXPECT_EQ(monitor_->LastStatus().track_id, -1);

    // 目标在原位附近重现：前 2 帧通过 ORU 回到原轨迹（ACQUIRING，hit_streak=1,2），
    // 第 3 帧达到 min_hits=3 重新进入 LOCKED 且 track_id 保持不变。
    Publish(MakeObservation(8, true, 642.f, 360.f, 0.85f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().frame_sequence == 8u;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kAcquiring);
    EXPECT_EQ(monitor_->LastStatus().track_id, original_id);
    EXPECT_EQ(monitor_->LastStatus().consecutive_detected_frames, 1);

    Publish(MakeObservation(9, true, 643.f, 360.f, 0.85f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().frame_sequence == 9u;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kAcquiring);
    EXPECT_EQ(monitor_->LastStatus().track_id, original_id);
    EXPECT_EQ(monitor_->LastStatus().consecutive_detected_frames, 2);

    Publish(MakeObservation(10, true, 644.f, 360.f, 0.85f));
    ASSERT_TRUE(WaitFor([this] {
        return monitor_->LastStatus().frame_sequence == 10u;
    }));
    EXPECT_EQ(monitor_->LastStatus().state, common::VisualTargetState::kLocked);
    EXPECT_EQ(monitor_->LastStatus().track_id, original_id);
    EXPECT_FALSE(monitor_->LastStatus().is_predicted);
}

TEST_F(VisualTargetMonitorTest, TimestampFieldsDoNotReusePreviousFrameValues) {
    ASSERT_TRUE(monitor_->Start());

    auto with_ts = MakeObservation(1, true, 640.f, 360.f, 0.9f);
    with_ts.header.source_time_ms = 12345;
    with_ts.e2e_latency_ms = 42.0f;
    Publish(with_ts);
    ASSERT_TRUE(WaitFor([this] {
        const auto status = monitor_->LastStatus();
        return status.frame_sequence == 1u &&
               status.capture_time_ms == 12345u &&
               status.e2e_latency_ms == 42.0f;
    }));

    // 下一帧没有采集时间戳、延迟为负：必须归 0，不能沿用上一帧的 12345/42。
    auto no_ts = MakeObservation(2, true, 642.f, 360.f, 0.9f);
    no_ts.header.source_time_ms = 0;
    no_ts.e2e_latency_ms = -1.0f;
    Publish(no_ts);
    ASSERT_TRUE(WaitFor([this] {
        const auto status = monitor_->LastStatus();
        return status.frame_sequence == 2u && status.capture_time_ms == 0u &&
               status.e2e_latency_ms == 0.0f;
    }));

    // 延迟为 NaN 同样按非法处理为 0。
    auto nan_delay = MakeObservation(3, true, 644.f, 360.f, 0.9f);
    nan_delay.header.source_time_ms = 0;
    nan_delay.e2e_latency_ms = std::numeric_limits<float>::quiet_NaN();
    Publish(nan_delay);
    ASSERT_TRUE(WaitFor([this] {
        const auto status = monitor_->LastStatus();
        return status.frame_sequence == 3u && status.capture_time_ms == 0u &&
               status.e2e_latency_ms == 0.0f;
    }));
}

TEST(VisualTargetMonitorTimeoutTimestampTest,
     ObservationTimeoutClearsCaptureAndLatencyFields) {
    VisualTargetMonitorConfig config = MakeConfig();
    config.publish_interval = std::chrono::milliseconds(5);
    config.observation_timeout = std::chrono::milliseconds(250);
    VisualTargetMonitor monitor(config);
    common::Topic<common::VisualTargetObservation> topic;
    monitor.SetInput(topic);
    ASSERT_TRUE(monitor.Start());

    auto obs = MakeObservation(1, true, 640.f, 360.f, 0.9f);
    obs.header.source_time_ms = 12345;
    obs.e2e_latency_ms = 42.0f;
    (void)topic.Publish(
        std::make_shared<const common::VisualTargetObservation>(obs));
    ASSERT_TRUE(WaitFor([&monitor] {
        return monitor.LastStatus().capture_time_ms == 12345u &&
               monitor.LastStatus().e2e_latency_ms == 42.0f;
    }));

    ASSERT_TRUE(WaitFor([&monitor] {
        const auto status = monitor.LastStatus();
        return status.state == common::VisualTargetState::kLost &&
               status.capture_time_ms == 0u && status.e2e_latency_ms == 0.0f;
    }));
    monitor.Stop();
}

}  // namespace
}  // namespace drone::perception
