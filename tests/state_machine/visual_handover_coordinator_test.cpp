/**
 * @file visual_handover_coordinator_test.cpp
 * @brief S5~S7 视觉交接与视觉伺服制导协调器（VisualHandoverCoordinator）
 *        0ms 单元测试 + Stateful PBT。
 */
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "state_machine/visual_handover_coordinator.h"

#include "../common/property_test.h"

namespace drone::state_machine {
namespace {

using namespace std::chrono_literals;
using drone::test::CheckStatefulProperty;
using drone::test::PbtConfig;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

VisualHandoverConfig MakeConfig() {
    VisualHandoverConfig cfg;
    cfg.handover.enter_s6_lock_frames = 3;
    cfg.handover.exit_lost_frames = 3;
    cfg.handover.timeout = 1000ms;
    cfg.handover.distance_lost_ms = 600ms;
    cfg.handover.fow_margin_deg = 5.0;
    cfg.handover.innovation_gate_m = 5.0;
    cfg.visual_stale_ms = 250;
    cfg.distance_stale_ms = 500;
    cfg.intent_valid_for_ms = 300;
    cfg.tracking.camera.image_width = 1280;
    cfg.tracking.camera.image_height = 720;
    cfg.tracking.camera.fx_px = 1000.0;
    cfg.tracking.camera.fy_px = 1000.0;
    cfg.tracking.camera.cx_px = 640.0;
    cfg.tracking.camera.cy_px = 520.0;  // 模拟主点偏下（非对称垂直视场）
    return cfg;
}

common::VisualTargetStatus MakeVisual(common::VisualTargetState st,
                                      uint64_t frame_seq, uint64_t now_ms,
                                      int32_t track_id = 1,
                                      float cx = 640.f, float cy = 360.f) {
    common::VisualTargetStatus v;
    v.header.receive_time_ms = now_ms;
    v.header.source_time_ms = now_ms;
    v.state = st;
    v.frame_sequence = frame_seq;
    v.track_id = track_id;
    v.confidence = 0.9f;
    v.center_pixel_x = cx;
    v.center_pixel_y = cy;
    v.last_observation_ms = now_ms;
    return v;
}

common::StereoTargetDistance MakeDist(float dist_m, bool valid,
                                      uint64_t now_ms, uint32_t track_id = 1) {
    common::StereoTargetDistance d;
    d.header.receive_time_ms = now_ms;
    d.header.source_time_ms = now_ms;
    d.valid = valid;
    d.forward_distance_m = dist_m;
    d.track_id = track_id;
    return d;
}

common::FlightStateSnapshot MakeFlightWithAttitude(uint64_t now_ms) {
    common::FlightStateSnapshot f;
    f.header.receive_time_ms = now_ms;
    f.attitude_valid = true;
    f.roll_rad = 0.f;
    f.pitch_rad = 0.f;
    f.yaw_rad = 0.f;
    return f;
}

TEST(VisualHandoverCoordinatorTest, S5ToS6ToS7AndAsymmetricFovAndTrackSwitch) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());

    // 1. 主点偏下（cy=520）时画面中部 cy=360 在上方视场内，应满足进入判据
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, 1000 + seq * 30, 1));
        coord.OnStereoDistance(MakeDist(8.0f, true, 1000 + seq * 30, 1));
    }
    // 同帧序重发不得重复计数
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 3, 1100, 1));
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 3U);

    // 换轨（track_id 1 -> 2）必须立即作废旧轨道测距，防止沿用旧距离进入 S6
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 4, 1130, 2));
    EXPECT_FALSE(coord.LastValidDistanceFresh(1130));
    // 晚到的旧轨道(track_id=1)测距不得污染新轨道(track_id=2)
    coord.OnStereoDistance(MakeDist(4.0f, true, 1135, 1));
    EXPECT_FALSE(coord.LastValidDistanceFresh(1135));

    // 新轨道(track_id=2)测距到达 → S5→S6→S7
    coord.OnStereoDistance(MakeDist(7.5f, true, 1140, 2));
    auto d_s6 = coord.StepHandover(
        {common::MissionState::kGpsApproach, true, 1.2, 1150});
    EXPECT_EQ(d_s6.action, HandoverStepAction::kEnterVisualHandover);

    // S6 需要再推进一条新 LOCKED 帧才能进 S7
    auto d_stay = coord.StepHandover(
        {common::MissionState::kVisualHandover, true, 1.2, 1170});
    EXPECT_EQ(d_stay.action, HandoverStepAction::kStay);

    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 5, 1200, 2));
    auto d_s7 = coord.StepHandover(
        {common::MissionState::kVisualHandover, true, 1.2, 1200});
    EXPECT_EQ(d_s7.action, HandoverStepAction::kEnterVisualTracking);
}

TEST(VisualHandoverCoordinatorTest, S7ServoFenceClampAndFourExitPaths) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());

    // 先推进到 S7
    for (uint64_t seq = 1; seq <= 4; ++seq) {
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, 1000 + seq * 30, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, 1000 + seq * 30, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1120})
                  .action,
              HandoverStepAction::kEnterVisualHandover);
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 5, 1150, 1));
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1150})
                  .action,
              HandoverStepAction::kEnterVisualTracking);

    // 1. S7 视觉伺服输出 + 围栏贴边悬停限速（<=0.15m/s 清零平移速度）
    auto flight = MakeFlightWithAttitude(1160);
    auto sv_normal = coord.StepVisualServo({&flight, std::nullopt, 0.15, 1160});
    ASSERT_TRUE(sv_normal.intent.has_value());
    EXPECT_TRUE(sv_normal.servo_active);
    EXPECT_TRUE(coord.S7ServoStarted());
    EXPECT_EQ(sv_normal.intent->control_source, 1U);

    auto sv_hold = coord.StepVisualServo({&flight, 0.10, 0.15, 1180});
    ASSERT_TRUE(sv_hold.intent.has_value());
    EXPECT_FLOAT_EQ(sv_hold.intent->target_x, 0.f);
    EXPECT_FLOAT_EQ(sv_hold.intent->target_y, 0.f);
    EXPECT_FLOAT_EQ(sv_hold.intent->target_z, 0.f);

    // 2. 热备份 1Hz 核对：估计断粮只告警，不退出 S7
    EXPECT_TRUE(
        coord.EvaluateHotBackup(common::MissionState::kVisualTracking, false, 1200));
    EXPECT_TRUE(coord.HotBackupStarved());

    // 3. 测距连续失效满 600ms → 退出 S7 回 S5
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 6, 1300, 1));
    coord.OnStereoDistance(MakeDist(0.f, false, 1300, 1));
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualTracking, true, 1.0, 1300})
                  .action,
              HandoverStepAction::kStay);
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 7, 1950, 1));
    auto d_exit = coord.StepHandover(
        {common::MissionState::kVisualTracking, true, 1.0, 1950});
    EXPECT_EQ(d_exit.action, HandoverStepAction::kFallbackToGpsApproach);
    EXPECT_FALSE(coord.S7ServoStarted());
    EXPECT_FALSE(coord.ServoIntentActive());
}

TEST(VisualHandoverCoordinatorTest, S7ServoNotStartedTimeoutAndStaleVisionExit) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());

    for (uint64_t seq = 1; seq <= 3; ++seq) {
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, 1000 + seq * 30, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, 1000 + seq * 30, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1100})
                  .action,
              HandoverStepAction::kEnterVisualHandover);
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 4, 1130, 1));
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1130})
                  .action,
              HandoverStepAction::kEnterVisualTracking);

    // 视觉持续推进且测距正常，但一直没有有效伺服意图 → 超 1000ms 回退 S5
    uint64_t t = 1230;
    for (uint64_t seq = 5; seq <= 15; ++seq, t += 100) {
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, t, 1));
        auto dec = coord.StepHandover(
            {common::MissionState::kVisualTracking, true, 1.0, t});
        if (dec.action == HandoverStepAction::kFallbackToGpsApproach) {
            EXPECT_GE(t - 1130, 1000U);
            return;
        }
    }
    FAIL() << "S7 伺服未启动超 handover.timeout 后未回退 S5";
}

struct VisualAction {
    int kind = 0;  // 0=locked, 1=lost, 2=acquiring, 3=dist_ok, 4=dist_bad, 5=step_servo
    int32_t track_id = 1;
    float cx = 640.f;
    float cy = 360.f;
    float dist_m = 6.f;
    bool fresh_est = true;
    double innov_m = 1.0;
    std::optional<double> fence_cap;
    uint64_t dt_ms = 50;
};

TEST(VisualHandoverCoordinatorTest, StatefulPbtSafetyInvariants) {
    ScopedLogMute mute;
    const auto vcfg = MakeConfig();
    PbtConfig pbt;
    pbt.trials = 150;
    pbt.max_steps = 60;

    auto gen = [](std::mt19937_64& rng) {
        std::uniform_int_distribution<int> kind_d(0, 5);
        std::uniform_int_distribution<int32_t> tid_d(1, 3);
        std::uniform_real_distribution<float> cx_d(50.f, 1230.f);
        std::uniform_real_distribution<float> cy_d(50.f, 670.f);
        std::uniform_real_distribution<float> dist_d(1.f, 18.f);
        std::bernoulli_distribution est_d(0.8);
        std::uniform_real_distribution<double> innov_d(0.0, 8.0);
        std::uniform_int_distribution<int> cap_pick(0, 3);
        std::uniform_real_distribution<double> cap_d(0.05, 5.0);
        std::uniform_int_distribution<uint64_t> dt_d(20, 350);
        VisualAction a;
        a.kind = kind_d(rng);
        a.track_id = tid_d(rng);
        a.cx = cx_d(rng);
        a.cy = cy_d(rng);
        a.dist_m = dist_d(rng);
        a.fresh_est = est_d(rng);
        a.innov_m = innov_d(rng);
        if (cap_pick(rng) == 0) {
            a.fence_cap = cap_d(rng);
        }
        a.dt_ms = dt_d(rng);
        return a;
    };

    auto run = [&](const std::vector<VisualAction>& actions)
        -> std::optional<std::string> {
        VisualHandoverCoordinator coord(vcfg);
        common::MissionState state = common::MissionState::kGpsApproach;
        uint64_t now_ms = 1000;
        uint64_t seq = 0;

        for (size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;

            if (a.kind == 0) {
                coord.OnVisualStatus(MakeVisual(
                    common::VisualTargetState::kLocked, ++seq, now_ms,
                    a.track_id, a.cx, a.cy));
            } else if (a.kind == 1) {
                coord.OnVisualStatus(MakeVisual(
                    common::VisualTargetState::kLost, seq, now_ms, a.track_id,
                    a.cx, a.cy));
            } else if (a.kind == 2) {
                coord.OnVisualStatus(MakeVisual(
                    common::VisualTargetState::kAcquiring, ++seq, now_ms,
                    a.track_id, a.cx, a.cy));
            } else if (a.kind == 3) {
                coord.OnStereoDistance(
                    MakeDist(a.dist_m, true, now_ms,
                             static_cast<uint32_t>(a.track_id)));
            } else if (a.kind == 4) {
                coord.OnStereoDistance(
                    MakeDist(0.f, false, now_ms,
                             static_cast<uint32_t>(a.track_id)));
            }

            const auto dec =
                coord.StepHandover({state, a.fresh_est, a.innov_m, now_ms});

            // 不变量 1：无新鲜估计或创新超限时绝不允许从 S5 进入 S6
            if (dec.action == HandoverStepAction::kEnterVisualHandover) {
                if (!a.fresh_est || a.innov_m > vcfg.handover.innovation_gate_m ||
                    coord.ConsecutiveLockFrames() <
                        vcfg.handover.enter_s6_lock_frames) {
                    return "步骤 " + std::to_string(i) +
                           ": 不满足进入门禁却违规进入 S6";
                }
                state = common::MissionState::kVisualHandover;
            } else if (dec.action == HandoverStepAction::kEnterVisualTracking) {
                state = common::MissionState::kVisualTracking;
            } else if (dec.action ==
                       HandoverStepAction::kFallbackToGpsApproach) {
                // 不变量 2：回退 S5 时必须清空伺服启动与活跃标志
                if (coord.S7ServoStarted() || coord.ServoIntentActive() ||
                    coord.ConsecutiveLockFrames() != 0) {
                    return "步骤 " + std::to_string(i) +
                           ": 回退 S5 后交接段状态未清零";
                }
                state = common::MissionState::kGpsApproach;
            }

            if (state == common::MissionState::kVisualTracking &&
                a.kind == 5) {
                auto flight = MakeFlightWithAttitude(now_ms);
                const auto sv =
                    coord.StepVisualServo({&flight, a.fence_cap, 0.15, now_ms});
                // 不变量 3：贴边悬停限速（<=0.15m/s）下平移速度必须严格为 0
                if (sv.intent.has_value() && a.fence_cap.has_value() &&
                    *a.fence_cap <= 0.15) {
                    if (sv.intent->target_x != 0.f ||
                        sv.intent->target_y != 0.f ||
                        sv.intent->target_z != 0.f) {
                        return "步骤 " + std::to_string(i) +
                               ": 围栏贴边悬停限速下未清零视觉伺服平移速度";
                    }
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const VisualAction& a) {
        std::ostringstream oss;
        oss << "Act(k=" << a.kind << ", tid=" << a.track_id
            << ", est=" << a.fresh_est << ", inn=" << a.innov_m
            << ", dt=" << a.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty(
        "VisualHandoverCoordinator 换轨隔离/S5-S7门禁/围栏限速不变量", pbt, gen,
        run, fmt);
}

}  // namespace
}  // namespace drone::state_machine
