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
    cfg.handover.enter_s6_range_window_frames = 5;
    cfg.handover.enter_s6_range_min_valid_frames = 3;
    cfg.handover.s6_revoke_grace = 150ms;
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
                                      float cx = 640.f, float cy = 360.f,
                                      float confidence = 0.9f) {
    common::VisualTargetStatus v;
    v.header.receive_time_ms = now_ms;
    v.header.source_time_ms = now_ms;
    v.state = st;
    v.frame_sequence = frame_seq;
    v.track_id = track_id;
    v.confidence = confidence;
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
    f.attitude_time_valid = true;
    f.attitude_time_ms = now_ms;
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
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 1U);
    // 晚到的旧轨道(track_id=1)测距不得污染新轨道(track_id=2)
    coord.OnStereoDistance(MakeDist(4.0f, true, 1135, 1));
    EXPECT_FALSE(coord.LastValidDistanceFresh(1135));
    EXPECT_FALSE(coord.RangeWindowSatisfied(1135));

    // 新轨道(track_id=2)需要重新攒足连续锁定与测距时间窗 → S5→S6→S7
    coord.OnStereoDistance(MakeDist(7.5f, true, 1131, 2));
    for (uint64_t seq = 5; seq <= 6; ++seq) {
        const uint64_t t = 1130 + (seq - 4) * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 2));
        coord.OnStereoDistance(MakeDist(7.5f, true, t + 1, 2));
    }
    auto d_s6 = coord.StepHandover(
        {common::MissionState::kGpsApproach, true, 1.2, 1210});
    EXPECT_EQ(d_s6.action, HandoverStepAction::kEnterVisualHandover);

    // S6 需要再推进一条新 LOCKED 帧才能进 S7
    auto d_stay = coord.StepHandover(
        {common::MissionState::kVisualHandover, true, 1.2, 1220});
    EXPECT_EQ(d_stay.action, HandoverStepAction::kStay);

    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 7, 1250, 2));
    coord.OnStereoDistance(MakeDist(7.4f, true, 1251, 2));
    auto d_s7 = coord.StepHandover(
        {common::MissionState::kVisualHandover, true, 1.2, 1260});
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

// 2026-12-24 安全回归（0044 复盘）：全程仅 1 帧有效 raw_range（0.725m）时，
// 即使 YOLO 已连续锁定 10 帧，也不得靠单帧/旧有效距离缓存进入 S6/S7。
TEST(VisualHandoverCoordinatorTest, SingleValidRangeCannotUnlockHandover) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    uint64_t t = 1000;
    for (uint64_t seq = 1; seq <= 10; ++seq, t += 30) {
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1, 740.f, 300.f));
        const bool valid = (seq == 5);  // 全程只有 1 帧有效且仅 0.725m
        coord.OnStereoDistance(MakeDist(valid ? 0.725f : 0.f, valid, t + 1, 1));
    }
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 10U);
    EXPECT_FALSE(coord.RangeWindowSatisfied(t + 10));
    const auto dec = coord.StepHandover(
        {common::MissionState::kGpsApproach, true, 0.5, t + 10});
    EXPECT_EQ(dec.action, HandoverStepAction::kStay);
}

// 2026-12-24 安全回归：
// 1) 过期旧窗口（> enter_s6_range_window_max_age）不得被单帧假近距借壳激活；
// 2) 窗口内距离剧烈跳变（如 0.8m↔7.5m 天空杂波）不得满足可信测距窗口。
TEST(VisualHandoverCoordinatorTest,
     RangeWindowRejectsStaleSamplesAndWildJumpingDistances) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());

    // 1) t=1000..1120 攒满 5 帧正常测距（窗口满足）
    uint64_t t = 1000;
    for (uint64_t seq = 1; seq <= 5; ++seq, t += 30) {
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        seq, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(5.0f, true, t + 1, 1));
    }
    ASSERT_TRUE(coord.RangeWindowSatisfied(t + 10));

    // 静音 2 秒（> enter_s6_range_window_max_age=1000ms），旧窗口必须过期失效；
    // 此时突来 1 帧 0.725m 假近距绝不能借旧窗口打开 S6！
    const uint64_t stale_t = t + 2000;
    coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked, 6,
                                    stale_t, 1, 740.f, 300.f));
    coord.OnStereoDistance(MakeDist(0.725f, true, stale_t + 1, 1));
    EXPECT_EQ(coord.ConsistentRangeFrameCount(stale_t + 5), 1U);
    EXPECT_FALSE(coord.RangeWindowSatisfied(stale_t + 5));
    EXPECT_EQ(coord.StepHandover({common::MissionState::kGpsApproach, true,
                                  0.5, stale_t + 5})
                  .action,
              HandoverStepAction::kStay);

    // 2) 新轨道：5 帧全部 valid=true 但 0.8m↔7.5m 剧烈乱跳 → 一致链只有 1 帧，必须拒绝
    const float wild_dists[5] = {0.8f, 7.5f, 1.0f, 7.2f, 0.9f};
    uint64_t wt = stale_t + 100;
    for (int i = 0; i < 5; ++i, wt += 30) {
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        10 + static_cast<uint64_t>(i), wt, 2,
                                        740.f, 300.f));
        coord.OnStereoDistance(MakeDist(wild_dists[i], true, wt + 1, 2));
    }
    EXPECT_EQ(coord.ConsistentRangeFrameCount(wt + 5), 1U);
    EXPECT_FALSE(coord.RangeWindowSatisfied(wt + 5));
    EXPECT_EQ(coord.StepHandover({common::MissionState::kGpsApproach, true,
                                  0.5, wt + 5})
                  .action,
              HandoverStepAction::kStay);
}

// 2026-12-24 安全回归：尚无任何双目测距到达时直接换轨（track_id 1→2），
// 也必须立刻清空连续锁定计数，不得白嫖旧目标的锁定帧数。
TEST(VisualHandoverCoordinatorTest,
     TrackSwitchWithoutDistanceResetsConsecutiveLockFrames) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    uint64_t t = 1000;
    for (uint64_t seq = 1; seq <= 5; ++seq, t += 30) {
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        seq, t, /*track_id=*/1, 740.f, 300.f));
    }
    ASSERT_EQ(coord.ConsecutiveLockFrames(), 5U);

    // 未收到过任何双目测距，直接切换到 track_id=2
    t += 30;
    coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked, 6, t,
                                    /*track_id=*/2, 740.f, 300.f));
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 1U);
}

// 2026-12-24 平滑性回归：67% 间歇有效双目（30Hz 下 valid, valid, invalid 循环）
// 在健康窗口内必须经短时微桥接平滑过渡，不出现单帧丢测距即把 vx/vz 砸零的锯齿顿挫。
TEST(VisualHandoverCoordinatorTest,
     S7IntermittentValidStream67PctBridgesSmoothlyWithoutChatter) {
    ScopedLogMute mute;
    auto cfg = MakeConfig();
    cfg.tracking.distance.d_exp_m = 2.0;
    cfg.tracking.distance.kp = 1.0;
    VisualHandoverCoordinator coord(cfg);
    auto flight = MakeFlightWithAttitude(1000);
    uint64_t t = 1000;
    uint64_t seq = 1;
    // 先稳定攒满 5 帧有效测距
    for (int i = 0; i < 5; ++i) {
        t += 33;
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        seq++, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    // 随后 15 帧模拟 67% 有效率（每 3 帧掉 1 帧无效，单帧间隔 33ms <= 150ms 桥接窗）
    int zero_slams = 0;
    for (int i = 0; i < 15; ++i) {
        t += 33;
        const bool valid = (i % 3 != 2);
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        seq++, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(
            MakeDist(valid ? 6.0f : 0.f, valid, t + 1, 1));
        flight.header.receive_time_ms = t + 5;
        flight.attitude_time_ms = t + 5;
        auto sv = coord.StepVisualServo({&flight, std::nullopt, 0.15, t + 5});
        ASSERT_TRUE(sv.intent.has_value());
        EXPECT_TRUE(coord.RangeWindowSatisfied(t + 5));
        if (std::fabs(sv.intent->target_z) < 1e-4f ||
            std::fabs(sv.intent->target_x) < 1e-4f) {
            ++zero_slams;
        }
    }
    EXPECT_EQ(zero_slams, 0)
        << "67% 间歇有效健康窗口内不应出现单帧丢测距即归零的锯齿顿挫";
}

// S6 交接验证期：单帧测距抖动允许宽限内留在 S6；恢复后可继续进 S7。
TEST(VisualHandoverCoordinatorTest, S6ToleratesSingleRangeDropoutThenRecovers) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        const uint64_t t = 1000 + seq * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(6.0f, true, t, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1110})
                  .action,
              HandoverStepAction::kEnterVisualHandover);

    // 单帧测距无效：150ms 宽限内不撤销交接
    coord.OnStereoDistance(MakeDist(0.f, false, 1120, 1));
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1130})
                  .action,
              HandoverStepAction::kStay);
    // 测距恢复 + 新 LOCKED 帧 → 验证通过进入 S7
    coord.OnStereoDistance(MakeDist(6.0f, true, 1140, 1));
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 4, 1140, 1, 740.f, 300.f));
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1150})
                  .action,
              HandoverStepAction::kEnterVisualTracking);
}

TEST(VisualHandoverCoordinatorTest, S6ContinuesUntilRevokeGraceThenFallsBack) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        const uint64_t t = 1000 + seq * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(6.0f, true, t, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1110})
                  .action,
              HandoverStepAction::kEnterVisualHandover);
    coord.OnStereoDistance(MakeDist(0.f, false, 1120, 1));
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1130})
                  .action,
              HandoverStepAction::kStay);
    // 宽限 150ms 到期（1130 起算，1290 达 160ms），且仍在 S6 超时之前 → 回退
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1290})
                  .action,
              HandoverStepAction::kFallbackToGpsApproach);
}

TEST(VisualHandoverCoordinatorTest, S5LowConfidenceMeasuredFramesCountAndEnterS6) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    // BYTE 低分续命的非预测 LOCKED 帧属于实测锁定，仍应累计连锁并允许进入 S6。
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        const uint64_t t = 1000 + seq * 30;
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked, seq,
                                        t, 1, 640.f, 360.f, 0.16f));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 3U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1110})
                  .action,
              HandoverStepAction::kEnterVisualHandover);
}

TEST(VisualHandoverCoordinatorTest, S6LowConfidenceMeasuredFrameStillVerifies) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        const uint64_t t = 1000 + seq * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1110})
                  .action,
              HandoverStepAction::kEnterVisualHandover);

    // 进入 S6 后置信度跌到 0.16，但仍是新实测帧且测距/创新合格：
    // 应继续视为实测锁定并完成 S6→S7 验证，不因低分续命回退 S5。
    coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked, 4,
                                    1140, 1, 640.f, 360.f, 0.16f));
    coord.OnStereoDistance(MakeDist(6.0f, true, 1141, 1));
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 4U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1150})
                  .action,
              HandoverStepAction::kEnterVisualTracking);
}

TEST(VisualHandoverCoordinatorTest, PredictedFramesBreakMeasuredLockStreak) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    auto feed_real = [&](uint64_t seq, uint64_t t) {
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked, seq,
                                        t, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    };
    feed_real(1, 1030);
    feed_real(2, 1060);
    // 预测（Coast）帧不计数且打断连续实测链；即使前一帧刚实测锁定也不行。
    auto coast = MakeVisual(common::VisualTargetState::kLocked, 2, 1090, 1);
    coast.is_predicted = true;
    coord.OnVisualStatus(coast);
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 0U);
    EXPECT_FALSE(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1095})
                      .action == HandoverStepAction::kEnterVisualHandover);

    // 预测后重新攒连续实测：2 帧（<3）仍不得进入 S6，测距窗口本身已满足。
    feed_real(3, 1120);
    feed_real(4, 1150);
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 2U);
    ASSERT_TRUE(coord.RangeWindowSatisfied(1155));
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1155})
                  .action,
              HandoverStepAction::kStay);

    // 第 3 帧连续实测后才满足 enter_s6_lock_frames=3。
    feed_real(5, 1180);
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 3U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1185})
                  .action,
              HandoverStepAction::kEnterVisualHandover);
}

TEST(VisualHandoverCoordinatorTest, S6PredictedFrameThenMeasuredStillVerifies) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        const uint64_t t = 1000 + seq * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1095})
                  .action,
              HandoverStepAction::kEnterVisualHandover);

    // S6 验证期内一帧 Coast：保持判据不接受预测帧，宽限内留在 S6。
    auto coast = MakeVisual(common::VisualTargetState::kLocked, 3, 1125, 1);
    coast.is_predicted = true;
    coord.OnVisualStatus(coast);
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 0U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1130})
                  .action,
              HandoverStepAction::kStay);

    // 下一帧恢复实测锁定：预测帧没有破坏同一轨道的交接验证，允许进入 S7。
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kLocked, 4, 1160, 1));
    coord.OnStereoDistance(MakeDist(5.9f, true, 1161, 1));
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 1U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1165})
                  .action,
              HandoverStepAction::kEnterVisualTracking);
}

TEST(VisualHandoverCoordinatorTest, S6NonLockedFrameThenMeasuredStillVerifies) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        const uint64_t t = 1000 + seq * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1095})
                  .action,
              HandoverStepAction::kEnterVisualHandover);

    // S6 验证期内一帧非 LOCKED（如短暂 ACQUIRING）：宽限内留在 S6，
    // 同时连续实测链与 S6 验证基线一起清零。
    coord.OnVisualStatus(
        MakeVisual(common::VisualTargetState::kAcquiring, 4, 1125, 1));
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 0U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1130})
                  .action,
              HandoverStepAction::kStay);

    // 恢复后重新攒够连续实测帧与测距窗口（3/5），应直接完成 S6→S7，
    // 不能再受打断前基线影响而额外等待。
    for (uint64_t seq = 5; seq <= 7; ++seq) {
        const uint64_t t = 1140 + (seq - 5) * 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    EXPECT_EQ(coord.ConsecutiveLockFrames(), 3U);
    EXPECT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1210})
                  .action,
              HandoverStepAction::kEnterVisualTracking);
}

TEST(VisualHandoverCoordinatorTest, StricterFovMarginRejectsEdgeTarget) {
    HandoverInputs in;
    in.visual.state = common::VisualTargetState::kLocked;
    in.visual.confidence = 0.9f;
    in.distance_valid = true;
    in.distance_fresh = true;
    in.innovation_distance_m = 1.0;
    in.fow_half_left_deg = 30.0;
    in.fow_half_right_deg = 30.0;
    in.fow_half_up_deg = 20.0;
    in.fow_half_down_deg = 20.0;
    in.los_azimuth_deg = -24.0;  // 距左边界 6°：旧 5° 余量放行，新 8° 余量拒绝
    config::HandoverConfig old_cfg;
    old_cfg.fow_margin_deg = 5.0;
    EXPECT_TRUE(HandoverEntryConditionsMet(in, old_cfg));
    config::HandoverConfig new_cfg;
    EXPECT_DOUBLE_EQ(new_cfg.fow_margin_deg, 8.0);
    EXPECT_FALSE(HandoverEntryConditionsMet(in, new_cfg));
    // 居中目标仍放行。
    in.los_azimuth_deg = -10.0;
    EXPECT_TRUE(HandoverEntryConditionsMet(in, new_cfg));
}

// S7：健康窗口内单帧抖动平滑桥接；连续丢失超过微桥接窗或窗口跌破后，
// 立即冻结高度/前向、保留航向；恢复控高必须重新攒足一致窗口，单帧有效值不得解锁爬升。
TEST(VisualHandoverCoordinatorTest, S7WithoutTrustedRangeHoldsAltitudeAndRequiresRefill) {
    ScopedLogMute mute;
    VisualHandoverCoordinator coord(MakeConfig());
    auto flight = MakeFlightWithAttitude(1000);
    uint64_t t = 1000;
    for (uint64_t seq = 1; seq <= 5; ++seq) {
        t += 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    flight.header.receive_time_ms = t + 10;
    flight.attitude_time_ms = t + 10;
    auto normal = coord.StepVisualServo({&flight, std::nullopt, 0.15, t + 10});
    ASSERT_TRUE(normal.intent.has_value());
    EXPECT_LT(normal.intent->target_z, 0.f);  // 目标在上方 → 可信测距下允许上升

    uint64_t seq = 6;
    auto feed = [&](bool range_valid) {
        t += 30;
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        seq++, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(
            MakeDist(range_valid ? 6.0f : 0.f, range_valid, t + 1, 1));
        flight.header.receive_time_ms = t + 10;
        flight.attitude_time_ms = t + 10;
        return coord.StepVisualServo({&flight, std::nullopt, 0.15, t + 10});
    };

    // 单帧偶发无效（距上次可信 39ms <= 150ms 且窗口仍 4/5 >= 3）：平滑微桥接
    auto one_drop = feed(false);
    ASSERT_TRUE(one_drop.intent.has_value());
    EXPECT_LT(one_drop.intent->target_z, 0.f);
    EXPECT_NE(one_drop.intent->yaw_rate_dps, 0.f);

    // 连续无效到第 3 帧（窗口跌破 2/5 < 3）：立即冻结高度与前向，仅保留航向
    (void)feed(false);
    auto window_broken = feed(false);
    ASSERT_TRUE(window_broken.intent.has_value());
    EXPECT_FALSE(coord.RangeWindowSatisfied(t + 10));
    EXPECT_FLOAT_EQ(window_broken.intent->target_z, 0.f);
    EXPECT_FLOAT_EQ(window_broken.intent->target_x, 0.f);
    EXPECT_FLOAT_EQ(window_broken.intent->target_y, 0.f);
    EXPECT_NE(window_broken.intent->yaw_rate_dps, 0.f);

    // 再继续无效 2 帧把有效窗口全部冲空
    for (int i = 0; i < 2; ++i) {
        auto held = feed(false);
        ASSERT_TRUE(held.intent.has_value());
        EXPECT_FLOAT_EQ(held.intent->target_z, 0.f);
    }
    EXPECT_FALSE(coord.RangeWindowSatisfied(t + 10));
    // 单帧有效值不足以恢复控高
    auto one_valid = feed(true);
    ASSERT_TRUE(one_valid.intent.has_value());
    EXPECT_FLOAT_EQ(one_valid.intent->target_z, 0.f);
    EXPECT_FALSE(coord.RangeWindowSatisfied(t + 10));
    // 第 2 帧仍不足 3 帧；第 3 帧后窗口恢复 → 高度控制恢复
    auto second_valid = feed(true);
    ASSERT_TRUE(second_valid.intent.has_value());
    EXPECT_FLOAT_EQ(second_valid.intent->target_z, 0.f);
    EXPECT_FALSE(coord.RangeWindowSatisfied(t + 10));
    auto third_valid = feed(true);
    ASSERT_TRUE(third_valid.intent.has_value());
    EXPECT_LT(third_valid.intent->target_z, 0.f);
    EXPECT_TRUE(coord.RangeWindowSatisfied(t + 10));
}

// 回归（2026-12-28）：S7 姿态超龄必须使用 ATTITUDE 真实到达时刻
// （attitude_time_valid/attitude_time_ms），不得使用每 100ms 刷新的快照
// header.receive_time_ms；header 新鲜但姿态流 300ms 未更新时必须降级停发
// 视觉伺服意图，真实姿态时间新鲜时恢复正常控制。
TEST(VisualHandoverCoordinatorTest,
     S7AttitudeFreshnessUsesAttitudeTimestampNotHeaderTime) {
    ScopedLogMute mute;
    auto cfg = MakeConfig();
    cfg.tracking.control.attitude_stale_ms = 300;
    VisualHandoverCoordinator coord(cfg);
    auto flight = MakeFlightWithAttitude(1000);
    uint64_t t = 1000;
    for (uint64_t seq = 1; seq <= 5; ++seq) {
        t += 30;
        coord.OnVisualStatus(
            MakeVisual(common::VisualTargetState::kLocked, seq, t, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(6.0f, true, t, 1));
    }
    uint64_t seq = 5;
    auto feed = [&](uint64_t at) {
        coord.OnVisualStatus(MakeVisual(common::VisualTargetState::kLocked,
                                        ++seq, at, 1, 740.f, 300.f));
        coord.OnStereoDistance(MakeDist(6.0f, true, at, 1));
    };
    const uint64_t now = t + 10;
    // 1) 合法新鲜姿态（header 与 ATTITUDE 时刻一致）→ 正常控制。
    feed(now);
    flight.header.receive_time_ms = now;
    flight.attitude_time_ms = now;
    auto fresh = coord.StepVisualServo({&flight, std::nullopt, 0.15, now});
    ASSERT_TRUE(fresh.intent.has_value());
    EXPECT_TRUE(fresh.servo_active);

    // 2) header 仍新鲜（模拟每 100ms 刷新），但 ATTITUDE 到达时刻已超 300ms
    //    → 控制律必须降级保持，不产生控制意图，也不能标记伺服活跃。
    feed(now + 100);
    flight.header.receive_time_ms = now + 100;
    flight.attitude_time_ms = now - 400;
    auto stale = coord.StepVisualServo({&flight, std::nullopt, 0.15, now + 100});
    EXPECT_FALSE(stale.intent.has_value());
    EXPECT_FALSE(stale.servo_active);

    // 3) attitude_time_valid=false 同样不得回退 header 时间。
    feed(now + 200);
    auto missing = MakeFlightWithAttitude(now + 200);
    missing.attitude_time_valid = false;
    missing.attitude_time_ms = 0;
    auto untimed =
        coord.StepVisualServo({&missing, std::nullopt, 0.15, now + 200});
    EXPECT_FALSE(untimed.intent.has_value());
    EXPECT_FALSE(untimed.servo_active);

    // 4) 真实姿态时刻恢复新鲜（即使 header 时间陈旧）→ 恢复正常控制。
    feed(now + 300);
    flight.header.receive_time_ms = 1000;
    flight.attitude_time_ms = now + 300;
    auto recovered =
        coord.StepVisualServo({&flight, std::nullopt, 0.15, now + 300});
    ASSERT_TRUE(recovered.intent.has_value());
    EXPECT_TRUE(recovered.servo_active);
}

struct VisualAction {
    // 0=locked, 1=lost, 2=acquiring, 3=dist_ok, 4=dist_bad, 5=step_servo, 6=locked_coast
    int kind = 0;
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
    pbt.trials = 250;
    pbt.max_steps = 80;

    auto gen = [](std::mt19937_64& rng) {
        std::uniform_int_distribution<int> kind_d(0, 6);
        std::uniform_int_distribution<int32_t> tid_d(1, 3);
        std::uniform_real_distribution<float> cx_d(50.f, 1230.f);
        std::uniform_real_distribution<float> cy_d(50.f, 670.f);
        std::uniform_int_distribution<int> dist_mode(0, 3);
        std::uniform_real_distribution<float> dist_steady(4.5f, 6.2f);
        std::uniform_real_distribution<float> dist_wild(0.6f, 18.f);
        std::bernoulli_distribution est_d(0.8);
        std::uniform_real_distribution<double> innov_d(0.0, 8.0);
        std::uniform_int_distribution<int> cap_pick(0, 3);
        std::uniform_real_distribution<double> cap_d(0.05, 5.0);
        std::uniform_int_distribution<int> dt_mode(0, 5);
        std::uniform_int_distribution<uint64_t> dt_short(20, 120);
        std::uniform_int_distribution<uint64_t> dt_long(200, 1300);
        VisualAction a;
        a.kind = kind_d(rng);
        a.track_id = tid_d(rng);
        a.cx = cx_d(rng);
        a.cy = cy_d(rng);
        a.dist_m = dist_mode(rng) == 0 ? dist_wild(rng) : dist_steady(rng);
        a.fresh_est = est_d(rng);
        a.innov_m = innov_d(rng);
        if (cap_pick(rng) == 0) {
            a.fence_cap = cap_d(rng);
        }
        a.dt_ms = dt_mode(rng) == 0 ? dt_long(rng) : dt_short(rng);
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

            const auto prev_visual = coord.LatestVisualStatus();
            if (a.kind == 0) {
                coord.OnVisualStatus(MakeVisual(
                    common::VisualTargetState::kLocked, ++seq, now_ms,
                    a.track_id, a.cx, a.cy));
                // 不变量 5：LOCKED 换轨必须立即重置连续锁定计数与测距窗口
                if (prev_visual.has_value() &&
                    prev_visual->state == common::VisualTargetState::kLocked &&
                    prev_visual->track_id >= 0 &&
                    prev_visual->track_id != a.track_id) {
                    if (coord.ConsecutiveLockFrames() != 1U ||
                        coord.RangeWindowSatisfied(now_ms)) {
                        return "步骤 " + std::to_string(i) +
                               ": 换轨后未清空旧锁定计数或旧测距窗口";
                    }
                }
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
            } else if (a.kind == 6) {
                auto coast = MakeVisual(common::VisualTargetState::kLocked,
                                        seq, now_ms, a.track_id, a.cx, a.cy);
                coast.is_predicted = true;
                coord.OnVisualStatus(coast);
            }

            const auto dec =
                coord.StepHandover({state, a.fresh_est, a.innov_m, now_ms});

            // 不变量 1：不满足新鲜估计、创新门限、连续锁定、一致测距窗或 Coast 预测时，
            // 绝不允许从 S5 进入 S6
            if (dec.action == HandoverStepAction::kEnterVisualHandover) {
                const auto& vs = coord.LatestVisualStatus();
                const auto& ds = coord.LatestDistance();
                if (!a.fresh_est || a.innov_m > vcfg.handover.innovation_gate_m ||
                    coord.ConsecutiveLockFrames() <
                        vcfg.handover.enter_s6_lock_frames ||
                    !coord.RangeWindowSatisfied(now_ms) ||
                    !vs.has_value() || vs->is_predicted ||
                    !ds.has_value() || !ds->valid ||
                    !coord.DistanceFresh(now_ms)) {
                    return "步骤 " + std::to_string(i) +
                           ": 不满足完整进入门禁却违规进入 S6";
                }
                state = common::MissionState::kVisualHandover;
            } else if (dec.action == HandoverStepAction::kEnterVisualTracking) {
                if (!coord.RangeWindowSatisfied(now_ms)) {
                    return "步骤 " + std::to_string(i) +
                           ": 测距窗口未满足却从 S6 进入 S7";
                }
                state = common::MissionState::kVisualTracking;
            } else if (dec.action ==
                       HandoverStepAction::kFallbackToGpsApproach) {
                // 不变量 2：回退 S5 时必须清空伺服启动、活跃标志与测距窗口
                if (coord.S7ServoStarted() || coord.ServoIntentActive() ||
                    coord.ConsecutiveLockFrames() != 0 ||
                    coord.RangeWindowSatisfied(now_ms)) {
                    return "步骤 " + std::to_string(i) +
                           ": 回退 S5 后交接段状态或测距窗口未清零";
                }
                state = common::MissionState::kGpsApproach;
            }

            if (state == common::MissionState::kVisualTracking &&
                a.kind == 5) {
                auto flight = MakeFlightWithAttitude(now_ms);
                const bool window_ok = coord.RangeWindowSatisfied(now_ms);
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
                // 不变量 4（NoClimbWithoutTrustedRange）：测距窗口不满足时，
                // 严禁输出非零垂直/水平平移速度（绝不允许无距爬升或盲冲）
                if (sv.intent.has_value() &&
                    sv.intent->type ==
                        common::ControlIntentType::kVelocityHeading &&
                    !window_ok) {
                    if (sv.intent->target_z != 0.f ||
                        sv.intent->target_x != 0.f ||
                        sv.intent->target_y != 0.f) {
                        return "步骤 " + std::to_string(i) +
                               ": 无可信测距窗口时 S7 仍输出平移/爬升速度";
                    }
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const VisualAction& a) {
        std::ostringstream oss;
        oss << "Act(k=" << a.kind << ", tid=" << a.track_id
            << ", d=" << a.dist_m << ", est=" << a.fresh_est
            << ", inn=" << a.innov_m << ", dt=" << a.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty(
        "VisualHandoverCoordinator 换轨隔离/测距窗一致性/无距禁爬升不变量", pbt,
        gen, run, fmt);
}

TEST(VisualHandoverCoordinatorTest,
     S7UsesFreshTargetNedVelocityForFeedforward) {
    ScopedLogMute mute;
    auto cfg = MakeConfig();
    cfg.tracking.feedforward.enabled = true;
    cfg.tracking.distance.d_exp_m = 10.0;
    cfg.tracking.distance.kp = 0.0;  // 隔离 PID，只看前馈贡献
    // 放宽首拍 slew，便于直接断言前馈稳态值（限幅本身在控制律单测覆盖）。
    cfg.tracking.heading.yaw_slew_limit_dps2 = 100000.0;
    cfg.tracking.accel_limit.ax_mps2 = 1000.0;
    cfg.tracking.accel_limit.az_mps2 = 1000.0;
    VisualHandoverCoordinator coord(cfg);

    // 进入 S7（主目标在标定主点正中，避免姿态/角度耦合）。
    uint64_t t = 1000;
    for (uint64_t seq = 1; seq <= 3; ++seq) {
        t += 30;
        auto v = MakeVisual(common::VisualTargetState::kLocked, seq, t, 1,
                            640.f, 520.f);
        v.consecutive_detected_frames = 3;
        coord.OnVisualStatus(v);
        coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    }
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kGpsApproach, true, 1.0, 1110})
                  .action,
              HandoverStepAction::kEnterVisualHandover);
    t = 1140;
    auto visual = MakeVisual(common::VisualTargetState::kLocked, 4, t, 1,
                             640.f, 520.f);
    visual.consecutive_detected_frames = 3;
    coord.OnVisualStatus(visual);
    coord.OnStereoDistance(MakeDist(6.0f, true, t + 1, 1));
    ASSERT_EQ(coord.StepHandover(
                      {common::MissionState::kVisualHandover, true, 1.0, 1150})
                  .action,
              HandoverStepAction::kEnterVisualTracking);

    common::TargetState target;
    target.valid = true;
    target.header.frame_id = 3;  // 局部 NED
    target.header.receive_time_ms = 1160;
    target.header.valid_for_ms = 500;
    target.velocity_valid_mask =
        common::kVelocityValidNorth | common::kVelocityValidEast |
        common::kVelocityValidDown;
    target.vel_x_mps = 1.0f;   // 北向远离 1m/s
    target.vel_y_mps = 1.0f;   // 东向横移 1m/s
    target.vel_z_mps = 0.25f;  // 下向 0.25m/s
    auto flight = MakeFlightWithAttitude(1160);
    auto sv = coord.StepVisualServo(
        {&flight, std::nullopt, 0.15, 1160, &target});
    ASSERT_TRUE(sv.intent.has_value());
    // 目标位于正北 6m 画面中心：ω_az = 6×1/36 = 1/6 rad/s ≈ 9.5493°/s。
    EXPECT_NEAR(sv.intent->yaw_rate_dps, 9.5493f, 0.05f);
    // 前向目标速度（yaw/pitch=0）= 北向 1m/s → vx 前馈 1m/s。
    EXPECT_NEAR(sv.intent->target_x, 1.0f, 1e-3f);
    EXPECT_NEAR(sv.intent->target_y, 0.0f, 1e-3f);
    // 垂直前馈 0.25m/s（α=0，PID 无贡献）。
    EXPECT_NEAR(sv.intent->target_z, 0.25f, 1e-3f);

    // 不传目标状态（旧调用）：三路前馈均为 0，行为保持。
    auto flight0 = MakeFlightWithAttitude(1160);
    auto without = coord.StepVisualServo(
        {&flight0, std::nullopt, 0.15, 1160});
    ASSERT_TRUE(without.intent.has_value());
    EXPECT_NEAR(without.intent->yaw_rate_dps, 0.0f, 1e-4f);
    EXPECT_NEAR(without.intent->target_x, 0.0f, 1e-4f);
    EXPECT_NEAR(without.intent->target_z, 0.0f, 1e-4f);
}

}  // namespace
}  // namespace drone::state_machine
