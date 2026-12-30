// =============================================================================
// tracking_control_law_test.cpp —— TrackingControlLaw 主控律单元测试
//
// 覆盖（物理追踪思路 §2.3 / §4 / §5 / §6 / §7 / §9）：
//   超龄降级（姿态缺失/过期、视觉超龄、降级优先级）、判丢零速刹车、
//   Coast 清积分与标志、速率式/位置式航向通道（含绝对航向合成与回绕，
//   A2）、垂直统一速度支路（A1）、距离通道无距离降级动作（含 kExit
//   门限/grace 重置/零门限立即退出）、距离超龄回落、首拍变化率限幅（S6）、
//   机体系→NED 输出旋转（A4）。
// =============================================================================

#include <algorithm>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "control/tracking_control_law.h"
#include "control/tracking_config.h"
#include "control/tracking_types.h"

namespace {

using namespace drone::control;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

/// 测试基准配置：大限幅使限幅器近似透明，便于独立验证各通道数学。
/// 画面 1000×1000、视场角 90° → 针孔系数 2·tan(45°)/1000 = 0.002，
/// 测试基准配置：大限幅使限幅器近似透明，便于独立验证各通道数学。
/// 内参 fx=fy=500、主点居中 cx=cy=500：偏移 100 像素 → 视线角
/// atan(0.2) ≈ 11.3099°。
TrackingConfig MakeConfig() {
    TrackingConfig cfg;
    cfg.control.frequency_hz = 20.0;
    cfg.control.visual_stale_ms = 200;
    cfg.control.distance_stale_ms = 500;
    cfg.control.attitude_stale_ms = 300;
    cfg.camera.fx_px = 500.0;
    cfg.camera.fy_px = 500.0;
    cfg.camera.cx_px = 500.0;
    cfg.camera.cy_px = 500.0;
    cfg.heading.mode = HeadingMode::kRate;
    cfg.heading.gain = 1.0;
    cfg.heading.yaw_rate_limit_dps = 30.0;
    cfg.heading.yaw_slew_limit_dps2 = 100000.0;
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.distance.d_exp_m = 10.0;
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 0.0;
    cfg.distance.kd = 0.0;
    cfg.distance.integral_limit = 0.0;
    cfg.distance.derivative_filter_coef = 0.0;
    cfg.distance.approach_velocity_limit_mps = 3.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.distance.no_distance_action = NoDistanceAction::kHold;
    cfg.distance.no_distance_approach_limit_mps = 0.5;
    cfg.accel_limit.ax_mps2 = 1000.0;
    cfg.accel_limit.ay_mps2 = 1000.0;
    cfg.accel_limit.az_mps2 = 1000.0;
    return cfg;
}

/// 新鲜快照：目标在画面中心，姿态/追踪/距离均新鲜
ControlSnapshot MakeSnapshot(std::int64_t now_ms) {
    ControlSnapshot s;
    s.track.tracked = true;
    s.track.is_predicted = false;
    s.track.center_x = 500.0;
    s.track.center_y = 500.0;
    s.track_time_ms = now_ms;
    s.attitude_present = true;
    s.attitude_time_ms = now_ms;
    return s;
}

// ---- 超龄降级（§7.1 / §9.2） ----

TEST(TrackingControlLawTest, AttitudeMissingDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.attitude_present = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
    EXPECT_FALSE(out.valid);
}

TEST(TrackingControlLawTest, AttitudeStaleDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.attitude_time_ms = 600;  // 400 ms 前 > 300 ms 阈值
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
}

TEST(TrackingControlLawTest, VisionStaleDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track_time_ms = 700;  // 300 ms 前 > 200 ms 阈值
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kVisionStale);
}

TEST(TrackingControlLawTest, NeverSampledTrackDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track_time_ms = 0;  // 从未取样
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kVisionStale);
}

TEST(TrackingControlLawTest, AttitudeStaleBeatsVisionStale) {
    // 降级优先级：姿态校验在前（§9.2 姿态过期禁止一切空间转换）
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.attitude_present = false;
    snap.track_time_ms = 0;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
}

// ---- 判丢刹车（§6.4） ----

TEST(TrackingControlLawTest, LostTargetBrakes) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track.tracked = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kBrakeHover);
    EXPECT_TRUE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
}

// ---- Coast（§6.4） ----

TEST(TrackingControlLawTest, CoastSetsFlagAndKeepsTracking) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track.is_predicted = true;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.coast_active);
    EXPECT_TRUE(out.valid);
}

// ---- 水平航向通道（§4.2，A2） ----

TEST(TrackingControlLawTest, RateModeMapsBetaToYawRate) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 600.0;
    snap.track.center_y = 500.0;  // 目标偏右 100 像素
    const auto out = law.Update(snap, 1000);
    const double beta_deg = std::atan(0.2) * kRadToDeg;  // ≈ 11.31°
    EXPECT_NEAR(out.yaw_rate_dps, beta_deg, 1e-6);       // gain=1，右转正
    EXPECT_DOUBLE_EQ(out.yaw_deg, 0.0);
}

TEST(TrackingControlLawTest, RateModeClampsToYawRateLimit) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 950.0;
    snap.track.center_y = 500.0;  // 大偏移：β≈43.5° > 30°/s 上限
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.yaw_rate_dps, 30.0, 1e-9);
}

TEST(TrackingControlLawTest, PositionModeComposesAbsoluteHeading) {
    // A2：位置式输出为绝对 NED 航向 = 当前航向 + 限幅修正量
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 600.0;
    snap.track.center_y = 500.0;
    snap.yaw_rad = 45.0 * kDegToRad;
    const auto out = law.Update(snap, 1000);
    const double beta_deg = std::atan(0.2) * kRadToDeg;
    EXPECT_NEAR(out.yaw_deg, 45.0 + beta_deg, 1e-6);
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);
}

TEST(TrackingControlLawTest, PositionModeWrapsAround180) {
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 600.0;
    snap.track.center_y = 500.0;
    snap.yaw_rad = 175.0 * kDegToRad;
    const auto out = law.Update(snap, 1000);
    const double beta_deg = std::atan(0.2) * kRadToDeg;
    // 175 + 11.31 = 186.31 → 回绕到 ≈ -173.69
    EXPECT_NEAR(out.yaw_deg, 175.0 + beta_deg - 360.0, 1e-6);
    EXPECT_GT(out.yaw_deg, -180.0);
    EXPECT_LT(out.yaw_deg, 180.0);
}

// ---- 垂直统一速度支路（§5，A1） ----

TEST(TrackingControlLawTest, VerticalOffsetDrivesVz) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 4.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    snap.track.center_x = 500.0;
    snap.track.center_y = 600.0;  // 目标偏低 100 像素 → α>0 → 下降
    const auto out = law.Update(snap, 1000);
    const double alpha_deg = std::atan(0.2) * kRadToDeg;
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
    EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);  // A1：不切姿态微调模式
}

TEST(TrackingControlLawTest, VerticalVelocityClamped) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 4.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    snap.track.center_x = 500.0;
    snap.track.center_y = 990.0;  // α≈44.5° × 0.1 = 4.45 > 2 上限
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vz_mps, 2.0, 1e-9);
}

// 2026-12-24 安全回归：无当前有效测距时，目标在画面上方也不得按像素仰角爬升；
// 只保留航向对准，前向/垂直速度均为 0（防止单帧假近距/旧缓存解锁视觉追高）。
TEST(TrackingControlLawTest, NoDistanceFreezesAltitudeAndForwardButTracksHeading) {
    auto cfg = MakeConfig();
    cfg.distance.no_distance_action = NoDistanceAction::kHold;
    TrackingControlLaw law(cfg);

    // 有可信测距时：目标在光轴上方 → α<0 → vz<0（上升），证明门控未误伤正常通道。
    auto valid = MakeSnapshot(1000);
    valid.track.center_y = 400.0;  // 主点 500 上方 100px → α≈-11.31°
    valid.track.center_x = 600.0;  // 右侧 100px → 需要正偏航
    valid.target_distance_m = 10.0;  // 等于 d_exp，前向距离误差为 0
    valid.distance_valid = true;
    valid.distance_time_ms = 1000;
    const auto climb = law.Update(valid, 1000);
    ASSERT_EQ(climb.mode, ControlMode::kVelocityHeading);
    EXPECT_LT(climb.vz_mps, 0.0);
    EXPECT_NEAR(climb.vx_mps, 0.0, 1e-9);
    EXPECT_GT(climb.yaw_rate_dps, 0.0);

    // 同一目标、测距无效：高度指令立即冻结为 0，前向为 0，航向仍持续跟踪。
    auto no_range = MakeSnapshot(1100);
    no_range.track.center_y = 400.0;
    no_range.track.center_x = 600.0;
    no_range.distance_valid = false;
    const auto frozen = law.Update(no_range, 1100);
    ASSERT_EQ(frozen.mode, ControlMode::kVelocityHeading);
    EXPECT_DOUBLE_EQ(frozen.vz_mps, 0.0);
    EXPECT_DOUBLE_EQ(frozen.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(frozen.vy_mps, 0.0);
    EXPECT_GT(frozen.yaw_rate_dps, 0.0);
}

TEST(TrackingControlLawTest, StaleDistanceFreezesClimbAsWellAsForward) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.track.center_y = 400.0;  // 目标在上方，旧实现会给出负 vz（上升）
    snap.target_distance_m = 4.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 400;  // 600ms 前 > distance_stale_ms(500ms)
    const auto out = law.Update(snap, 1000);
    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
}

// ---- 距离通道（§6.2 / §6.3） ----

TEST(TrackingControlLawTest, DistanceApproachWhenFar) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 30.0;  // Δd = +20 → kp 输出 10 → 限幅 3
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vx_mps, 3.0, 1e-9);
}

TEST(TrackingControlLawTest, DistanceRetreatClampedWhenTooClose) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 5.0;  // Δd = -5 → kp 输出 -2.5 → 后退限幅 -1
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vx_mps, -1.0, 1e-9);
}

TEST(TrackingControlLawTest, RetreatLimiterDoesNotWindUpPastLimitOnDistanceDrop) {
    // 回归用例（2026-11-30 实机日志）：近距连续后退时 vx_limiter_ 不得卷绕超退速上限，
    // 下一拍临时失去双目距离切 kSlowApproach 时，vx 必须从 -1.0 附近回拉而不得出现 -1.5m/s。
    auto cfg = MakeConfig();
    cfg.distance.d_exp_m = 4.0;
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 0.05;
    cfg.distance.kd = 0.0;
    cfg.distance.approach_velocity_limit_mps = 3.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.distance.no_distance_action = NoDistanceAction::kSlowApproach;
    cfg.distance.no_distance_approach_limit_mps = 0.5;
    cfg.accel_limit.ax_mps2 = 2.0;

    TrackingControlLaw law(cfg);
    std::int64_t t = 1000;
    for (int i = 0; i < 20; ++i, t += 50) {
        auto snap = MakeSnapshot(t);
        snap.target_distance_m = 0.7;  // Δd = -3.3 → PID 原始值远超 -1.0
        snap.distance_valid = true;
        snap.distance_time_ms = t;
        const auto out = law.Update(snap, t);
        EXPECT_GE(out.vx_mps, -cfg.distance.retreat_velocity_limit_mps - 1e-9);
    }

    auto drop = MakeSnapshot(t);
    drop.distance_valid = false;
    const auto out_drop = law.Update(drop, t);
    EXPECT_GE(out_drop.vx_mps, -cfg.distance.retreat_velocity_limit_mps - 1e-9)
        << "无距离分支不得因限幅器卷绕漏出超限后退速度";
    EXPECT_NEAR(out_drop.vx_mps, -0.9, 1e-6);  // -1.0 + 2.0 * 0.05s = -0.9
}

TEST(TrackingControlLawTest, NoDistanceHoldZerosVx) {
    TrackingControlLaw law(MakeConfig());  // 缺省 kHold
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
}

TEST(TrackingControlLawTest, NoDistanceSlowApproach) {
    auto cfg = MakeConfig();
    cfg.distance.no_distance_action = NoDistanceAction::kSlowApproach;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vx_mps, 0.5, 1e-9);
}

TEST(TrackingControlLawTest, NoDistanceExitWaitsGraceThenDegrades) {
    // S1 拍板：kExit 需持续无距离达门限才降级；grace 期间按 kSlowApproach 行为
    auto cfg = MakeConfig();
    cfg.distance.no_distance_action = NoDistanceAction::kExit;
    cfg.distance.no_distance_exit_grace_ms = 200;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = false;
    const auto out1 = law.Update(snap, 1000);
    EXPECT_EQ(out1.mode, ControlMode::kVelocityHeading);
    EXPECT_NEAR(out1.vx_mps, 0.5, 1e-9);
    snap.track_time_ms = 1200;  // 保持视觉/姿态新鲜，聚焦距离通道
    snap.attitude_time_ms = 1200;
    const auto out2 = law.Update(snap, 1200);  // 恰达门限 → 降级
    EXPECT_EQ(out2.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out2.degraded_reason, DegradedReason::kNoDistanceExit);
    EXPECT_FALSE(out2.valid);
}

TEST(TrackingControlLawTest, NoDistanceExitGraceResetsOnValidFrame) {
    auto cfg = MakeConfig();
    cfg.distance.no_distance_action = NoDistanceAction::kExit;
    cfg.distance.no_distance_exit_grace_ms = 200;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = false;
    EXPECT_EQ(law.Update(snap, 1000).mode, ControlMode::kVelocityHeading);

    snap.track_time_ms = 1100;  // 有效距离帧：重置计时
    snap.attitude_time_ms = 1100;
    snap.distance_valid = true;
    snap.target_distance_m = 30.0;
    snap.distance_time_ms = 1100;
    EXPECT_EQ(law.Update(snap, 1100).mode, ControlMode::kVelocityHeading);

    snap.track_time_ms = 1250;  // 再次无效：重新计时
    snap.attitude_time_ms = 1250;
    snap.distance_valid = false;
    snap.target_distance_m = 0.0;
    EXPECT_EQ(law.Update(snap, 1250).mode,
              ControlMode::kVelocityHeading);  // 0 ms < 200 ms 门限

    snap.track_time_ms = 1500;
    snap.attitude_time_ms = 1500;
    const auto out = law.Update(snap, 1500);  // 250 ms ≥ 200 ms → 降级
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kNoDistanceExit);
}

TEST(TrackingControlLawTest, NoDistanceExitZeroGraceDegradesImmediately) {
    // grace = 0 保留旧"首个无效拍即退出"行为
    auto cfg = MakeConfig();
    cfg.distance.no_distance_action = NoDistanceAction::kExit;
    cfg.distance.no_distance_exit_grace_ms = 0;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kNoDistanceExit);
    EXPECT_FALSE(out.valid);
}

TEST(TrackingControlLawTest, StaleDistanceFallsBackToNoDistance) {
    TrackingControlLaw law(MakeConfig());  // kHold
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 30.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 400;  // 600 ms 前 > 500 ms 阈值 → 距离不可用
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
}

// ---- 首拍/限幅（§8、S6） ----

TEST(TrackingControlLawTest, FirstTickVxSlewsFromZero) {
    // S6：首条速度指令必须经变化率限幅，从 0 渐变而非阶跃
    auto cfg = MakeConfig();
    cfg.accel_limit.ax_mps2 = 2.0;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 30.0;  // 通道输出本应为 3.0
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    const auto out = law.Update(snap, 1000);  // 首拍：dt 按 1/20 Hz 兜底
    EXPECT_NEAR(out.vx_mps, 2.0 * (1.0 / 20.0), 1e-9);  // 0.1
}

// ---- 机体系 → NED 旋转（§2.3，A4） ----

TEST(TrackingControlLawTest, OutputRotatedToNedByYaw) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = kPi / 2.0;  // 机头朝东
    snap.target_distance_m = 30.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    const auto out = law.Update(snap, 1000);
    // 机体前向 3.0 → 东向 3.0，北向 ≈ 0
    EXPECT_NEAR(out.vx_mps, 0.0, 1e-9);
    EXPECT_NEAR(out.vy_mps, 3.0, 1e-9);
}

TEST(TrackingControlLawTest, ZeroYawKeepsForwardAsNorth) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = 0.0;
    snap.target_distance_m = 30.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vx_mps, 3.0, 1e-9);
    EXPECT_NEAR(out.vy_mps, 0.0, 1e-9);
}

// ---- Reset（§6.4） ----

TEST(TrackingControlLawTest, ResetRestoresSlewFromZero) {
    auto cfg = MakeConfig();
    cfg.accel_limit.ax_mps2 = 2.0;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 30.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    for (std::int64_t t = 1000; t < 3000; t += 50) {
        snap.track_time_ms = t;
        snap.distance_time_ms = t;
        snap.attitude_time_ms = t;
        law.Update(snap, t);  // 若干拍后 vx 已爬升到限幅 3.0
    }
    law.Reset();
    snap.track_time_ms = 3000;
    snap.distance_time_ms = 3000;
    snap.attitude_time_ms = 3000;
    const auto out = law.Update(snap, 3000);
    // Reset 后限幅器归零：又从 0.1 开始渐变
    EXPECT_NEAR(out.vx_mps, 0.1, 1e-9);
}

// 回归（P1-07）：进入超龄降级（kDegradedHold）必须同步复位 PID 与速率限幅器，
// 恢复瞬间速度必须从 0 平滑爬坡，不得继承降级前的 3.0 m/s 历史输出猛冲。
TEST(TrackingControlLawTest, StaleDegradationResetsPidAndLimiters) {
    auto cfg = MakeConfig();
    cfg.accel_limit.ax_mps2 = 2.0;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 30.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    for (std::int64_t t = 1000; t < 3000; t += 50) {
        snap.track_time_ms = t;
        snap.distance_time_ms = t;
        snap.attitude_time_ms = t;
        law.Update(snap, t);
    }
    // 姿态超龄进入 kDegradedHold。
    snap.attitude_present = false;
    const auto degraded = law.Update(snap, 3050);
    ASSERT_EQ(degraded.mode, ControlMode::kDegradedHold);

    // 姿态恢复后首拍：vx_limiter_ 已被复位，输出应从 0 起步（2.0 * 0.05 = 0.1）。
    snap.attitude_present = true;
    snap.attitude_time_ms = 3100;
    snap.track_time_ms = 3100;
    snap.distance_time_ms = 3100;
    const auto resumed = law.Update(snap, 3100);
    ASSERT_EQ(resumed.mode, ControlMode::kVelocityHeading);
    EXPECT_NEAR(resumed.vx_mps, 0.1, 1e-9)
        << "超龄降级恢复后首拍速度必须从 0 重新爬坡，不得沿用降级前限幅器残值";
}


// ---- 视线俯仰角去姿态耦合（2026-12-04，数据驱动修复） ----
// SITL 实测：减速时机体俯仰回正 8°，纯像素角 α 从 −0.8° 跳到 +6.9°，
// vz 给出 +0.69 m/s，1.2 s 把 1 m 悬停压到 0.29 m 并触发整定包线安全回收。
// 修法后 α 由相机系经当前姿态旋到 NED 再取俯仰，机体姿态不再污染高度通道。
TEST(TrackingControlLawTest, ElevationIsDecoupledFromBodyPitch) {
    TrackingConfig cfg = MakeConfig();
    cfg.vertical.vz_gain_mps_per_deg = 1.0;  // 放大到 1 m/s/°，便于用 vz 反推 α
    cfg.vertical.vz_limit_mps = 100.0;
    TrackingControlLaw law(cfg);

    // 水平姿态 + 目标在画面下方 100px（α_cam ≈ +11.31°，下正）→ vz 应向下。
    auto level = MakeSnapshot(1000);
    level.target_distance_m = 4.0;
    level.distance_valid = true;
    level.distance_time_ms = 1000;
    level.track.center_y = 600.0;
    const auto out_level = law.Update(level, 1000);
    ASSERT_EQ(out_level.mode, ControlMode::kVelocityHeading);
    EXPECT_NEAR(out_level.vz_mps, std::atan(0.2) * kRadToDeg, 1e-6)
        << "水平姿态下 α 必须等于像素角（回归：解耦不得改变既有符号/标度）";

    // 机体低头 pitch=−13°（机头下压）：相机光轴本身就低于水平 13°。
    // 目标在画面里只比光轴低 α_cam≈+1.69°，但**真实**视线俯仰角是
    // 13° + 1.69° = 14.69°（目标在水平面下方）。去耦后 vz 必须给出 14.69，
    // 而不是像素角那 1.69——这正是"抬头/低头被误当成目标上下移动"的病根。
    TrackingControlLaw law2(cfg);
    auto pitched = MakeSnapshot(1000);
    pitched.target_distance_m = 4.0;
    pitched.distance_valid = true;
    pitched.distance_time_ms = 1000;
    pitched.pitch_rad = -13.0 * kDegToRad;   // 机头下压 13°
    pitched.track.center_y = 500.0 + 500.0 * std::tan(1.69 * kDegToRad);  // α_cam≈+1.69°
    const auto out_pitched = law2.Update(pitched, 1000);
    ASSERT_EQ(out_pitched.mode, ControlMode::kVelocityHeading);
    // 期望 α_ned = 13° + 1.69° = 14.69°（下正）→ vz ≈ +14.69
    EXPECT_NEAR(out_pitched.vz_mps, 14.69, 0.35)
        << "俯仰必须被正确补偿：机头下压 13° 叠加像素角 +1.69° ⇒ 真实俯仰角 ≈ +14.69°";
}

// ---- 航向通道去横滚耦合 + 角度通道积分（2026-12-04） ----

TEST(TrackingControlLawTest, HeadingIsDecoupledFromBodyRoll) {
    TrackingConfig cfg = MakeConfig();
    cfg.heading.gain = 1.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.heading.yaw_slew_limit_dps2 = 1e6;
    cfg.vertical.vz_gain_mps_per_deg = 1.0;
    cfg.vertical.vz_limit_mps = 100.0;
    TrackingControlLaw law(cfg);

    // 场景：目标真方位 0°、真仰角 10°（机体正前方偏上），机体横滚 20°。
    // 相机固连机体，横滚把高度偏差转成图像横向偏移：
    //   β_cam = atan(−sinφ·tanθ) ≈ −3.45°，α_cam ≈ −9.41°。
    // 旧实现直接拿 β_cam 当航向误差，给出 0.9×(−3.45)≈−3.1 dps 的错误偏航，
    // 闭环最终停在真方位 +3.67°（4 m 处 0.26 m 瞄准偏差）。
    const double theta = 10.0 * kDegToRad;
    const double roll = 20.0 * kDegToRad;
    const double d_x = std::cos(theta);
    const double d_y = -std::sin(roll) * std::sin(theta);
    const double d_z = -std::cos(roll) * std::sin(theta);

    auto snap = MakeSnapshot(1000);
    snap.target_distance_m = 4.0;
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    snap.roll_rad = roll;
    snap.track.center_x = 500.0 + 500.0 * (d_y / d_x);
    snap.track.center_y = 500.0 + 500.0 * (d_z / d_x);
    const auto out = law.Update(snap, 1000);

    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_NEAR(out.yaw_rate_dps, 0.0, 1e-6)
        << "真方位为 0 时横滚不得产生偏航指令";
    EXPECT_NEAR(out.vz_mps, -10.0, 1e-6)
        << "垂直通道应给出去姿态耦合后的真实俯仰 −10°（相机系角度是 −9.41°）";
}

TEST(TrackingControlLawTest, HeadingUsesAzimuthRelativeToCurrentYaw) {
    TrackingConfig cfg = MakeConfig();
    cfg.heading.gain = 1.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.heading.yaw_slew_limit_dps2 = 1e6;
    TrackingControlLaw law(cfg);

    // 目标真方位 50°、自机航向 30°：相对方位角必须是 20°，不是绝对 50°。
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = 30.0 * kDegToRad;
    snap.track.center_x = 500.0 + 500.0 * std::tan(20.0 * kDegToRad);
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.yaw_rate_dps, 20.0, 1e-6);
}

TEST(TrackingControlLawTest, HeadingIntegralRemovesConstantRateOffset) {
    TrackingConfig cfg = MakeConfig();
    cfg.heading.gain = 0.9;
    cfg.heading.yaw_rate_limit_dps = 30.0;
    cfg.heading.yaw_slew_limit_dps2 = 1e6;
    cfg.heading.integral_gain = 0.25;
    cfg.heading.integral_limit = 120.0;
    TrackingControlLaw law(cfg);

    // 理想一阶被控对象：d(yaw)/dt = yaw_rate（单位均为度/秒）。
    // 目标以 10 dps 匀速横移 20 s（4 m 处 ≈0.7 m/s）：纯 P 稳态偏差
    // ω/0.9 = 11.1°；PI 必须把它压到 0，并由积分项单独提供 10 dps。
    // 误差取"控制律本拍看到的" target_az − yaw（在 yaw 积分之前），
    // 否则末拍会混入 1 拍的目标位移（≈1°）造成假失败。
    const double omega_t = 10.0;
    const double dt = 0.1;
    double target_az = 0.0;
    double yaw = 0.0;
    double last_error_deg = 0.0;
    ControlOutput out;
    std::int64_t now = 1000;
    for (int i = 0; i < 200; ++i) {
        now += 100;
        target_az += omega_t * dt;
        last_error_deg = target_az - yaw;
        auto snap = MakeSnapshot(now);
        snap.yaw_rad = yaw * kDegToRad;
        snap.track.center_x =
            500.0 + 500.0 * std::tan(last_error_deg * kDegToRad);
        out = law.Update(snap, now);
        yaw += out.yaw_rate_dps * dt;
    }
    EXPECT_NEAR(last_error_deg, 0.0, 0.3)
        << "匀速目标稳态方位偏差必须归零（纯 P 会停在 ω/0.9=11.1°）";
    EXPECT_NEAR(out.yaw_rate_dps, omega_t, 0.3)
        << "稳态偏航角速度应等于目标角速率";
}

TEST(TrackingControlLawTest, VerticalIntegralRemovesConstantDescentOffset) {
    TrackingConfig cfg = MakeConfig();
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.vertical.integral_gain = 0.05;
    cfg.vertical.integral_limit = 40.0;
    TrackingControlLaw law(cfg);

    // 理想高度被控对象：d(h)/dt = vz（下正）。目标在 4 m 处匀速下降 1 m/s。
    // 纯 P 稳态偏差 α = 1/0.1 = 10°（画面下缘只剩 +10.56°，4 m 处偏 0.7 m）；
    // PI 由积分项提供持续下降速度，俯仰角回到 0。
    const double range_m = 4.0;
    const double dt = 0.1;
    double target_down = 0.0;
    double self_down = 0.0;
    double last_rel_down_m = 0.0;
    ControlOutput out;
    std::int64_t now = 1000;
    for (int i = 0; i < 200; ++i) {
        now += 100;
        target_down += 1.0 * dt;
        last_rel_down_m = target_down - self_down;
        const double alpha_deg =
            std::atan2(last_rel_down_m, range_m) * kRadToDeg;
        auto snap = MakeSnapshot(now);
        snap.target_distance_m = range_m;
        snap.distance_valid = true;
        snap.distance_time_ms = now;
        snap.track.center_y = 500.0 + 500.0 * std::tan(alpha_deg * kDegToRad);
        out = law.Update(snap, now);
        self_down += out.vz_mps * dt;
    }
    EXPECT_NEAR(last_rel_down_m, 0.0, 0.1)
        << "匀速下降目标稳态高度偏差必须归零（纯 P 会停在 α/0.1=0.7 m）";
    EXPECT_NEAR(out.vz_mps, 1.0, 0.05) << "稳态垂直速度应等于目标下降速度";
}

TEST(TrackingControlLawTest, HeadingIntegralSeparationFreezesOnLargeStep) {
    TrackingConfig cfg = MakeConfig();
    cfg.heading.gain = 0.9;
    cfg.heading.yaw_rate_limit_dps = 30.0;
    cfg.heading.yaw_slew_limit_dps2 = 1e6;
    cfg.heading.integral_gain = 0.25;
    cfg.heading.integral_limit = 120.0;
    cfg.heading.integral_separation_deg = 3.0;
    TrackingControlLaw law(cfg);

    // 20° 大阶跃（> 3° 分离门限）连续 10 拍：输出未饱和（18 < 30 dps），
    // 但积分必须被分离门限冻结，输出严格等于纯 P（0.9 × 20 = 18 dps）。
    std::int64_t now = 1000;
    ControlOutput out;
    for (int i = 0; i < 10; ++i) {
        now += 100;
        auto snap = MakeSnapshot(now);
        snap.track.center_x = 500.0 + 500.0 * std::tan(20.0 * kDegToRad);
        out = law.Update(snap, now);
    }
    EXPECT_NEAR(out.yaw_rate_dps, 18.0, 1e-4)
        << "超过 integral_separation_deg 时积分必须冻结，不得在未饱和大阶跃上累积";
}

TEST(TrackingControlLawTest, DistanceEnvelopeDoesNotBypassSlewNearZero) {
    TrackingConfig cfg = MakeConfig();
    cfg.distance.d_exp_m = 4.0;
    cfg.distance.kp = 1.0;
    cfg.distance.ki = 0.0;
    cfg.distance.kd = 0.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.accel_limit.ax_mps2 = 3.0;  // dt=0.1s 时单拍最大减速 0.3 m/s
    TrackingControlLaw law(cfg);

    // 先在远距把前向速度拉升到 ~1.5 m/s
    std::int64_t now = 1000;
    ControlOutput out;
    for (int i = 0; i < 5; ++i) {
        now += 100;
        auto snap = MakeSnapshot(now);
        snap.distance_valid = true;
        snap.target_distance_m = 7.0;  // delta_d = +3.0 m
        snap.distance_time_ms = now;
        out = law.Update(snap, now);
    }
    const double prev_vx = out.vx_mps;
    ASSERT_GT(prev_vx, 1.0);

    // 下一拍距离骤降到 d_exp（delta_d = 0.01 m，envelope ≈ 0.24 m/s）：
    // 制动包络只能在 slew 前钳制，最终输出单拍降幅不得超过 ax * dt = 0.3 m/s。
    now += 100;
    auto snap = MakeSnapshot(now);
    snap.distance_valid = true;
    snap.target_distance_m = 4.01;
    snap.distance_time_ms = now;
    out = law.Update(snap, now);
    EXPECT_GE(out.vx_mps, prev_vx - 0.3 - 1e-6)
        << "近零点制动包络不得在 vx_limiter_ 之后二次钳位绕过加速度限幅";
}

// 生产参数行为护栏（2026-12-18，配合 config.json distance.kp=1.8）。
// 配置层已不能要求纯P在全测距域不超包络；这里直接驱动真实 TrackingControlLaw，
// 验证线性区外运行期包络确实钳住前向/后退指令，而不是靠配置测试的公式同义反复。
TEST(TrackingControlLawTest, ProductionDistanceParametersRespectBrakingEnvelope) {
    TrackingConfig cfg = MakeConfig();
    cfg.distance.d_exp_m = 2.0;
    cfg.distance.kp = 1.8;
    cfg.distance.ki = 0.25;
    cfg.distance.kd = 0.1;
    cfg.distance.integral_limit = 6.0;
    cfg.distance.derivative_filter_coef = 0.6;
    cfg.distance.integral_separation_m = 1.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.accel_limit.ax_mps2 = 3.0;
    constexpr double kDtS = 0.05;
    constexpr int kMaxSteps = 240;  // 12s；足以让加速度限幅器收敛到包络边界

    // 目标偏远：前向速度必须始终 ≤ min(approach_limit, sqrt(2·ax·|Δd|))。
    // 1.0/1.5/1.85 在线性区附近，2.0/3.0/5.0/6.0 属于运行期包络接管区。
    const double forward_errors_m[] = {1.0, 1.5, 1.85, 2.0, 3.0, 5.0, 6.0};
    for (const double error_m : forward_errors_m) {
        TrackingControlLaw law(cfg);
        std::int64_t now_ms = 1000;
        double max_forward_mps = 0.0;
        const double envelope_mps = std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * error_m);
        const double allowed_mps =
            std::min(cfg.distance.approach_velocity_limit_mps, envelope_mps);
        for (int step = 0; step < kMaxSteps; ++step) {
            now_ms += static_cast<std::int64_t>(kDtS * 1000.0);
            ControlSnapshot snap = MakeSnapshot(now_ms);
            snap.distance_valid = true;
            snap.target_distance_m = cfg.distance.d_exp_m + error_m;
            snap.distance_time_ms = now_ms;
            const ControlOutput out = law.Update(snap, now_ms);
            ASSERT_TRUE(out.valid);
            ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
            EXPECT_LE(out.vx_mps, allowed_mps + 1e-6)
                << "error=+" << error_m << "m step=" << step
                << " vx=" << out.vx_mps << " 超过制动包络 " << allowed_mps;
            max_forward_mps = std::max(max_forward_mps, out.vx_mps);
        }
        // 至少应达到 min(纯P稳态, 包络上限)。积分分离带外积分冻结，此时纯 P 是
        // 2.7m/s 等低于包络的正常工作点，不应强行逼近包络。
        const double p_steady_mps = cfg.distance.kp * error_m;
        EXPECT_GE(max_forward_mps, std::min(allowed_mps, p_steady_mps) - 0.02)
            << "error=+" << error_m
            << "m 前向速度低于纯P/包络预期（P或slew未生效）";
        if (p_steady_mps > allowed_mps + 0.02) {
            EXPECT_NEAR(max_forward_mps, allowed_mps, 0.02)
                << "error=+" << error_m
                << "m 纯P超过包络时必须由运行期包络钳到 " << allowed_mps;
        }
    }

    // 目标偏近：后退速度必须始终 ≥ −min(retreat_limit, sqrt(2·ax·|Δd|))。
    // 目标距离必须保持为正（d_exp=2m 时最大负误差小于2m，否则测距通道判无效，
    // 走 no_distance_action 而不是距离PID）。
    const double close_errors_m[] = {0.5, 1.0, 1.5, 1.9};
    for (const double error_m : close_errors_m) {
        TrackingControlLaw law(cfg);
        std::int64_t now_ms = 1000;
        double min_forward_mps = 0.0;
        const double envelope_mps = std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * error_m);
        const double allowed_retreat_mps =
            std::min(cfg.distance.retreat_velocity_limit_mps, envelope_mps);
        for (int step = 0; step < kMaxSteps; ++step) {
            now_ms += static_cast<std::int64_t>(kDtS * 1000.0);
            ControlSnapshot snap = MakeSnapshot(now_ms);
            snap.distance_valid = true;
            snap.target_distance_m = cfg.distance.d_exp_m - error_m;
            snap.distance_time_ms = now_ms;
            const ControlOutput out = law.Update(snap, now_ms);
            ASSERT_TRUE(out.valid);
            ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
            EXPECT_GE(out.vx_mps, -allowed_retreat_mps - 1e-6)
                << "error=-" << error_m << "m step=" << step
                << " vx=" << out.vx_mps << " 超过后退制动包络 " << allowed_retreat_mps;
            min_forward_mps = std::min(min_forward_mps, out.vx_mps);
        }
        EXPECT_NEAR(min_forward_mps, -allowed_retreat_mps, 0.02)
            << "error=-" << error_m << "m 后退指令未收敛到包络/后退限幅边界";
    }
}

TEST(TrackingControlLawTest, PredictionLeadExtrapolatesPixelCenter) {
    TrackingConfig cfg = MakeConfig();
    cfg.heading.gain = 1.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.heading.yaw_slew_limit_dps2 = 1e6;
    cfg.control.prediction_lead_frames = 2.0;
    TrackingControlLaw law(cfg);

    // 目标当前正好在画面中心 (500, 500)，但正以 +50 px/frame 向右运动：
    // 前推 2 帧 → 预测中心 x = 600，偏离主点 +100 px (fx=500 → atan(0.2) ≈ 11.31°)。
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 500.0;
    snap.track.center_y = 500.0;
    snap.track.velocity_x_px_per_frame = 50.0;
    snap.track.velocity_y_px_per_frame = 0.0;
    const auto out = law.Update(snap, 1000);
    const double expected_deg = std::atan(100.0 / 500.0) * kRadToDeg;
    EXPECT_NEAR(out.yaw_rate_dps, expected_deg, 1e-4)
        << "启用延迟外推后应按前推 2 帧的预测像素中心生成超前转向指令";
}

TEST(TrackingControlLawTest, VelocityFeedforwardAddsAngularRateAndVerticalSpeed) {
    TrackingConfig cfg = MakeConfig();
    cfg.heading.gain = 1.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.heading.yaw_slew_limit_dps2 = 1e6;
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.vz_limit_mps = 10.0;
    cfg.accel_limit.az_mps2 = 1e6;
    cfg.control.velocity_feedforward_gain = 1.0;
    cfg.control.visual_fps_hz = 20.0;
    TrackingControlLaw law(cfg);

    // 目标在主点中心 (500, 500)（角度误差 = 0），向右 5 px/frame、向下 2.5 px/frame，
    // 距离 4 m：
    //   vx_pxps = 100 px/s，fx = 500 → beta_rate = 0.2 rad/s ≈ 11.459 dps
    //   vy_pxps = 50 px/s， fy = 500 → alpha_rate = 0.1 rad/s → vz_ff = 4 * 0.1 = 0.4 m/s
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 500.0;
    snap.track.center_y = 500.0;
    snap.track.velocity_x_px_per_frame = 5.0;
    snap.track.velocity_y_px_per_frame = 2.5;
    snap.distance_valid = true;
    snap.target_distance_m = 4.0;
    snap.distance_time_ms = 1000;
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.yaw_rate_dps, 0.2 * kRadToDeg, 1e-4);
    EXPECT_NEAR(out.vz_mps, 0.4, 1e-4);
}

TEST(TrackingControlLawTest, CoastUsesObservationLivenessAndStillDegradesOnHang) {
    // 回归用例（2026-12-07）：
    // 1) 合法 Coast 期间 track_time_ms 停在最后实测时刻（P1-01），只要 observation_time_ms
    //    在 visual_stale_ms(200ms) 内且未超 Coast 兜底上限(800ms)，应保持 Coast 跟踪；
    // 2) 若 YOLO 卡死导致 observation_time_ms 超过 visual_stale_ms，立即降级 kVisionStale；
    // 3) 若纯 Coast 持续超过 800ms 兜底上限，即使空帧持续到达也强制降级 kVisionStale。
    TrackingConfig cfg = MakeConfig();
    cfg.control.visual_stale_ms = 200;
    TrackingControlLaw law(cfg);

    // t=1000 正常实测
    auto snap = MakeSnapshot(1000);
    snap.track.is_predicted = false;
    snap.observation_time_ms = 1000;
    auto out = law.Update(snap, 1000);
    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    ASSERT_FALSE(out.coast_active);

    // t=1350：距离最后实测已 350ms (>200ms)，但处于 Coast 且空帧观察新鲜（1340ms）
    snap.attitude_time_ms = 1350;
    snap.track.is_predicted = true;
    snap.track_time_ms = 1000;
    snap.observation_time_ms = 1340;
    out = law.Update(snap, 1350);
    EXPECT_EQ(out.mode, ControlMode::kVelocityHeading)
        << "合法 Coast 期间链路存活不应被 200ms 实测阈值提前截胡";
    EXPECT_TRUE(out.coast_active);

    // t=1600：视觉线程卡死（observation_time_ms 停在 1340 → 距今 260ms > 200ms）
    snap.attitude_time_ms = 1600;
    out = law.Update(snap, 1600);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold)
        << "Coast 期间视觉链路卡死必须立即降级";
    EXPECT_EQ(out.degraded_reason, DegradedReason::kVisionStale);

    // t=1900：即使 observation_time_ms 仍新鲜，纯预测已持续 900ms (>800ms 上限) → 强制降级
    snap.attitude_time_ms = 1900;
    snap.observation_time_ms = 1890;
    out = law.Update(snap, 1900);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold)
        << "纯预测超过 800ms 兜底上限必须强制降级";
    EXPECT_EQ(out.degraded_reason, DegradedReason::kVisionStale);
}

// ---- 时间戳延迟预测（2026-12-29） ----

/// 预测测试基准快照：1000ms 时刻、观测年龄 100ms、目标位于正北 4m 画面中心。
ControlSnapshot MakePredictionSnapshot(std::int64_t now_ms) {
    ControlSnapshot snap = MakeSnapshot(now_ms);
    snap.track.consecutive_detected_frames = 3;
    snap.track_time_ms = now_ms;
    snap.capture_time_ms = now_ms - 100;
    snap.e2e_latency_ms = 80.0;
    snap.distance_valid = true;
    snap.target_distance_m = 4.0;
    snap.distance_time_ms = now_ms;
    return snap;
}

TEST(TrackingControlLawTest, PredictionCompensatesTargetRelativeVelocity) {
    TrackingConfig cfg = MakeConfig();
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    TrackingControlLaw law(cfg);

    auto snap = MakePredictionSnapshot(1000);
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_e_mps = 2.0;  // 目标向东 2m/s，本机悬停
    const auto out = law.Update(snap, 1000);

    ASSERT_TRUE(out.latency_compensated);
    EXPECT_NEAR(out.observation_age_ms, 100.0, 1e-6);
    EXPECT_NEAR(out.latency_lead_ms, 100.0, 1e-6);
    // 预测位移 2m/s × 0.1s = 0.2m，正北 4m 处方位角 = atan(0.2/4)。
    const double expected_beta = std::atan2(0.2, 4.0) * kRadToDeg;
    EXPECT_NEAR(out.beta_rel_deg, expected_beta, 1e-3);
    EXPECT_NEAR(out.yaw_rate_dps, expected_beta, 1e-3);
    EXPECT_NEAR(out.predicted_distance_m, 4.0, 1e-3)
        << "纯横向运动不应改变相机前向距离";

    // 同一时刻关闭预测：必须回退到实测零偏差。
    TrackingConfig disabled = MakeConfig();
    disabled.prediction.enabled = false;
    TrackingControlLaw baseline(disabled);
    const auto raw = baseline.Update(snap, 1000);
    EXPECT_FALSE(raw.latency_compensated);
    EXPECT_NEAR(raw.beta_rel_deg, 0.0, 1e-6);
    EXPECT_NEAR(raw.yaw_rate_dps, 0.0, 1e-6);
}

TEST(TrackingControlLawTest, PredictionUsesRelativeVelocityAndPredictsRange) {
    TrackingConfig cfg = MakeConfig();
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    TrackingControlLaw law(cfg);

    auto snap = MakePredictionSnapshot(1000);
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_n_mps = 1.0;  // 目标北向 1m/s
    snap.velocity_x_mps = 0.4;         // 本机北向 0.4m/s → 相对 0.6m/s
    const auto out = law.Update(snap, 1000);

    ASSERT_TRUE(out.latency_compensated);
    // 前向距离预测：4.0 + (1.0 − 0.4) × 0.1 = 4.06m。
    EXPECT_NEAR(out.predicted_distance_m, 4.06, 1e-5);
    ASSERT_TRUE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.distance_pid_terms.error, 4.06 - 10.0, 1e-5)
        << "距离 PID 必须吃预测后的距离而不是实测旧值";
    EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
}

TEST(TrackingControlLawTest, PredictionCompensatesOwnRotationWithBodyRates) {
    TrackingConfig cfg = MakeConfig();
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    TrackingControlLaw law(cfg);

    auto snap = MakePredictionSnapshot(1000);
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;  // 目标 NED 静止
    snap.attitude_rates_valid = true;
    snap.yaw_rate_radps = 30.0 * kDegToRad;  // 本机以 +30dps 转向
    const auto out = law.Update(snap, 1000);

    ASSERT_TRUE(out.latency_compensated);
    // 采集时目标在画面中心；100ms 内本机右转约 3°（0.05236rad），
    // 采集时刻的目标视线在当前机体系下应为约 −3°。
    const double expected_beta =
        -std::atan((30.0 * kDegToRad) * 0.1) * kRadToDeg;
    EXPECT_NEAR(out.beta_rel_deg, expected_beta, 1e-2);
    EXPECT_NEAR(out.yaw_rate_dps, expected_beta, 1e-2);
    EXPECT_NEAR(out.alpha_deg, 0.0, 1e-6);

    // 角速率不可用（旧快照）时跳过自转动补偿，不得放大误差。
    TrackingControlLaw no_rates_law(cfg);
    auto no_rates = snap;
    no_rates.attitude_rates_valid = false;
    const auto out_no_rates = no_rates_law.Update(no_rates, 1000);
    EXPECT_TRUE(out_no_rates.latency_compensated);
    EXPECT_NEAR(out_no_rates.beta_rel_deg, 0.0, 1e-6);
}

TEST(TrackingControlLawTest, PredictionAttenuatesAndCapsDisplacement) {
    TrackingConfig cfg = MakeConfig();
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    cfg.prediction.attenuation_start_ms = 120;
    cfg.prediction.max_observation_age_ms = 200;
    TrackingControlLaw law(cfg);

    // 年龄 160ms：衰减系数 (200−160)/(200−120)=0.5 → 有效提前量 80ms。
    auto snap = MakePredictionSnapshot(1000);
    snap.capture_time_ms = 840;
    snap.e2e_latency_ms = 60.0;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_e_mps = 2.0;
    const auto out = law.Update(snap, 1000);
    ASSERT_TRUE(out.latency_compensated);
    EXPECT_NEAR(out.latency_lead_ms, 80.0, 1e-6);
    EXPECT_NEAR(out.beta_rel_deg, std::atan2(2.0 * 0.08, 4.0) * kRadToDeg,
                1e-3);

    // 位移限幅：50m/s × 0.1s = 5m，超过 max_displacement_m=0.4 → 截到 0.4m。
    TrackingConfig capped_cfg = cfg;
    capped_cfg.prediction.max_displacement_m = 0.4;
    TrackingControlLaw capped_law(capped_cfg);
    auto fast = MakePredictionSnapshot(1000);
    fast.target_velocity_valid_n = true;
    fast.target_velocity_valid_e = true;
    fast.target_velocity_e_mps = 50.0;
    const auto capped = capped_law.Update(fast, 1000);
    ASSERT_TRUE(capped.latency_compensated);
    EXPECT_NEAR(capped.beta_rel_deg, std::atan2(0.4, 4.0) * kRadToDeg, 1e-3);
}

TEST(TrackingControlLawTest, PredictionFallsBackWhenGatesReject) {
    TrackingConfig cfg = MakeConfig();
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    cfg.prediction.min_stable_frames = 2;
    auto make = [&]() {
        auto snap = MakePredictionSnapshot(1000);
        snap.target_velocity_valid_n = true;
        snap.target_velocity_valid_e = true;
        snap.target_velocity_e_mps = 2.0;
        return snap;
    };

    // Coast 预测态：不做时间戳外推叠加。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.track.is_predicted = true;
        snap.observation_time_ms = 1000;
        const auto out = law.Update(snap, 1000);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
    }
    // 重捕获未稳定（连续实测帧数不足）。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.track.consecutive_detected_frames = 1;
        const auto out = law.Update(snap, 1000);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
    }
    // 测距无效：失去距离尺度基准，不做视线平移预测。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.distance_valid = false;
        const auto out = law.Update(snap, 1000);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
    }
    // 目标速度缺失或非有限：回退实测反馈。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.target_velocity_valid_e = false;
        const auto out = law.Update(snap, 1000);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
    }
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.target_velocity_e_mps = std::numeric_limits<double>::quiet_NaN();
        const auto out = law.Update(snap, 1000);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_TRUE(std::isfinite(out.yaw_rate_dps));
        EXPECT_TRUE(std::isfinite(out.vx_mps));
    }
    // 观测年龄超限：禁用预测，但视觉仍按到达时间新鲜（不触发降级）。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.capture_time_ms = 700;  // 年龄 300ms > max 200ms
        const auto out = law.Update(snap, 1000);
        EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
        EXPECT_NEAR(out.observation_age_ms, 300.0, 1e-6);
    }
    // 采集时间戳在未来（钟域错乱）：禁用预测而非产生负年龄。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.capture_time_ms = 1100;
        const auto out = law.Update(snap, 1000);
        EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.observation_age_ms, 0.0, 1e-6);
    }
    // 预测落到机后（前向距离 ≤ 0）：整拍回退实测，不翻转目标。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.target_distance_m = 0.5;
        snap.target_velocity_n_mps = -10.0;
        snap.target_velocity_e_mps = 0.0;
        const auto out = law.Update(snap, 1000);
        EXPECT_FALSE(out.latency_compensated);
        EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-6);
        EXPECT_TRUE(std::isfinite(out.vx_mps));
        EXPECT_TRUE(std::isfinite(out.vz_mps));
    }
}

TEST(TrackingControlLawTest, PredictionFallsBackToE2eWhenCaptureMissing) {
    TrackingConfig cfg = MakeConfig();
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    TrackingControlLaw law(cfg);

    auto snap = MakeSnapshot(1000);
    snap.track.consecutive_detected_frames = 3;
    snap.track_time_ms = 950;    // 状态到达后已过 50ms
    snap.capture_time_ms = 0;    // 无采集时间戳
    snap.e2e_latency_ms = 50.0;  // 视觉链路时延 50ms → 总年龄 100ms
    snap.distance_valid = true;
    snap.target_distance_m = 4.0;
    snap.distance_time_ms = 1000;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_e_mps = 2.0;
    const auto out = law.Update(snap, 1000);

    ASSERT_TRUE(out.latency_compensated);
    EXPECT_NEAR(out.observation_age_ms, 100.0, 1e-6);
    EXPECT_NEAR(out.latency_lead_ms, 100.0, 1e-6);
    EXPECT_NEAR(out.beta_rel_deg, std::atan2(0.2, 4.0) * kRadToDeg, 1e-3);
}

// ---- 目标 NED 速度前馈（2026-12-29） ----

TEST(TrackingControlLawTest, TargetVelocityFeedforwardDrivesThreeChannels) {
    TrackingConfig cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);

    auto snap = MakeSnapshot(1000);
    snap.track.consecutive_detected_frames = 3;
    snap.capture_time_ms = 1000;
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;  // 等于 d_exp，距离 PID 误差 0
    snap.distance_time_ms = 1000;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_valid_d = true;
    snap.target_velocity_n_mps = 1.5;
    snap.target_velocity_e_mps = 2.0;
    snap.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);

    // 方位角速度 ω = (r_N·v_E − r_E·v_N)/r_h² = 10×2/100 = 0.2 rad/s。
    const double expected_yaw_ff =
        0.2 * kRadToDeg;  // 11.4592 dps
    EXPECT_NEAR(out.heading_feedforward_dps, expected_yaw_ff, 1e-3);
    EXPECT_NEAR(out.yaw_rate_dps, expected_yaw_ff, 1e-3);
    // 目标前向（北向）速度 1.5m/s 作为 vx 前馈；距离误差为 0，PID 不贡献。
    EXPECT_NEAR(out.range_feedforward_mps, 1.5, 1e-6);
    EXPECT_NEAR(out.vx_mps, 1.5, 1e-6);
    // 目标向下 0.5m/s → vz 前馈 0.5m/s。
    EXPECT_NEAR(out.vertical_feedforward_mps, 0.5, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.5, 1e-6);
    EXPECT_FALSE(out.latency_compensated);
}

TEST(TrackingControlLawTest, TargetVelocityFeedforwardRespectsLimitsAndGates) {
    TrackingConfig cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    cfg.heading.yaw_rate_limit_dps = 30.0;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.distance.approach_velocity_limit_mps = 3.0;
    auto make = [&]() {
        auto snap = MakeSnapshot(1000);
        snap.track.consecutive_detected_frames = 3;
        snap.capture_time_ms = 1000;
        snap.distance_valid = true;
        snap.target_distance_m = 10.0;
        snap.distance_time_ms = 1000;
        snap.target_velocity_valid_n = true;
        snap.target_velocity_valid_e = true;
        snap.target_velocity_valid_d = true;
        return snap;
    };

    // 极大目标速度：三路前馈必须被各自限幅钳住。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.target_velocity_e_mps = 50.0;   // 横向 50m/s
        snap.target_velocity_n_mps = 50.0;   // 远离 50m/s
        snap.target_velocity_d_mps = 50.0;   // 下降 50m/s
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.heading_feedforward_dps, 30.0, 1e-6);
        EXPECT_NEAR(out.vertical_feedforward_mps, 2.0, 1e-6);
        EXPECT_NEAR(out.range_feedforward_mps, 3.0, 1e-6);
        EXPECT_LE(out.yaw_rate_dps, 30.0 + 1e-6);
        EXPECT_LE(std::fabs(out.vz_mps), 2.0 + 1e-6);
        EXPECT_LE(out.vx_mps, 3.0 + 1e-6);
    }
    // Coast：前馈关闭，只保留预测路径的原反馈。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.track.is_predicted = true;
        snap.observation_time_ms = 1000;
        snap.target_velocity_e_mps = 2.0;
        snap.target_velocity_n_mps = 1.0;
        snap.target_velocity_d_mps = 0.5;
        const auto out = law.Update(snap, 1000);
        EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
        EXPECT_NEAR(out.yaw_rate_dps, 0.0, 1e-6);
        EXPECT_NEAR(out.vx_mps, 0.0, 1e-6);
    }
    // 测距无效：垂直/距离通道冻结，前馈也不得偷偷输出速度。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.distance_valid = false;
        snap.target_velocity_n_mps = 1.0;
        snap.target_velocity_e_mps = 2.0;
        snap.target_velocity_d_mps = 0.5;
        const auto out = law.Update(snap, 1000);
        EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    }
    // 仅水平速度有效：航向/距离前馈可用，垂直前馈必须为 0。
    {
        TrackingControlLaw law(cfg);
        auto snap = make();
        snap.target_velocity_valid_d = false;
        snap.target_velocity_n_mps = 1.0;
        snap.target_velocity_e_mps = 2.0;
        const auto out = law.Update(snap, 1000);
        EXPECT_GT(out.heading_feedforward_dps, 0.0);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 1.0);
    }
    // 前馈关闭（默认）：三路必须全 0，保持既有行为。
    {
        TrackingConfig off = cfg;
        off.feedforward.enabled = false;
        TrackingControlLaw law(off);
        auto snap = make();
        snap.target_velocity_n_mps = 1.5;
        snap.target_velocity_e_mps = 2.0;
        snap.target_velocity_d_mps = 0.5;
        const auto out = law.Update(snap, 1000);
        EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
        EXPECT_NEAR(out.vx_mps, 0.0, 1e-6);
        EXPECT_NEAR(out.vz_mps, 0.0, 1e-6);
    }
}

TEST(TrackingControlLawTest, LosInputRateLimitPassesFirstFrameAndLimitsWithoutEma) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.input_filter.enabled = true;
    cfg.input_filter.bearing_max_rate_dps = 90.0;
    cfg.input_filter.elevation_max_rate_dps = 60.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.vertical.vz_limit_mps = 1000.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 500.0;
    snap.track.center_y = 500.0;
    const auto out0 = law.Update(snap, 1000);
    ASSERT_NEAR(out0.beta_rel_deg, 0.0, 1e-9);

    // 首帧直通后，第二帧偏移 20px（原始 2.2906°）小于 90°/s×33ms=2.97° 的
    // 变化率上限：输出必须等于原始观测，不得再有 α=0.5 之类的 EMA 衰减。
    snap.track.center_x = 520.0;
    const auto out1 = law.Update(snap, 1033);
    const double raw1_deg = std::atan(20.0 / 500.0) * kRadToDeg;
    EXPECT_LT(raw1_deg, 90.0 * 0.033);
    EXPECT_NEAR(out1.beta_rel_deg, raw1_deg, 1e-9);

    // 偏移跳到 50px（原始 5.7106°）：只受变化率限幅约束，
    // 输出 = 上一拍 2.2906° + 90dps×0.033s = 5.2606°。
    snap.track.center_x = 550.0;
    const auto out2 = law.Update(snap, 1066);
    const double raw2_deg = std::atan(50.0 / 500.0) * kRadToDeg;
    EXPECT_GT(raw2_deg, raw1_deg + 90.0 * 0.033);
    EXPECT_NEAR(out2.beta_rel_deg, raw1_deg + 90.0 * 0.033, 1e-6);

    // 单帧误关联大跳变 200px：继续按变化率限幅，不把 21.8° 野值直接送进控制。
    snap.track.center_x = 700.0;
    const auto out3 = law.Update(snap, 1099);
    EXPECT_NEAR(out3.beta_rel_deg, raw1_deg + 2.0 * 90.0 * 0.033, 1e-6);

    // 关闭 input_filter 时同一跳变直接进入控制（保留旧行为回滚路径）。
    cfg.input_filter.enabled = false;
    TrackingControlLaw plain(cfg);
    auto plain_snap = MakeSnapshot(1000);
    plain_snap.track.center_x = 500.0;
    plain_snap.track.center_y = 500.0;
    (void)plain.Update(plain_snap, 1000);
    plain_snap.track.center_x = 700.0;
    const auto plain_out = plain.Update(plain_snap, 1066);
    EXPECT_NEAR(plain_out.beta_rel_deg,
                std::atan(200.0 / 500.0) * kRadToDeg, 0.01);
}

TEST(TrackingControlLawTest, ElevationInputRateLimiterBoundsJumpsWithoutEma) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.input_filter.enabled = true;
    cfg.input_filter.elevation_max_rate_dps = 60.0;
    cfg.vertical.vz_limit_mps = 1000.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 500.0;
    snap.track.center_y = 500.0;
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;
    snap.distance_time_ms = 1000;
    (void)law.Update(snap, 1000);

    // 垂直偏移 15px → 原始俯仰 1.7178°，小于 60°/s×33ms=1.98°：
    // 无 EMA 衰减，输出必须等于原始俯仰角。
    snap.track.center_y = 515.0;
    const auto out = law.Update(snap, 1033);
    const double raw15_deg = std::atan(15.0 / 500.0) * kRadToDeg;
    EXPECT_LT(raw15_deg, 60.0 * 0.033);
    EXPECT_NEAR(out.raw_alpha_cam_deg, raw15_deg, 1e-6);
    EXPECT_NEAR(out.filtered_alpha_cam_deg, raw15_deg, 1e-9);
    EXPECT_NEAR(out.alpha_deg, raw15_deg, 1e-9);
    // 垂直速度由限幅后的俯仰角经纯 P（0.1 m/s/deg）得到。
    EXPECT_NEAR(out.vz_mps, 0.1 * raw15_deg, 1e-6);

    // 单帧跳变到 60px（原始 6.8428°）：变化率限幅到 1.7178°+1.98°=3.6978°。
    snap.track.center_y = 560.0;
    const auto out2 = law.Update(snap, 1066);
    const double raw60_deg = std::atan(60.0 / 500.0) * kRadToDeg;
    EXPECT_GT(raw60_deg, raw15_deg + 60.0 * 0.033);
    EXPECT_NEAR(out2.raw_alpha_cam_deg, raw60_deg, 1e-6);
    EXPECT_NEAR(out2.alpha_deg, raw15_deg + 60.0 * 0.033, 1e-6);
    EXPECT_NEAR(out2.vz_mps, 0.1 * (raw15_deg + 60.0 * 0.033), 1e-6);
}

TEST(TrackingControlLawTest, DistanceInputRateLimiterBoundsOutliersWithoutEma) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.input_filter.enabled = true;
    cfg.input_filter.distance_max_rate_mps = 12.0;
    cfg.distance.d_exp_m = 10.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    snap.target_distance_m = 10.0;
    auto out = law.Update(snap, 1000);
    ASSERT_NEAR(out.predicted_distance_m, 10.0, 1e-9);

    // 正常缓变 0.2m：小于变化率上限 12m/s×0.033=0.396m，直接采用原始观测
    // 10.2m（无 EMA 衰减，旧 α=0.5 会得到 10.1m）。
    snap.distance_time_ms = 1033;
    snap.target_distance_m = 10.2;
    out = law.Update(snap, 1033);
    EXPECT_NEAR(out.raw_distance_m, 10.2, 1e-9);
    EXPECT_NEAR(out.filtered_distance_m, 10.2, 1e-9);
    EXPECT_NEAR(out.predicted_distance_m, 10.2, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.error, 0.2, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 0.5 * 0.2, 1e-9);

    // 单帧 20m 远距野值：仅被输入变化率限幅到 10.2+0.396=10.596m。
    snap.distance_time_ms = 1066;
    snap.target_distance_m = 20.0;
    out = law.Update(snap, 1066);
    EXPECT_NEAR(out.predicted_distance_m, 10.596, 1e-6);
    EXPECT_NEAR(out.distance_pid_terms.error, 10.596 - 10.0, 1e-6);

    // 恢复到 10.4m：落在单拍变化率上限内，直接采用 10.4m（无 EMA 残留）。
    snap.distance_time_ms = 1099;
    snap.target_distance_m = 10.4;
    out = law.Update(snap, 1099);
    EXPECT_NEAR(out.predicted_distance_m, 10.4, 1e-9);

    // 距离失效一拍必须复位限幅状态，恢复首帧直接取实测值。
    snap.distance_valid = false;
    snap.distance_time_ms = 1132;
    out = law.Update(snap, 1132);
    EXPECT_DOUBLE_EQ(out.predicted_distance_m, 0.0);
    snap.distance_valid = true;
    snap.distance_time_ms = 1165;
    snap.target_distance_m = 10.4;
    out = law.Update(snap, 1165);
    EXPECT_NEAR(out.predicted_distance_m, 10.4, 1e-6);
}

TEST(TrackingControlLawTest, InputRateLimitingPrecedesErrorAndPidWithoutEma) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.input_filter.enabled = true;
    // 隔离变化率限幅，验证“输入直通（无 EMA）→ 误差/PID”的关系。
    cfg.input_filter.bearing_max_rate_dps = 0.0;
    cfg.input_filter.elevation_max_rate_dps = 0.0;
    cfg.input_filter.distance_max_rate_mps = 0.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.vertical.vz_limit_mps = 1000.0;
    cfg.distance.d_exp_m = 10.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    snap.target_distance_m = 10.0;
    auto out = law.Update(snap, 1000);
    ASSERT_NEAR(out.filtered_distance_m, 10.0, 1e-9);

    // 观测距离跳 1m：无 EMA 低通，filtered 必须等于原始 11m；PID 的 error
    // 必须是 11-10=1.0m、p_term=0.5*1.0=0.5（旧 α=0.5 会是 0.5m/0.25）。
    snap.distance_time_ms = 1033;
    snap.target_distance_m = 11.0;
    out = law.Update(snap, 1033);
    EXPECT_NEAR(out.raw_distance_m, 11.0, 1e-9);
    EXPECT_NEAR(out.filtered_distance_m, 11.0, 1e-9);
    EXPECT_NEAR(out.predicted_distance_m, 11.0, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.error, 1.0, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 0.5, 1e-9);

    // 俯仰观测从 0° 跳到 3.4336°：控制内部 α 必须等于原始观测（无低通），
    // 垂直纯 P 项 0.1*α 直接使用该值。
    snap.track.center_y = 530.0;
    snap.distance_time_ms = 1066;
    snap.target_distance_m = 10.0;
    out = law.Update(snap, 1066);
    const double raw_alpha = std::atan(30.0 / 500.0) * kRadToDeg;
    EXPECT_NEAR(out.raw_alpha_cam_deg, raw_alpha, 1e-6);
    EXPECT_NEAR(out.filtered_alpha_cam_deg, raw_alpha, 1e-9);
    EXPECT_NEAR(out.alpha_deg, raw_alpha, 1e-9);
    EXPECT_NEAR(out.vz_mps, 0.1 * raw_alpha, 1e-6);
}

TEST(TrackingControlLawTest, InputRateLimiterBoundsMeasurementBeforeErrorAndPid) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.input_filter.enabled = true;
    cfg.input_filter.bearing_max_rate_dps = 90.0;
    cfg.input_filter.elevation_max_rate_dps = 60.0;
    cfg.input_filter.distance_max_rate_mps = 12.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;
    cfg.vertical.vz_limit_mps = 1000.0;
    cfg.distance.d_exp_m = 10.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = true;
    snap.distance_time_ms = 1000;
    snap.target_distance_m = 10.0;
    (void)law.Update(snap, 1000);

    // 下一拍同时注入距离 +1m 与俯仰 30px 跳变：先做变化率限幅再做误差/PID。
    // 距离：10 + 12×0.033 = 10.396m；俯仰：60×0.033 = 1.98°。
    snap.distance_time_ms = 1033;
    snap.target_distance_m = 11.0;
    snap.track.center_y = 530.0;
    const auto out = law.Update(snap, 1033);
    EXPECT_NEAR(out.raw_distance_m, 11.0, 1e-9);
    EXPECT_NEAR(out.filtered_distance_m, 10.396, 1e-6);
    EXPECT_NEAR(out.predicted_distance_m, 10.396, 1e-6);
    EXPECT_NEAR(out.distance_pid_terms.error, 10.396 - 10.0, 1e-6);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 0.5 * 0.396, 1e-6);
    EXPECT_NEAR(out.raw_alpha_cam_deg, std::atan(30.0 / 500.0) * kRadToDeg,
                1e-6);
    EXPECT_NEAR(out.filtered_alpha_cam_deg, 1.98, 1e-6);
    EXPECT_NEAR(out.alpha_deg, 1.98, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.1 * 1.98, 1e-6);
}

TEST(TrackingControlLawTest, CoastBypassesLosRateLimiterAndRearms) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.input_filter.enabled = true;
    cfg.input_filter.bearing_max_rate_dps = 90.0;
    cfg.heading.yaw_rate_limit_dps = 1000.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.track.center_x = 600.0;
    snap.track.center_y = 500.0;
    const auto measured0 = law.Update(snap, 1000);
    EXPECT_NEAR(measured0.beta_rel_deg,
                std::atan(100.0 / 500.0) * kRadToDeg, 0.01);

    // Coast：使用追踪器预测框本身，不受实测输入变化率限幅约束。
    snap.track.is_predicted = true;
    snap.observation_time_ms = 1033;
    snap.track_time_ms = 1000;
    snap.track.center_x = 650.0;
    const auto coast = law.Update(snap, 1033);
    EXPECT_NEAR(coast.beta_rel_deg,
                std::atan(150.0 / 500.0) * kRadToDeg, 0.01);
    EXPECT_TRUE(coast.coast_active);

    // 恢复实测首帧：限幅基线重新初始化，不携带 Coast 前状态（首帧直通）。
    snap.track.is_predicted = false;
    snap.observation_time_ms = 1066;
    snap.track_time_ms = 1066;
    snap.track.center_x = 600.0;
    const auto recovered = law.Update(snap, 1066);
    EXPECT_NEAR(recovered.beta_rel_deg,
                std::atan(100.0 / 500.0) * kRadToDeg, 0.01);

    // 恢复后下一帧再跳变 200px：变化率限幅以恢复首帧为基线重新生效。
    snap.observation_time_ms = 1099;
    snap.track_time_ms = 1099;
    snap.track.center_x = 700.0;
    const auto recovered_jump = law.Update(snap, 1099);
    const double raw100 = std::atan(100.0 / 500.0) * kRadToDeg;
    EXPECT_NEAR(recovered_jump.beta_rel_deg, raw100 + 90.0 * 0.033, 1e-6);
}

TEST(TrackingControlLawTest, TargetVelocityFeedsForwardDirectlyWithoutEma) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.feedforward.enabled = true;
    cfg.input_filter.enabled = true;
    cfg.input_filter.bearing_max_rate_dps = 0.0;
    cfg.input_filter.elevation_max_rate_dps = 0.0;
    cfg.input_filter.distance_max_rate_mps = 0.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;
    snap.distance_time_ms = 1000;
    snap.track.consecutive_detected_frames = 10;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_valid_d = true;
    snap.target_velocity_n_mps = 1.0;
    snap.target_velocity_e_mps = 0.0;
    snap.target_velocity_d_mps = 0.0;

    // 首拍初始化：前向 1m/s 目标 → 距离前馈 1m/s；方位前馈 0。
    auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.heading_feedforward_dps, 0.0, 1e-6);
    EXPECT_NEAR(out.range_feedforward_mps, 1.0, 1e-6);
    EXPECT_NEAR(out.vx_mps, 1.0, 1e-6);

    // 目标速度阶跃到 E=1m/s：控制端不做 EMA，直接使用 TargetEstimator 输出。
    // 方位前馈 = (10×1)/10² = 0.1rad/s = 5.7296dps，前向速度前馈 = 0m/s。
    // （旧 velocity_alpha=0.75 会得到 4.297dps / 0.25m/s 的滞后结果。）
    snap.distance_time_ms = 1033;
    snap.target_velocity_n_mps = 0.0;
    snap.target_velocity_e_mps = 1.0;
    out = law.Update(snap, 1033);
    EXPECT_NEAR(out.heading_feedforward_dps, 0.1 * kRadToDeg, 1e-6);
    EXPECT_NEAR(out.yaw_rate_dps, 0.1 * kRadToDeg, 1e-6);
    EXPECT_NEAR(out.range_feedforward_mps, 0.0, 1e-9);
    EXPECT_NEAR(out.vx_mps, 0.0, 1e-9);
}

TEST(TrackingControlLawTest, PredictionLeadUsesObservationAgeGainWithoutFilterLag) {
    auto cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 0.8;
    cfg.input_filter.enabled = true;

    auto snap = MakeSnapshot(1000);
    snap.capture_time_ms = 920;  // 观测年龄 80ms
    snap.e2e_latency_ms = 80.0;
    snap.track.consecutive_detected_frames = 10;
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;
    snap.distance_time_ms = 1000;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_n_mps = 0.0;
    snap.target_velocity_e_mps = 1.0;

    TrackingControlLaw law(cfg);
    const auto out = law.Update(snap, 1000);
    ASSERT_TRUE(out.latency_compensated);
    // 控制端无 EMA 低通：lead 只含 observation_age × prediction_gain，
    // 不再叠加 dt·(1-α)/α 的滤波滞后补偿。
    EXPECT_NEAR(out.latency_lead_ms, 80.0 * 0.8, 1e-9);

    // 开关 input_filter 对 lead 必须完全无影响（输入组只剩变化率限幅）。
    cfg.input_filter.enabled = false;
    TrackingControlLaw plain(cfg);
    const auto no_filter = plain.Update(snap, 1000);
    ASSERT_TRUE(no_filter.latency_compensated);
    EXPECT_NEAR(no_filter.latency_lead_ms, out.latency_lead_ms, 1e-9);
}

TEST(TrackingControlLawTest, PredictionLeadFadesWithoutEmaLag) {
    TrackingConfig cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    cfg.input_filter.enabled = true;

    auto snap = MakeSnapshot(1000);
    snap.capture_time_ms = 920;  // 观测年龄 80ms
    snap.e2e_latency_ms = 80.0;
    snap.track.consecutive_detected_frames = 10;
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;
    snap.distance_time_ms = 1000;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_n_mps = 1.0;
    snap.target_velocity_e_mps = 0.0;

    TrackingControlLaw law(cfg);
    const auto out = law.Update(snap, 1000);
    ASSERT_TRUE(out.latency_compensated);
    // 旧实现会在 80ms 上再叠加 α=0.7 的 14.2857ms EMA 滞后补偿；现已移除。
    EXPECT_NEAR(out.latency_lead_ms, 80.0, 1e-9);

    // 年龄超过衰减起点（120ms）后按 fade 衰减；160ms 位于 120~200ms 中段，
    // fade=0.5，lead=160×1.0×0.5=80ms（旧实现为 (160+14.2857)×0.5）。
    auto aged = snap;
    aged.capture_time_ms = 840;
    aged.e2e_latency_ms = 160.0;
    TrackingControlLaw law_aged(cfg);
    const auto out_aged = law_aged.Update(aged, 1000);
    ASSERT_TRUE(out_aged.latency_compensated);
    EXPECT_NEAR(out_aged.observation_age_ms, 160.0, 1e-6);
    EXPECT_NEAR(out_aged.latency_lead_ms, 160.0 * 0.5, 1e-9);

    // 关闭 input_filter 后衰减行为与 lead 完全一致。
    cfg.input_filter.enabled = false;
    TrackingControlLaw law_off(cfg);
    const auto out_off = law_off.Update(aged, 1000);
    ASSERT_TRUE(out_off.latency_compensated);
    EXPECT_NEAR(out_off.latency_lead_ms, out_aged.latency_lead_ms, 1e-9);
}

TEST(TrackingControlLawTest, PredictionUsesTargetVelocityDirectlyWithoutEma) {
    TrackingConfig cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.prediction.enabled = true;
    cfg.prediction.gain = 1.0;
    cfg.input_filter.enabled = true;
    cfg.input_filter.bearing_max_rate_dps = 0.0;
    cfg.input_filter.elevation_max_rate_dps = 0.0;
    cfg.input_filter.distance_max_rate_mps = 0.0;

    auto snap = MakeSnapshot(1000);
    snap.track.consecutive_detected_frames = 10;
    snap.capture_time_ms = 920;
    snap.e2e_latency_ms = 80.0;
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;
    snap.distance_time_ms = 1000;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_n_mps = 1.0;
    snap.target_velocity_e_mps = 0.0;

    TrackingControlLaw law(cfg);
    const auto out0 = law.Update(snap, 1000);
    ASSERT_TRUE(out0.latency_compensated);
    EXPECT_NEAR(out0.latency_lead_ms, 80.0, 1e-9);

    // 第二拍目标速度阶跃为纯东向 1m/s：预测必须立即使用 TargetEstimator 的
    // 原始新速度，不得残留 EMA 旧值（旧 α=0.75 会得到 vN=0.25,vE=0.75）。
    snap.capture_time_ms = 953;
    snap.track_time_ms = 1033;
    snap.distance_time_ms = 1033;
    snap.target_velocity_n_mps = 0.0;
    snap.target_velocity_e_mps = 1.0;
    const auto out1 = law.Update(snap, 1033);
    ASSERT_TRUE(out1.latency_compensated);
    EXPECT_NEAR(out1.observation_age_ms, 80.0, 1e-6);
    EXPECT_NEAR(out1.latency_lead_ms, 80.0, 1e-9);
    // r0=(10,0,0)、delta=(0,1×0.08,0) → β=atan2(0.08,10)。
    EXPECT_NEAR(out1.beta_rel_deg, std::atan2(0.08, 10.0) * kRadToDeg, 1e-4);
    EXPECT_NEAR(out1.predicted_distance_m, 10.0, 1e-3);
}

TEST(TrackingControlLawTest, FeedforwardStillRespectsProductionSlewLimits) {
    TrackingConfig cfg = MakeConfig();
    cfg.control.frequency_hz = 30.0;
    cfg.feedforward.enabled = true;
    cfg.input_filter.enabled = true;
    cfg.heading.yaw_rate_limit_dps = 60.0;
    cfg.heading.yaw_slew_limit_dps2 = 180.0;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.accel_limit.ax_mps2 = 3.0;
    cfg.accel_limit.az_mps2 = 1.5;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 10.0;

    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.attitude_present = true;
    snap.attitude_time_ms = 1000;
    snap.track.tracked = true;
    snap.track_time_ms = 1000;
    snap.track.consecutive_detected_frames = 10;
    snap.distance_valid = true;
    snap.target_distance_m = 10.0;  // 等于 d_exp，隔离距离 PID
    snap.distance_time_ms = 1000;
    snap.target_velocity_valid_n = true;
    snap.target_velocity_valid_e = true;
    snap.target_velocity_valid_d = true;
    snap.target_velocity_n_mps = 50.0;
    snap.target_velocity_e_mps = 50.0;
    snap.target_velocity_d_mps = 50.0;

    const auto out = law.Update(snap, 1000);
    const double dt_s = 1.0 / 30.0;
    // 目标速度直接来自 TargetEstimator（无控制端 EMA）：前馈本身先被硬限幅
    // 钳住，再由首拍 slew 从 0 限速拉起，证明安全 slew/硬限幅仍然生效。
    EXPECT_NEAR(out.heading_feedforward_dps, 60.0, 1e-6);
    EXPECT_NEAR(out.vertical_feedforward_mps, 2.0, 1e-6);
    EXPECT_NEAR(out.range_feedforward_mps, 10.0, 1e-6);
    EXPECT_NEAR(out.yaw_rate_dps, 180.0 * dt_s, 1e-6);
    EXPECT_NEAR(out.vz_mps, 1.5 * dt_s, 1e-6);
    EXPECT_NEAR(out.vx_mps, 3.0 * dt_s, 1e-6);
}

}  // namespace
