// =============================================================================
// tracking_control_law_test.cpp —— TrackingControlLaw 主控律单元测试
//
// 2026-12-30 完整重构后：控制律只消费新的 ControlSnapshot（RelativeTargetEstimate
// + 视觉锁定/预测/流状态 + 自机姿态与 NED 速度），不再有像素/相机角/原始距离
// 输入、输入变化率限幅、预测 lead/fade、旧 TargetState 速度或 no_distance_action。
//
// 覆盖（物理追踪思路 §2.3 / §4 / §5 / §6 / §7 / §9）：
//   - 姿态缺失/超龄、视觉流超龄、未锁定刹车、相对估计位置无效降级与优先级；
//   - 进入刹车/降级时 PID 与全部限幅器复位、积分清零；
//   - 航向相对方位角/回绕/限幅/slew/PI/积分分离/位置式/前馈；
//   - 垂直 P/I、前馈、速度/加速度限幅、range_valid=false 冻结但航向继续；
//   - 距离 PID/PI、制动包络（含速度滞后）、slew、方向限幅、前馈叠加；
//   - Coast 标志、使用估计值、range 无效冻结；
//   - 前馈门控（配置/速度有效/几何/range）与三路限幅；
//   - 诊断字段回显、Reset、dt 时钟回退/上限、机体系→NED 旋转。
// =============================================================================

#include <algorithm>
#include <cmath>
#include <cstdint>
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

/// 测试基准配置：大加速度限幅使限幅器近似透明，便于独立验证各通道数学；
/// d_exp=2.0m 与生产整定一致。
TrackingConfig MakeConfig() {
    TrackingConfig cfg;
    cfg.control.frequency_hz = 20.0;
    cfg.control.attitude_stale_ms = 300;
    cfg.heading.mode = HeadingMode::kRate;
    cfg.heading.gain = 1.0;
    cfg.heading.integral_gain = 0.0;
    cfg.heading.integral_limit = 0.0;
    cfg.heading.integral_separation_deg = 0.0;
    cfg.heading.yaw_rate_limit_dps = 30.0;
    cfg.heading.yaw_slew_limit_dps2 = 100000.0;
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.integral_gain = 0.0;
    cfg.vertical.integral_limit = 0.0;
    cfg.vertical.integral_separation_deg = 0.0;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.distance.d_exp_m = 2.0;
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 0.0;
    cfg.distance.kd = 0.0;
    cfg.distance.integral_limit = 0.0;
    cfg.distance.derivative_filter_coef = 0.0;
    cfg.distance.integral_separation_m = 0.0;
    cfg.distance.velocity_lag_s = 0.0;
    cfg.distance.approach_velocity_limit_mps = 3.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.accel_limit.ax_mps2 = 1000.0;
    cfg.accel_limit.ay_mps2 = 1000.0;
    cfg.accel_limit.az_mps2 = 1000.0;
    cfg.feedforward.enabled = false;
    cfg.feedforward.heading_gain = 1.0;
    cfg.feedforward.vertical_gain = 1.0;
    cfg.feedforward.range_gain = 1.0;
    return cfg;
}

/// 默认快照：视觉锁定、观测流新鲜、目标正前方 forward_range 米、姿态新鲜、
/// 自身静止、估计器 position/range 有效。forward_range 默认等于 d_exp=2.0m。
ControlSnapshot MakeSnapshot(std::int64_t now_ms,
                             double forward_range_m = 2.0) {
    ControlSnapshot s;
    s.target.position_n_m = forward_range_m;
    s.target.position_e_m = 0.0;
    s.target.position_d_m = 0.0;
    s.target.forward_range_m = forward_range_m;
    s.target.forward_range_std_m = 0.05;
    s.target.slant_range_m = forward_range_m;
    s.target.position_valid = true;
    s.target.range_valid = true;
    s.target.is_coasting = false;
    s.target.target_velocity_valid = false;
    s.target.measurement_age_ms = 0;
    s.target.range_age_ms = 0;
    s.target.position_std_n_m = 0.1;
    s.target.position_std_e_m = 0.1;
    s.target.position_std_d_m = 0.1;
    s.target.velocity_std_n_mps = 0.2;
    s.target.velocity_std_e_mps = 0.2;
    s.target.velocity_std_d_mps = 0.2;
    s.visual_locked = true;
    s.visual_predicted = false;
    s.visual_stream_stale = false;
    s.attitude_present = true;
    s.attitude_time_ms = now_ms;
    s.roll_rad = 0.0;
    s.pitch_rad = 0.0;
    s.yaw_rad = 0.0;
    s.velocity_x_mps = 0.0;
    s.velocity_y_mps = 0.0;
    s.velocity_z_mps = 0.0;
    return s;
}

/// 把估计器相对 NED 位置设为给定方位角/水平斜距/相对高度（下正）。
void SetPolar(ControlSnapshot& s, double azimuth_deg, double rho_m,
              double rel_down_m = 0.0) {
    s.target.position_n_m = rho_m * std::cos(azimuth_deg * kDegToRad);
    s.target.position_e_m = rho_m * std::sin(azimuth_deg * kDegToRad);
    s.target.position_d_m = rel_down_m;
}

// =============================================================================
// 一、模式门控：姿态/视觉流/未锁定/估计无效 与降级优先级
// =============================================================================

TEST(TrackingControlLawTest, AttitudeMissingDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.attitude_present = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
    EXPECT_FALSE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
}

TEST(TrackingControlLawTest, AttitudeStaleDegradesAtBoundary) {
    TrackingControlLaw law(MakeConfig());
    // 恰好等于 attitude_stale_ms（300ms）仍新鲜。
    auto fresh = MakeSnapshot(1000);
    fresh.attitude_time_ms = 700;
    const auto fresh_out = law.Update(fresh, 1000);
    EXPECT_EQ(fresh_out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(fresh_out.valid);

    auto stale = MakeSnapshot(1050);
    stale.attitude_time_ms = 749;  // 301 ms 前 > 300 ms 阈值
    const auto out = law.Update(stale, 1050);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
    EXPECT_FALSE(out.valid);
}

TEST(TrackingControlLawTest, VisionStreamStaleDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.visual_stream_stale = true;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kVisionStale);
    EXPECT_FALSE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
}

TEST(TrackingControlLawTest, AttitudeStaleBeatsVisionStale) {
    // 降级优先级：姿态校验在前（§9.2 姿态过期禁止一切空间转换）
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.attitude_present = false;
    snap.visual_stream_stale = true;
    snap.visual_locked = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
}

TEST(TrackingControlLawTest, VisionStaleBeatsUnlockedBrake) {
    // 观测流超龄/断流必须先降级，不得伪装成正常刹车指令。
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.visual_stream_stale = true;
    snap.visual_locked = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kVisionStale);
    EXPECT_FALSE(out.valid);
}

TEST(TrackingControlLawTest, NotLockedBrakes) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.visual_locked = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kBrakeHover);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kNone);
    EXPECT_TRUE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);
    EXPECT_DOUBLE_EQ(out.yaw_deg, 0.0);
}

TEST(TrackingControlLawTest, UnlockedBrakeBeatsInvalidEstimate) {
    // 未锁定优先走刹车；即使估计器同时 invalid 也不再进入正常控制。
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.visual_locked = false;
    snap.target.position_valid = false;
    snap.target.range_valid = false;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kBrakeHover);
    EXPECT_TRUE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
}

TEST(TrackingControlLawTest, LockedButInvalidEstimateDegrades) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.target.position_valid = false;
    snap.target.position_n_m = 5.0;
    snap.target.position_e_m = 1.0;
    snap.target.position_d_m = 0.5;
    const auto out = law.Update(snap, 1000);
    EXPECT_EQ(out.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kRelativeEstimateInvalid);
    EXPECT_FALSE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    EXPECT_FALSE(out.estimate_position_valid);
}

TEST(TrackingControlLawTest, PredictedCoastTimeoutOutputsZeroVelocityBrake) {
    // 视觉流仍以预测帧存活但估计位置已超时（Invalid）：不得停发意图，
    // 应输出有效零速刹车，避免 FC 超龄 COAST 前出现无控窗口。
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1300);
    snap.visual_locked = true;
    snap.visual_predicted = true;
    snap.visual_stream_stale = false;
    snap.target.position_valid = false;
    snap.target.range_valid = false;
    snap.target.is_coasting = true;
    snap.target.position_n_m = 5.0;
    const auto out = law.Update(snap, 1300);
    EXPECT_EQ(out.mode, ControlMode::kBrakeHover);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kNone);
    EXPECT_TRUE(out.valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);
}

TEST(TrackingControlLawTest, CoastFlagFollowsEstimatorState) {
    auto cfg = MakeConfig();
    TrackingControlLaw law(cfg);

    // (a) 仅 visual_predicted 为真 → coast_active。
    auto a = MakeSnapshot(1000);
    a.visual_predicted = true;
    const auto out_a = law.Update(a, 1000);
    EXPECT_EQ(out_a.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out_a.coast_active);
    EXPECT_FALSE(out_a.estimate_coasting);

    // (b) 仅估计器 is_coasting 为真 → coast_active，且回显 estimate_coasting。
    auto b = MakeSnapshot(1050);
    b.target.is_coasting = true;
    const auto out_b = law.Update(b, 1050);
    EXPECT_TRUE(out_b.coast_active);
    EXPECT_TRUE(out_b.estimate_coasting);

    // (c) 仅 range_valid=false → coast_active。
    auto c = MakeSnapshot(1100);
    c.target.range_valid = false;
    const auto out_c = law.Update(c, 1100);
    EXPECT_TRUE(out_c.coast_active);
    EXPECT_FALSE(out_c.estimate_range_valid);

    // (d) 三者均正常 → 非 Coast。
    auto d = MakeSnapshot(1150);
    const auto out_d = law.Update(d, 1150);
    EXPECT_FALSE(out_d.coast_active);
}

TEST(TrackingControlLawTest, CoastUsesEstimateValuesForAllChannels) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);

    auto snap = MakeSnapshot(1000, 3.0);
    SetPolar(snap, 10.0, 2.0, 0.5);
    snap.visual_predicted = true;
    snap.target.is_coasting = true;
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 0.5;
    snap.target.target_velocity_e_mps = 0.5;
    snap.target.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);

    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_TRUE(out.coast_active);
    EXPECT_TRUE(out.estimate_coasting);
    EXPECT_TRUE(out.estimate_position_valid);
    EXPECT_TRUE(out.estimate_range_valid);

    const double n = 2.0 * std::cos(10.0 * kDegToRad);
    const double e = 2.0 * std::sin(10.0 * kDegToRad);
    const double alpha_deg = std::atan2(0.5, 2.0) * kRadToDeg;
    const double omega_radps = (n * 0.5 - e * 0.5) / (n * n + e * e);
    const double heading_ff_dps = omega_radps * kRadToDeg;

    EXPECT_NEAR(out.beta_rel_deg, 10.0, 1e-9);
    EXPECT_NEAR(out.alpha_deg, alpha_deg, 1e-9);
    EXPECT_NEAR(out.heading_feedforward_dps, heading_ff_dps, 1e-9);
    EXPECT_NEAR(out.vertical_feedforward_mps, 0.5, 1e-9);
    EXPECT_NEAR(out.range_feedforward_mps, 0.5, 1e-9);  // vN 投影
    EXPECT_NEAR(out.yaw_rate_dps, 10.0 + heading_ff_dps, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg + 0.5, 1e-6);
    EXPECT_NEAR(out.vx_mps, 0.5 * (3.0 - 2.0) + 0.5, 1e-6);
}

TEST(TrackingControlLawTest, CoastWithInvalidRangeFreezesOnlyVxVz) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000, 5.0);
    SetPolar(snap, 20.0, 4.0, 0.5);
    snap.visual_predicted = true;
    snap.target.is_coasting = true;
    snap.target.range_valid = false;
    const auto out = law.Update(snap, 1000);

    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_TRUE(out.coast_active);
    EXPECT_FALSE(out.estimate_range_valid);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    // 航向通道仍使用估计位置继续工作。
    EXPECT_NEAR(out.beta_rel_deg, 20.0, 1e-9);
    EXPECT_GT(out.yaw_rate_dps, 0.0);
    EXPECT_NEAR(out.alpha_deg, std::atan2(0.5, 4.0) * kRadToDeg, 1e-9);
}

// =============================================================================
// 二、进入刹车/降级复位 PID 与全部限幅器
// =============================================================================

constexpr double kPrimeRhoM = 6.0;
constexpr double kPrimeAzimuthDeg = 20.0;
constexpr double kPrimeRelDownM = 1.0;

/// 复位类测试配置：较小的 ax/az 与航向 slew，使限幅器状态可观测；
/// 距离启用积分以验证复位时积分清零。
TrackingConfig MakeResetConfig() {
    TrackingConfig cfg = MakeConfig();
    cfg.accel_limit.ax_mps2 = 2.0;
    cfg.accel_limit.az_mps2 = 1.5;
    cfg.heading.yaw_slew_limit_dps2 = 180.0;
    cfg.heading.yaw_rate_limit_dps = 60.0;
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 0.2;
    cfg.distance.integral_limit = 20.0;
    cfg.vertical.vz_gain_mps_per_deg = 0.2;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.feedforward.enabled = false;
    return cfg;
}

ControlSnapshot MakePrimeSnapshot(std::int64_t now_ms) {
    const double forward_range_m =
        kPrimeRhoM * std::cos(kPrimeAzimuthDeg * kDegToRad);
    auto s = MakeSnapshot(now_ms, forward_range_m);
    SetPolar(s, kPrimeAzimuthDeg, kPrimeRhoM, kPrimeRelDownM);
    return s;
}

/// 连续运行 40 拍（2s）把 vx/vz/yaw_rate 推到饱和区、距离积分推到限幅。
ControlOutput PrimeControllers(TrackingControlLaw& law, std::int64_t& t) {
    ControlOutput out;
    for (int i = 0; i < 40; ++i) {
        t += 50;
        out = law.Update(MakePrimeSnapshot(t), t);
    }
    return out;
}

void ExpectPrimedSaturated(const ControlOutput& primed) {
    ASSERT_EQ(primed.mode, ControlMode::kVelocityHeading);
    EXPECT_NEAR(primed.vx_mps, 3.0, 1e-9);
    EXPECT_NEAR(primed.yaw_rate_dps, kPrimeAzimuthDeg, 1e-9);
    const double alpha_deg =
        std::atan2(kPrimeRelDownM, kPrimeRhoM) * kRadToDeg;
    EXPECT_NEAR(primed.vz_mps, 0.2 * alpha_deg, 1e-9);
    EXPECT_GT(primed.distance_pid_terms.integral, 5.0);
}

/// 复位后的首拍：vx/vz/yaw_rate 必须从 0 按 slew 爬坡，距离积分重新累计。
void ExpectControllersRestartedFromZero(const ControlOutput& out) {
    const double dt = 1.0 / 20.0;
    const double delta_d =
        kPrimeRhoM * std::cos(kPrimeAzimuthDeg * kDegToRad) - 2.0;
    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kNone);
    EXPECT_NEAR(out.vx_mps, 2.0 * dt, 1e-9);
    EXPECT_NEAR(out.vz_mps, 1.5 * dt, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 180.0 * dt, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.integral, delta_d * dt, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.i_term, 0.2 * delta_d * dt, 1e-9);
}

TEST(TrackingControlLawTest, AttitudeStaleResetsPidAndLimiters) {
    TrackingControlLaw law(MakeResetConfig());
    std::int64_t t = 1000;
    ExpectPrimedSaturated(PrimeControllers(law, t));

    auto stale = MakePrimeSnapshot(t + 50);
    stale.attitude_present = false;
    const auto degraded = law.Update(stale, t + 50);
    ASSERT_EQ(degraded.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(degraded.degraded_reason, DegradedReason::kAttitudeStale);
    EXPECT_FALSE(degraded.valid);
    EXPECT_FALSE(degraded.distance_pid_terms.valid);

    t += 100;
    ExpectControllersRestartedFromZero(law.Update(MakePrimeSnapshot(t), t));
}

TEST(TrackingControlLawTest, VisionStreamStaleResetsPidAndLimiters) {
    TrackingControlLaw law(MakeResetConfig());
    std::int64_t t = 1000;
    ExpectPrimedSaturated(PrimeControllers(law, t));

    auto stale = MakePrimeSnapshot(t + 50);
    stale.visual_stream_stale = true;
    const auto degraded = law.Update(stale, t + 50);
    ASSERT_EQ(degraded.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(degraded.degraded_reason, DegradedReason::kVisionStale);
    EXPECT_FALSE(degraded.valid);
    EXPECT_FALSE(degraded.distance_pid_terms.valid);

    t += 100;
    ExpectControllersRestartedFromZero(law.Update(MakePrimeSnapshot(t), t));
}

TEST(TrackingControlLawTest, BrakeEntryResetsPidAndLimiters) {
    TrackingControlLaw law(MakeResetConfig());
    std::int64_t t = 1000;
    ExpectPrimedSaturated(PrimeControllers(law, t));

    auto unlocked = MakePrimeSnapshot(t + 50);
    unlocked.visual_locked = false;
    const auto brake = law.Update(unlocked, t + 50);
    ASSERT_EQ(brake.mode, ControlMode::kBrakeHover);
    EXPECT_TRUE(brake.valid);
    EXPECT_DOUBLE_EQ(brake.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(brake.vz_mps, 0.0);
    EXPECT_DOUBLE_EQ(brake.yaw_rate_dps, 0.0);
    EXPECT_FALSE(brake.distance_pid_terms.valid);

    t += 100;
    ExpectControllersRestartedFromZero(law.Update(MakePrimeSnapshot(t), t));
}

TEST(TrackingControlLawTest, InvalidEstimateResetsPidAndLimiters) {
    TrackingControlLaw law(MakeResetConfig());
    std::int64_t t = 1000;
    ExpectPrimedSaturated(PrimeControllers(law, t));

    auto invalid = MakePrimeSnapshot(t + 50);
    invalid.target.position_valid = false;
    const auto degraded = law.Update(invalid, t + 50);
    ASSERT_EQ(degraded.mode, ControlMode::kDegradedHold);
    EXPECT_EQ(degraded.degraded_reason, DegradedReason::kRelativeEstimateInvalid);
    EXPECT_FALSE(degraded.valid);
    EXPECT_FALSE(degraded.distance_pid_terms.valid);

    t += 100;
    ExpectControllersRestartedFromZero(law.Update(MakePrimeSnapshot(t), t));
}

// =============================================================================
// 三、水平航向通道（§4.2）
// =============================================================================

TEST(TrackingControlLawTest, HeadingRateMapsRelativeAzimuthToYawRate) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 20.0, 4.0);
    const auto out = law.Update(snap, 1000);
    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_NEAR(out.beta_rel_deg, 20.0, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 20.0, 1e-6);
    EXPECT_DOUBLE_EQ(out.yaw_deg, 0.0);
}

TEST(TrackingControlLawTest, HeadingUsesAzimuthRelativeToCurrentYaw) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = 30.0 * kDegToRad;
    SetPolar(snap, 50.0, 4.0);  // 目标真方位 50°、自机航向 30° → 相对 20°
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.beta_rel_deg, 20.0, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 20.0, 1e-6);
}

TEST(TrackingControlLawTest, HeadingWrapsRelativeAzimuthAcross180) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = 170.0 * kDegToRad;
    SetPolar(snap, -170.0, 4.0);  // -170 - 170 = -340 → 回绕 +20°
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.beta_rel_deg, 20.0, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 20.0, 1e-6);
}

TEST(TrackingControlLawTest, HeadingRateClampsToYawRateLimit) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 60.0, 4.0);  // 60° > 30dps 上限
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.yaw_rate_dps, 30.0, 1e-9);
}

TEST(TrackingControlLawTest, HeadingYawRateSlewFromZero) {
    auto cfg = MakeConfig();
    cfg.heading.yaw_slew_limit_dps2 = 180.0;
    cfg.heading.yaw_rate_limit_dps = 60.0;
    TrackingControlLaw law(cfg);

    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 60.0, 4.0);
    const auto first = law.Update(snap, 1000);  // 首拍 dt=1/20=0.05 → 9 dps
    EXPECT_NEAR(first.yaw_rate_dps, 9.0, 1e-9);

    auto second_snap = MakeSnapshot(1050);
    SetPolar(second_snap, 60.0, 4.0);
    const auto second = law.Update(second_snap, 1050);
    EXPECT_NEAR(second.yaw_rate_dps, 18.0, 1e-9);

    for (std::int64_t t = 1100; t <= 1400; t += 50) {
        auto s = MakeSnapshot(t);
        SetPolar(s, 60.0, 4.0);
        law.Update(s, t);
    }
    auto settled_snap = MakeSnapshot(1450);
    SetPolar(settled_snap, 60.0, 4.0);
    const auto settled = law.Update(settled_snap, 1450);
    EXPECT_NEAR(settled.yaw_rate_dps, 60.0, 1e-9);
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
    // 目标以 10dps 匀速横移；纯 P 稳态偏差 ω/0.9=11.1°，PI 必须压到 0。
    const double omega_t = 10.0;
    const double dt = 0.1;
    double target_az = 0.0;
    double yaw = 0.0;
    double last_error_deg = 0.0;
    ControlOutput out;
    std::int64_t now = 1000;
    for (int i = 0; i < 150; ++i) {
        now += 100;
        target_az += omega_t * dt;
        last_error_deg = target_az - yaw;
        auto snap = MakeSnapshot(now);
        snap.yaw_rad = yaw * kDegToRad;
        SetPolar(snap, target_az, 4.0);
        out = law.Update(snap, now);
        yaw += out.yaw_rate_dps * dt;
    }
    EXPECT_NEAR(last_error_deg, 0.0, 0.3)
        << "匀速目标稳态方位偏差必须归零（纯 P 会停在 ω/0.9=11.1°）";
    EXPECT_NEAR(out.yaw_rate_dps, omega_t, 0.3)
        << "稳态偏航角速度应等于目标角速率";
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

    std::int64_t now = 1000;
    ControlOutput out;
    for (int i = 0; i < 10; ++i) {
        now += 100;
        auto snap = MakeSnapshot(now);
        SetPolar(snap, 20.0, 4.0);  // 20° > 3° 分离门限
        out = law.Update(snap, now);
    }
    EXPECT_NEAR(out.yaw_rate_dps, 18.0, 1e-4)
        << "超过 integral_separation_deg 时积分必须冻结，不得在未饱和大阶跃上累积";
}

TEST(TrackingControlLawTest, PositionModeComposesAbsoluteHeading) {
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = 45.0 * kDegToRad;
    SetPolar(snap, 65.0, 4.0);  // 相对 20°
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.beta_rel_deg, 20.0, 1e-9);
    EXPECT_NEAR(out.yaw_deg, 65.0, 1e-6);
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);
}

TEST(TrackingControlLawTest, PositionModeWrapsAround180) {
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    snap.yaw_rad = 175.0 * kDegToRad;
    const double target_az_deg = -173.6901;  // 等价 186.3099°
    SetPolar(snap, target_az_deg, 4.0);
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.beta_rel_deg, 11.3099, 1e-6);
    EXPECT_NEAR(out.yaw_deg, -173.6901, 1e-4);
    EXPECT_GT(out.yaw_deg, -180.0);
    EXPECT_LT(out.yaw_deg, 180.0);
}

TEST(TrackingControlLawTest, PositionModeYawDegLimiterSlews) {
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    cfg.heading.yaw_slew_limit_dps2 = 180.0;
    TrackingControlLaw law(cfg);

    auto s1 = MakeSnapshot(1000);
    SetPolar(s1, 20.0, 4.0);
    const auto first = law.Update(s1, 1000);
    EXPECT_NEAR(first.yaw_deg, 9.0, 1e-9);  // 180dps² × 0.05s

    auto s2 = MakeSnapshot(1050);
    SetPolar(s2, 20.0, 4.0);
    const auto second = law.Update(s2, 1050);
    EXPECT_NEAR(second.yaw_deg, 18.0, 1e-9);

    auto s3 = MakeSnapshot(1100);
    SetPolar(s3, 20.0, 4.0);
    const auto third = law.Update(s3, 1100);
    EXPECT_NEAR(third.yaw_deg, 20.0, 1e-9);
}

TEST(TrackingControlLawTest, PositionModeOutputUsesBetaOnlyWithoutHeadingFeedforward) {
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 10.0, 2.0);
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_e_mps = 2.0;  // 航向前馈诊断应算出并被限幅
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.beta_rel_deg, 10.0, 1e-9);
    EXPECT_NEAR(out.yaw_deg, 10.0, 1e-6);  // 只有 gain×β_rel
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);
    EXPECT_NEAR(out.heading_feedforward_dps, 30.0, 1e-6);
}

// 航向通道有效位（2026-12-30）：速率式对准后 yaw_rate=0 仍是“显式保持航向”，
// 必须由 yaw_rate_valid 表达；否则 FlightController 按数值非零判定会把
// 该指令当作“未指定航向”忽略。
TEST(TrackingControlLawTest, RateModeZeroYawRateMarksChannelValid) {
    TrackingControlLaw law(MakeConfig());  // 默认 rate 模式
    auto aligned = MakeSnapshot(1000);
    SetPolar(aligned, 0.0, 4.0);  // 目标正前方 → β_rel=0 → yaw_rate=0
    const auto aligned_out = law.Update(aligned, 1000);
    EXPECT_NEAR(aligned_out.beta_rel_deg, 0.0, 1e-9);
    EXPECT_DOUBLE_EQ(aligned_out.yaw_rate_dps, 0.0);
    EXPECT_TRUE(aligned_out.yaw_rate_valid)
        << "速率式对准后 yaw_rate=0 必须带显式有效位（保持航向）";
    EXPECT_FALSE(aligned_out.yaw_valid);
    EXPECT_DOUBLE_EQ(aligned_out.yaw_deg, 0.0);

    auto offset = MakeSnapshot(1050);
    SetPolar(offset, 12.0, 4.0);
    const auto offset_out = law.Update(offset, 1050);
    EXPECT_NEAR(offset_out.yaw_rate_dps, 12.0, 1e-6);
    EXPECT_TRUE(offset_out.yaw_rate_valid);
    EXPECT_FALSE(offset_out.yaw_valid);
}

// 航向通道有效位（2026-12-30）：位置式 yaw_deg=0°（正北）必须显式有效，
// 兼容历史“yaw_deg!=0 即指定航向”的旧约定不再足以表达正北。
TEST(TrackingControlLawTest, PositionModeZeroYawDegMarksHeadingValid) {
    auto cfg = MakeConfig();
    cfg.heading.mode = HeadingMode::kPosition;
    TrackingControlLaw law(cfg);
    auto aligned = MakeSnapshot(1000);
    aligned.yaw_rad = 0.0;
    SetPolar(aligned, 0.0, 4.0);  // 目标正北且当前朝北 → yaw_deg=0°
    const auto out = law.Update(aligned, 1000);
    EXPECT_DOUBLE_EQ(out.yaw_deg, 0.0);
    EXPECT_TRUE(out.yaw_valid) << "位置式 yaw=0°（正北）必须显式有效";
    EXPECT_FALSE(out.yaw_rate_valid);
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);

    auto rotated = MakeSnapshot(1050);
    rotated.yaw_rad = 45.0 * kDegToRad;
    SetPolar(rotated, 65.0, 4.0);
    const auto rotated_out = law.Update(rotated, 1050);
    EXPECT_NEAR(rotated_out.yaw_deg, 65.0, 1e-6);
    EXPECT_TRUE(rotated_out.yaw_valid);
    EXPECT_FALSE(rotated_out.yaw_rate_valid);
}

// 刹车/降级路径不指定航向：两个有效位必须保持 false（不得把 0 值误当有效）。
TEST(TrackingControlLawTest, BrakeAndDegradeDoNotMarkHeadingValid) {
    TrackingControlLaw law(MakeConfig());
    auto brake_snap = MakeSnapshot(1000);
    brake_snap.visual_locked = false;
    const auto brake = law.Update(brake_snap, 1000);
    ASSERT_EQ(brake.mode, ControlMode::kBrakeHover);
    EXPECT_FALSE(brake.yaw_valid);
    EXPECT_FALSE(brake.yaw_rate_valid);

    auto degrade_snap = MakeSnapshot(1050);
    degrade_snap.attitude_present = false;
    const auto degraded = law.Update(degrade_snap, 1050);
    ASSERT_EQ(degraded.mode, ControlMode::kDegradedHold);
    EXPECT_FALSE(degraded.yaw_valid);
    EXPECT_FALSE(degraded.yaw_rate_valid);
}

TEST(TrackingControlLawTest, ProfileReturnsConfiguredValue) {
    TrackingControlLaw law(MakeConfig(), VisualProfile::kJammer);
    EXPECT_EQ(law.Profile(), VisualProfile::kJammer);
}

// =============================================================================
// 四、垂直速度通道（§5）
// =============================================================================

TEST(TrackingControlLawTest, VerticalOffsetDrivesVz) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 0.0, 2.0, 0.5);
    const auto out = law.Update(snap, 1000);
    const double alpha_deg = std::atan2(0.5, 2.0) * kRadToDeg;
    EXPECT_NEAR(out.alpha_deg, alpha_deg, 1e-9);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
    EXPECT_EQ(out.mode, ControlMode::kVelocityHeading);
}

TEST(TrackingControlLawTest, VerticalVelocityClamped) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 0.0, 2.0, 5.0);  // α≈68° × 0.1 > 2 上限
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vz_mps, 2.0, 1e-9);
}

TEST(TrackingControlLawTest, VerticalPPlusFeedforward) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 0.0, 2.0, 0.5);
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);
    const double alpha_deg = std::atan2(0.5, 2.0) * kRadToDeg;
    EXPECT_NEAR(out.vertical_feedforward_mps, 0.5, 1e-9);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg + 0.5, 1e-6);
}

TEST(TrackingControlLawTest, VerticalFeedforwardLimitsAndGates) {
    const double alpha_deg = std::atan2(0.5, 2.0) * kRadToDeg;

    // 前馈限幅到 ±vz_limit，叠加后终值仍钳位。
    {
        auto cfg = MakeConfig();
        cfg.feedforward.enabled = true;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000);
        SetPolar(snap, 0.0, 2.0, 0.5);
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_d_mps = 10.0;
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.vertical_feedforward_mps, 2.0, 1e-9);
        EXPECT_NEAR(out.vz_mps, 2.0, 1e-9);
    }
    // target_velocity_valid=false：垂直前馈关闭。
    {
        auto cfg = MakeConfig();
        cfg.feedforward.enabled = true;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000);
        SetPolar(snap, 0.0, 2.0, 0.5);
        snap.target.target_velocity_valid = false;
        snap.target.target_velocity_d_mps = 0.5;
        const auto out = law.Update(snap, 1000);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
    }
    // 配置关闭：垂直前馈关闭。
    {
        auto cfg = MakeConfig();
        cfg.feedforward.enabled = false;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000);
        SetPolar(snap, 0.0, 2.0, 0.5);
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_d_mps = 0.5;
        const auto out = law.Update(snap, 1000);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
    }
    // range_valid=false：垂直前馈与输出均冻结。
    {
        auto cfg = MakeConfig();
        cfg.feedforward.enabled = true;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000);
        SetPolar(snap, 0.0, 2.0, 0.5);
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_d_mps = 0.5;
        snap.target.range_valid = false;
        const auto out = law.Update(snap, 1000);
        EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
        EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    }
}

TEST(TrackingControlLawTest, VerticalIntegralRemovesConstantDescentOffset) {
    TrackingConfig cfg = MakeConfig();
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.vertical.integral_gain = 0.05;
    cfg.vertical.integral_limit = 40.0;
    TrackingControlLaw law(cfg);

    // 理想高度被控对象：d(down)/dt = vz（下正）。目标在 4m 处匀速下降 1m/s。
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
        auto snap = MakeSnapshot(now, range_m);
        snap.target.position_n_m = range_m;
        snap.target.position_e_m = 0.0;
        snap.target.position_d_m = last_rel_down_m;
        out = law.Update(snap, now);
        self_down += out.vz_mps * dt;
    }
    EXPECT_NEAR(last_rel_down_m, 0.0, 0.1)
        << "匀速下降目标稳态高度偏差必须归零（纯 P 会停在 α/0.1=0.7 m）";
    EXPECT_NEAR(out.vz_mps, 1.0, 0.05) << "稳态垂直速度应等于目标下降速度";
}

// =============================================================================
// 五、距离通道（§6.2）
// =============================================================================

TEST(TrackingControlLawTest, DistanceApproachWhenFar) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000, 4.0);  // Δd = +2 → kp 0.5 → 1.0
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vx_mps, 1.0, 1e-9);
    EXPECT_TRUE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.distance_pid_terms.error, 2.0, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 1.0, 1e-9);
    EXPECT_DOUBLE_EQ(out.distance_pid_terms.i_term, 0.0);
    EXPECT_NEAR(out.distance_pid_terms.output, out.vx_mps, 1e-9);
}

TEST(TrackingControlLawTest, DistanceRetreatWhenTooClose) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000, 1.5);  // Δd = -0.5 → kp 0.5 → -0.25
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.vx_mps, -0.25, 1e-9);
    EXPECT_TRUE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.distance_pid_terms.error, -0.5, 1e-9);
}

TEST(TrackingControlLawTest, DistanceClampedToApproachAndRetreatLimits) {
    // 接近方向上限。
    {
        auto cfg = MakeConfig();
        cfg.distance.kp = 5.0;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000, 3.0);  // Δd=+1 → P=5 → 上限 3
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.vx_mps, 3.0, 1e-9);
        EXPECT_TRUE(out.distance_pid_terms.saturated_high);
        EXPECT_NEAR(out.distance_pid_terms.output, 3.0, 1e-9);
    }
    // 后退方向下限。
    {
        auto cfg = MakeConfig();
        cfg.distance.kp = 5.0;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000, 1.5);  // Δd=-0.5 → P=-2.5 → 下限 -1
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.vx_mps, -1.0, 1e-9);
        EXPECT_TRUE(out.distance_pid_terms.saturated_low);
        EXPECT_NEAR(out.distance_pid_terms.output, -1.0, 1e-9);
    }
}

TEST(TrackingControlLawTest, DistancePIAccumulatesIntegralAndReportsTerms) {
    auto cfg = MakeConfig();
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 0.5;
    cfg.distance.integral_limit = 10.0;
    TrackingControlLaw law(cfg);

    ControlOutput out;
    for (int i = 0; i < 10; ++i) {
        const std::int64_t t = 1000 + i * 50;
        out = law.Update(MakeSnapshot(t, 3.0), t);  // Δd=+1，dt=0.05
    }
    // ∫e dt = 10 × 1 × 0.05 = 0.5；输出 = 0.5×1 + 0.5×0.5 = 0.75。
    EXPECT_TRUE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.distance_pid_terms.error, 1.0, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 0.5, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.integral, 0.5, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.i_term, 0.25, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.raw, 0.75, 1e-9);
    EXPECT_NEAR(out.vx_mps, 0.75, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.output, 0.75, 1e-9);
}

TEST(TrackingControlLawTest, DistanceBrakingEnvelopeLimitsForwardAndRetreat) {
    // 前向：Δd=0.5，ax=2 → envelope=√2≈1.4142（小于 approach 10），远小于 P=5。
    {
        auto cfg = MakeConfig();
        cfg.accel_limit.ax_mps2 = 2.0;
        cfg.distance.kp = 10.0;
        cfg.distance.approach_velocity_limit_mps = 10.0;
        TrackingControlLaw law(cfg);
        const double envelope = std::sqrt(2.0 * 2.0 * 0.5);
        ControlOutput out;
        for (int i = 0; i < 30; ++i) {
            const std::int64_t t = 1000 + i * 50;
            out = law.Update(MakeSnapshot(t, 2.5), t);
            EXPECT_LE(out.vx_mps, envelope + 1e-9);
        }
        EXPECT_NEAR(out.vx_mps, envelope, 1e-6);
    }
    // 后退：Δd=-0.5，retreat 上限 3 > envelope≈1.4142 → 包络生效。
    {
        auto cfg = MakeConfig();
        cfg.accel_limit.ax_mps2 = 2.0;
        cfg.distance.kp = 10.0;
        cfg.distance.approach_velocity_limit_mps = 10.0;
        cfg.distance.retreat_velocity_limit_mps = 3.0;
        TrackingControlLaw law(cfg);
        const double envelope = std::sqrt(2.0 * 2.0 * 0.5);
        ControlOutput out;
        for (int i = 0; i < 30; ++i) {
            const std::int64_t t = 1000 + i * 50;
            out = law.Update(MakeSnapshot(t, 1.5), t);
            EXPECT_GE(out.vx_mps, -envelope - 1e-9);
        }
        EXPECT_NEAR(out.vx_mps, -envelope, 1e-6);
    }
}

TEST(TrackingControlLawTest, DistanceEnvelopeIncludesVelocityLag) {
    auto cfg = MakeConfig();
    cfg.accel_limit.ax_mps2 = 2.0;
    cfg.distance.kp = 10.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.velocity_lag_s = 0.5;
    TrackingControlLaw law(cfg);
    // lag_term = ax·t_lag = 1.0；Δd=1 → envelope = -1 + √(1+4) = √5 - 1。
    const double envelope = -1.0 + std::sqrt(5.0);
    ControlOutput out;
    for (int i = 0; i < 30; ++i) {
        const std::int64_t t = 1000 + i * 50;
        out = law.Update(MakeSnapshot(t, 3.0), t);
        EXPECT_LE(out.vx_mps, envelope + 1e-9);
    }
    EXPECT_NEAR(out.vx_mps, envelope, 1e-6);
}

TEST(TrackingControlLawTest, DistanceEnvelopeDoesNotBypassSlewNearZero) {
    TrackingConfig cfg = MakeConfig();
    cfg.distance.kp = 1.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.accel_limit.ax_mps2 = 3.0;  // dt=0.1s 时单拍最大变化 0.3 m/s
    TrackingControlLaw law(cfg);

    std::int64_t now = 1000;
    ControlOutput out;
    for (int i = 0; i < 5; ++i) {
        now += 100;
        out = law.Update(MakeSnapshot(now, 5.0), now);  // Δd=+3
    }
    const double prev_vx = out.vx_mps;
    ASSERT_GT(prev_vx, 1.0);

    // 下一拍距离骤降到 d_exp（Δd=0.01 → envelope≈0.245m/s）：
    // 包络只能在 slew 前钳制，最终输出单拍降幅不得超过 ax·dt=0.3 m/s。
    now += 100;
    out = law.Update(MakeSnapshot(now, 2.01), now);
    EXPECT_GE(out.vx_mps, prev_vx - 0.3 - 1e-6)
        << "近零点制动包络不得在 vx_limiter_ 之后二次钳位绕过加速度限幅";
    EXPECT_NEAR(out.vx_mps, prev_vx - 0.3, 1e-6);
}

TEST(TrackingControlLawTest, DistanceFeedforwardAddsOutsideEnvelope) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000, 3.0);  // PID: Δd=1 → 0.5
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 1.0;  // 机体前向投影 1.0 → 前馈 1.0
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.range_feedforward_mps, 1.0, 1e-9);
    EXPECT_NEAR(out.vx_mps, 1.5, 1e-6);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 0.5, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.output, 1.5, 1e-9);
}

TEST(TrackingControlLawTest, DistanceFeedforwardClampedToApproachAndRetreat) {
    {
        auto cfg = MakeConfig();
        cfg.feedforward.enabled = true;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000, 2.0);  // Δd=0，隔离 PID
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_n_mps = 50.0;
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.range_feedforward_mps, 3.0, 1e-9);
        EXPECT_NEAR(out.vx_mps, 3.0, 1e-9);
    }
    {
        auto cfg = MakeConfig();
        cfg.feedforward.enabled = true;
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000, 2.0);
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_n_mps = -50.0;
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.range_feedforward_mps, -1.0, 1e-9);
        EXPECT_NEAR(out.vx_mps, -1.0, 1e-9);
    }
}

TEST(TrackingControlLawTest, RangeInvalidFreezesVxVzButHeadingContinues) {
    TrackingControlLaw law(MakeConfig());
    auto snap = MakeSnapshot(1000, 5.0);
    SetPolar(snap, 20.0, 4.0, 0.5);
    snap.target.range_valid = false;
    const auto out = law.Update(snap, 1000);

    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_FALSE(out.estimate_range_valid);
    EXPECT_TRUE(out.estimate_position_valid);
    EXPECT_TRUE(out.coast_active);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    EXPECT_FALSE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.beta_rel_deg, 20.0, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 20.0, 1e-6);
    EXPECT_NEAR(out.alpha_deg, std::atan2(0.5, 4.0) * kRadToDeg, 1e-9);
    EXPECT_NEAR(out.forward_range_m, 5.0, 1e-9);  // 诊断回显估计器前向距离
}

TEST(TrackingControlLawTest, RangeInvalidResetsDistanceAndVerticalPid) {
    auto cfg = MakeConfig();
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 0.2;
    cfg.distance.integral_limit = 10.0;
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.integral_gain = 0.1;
    cfg.vertical.integral_limit = 10.0;
    TrackingControlLaw law(cfg);

    // 阶段 1：range 有效 10 拍，累积距离/垂直积分（Δd=2，α=atan2(0.5,4)）。
    ControlOutput out;
    for (int i = 0; i < 10; ++i) {
        const std::int64_t t = 1000 + i * 50;
        auto snap = MakeSnapshot(t, 4.0);
        SetPolar(snap, 0.0, 4.0, 0.5);
        out = law.Update(snap, t);
    }
    const double alpha_deg = std::atan2(0.5, 4.0) * kRadToDeg;
    ASSERT_TRUE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.distance_pid_terms.integral, 1.0, 1e-9);
    EXPECT_NEAR(out.vx_mps, 1.0 + 0.2 * 1.0, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg + 0.1 * alpha_deg * 0.5, 1e-6);

    // 阶段 2：range_valid=false → vx/vz 立即冻结、PID 状态清零，航向继续。
    const std::int64_t t_invalid = 1000 + 10 * 50;
    auto invalid = MakeSnapshot(t_invalid, 4.0);
    SetPolar(invalid, 20.0, 4.0, 0.5);
    invalid.target.range_valid = false;
    const auto frozen = law.Update(invalid, t_invalid);
    ASSERT_EQ(frozen.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(frozen.valid);
    EXPECT_DOUBLE_EQ(frozen.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(frozen.vz_mps, 0.0);
    EXPECT_FALSE(frozen.distance_pid_terms.valid);
    EXPECT_NEAR(frozen.yaw_rate_dps, 20.0, 1e-6);

    // 阶段 3：range 恢复 → 积分从 0 重新累计（仅本拍 Δd·dt 与 α·dt）。
    const std::int64_t t_resume = t_invalid + 50;
    auto resumed_snap = MakeSnapshot(t_resume, 4.0);
    SetPolar(resumed_snap, 0.0, 4.0, 0.5);
    const auto resumed = law.Update(resumed_snap, t_resume);
    const double dt = 0.05;
    EXPECT_TRUE(resumed.distance_pid_terms.valid);
    EXPECT_NEAR(resumed.distance_pid_terms.integral, 2.0 * dt, 1e-9);
    EXPECT_NEAR(resumed.distance_pid_terms.i_term, 0.2 * 2.0 * dt, 1e-9);
    EXPECT_NEAR(resumed.vx_mps, 0.5 * 2.0 + 0.2 * 2.0 * dt, 1e-6);
    EXPECT_NEAR(resumed.vz_mps,
                0.1 * alpha_deg + 0.1 * alpha_deg * dt, 1e-6);
    EXPECT_FALSE(resumed.coast_active);
}

// 生产参数行为护栏（配合 config.json distance.kp=1.8、d_exp=2.0）。
// 直接驱动真实 TrackingControlLaw，验证线性区外运行期包络确实钳住前向/后退。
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

    // 目标偏远：前向速度必须始终 ≤ min(approach_limit, √(2·ax·|Δd|))。
    const double forward_errors_m[] = {1.0, 1.5, 1.85, 2.0, 3.0, 5.0, 6.0};
    for (const double error_m : forward_errors_m) {
        TrackingControlLaw law(cfg);
        std::int64_t now_ms = 1000;
        double max_forward_mps = 0.0;
        const double envelope_mps =
            std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * error_m);
        const double allowed_mps =
            std::min(cfg.distance.approach_velocity_limit_mps, envelope_mps);
        for (int step = 0; step < kMaxSteps; ++step) {
            now_ms += static_cast<std::int64_t>(kDtS * 1000.0);
            ControlSnapshot snap =
                MakeSnapshot(now_ms, cfg.distance.d_exp_m + error_m);
            const ControlOutput out = law.Update(snap, now_ms);
            ASSERT_TRUE(out.valid);
            ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
            EXPECT_LE(out.vx_mps, allowed_mps + 1e-6)
                << "error=+" << error_m << "m step=" << step
                << " vx=" << out.vx_mps << " 超过制动包络 " << allowed_mps;
            max_forward_mps = std::max(max_forward_mps, out.vx_mps);
        }
        // 至少应达到 min(纯P稳态, 包络上限)。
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

    // 目标偏近：后退速度必须始终 ≥ −min(retreat_limit, √(2·ax·|Δd|))。
    const double close_errors_m[] = {0.5, 1.0, 1.5, 1.9};
    for (const double error_m : close_errors_m) {
        TrackingControlLaw law(cfg);
        std::int64_t now_ms = 1000;
        double min_forward_mps = 0.0;
        const double envelope_mps =
            std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * error_m);
        const double allowed_retreat_mps =
            std::min(cfg.distance.retreat_velocity_limit_mps, envelope_mps);
        for (int step = 0; step < kMaxSteps; ++step) {
            now_ms += static_cast<std::int64_t>(kDtS * 1000.0);
            ControlSnapshot snap =
                MakeSnapshot(now_ms, cfg.distance.d_exp_m - error_m);
            const ControlOutput out = law.Update(snap, now_ms);
            ASSERT_TRUE(out.valid);
            ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
            EXPECT_GE(out.vx_mps, -allowed_retreat_mps - 1e-6)
                << "error=-" << error_m << "m step=" << step
                << " vx=" << out.vx_mps << " 超过后退制动包络 "
                << allowed_retreat_mps;
            min_forward_mps = std::min(min_forward_mps, out.vx_mps);
        }
        EXPECT_NEAR(min_forward_mps, -allowed_retreat_mps, 0.02)
            << "error=-" << error_m << "m 后退指令未收敛到包络/后退限幅边界";
    }
}

// 回归（2026-12-30 动态包络 anti-windup）：复现生产距离参数下
// Δd=+0.8m 持续 5s 后 Δd=-0.2m 的场景：
// 1) 包络外钳位时积分在包络边界冻结（不再卷绕到 4.0），输出不超过包络；
// 2) 误差反向后 PID 合成输出立即转负、旧卷绕积分清零；
// 3) 最终速度仍受 ax 加速度限幅约束（不得绕过 slew），但 1s 内必转为
//    后退且全过程处于制动包络内。
TEST(TrackingControlLawTest, DistanceEnvelopeWindupResetsOnReversalAndRetreats) {
    TrackingConfig cfg = MakeConfig();
    cfg.control.frequency_hz = 20.0;  // dt=0.05s
    cfg.distance.d_exp_m = 2.0;
    cfg.distance.kp = 1.8;
    cfg.distance.ki = 0.25;
    cfg.distance.kd = 0.1;
    cfg.distance.integral_limit = 6.0;
    cfg.distance.derivative_filter_coef = 0.6;
    cfg.distance.integral_separation_m = 1.0;
    cfg.distance.velocity_lag_s = 0.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.accel_limit.ax_mps2 = 3.0;
    TrackingControlLaw law(cfg);

    const double forward_env = std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * 0.8);
    const double retreat_env = std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * 0.2);
    const double retreat_cap =
        std::min(cfg.distance.retreat_velocity_limit_mps, retreat_env);
    constexpr double kDtS = 0.05;
    const double max_step = cfg.accel_limit.ax_mps2 * kDtS;

    ControlOutput out;
    for (int i = 0; i < 100; ++i) {  // 5s：Δd=+0.8m
        const std::int64_t t = 1000 + static_cast<std::int64_t>((i + 1) * 50);
        out = law.Update(MakeSnapshot(t, cfg.distance.d_exp_m + 0.8), t);
        ASSERT_TRUE(out.valid);
        EXPECT_LE(out.vx_mps, forward_env + 1e-6);
        EXPECT_GE(out.vx_mps, 0.0);
    }
    EXPECT_NEAR(out.vx_mps, forward_env, 1e-3);
    EXPECT_TRUE(out.distance_pid_terms.saturated_high);
    EXPECT_LE(out.distance_pid_terms.integral, 3.01)
        << "积分必须在包络边界冻结，不得卷绕到 4.0（旧缺陷）";

    // 误差反号首拍：PID 输出（raw/p_term）立即转负、旧卷绕积分清零；
    // 最终 vx 受加速度限幅约束按 ax·dt 减速，不得绕过 slew 瞬跳。
    const std::int64_t t_flip = 1000 + 100 * 50 + 50;
    const double prev_vx = out.vx_mps;
    out = law.Update(MakeSnapshot(t_flip, cfg.distance.d_exp_m - 0.2), t_flip);
    ASSERT_TRUE(out.valid);
    ASSERT_TRUE(out.distance_pid_terms.valid);
    EXPECT_LT(out.distance_pid_terms.p_term, 0.0);
    EXPECT_LT(out.distance_pid_terms.raw, 0.0)
        << "距离反向后 PID 合成输出必须立即为负（旧缺陷为 +0.64 附近）";
    EXPECT_DOUBLE_EQ(out.distance_pid_terms.integral, 0.0)
        << "正向卷绕积分（≈3.0）必须清零，不得残留对抗反向控制";
    EXPECT_TRUE(out.distance_pid_terms.saturated_low);
    EXPECT_GE(out.vx_mps, prev_vx - max_step - 1e-6)
        << "包络/抗饱和修复不得绕过 vx_limiter_ 加速度限幅";
    EXPECT_LE(out.vx_mps, forward_env + 1e-6);
    EXPECT_GE(out.vx_mps, -retreat_cap - 1e-6);

    // 持续 1s：过渡期按 ax 减速且不突破速度硬限幅，最终必为后退。
    for (int i = 0; i < 19; ++i) {
        const std::int64_t t = t_flip + static_cast<std::int64_t>((i + 1) * 50);
        out = law.Update(MakeSnapshot(t, cfg.distance.d_exp_m - 0.2), t);
        ASSERT_TRUE(out.valid);
        // 包络在 slew 之前钳制 PID 目标，过渡期实际下发速度允许暂时高于
        // 新包络（受 ax·dt 减速约束），但不得突破接近/后退硬限幅。
        EXPECT_LE(out.vx_mps, forward_env + 1e-6);
        EXPECT_GE(out.vx_mps, -retreat_cap - 1e-6);
    }
    EXPECT_LT(out.vx_mps, 0.0)
        << "Δd=-0.2m 持续 1s 应已按加速度限幅完成减速并后退（旧缺陷停在 +0.6）";
    EXPECT_LT(out.distance_pid_terms.integral, 0.0);
    EXPECT_GE(out.distance_pid_terms.integral, -cfg.distance.integral_limit);
}

// 回归（2026-12-30 动态包络 anti-windup）：负向动态包络比静态后退限幅更紧时
// （|Δd|=0.1 → env≈0.7746 < retreat_limit 1.0），积分必须在 -env 处冻结；
// 距离误差反号后旧负积分清零，PID 合成输出立即转正并最终前进。
TEST(TrackingControlLawTest, NegativeEnvelopeCapFreezesIntegralAndResetsOnReversal) {
    TrackingConfig cfg = MakeConfig();
    cfg.control.frequency_hz = 20.0;  // dt=0.05s
    cfg.distance.kp = 0.5;
    cfg.distance.ki = 5.0;
    cfg.distance.kd = 0.0;
    cfg.distance.integral_limit = 10.0;
    cfg.distance.integral_separation_m = 0.0;
    cfg.distance.velocity_lag_s = 0.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.accel_limit.ax_mps2 = 3.0;
    TrackingControlLaw law(cfg);

    const double env = std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * 0.1);
    ASSERT_LT(env, cfg.distance.retreat_velocity_limit_mps);
    ControlOutput out;
    for (int i = 0; i < 100; ++i) {  // 5s：Δd=-0.1m
        const std::int64_t t = 1000 + static_cast<std::int64_t>((i + 1) * 50);
        out = law.Update(MakeSnapshot(t, cfg.distance.d_exp_m - 0.1), t);
        ASSERT_TRUE(out.valid);
        EXPECT_GE(out.vx_mps, -env - 1e-6);
        EXPECT_LE(out.vx_mps, 0.0);
    }
    EXPECT_NEAR(out.vx_mps, -env, 1e-3);
    EXPECT_TRUE(out.distance_pid_terms.saturated_low);
    // 理论冻结边界：（-env - kp·e）/ki；条件积分在越界前一拍冻结，误差不超过一拍积分量。
    const double boundary = (-env - cfg.distance.kp * (-0.1)) / cfg.distance.ki;
    const double one_step = 0.1 * 0.05;
    // 条件积分在越过边界的前一拍冻结：冻结值应位于 [boundary, boundary+一拍积分量]。
    EXPECT_GE(out.distance_pid_terms.integral, boundary - 1e-9);
    EXPECT_LE(out.distance_pid_terms.integral, boundary + one_step + 1e-9)
        << "负向积分必须在动态包络 cap 处冻结，而非静态 -1.0 或积分限幅";

    // 反转到 Δd=+0.2：旧负积分清零，PID 合成输出立即转正；slew 限制下 1s 内转正。
    const std::int64_t t_flip = 1000 + 100 * 50 + 50;
    out = law.Update(MakeSnapshot(t_flip, cfg.distance.d_exp_m + 0.2), t_flip);
    ASSERT_TRUE(out.valid);
    ASSERT_TRUE(out.distance_pid_terms.valid);
    EXPECT_GT(out.distance_pid_terms.p_term, 0.0);
    EXPECT_GT(out.distance_pid_terms.raw, 0.0)
        << "负向卷绕积分清零后 PID 合成输出必须立即转正（旧缺陷残留负积分）";
    EXPECT_GT(out.distance_pid_terms.integral, 0.0)
        << "旧负积分必须清零，本拍仅按反向误差重新累积";
    EXPECT_LE(out.distance_pid_terms.integral, 0.2 * 0.05 + 1e-12);
    for (int i = 0; i < 19; ++i) {
        const std::int64_t t = t_flip + static_cast<std::int64_t>((i + 1) * 50);
        out = law.Update(MakeSnapshot(t, cfg.distance.d_exp_m + 0.2), t);
        ASSERT_TRUE(out.valid);
        const double forward_cap =
            std::min(cfg.distance.approach_velocity_limit_mps,
                     std::sqrt(2.0 * cfg.accel_limit.ax_mps2 * 0.2));
        EXPECT_LE(out.vx_mps, forward_cap + 1e-6);
        EXPECT_GE(out.vx_mps, -env - 1e-6);
    }
    EXPECT_GT(out.vx_mps, 0.0) << "Δd=+0.2m 持续 1s 后应已前进";
    EXPECT_GE(out.distance_pid_terms.integral, 0.0);
    EXPECT_LE(out.distance_pid_terms.integral, cfg.distance.integral_limit);
}

// =============================================================================
// 六、前馈门控与限幅
// =============================================================================

TEST(TrackingControlLawTest, FeedforwardDisabledWhenConfigOff) {
    TrackingControlLaw law(MakeConfig());  // enabled=false
    auto snap = MakeSnapshot(1000, 3.0);
    SetPolar(snap, 10.0, 2.0, 0.5);
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 1.0;
    snap.target.target_velocity_e_mps = 1.0;
    snap.target.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);
    EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
    EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
    const double alpha_deg = std::atan2(0.5, 2.0) * kRadToDeg;
    EXPECT_NEAR(out.yaw_rate_dps, 10.0, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
    EXPECT_NEAR(out.vx_mps, 0.5, 1e-6);
}

TEST(TrackingControlLawTest, FeedforwardRequiresTargetVelocityValid) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000, 3.0);
    SetPolar(snap, 10.0, 2.0, 0.5);
    snap.target.target_velocity_valid = false;
    snap.target.target_velocity_n_mps = 1.0;
    snap.target.target_velocity_e_mps = 1.0;
    snap.target.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);
    EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
    EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
}

TEST(TrackingControlLawTest, HeadingFeedforwardUsesRelativeVelocity) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);

    // 目标在正前方 2m，目标东向速度 0.5，自机东向速度 0.25 → vrelE=0.25。
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 0.0, 2.0);
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_e_mps = 0.5;
    snap.velocity_y_mps = 0.25;
    const auto out = law.Update(snap, 1000);
    // ω = (N·vrelE − E·vrelN)/(N²+E²) = (2×0.25)/4 = 0.125 rad/s。
    const double expected_ff_dps = 0.125 * kRadToDeg;
    EXPECT_NEAR(out.heading_feedforward_dps, expected_ff_dps, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, expected_ff_dps, 1e-6);
}

TEST(TrackingControlLawTest, HeadingFeedforwardCancelsOwnVelocity) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 10.0, 2.0);
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 1.0;
    snap.target.target_velocity_e_mps = 0.0;
    snap.velocity_x_mps = 1.0;  // 自机与目标同速同向 → 相对速度为 0
    const auto out = law.Update(snap, 1000);
    EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
    EXPECT_NEAR(out.yaw_rate_dps, 10.0, 1e-6);  // 仅剩 P 项
}

TEST(TrackingControlLawTest, HeadingFeedforwardClampedToYawRateLimit) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 0.0, 2.0);
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_e_mps = 10.0;  // ω=5 rad/s → 286dps > 30
    const auto out = law.Update(snap, 1000);
    EXPECT_NEAR(out.heading_feedforward_dps, 30.0, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 30.0, 1e-9);
}

TEST(TrackingControlLawTest, HeadingFeedforwardStaysActiveWhenRangeInvalid) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000);
    SetPolar(snap, 0.0, 2.0);
    snap.target.range_valid = false;  // 测距无效：仅冻结垂直/前向，不冻结航向
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 5.0;
    snap.target.target_velocity_e_mps = 0.5;
    snap.target.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);
    // ω = (2×0.5)/4 = 0.25 rad/s → 14.3239 dps。
    const double expected_ff_dps = 0.25 * kRadToDeg;
    EXPECT_NEAR(out.heading_feedforward_dps, expected_ff_dps, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, expected_ff_dps, 1e-6);
    EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.vz_mps, 0.0);
    EXPECT_TRUE(out.coast_active);
}

TEST(TrackingControlLawTest, FeedforwardRequiresValidRelativeGeometry) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000, 2.0);
    snap.target.position_n_m = 0.0;
    snap.target.position_e_m = 0.0;
    snap.target.position_d_m = 0.0;  // rho=0：水平几何奇异
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 1.0;
    snap.target.target_velocity_e_mps = 1.0;
    snap.target.target_velocity_d_mps = 1.0;
    const auto out = law.Update(snap, 1000);
    ASSERT_TRUE(std::isfinite(out.vx_mps));
    ASSERT_TRUE(std::isfinite(out.vz_mps));
    ASSERT_TRUE(std::isfinite(out.yaw_rate_dps));
    EXPECT_DOUBLE_EQ(out.heading_feedforward_dps, 0.0);
    EXPECT_DOUBLE_EQ(out.vertical_feedforward_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.range_feedforward_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.yaw_rate_dps, 0.0);
}

TEST(TrackingControlLawTest, RangeFeedforwardProjectsTargetVelocityOnBodyForward) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    cfg.feedforward.heading_gain = 0.0;
    cfg.feedforward.vertical_gain = 0.0;
    cfg.distance.kp = 0.0;  // 隔离距离 PID，仅观察前向投影
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 10.0;

    // (a) 水平 yaw=0,pitch=0：forward=(1,0,0) → vN=1.6 投影 1.6。
    {
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000);
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_n_mps = 1.6;
        snap.target.target_velocity_e_mps = -0.4;
        const auto out = law.Update(snap, 1000);
        EXPECT_NEAR(out.range_feedforward_mps, 1.6, 1e-9);
        EXPECT_NEAR(out.vx_mps, 1.6, 1e-6);
        EXPECT_NEAR(out.vy_mps, 0.0, 1e-9);
    }
    // (b) yaw=90°,pitch=30°：forward=(0,cos30,-sin30)；
    //     v=(1,2,-1) → 投影 = 2·cos30 + (-1)·(-sin30) = √3+0.5。
    {
        TrackingControlLaw law(cfg);
        auto snap = MakeSnapshot(1000);
        snap.yaw_rad = 90.0 * kDegToRad;
        snap.pitch_rad = 30.0 * kDegToRad;
        SetPolar(snap, 90.0, 2.0, 0.0);
        snap.target.target_velocity_valid = true;
        snap.target.target_velocity_n_mps = 1.0;
        snap.target.target_velocity_e_mps = 2.0;
        snap.target.target_velocity_d_mps = -1.0;
        const auto out = law.Update(snap, 1000);
        const double expected = std::sqrt(3.0) + 0.5;
        EXPECT_NEAR(out.range_feedforward_mps, expected, 1e-9);
        // 机体系前向速度经 yaw=90° 旋转后全部落到 NED 东向。
        EXPECT_NEAR(out.vx_mps, 0.0, 1e-6);
        EXPECT_NEAR(out.vy_mps, expected, 1e-6);
    }
}

// =============================================================================
// 七、诊断输出与 Reset/时钟
// =============================================================================

TEST(TrackingControlLawTest, DiagnosticsEchoEstimatorAndOutputs) {
    auto cfg = MakeConfig();
    cfg.feedforward.enabled = true;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000, 3.0);
    SetPolar(snap, 10.0, 2.0, 0.5);
    snap.visual_predicted = true;
    snap.target.is_coasting = true;
    snap.target.measurement_age_ms = 42;
    snap.target.range_age_ms = 17;
    snap.target.position_std_n_m = 0.3;
    snap.target.position_std_e_m = 0.5;
    snap.target.position_std_d_m = 0.2;
    snap.target.velocity_std_n_mps = 0.1;
    snap.target.velocity_std_e_mps = 0.4;
    snap.target.velocity_std_d_mps = 0.3;
    snap.target.forward_range_std_m = 0.07;
    snap.target.target_velocity_valid = true;
    snap.target.target_velocity_n_mps = 0.5;
    snap.target.target_velocity_e_mps = 0.5;
    snap.target.target_velocity_d_mps = 0.5;
    const auto out = law.Update(snap, 1000);

    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_EQ(out.degraded_reason, DegradedReason::kNone);
    EXPECT_TRUE(out.estimate_position_valid);
    EXPECT_TRUE(out.estimate_range_valid);
    EXPECT_TRUE(out.estimate_coasting);
    EXPECT_EQ(out.measurement_age_ms, 42);
    EXPECT_EQ(out.range_age_ms, 17);
    EXPECT_NEAR(out.position_std_m, 0.5, 1e-12);
    EXPECT_NEAR(out.velocity_std_mps, 0.4, 1e-12);
    EXPECT_NEAR(out.forward_range_m, 3.0, 1e-9);
    EXPECT_NEAR(out.forward_range_std_m, 0.07, 1e-12);

    const double n = 2.0 * std::cos(10.0 * kDegToRad);
    const double e = 2.0 * std::sin(10.0 * kDegToRad);
    const double alpha_deg = std::atan2(0.5, 2.0) * kRadToDeg;
    const double omega_radps = (n * 0.5 - e * 0.5) / (n * n + e * e);
    const double heading_ff_dps = omega_radps * kRadToDeg;

    EXPECT_NEAR(out.beta_rel_deg, 10.0, 1e-9);
    EXPECT_NEAR(out.alpha_deg, alpha_deg, 1e-9);
    EXPECT_NEAR(out.heading_feedforward_dps, heading_ff_dps, 1e-9);
    EXPECT_NEAR(out.vertical_feedforward_mps, 0.5, 1e-9);
    EXPECT_NEAR(out.range_feedforward_mps, 0.5, 1e-9);
    EXPECT_NEAR(out.yaw_rate_dps, 10.0 + heading_ff_dps, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg + 0.5, 1e-6);
    EXPECT_NEAR(out.vx_mps, 0.5 + 0.5, 1e-6);
    EXPECT_TRUE(out.coast_active);
    EXPECT_TRUE(out.distance_pid_terms.valid);
    EXPECT_NEAR(out.distance_pid_terms.error, 1.0, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.p_term, 0.5, 1e-9);
    EXPECT_NEAR(out.distance_pid_terms.output, out.vx_mps, 1e-9);
}

TEST(TrackingControlLawTest, DiagnosticsEchoOnBrakeAndDegrade) {
    auto snap = MakeSnapshot(1000, 3.0);
    snap.target.measurement_age_ms = 42;
    snap.target.range_age_ms = 17;
    snap.target.position_std_n_m = 0.3;
    snap.target.position_std_e_m = 0.5;
    snap.target.position_std_d_m = 0.2;
    snap.target.forward_range_std_m = 0.07;

    // 刹车路径：诊断字段仍回显估计器状态，距离 PID 未运行。
    {
        TrackingControlLaw law(MakeConfig());
        auto brake_snap = snap;
        brake_snap.visual_locked = false;
        const auto out = law.Update(brake_snap, 1000);
        ASSERT_EQ(out.mode, ControlMode::kBrakeHover);
        EXPECT_TRUE(out.valid);
        EXPECT_TRUE(out.estimate_position_valid);
        EXPECT_TRUE(out.estimate_range_valid);
        EXPECT_EQ(out.measurement_age_ms, 42);
        EXPECT_EQ(out.range_age_ms, 17);
        EXPECT_NEAR(out.position_std_m, 0.5, 1e-12);
        EXPECT_NEAR(out.forward_range_m, 3.0, 1e-9);
        EXPECT_NEAR(out.forward_range_std_m, 0.07, 1e-12);
        EXPECT_FALSE(out.distance_pid_terms.valid);
        EXPECT_FALSE(out.coast_active);
    }
    // 姿态超龄降级路径：诊断字段同样回显。
    {
        TrackingControlLaw law(MakeConfig());
        auto stale_snap = snap;
        stale_snap.attitude_present = false;
        const auto out = law.Update(stale_snap, 1000);
        ASSERT_EQ(out.mode, ControlMode::kDegradedHold);
        EXPECT_EQ(out.degraded_reason, DegradedReason::kAttitudeStale);
        EXPECT_FALSE(out.valid);
        EXPECT_TRUE(out.estimate_position_valid);
        EXPECT_TRUE(out.estimate_range_valid);
        EXPECT_EQ(out.measurement_age_ms, 42);
        EXPECT_EQ(out.range_age_ms, 17);
        EXPECT_NEAR(out.position_std_m, 0.5, 1e-12);
        EXPECT_NEAR(out.forward_range_m, 3.0, 1e-9);
        EXPECT_FALSE(out.distance_pid_terms.valid);
    }
    // 估计位置无效降级路径：estimate_position_valid 回显 false。
    {
        TrackingControlLaw law(MakeConfig());
        auto invalid_snap = snap;
        invalid_snap.target.position_valid = false;
        invalid_snap.target.range_valid = false;
        const auto out = law.Update(invalid_snap, 1000);
        ASSERT_EQ(out.mode, ControlMode::kDegradedHold);
        EXPECT_EQ(out.degraded_reason, DegradedReason::kRelativeEstimateInvalid);
        EXPECT_FALSE(out.estimate_position_valid);
        EXPECT_FALSE(out.estimate_range_valid);
        EXPECT_EQ(out.measurement_age_ms, 42);
        EXPECT_EQ(out.range_age_ms, 17);
    }
}

TEST(TrackingControlLawTest, ClockRollbackAndLargeGapUseFallbackDt) {
    auto cfg = MakeConfig();
    cfg.accel_limit.ax_mps2 = 2.0;
    TrackingControlLaw law(cfg);  // Δd=4 → 目标 2.0 m/s，ax=2

    const auto out1 = law.Update(MakeSnapshot(1000, 6.0), 1000);
    // 首拍 dt=1/20=0.05 → vx=2×0.05=0.1。
    EXPECT_NEAR(out1.vx_mps, 0.1, 1e-9);

    // 时钟回退（now < last_now）：回退 1/frequency_hz=0.05 → 再 +0.1。
    const auto out2 = law.Update(MakeSnapshot(900, 6.0), 900);
    EXPECT_NEAR(out2.vx_mps, 0.2, 1e-9);

    // 同值（未前进）：同样回退 0.05 → 0.3。
    const auto out3 = law.Update(MakeSnapshot(900, 6.0), 900);
    EXPECT_NEAR(out3.vx_mps, 0.3, 1e-9);

    // 正常 300ms 间隔：dt=0.3 → 0.3 + 2×0.3 = 0.9（≤0.5s 上限）。
    const auto out4 = law.Update(MakeSnapshot(1200, 6.0), 1200);
    EXPECT_NEAR(out4.vx_mps, 0.9, 1e-9);

    // 8.8s 异常间隔：dt 上限 0.5 → 0.9 + 2×0.5 = 1.9。
    const auto out5 = law.Update(MakeSnapshot(10000, 6.0), 10000);
    EXPECT_NEAR(out5.vx_mps, 1.9, 1e-9);
}

TEST(TrackingControlLawTest, ResetClearsClockPidAndLimiters) {
    TrackingControlLaw law(MakeResetConfig());
    std::int64_t t = 1000;
    ExpectPrimedSaturated(PrimeControllers(law, t));

    law.Reset();
    // Reset 清节拍：即使与上一拍间隔 2s，首拍 dt 仍按 1/20=0.05（不是 0.5）。
    const std::int64_t resume_t = t + 2000;
    ExpectControllersRestartedFromZero(
        law.Update(MakePrimeSnapshot(resume_t), resume_t));
}

// =============================================================================
// 八、机体系 → NED 旋转（§2.3）
// =============================================================================

TEST(TrackingControlLawTest, OutputRotatedToNedByYaw) {
    auto cfg = MakeConfig();
    cfg.distance.kp = 1.0;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000, 5.0);
    snap.yaw_rad = kPi / 2.0;  // 机头朝东
    SetPolar(snap, 90.0, 5.0, 0.5);  // 目标在机体正前方 5m、下方 0.5m
    const auto out = law.Update(snap, 1000);

    ASSERT_EQ(out.mode, ControlMode::kVelocityHeading);
    EXPECT_TRUE(out.valid);
    EXPECT_NEAR(out.beta_rel_deg, 0.0, 1e-9);
    const double alpha_deg = std::atan2(0.5, 5.0) * kRadToDeg;
    EXPECT_NEAR(out.alpha_deg, alpha_deg, 1e-9);
    // 机体前向 3.0 m/s → 东向 3.0、北向 ≈0；垂直分量旋转不变。
    EXPECT_NEAR(out.vx_mps, 0.0, 1e-6);
    EXPECT_NEAR(out.vy_mps, 3.0, 1e-6);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
}

TEST(TrackingControlLawTest, ZeroYawKeepsForwardAsNorth) {
    auto cfg = MakeConfig();
    cfg.distance.kp = 1.0;
    TrackingControlLaw law(cfg);
    auto snap = MakeSnapshot(1000, 5.0);
    snap.yaw_rad = 0.0;
    SetPolar(snap, 0.0, 5.0, 0.5);
    const auto out = law.Update(snap, 1000);
    const double alpha_deg = std::atan2(0.5, 5.0) * kRadToDeg;
    EXPECT_NEAR(out.vx_mps, 3.0, 1e-6);
    EXPECT_NEAR(out.vy_mps, 0.0, 1e-9);
    EXPECT_NEAR(out.vz_mps, 0.1 * alpha_deg, 1e-6);
}

}  // namespace
