// =============================================================================
// tracking_config_test.cpp —— TrackingConfig::Validate 单元测试
//
// 覆盖：默认配置（标定内参 + 相对估计器默认值）合法；频率/超龄/焦距/主点范围/
// 增益/PID/限幅/相对估计器各非法取值抛 std::invalid_argument。
// =============================================================================

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "control/tracking_config.h"

namespace {

using drone::control::TrackingConfig;

TEST(TrackingConfigTest, DefaultsAreValid) {
    // 默认值即 2026-09-23 物理左目（K_ref）标定实测内参，必须直接可用
    TrackingConfig cfg;
    EXPECT_NO_THROW(cfg.Validate());
    EXPECT_DOUBLE_EQ(cfg.camera.fx_px, 1006.59);
    EXPECT_DOUBLE_EQ(cfg.camera.fy_px, 1006.07);
    EXPECT_DOUBLE_EQ(cfg.camera.cx_px, 674.76);
    EXPECT_DOUBLE_EQ(cfg.camera.cy_px, 526.70);  // 偏中心实测值，非 360
    // 相对估计器默认生产参数（与 config/config.json 显式值一致）
    EXPECT_EQ(cfg.relative_estimator.max_coast_ms, 250);
    EXPECT_EQ(cfg.relative_estimator.max_range_coast_ms, 250);
    EXPECT_EQ(cfg.relative_estimator.range_bind_wait_ms, 100);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.max_position_std_m, 1.0);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.max_forward_std_m, 0.5);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.process_accel_std_mps2, 8.0);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.los_angle_std_rad, 0.01);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.range_sigma_floor_m, 0.05);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.range_sigma_ratio, 0.02);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.measurement_gate_chi2, 16.266);
    EXPECT_EQ(cfg.relative_estimator.init_confirm_frames, 3);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.init_max_step_m, 0.8);
    EXPECT_EQ(cfg.relative_estimator.reset_confirm_frames, 4);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.reset_max_step_m, 1.0);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.min_range_m, 0.3);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.max_range_m, 20.0);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.min_forward_m, 0.2);
    EXPECT_DOUBLE_EQ(cfg.relative_estimator.max_target_speed_mps, 20.0);
}

TEST(TrackingConfigTest, RejectsBadControlGroup) {
    TrackingConfig cfg;
    cfg.control.frequency_hz = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.control.visual_stale_ms = 0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
}

TEST(TrackingConfigTest, RejectsBadCameraIntrinsics) {
    TrackingConfig cfg;
    cfg.camera.fx_px = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.camera.cx_px = -1.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.camera.cy_px = 721.0;  // 超出画面高 720
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.camera.cy_px = 720.0;  // 边界值合法（主点可贴边）
    EXPECT_NO_THROW(cfg.Validate());
}

TEST(TrackingConfigTest, RejectsBadChannelParams) {
    TrackingConfig cfg;
    cfg.heading.yaw_rate_limit_dps = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.distance.derivative_filter_coef = 1.0;  // 必须 ∈ [0,1)
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.distance.d_exp_m = -1.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.accel_limit.az_mps2 = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    // 角度通道启用积分却没有状态钳位 → 误差反号后积分需很久回卷，拒绝
    cfg = TrackingConfig{};
    cfg.heading.integral_gain = 0.25;
    cfg.heading.integral_limit = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.vertical.integral_gain = 0.05;
    cfg.vertical.integral_limit = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    // integral_gain=0 时不要求 integral_limit（纯 P 回退路径）
    cfg = TrackingConfig{};
    EXPECT_NO_THROW(cfg.Validate());
    // 角度通道积分分离门限不得为负
    cfg = TrackingConfig{};
    cfg.heading.integral_separation_deg = -1.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.vertical.integral_separation_deg = -0.5;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
}

TEST(TrackingConfigTest, RejectsBadFeedforwardGroup) {
    TrackingConfig cfg;
    cfg.feedforward.heading_gain = 1.1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.feedforward.vertical_gain = -0.1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.feedforward.range_gain = 2.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.feedforward.enabled = true;
    EXPECT_NO_THROW(cfg.Validate());
}

TEST(TrackingConfigTest, RejectsBadRelativeEstimatorGroup) {
    const auto expect_bad = [](const auto& mutate) {
        TrackingConfig cfg;
        mutate(cfg);
        EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    };

    // 超时字段：不得为负；距离有效期不得超过位置有效期。
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_coast_ms = -1;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_range_coast_ms = -1;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_coast_ms = 200;
        c.relative_estimator.max_range_coast_ms = 250;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.range_bind_wait_ms = -1;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.range_bind_wait_ms = 251;
    });

    // 噪声/门限/步长/合法域：必须为有限正数（0 与负数拒绝）。
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_position_std_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_position_std_m = -1.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_forward_std_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.process_accel_std_mps2 = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.los_angle_std_rad = -0.01;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.range_sigma_floor_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.range_sigma_ratio = -0.02;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.measurement_gate_chi2 = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.init_max_step_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.reset_max_step_m = -1.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.min_range_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_range_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.min_forward_m = 0.0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.max_target_speed_mps = 0.0;
    });

    // 确认帧数下限：init>=1、reset>=2。
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.init_confirm_frames = 0;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.init_confirm_frames = -1;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.reset_confirm_frames = 1;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.reset_confirm_frames = 0;
    });

    // 距离合法域反向或上下限相等。
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.min_range_m = 20.0;
        c.relative_estimator.max_range_m = 0.3;
    });
    expect_bad([](TrackingConfig& c) {
        c.relative_estimator.min_range_m = 5.0;
        c.relative_estimator.max_range_m = 5.0;
    });
}

TEST(TrackingConfigTest, AcceptsRelativeEstimatorBoundaryValues) {
    // Coast 允许 0（立即失效），但距离有效期不得超过位置有效期。
    TrackingConfig cfg;
    cfg.relative_estimator.max_coast_ms = 0;
    cfg.relative_estimator.max_range_coast_ms = 0;
    cfg.relative_estimator.range_bind_wait_ms = 0;
    EXPECT_NO_THROW(cfg.Validate());

    cfg = TrackingConfig{};
    cfg.relative_estimator.max_coast_ms = 300;
    cfg.relative_estimator.max_range_coast_ms = 300;
    EXPECT_NO_THROW(cfg.Validate());

    // init=1、reset=2 是合法下界。
    cfg = TrackingConfig{};
    cfg.relative_estimator.init_confirm_frames = 1;
    cfg.relative_estimator.reset_confirm_frames = 2;
    EXPECT_NO_THROW(cfg.Validate());

    // 测程边界 min_range < max_range 合法。
    cfg = TrackingConfig{};
    cfg.relative_estimator.min_range_m = 0.3;
    cfg.relative_estimator.max_range_m = 0.31;
    EXPECT_NO_THROW(cfg.Validate());
}

TEST(TrackingConfigTest, RejectsNonFiniteNumericFields) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const auto expect_bad = [](const auto& mutate) {
        TrackingConfig cfg;
        mutate(cfg);
        EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    };

    // 明确列出的历史漏洞字段：NaN 曾能绕过 < / > 比较。
    expect_bad([nan](TrackingConfig& c) {
        c.feedforward.heading_gain = nan;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.feedforward.vertical_gain = nan;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.feedforward.range_gain = nan;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.distance.derivative_filter_coef = nan;
    });

    // 所有浮点范围字段同时拒绝 +Inf/-Inf，避免“只挡 NaN”再次漏网。
    expect_bad([inf](TrackingConfig& c) { c.control.frequency_hz = inf; });
    expect_bad([nan](TrackingConfig& c) { c.control.frequency_hz = nan; });
    expect_bad([inf](TrackingConfig& c) { c.feedforward.heading_gain = inf; });
    expect_bad([inf](TrackingConfig& c) { c.feedforward.vertical_gain = inf; });
    expect_bad([inf](TrackingConfig& c) { c.feedforward.range_gain = inf; });
    expect_bad([inf](TrackingConfig& c) { c.camera.fx_px = inf; });
    expect_bad([nan](TrackingConfig& c) { c.camera.cx_px = nan; });
    expect_bad([inf](TrackingConfig& c) { c.camera.cy_px = inf; });
    expect_bad([inf](TrackingConfig& c) { c.heading.gain = inf; });
    expect_bad([nan](TrackingConfig& c) { c.heading.integral_gain = nan; });
    expect_bad([inf](TrackingConfig& c) { c.heading.integral_limit = inf; });
    expect_bad([nan](TrackingConfig& c) {
        c.heading.integral_separation_deg = nan;
    });
    expect_bad([inf](TrackingConfig& c) { c.heading.yaw_rate_limit_dps = inf; });
    expect_bad([inf](TrackingConfig& c) { c.heading.yaw_slew_limit_dps2 = inf; });
    expect_bad([inf](TrackingConfig& c) { c.vertical.vz_gain_mps_per_deg = inf; });
    expect_bad([inf](TrackingConfig& c) { c.vertical.vz_limit_mps = inf; });
    expect_bad([nan](TrackingConfig& c) { c.vertical.integral_gain = nan; });
    expect_bad([inf](TrackingConfig& c) { c.vertical.integral_limit = inf; });
    expect_bad([nan](TrackingConfig& c) {
        c.vertical.integral_separation_deg = nan;
    });
    expect_bad([inf](TrackingConfig& c) { c.distance.d_exp_m = inf; });
    expect_bad([nan](TrackingConfig& c) { c.distance.kp = nan; });
    expect_bad([inf](TrackingConfig& c) { c.distance.ki = inf; });
    expect_bad([nan](TrackingConfig& c) { c.distance.kd = nan; });
    expect_bad([inf](TrackingConfig& c) { c.distance.integral_limit = inf; });
    expect_bad([inf](TrackingConfig& c) { c.distance.velocity_lag_s = inf; });
    expect_bad([nan](TrackingConfig& c) { c.distance.integral_separation_m = nan; });
    expect_bad([inf](TrackingConfig& c) { c.distance.derivative_filter_coef = inf; });
    expect_bad([inf](TrackingConfig& c) {
        c.distance.approach_velocity_limit_mps = inf;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.distance.retreat_velocity_limit_mps = inf;
    });
    expect_bad([inf](TrackingConfig& c) { c.accel_limit.ax_mps2 = inf; });
    expect_bad([nan](TrackingConfig& c) { c.accel_limit.ay_mps2 = nan; });
    expect_bad([inf](TrackingConfig& c) { c.accel_limit.az_mps2 = inf; });

    // relative_estimator 的 13 个浮点字段对 NaN/Inf 全量拒绝（NaN 会绕过
    // <= 0 之类比较，必须显式 isfinite）。
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.max_position_std_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.max_position_std_m = inf;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.max_forward_std_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.max_forward_std_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.process_accel_std_mps2 = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.process_accel_std_mps2 = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.los_angle_std_rad = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.los_angle_std_rad = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.range_sigma_floor_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.range_sigma_floor_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.range_sigma_ratio = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.range_sigma_ratio = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.measurement_gate_chi2 = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.measurement_gate_chi2 = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.init_max_step_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.init_max_step_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.reset_max_step_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.reset_max_step_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.min_range_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.min_range_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.max_range_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.max_range_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.min_forward_m = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.min_forward_m = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.relative_estimator.max_target_speed_mps = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.relative_estimator.max_target_speed_mps = nan;
    });
}

}  // namespace
