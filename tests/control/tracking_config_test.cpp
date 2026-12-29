// =============================================================================
// tracking_config_test.cpp —— TrackingConfig::Validate 单元测试
//
// 覆盖：默认配置（标定内参）合法；频率/超龄/焦距/主点范围/增益/PID/限幅
// 各非法取值抛 std::invalid_argument。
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

TEST(TrackingConfigTest, RejectsBadPredictionGroup) {
    TrackingConfig cfg;
    cfg.prediction.max_observation_age_ms = 0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.attenuation_start_ms = -1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.attenuation_start_ms = 201;  // 大于 max_observation_age_ms=200
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.gain = 1.1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.gain = -0.1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.max_displacement_m = 0.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.min_stable_frames = -1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.prediction.enabled = true;
    EXPECT_NO_THROW(cfg.Validate());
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

TEST(TrackingConfigTest, RejectsBadInputFilterGroup) {
    TrackingConfig cfg;
    cfg.input_filter.enabled = true;
    EXPECT_NO_THROW(cfg.Validate());
    for (const double bad_alpha : {0.0, -0.1, 1.01}) {
        cfg = TrackingConfig{};
        cfg.input_filter.bearing_alpha = bad_alpha;
        EXPECT_THROW(cfg.Validate(), std::invalid_argument);
        cfg = TrackingConfig{};
        cfg.input_filter.distance_alpha = bad_alpha;
        EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    }
    cfg = TrackingConfig{};
    cfg.input_filter.elevation_max_rate_dps = -1.0;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.input_filter.distance_max_rate_mps = -0.1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.input_filter.lag_compensation = 1.2;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    cfg = TrackingConfig{};
    cfg.input_filter.lag_compensation = -0.1;
    EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    // 0=不限输入变化率，合法
    cfg = TrackingConfig{};
    cfg.input_filter.bearing_max_rate_dps = 0.0;
    cfg.input_filter.elevation_max_rate_dps = 0.0;
    cfg.input_filter.distance_max_rate_mps = 0.0;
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

    // 明确列出的四个历史漏洞字段：NaN 曾能绕过 < / > 比较。
    expect_bad([nan](TrackingConfig& c) { c.prediction.gain = nan; });
    expect_bad([nan](TrackingConfig& c) { c.feedforward.heading_gain = nan; });
    expect_bad([nan](TrackingConfig& c) { c.feedforward.vertical_gain = nan; });
    expect_bad([nan](TrackingConfig& c) { c.feedforward.range_gain = nan; });
    expect_bad([nan](TrackingConfig& c) { c.input_filter.lag_compensation = nan; });
    expect_bad([nan](TrackingConfig& c) {
        c.distance.derivative_filter_coef = nan;
    });

    // 所有浮点范围字段同时拒绝 +Inf/-Inf，避免“只挡 NaN”再次漏网。
    expect_bad([inf](TrackingConfig& c) { c.control.frequency_hz = inf; });
    expect_bad([nan](TrackingConfig& c) { c.control.frequency_hz = nan; });
    expect_bad([inf](TrackingConfig& c) { c.control.prediction_lead_frames = inf; });
    expect_bad([nan](TrackingConfig& c) {
        c.control.velocity_feedforward_gain = nan;
    });
    expect_bad([inf](TrackingConfig& c) { c.control.visual_fps_hz = inf; });
    expect_bad([inf](TrackingConfig& c) { c.prediction.max_displacement_m = inf; });
    expect_bad([nan](TrackingConfig& c) { c.prediction.max_displacement_m = nan; });
    expect_bad([inf](TrackingConfig& c) { c.feedforward.heading_gain = inf; });
    expect_bad([inf](TrackingConfig& c) { c.feedforward.vertical_gain = inf; });
    expect_bad([inf](TrackingConfig& c) { c.feedforward.range_gain = inf; });
    expect_bad([inf](TrackingConfig& c) { c.input_filter.bearing_alpha = inf; });
    expect_bad([nan](TrackingConfig& c) { c.input_filter.velocity_alpha = nan; });
    expect_bad([inf](TrackingConfig& c) {
        c.input_filter.bearing_max_rate_dps = inf;
    });
    expect_bad([nan](TrackingConfig& c) {
        c.input_filter.elevation_max_rate_dps = nan;
    });
    expect_bad([inf](TrackingConfig& c) {
        c.input_filter.distance_max_rate_mps = inf;
    });
    expect_bad([inf](TrackingConfig& c) { c.input_filter.lag_compensation = inf; });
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
    expect_bad([nan](TrackingConfig& c) {
        c.distance.no_distance_approach_limit_mps = nan;
    });
    expect_bad([inf](TrackingConfig& c) { c.accel_limit.ax_mps2 = inf; });
    expect_bad([nan](TrackingConfig& c) { c.accel_limit.ay_mps2 = nan; });
    expect_bad([inf](TrackingConfig& c) { c.accel_limit.az_mps2 = inf; });
}

}  // namespace
