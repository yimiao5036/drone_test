// =============================================================================
// tracking_config.cpp —— 视觉跟踪控制律配置校验
//
// 字段解析在 config.cpp（主工程约定：配置段缺席用默认值）；本文件只做
// 跨字段/取值校验，非法抛 std::invalid_argument 并携带字段名。
// =============================================================================

#include "control/tracking_config.h"

#include <stdexcept>

namespace drone::control {

void TrackingConfig::Validate() const {
    if (!(control.frequency_hz > 0.0)) {
        throw std::invalid_argument("visual_tracking.control.frequency_hz 必须为正");
    }
    if (control.visual_stale_ms <= 0 || control.distance_stale_ms <= 0 ||
        control.attitude_stale_ms <= 0) {
        throw std::invalid_argument("visual_tracking.control.*_stale_ms 必须为正");
    }
    if (control.prediction_lead_frames < 0.0 ||
        control.prediction_lead_frames > 5.0) {
        throw std::invalid_argument(
            "visual_tracking.control.prediction_lead_frames 必须在 [0, 5] 内");
    }
    if (control.velocity_feedforward_gain < 0.0 ||
        control.velocity_feedforward_gain > 2.0) {
        throw std::invalid_argument(
            "visual_tracking.control.velocity_feedforward_gain 必须在 [0, 2] 内");
    }
    if (!(control.visual_fps_hz > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.control.visual_fps_hz 必须为正");
    }
    if (prediction.max_observation_age_ms <= 0 ||
        prediction.attenuation_start_ms < 0 ||
        prediction.attenuation_start_ms > prediction.max_observation_age_ms) {
        throw std::invalid_argument(
            "visual_tracking.prediction.attenuation_start_ms 必须在 "
            "[0, max_observation_age_ms] 内且 max_observation_age_ms > 0");
    }
    if (prediction.gain < 0.0 || prediction.gain > 1.0) {
        throw std::invalid_argument(
            "visual_tracking.prediction.gain 必须在 [0, 1] 内");
    }
    if (!(prediction.max_displacement_m > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.prediction.max_displacement_m 必须为正");
    }
    if (prediction.min_stable_frames < 0) {
        throw std::invalid_argument(
            "visual_tracking.prediction.min_stable_frames 不得为负");
    }
    const auto check_ff_gain = [](double value, const char* name) {
        if (value < 0.0 || value > 1.0) {
            throw std::invalid_argument(
                std::string("visual_tracking.feedforward.") + name +
                " 必须在 [0, 1] 内");
        }
    };
    check_ff_gain(feedforward.heading_gain, "heading_gain");
    check_ff_gain(feedforward.vertical_gain, "vertical_gain");
    check_ff_gain(feedforward.range_gain, "range_gain");
    const auto check_alpha = [](double value, const char* name) {
        if (!(value > 0.0 && value <= 1.0)) {
            throw std::invalid_argument(
                std::string("visual_tracking.input_filter.") + name +
                " 必须在 (0, 1] 内（1=直通）");
        }
    };
    check_alpha(input_filter.bearing_alpha, "bearing_alpha");
    check_alpha(input_filter.elevation_alpha, "elevation_alpha");
    check_alpha(input_filter.distance_alpha, "distance_alpha");
    check_alpha(input_filter.velocity_alpha, "velocity_alpha");
    check_alpha(input_filter.feedforward_alpha, "feedforward_alpha");
    if (!(input_filter.bearing_max_rate_dps >= 0.0) ||
        !(input_filter.elevation_max_rate_dps >= 0.0) ||
        !(input_filter.distance_max_rate_mps >= 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.input_filter.*_max_rate_* 不得为负（0=不限）");
    }
    if (input_filter.lag_compensation < 0.0 ||
        input_filter.lag_compensation > 1.0) {
        throw std::invalid_argument(
            "visual_tracking.input_filter.lag_compensation 必须在 [0,1] 内");
    }
    if (camera.image_width <= 0 || camera.image_height <= 0) {
        throw std::invalid_argument("visual_tracking.camera.image_width/height 必须为正");
    }
    if (!(camera.fx_px > 0.0) || !(camera.fy_px > 0.0)) {
        throw std::invalid_argument("visual_tracking.camera.fx_px/fy_px 必须为正");
    }
    // 主点可以偏离画面中心（2026-09-23 标定 cy=532 vs 360），但必须在画面内
    if (camera.cx_px < 0.0 || camera.cx_px > camera.image_width ||
        camera.cy_px < 0.0 || camera.cy_px > camera.image_height) {
        throw std::invalid_argument(
            "visual_tracking.camera.cx_px/cy_px 必须落在画面范围内");
    }
    if (!(heading.gain >= 0.0)) {
        throw std::invalid_argument("visual_tracking.heading.gain 不得为负");
    }
    if (heading.integral_gain < 0.0 || heading.integral_limit < 0.0 ||
        heading.integral_separation_deg < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.heading.integral_gain/integral_limit/integral_separation_deg 不得为负");
    }
    // 启用积分却给了不限幅（0）时，误差反号后积分需要很久回卷，一律拒绝
    if (heading.integral_gain > 0.0 && !(heading.integral_limit > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.heading.integral_limit 在 integral_gain>0 时必须为正");
    }
    if (!(heading.yaw_rate_limit_dps > 0.0) || !(heading.yaw_slew_limit_dps2 > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.heading.yaw_rate_limit_dps/yaw_slew_limit_dps2 必须为正");
    }
    if (!(vertical.vz_gain_mps_per_deg >= 0.0) || !(vertical.vz_limit_mps > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.vertical.vz_gain_mps_per_deg 不得为负、vz_limit_mps 必须为正");
    }
    if (vertical.integral_gain < 0.0 || vertical.integral_limit < 0.0 ||
        vertical.integral_separation_deg < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.vertical.integral_gain/integral_limit/integral_separation_deg 不得为负");
    }
    if (vertical.integral_gain > 0.0 && !(vertical.integral_limit > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.vertical.integral_limit 在 integral_gain>0 时必须为正");
    }
    if (!(distance.d_exp_m > 0.0)) {
        throw std::invalid_argument("visual_tracking.distance.d_exp_m 必须为正");
    }
    if (distance.kp < 0.0 || distance.ki < 0.0 || distance.kd < 0.0 ||
        distance.integral_limit < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.kp/ki/kd/integral_limit 不得为负");
    }
    if (distance.velocity_lag_s < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.velocity_lag_s 不得为负（0=不计滞后）");
    }
    if (distance.integral_separation_m < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.integral_separation_m 不得为负（0=关闭）");
    }
    if (distance.derivative_filter_coef < 0.0 ||
        distance.derivative_filter_coef >= 1.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.derivative_filter_coef 必须在 [0,1) 内");
    }
    if (!(distance.approach_velocity_limit_mps > 0.0) ||
        !(distance.retreat_velocity_limit_mps > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.distance.approach/retreat_velocity_limit_mps 必须为正");
    }
    if (distance.no_distance_approach_limit_mps < 0.0 ||
        distance.no_distance_exit_grace_ms < 0) {
        throw std::invalid_argument(
            "visual_tracking.distance.no_distance_approach_limit_mps/exit_grace_ms 不得为负");
    }
    if (!(accel_limit.ax_mps2 > 0.0) || !(accel_limit.ay_mps2 > 0.0) ||
        !(accel_limit.az_mps2 > 0.0)) {
        throw std::invalid_argument("visual_tracking.accel_limit.* 必须为正");
    }
}

}  // namespace drone::control
