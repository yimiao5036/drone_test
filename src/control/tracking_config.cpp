// =============================================================================
// tracking_config.cpp —— 视觉跟踪控制律配置校验
//
// 字段解析在 config.cpp（主工程约定：配置段缺席用默认值）；本文件只做
// 跨字段/取值校验，非法抛 std::invalid_argument 并携带字段名。
// =============================================================================

#include "control/tracking_config.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace drone::control {

void TrackingConfig::Validate() const {
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!finite(control.frequency_hz) || control.frequency_hz <= 0.0) {
        throw std::invalid_argument("visual_tracking.control.frequency_hz 必须为正");
    }
    if (control.visual_stale_ms <= 0 || control.distance_stale_ms <= 0 ||
        control.attitude_stale_ms <= 0) {
        throw std::invalid_argument("visual_tracking.control.*_stale_ms 必须为正");
    }
    const auto check_ff_gain = [](double value, const char* name) {
        if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
            throw std::invalid_argument(
                std::string("visual_tracking.feedforward.") + name +
                " 必须在 [0, 1] 内");
        }
    };
    check_ff_gain(feedforward.heading_gain, "heading_gain");
    check_ff_gain(feedforward.vertical_gain, "vertical_gain");
    check_ff_gain(feedforward.range_gain, "range_gain");
    if (camera.image_width <= 0 || camera.image_height <= 0) {
        throw std::invalid_argument("visual_tracking.camera.image_width/height 必须为正");
    }
    if (!finite(camera.fx_px) || camera.fx_px <= 0.0 ||
        !finite(camera.fy_px) || camera.fy_px <= 0.0) {
        throw std::invalid_argument("visual_tracking.camera.fx_px/fy_px 必须为正");
    }
    // 主点可以偏离画面中心（2026-09-23 标定 cy=532 vs 360），但必须在画面内
    if (!finite(camera.cx_px) || camera.cx_px < 0.0 ||
        camera.cx_px > camera.image_width ||
        !finite(camera.cy_px) ||
        camera.cy_px < 0.0 || camera.cy_px > camera.image_height) {
        throw std::invalid_argument(
            "visual_tracking.camera.cx_px/cy_px 必须落在画面范围内");
    }
    if (!finite(heading.gain) || heading.gain < 0.0) {
        throw std::invalid_argument("visual_tracking.heading.gain 不得为负");
    }
    if (!finite(heading.integral_gain) ||
        heading.integral_gain < 0.0 ||
        !finite(heading.integral_limit) || heading.integral_limit < 0.0 ||
        !finite(heading.integral_separation_deg) ||
        heading.integral_separation_deg < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.heading.integral_gain/integral_limit/integral_separation_deg 不得为负");
    }
    // 启用积分却给了不限幅（0）时，误差反号后积分需要很久回卷，一律拒绝
    if (heading.integral_gain > 0.0 && !(heading.integral_limit > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.heading.integral_limit 在 integral_gain>0 时必须为正");
    }
    if (!finite(heading.yaw_rate_limit_dps) ||
        heading.yaw_rate_limit_dps <= 0.0 ||
        !finite(heading.yaw_slew_limit_dps2) ||
        heading.yaw_slew_limit_dps2 <= 0.0) {
        throw std::invalid_argument(
            "visual_tracking.heading.yaw_rate_limit_dps/yaw_slew_limit_dps2 必须为正");
    }
    if (!finite(vertical.vz_gain_mps_per_deg) ||
        vertical.vz_gain_mps_per_deg < 0.0 ||
        !finite(vertical.vz_limit_mps) || vertical.vz_limit_mps <= 0.0) {
        throw std::invalid_argument(
            "visual_tracking.vertical.vz_gain_mps_per_deg 不得为负、vz_limit_mps 必须为正");
    }
    if (!finite(vertical.integral_gain) || vertical.integral_gain < 0.0 ||
        !finite(vertical.integral_limit) || vertical.integral_limit < 0.0 ||
        !finite(vertical.integral_separation_deg) ||
        vertical.integral_separation_deg < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.vertical.integral_gain/integral_limit/integral_separation_deg 不得为负");
    }
    if (vertical.integral_gain > 0.0 && !(vertical.integral_limit > 0.0)) {
        throw std::invalid_argument(
            "visual_tracking.vertical.integral_limit 在 integral_gain>0 时必须为正");
    }
    if (!finite(distance.d_exp_m) || distance.d_exp_m <= 0.0) {
        throw std::invalid_argument("visual_tracking.distance.d_exp_m 必须为正");
    }
    if (!finite(distance.kp) || distance.kp < 0.0 ||
        !finite(distance.ki) || distance.ki < 0.0 ||
        !finite(distance.kd) || distance.kd < 0.0 ||
        !finite(distance.integral_limit) ||
        distance.integral_limit < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.kp/ki/kd/integral_limit 不得为负");
    }
    if (!finite(distance.velocity_lag_s) || distance.velocity_lag_s < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.velocity_lag_s 不得为负（0=不计滞后）");
    }
    if (!finite(distance.integral_separation_m) ||
        distance.integral_separation_m < 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.integral_separation_m 不得为负（0=关闭）");
    }
    if (!finite(distance.derivative_filter_coef) ||
        distance.derivative_filter_coef < 0.0 ||
        distance.derivative_filter_coef >= 1.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.derivative_filter_coef 必须在 [0,1) 内");
    }
    if (!finite(distance.approach_velocity_limit_mps) ||
        distance.approach_velocity_limit_mps <= 0.0 ||
        !finite(distance.retreat_velocity_limit_mps) ||
        distance.retreat_velocity_limit_mps <= 0.0) {
        throw std::invalid_argument(
            "visual_tracking.distance.approach/retreat_velocity_limit_mps 必须为正");
    }
    if (!finite(accel_limit.ax_mps2) || accel_limit.ax_mps2 <= 0.0 ||
        !finite(accel_limit.ay_mps2) || accel_limit.ay_mps2 <= 0.0 ||
        !finite(accel_limit.az_mps2) || accel_limit.az_mps2 <= 0.0) {
        throw std::invalid_argument("visual_tracking.accel_limit.* 必须为正");
    }

    // relative_estimator：唯一视觉相对状态估计器的超时/噪声/门控/合法域校验。
    const auto& relative = relative_estimator;
    if (relative.max_coast_ms < 0) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.max_coast_ms 不得为负");
    }
    if (relative.max_range_coast_ms < 0) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.max_range_coast_ms 不得为负");
    }
    if (relative.max_range_coast_ms > relative.max_coast_ms) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.max_range_coast_ms 不得大于 "
            "max_coast_ms（距离有效期不能超过位置有效期）");
    }
    if (relative.range_bind_wait_ms < 0) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.range_bind_wait_ms 不得为负");
    }
    if (relative.range_bind_wait_ms > relative.max_range_coast_ms) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.range_bind_wait_ms 不得大于 "
            "max_range_coast_ms（等待超过测距有效期将永远无法使用完整测距）");
    }
    const auto check_positive_finite = [](double value, const char* name) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument(
                std::string("visual_tracking.relative_estimator.") + name +
                " 必须为有限正数");
        }
    };
    check_positive_finite(relative.max_position_std_m, "max_position_std_m");
    check_positive_finite(relative.max_forward_std_m, "max_forward_std_m");
    check_positive_finite(relative.max_velocity_std_mps,
                          "max_velocity_std_mps");
    check_positive_finite(relative.process_accel_std_mps2,
                          "process_accel_std_mps2");
    check_positive_finite(relative.los_angle_std_rad, "los_angle_std_rad");
    check_positive_finite(relative.range_sigma_floor_m, "range_sigma_floor_m");
    check_positive_finite(relative.range_sigma_ratio, "range_sigma_ratio");
    check_positive_finite(relative.measurement_gate_chi2,
                          "measurement_gate_chi2");
    if (relative.init_confirm_frames < 1) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.init_confirm_frames 必须 >= 1");
    }
    check_positive_finite(relative.init_max_step_m, "init_max_step_m");
    if (relative.reset_confirm_frames < 2) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.reset_confirm_frames 必须 >= 2");
    }
    check_positive_finite(relative.reset_max_step_m, "reset_max_step_m");
    check_positive_finite(relative.min_range_m, "min_range_m");
    check_positive_finite(relative.max_range_m, "max_range_m");
    if (!(relative.min_range_m < relative.max_range_m)) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.min_range_m 必须小于 max_range_m");
    }
    check_positive_finite(relative.min_forward_m, "min_forward_m");
    check_positive_finite(relative.max_target_speed_mps,
                          "max_target_speed_mps");
}

}  // namespace drone::control
