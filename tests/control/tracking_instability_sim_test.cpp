// =============================================================================
// tracking_instability_sim_test.cpp —— 视觉追踪控制律不稳定注入闭环仿真
//
// 目标：在确定性运动学闭环中同时注入 YOLO 与双目测距不稳定，验证
// TrackingControlLaw 的硬限幅、加速度限幅、超龄降级、判丢刹车与恢复行为：
//   - YOLO：像素中心抖动、单帧误关联大跳变、短时预测 Coast、推理挂起超龄、
//     短时判丢；
//   - 双目：测距噪声、周期/突发失效、单帧 6m 远距野值与 0.5m 近距野值。
//
// 本测试不接触硬件/PX4，只驱动真实 TrackingControlLaw + 简化一阶响应运动学，
// 用确定性伪随机/时间表生成故障，因而可重复、可快速回归。
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "control/tracking_control_law.h"
#include "control/tracking_config.h"
#include "control/tracking_types.h"

namespace drone::control {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

// 不稳定注入分项掩码（诊断用；默认全开，保持既有回归口径不变）。
constexpr unsigned kNoisePixelJitter = 1u << 0u;      // ±2px 像素抖动
constexpr unsigned kNoisePixelOutlier = 1u << 1u;     // 周期性 55px/-35px 误关联
constexpr unsigned kNoiseStereoDropout = 1u << 2u;    // 周期/突发测距失效
constexpr unsigned kNoiseStereoSpike = 1u << 3u;      // 80ms 6m/0.5m 野值
constexpr unsigned kNoiseRangeJitter = 1u << 4u;      // ±0.04m 测距抖动
constexpr unsigned kNoiseVelocity = 1u << 5u;         // ±0.08m/s 目标速度噪声
constexpr unsigned kNoiseAll =
    kNoisePixelJitter | kNoisePixelOutlier | kNoiseStereoDropout |
    kNoiseStereoSpike | kNoiseRangeJitter | kNoiseVelocity;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

/// 与当前 config/config.json 生产 visual_tracking 参数对齐；
/// heading/vertical 积分可单独覆盖以便后续整定对照。
TrackingInputFilterConfig ProductionInputFilterConfig() {
    TrackingInputFilterConfig filter;
    filter.enabled = true;
    filter.bearing_alpha = 0.7;
    filter.elevation_alpha = 0.7;
    filter.distance_alpha = 0.7;
    filter.velocity_alpha = 0.75;
    filter.bearing_max_rate_dps = 90.0;
    filter.elevation_max_rate_dps = 60.0;
    filter.distance_max_rate_mps = 12.0;
    filter.lag_compensation = 1.0;
    return filter;
}

/// 频扫时保持输入滤波的连续时间带宽不随外环频率变化：把 30Hz 生产 α 按
/// τ_ref = -dt_ref/ln(1-α_ref) 换算到目标频率的等效 α(hz)=1-exp(-dt/τ_ref)。
/// 否则 10Hz 时同一 α 的滤波时间常数会是 30Hz 的 3 倍，跨频率排名不公平。
TrackingInputFilterConfig NormalizeFilterAlphaForFrequency(
    TrackingInputFilterConfig filter, double hz, double reference_hz = 30.0) {
    if (std::fabs(hz - reference_hz) < 1e-9) {
        return filter;
    }
    const double dt_ref = 1.0 / reference_hz;
    const double dt = 1.0 / hz;
    const auto convert = [dt_ref, dt](double alpha) {
        if (!(alpha > 0.0) || alpha >= 1.0) {
            return 1.0;
        }
        const double tau_ref = -dt_ref / std::log(1.0 - alpha);
        return std::clamp(1.0 - std::exp(-dt / tau_ref), 1e-6, 1.0);
    };
    filter.bearing_alpha = convert(filter.bearing_alpha);
    filter.elevation_alpha = convert(filter.elevation_alpha);
    filter.distance_alpha = convert(filter.distance_alpha);
    filter.velocity_alpha = convert(filter.velocity_alpha);
    return filter;
}

TrackingConfig ProductionTrackingConfig(double heading_integral_gain,
                                        double vertical_integral_gain,
                                        double frequency_hz = 30.0,
                                        bool enable_prediction = false,
                                        bool enable_feedforward = false,
                                        double prediction_gain = 0.8,
                                        bool enable_input_filter = true,
                                        const TrackingInputFilterConfig&
                                            filter_override =
                                                ProductionInputFilterConfig()) {
    TrackingConfig cfg;
    cfg.control.frequency_hz = frequency_hz;
    cfg.prediction.enabled = enable_prediction;
    cfg.prediction.gain = prediction_gain;
    cfg.feedforward.enabled = enable_feedforward;
    cfg.control.visual_stale_ms = 200;
    cfg.control.distance_stale_ms = 500;
    cfg.control.attitude_stale_ms = 300;
    cfg.camera.image_width = 1280;
    cfg.camera.image_height = 720;
    cfg.camera.fx_px = 1006.59;
    cfg.camera.fy_px = 1006.07;
    cfg.camera.cx_px = 674.76;
    cfg.camera.cy_px = 526.70;
    cfg.heading.mode = HeadingMode::kRate;
    cfg.heading.gain = 0.9;
    cfg.heading.integral_gain = heading_integral_gain;
    cfg.heading.integral_limit = 120.0;
    cfg.heading.integral_separation_deg = 3.0;
    cfg.heading.yaw_rate_limit_dps = 60.0;
    cfg.heading.yaw_slew_limit_dps2 = 180.0;
    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.integral_gain = vertical_integral_gain;
    cfg.vertical.integral_limit = 40.0;
    cfg.vertical.integral_separation_deg = 3.0;
    cfg.vertical.vz_limit_mps = 2.0;
    cfg.distance.d_exp_m = 2.0;
    cfg.distance.kp = 1.8;
    cfg.distance.ki = 0.25;
    cfg.distance.kd = 0.1;
    cfg.distance.integral_limit = 6.0;
    cfg.distance.derivative_filter_coef = 0.6;
    cfg.distance.integral_separation_m = 1.0;
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.distance.no_distance_action = NoDistanceAction::kHold;
    cfg.accel_limit.ax_mps2 = 3.0;
    cfg.accel_limit.az_mps2 = 1.5;
    cfg.input_filter = filter_override;
    cfg.input_filter.enabled = enable_input_filter;
    return cfg;
}

struct SimMetrics {
    int ticks = 0;
    int degraded_ticks = 0;
    int brake_ticks = 0;
    int coast_ticks = 0;
    int nonfinite_ticks = 0;
    double max_yaw_rate_dps = 0.0;
    double max_yaw_rate_step_dps = 0.0;
    double max_abs_vz_mps = 0.0;
    double max_vz_step_mps = 0.0;
    double max_vz_step_t_s = 0.0;
    double max_horiz_speed_mps = 0.0;
    double max_horiz_step_mps = 0.0;
    double max_horiz_step_t_s = 0.0;
    double tail_range_abs_mean_m = 0.0;
    double tail_beta_abs_mean_deg = 0.0;
    double tail_alpha_abs_mean_deg = 0.0;
};

/// 简化运动学闭环：
/// - 目标在 N/E/D 三维做平滑周期机动，起点 (2.7,-,0.0)m，期望距离 2m；
/// - 本机只执行控制律输出的 NED 速度（一阶滞后 0.15s）与偏航角速度（0.12s）；
/// - 相机零 roll/pitch，像素由相对几何投影生成。
/// inject=false 为无故障基线；inject=true 注入 YOLO/双目不稳定。
SimMetrics RunTrackingSimulation(bool inject, double heading_integral_gain,
                                 double vertical_integral_gain) {
    TrackingControlLaw law(ProductionTrackingConfig(
        heading_integral_gain, vertical_integral_gain));
    SimMetrics m;

    double self_n = 0.0;
    double self_e = 0.0;
    double self_d = 0.0;
    double self_vn = 0.0;
    double self_ve = 0.0;
    double self_vd = 0.0;
    double yaw_rad = 0.0;
    double yaw_rate_dps = 0.0;

    double last_meas_px = 0.0;
    double last_meas_py = 0.0;
    std::int64_t last_meas_track_ms = 0;
    std::int64_t last_obs_ms = 0;
    std::uint32_t rng = 0x12345678u;
    auto uniform = [&rng]() {
        rng = rng * 1664525u + 1013904223u;
        return (static_cast<double>((rng >> 8u) & 0xFFFFu) / 32767.5) - 1.0;
    };

    // 生产外环 30Hz（2026-12-29）：故障注入与恢复统计同样按 30Hz 执行。
    const double dt_s = 1.0 / 30.0;
    const int kTicks = 660;  // 22s
    double prev_vz = 0.0;
    double prev_horiz = 0.0;
    double prev_yaw_rate = 0.0;
    ControlMode prev_mode = ControlMode::kDegradedHold;
    bool prev_stereo_ok = false;
    double tail_range_sum = 0.0;
    double tail_beta_sum = 0.0;
    double tail_alpha_sum = 0.0;
    int tail_count = 0;

    auto in = [](double t, double lo, double hi) {
        return t >= lo && t < hi;
    };

    for (int k = 0; k < kTicks; ++k) {
        const double t = static_cast<double>(k) * dt_s;
        const std::int64_t now_ms = 10000 + static_cast<std::int64_t>(t * 1000.0);
        // 目标三维复合机动：横向摆幅 ±0.8m、前向 ±0.25m、高度 ±0.25m。
        const double target_n = 2.7 + 0.25 * std::sin(0.5 * t);
        const double target_e = 0.8 * std::sin(0.65 * t);
        const double target_d = 0.25 * std::sin(0.9 * t);

        const double rn = target_n - self_n;
        const double re = target_e - self_e;
        const double rd = target_d - self_d;
        const double cy = std::cos(yaw_rad);
        const double sy = std::sin(yaw_rad);
        const double forward = rn * cy + re * sy;
        const double right = -rn * sy + re * cy;
        const double forward_safe = std::max(0.3, forward);
        const double true_u =
            ProductionTrackingConfig(0.0, 0.0).camera.cx_px +
            ProductionTrackingConfig(0.0, 0.0).camera.fx_px * right / forward_safe;
        const double true_v =
            ProductionTrackingConfig(0.0, 0.0).camera.cy_px +
            ProductionTrackingConfig(0.0, 0.0).camera.fy_px * rd / forward_safe;

        bool yolo_lost = false;
        bool yolo_coast = false;
        bool yolo_hang = false;
        bool yolo_misassoc = false;
        bool stereo_ok = true;
        bool stereo_outlier = false;
        double stereo_distance = forward_safe;

        if (inject) {
            // 像素抖动 ±2px。
            double u_noisy = true_u + 2.0 * uniform();
            double v_noisy = true_v + 2.0 * uniform();
            // YOLO 短时预测 Coast、推理挂起超龄、短时判丢。
            yolo_coast = in(t, 4.0, 4.3) || in(t, 9.0, 9.2);
            yolo_hang = in(t, 13.0, 13.35);
            yolo_lost = in(t, 17.0, 17.12);
            yolo_misassoc = std::fabs(t - 5.0) < 1e-6 ||
                            std::fabs(t - 11.0) < 1e-6;
            if (yolo_misassoc) {
                // 单帧误关联：像素中心大幅跳变，下一帧恢复正常。
                u_noisy += 55.0;
                v_noisy -= 35.0;
            }
            if (!yolo_coast && !yolo_hang && !yolo_lost) {
                last_meas_px = u_noisy;
                last_meas_py = v_noisy;
            }
            // 双目：周期单帧失效 + 两段突发失效 + 单帧远/近野值。
            if ((k % 39) == 7 || in(t, 6.0, 6.35) || in(t, 14.0, 14.25)) {
                stereo_ok = false;
            }
            if (std::fabs(t - 7.0) < 1e-6) {
                stereo_distance = 6.0;
                stereo_outlier = true;
            }
            if (std::fabs(t - 15.0) < 1e-6) {
                stereo_distance = 0.5;
                stereo_outlier = true;
            }
            if (stereo_ok && !stereo_outlier) {
                stereo_distance += 0.04 * uniform();
            }
        } else {
            last_meas_px = true_u;
            last_meas_py = true_v;
        }

        ControlSnapshot snap;
        snap.attitude_present = true;
        snap.attitude_time_ms = now_ms;
        snap.roll_rad = 0.0;
        snap.pitch_rad = 0.0;
        snap.yaw_rad = yaw_rad;
        snap.yaw_rate_radps = yaw_rate_dps * kDegToRad;

        if (yolo_lost) {
            last_obs_ms = now_ms;
            snap.track.tracked = false;
            snap.track_time_ms = now_ms;
            snap.observation_time_ms = now_ms;
        } else if (yolo_coast || yolo_hang) {
            snap.track.tracked = true;
            snap.track.is_predicted = true;
            snap.track.center_x = last_meas_px;
            snap.track.center_y = last_meas_py;
            if (yolo_hang) {
                // 推理线程挂起：不再刷新 observation，超过 200ms 视觉超龄。
                snap.observation_time_ms = last_obs_ms;
            } else {
                last_obs_ms = now_ms;
                snap.observation_time_ms = now_ms;
            }
            snap.track_time_ms = last_meas_track_ms;
        } else {
            last_obs_ms = now_ms;
            last_meas_track_ms = now_ms;
            snap.track.tracked = true;
            snap.track.is_predicted = false;
            snap.track.center_x = last_meas_px;
            snap.track.center_y = last_meas_py;
            snap.track_time_ms = now_ms;
            snap.observation_time_ms = now_ms;
        }
        snap.distance_valid = stereo_ok;
        snap.target_distance_m = stereo_ok ? stereo_distance : 0.0;
        snap.distance_time_ms = now_ms;

        const ControlOutput out = law.Update(snap, now_ms);
        ++m.ticks;
        if (!std::isfinite(out.vx_mps) || !std::isfinite(out.vy_mps) ||
            !std::isfinite(out.vz_mps) || !std::isfinite(out.yaw_rate_dps)) {
            ++m.nonfinite_ticks;
            continue;
        }
        if (out.mode == ControlMode::kDegradedHold) {
            ++m.degraded_ticks;
        }
        if (out.mode == ControlMode::kBrakeHover) {
            ++m.brake_ticks;
        }
        if (out.coast_active) {
            ++m.coast_ticks;
        }
        const double horiz = std::hypot(out.vx_mps, out.vy_mps);
        m.max_yaw_rate_dps =
            std::max(m.max_yaw_rate_dps, std::fabs(out.yaw_rate_dps));
        m.max_abs_vz_mps = std::max(m.max_abs_vz_mps, std::fabs(out.vz_mps));
        m.max_horiz_speed_mps = std::max(m.max_horiz_speed_mps, horiz);
        // 变化率限幅只约束连续正常速度航向拍；安全降级/刹车的零输出跳变
        // 属于主动停机，不纳入 slew 上界。
        // 无距离 hold 会把速度安全归零（不受加速度限幅约束），因此 slew 断言
        // 只覆盖连续“测距有效 + 正常速度航向”拍。
        if (stereo_ok && prev_stereo_ok &&
            out.mode == ControlMode::kVelocityHeading &&
            prev_mode == ControlMode::kVelocityHeading) {
            m.max_yaw_rate_step_dps =
                std::max(m.max_yaw_rate_step_dps,
                         std::fabs(out.yaw_rate_dps - prev_yaw_rate));
            m.max_vz_step_mps =
                std::max(m.max_vz_step_mps, std::fabs(out.vz_mps - prev_vz));
            m.max_horiz_step_mps =
                std::max(m.max_horiz_step_mps, std::fabs(horiz - prev_horiz));
            if (std::fabs(out.vz_mps - prev_vz) >= m.max_vz_step_mps - 1e-12) {
                m.max_vz_step_t_s = t;
            }
            if (std::fabs(horiz - prev_horiz) >= m.max_horiz_step_mps - 1e-12) {
                m.max_horiz_step_t_s = t;
            }
        }
        prev_vz = out.vz_mps;
        prev_horiz = horiz;
        prev_yaw_rate = out.yaw_rate_dps;
        prev_mode = out.mode;
        prev_stereo_ok = stereo_ok;

        // 一阶滞后执行机构模型：无效/降级输出按零速度处理。
        const double cmd_vn = out.valid ? out.vx_mps : 0.0;
        const double cmd_ve = out.valid ? out.vy_mps : 0.0;
        const double cmd_vd = out.valid ? out.vz_mps : 0.0;
        const double cmd_yaw_rate = out.valid ? out.yaw_rate_dps : 0.0;
        // 一阶执行机构用与步长无关的精确零阶保持离散（1 - exp(-dt/τ)）；
        // 旧写法 min(1, dt/τ) 在 10Hz 时等效 τ 只有 0.056s，会把低频外环
        // 误模拟得比高频“更灵敏”，不能用于跨频率对比。
        const double alpha_v = 1.0 - std::exp(-dt_s / 0.15);
        const double alpha_yaw = 1.0 - std::exp(-dt_s / 0.12);
        self_vn += (cmd_vn - self_vn) * alpha_v;
        self_ve += (cmd_ve - self_ve) * alpha_v;
        self_vd += (cmd_vd - self_vd) * alpha_v;
        yaw_rate_dps += (cmd_yaw_rate - yaw_rate_dps) * alpha_yaw;
        yaw_rad += yaw_rate_dps * kDegToRad * dt_s;
        self_n += self_vn * dt_s;
        self_e += self_ve * dt_s;
        self_d += self_vd * dt_s;

        // 末 2s（故障均已结束）统计稳态残差。
        if (t >= 20.0) {
            const double tail_range =
                (target_n - self_n) * std::cos(yaw_rad) +
                (target_e - self_e) * std::sin(yaw_rad);
            tail_range_sum += std::fabs(tail_range - 2.0);
            tail_beta_sum += std::fabs(out.beta_rel_deg);
            tail_alpha_sum += std::fabs(out.alpha_deg);
            ++tail_count;
        }
    }
    if (tail_count > 0) {
        m.tail_range_abs_mean_m = tail_range_sum / tail_count;
        m.tail_beta_abs_mean_deg = tail_beta_sum / tail_count;
        m.tail_alpha_abs_mean_deg = tail_alpha_sum / tail_count;
    }
    return m;
}

/// 诊断轨迹行：仅当调用方传入 trace_out（环境变量 DRONE_SIM_TRACE_DIR 开启）时记录。
/// 真值误差与 PID 内部分解分开保存，绘图时必须用真值评价跟踪、用控制律内部值解释输出。
struct FrequencyTraceRow {
    double t_s = 0.0;
    double true_alpha_deg = 0.0;
    double true_beta_deg = 0.0;
    double true_fwd_m = 0.0;
    double range_error_m = 0.0;
    // 输入链诊断：raw 是像素/测距观测直接值（含注入噪声），filtered 是控制端
    // 输入低通+变化率限幅后的值；两者都早于延迟预测和误差/PID 计算。
    double raw_alpha_cam_deg = 0.0;
    double filtered_alpha_cam_deg = 0.0;
    double raw_distance_m = 0.0;
    double filtered_distance_m = 0.0;
    // 当前所用视觉帧采集时刻的真实几何，用于和含噪观测直接比对注入量。
    double capture_true_alpha_cam_deg = 0.0;
    double capture_true_distance_m = 0.0;
    double ctrl_alpha_deg = 0.0;
    double ctrl_beta_deg = 0.0;
    double meas_distance_m = 0.0;
    double predicted_distance_m = 0.0;
    bool distance_valid = false;
    bool distance_pid_valid = false;
    double distance_pid_error = 0.0;
    double distance_pid_p = 0.0;
    double distance_pid_i = 0.0;
    double distance_pid_d = 0.0;
    double distance_pid_raw = 0.0;
    double distance_pid_output = 0.0;
    double range_feedforward_mps = 0.0;
    double vx_cmd_mps = 0.0;
    double vertical_p_term_mps = 0.0;
    double vertical_feedforward_mps = 0.0;
    double vz_cmd_mps = 0.0;
    double yaw_rate_cmd_dps = 0.0;
    bool valid = false;
    bool coast = false;
    bool latency_compensated = false;
    double observation_age_ms = 0.0;
    double lead_ms = 0.0;
};

struct FrequencySimMetrics {
    int nonfinite_ticks = 0;
    double tail_range_mae_m = 0.0;
    double tail_beta_mae_deg = 0.0;
    double tail_alpha_mae_deg = 0.0;
    double beta_bias_deg = 0.0;
    double beta_std_deg = 0.0;
    double beta_p95_deg = 0.0;
    double alpha_bias_deg = 0.0;
    double alpha_std_deg = 0.0;
    double range_bias_m = 0.0;
    double range_std_m = 0.0;
    double mean_age_ms = 0.0;
    double yaw_sat_frac = 0.0;
    double yaw_rate_rms_dps = 0.0;
    double max_yaw_rate_dps = 0.0;
    double max_abs_vz_mps = 0.0;
    int tail_distance_invalid_ticks = 0;
};

/// 多频率外环对比（30Hz 视觉、采集→状态延迟、10–60Hz 控制外环）：
/// 视觉测量按 30Hz 更新并携带采集时刻；控制循环以 hz 运行。用于挑一个
/// 在延迟/抖动下误差较低、且不低于现有安全约束的调度频率。
/// 频扫只改变控制外环频率：视觉固定 30Hz，输入滤波 α 按参考频率换算以保持
/// 连续时间带宽一致，目标速度也按独立 30Hz 固定时刻发布（不受控制频率影响）。
/// 这样跨频率差异才归因于控制调度采样/零阶保持，而不是滤波强度或速度台阶错位。
/// 注意频扫只衡量“当前输入链 + 当前增益”下的总误差，不能据此断言
/// “提频本身让控制变差”；高外环频率仍会更充分地采样 30Hz 视觉抖动。
/// enable_prediction=true 时按真实控制链路喂入目标 NED 速度与本机地速，
/// 控制律用观测年龄做延迟预测；latency_s 为采集→状态可见延迟。
FrequencySimMetrics RunFrequencySimulation(double hz, bool inject,
                                           bool enable_prediction = false,
                                           bool enable_feedforward = false,
                                           double latency_s = 0.08,
                                           double prediction_gain = 0.8,
                                           double target_velocity_period_s = 1.0 / 30.0,
                                           bool enable_input_filter = true,
                                           const TrackingInputFilterConfig&
                                               filter_override =
                                                   ProductionInputFilterConfig(),
                                           std::vector<FrequencyTraceRow>*
                                               trace_out = nullptr,
                                           unsigned noise_mask = kNoiseAll) {
    TrackingConfig law_cfg = ProductionTrackingConfig(
        0.0, 0.0, hz, enable_prediction, enable_feedforward, prediction_gain,
        enable_input_filter, filter_override);
    if (enable_input_filter) {
        law_cfg.input_filter =
            NormalizeFilterAlphaForFrequency(law_cfg.input_filter, hz);
    }
    TrackingControlLaw law(law_cfg);
    FrequencySimMetrics m;
    const double dt_s = 1.0 / hz;
    const double kLatencyS = latency_s;
    const double kVisionPeriodS = 1.0 / 30.0;
    const double kTargetVelocityPeriodS = target_velocity_period_s;
    const double kDurationS = 20.0;
    const int ticks = static_cast<int>(std::lround(kDurationS / dt_s));

    struct Hist {
        double t;
        double self_n;
        double self_e;
        double self_d;
        double yaw;
    };
    std::vector<Hist> hist;
    hist.reserve(static_cast<std::size_t>(ticks) + 2);

    double self_n = 0.0, self_e = 0.0, self_d = 0.0;
    double self_vn = 0.0, self_ve = 0.0, self_vd = 0.0;
    double yaw = 0.0, yaw_rate_dps = 0.0;
    double meas_px = 0.0, meas_py = 0.0;
    double meas_dist = 0.0;
    double meas_true_alpha_cam_deg = 0.0;
    double meas_true_distance_m = 0.0;
    std::array<double, 3> tvel{0.0, 0.0, 0.0};
    // 目标速度相位与 10Hz 控制节拍错开：若两者同相，10Hz 控制每一拍都恰好
    // 拿到最新速度，而 20–60Hz 有部分拍吃到最多 100ms 旧速度，频扫会得到
    // “10Hz 更好”的假象（真实系统中两者线程独立、相位不固定）。
    double next_tvel_s = 0.037;
    bool stereo_ok = true;
    bool has_meas = false;
    std::int64_t last_meas_ms = 0;
    std::int64_t last_capture_ms = 0;
    // 视觉帧按固定 30Hz 采集，与控制外环频率解耦；帧在采集 + 延迟后
    // 才进入控制快照（最新可用帧零阶保持）。
    double next_vis_capture_s = 0.2;
    std::uint64_t vis_index = 0;
    std::uint32_t rng = 0x9E3779B9u;
    auto uniform = [&rng]() {
        rng = rng * 1664525u + 1013904223u;
        return (static_cast<double>((rng >> 8u) & 0xFFFFu) / 32767.5) - 1.0;
    };
    auto target_at = [](double t) {
        return std::array<double, 3>{
            2.7 + 0.25 * std::sin(0.8 * t),
            0.9 * std::sin(1.5 * t),
            0.25 * std::sin(1.2 * t)};
    };
    auto target_vel_at = [](double t) {
        return std::array<double, 3>{
            0.2 * std::cos(0.8 * t),
            1.35 * std::cos(1.5 * t),
            0.3 * std::cos(1.2 * t)};
    };
    auto interp_hist = [&hist](double t) {
        if (hist.empty()) {
            return Hist{0.0, 0.0, 0.0, 0.0, 0.0};
        }
        if (t <= hist.front().t) {
            return hist.front();
        }
        for (std::size_t i = 1; i < hist.size(); ++i) {
            if (hist[i].t >= t) {
                const Hist& a = hist[i - 1];
                const Hist& b = hist[i];
                const double u = (b.t > a.t) ? (t - a.t) / (b.t - a.t) : 0.0;
                return Hist{t, a.self_n + (b.self_n - a.self_n) * u,
                            a.self_e + (b.self_e - a.self_e) * u,
                            a.self_d + (b.self_d - a.self_d) * u,
                            a.yaw + (b.yaw - a.yaw) * u};
            }
        }
        return hist.back();
    };

    double range_sum = 0.0, beta_sum = 0.0, alpha_sum = 0.0;
    double beta_signed_sum = 0.0, beta_sq_sum = 0.0;
    double alpha_signed_sum = 0.0, alpha_sq_sum = 0.0;
    double range_signed_sum = 0.0, range_sq_sum = 0.0, age_sum = 0.0;
    double yaw_sat_ticks = 0.0, yaw_rate_sq_sum = 0.0;
    std::vector<double> beta_abs_hist, alpha_abs_hist;
    int tail_n = 0;
    const TrackingConfig& cfg = law_cfg;
    for (int k = 0; k < ticks; ++k) {
        const double t = static_cast<double>(k) * dt_s;
        hist.push_back(Hist{t, self_n, self_e, self_d, yaw});
        const std::int64_t now_ms =
            10000 + static_cast<std::int64_t>(std::llround(t * 1000.0));

        // TargetEstimator 以独立 30Hz 固定时刻发布 TargetState（相位与控制错开）：
        // 用 while 消费全部到期的发布时刻，保证 10/20Hz 外环看到的是真实 33ms
        // 零阶保持值，而不是被控制拍拖慢成 100/50ms 更新；仅故障注入场景叠加
        // ±0.08m/s 估计误差，干净场景必须无噪声。
        while (t >= next_tvel_s) {
            const auto tv = target_vel_at(next_tvel_s);
            const double tvel_noise =
                (inject && (noise_mask & kNoiseVelocity) != 0u) ? 0.08 : 0.0;
            tvel = {tv[0] + tvel_noise * uniform(),
                    tv[1] + tvel_noise * uniform(),
                    tv[2] + tvel_noise * uniform()};
            next_tvel_s += kTargetVelocityPeriodS;
        }

        while (t >= next_vis_capture_s + kLatencyS) {
            const double t_cap = next_vis_capture_s;
            const Hist h = interp_hist(t_cap);
            const auto tgt = target_at(t_cap);
            const double rn = tgt[0] - h.self_n;
            const double re = tgt[1] - h.self_e;
            const double rd = tgt[2] - h.self_d;
            const double cy = std::cos(h.yaw);
            const double sy = std::sin(h.yaw);
            const double fwd = std::max(0.3, rn * cy + re * sy);
            const double right = -rn * sy + re * cy;
            double u = cfg.camera.cx_px + cfg.camera.fx_px * right / fwd;
            double v = cfg.camera.cy_px + cfg.camera.fy_px * rd / fwd;
            double dist = fwd;
            const double true_alpha_cam_deg =
                std::atan2(rd, fwd) * kRadToDeg;
            stereo_ok = true;
            if (inject) {
                if ((noise_mask & kNoisePixelJitter) != 0u) {
                    u += 2.0 * uniform();
                    v += 2.0 * uniform();
                }
                if ((noise_mask & kNoisePixelOutlier) != 0u &&
                    (vis_index % 17u) == 5u) {
                    u += 55.0;
                    v -= 35.0;
                }
                if ((noise_mask & kNoiseStereoDropout) != 0u &&
                    ((vis_index % 13u) == 7u || (t >= 6.0 && t < 6.35) ||
                     (t >= 14.0 && t < 14.25))) {
                    stereo_ok = false;
                }
                if ((noise_mask & kNoiseStereoSpike) != 0u &&
                    t >= 7.0 && t < 7.08) {
                    dist = 6.0;
                } else if ((noise_mask & kNoiseStereoSpike) != 0u &&
                           t >= 15.0 && t < 15.08) {
                    dist = 0.5;
                } else if (stereo_ok &&
                           (noise_mask & kNoiseRangeJitter) != 0u) {
                    dist += 0.04 * uniform();
                }
            }
            meas_px = u;
            meas_py = v;
            meas_dist = dist;
            meas_true_alpha_cam_deg = true_alpha_cam_deg;
            meas_true_distance_m = fwd;
            last_meas_ms = now_ms;
            last_capture_ms = 10000 +
                static_cast<std::int64_t>(std::llround(t_cap * 1000.0));
            has_meas = true;
            ++vis_index;
            next_vis_capture_s += kVisionPeriodS;
        }

        ControlSnapshot snap;
        snap.attitude_present = true;
        snap.attitude_time_ms = now_ms;
        snap.yaw_rad = yaw;
        // 机体水平（roll=pitch=0）时偏航角速度即机体 z 轴角速度；
        // 预测的自转动补偿需要 true 的速率有效位。
        snap.attitude_rates_valid = true;
        snap.roll_rate_radps = 0.0;
        snap.pitch_rate_radps = 0.0;
        snap.yaw_rate_radps = yaw_rate_dps * kDegToRad;
        snap.track.tracked = has_meas;
        snap.track.is_predicted = false;
        snap.track.center_x = meas_px;
        snap.track.center_y = meas_py;
        snap.track.consecutive_detected_frames = has_meas ? 10 : 0;
        snap.track_time_ms = last_meas_ms;
        snap.observation_time_ms = now_ms;
        snap.capture_time_ms = last_capture_ms;
        snap.e2e_latency_ms = kLatencyS * 1000.0;
        snap.distance_valid = stereo_ok && has_meas;
        snap.target_distance_m = snap.distance_valid ? meas_dist : 0.0;
        snap.distance_time_ms = last_meas_ms;
        // 自机 NED 速度（PX4 LOCAL_POSITION_NED 同源）与 TargetEstimator
        // 目标 NED 速度（10Hz 发布并保持）。
        snap.velocity_x_mps = self_vn;
        snap.velocity_y_mps = self_ve;
        snap.velocity_z_mps = self_vd;
        snap.target_velocity_valid_n = true;
        snap.target_velocity_valid_e = true;
        snap.target_velocity_valid_d = true;
        snap.target_velocity_n_mps = tvel[0];
        snap.target_velocity_e_mps = tvel[1];
        snap.target_velocity_d_mps = tvel[2];

        const ControlOutput out = law.Update(snap, now_ms);
        if (trace_out != nullptr) {
            FrequencyTraceRow row;
            row.t_s = t;
            const auto tgt = target_at(t);
            const double rn = tgt[0] - self_n;
            const double re = tgt[1] - self_e;
            const double rd = tgt[2] - self_d;
            const double true_beta = std::atan2(re, rn) - yaw;
            row.true_beta_deg = true_beta * kRadToDeg;
            row.true_alpha_deg = std::atan2(rd, std::hypot(rn, re)) * kRadToDeg;
            row.true_fwd_m = rn * std::cos(yaw) + re * std::sin(yaw);
            row.range_error_m = row.true_fwd_m - 2.0;
            row.raw_alpha_cam_deg = out.raw_alpha_cam_deg;
            row.filtered_alpha_cam_deg = out.filtered_alpha_cam_deg;
            row.raw_distance_m = out.raw_distance_m;
            row.filtered_distance_m = out.filtered_distance_m;
            row.capture_true_alpha_cam_deg = meas_true_alpha_cam_deg;
            row.capture_true_distance_m = meas_true_distance_m;
            row.ctrl_alpha_deg = out.alpha_deg;
            row.ctrl_beta_deg = out.beta_rel_deg;
            row.meas_distance_m =
                snap.distance_valid ? snap.target_distance_m : 0.0;
            row.predicted_distance_m = out.predicted_distance_m;
            row.distance_valid = snap.distance_valid;
            row.distance_pid_valid = out.distance_pid_terms.valid;
            row.distance_pid_error = out.distance_pid_terms.error;
            row.distance_pid_p = out.distance_pid_terms.p_term;
            row.distance_pid_i = out.distance_pid_terms.i_term;
            row.distance_pid_d = out.distance_pid_terms.d_term;
            row.distance_pid_raw = out.distance_pid_terms.raw;
            row.distance_pid_output = out.distance_pid_terms.output;
            row.range_feedforward_mps = out.range_feedforward_mps;
            row.vx_cmd_mps = out.vx_mps;
            // 俯仰通道当前为纯 P（integral_gain=0，k_d 默认 0）+ 目标垂直速度前馈，
            // 再经 az 加速度限幅；下行输出记录最终 vz，用于与纯 P 分量区分。
            row.vertical_p_term_mps =
                cfg.vertical.vz_gain_mps_per_deg * out.alpha_deg;
            row.vertical_feedforward_mps = out.vertical_feedforward_mps;
            row.vz_cmd_mps = out.vz_mps;
            row.yaw_rate_cmd_dps = out.yaw_rate_dps;
            row.valid = out.valid;
            row.coast = out.coast_active;
            row.latency_compensated = out.latency_compensated;
            row.observation_age_ms = out.observation_age_ms;
            row.lead_ms = out.latency_lead_ms;
            trace_out->push_back(row);
        }
        if (!std::isfinite(out.vx_mps) || !std::isfinite(out.vy_mps) ||
            !std::isfinite(out.vz_mps) || !std::isfinite(out.yaw_rate_dps)) {
            ++m.nonfinite_ticks;
            continue;
        }
        m.max_yaw_rate_dps =
            std::max(m.max_yaw_rate_dps, std::fabs(out.yaw_rate_dps));
        m.max_abs_vz_mps = std::max(m.max_abs_vz_mps, std::fabs(out.vz_mps));
        if (t >= 8.0) {
            if (!snap.distance_valid) {
                ++m.tail_distance_invalid_ticks;
            }
            if (std::fabs(out.yaw_rate_dps) >=
                cfg.heading.yaw_rate_limit_dps - 1e-6) {
                ++yaw_sat_ticks;
            }
            yaw_rate_sq_sum += out.yaw_rate_dps * out.yaw_rate_dps;
            const auto tgt = target_at(t);
            const double rn = tgt[0] - self_n;
            const double re = tgt[1] - self_e;
            const double rd = tgt[2] - self_d;
            const double fwd = rn * std::cos(yaw) + re * std::sin(yaw);
            range_sum += std::fabs(fwd - 2.0);
            range_signed_sum += fwd - 2.0;
            range_sq_sum += (std::fabs(fwd - 2.0)) * (std::fabs(fwd - 2.0));
            // 跟踪性能用真值误差评价（控制律内部 beta/alpha 在延迟下是
            // 旧观测或预测值，不能作为跨频率/跨预测开关的统一口径）。
            double true_beta = std::atan2(re, rn) - yaw;
            while (true_beta > kPi) true_beta -= 2.0 * kPi;
            while (true_beta < -kPi) true_beta += 2.0 * kPi;
            const double true_alpha =
                std::atan2(rd, std::hypot(rn, re));
            beta_sum += std::fabs(true_beta) * kRadToDeg;
            alpha_sum += std::fabs(true_alpha) * kRadToDeg;
            beta_signed_sum += true_beta * kRadToDeg;
            alpha_signed_sum += true_alpha * kRadToDeg;
            const double beta_deg = true_beta * kRadToDeg;
            const double alpha_deg = true_alpha * kRadToDeg;
            beta_sq_sum += beta_deg * beta_deg;
            alpha_sq_sum += alpha_deg * alpha_deg;
            beta_abs_hist.push_back(std::fabs(beta_deg));
            alpha_abs_hist.push_back(std::fabs(alpha_deg));
            age_sum += static_cast<double>(now_ms - last_capture_ms);
            ++tail_n;
        }
        const double cmd_vn = out.valid ? out.vx_mps : 0.0;
        const double cmd_ve = out.valid ? out.vy_mps : 0.0;
        const double cmd_vd = out.valid ? out.vz_mps : 0.0;
        const double cmd_yaw = out.valid ? out.yaw_rate_dps : 0.0;
        // 精确零阶保持离散，保证不同外环频率下执行机构等效时间常数一致。
        const double av = 1.0 - std::exp(-dt_s / 0.15);
        const double ay = 1.0 - std::exp(-dt_s / 0.12);
        self_vn += (cmd_vn - self_vn) * av;
        self_ve += (cmd_ve - self_ve) * av;
        self_vd += (cmd_vd - self_vd) * av;
        yaw_rate_dps += (cmd_yaw - yaw_rate_dps) * ay;
        yaw += yaw_rate_dps * kDegToRad * dt_s;
        self_n += self_vn * dt_s;
        self_e += self_ve * dt_s;
        self_d += self_vd * dt_s;
    }
    if (tail_n > 0) {
        m.tail_range_mae_m = range_sum / tail_n;
        m.tail_beta_mae_deg = beta_sum / tail_n;
        m.tail_alpha_mae_deg = alpha_sum / tail_n;
        m.beta_bias_deg = beta_signed_sum / tail_n;
        m.beta_std_deg = std::sqrt(std::max(
            0.0, beta_sq_sum / tail_n - m.beta_bias_deg * m.beta_bias_deg));
        const double alpha_bias_deg = alpha_signed_sum / tail_n;
        m.alpha_bias_deg = alpha_bias_deg;
        m.alpha_std_deg = std::sqrt(
            std::max(0.0, alpha_sq_sum / tail_n - alpha_bias_deg * alpha_bias_deg));
        const double range_bias_m = range_signed_sum / tail_n;
        m.range_bias_m = range_bias_m;
        m.range_std_m = std::sqrt(std::max(
            0.0, range_sq_sum / tail_n - range_bias_m * range_bias_m));
        auto p95 = [](std::vector<double>& v) {
            if (v.empty()) {
                return 0.0;
            }
            std::sort(v.begin(), v.end());
            return v[std::min(v.size() - 1,
                              static_cast<std::size_t>(0.95 * (v.size() - 1)))];
        };
        m.beta_p95_deg = p95(beta_abs_hist);
        (void)p95(alpha_abs_hist);
        m.mean_age_ms = age_sum / tail_n;
        m.yaw_sat_frac = yaw_sat_ticks / tail_n;
        m.yaw_rate_rms_dps = std::sqrt(yaw_rate_sq_sum / tail_n);
    }
    return m;
}

/// 导出闭环轨迹 CSV（供 tools/analysis/plot_pid_trace.py 生成 PID 调试图）。
void WriteFrequencyTraceCsv(const std::filesystem::path& path,
                            const std::vector<FrequencyTraceRow>& rows) {
    std::ofstream out(path, std::ios::trunc);
    if (!out) {
        throw std::runtime_error("无法写入仿真轨迹: " + path.string());
    }
    out << std::fixed << std::setprecision(6);
    out << "t_s,true_alpha_deg,true_beta_deg,true_fwd_m,range_error_m,"
           "ctrl_alpha_deg,ctrl_beta_deg,meas_distance_m,predicted_distance_m,"
           "distance_valid,distance_pid_valid,distance_pid_error,"
           "distance_pid_p,distance_pid_i,distance_pid_d,distance_pid_raw,"
           "distance_pid_output,range_feedforward_mps,vx_cmd_mps,"
           "vertical_p_term_mps,vertical_feedforward_mps,vz_cmd_mps,"
           "yaw_rate_cmd_dps,valid,coast,latency_compensated,"
           "observation_age_ms,lead_ms,raw_alpha_cam_deg,"
           "filtered_alpha_cam_deg,raw_distance_m,filtered_distance_m,"
           "capture_true_alpha_cam_deg,capture_true_distance_m\n";
    for (const auto& r : rows) {
        out << r.t_s << ',' << r.true_alpha_deg << ',' << r.true_beta_deg
            << ',' << r.true_fwd_m << ',' << r.range_error_m << ','
            << r.ctrl_alpha_deg << ',' << r.ctrl_beta_deg << ','
            << r.meas_distance_m << ',' << r.predicted_distance_m << ','
            << (r.distance_valid ? 1 : 0) << ','
            << (r.distance_pid_valid ? 1 : 0) << ','
            << r.distance_pid_error << ',' << r.distance_pid_p << ','
            << r.distance_pid_i << ',' << r.distance_pid_d << ','
            << r.distance_pid_raw << ',' << r.distance_pid_output << ','
            << r.range_feedforward_mps << ',' << r.vx_cmd_mps << ','
            << r.vertical_p_term_mps << ',' << r.vertical_feedforward_mps
            << ',' << r.vz_cmd_mps << ',' << r.yaw_rate_cmd_dps << ','
            << (r.valid ? 1 : 0) << ',' << (r.coast ? 1 : 0) << ','
            << (r.latency_compensated ? 1 : 0) << ','
            << r.observation_age_ms << ',' << r.lead_ms << ','
            << r.raw_alpha_cam_deg << ',' << r.filtered_alpha_cam_deg << ','
            << r.raw_distance_m << ',' << r.filtered_distance_m << ','
            << r.capture_true_alpha_cam_deg << ','
            << r.capture_true_distance_m << '\n';
    }
}

}  // namespace

TEST(TrackingInstabilitySimTest,
     YoloAndStereoInstabilityStayWithinLimitsAndRecover) {
    ScopedLogMute mute;
    const SimMetrics clean = RunTrackingSimulation(false, 0.0, 0.0);
    const SimMetrics noisy = RunTrackingSimulation(true, 0.0, 0.0);
    const SimMetrics pi_noisy = RunTrackingSimulation(true, 0.25, 0.05);

    std::cout << "[sim] clean: tail_range_mae=" << clean.tail_range_abs_mean_m
              << " tail_beta_mae=" << clean.tail_beta_abs_mean_deg
              << " tail_alpha_mae=" << clean.tail_alpha_abs_mean_deg
              << " max_horiz=" << clean.max_horiz_speed_mps
              << " max_vz=" << clean.max_abs_vz_mps << "\n";
    std::cout << "[sim] noisy: degraded=" << noisy.degraded_ticks
              << " brake=" << noisy.brake_ticks
              << " coast=" << noisy.coast_ticks
              << " nonfinite=" << noisy.nonfinite_ticks
              << " tail_range_mae=" << noisy.tail_range_abs_mean_m
              << " tail_beta_mae=" << noisy.tail_beta_abs_mean_deg
              << " tail_alpha_mae=" << noisy.tail_alpha_abs_mean_deg
              << " max_yaw_rate=" << noisy.max_yaw_rate_dps
              << " max_yaw_step=" << noisy.max_yaw_rate_step_dps
              << " max_vz=" << noisy.max_abs_vz_mps
              << " max_vz_step=" << noisy.max_vz_step_mps
              << "@" << noisy.max_vz_step_t_s << "s"
              << " max_horiz=" << noisy.max_horiz_speed_mps
              << " max_horiz_step=" << noisy.max_horiz_step_mps
              << "@" << noisy.max_horiz_step_t_s << "s\n";
    std::cout << "[sim] pi_noisy: tail_range_mae="
              << pi_noisy.tail_range_abs_mean_m
              << " tail_beta_mae=" << pi_noisy.tail_beta_abs_mean_deg
              << " tail_alpha_mae=" << pi_noisy.tail_alpha_abs_mean_deg
              << " max_yaw_rate=" << pi_noisy.max_yaw_rate_dps
              << " max_yaw_step=" << pi_noisy.max_yaw_rate_step_dps
              << " max_vz=" << pi_noisy.max_abs_vz_mps
              << " max_vz_step=" << pi_noisy.max_vz_step_mps
              << " max_horiz=" << pi_noisy.max_horiz_speed_mps
              << " max_horiz_step=" << pi_noisy.max_horiz_step_mps
              << " nonfinite=" << pi_noisy.nonfinite_ticks << "\n";

    // 故障确实被注入并触发各条安全路径。
    EXPECT_GT(noisy.coast_ticks, 0);
    EXPECT_GT(noisy.brake_ticks, 0);
    EXPECT_GT(noisy.degraded_ticks, 0)
        << "YOLO 推理挂起 0.35s 应触发视觉超龄降级";
    EXPECT_EQ(noisy.nonfinite_ticks, 0);

    // 所有硬限幅/变化率限幅在故障下仍成立（dt=0.1s）。
    constexpr double kTol = 1e-6;
    EXPECT_LE(noisy.max_yaw_rate_dps, 60.0 + kTol);
    // now_ms 按毫秒取整，30Hz 下相邻拍 dt 最大 34ms（33/34ms 交替）。
    constexpr double kDtMax = 0.034;
    EXPECT_LE(noisy.max_yaw_rate_step_dps, 180.0 * kDtMax + kTol);
    EXPECT_LE(noisy.max_abs_vz_mps, 2.0 + kTol);
    EXPECT_LE(noisy.max_vz_step_mps, 1.5 * kDtMax + kTol);
    EXPECT_LE(noisy.max_horiz_speed_mps, 10.0 + kTol);
    EXPECT_LE(noisy.max_horiz_step_mps, 3.0 * kDtMax + kTol);

    // 故障结束后 2s 内恢复稳定跟踪，不因积分/限幅器残留而失控。
    EXPECT_LT(noisy.tail_range_abs_mean_m, 0.5)
        << "故障结束后距离环应恢复稳态";
    // 当前生产航向/垂直还是纯 P（integral_gain=0），对持续机动目标留有
    // 稳态角误差是已知设计缺口（约 10°/2° 量级，见 docs/物理追踪思路.md）；
    // 这里只验证不稳定注入后仍回到正常纯 P 跟踪带内，不把整定缺口误判成回归。
    EXPECT_LT(noisy.tail_beta_abs_mean_deg, 15.0)
        << "故障结束后航向应回到纯 P 跟踪误差带，不得持续发散";
    EXPECT_LT(noisy.tail_alpha_abs_mean_deg, 5.0)
        << "故障结束后俯仰应回到纯 P 跟踪误差带，不得持续发散";
    // 试运行 PI 候选（heading 0.25 / vertical 0.05）：稳定性/限幅同样必须保持。
    EXPECT_EQ(pi_noisy.nonfinite_ticks, 0);
    EXPECT_LE(pi_noisy.max_yaw_rate_dps, 60.0 + kTol);
    EXPECT_LE(pi_noisy.max_abs_vz_mps, 2.0 + kTol);
    EXPECT_LT(pi_noisy.tail_range_abs_mean_m, 0.5);
}

TEST(TrackingInstabilitySimTest, FrequencySweep10To60HzKeepsStableBounds) {
    ScopedLogMute mute;
    for (double hz : {10.0, 20.0, 30.0, 40.0, 50.0, 60.0}) {
        const FrequencySimMetrics clean = RunFrequencySimulation(hz, false);
        const FrequencySimMetrics noisy = RunFrequencySimulation(hz, true);
        std::cout << "[simfreq] hz=" << hz
                  << " clean_range=" << clean.tail_range_mae_m
                  << " clean_beta=" << clean.tail_beta_mae_deg
                  << " clean_alpha=" << clean.tail_alpha_mae_deg
                  << " noisy_range=" << noisy.tail_range_mae_m
                  << " noisy_beta=" << noisy.tail_beta_mae_deg
                  << " noisy_alpha=" << noisy.tail_alpha_mae_deg
                  << " beta_std=" << noisy.beta_std_deg
                  << " alpha_std=" << noisy.alpha_std_deg
                  << " beta_p95=" << noisy.beta_p95_deg
                  << " sat=" << noisy.yaw_sat_frac
                  << " max_yaw=" << noisy.max_yaw_rate_dps
                  << " max_vz=" << noisy.max_abs_vz_mps
                  << " nonfinite=" << noisy.nonfinite_ticks << "\n";
        EXPECT_EQ(clean.nonfinite_ticks, 0);
        EXPECT_EQ(noisy.nonfinite_ticks, 0);
        EXPECT_LE(noisy.max_yaw_rate_dps, 60.0 + 1e-6);
        EXPECT_LE(noisy.max_abs_vz_mps, 2.0 + 1e-6);
        EXPECT_LT(noisy.tail_range_mae_m, 0.8) << "hz=" << hz;
        EXPECT_LT(noisy.tail_beta_mae_deg, 20.0) << "hz=" << hz;
        EXPECT_LT(noisy.tail_alpha_mae_deg, 6.0) << "hz=" << hz;
    }
}

TEST(TrackingInstabilitySimTest,
     TimestampPredictionReducesLatencyError10Hz) {
    ScopedLogMute mute;
    for (double latency_s : {0.08, 0.15}) {
        const FrequencySimMetrics base =
            RunFrequencySimulation(10.0, true, false, false, latency_s);
        const FrequencySimMetrics pred_only =
            RunFrequencySimulation(10.0, true, true, false, latency_s);
        const FrequencySimMetrics ff_only =
            RunFrequencySimulation(10.0, true, false, true, latency_s);
        const FrequencySimMetrics both =
            RunFrequencySimulation(10.0, true, true, true, latency_s);
        std::cout << "[simdelay] latency=" << latency_s
                  << " base_range=" << base.tail_range_mae_m
                  << " base_beta=" << base.tail_beta_mae_deg
                  << " base_alpha=" << base.tail_alpha_mae_deg
                  << " pred_only_range=" << pred_only.tail_range_mae_m
                  << " pred_only_beta=" << pred_only.tail_beta_mae_deg
                  << " pred_only_alpha=" << pred_only.tail_alpha_mae_deg
                  << " ff_only_range=" << ff_only.tail_range_mae_m
                  << " ff_only_beta=" << ff_only.tail_beta_mae_deg
                  << " ff_only_alpha=" << ff_only.tail_alpha_mae_deg
                  << " both_range=" << both.tail_range_mae_m
                  << " both_beta=" << both.tail_beta_mae_deg
                  << " both_alpha=" << both.tail_alpha_mae_deg
                  << " both_max_yaw=" << both.max_yaw_rate_dps
                  << " both_max_vz=" << both.max_abs_vz_mps
                  << " nonfinite=" << both.nonfinite_ticks << "\n";
        EXPECT_EQ(base.nonfinite_ticks, 0);
        EXPECT_EQ(pred_only.nonfinite_ticks, 0);
        EXPECT_EQ(ff_only.nonfinite_ticks, 0);
        EXPECT_EQ(both.nonfinite_ticks, 0);
        for (const FrequencySimMetrics* m :
             {&pred_only, &ff_only, &both}) {
            EXPECT_LE(m->max_yaw_rate_dps, 60.0 + 1e-6);
            EXPECT_LE(m->max_abs_vz_mps, 2.0 + 1e-6);
        }
        EXPECT_LT(both.tail_beta_mae_deg, base.tail_beta_mae_deg)
            << "80/150ms 延迟下前馈+预测应降低方位误差";
        EXPECT_LT(both.tail_alpha_mae_deg, base.tail_alpha_mae_deg)
            << "80/150ms 延迟下前馈+预测应降低俯仰误差";
        EXPECT_LT(both.tail_range_mae_m, base.tail_range_mae_m)
            << "80/150ms 延迟下前馈+预测应降低距离误差";
        EXPECT_LT(ff_only.tail_beta_mae_deg, base.tail_beta_mae_deg);
        EXPECT_LT(ff_only.tail_alpha_mae_deg, base.tail_alpha_mae_deg);
        EXPECT_LT(ff_only.tail_range_mae_m, base.tail_range_mae_m);
        // 预测+前馈优于仅前馈：80/150ms 下三路误差均应继续下降。
        EXPECT_LT(both.tail_beta_mae_deg, ff_only.tail_beta_mae_deg);
        EXPECT_LT(both.tail_alpha_mae_deg, ff_only.tail_alpha_mae_deg);
        EXPECT_LT(both.tail_range_mae_m, ff_only.tail_range_mae_m);
    }
}

TEST(TrackingInstabilitySimTest,
     FrequencySweepWithTimestampPredictionKeepsStableBounds) {
    ScopedLogMute mute;
    for (double hz : {10.0, 20.0, 30.0, 40.0, 50.0, 60.0}) {
        const FrequencySimMetrics base =
            RunFrequencySimulation(hz, true, false, false, 0.08);
        const FrequencySimMetrics pred_clean =
            RunFrequencySimulation(hz, false, true, true, 0.08, 0.8);
        const FrequencySimMetrics pred =
            RunFrequencySimulation(hz, true, true, true, 0.08, 0.8);
        std::cout << "[simpredfreq] hz=" << hz
                  << " base_range=" << base.tail_range_mae_m
                  << " base_beta=" << base.tail_beta_mae_deg
                  << " base_alpha=" << base.tail_alpha_mae_deg
                  << " clean_beta=" << pred_clean.tail_beta_mae_deg
                  << " clean_alpha=" << pred_clean.tail_alpha_mae_deg
                  << " clean_range=" << pred_clean.tail_range_mae_m
                  << " pred_range=" << pred.tail_range_mae_m
                  << " pred_beta=" << pred.tail_beta_mae_deg
                  << " pred_alpha=" << pred.tail_alpha_mae_deg
                  << " pred_beta_bias=" << pred.beta_bias_deg
                  << " pred_beta_std=" << pred.beta_std_deg
                  << " pred_alpha_bias=" << pred.alpha_bias_deg
                  << " pred_alpha_std=" << pred.alpha_std_deg
                  << " pred_range_bias=" << pred.range_bias_m
                  << " pred_range_std=" << pred.range_std_m
                  << " pred_mean_age_ms=" << pred.mean_age_ms
                  << " pred_sat=" << pred.yaw_sat_frac
                  << " pred_max_yaw=" << pred.max_yaw_rate_dps
                  << " pred_max_vz=" << pred.max_abs_vz_mps
                  << " nonfinite=" << pred.nonfinite_ticks << "\n";
        EXPECT_EQ(pred.nonfinite_ticks, 0);
        EXPECT_LE(pred.max_yaw_rate_dps, 60.0 + 1e-6);
        EXPECT_LE(pred.max_abs_vz_mps, 2.0 + 1e-6);
        EXPECT_LT(pred.tail_range_mae_m, 0.8) << "hz=" << hz;
        EXPECT_LT(pred.tail_beta_mae_deg, 20.0) << "hz=" << hz;
        EXPECT_LT(pred.tail_alpha_mae_deg, 6.0) << "hz=" << hz;
        EXPECT_LT(pred.tail_range_mae_m, base.tail_range_mae_m) << "hz=" << hz;
        EXPECT_LT(pred.tail_beta_mae_deg, base.tail_beta_mae_deg) << "hz=" << hz;
        EXPECT_LT(pred.tail_alpha_mae_deg, base.tail_alpha_mae_deg) << "hz=" << hz;
    }
}

TEST(TrackingInstabilitySimTest,
     Production30HzFilteredPathComparison) {
    ScopedLogMute mute;
    const FrequencySimMetrics old10 = RunFrequencySimulation(
        10.0, true, true, true, 0.08, 0.8, 0.1, false);
    const FrequencySimMetrics hz30_nofilter = RunFrequencySimulation(
        30.0, true, true, true, 0.08, 0.8, 1.0 / 30.0, false);
    const FrequencySimMetrics hz30_prod = RunFrequencySimulation(
        30.0, true, true, true, 0.08, 0.8, 1.0 / 30.0, true);
    const FrequencySimMetrics hz30_clean = RunFrequencySimulation(
        30.0, false, true, true, 0.08, 0.8, 1.0 / 30.0, true);
    const FrequencySimMetrics hz30_base = RunFrequencySimulation(
        30.0, true, false, false, 0.08, 0.8, 1.0 / 30.0, true);
    auto dump = [](const char* name, const FrequencySimMetrics& m) {
        std::cout << "[sim30] " << name
                  << " range=" << m.tail_range_mae_m
                  << " beta=" << m.tail_beta_mae_deg
                  << " alpha=" << m.tail_alpha_mae_deg
                  << " beta_bias=" << m.beta_bias_deg
                  << " beta_std=" << m.beta_std_deg
                  << " alpha_std=" << m.alpha_std_deg
                  << " range_std=" << m.range_std_m
                  << " sat=" << m.yaw_sat_frac
                  << " max_yaw=" << m.max_yaw_rate_dps
                  << " max_vz=" << m.max_abs_vz_mps
                  << " nonfinite=" << m.nonfinite_ticks << "\n";
    };
    dump("old10_nofilter", old10);
    dump("30hz_nofilter", hz30_nofilter);
    dump("30hz_base_nofeedforward", hz30_base);
    dump("30hz_prod", hz30_prod);
    dump("30hz_clean_prod", hz30_clean);
    EXPECT_EQ(hz30_prod.nonfinite_ticks, 0);
    EXPECT_LE(hz30_prod.max_yaw_rate_dps, 60.0 + 1e-6);
    EXPECT_LE(hz30_prod.max_abs_vz_mps, 2.0 + 1e-6);
    EXPECT_LT(hz30_prod.tail_range_mae_m, hz30_base.tail_range_mae_m);
    EXPECT_LT(hz30_prod.tail_beta_mae_deg, hz30_base.tail_beta_mae_deg);
    EXPECT_LT(hz30_prod.tail_alpha_mae_deg, hz30_base.tail_alpha_mae_deg);
    EXPECT_LT(hz30_prod.tail_range_mae_m, 0.2);
    EXPECT_LT(hz30_prod.tail_beta_mae_deg, 10.0);
    EXPECT_LT(hz30_prod.tail_alpha_mae_deg, 2.0);
    EXPECT_LT(hz30_clean.tail_beta_mae_deg, hz30_prod.tail_beta_mae_deg);
    EXPECT_LT(hz30_clean.tail_alpha_mae_deg, hz30_prod.tail_alpha_mae_deg);

    // 可选诊断导出：仅设置 DRONE_SIM_TRACE_DIR 时执行，不影响无环境变量时的回归。
    // 复用同一 RunFrequencySimulation，确保图上的轨迹与 [sim30] 指标同源。
    if (const char* trace_dir = std::getenv("DRONE_SIM_TRACE_DIR");
        trace_dir != nullptr && trace_dir[0] != '\0') {
        const std::filesystem::path dir(trace_dir);
        std::filesystem::create_directories(dir);
        std::vector<FrequencyTraceRow> noisy_trace;
        std::vector<FrequencyTraceRow> clean_trace;
        std::vector<FrequencyTraceRow> nofilter_trace;
        (void)RunFrequencySimulation(30.0, true, true, true, 0.08, 0.8,
                                     1.0 / 30.0, true,
                                     ProductionInputFilterConfig(), &noisy_trace);
        (void)RunFrequencySimulation(30.0, false, true, true, 0.08, 0.8,
                                     1.0 / 30.0, true,
                                     ProductionInputFilterConfig(), &clean_trace);
        (void)RunFrequencySimulation(30.0, true, true, true, 0.08, 0.8,
                                     1.0 / 30.0, false,
                                     ProductionInputFilterConfig(),
                                     &nofilter_trace);
        WriteFrequencyTraceCsv(dir / "30hz_noisy_filter.csv", noisy_trace);
        WriteFrequencyTraceCsv(dir / "30hz_clean_filter.csv", clean_trace);
        WriteFrequencyTraceCsv(dir / "30hz_noisy_nofilter.csv",
                               nofilter_trace);

        // 输入滤波强度扫描（30Hz 下 α 不换算）：验证“有噪声误差大”是滤波缺失
        // 还是更高控制带宽/相位滞后的折中。α=1.0 等效关闭 EMA 平滑（保留速率限幅）。
        std::ofstream sweep(dir / "filter_alpha_sweep.csv", std::ios::trunc);
        sweep << "alpha,noisy_range,noisy_beta,noisy_alpha,"
                 "clean_range,clean_beta,clean_alpha\n";
        sweep << std::fixed << std::setprecision(6);
        for (const double alpha :
             {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0}) {
            TrackingInputFilterConfig filter = ProductionInputFilterConfig();
            filter.bearing_alpha = alpha;
            filter.elevation_alpha = alpha;
            filter.distance_alpha = alpha;
            const FrequencySimMetrics noisy = RunFrequencySimulation(
                30.0, true, true, true, 0.08, 0.8, 1.0 / 30.0, true, filter);
            const FrequencySimMetrics clean = RunFrequencySimulation(
                30.0, false, true, true, 0.08, 0.8, 1.0 / 30.0, true, filter);
            sweep << alpha << ',' << noisy.tail_range_mae_m << ','
                  << noisy.tail_beta_mae_deg << ','
                  << noisy.tail_alpha_mae_deg << ','
                  << clean.tail_range_mae_m << ','
                  << clean.tail_beta_mae_deg << ','
                  << clean.tail_alpha_mae_deg << '\n';
        }
        // 预测/前馈消融：判断有噪声时变差来自观测噪声还是速度前馈噪声。
        std::ofstream ablation(dir / "feedforward_ablation.csv",
                               std::ios::trunc);
        ablation << "mode,range,beta,alpha,max_vz\n";
        ablation << std::fixed << std::setprecision(6);
        struct AblationCase {
            const char* name;
            bool prediction;
            bool feedforward;
        };
        for (const auto& c : std::array<AblationCase, 4>{
                 {{"none", false, false},
                  {"prediction_only", true, false},
                  {"feedforward_only", false, true},
                  {"both", true, true}}}) {
            const FrequencySimMetrics m = RunFrequencySimulation(
                30.0, true, c.prediction, c.feedforward, 0.08, 0.8,
                1.0 / 30.0, true);
            ablation << c.name << ',' << m.tail_range_mae_m << ','
                     << m.tail_beta_mae_deg << ',' << m.tail_alpha_mae_deg
                     << ',' << m.max_abs_vz_mps << '\n';
        }
        // 噪声分项消融：定位 30Hz 有噪声误差主要来自哪类注入。
        std::ofstream breakdown(dir / "noise_breakdown.csv", std::ios::trunc);
        breakdown << "mode,range,beta,alpha,max_vz,max_yaw\n";
        breakdown << std::fixed << std::setprecision(6);
        struct NoiseCase {
            const char* name;
            unsigned mask;
        };
        constexpr unsigned kAll =
            kNoisePixelJitter | kNoisePixelOutlier | kNoiseStereoDropout |
            kNoiseStereoSpike | kNoiseRangeJitter | kNoiseVelocity;
        for (const auto& c : std::array<NoiseCase, 11>{
                 {{"all_noise", kAll},
                  {"pixel_jitter_only", kNoisePixelJitter},
                  {"pixel_outlier_only", kNoisePixelOutlier},
                  {"stereo_dropout_only", kNoiseStereoDropout},
                  {"stereo_spike_only", kNoiseStereoSpike},
                  {"range_jitter_only", kNoiseRangeJitter},
                  {"velocity_noise_only", kNoiseVelocity},
                  {"without_velocity_noise", kAll & ~kNoiseVelocity},
                  {"without_pixel_noise",
                   kAll & ~(kNoisePixelJitter | kNoisePixelOutlier)},
                  {"without_range_noise",
                   kAll & ~(kNoiseStereoDropout | kNoiseStereoSpike |
                            kNoiseRangeJitter)},
                  {"no_noise", 0u}}}) {
            const FrequencySimMetrics m = RunFrequencySimulation(
                30.0, c.mask != 0u, true, true, 0.08, 0.8, 1.0 / 30.0, true,
                ProductionInputFilterConfig(), nullptr, c.mask);
            breakdown << c.name << ',' << m.tail_range_mae_m << ','
                      << m.tail_beta_mae_deg << ',' << m.tail_alpha_mae_deg
                      << ',' << m.max_abs_vz_mps << ','
                      << m.max_yaw_rate_dps << '\n';
        }
        std::ofstream by_hz(dir / "noise_by_hz.csv", std::ios::trunc);
        by_hz << "hz,noise,range,beta,alpha,invalid_ticks\n";
        by_hz << std::fixed << std::setprecision(6);
        for (const double hz : {10.0, 20.0, 30.0}) {
            struct Case {
                const char* name;
                unsigned mask;
            };
            for (const auto& c : std::array<Case, 4>{
                     {{"clean", 0u},
                      {"all_noise", kNoiseAll},
                      {"stereo_dropout_only", kNoiseStereoDropout},
                      {"without_range_noise",
                       kNoiseAll & ~(kNoiseStereoDropout | kNoiseStereoSpike |
                                     kNoiseRangeJitter)}}}) {
                const FrequencySimMetrics m = RunFrequencySimulation(
                    hz, c.mask != 0u, true, true, 0.08, 0.8, 1.0 / 30.0,
                    true, ProductionInputFilterConfig(), nullptr, c.mask);
                by_hz << hz << ',' << c.name << ',' << m.tail_range_mae_m
                      << ',' << m.tail_beta_mae_deg << ','
                      << m.tail_alpha_mae_deg << ','
                      << m.tail_distance_invalid_ticks << '\n';
            }
        }
    }
}

TEST(TrackingInstabilitySimTest, SensorNoiseEntersObservationBeforeFiltering) {
    ScopedLogMute mute;
    std::vector<FrequencyTraceRow> noisy;
    (void)RunFrequencySimulation(
        30.0, true, true, true, 0.08, 0.8, 1.0 / 30.0, true,
        ProductionInputFilterConfig(), &noisy);

    const FrequencyTraceRow* pixel_spike = nullptr;
    const FrequencyTraceRow* range_spike = nullptr;
    for (const auto& row : noisy) {
        if (std::fabs(row.t_s - 5.0) < 1e-6) {
            pixel_spike = &row;
        }
        if (std::fabs(row.t_s - 7.0) < 1e-6) {
            range_spike = &row;
        }
    }
    ASSERT_NE(pixel_spike, nullptr);
    ASSERT_NE(range_spike, nullptr);

    // t=5.0 像素野值：含噪观测相对采集真值的偏差 >1.5°，经输入低通后的偏差
    // 必须小于原始偏差；真值从未被修改，噪声只出现在观测通道。
    const double raw_alpha_err =
        std::fabs(pixel_spike->raw_alpha_cam_deg -
                  pixel_spike->capture_true_alpha_cam_deg);
    const double filt_alpha_err =
        std::fabs(pixel_spike->filtered_alpha_cam_deg -
                  pixel_spike->capture_true_alpha_cam_deg);
    EXPECT_GT(raw_alpha_err, 1.5);
    EXPECT_LT(filt_alpha_err, raw_alpha_err);

    // t=7.0 的 6m 远距野值只存在于 raw 观测；真实采集距离仍在 2m 附近。
    // PID 使用的 filtered/预测距离远小于原始 6m，误差应在 1m 内而不是 4m。
    EXPECT_NEAR(range_spike->raw_distance_m, 6.0, 1e-6);
    EXPECT_GT(range_spike->capture_true_distance_m, 1.8);
    EXPECT_LT(range_spike->capture_true_distance_m, 2.8);
    EXPECT_LT(std::fabs(range_spike->filtered_distance_m - 2.0), 1.0);
    EXPECT_LT(std::fabs(range_spike->distance_pid_error), 1.0);
}

}  // namespace drone::control
