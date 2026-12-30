// =============================================================================
// tracking_upstream_integration_test.cpp —— 真实 OC-SORT → TrackingControlLaw
// 上游集成闭环仿真
//
// 目标：补齐 tracking_instability_sim_test 的空白——后者直接往 ControlSnapshot
// 注入噪声，绕过了 OC-SORT/StereoRanger，无法验证“上游门控 + 控制端不再重复
// EMA”这条真实链路的抗野值效果。本测试在 30Hz 确定性运动学闭环中：
//   1) 以真实 drone::perception::OcSort（默认更新前门控配置）处理合成检测框：
//      160x160 目标框按目标运动投影到像素平面，每帧叠加 ±2px 抖动；在若干帧
//      注入 +55/-35px 误关联（每 17 帧一次，与既有不稳定注入仿真同口径）；
//   2) 按生产约定（锁定轨迹 id 固定、预测帧 is_predicted=true、实测帧更新
//      track_time_ms、Coast 只推进 observation_time_ms）从 OC-SORT 的
//      state_box / kf_velocity 构造真实 ControlSnapshot；
//   3) 调用真实 TrackingControlLaw（生产近似配置：30Hz、prediction 与
//      feedforward 启用、input_filter 已无 EMA 仅剩输入变化率限幅、距离固定
//      2m 以隔离像素结论），自机按控制输出做一阶响应 + 偏航积分；
//   4) 断言：误关联帧 OC-SORT 不更新原轨迹（track id 不变、state_box 无 40px
//      级跳变、按 Coast 等价于漏检）；控制 yaw_rate/vz 不出现野值尖峰、全程
//      满足 slew/硬限幅；清洁场景正常跟踪且误差有界。
//
// 说明：TargetEstimator 未纳入本测试（目标 NED 速度以已知解析真值直喂，作为
// 前馈/延迟预测的替身）；LockStateMachine 以“确认轨迹后固定锁定 id”简化代替。
// 像素链场景的距离通道固定 2m 以隔离像素结论；另附一段真实 StereoRangerCore
// 合成图像 → 距离通道的集成用例（单帧 6m 远距野值被时序门控挂起，不进入 PID）。
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "common/types.h"
#include "control/tracking_config.h"
#include "control/tracking_control_law.h"
#include "control/tracking_types.h"
#include "perception/ocsort.h"
#include "perception/ocsort_geometry.h"
#include "perception/stereo_ranger_core.h"

namespace drone::control {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

constexpr double kControlHz = 30.0;
constexpr double kDtS = 1.0 / kControlHz;
constexpr double kBoxSizePx = 160.0;
constexpr double kBoxHalfPx = 0.5 * kBoxSizePx;
/// 模拟一帧“采集→状态发布”延迟（33ms），使时间戳延迟预测真实参与闭环。
constexpr std::int64_t kLatencyMs = 33;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

/// 与当前 config/config.json 的 visual_tracking 段对齐（生产近似）：
/// 30Hz、prediction(gain=0.8)/feedforward 启用、input_filter 仅变化率限幅
/// （90/60°/s、12m/s，无 EMA）、heading/vertical 积分为 0、yaw 60dps/180dps²。
TrackingConfig ProductionLikeTrackingConfig() {
    TrackingConfig cfg;
    cfg.control.frequency_hz = kControlHz;
    cfg.control.visual_stale_ms = 200;
    cfg.control.distance_stale_ms = 500;
    cfg.control.attitude_stale_ms = 300;

    cfg.prediction.enabled = true;
    cfg.prediction.max_observation_age_ms = 200;
    cfg.prediction.attenuation_start_ms = 120;
    cfg.prediction.gain = 0.8;
    cfg.prediction.max_displacement_m = 0.75;
    cfg.prediction.min_stable_frames = 2;

    cfg.feedforward.enabled = true;
    cfg.feedforward.heading_gain = 1.0;
    cfg.feedforward.vertical_gain = 1.0;
    cfg.feedforward.range_gain = 1.0;

    cfg.input_filter.enabled = true;
    cfg.input_filter.bearing_max_rate_dps = 90.0;
    cfg.input_filter.elevation_max_rate_dps = 60.0;
    cfg.input_filter.distance_max_rate_mps = 12.0;

    cfg.camera.image_width = 1280;
    cfg.camera.image_height = 720;
    cfg.camera.fx_px = 1006.59;
    cfg.camera.fy_px = 1006.07;
    cfg.camera.cx_px = 674.76;
    cfg.camera.cy_px = 526.70;

    cfg.heading.mode = HeadingMode::kRate;
    cfg.heading.gain = 0.9;
    cfg.heading.integral_gain = 0.0;
    cfg.heading.integral_limit = 120.0;
    cfg.heading.integral_separation_deg = 3.0;
    cfg.heading.yaw_rate_limit_dps = 60.0;
    cfg.heading.yaw_slew_limit_dps2 = 180.0;

    cfg.vertical.vz_gain_mps_per_deg = 0.1;
    cfg.vertical.integral_gain = 0.0;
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
    cfg.Validate();
    return cfg;
}

/// 合成目标真实状态（局部 NED，相对自机初始位置；距离通道固定 2m 不介入，
/// 纵向 2.0m 小幅摆动，横向 ±0.35m、垂直 ±0.12m 平滑周期机动）。
struct TargetState {
    double n = 0.0;
    double e = 0.0;
    double d = 0.0;
    double vn = 0.0;
    double ve = 0.0;
    double vd = 0.0;
};

TargetState TargetAt(double t) {
    TargetState s;
    s.n = 2.0 + 0.10 * std::sin(0.5 * t);
    s.e = 0.35 * std::sin(0.65 * t);
    s.d = 0.12 * std::sin(0.9 * t);
    s.vn = 0.10 * 0.5 * std::cos(0.5 * t);
    s.ve = 0.35 * 0.65 * std::cos(0.65 * t);
    s.vd = 0.12 * 0.9 * std::cos(0.9 * t);
    return s;
}

/// 误关联注入节奏：每 17 帧一次（与 tracking_instability_sim_test 相同），
/// 帧号从 0 起，首个注入帧为 5（此时轨迹已连续命中 5 帧并完成锁定）。
bool IsOutlierFrame(int frame) { return (frame % 17) == 5; }

/// 单个误关联帧（OUTLIER）的诊断快照。
struct OutlierFrameSample {
    int frame = 0;
    double t_s = 0.0;
    double injected_dx_px = 0.0;
    double injected_dy_px = 0.0;
    /// 注入后的检测框中心与跟踪器 state_box 中心的像素距离（应远大于 40px）。
    double detection_state_dist_px = 0.0;
    /// 本帧 state_box 中心相对上一帧 state_box 中心的位移（门控生效时应为
    /// 正常预测步长，无 40px 级跳变）。
    double state_jump_px = 0.0;
    bool locked_predicted = false;
    int locked_time_since_update = 0;
    int locked_hits_before = 0;
    int locked_hits_after = 0;
    bool last_box_unchanged = false;
    bool track_id_preserved = false;
    bool gated_like_miss = false;
    double yaw_before_dps = 0.0;
    double yaw_after_dps = 0.0;
    double vz_before_mps = 0.0;
    double vz_after_mps = 0.0;
    bool coast_active = false;
};

struct IntegratedSimMetrics {
    int ticks = 0;
    int control_ticks = 0;
    int locked_track_id = 0;
    int track_id_switches = 0;
    int measured_frames = 0;
    int coast_frames = 0;
    int non_outlier_coast_frames = 0;
    int locked_lost_frames = 0;
    int outlier_frames = 0;
    int outlier_gate_rejected = 0;
    int outlier_track_id_preserved = 0;
    int degraded_ticks = 0;
    int brake_ticks = 0;
    int nonfinite_ticks = 0;
    double max_yaw_rate_dps = 0.0;
    double max_abs_vz_mps = 0.0;
    double max_abs_vx_mps = 0.0;
    double max_yaw_step_dps = 0.0;
    double max_vz_step_mps = 0.0;
    double max_state_box_jump_px = 0.0;
    double max_outlier_state_box_jump_px = 0.0;
    double min_outlier_detection_state_dist_px =
        std::numeric_limits<double>::infinity();
    double max_outlier_detection_state_dist_px = 0.0;
    double max_outlier_yaw_step_dps = 0.0;
    double max_outlier_vz_step_mps = 0.0;
    double max_outlier_abs_yaw_dps = 0.0;
    double max_outlier_abs_vz_mps = 0.0;
    double tail_beta_mae_deg = 0.0;
    double tail_alpha_mae_deg = 0.0;
    double tail_pixel_err_mean_px = 0.0;
    /// 实测帧上输入链 raw 与 filtered 的最大差：input_filter 已无 EMA 时应为 0
    /// （变化率限幅未触发，filtered 直接等于 raw）。
    double max_raw_filtered_alpha_diff_deg = 0.0;
    double max_raw_filtered_distance_diff_m = 0.0;
    std::vector<OutlierFrameSample> outliers;
};

const perception::TrackSnapshot* FindSnapshotById(
    const perception::OcSort& tracker, int id) {
    for (const perception::TrackSnapshot& snap : tracker.Snapshots()) {
        if (snap.id == id) {
            return &snap;
        }
    }
    return nullptr;
}

/// 30Hz 闭环仿真主循环。
/// inject_outlier=true 时在 IsOutlierFrame 帧把检测框中心 +55/-35px 偏移；
/// gate_disabled=true 时把 OC-SORT 门控上限放宽到极大（仅用于对照，证明本
/// 序列的注入在无门控时确实会造成 40px 级 state_box 跳变，即用例对门控敏感）。
IntegratedSimMetrics RunIntegratedSimulation(bool inject_outlier,
                                             bool gate_disabled,
                                             bool enable_prediction_feedforward =
                                                 true) {
    TrackingConfig cfg = ProductionLikeTrackingConfig();
    if (!enable_prediction_feedforward) {
        cfg.prediction.enabled = false;
        cfg.feedforward.enabled = false;
    }
    TrackingControlLaw law(cfg);

    perception::OcSortConfig oc_cfg;
    if (gate_disabled) {
        // 仅放宽中心新息马氏门控上限（默认 18.42），其余生产默认值不变。
        oc_cfg.gate_max_center_mahalanobis_sq = 1e12;
    }
    oc_cfg.Validate();
    perception::OcSort tracker(oc_cfg);

    IntegratedSimMetrics m;

    // 自机状态（局部 NED）与一阶执行机构响应。
    double self_n = 0.0;
    double self_e = 0.0;
    double self_d = 0.0;
    double self_vn = 0.0;
    double self_ve = 0.0;
    double self_vd = 0.0;
    double yaw_rad = 0.0;
    double yaw_rate_dps = 0.0;

    // OC-SORT 主目标锁定（简化版 LockStateMachine：第一条 mature 轨迹即锁定，
    // 与生产一致锁定 id 固定；锁定轨迹仅 Coast/超时才失锁，本仿真每 17 帧才有
    // 一次单帧误关联，不会超时）。
    int locked_id = 0;
    int consecutive_detected = 0;
    std::int64_t last_measured_ms = 0;
    bool has_prev_locked_box = false;
    double prev_state_cx = 0.0;
    double prev_state_cy = 0.0;
    double prev_last_cx = 0.9e9;
    double prev_last_cy = 0.9e9;
    double prev_last_w = 0.0;
    double prev_last_h = 0.0;
    int prev_hits = 0;
    int prev_locked_id = 0;

    bool has_prev_control = false;
    double prev_yaw_rate_dps = 0.0;
    double prev_vz_mps = 0.0;

    // 确定性 LCG（与 tracking_instability_sim_test 同款），清洁/注入场景同序列。
    std::uint32_t rng = 0x12345678u;
    auto uniform = [&rng]() {
        rng = rng * 1664525u + 1013904223u;
        return (static_cast<double>((rng >> 8u) & 0xFFFFu) / 32767.5) - 1.0;
    };

    constexpr int kTicks = 450;  // 15s
    constexpr double kTailStartS = 12.0;
    double tail_beta_sum = 0.0;
    double tail_alpha_sum = 0.0;
    double tail_px_sum = 0.0;
    int tail_count = 0;

    for (int k = 0; k < kTicks; ++k) {
        const double t = static_cast<double>(k) * kDtS;
        const std::int64_t now_ms =
            10000 + static_cast<std::int64_t>(std::llround(t * 1000.0));
        const TargetState tgt = TargetAt(t);

        // ---- 目标像素投影（相机水平、零 roll/pitch，自机按当前航向/位置） ----
        const double rn = tgt.n - self_n;
        const double re = tgt.e - self_e;
        const double rd = tgt.d - self_d;
        const double cy = std::cos(yaw_rad);
        const double sy = std::sin(yaw_rad);
        const double forward = rn * cy + re * sy;
        const double right = -rn * sy + re * cy;
        const double forward_safe = std::max(0.3, forward);
        const double true_u = cfg.camera.cx_px + cfg.camera.fx_px * right / forward_safe;
        const double true_v = cfg.camera.cy_px + cfg.camera.fy_px * rd / forward_safe;

        // ---- 检测框：±2px 抖动 + 周期性 +55/-35px 误关联 ----
        double u_meas = true_u + 2.0 * uniform();
        double v_meas = true_v + 2.0 * uniform();
        const bool outlier_frame = inject_outlier && IsOutlierFrame(k);
        double injected_dx = 0.0;
        double injected_dy = 0.0;
        if (outlier_frame) {
            injected_dx = 55.0;
            injected_dy = -35.0;
            u_meas += injected_dx;
            v_meas += injected_dy;
        }

        perception::OcSortDetection det;
        det.x1 = u_meas - kBoxHalfPx;
        det.y1 = v_meas - kBoxHalfPx;
        det.x2 = u_meas + kBoxHalfPx;
        det.y2 = v_meas + kBoxHalfPx;
        det.conf = 0.9;
        det.cls_id = 0;
        const std::vector<perception::TrackOutput> outputs =
            tracker.Update({det});
        ++m.ticks;

        // ---- 首次 mature（连续 3 帧命中且本帧实测）后锁定轨迹 id ----
        if (locked_id == 0) {
            for (const perception::TrackSnapshot& snap : tracker.Snapshots()) {
                if (snap.mature) {
                    locked_id = snap.id;
                    break;
                }
            }
        }
        const perception::TrackSnapshot* locked_snap =
            locked_id == 0 ? nullptr : FindSnapshotById(tracker, locked_id);

        // 记录锁定轨迹在误关联帧的 OC-SORT 行为证据（在控制更新前读取）。
        OutlierFrameSample outlier_sample;
        bool have_outlier_sample = false;
        if (outlier_frame && locked_snap != nullptr) {
            have_outlier_sample = true;
            outlier_sample.frame = k;
            outlier_sample.t_s = t;
            outlier_sample.injected_dx_px = injected_dx;
            outlier_sample.injected_dy_px = injected_dy;
            outlier_sample.detection_state_dist_px = std::hypot(
                u_meas - locked_snap->state_box.center_x(),
                v_meas - locked_snap->state_box.center_y());
            outlier_sample.state_jump_px =
                has_prev_locked_box
                    ? std::hypot(locked_snap->state_box.center_x() - prev_state_cx,
                                 locked_snap->state_box.center_y() - prev_state_cy)
                    : 0.0;
            outlier_sample.locked_predicted = locked_snap->predicted;
            outlier_sample.locked_time_since_update =
                locked_snap->time_since_update;
            outlier_sample.locked_hits_before = prev_hits;
            outlier_sample.locked_hits_after = locked_snap->hits;
            outlier_sample.last_box_unchanged =
                has_prev_locked_box &&
                std::fabs(locked_snap->last_box.x1 - (prev_last_cx - 0.5 * prev_last_w)) < 1e-9 &&
                std::fabs(locked_snap->last_box.y1 - (prev_last_cy - 0.5 * prev_last_h)) < 1e-9 &&
                std::fabs(locked_snap->last_box.width() - prev_last_w) < 1e-9 &&
                std::fabs(locked_snap->last_box.height() - prev_last_h) < 1e-9;
            outlier_sample.track_id_preserved = locked_snap->id == locked_id;
            outlier_sample.gated_like_miss =
                locked_snap->predicted && locked_snap->time_since_update == 1 &&
                locked_snap->hits == prev_hits &&
                outlier_sample.last_box_unchanged;
            // outputs 不应包含锁定轨迹（本帧无实测更新，CollectOutputs 不输出）。
            for (const perception::TrackOutput& out : outputs) {
                if (out.id == locked_id) {
                    outlier_sample.gated_like_miss = false;
                }
            }
            m.outlier_frames++;
            if (outlier_sample.gated_like_miss) {
                ++m.outlier_gate_rejected;
            }
            if (outlier_sample.track_id_preserved) {
                ++m.outlier_track_id_preserved;
            }
            m.max_outlier_state_box_jump_px =
                std::max(m.max_outlier_state_box_jump_px,
                         outlier_sample.state_jump_px);
            m.min_outlier_detection_state_dist_px =
                std::min(m.min_outlier_detection_state_dist_px,
                         outlier_sample.detection_state_dist_px);
            m.max_outlier_detection_state_dist_px =
                std::max(m.max_outlier_detection_state_dist_px,
                         outlier_sample.detection_state_dist_px);
        }

        // 锁定轨迹丢失计数（正常/误关联场景均不应触发；误关联仅单帧 Coast）。
        if (locked_id != 0) {
            if (locked_snap == nullptr) {
                ++m.locked_lost_frames;
            } else {
                if (locked_snap->id != prev_locked_id && prev_locked_id != 0) {
                    ++m.track_id_switches;
                }
                const double jump =
                    has_prev_locked_box
                        ? std::hypot(
                              locked_snap->state_box.center_x() - prev_state_cx,
                              locked_snap->state_box.center_y() - prev_state_cy)
                        : 0.0;
                if (!outlier_frame) {
                    m.max_state_box_jump_px =
                        std::max(m.max_state_box_jump_px, jump);
                }
                if (locked_snap->time_since_update > 0) {
                    ++m.coast_frames;
                    if (!outlier_frame) {
                        ++m.non_outlier_coast_frames;
                    }
                } else {
                    ++m.measured_frames;
                }
            }
        }

        // ---- 构造真实 ControlSnapshot（仅锁定后送入控制律） ----
        if (locked_id != 0 && locked_snap != nullptr) {
            const bool measured = locked_snap->time_since_update == 0;
            if (measured) {
                ++consecutive_detected;
                last_measured_ms = now_ms;
            } else {
                consecutive_detected = 0;
            }

            ControlSnapshot snap;
            snap.attitude_present = true;
            snap.attitude_time_ms = now_ms;
            snap.roll_rad = 0.0;
            snap.pitch_rad = 0.0;
            snap.yaw_rad = yaw_rad;
            snap.attitude_rates_valid = true;
            snap.roll_rate_radps = 0.0;
            snap.pitch_rate_radps = 0.0;
            snap.yaw_rate_radps = yaw_rate_dps * kDegToRad;

            snap.track.tracked = true;
            snap.track.is_predicted = !measured;
            snap.track.center_x = locked_snap->state_box.center_x();
            snap.track.center_y = locked_snap->state_box.center_y();
            snap.track.velocity_x_px_per_frame = locked_snap->kf_velocity[0];
            snap.track.velocity_y_px_per_frame = locked_snap->kf_velocity[1];
            snap.track.consecutive_detected_frames = consecutive_detected;
            // 生产 P1-01：Coast 期间 track_time_ms 保持最后实测时刻，不伪造
            // 实测新鲜度；observation_time_ms 随每帧推理（含误关联帧）推进。
            snap.track_time_ms = measured ? now_ms : last_measured_ms;
            snap.observation_time_ms = now_ms;
            snap.capture_time_ms = now_ms - kLatencyMs;
            snap.e2e_latency_ms = static_cast<double>(kLatencyMs);

            // 距离通道固定 2m（与 d_exp 一致，vx≈0），避免双目噪声干扰像素结论。
            snap.distance_valid = true;
            snap.target_distance_m = 2.0;
            snap.distance_time_ms = now_ms;

            snap.velocity_x_mps = self_vn;
            snap.velocity_y_mps = self_ve;
            snap.velocity_z_mps = self_vd;
            // TargetEstimator 未接入：以解析真值作为前馈/预测的目标 NED 速度替身。
            snap.target_velocity_valid_n = true;
            snap.target_velocity_valid_e = true;
            snap.target_velocity_valid_d = true;
            snap.target_velocity_n_mps = tgt.vn;
            snap.target_velocity_e_mps = tgt.ve;
            snap.target_velocity_d_mps = tgt.vd;

            const ControlOutput out = law.Update(snap, now_ms);
            ++m.control_ticks;
            if (measured) {
                m.max_raw_filtered_alpha_diff_deg = std::max(
                    m.max_raw_filtered_alpha_diff_deg,
                    std::fabs(out.raw_alpha_cam_deg -
                              out.filtered_alpha_cam_deg));
                m.max_raw_filtered_distance_diff_m = std::max(
                    m.max_raw_filtered_distance_diff_m,
                    std::fabs(out.raw_distance_m - out.filtered_distance_m));
            }
            if (out.mode == ControlMode::kDegradedHold) {
                ++m.degraded_ticks;
            }
            if (out.mode == ControlMode::kBrakeHover) {
                ++m.brake_ticks;
            }
            const bool finite = std::isfinite(out.vx_mps) &&
                                std::isfinite(out.vy_mps) &&
                                std::isfinite(out.vz_mps) &&
                                std::isfinite(out.yaw_rate_dps);
            if (!finite) {
                ++m.nonfinite_ticks;
            } else {
                m.max_yaw_rate_dps =
                    std::max(m.max_yaw_rate_dps, std::fabs(out.yaw_rate_dps));
                m.max_abs_vz_mps =
                    std::max(m.max_abs_vz_mps, std::fabs(out.vz_mps));
                m.max_abs_vx_mps =
                    std::max(m.max_abs_vx_mps,
                             std::hypot(out.vx_mps, out.vy_mps));
                if (has_prev_control) {
                    const double yaw_step =
                        std::fabs(out.yaw_rate_dps - prev_yaw_rate_dps);
                    const double vz_step = std::fabs(out.vz_mps - prev_vz_mps);
                    m.max_yaw_step_dps = std::max(m.max_yaw_step_dps, yaw_step);
                    m.max_vz_step_mps = std::max(m.max_vz_step_mps, vz_step);
                }
                if (have_outlier_sample) {
                    outlier_sample.yaw_before_dps = prev_yaw_rate_dps;
                    outlier_sample.yaw_after_dps = out.yaw_rate_dps;
                    outlier_sample.vz_before_mps = prev_vz_mps;
                    outlier_sample.vz_after_mps = out.vz_mps;
                    outlier_sample.coast_active = out.coast_active;
                    if (has_prev_control) {
                        m.max_outlier_yaw_step_dps = std::max(
                            m.max_outlier_yaw_step_dps,
                            std::fabs(out.yaw_rate_dps - prev_yaw_rate_dps));
                        m.max_outlier_vz_step_mps = std::max(
                            m.max_outlier_vz_step_mps,
                            std::fabs(out.vz_mps - prev_vz_mps));
                    }
                    m.max_outlier_abs_yaw_dps = std::max(
                        m.max_outlier_abs_yaw_dps, std::fabs(out.yaw_rate_dps));
                    m.max_outlier_abs_vz_mps = std::max(
                        m.max_outlier_abs_vz_mps, std::fabs(out.vz_mps));
                    m.outliers.push_back(outlier_sample);
                }
                prev_yaw_rate_dps = out.yaw_rate_dps;
                prev_vz_mps = out.vz_mps;
                has_prev_control = true;
            }

            // 记录尾段跟踪误差（最后 3s，所有瞬态均已收敛）。
            if (t >= kTailStartS) {
                const double tail_rn = tgt.n - self_n;
                const double tail_re = tgt.e - self_e;
                const double tail_rd = tgt.d - self_d;
                tail_beta_sum += std::fabs(out.beta_rel_deg);
                tail_alpha_sum += std::fabs(out.alpha_deg);
                // 真实几何：目标相对当前机头的前向/右向/下向，投影回像素误差。
                const double cy2 = std::cos(yaw_rad);
                const double sy2 = std::sin(yaw_rad);
                const double fwd2 =
                    std::max(0.3, tail_rn * cy2 + tail_re * sy2);
                const double right2 = -tail_rn * sy2 + tail_re * cy2;
                const double px_true_u =
                    cfg.camera.cx_px + cfg.camera.fx_px * right2 / fwd2;
                const double px_true_v =
                    cfg.camera.cy_px + cfg.camera.fy_px * tail_rd / fwd2;
                tail_px_sum += std::hypot(snap.track.center_x - px_true_u,
                                          snap.track.center_y - px_true_v);
                ++tail_count;
            }

            // ---- 一阶执行机构模型（与既有仿真同款精确 ZOH 离散） ----
            const double cmd_vn = out.valid ? out.vx_mps : 0.0;
            const double cmd_ve = out.valid ? out.vy_mps : 0.0;
            const double cmd_vd = out.valid ? out.vz_mps : 0.0;
            const double cmd_yaw_rate = out.valid ? out.yaw_rate_dps : 0.0;
            const double alpha_v = 1.0 - std::exp(-kDtS / 0.15);
            const double alpha_yaw = 1.0 - std::exp(-kDtS / 0.12);
            self_vn += (cmd_vn - self_vn) * alpha_v;
            self_ve += (cmd_ve - self_ve) * alpha_v;
            self_vd += (cmd_vd - self_vd) * alpha_v;
            yaw_rate_dps += (cmd_yaw_rate - yaw_rate_dps) * alpha_yaw;
            yaw_rad += yaw_rate_dps * kDegToRad * kDtS;
            self_n += self_vn * kDtS;
            self_e += self_ve * kDtS;
            self_d += self_vd * kDtS;
        }

        // ---- 更新锁定轨迹的上一帧状态缓存 ----
        if (locked_snap != nullptr) {
            prev_state_cx = locked_snap->state_box.center_x();
            prev_state_cy = locked_snap->state_box.center_y();
            has_prev_locked_box = true;
            prev_last_cx = locked_snap->last_box.center_x();
            prev_last_cy = locked_snap->last_box.center_y();
            prev_last_w = locked_snap->last_box.width();
            prev_last_h = locked_snap->last_box.height();
            prev_hits = locked_snap->hits;
            prev_locked_id = locked_snap->id;
        }
    }

    m.locked_track_id = locked_id;
    if (tail_count > 0) {
        m.tail_beta_mae_deg = tail_beta_sum / tail_count;
        m.tail_alpha_mae_deg = tail_alpha_sum / tail_count;
        m.tail_pixel_err_mean_px = tail_px_sum / tail_count;
    }
    return m;
}

void DumpMetrics(const char* tag, const IntegratedSimMetrics& m) {
    std::cout << "[upstream] " << tag
              << " ticks=" << m.ticks
              << " control_ticks=" << m.control_ticks
              << " locked_id=" << m.locked_track_id
              << " measured=" << m.measured_frames
              << " coast=" << m.coast_frames
              << " outliers=" << m.outlier_frames
              << " gated=" << m.outlier_gate_rejected
              << " id_kept=" << m.outlier_track_id_preserved
              << " non_outlier_coast=" << m.non_outlier_coast_frames
              << " lost=" << m.locked_lost_frames
              << " switches=" << m.track_id_switches
              << " degraded=" << m.degraded_ticks
              << " brake=" << m.brake_ticks
              << " nonfinite=" << m.nonfinite_ticks << "\n";
    std::cout << "[upstream] " << tag
              << " max_yaw=" << m.max_yaw_rate_dps
              << " max_vz=" << m.max_abs_vz_mps
              << " max_vx=" << m.max_abs_vx_mps
              << " max_yaw_step=" << m.max_yaw_step_dps
              << " max_vz_step=" << m.max_vz_step_mps
              << " max_state_jump=" << m.max_state_box_jump_px
              << " max_outlier_state_jump=" << m.max_outlier_state_box_jump_px;
    if (m.outlier_frames > 0) {
        std::cout << " outlier_det_state_dist=["
                  << m.min_outlier_detection_state_dist_px << ","
                  << m.max_outlier_detection_state_dist_px << "]"
                  << " outlier_yaw_step=" << m.max_outlier_yaw_step_dps
                  << " outlier_vz_step=" << m.max_outlier_vz_step_mps
                  << " outlier_max_yaw=" << m.max_outlier_abs_yaw_dps
                  << " outlier_max_vz=" << m.max_outlier_abs_vz_mps;
    }
    std::cout << " tail_beta_mae=" << m.tail_beta_mae_deg
              << " tail_alpha_mae=" << m.tail_alpha_mae_deg
              << " tail_px_err=" << m.tail_pixel_err_mean_px
              << " raw_filtered_alpha_diff="
              << m.max_raw_filtered_alpha_diff_deg
              << " raw_filtered_dist_diff="
              << m.max_raw_filtered_distance_diff_m << "\n";
    const std::size_t show =
        std::min<std::size_t>(m.outliers.size(), 3u);
    for (std::size_t i = 0; i < show; ++i) {
        const OutlierFrameSample& s = m.outliers[i];
        std::cout << "[upstream] " << tag << " OUTLIER frame=" << s.frame
                  << " t=" << s.t_s
                  << " pred=" << s.locked_predicted
                  << " tsu=" << s.locked_time_since_update
                  << " hits=" << s.locked_hits_before << "->"
                  << s.locked_hits_after
                  << " last_box_same=" << s.last_box_unchanged
                  << " id_kept=" << s.track_id_preserved
                  << " gated=" << s.gated_like_miss
                  << " det_state_dist=" << s.detection_state_dist_px
                  << " state_jump=" << s.state_jump_px
                  << " yaw=" << s.yaw_before_dps << "->"
                  << s.yaw_after_dps
                  << " vz=" << s.vz_before_mps << "->"
                  << s.vz_after_mps
                  << " coast=" << s.coast_active << "\n";
    }
}

/// OC-SORT 更新前门控证据（清洁/像素隔离/生产近似三类误关联场景共用）。
void ExpectOcSortGateEvidence(const IntegratedSimMetrics& m,
                              const char* tag) {
    SCOPED_TRACE(tag);
    constexpr int kExpectedOutliers = 27;  // 帧 5,22,...,431（15s@30Hz，450 帧）
    EXPECT_EQ(m.outlier_frames, kExpectedOutliers);
    EXPECT_EQ(m.outlier_gate_rejected, m.outlier_frames);
    EXPECT_EQ(m.outlier_track_id_preserved, m.outlier_frames);
    EXPECT_EQ(m.locked_track_id, 1);
    EXPECT_EQ(m.track_id_switches, 0);
    EXPECT_EQ(m.locked_lost_frames, 0);
    EXPECT_EQ(m.non_outlier_coast_frames, 0);
    EXPECT_EQ(m.coast_frames, kExpectedOutliers);
    EXPECT_GE(m.min_outlier_detection_state_dist_px, 40.0)
        << "注入的 55/-35px 误关联应远离 state_box 中心（~65px）";
    EXPECT_LT(m.max_outlier_state_box_jump_px, 12.0)
        << "门控生效时 state_box 只按预测速度前进，不应出现 40px 级跳变";
    EXPECT_LT(m.max_state_box_jump_px, 12.0);
    for (const OutlierFrameSample& s : m.outliers) {
        EXPECT_TRUE(s.locked_predicted) << "frame=" << s.frame;
        EXPECT_EQ(s.locked_time_since_update, 1) << "frame=" << s.frame;
        EXPECT_EQ(s.locked_hits_before, s.locked_hits_after)
            << "frame=" << s.frame;
        EXPECT_TRUE(s.last_box_unchanged) << "frame=" << s.frame;
        EXPECT_TRUE(s.track_id_preserved) << "frame=" << s.frame;
        EXPECT_TRUE(s.gated_like_miss) << "frame=" << s.frame;
        EXPECT_TRUE(s.coast_active) << "frame=" << s.frame;
    }
}

// ---------------------------------------------------------------------------
// 清洁场景：±2px 抖动、无野值注入 → 真实 OC-SORT→控制链正常跟踪、误差有界
// ---------------------------------------------------------------------------
TEST(TrackingUpstreamIntegrationTest, CleanSceneTracksWithBoundedError) {
    ScopedLogMute mute;
    const IntegratedSimMetrics clean = RunIntegratedSimulation(false, false);
    DumpMetrics("clean", clean);

    EXPECT_EQ(clean.ticks, 450);
    EXPECT_EQ(clean.locked_track_id, 1);
    EXPECT_EQ(clean.track_id_switches, 0);
    EXPECT_EQ(clean.locked_lost_frames, 0);
    EXPECT_EQ(clean.non_outlier_coast_frames, 0);
    EXPECT_EQ(clean.outlier_frames, 0);
    EXPECT_EQ(clean.degraded_ticks, 0);
    EXPECT_EQ(clean.brake_ticks, 0);
    EXPECT_EQ(clean.nonfinite_ticks, 0);
    EXPECT_GT(clean.measured_frames, 400);
    EXPECT_LE(clean.max_yaw_rate_dps, 60.0 + 1e-6);
    EXPECT_LE(clean.max_abs_vz_mps, 2.0 + 1e-6);
    // 输入滤波已无 EMA：控制输出仅受 slew 限幅约束（180dps²/@30Hz≈6dps，
    // 1.5m/s²/@30Hz≈0.05m/s；now_ms 33/34ms 取整使单拍上界约 6.12dps/0.051m/s）。
    EXPECT_LE(clean.max_yaw_step_dps, 6.2);
    EXPECT_LE(clean.max_vz_step_mps, 0.055);
    // 输入链已无 EMA：变化率限幅未触发时 filtered 必须逐帧等于 raw（若重新引入
    // 低通，含 ±2px 抖动的 raw 与 filtered 必然出现明显差值）。
    EXPECT_LT(clean.max_raw_filtered_alpha_diff_deg, 1e-9);
    EXPECT_LT(clean.max_raw_filtered_distance_diff_m, 1e-9);
    EXPECT_LT(clean.tail_beta_mae_deg, 2.5);
    EXPECT_LT(clean.tail_alpha_mae_deg, 1.0);
    EXPECT_LT(clean.tail_pixel_err_mean_px, 10.0);
}

// ---------------------------------------------------------------------------
// 主用例（像素链路隔离）：关闭 prediction/feedforward，仅保留 OC-SORT 卡尔曼
// → 控制端输入变化率限幅（无 EMA）→ TrackingControlLaw。误关联帧在 OC-SORT
// 更新前被拒后，控制输出不应出现任何野值导致的尖峰。
// ---------------------------------------------------------------------------
TEST(TrackingUpstreamIntegrationTest,
     PixelOutlierIsGatedBeforeControlWithoutSpike) {
    ScopedLogMute mute;
    const IntegratedSimMetrics clean =
        RunIntegratedSimulation(false, false, false);
    const IntegratedSimMetrics outlier =
        RunIntegratedSimulation(true, false, false);
    // 对照：仅放宽 OC-SORT 门控上限（其余生产默认不变），同一检测序列应发生
    // 真实的 40px 级 state_box 跳变，证明本用例注入有效、断言对门控敏感。
    const IntegratedSimMetrics gate_off =
        RunIntegratedSimulation(true, true, false);
    DumpMetrics("pixel_only_clean", clean);
    DumpMetrics("pixel_only_outlier", outlier);
    DumpMetrics("gate_off", gate_off);

    // ---- OC-SORT 层：误关联帧等价于该轨迹漏检（Coast），不进入 KF 更新 ----
    ExpectOcSortGateEvidence(outlier, "pixel_only_outlier");

    // ---- 对照：门控放宽后同一序列确实导致 ~40px 级 state_box 跳变 ----
    EXPECT_GT(gate_off.max_outlier_state_box_jump_px, 25.0)
        << "放宽门控时 +55/-35px 误关联应直接拉动 state_box（证明注入有效）";

    // ---- 控制层：像素链无野值穿透 → 误关联帧 yaw/vz 步长远低于 slew 上限 ----
    EXPECT_EQ(outlier.degraded_ticks, 0);
    EXPECT_EQ(outlier.brake_ticks, 0);
    EXPECT_EQ(outlier.nonfinite_ticks, 0);
    EXPECT_LE(outlier.max_yaw_rate_dps, 60.0 + 1e-6);
    EXPECT_LE(outlier.max_abs_vz_mps, 2.0 + 1e-6);
    EXPECT_LT(outlier.max_outlier_yaw_step_dps, 0.5)
        << "误关联帧 yaw_rate 步长应远低于 slew 限幅（~6dps）";
    EXPECT_LT(outlier.max_outlier_vz_step_mps, 0.03)
        << "误关联帧 vz 步长应远低于加速度限幅（~0.05m/s）";
    EXPECT_LT(outlier.max_yaw_step_dps, 0.6);
    EXPECT_LT(outlier.max_vz_step_mps, 0.04);
    EXPECT_LE(outlier.max_outlier_abs_yaw_dps,
              clean.max_yaw_rate_dps + 1.0);
    EXPECT_LE(outlier.max_outlier_abs_vz_mps,
              clean.max_abs_vz_mps + 0.05);
    EXPECT_LT(outlier.max_raw_filtered_alpha_diff_deg, 1e-9);
    EXPECT_LT(outlier.max_raw_filtered_distance_diff_m, 1e-9);

    // ---- 闭环跟踪质量：误关联场景尾段误差仍与清洁场景同量级且有界 ----
    EXPECT_LT(outlier.tail_beta_mae_deg, 5.0);
    EXPECT_LT(outlier.tail_alpha_mae_deg, 1.5);
    EXPECT_LT(outlier.tail_pixel_err_mean_px, 10.0);
    EXPECT_NEAR(outlier.tail_beta_mae_deg, clean.tail_beta_mae_deg, 0.5);
    EXPECT_NEAR(outlier.tail_alpha_mae_deg, clean.tail_alpha_mae_deg, 0.2);
}

// ---------------------------------------------------------------------------
// 生产近似配置（prediction + feedforward 启用）下的集成回归：
//   - OC-SORT 门控与跟踪稳定性的断言同上；
//   - 输出硬限幅/yaw slew/vz slew 全程成立，峰值与清洁场景同量级，尾段误差有界；
//   - 说明：Coast（is_predicted=true）期间控制律按既有设计关闭前馈与时间戳预测，
//     误关联帧触发 1 帧 Coast + 2 帧重捕获稳定窗口，因此 OUTLIER 帧 yaw/vz 会朝
//     P-only 目标变化，步长恰好被 slew 限幅钳住（6.12dps / 0.051m/s @30Hz），
//     并非野值穿透 state_box（后者仅 ~3.5px；放宽门控时为 ~51px）。该 Coast 前馈
//     门控是本次改动前既有语义，本测试仅锁定其有界性，未修改生产逻辑。
// ---------------------------------------------------------------------------
TEST(TrackingUpstreamIntegrationTest,
     ProductionConfigKeepsOutlierOutputBoundedBySlewAndTracking) {
    ScopedLogMute mute;
    const IntegratedSimMetrics clean = RunIntegratedSimulation(false, false);
    const IntegratedSimMetrics outlier = RunIntegratedSimulation(true, false);
    const IntegratedSimMetrics gate_off = RunIntegratedSimulation(true, true);
    DumpMetrics("prod_clean", clean);
    DumpMetrics("prod_outlier", outlier);
    DumpMetrics("prod_gate_off", gate_off);

    ExpectOcSortGateEvidence(outlier, "prod_outlier");
    EXPECT_GT(gate_off.max_outlier_state_box_jump_px, 25.0);

    EXPECT_EQ(outlier.degraded_ticks, 0);
    EXPECT_EQ(outlier.brake_ticks, 0);
    EXPECT_EQ(outlier.nonfinite_ticks, 0);
    EXPECT_LE(outlier.max_yaw_rate_dps, 60.0 + 1e-6);
    EXPECT_LE(outlier.max_abs_vz_mps, 2.0 + 1e-6);
    // 速率变化率/加速度限幅（180dps² 与 1.5m/s² @30Hz，now_ms 33/34ms 取整）。
    EXPECT_LE(outlier.max_yaw_step_dps, 6.2);
    EXPECT_LE(outlier.max_vz_step_mps, 0.055);
    EXPECT_LE(outlier.max_outlier_yaw_step_dps, 6.2);
    EXPECT_LE(outlier.max_outlier_vz_step_mps, 0.055);
    // 误关联场景的峰值输出与清洁场景同量级（不因野值放大）。
    EXPECT_LE(outlier.max_yaw_rate_dps, clean.max_yaw_rate_dps + 1.0);
    EXPECT_LE(outlier.max_abs_vz_mps, clean.max_abs_vz_mps + 0.08);
    EXPECT_LE(outlier.max_outlier_abs_yaw_dps,
              clean.max_yaw_rate_dps + 1.0);
    EXPECT_LE(outlier.max_outlier_abs_vz_mps,
              clean.max_abs_vz_mps + 0.08);
    EXPECT_LT(outlier.max_raw_filtered_alpha_diff_deg, 1e-9);
    EXPECT_LT(outlier.max_raw_filtered_distance_diff_m, 1e-9);

    // 闭环跟踪质量：尾段误差有界且与清洁场景同量级。
    EXPECT_LT(outlier.tail_beta_mae_deg, 2.5);
    EXPECT_LT(outlier.tail_alpha_mae_deg, 1.0);
    EXPECT_LT(outlier.tail_pixel_err_mean_px, 10.0);
    EXPECT_NEAR(outlier.tail_beta_mae_deg, clean.tail_beta_mae_deg, 0.75);
    EXPECT_NEAR(outlier.tail_alpha_mae_deg, clean.tail_alpha_mae_deg, 0.3);
}

// ---------------------------------------------------------------------------
// 双目段辅助：合成校正灰度图（复制自 tests/perception/stereo_ranger_core_test
// 的合成纹理/视差场方法，本文件局部复用，不改动既有测试文件）。
// ---------------------------------------------------------------------------
namespace stereo_synth {

constexpr int kSynthW = 1280;
constexpr int kSynthH = 240;

std::uint8_t TextureAt(int x, int y) {
    const int v =
        (x * 7 + y * 13 + (x / 3) * 5 + (y / 5) * 11 + (x * y) % 17) % 251;
    return static_cast<std::uint8_t>(v);
}

std::vector<std::uint8_t> MakeRefImage() {
    std::vector<std::uint8_t> img(static_cast<std::size_t>(kSynthW) * kSynthH);
    for (int y = 0; y < kSynthH; ++y) {
        for (int x = 0; x < kSynthW; ++x) {
            img[static_cast<std::size_t>(y) * kSynthW + x] = TextureAt(x, y);
        }
    }
    return img;
}

/// aux(x,y) = ref(x + d, y)：常数视差场（整数像素平移），距离 = fxb / d。
std::vector<std::uint8_t> MakeAuxImage(int disparity_px) {
    const std::vector<std::uint8_t> ref = MakeRefImage();
    std::vector<std::uint8_t> aux(static_cast<std::size_t>(kSynthW) * kSynthH);
    for (int y = 0; y < kSynthH; ++y) {
        for (int x = 0; x < kSynthW; ++x) {
            const int sx = std::min(kSynthW - 1, x + disparity_px);
            aux[static_cast<std::size_t>(y) * kSynthW + x] =
                ref[static_cast<std::size_t>(y) * kSynthW + sx];
        }
    }
    return aux;
}

/// 单位校正矩阵（无畸变、R=I、主点居中）→ rect↔source 恒等映射。
perception::StereoRectifyMatrices IdentityMatrices(double fx,
                                                    double baseline) {
    perception::StereoRectifyMatrices m;
    m.view_width = kSynthW;
    m.view_height = kSynthH;
    const double cx = 0.5 * (kSynthW - 1);
    const double cy = 0.5 * (kSynthH - 1);
    m.k_ref[0] = fx;
    m.k_ref[4] = fx;
    m.k_ref[2] = cx;
    m.k_ref[5] = cy;
    m.k_ref[8] = 1.0;
    m.k_aux[0] = fx;
    m.k_aux[4] = fx;
    m.k_aux[2] = cx;
    m.k_aux[5] = cy;
    m.k_aux[8] = 1.0;
    m.r_ref[0] = m.r_ref[4] = m.r_ref[8] = 1.0;
    m.r_aux[0] = m.r_aux[4] = m.r_aux[8] = 1.0;
    m.p_ref[0] = fx;
    m.p_ref[5] = fx;
    m.p_ref[2] = cx;
    m.p_ref[6] = cy;
    m.p_ref[10] = 1.0;
    m.p_aux[0] = fx;
    m.p_aux[5] = fx;
    m.p_aux[2] = cx;
    m.p_aux[6] = cy;
    m.p_aux[10] = 1.0;
    m.p_aux[3] = -fx * baseline;
    m.baseline_m = baseline;
    m.fx_rect_px = fx;
    m.fxb_m_px = fx * baseline;
    return m;
}

perception::GrayImageView View(const std::vector<std::uint8_t>& img) {
    return perception::GrayImageView{img.data(), kSynthW, kSynthH, kSynthW};
}

/// 60×30 目标框（中心 (640,120)=画面中心），带 track_id=7。
common::DetectionResult MakeTrackedBox(double x0, double y0, double x1,
                                       double y1, std::uint32_t track_id) {
    common::DetectionResult box;
    box.class_id = 0;
    box.confidence = 0.9f;
    box.track_id = track_id;
    box.bbox_x = static_cast<float>(x0);
    box.bbox_y = static_cast<float>(y0);
    box.bbox_w = static_cast<float>(x1 - x0);
    box.bbox_h = static_cast<float>(y1 - y0);
    return box;
}

/// 框内 8×5=40 个注入关键点（落在 60×30 框向内腐蚀 5px 后的 50×20 区域内，
/// 多于 min_points=30）；跳过 Shi-Tomasi，聚焦 Census 匹配 + 时序野值门控。
std::vector<std::pair<float, float>> BoxKeypoints() {
    std::vector<std::pair<float, float>> keypoints;
    for (int gy = 0; gy < 5; ++gy) {
        for (int gx = 0; gx < 8; ++gx) {
            keypoints.emplace_back(617.0f + gx * 6.5f, 111.0f + gy * 4.5f);
        }
    }
    return keypoints;
}

}  // namespace stereo_synth

// ---------------------------------------------------------------------------
// 双目段：真实 StereoRangerCore 合成图像 → TrackingControlLaw 距离通道
//   - fx=1200 / baseline=0.05（fxb=60px·m）：视差 30px→2.0m、10px→6.0m，均为
//     整数平移（沿用既有 stereo_ranger_core_test 的合成纹理方法），60×30 目标框；
//   - 2m 稳定 7 帧（前 2 帧新轨确认期不发布）后单帧切到 6m 视差：StereoRangerCore
//     时序野值门控应保持 2m 输出并标记 temporal_outlier_held，不把 6m 传给
//     TrackingControlLaw 距离通道；下一帧恢复 2m 后解除挂起；
//   - 断言控制 vx 不因该远距野值出现尖峰（PID 误差≈0），输出有限且幅值/步长有界。
// 说明：60×30 框在 2m 处对应物理投影约 0.1m，恰在默认尺寸-距离几何门下限，故本
// 用例关闭 size_geometry_gate_enabled 聚焦时序门控（该几何门由 stereo_ranger_core_test
// 单独覆盖）；持续 3 帧真实跳变确认、track_id 换轨清窗、0.5m 近距野值等同样由既有
// stereo_ranger_core_test 覆盖，这里只验证“被挂起的远距野值不进入控制距离通道”。
// ---------------------------------------------------------------------------
TEST(TrackingUpstreamIntegrationTest,
     StereoRangerCoreHeldRangeOutlierDoesNotSpikeDistanceChannel) {
    ScopedLogMute mute;
    using namespace stereo_synth;
    perception::StereoRangerConfig scfg;
    scfg.warmup_frames = 0;
    scfg.smooth_alpha = 0.4;
    scfg.median_window = 5;
    scfg.size_geometry_gate_enabled = false;  // 见上方说明
    scfg.collect_detailed_latency = false;
    scfg.Validate();
    const perception::StereoRectifyMatrices matrices =
        IdentityMatrices(1200.0, 0.05);
    perception::StereoRangerCore core(scfg, matrices);
    core.SetKeypointsOverride(BoxKeypoints());
    const std::vector<std::uint8_t> ref = MakeRefImage();
    const std::vector<std::uint8_t> aux_2m = MakeAuxImage(30);  // 60/30 = 2.0m
    const std::vector<std::uint8_t> aux_6m = MakeAuxImage(10);  // 60/10 = 6.0m
    const common::DetectionResult box = MakeTrackedBox(610, 105, 670, 135, 7);

    // 只让距离通道响应双目测距：像素中心固定在主点（视线角/垂直通道为 0），
    // d_exp=2m 与稳定测距一致；目标速度有效位=false（TargetEstimator 未接入，
    // 预测/前馈不激活）。
    TrackingConfig cfg = ProductionLikeTrackingConfig();
    TrackingControlLaw law(cfg);
    std::int64_t now_ms = 20000;

    auto step = [&](const std::vector<std::uint8_t>& aux,
                    perception::StereoRangeResult* result_out,
                    ControlOutput* out) {
        const std::vector<perception::StereoRangeResult> res =
            core.Process(View(ref), View(aux), {box});
        *result_out = res.at(0);
        ControlSnapshot snap;
        snap.attitude_present = true;
        snap.attitude_time_ms = now_ms;
        snap.yaw_rad = 0.0;
        snap.attitude_rates_valid = true;
        snap.track.tracked = true;
        snap.track.is_predicted = false;
        snap.track.center_x = cfg.camera.cx_px;
        snap.track.center_y = cfg.camera.cy_px;
        snap.track.consecutive_detected_frames = 10;
        snap.track_time_ms = now_ms;
        snap.observation_time_ms = now_ms;
        snap.capture_time_ms = now_ms - kLatencyMs;
        snap.e2e_latency_ms = static_cast<double>(kLatencyMs);
        snap.distance_valid = result_out->available;
        snap.target_distance_m =
            result_out->available ? result_out->z_m : 0.0;
        snap.distance_time_ms = now_ms;
        *out = law.Update(snap, now_ms);
        now_ms += 34;  // ~30Hz
    };

    // 7 帧 2m：新轨前 2 帧确认期，第 3 帧起可用，至第 7 帧中值窗填满。
    perception::StereoRangeResult last_res;
    ControlOutput last_out;
    for (int i = 0; i < 7; ++i) {
        perception::StereoRangeResult res;
        ControlOutput out;
        step(aux_2m, &res, &out);
        if (i < 2) {
            EXPECT_FALSE(res.available);
            EXPECT_EQ(res.reject_reason,
                      perception::StereoRejectReason::kTemporalUnconfirmed);
        } else {
            ASSERT_TRUE(res.available)
                << "frame=" << i << " reject="
                << static_cast<int>(res.reject_reason)
                << " keypoints=" << res.keypoints_in_roi
                << " valid=" << res.valid_points_in_roi
                << " cluster=" << res.cluster_points;
            EXPECT_NEAR(res.z_m, 2.0, 0.08);
            EXPECT_FALSE(res.temporal_outlier_held);
        }
        last_res = res;
        last_out = out;
    }
    ASSERT_TRUE(last_res.available);
    const double z_before = last_res.z_m;
    const double vx_before = last_out.vx_mps;

    // 单帧 6m 远距野值：StereoRangerCore 时序门控应挂起并保持 2m，不外泄 6m。
    perception::StereoRangeResult spike_res;
    ControlOutput spike_out;
    step(aux_6m, &spike_res, &spike_out);
    ASSERT_TRUE(spike_res.available);
    EXPECT_TRUE(spike_res.temporal_outlier_held)
        << "单帧 6m 远距野值应被 StereoRangerCore 时序门控挂起";
    EXPECT_NEAR(spike_res.raw_z_m, 6.0, 0.3);
    EXPECT_NEAR(spike_res.z_m, z_before, 0.08);
    EXPECT_LT(std::fabs(spike_res.z_m - 2.0), 0.1);
    std::cout << "[upstream] stereo_outlier held="
              << spike_res.temporal_outlier_held
              << " raw_z=" << spike_res.raw_z_m << " z=" << spike_res.z_m
              << " vx_before=" << vx_before
              << " vx_after=" << spike_out.vx_mps
              << " vz_after=" << spike_out.vz_mps << "\n";
    const bool spike_finite = std::isfinite(spike_out.vx_mps) &&
                              std::isfinite(spike_out.vy_mps) &&
                              std::isfinite(spike_out.vz_mps) &&
                              std::isfinite(spike_out.yaw_rate_dps);
    EXPECT_TRUE(spike_finite);
    EXPECT_EQ(spike_out.mode, ControlMode::kVelocityHeading);
    EXPECT_LT(std::fabs(spike_out.vx_mps), 0.05)
        << "被挂起的 6m 野值不应进入距离 PID 引起前向速度尖峰";
    EXPECT_LT(std::fabs(spike_out.vx_mps - vx_before), 0.02);
    EXPECT_LT(std::fabs(spike_out.vz_mps), 0.05);
    EXPECT_LE(std::fabs(spike_out.yaw_rate_dps), 1.0);

    // 下一帧恢复 2m：解除挂起、输出回到 2m，控制继续保持无尖峰。
    perception::StereoRangeResult recovered_res;
    ControlOutput recovered_out;
    step(aux_2m, &recovered_res, &recovered_out);
    ASSERT_TRUE(recovered_res.available);
    EXPECT_FALSE(recovered_res.temporal_outlier_held);
    EXPECT_NEAR(recovered_res.z_m, 2.0, 0.08);
    EXPECT_LT(std::fabs(recovered_out.vx_mps), 0.05);
    EXPECT_LT(std::fabs(recovered_out.vx_mps - spike_out.vx_mps), 0.02);
}

}  // namespace
}  // namespace drone::control
