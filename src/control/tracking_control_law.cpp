// =============================================================================
// tracking_control_law.cpp —— 视觉跟踪主控律实现
//
// 对应规格：docs/物理追踪思路.md
//   §4.1/§4.2 水平航向控制：像素偏移 → 视线方向 → **NED 相对方位角** →
//             PI → slew → 角速度限幅，位置式输出 yaw_deg / 速率式输出
//             yaw_rate_dps（按配置）
//   §5.1/§5.2 垂直控制：像素 → 视线方向 → 真实俯仰角 α → PI → 垂直速度
//             （原"小误差姿态微调/大误差垂直速度"双支路已合并：姿态微调会把
//             输出切成姿态消息，丢弃同周期距离通道前向速度导致逼近停滞，详见
//             tracking_types.h ControlMode 注释）
//   §6.2/§6.3 距离通道：Δd = d − d_exp → PID → 前向速度（限幅）；
//             无效/超龄 → 按配置降级动作（hold / slow_approach / exit，
//             exit 需持续无距离达 no_distance_exit_grace_ms 门限）
//   §6.4      Coast（is_predicted）清距离积分；判丢（!tracked）零速刹车
//   §7.1      超龄数据只触发降级：姿态过期 → 禁止控制；视觉过期 → 降级保持
//   §8        所有输出统一限幅；首条指令经变化率限幅（S6）
//   §2.3      输出端随机体航向把机体系速度旋转为局部 NED
//
// 2026-12-04 两个角度通道的修正（数据/几何驱动的评审结论）：
//   ① 航向通道的误差角从"相机系像素角 β_cam"改为"NED 相对方位角"：相机固连
//      机体，横滚会把高度方向偏差混进图像横向偏移（目标真方位 0、仰角 10°、
//      横滚 20° 时 β_cam≈−3.45°，纯 P 会给出 −3.1 dps 的错误偏航，闭环停在
//      真方位 +3.67°、4 m 处 0.26 m）。与 2026-12-04 早先的 α 去俯仰耦合
//      是同一套旋转、同理的两半。
//   ② 两个通道由纯 P 改为 P+I（PidController）：速率型输出要求"非零角速率
//      ⇒ 非零角度"，纯 P 跟匀速目标必然留稳态偏差（10 dps 留 11.1°；
//      下降 1 m/s 留 10°，而下缘只剩 +10.56°）。积分累积到足以单独提供
//      该速率/速度时误差归零。
//
// 日志纪律：仅状态切换点（刹车进出、降级切换）打印；热路径零日志、零分配。
// =============================================================================

#include "control/tracking_control_law.h"

#include <algorithm>
#include <cmath>

#include <spdlog/spdlog.h>

#include "control/frame_transform.h"
#include "control/staleness_checker.h"

namespace drone::control {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kMaxDtS = 0.5;  // 单步 dt 上限（秒）：异常节拍保护

/// 角度回绕到 [-180, 180)（位置式绝对航向合成用）
double WrapDeg180(double deg) {
    double d = std::fmod(deg + 180.0, 360.0);
    if (d < 0.0) {
        d += 360.0;
    }
    return d - 180.0;
}

/// 控制模式可读名（仅状态切换日志使用）
const char* ModeName(ControlMode mode) {
    switch (mode) {
        case ControlMode::kVelocityHeading: return "速度航向";
        case ControlMode::kBrakeHover:      return "零速刹车";
        case ControlMode::kDegradedHold:    return "降级保持";
    }
    return "未知";
}

/// 由距离配置构造 PID 参数（§6.2）；2026-12-03 P1-07 写入非对称限幅，
/// 使后退段（-retreat_velocity_limit_mps）与接近段独立触发 anti-windup。
PidParams BuildDistancePidParams(const TrackingConfig& cfg) {
    PidParams p;
    p.kp = cfg.distance.kp;
    p.ki = cfg.distance.ki;
    p.kd = cfg.distance.kd;
    p.integral_limit = cfg.distance.integral_limit;
    p.derivative_filter_coef = cfg.distance.derivative_filter_coef;
    p.output_limit = std::max(cfg.distance.approach_velocity_limit_mps,
                              cfg.distance.retreat_velocity_limit_mps);
    p.min_output_limit = -cfg.distance.retreat_velocity_limit_mps;
    p.max_output_limit = cfg.distance.approach_velocity_limit_mps;
    p.integral_separation_error = cfg.distance.integral_separation_m;
    return p;
}

/// 角度通道 PI 参数（§4.2/§5）。integral_gain=0 时 ki=0，PidController 退化为
/// 纯比例（输出先钳位再做 slew，与旧实现的增益/限幅逐值等价）。
/// 输出限幅取各自的速度/角速度上限：让条件积分在撞限幅时真正生效。
/// 注意变化率限幅在 PID 之后，PID 看不到 slew 饱和——slew 把 30dps 走完只需
/// 0.5s，卷绕有界，由 integral_limit 兜底。
PidParams BuildHeadingPidParams(const TrackingConfig& cfg) {
    PidParams p;
    p.kp = cfg.heading.gain;
    p.ki = cfg.heading.integral_gain;
    p.integral_limit = cfg.heading.integral_limit;
    p.output_limit = cfg.heading.yaw_rate_limit_dps;
    p.integral_separation_error = cfg.heading.integral_separation_deg;
    return p;
}

PidParams BuildVerticalPidParams(const TrackingConfig& cfg) {
    PidParams p;
    p.kp = cfg.vertical.vz_gain_mps_per_deg;
    p.ki = cfg.vertical.integral_gain;
    p.integral_limit = cfg.vertical.integral_limit;
    p.output_limit = cfg.vertical.vz_limit_mps;
    p.integral_separation_error = cfg.vertical.integral_separation_deg;
    return p;
}

}  // namespace

TrackingControlLaw::TrackingControlLaw(const TrackingConfig& cfg,
                                       VisualProfile profile)
    : cfg_(cfg),
      profile_(profile),
      pixel_to_beta_(cfg.camera.fx_px, cfg.camera.cx_px),
      pixel_to_alpha_(cfg.camera.fy_px, cfg.camera.cy_px),
      distance_pid_(BuildDistancePidParams(cfg)),
      yaw_pid_(BuildHeadingPidParams(cfg)),
      vz_pid_(BuildVerticalPidParams(cfg)),
      yaw_deg_limiter_(cfg.heading.yaw_slew_limit_dps2),
      yaw_rate_limiter_(cfg.heading.yaw_slew_limit_dps2),
      vx_limiter_(cfg.accel_limit.ax_mps2),
      vz_limiter_(cfg.accel_limit.az_mps2),
      bearing_input_limiter_(cfg.input_filter.bearing_max_rate_dps),
      elevation_input_limiter_(cfg.input_filter.elevation_max_rate_dps),
      distance_input_limiter_(cfg.input_filter.distance_max_rate_mps) {}

ControlOutput TrackingControlLaw::Update(const ControlSnapshot& snapshot,
                                         std::int64_t now_ms) {
    // ---- 节拍推算（§7.1 固定周期；异常节拍用配置频率兜底） ----
    // 时钟回拨或 now_ms 未前进（同值）时不信任差值，回退配置频率：
    // 单拍误差由限幅器与超龄判定兜底，不引入额外状态。
    double dt_s = 1.0 / cfg_.control.frequency_hz;
    if (last_now_ms_ > 0 && now_ms > last_now_ms_) {
        dt_s = std::min(static_cast<double>(now_ms - last_now_ms_) / 1000.0, kMaxDtS);
    }
    last_now_ms_ = now_ms;

    ControlOutput out;
    out.mode = ControlMode::kVelocityHeading;  // 正常路径默认模式，分支可覆盖

    auto ResetInternalControllers = [&]() {
        distance_pid_.Reset();
        yaw_pid_.Reset();
        vz_pid_.Reset();
        yaw_deg_limiter_.Reset();
        yaw_rate_limiter_.Reset();
        vx_limiter_.Reset();
        vz_limiter_.Reset();
        ResetInputFilters();
    };

    // 状态切换日志辅助：仅模式变化时打印（刹车进出、降级切换等）
    auto FinishAndLog = [&](const char* reason) {
        if (out.mode != last_mode_) {
            // 2026-12-03 P1-07：进入降级保持时同步复位 PID 与速率限幅器，
            // 防止姿态/视觉恢复瞬间沿用旧积分/旧限幅状态猛冲。
            if (out.mode == ControlMode::kDegradedHold) {
                ResetInternalControllers();
            }
            spdlog::info("[ControlLaw] 状态切换: {} -> {} ({})",
                         ModeName(last_mode_), ModeName(out.mode), reason);
            last_mode_ = out.mode;
        }
        return out;
    };

    // ---- ① 超龄判定（§7.1 / §9.2） ----
    // 姿态过期或缺失：禁止空间转换和控制，立即退出正常控制（§9.2）
    if (!snapshot.attitude_present ||
        StalenessChecker::IsStale(snapshot.attitude_time_ms, now_ms,
                                  cfg_.control.attitude_stale_ms)) {
        out.mode = ControlMode::kDegradedHold;
        out.degraded_reason = DegradedReason::kAttitudeStale;
        return FinishAndLog("姿态过期/缺失，禁止控制");
    }
    // 视觉追踪结果超龄：不得继续生成正常指令（§7.1）
    // Coast 期间上游保持 track_time_ms=last_seen_ms（P1-01 不伪造实测新鲜度），
    // 同时以 observation_time_ms 表达视觉推理链路存活时间：
    // - 合法 Coast：要求链路存活（observation_time_ms <= visual_stale_ms）且
    //   纯预测持续时长不超过兜底上限（max(visual_stale_ms, 800ms)）；
    // - YOLO 卡死：observation_time_ms 立即超龄并进入 kDegradedHold；
    // - 未提供 observation_time_ms（如旧单测）：沿用原 track_time_ms <= visual_stale_ms。
    const bool has_coast_liveness =
        snapshot.track.tracked && snapshot.track.is_predicted &&
        snapshot.observation_time_ms > 0;
    const std::int64_t coast_max_ms =
        std::max<std::int64_t>(cfg_.control.visual_stale_ms,
                               kVisualCoastMaxFloorMs);
    const bool vision_stale =
        has_coast_liveness
            ? (StalenessChecker::IsStale(snapshot.observation_time_ms, now_ms,
                                         cfg_.control.visual_stale_ms) ||
               StalenessChecker::IsStale(snapshot.track_time_ms, now_ms,
                                         coast_max_ms))
            : StalenessChecker::IsStale(snapshot.track_time_ms, now_ms,
                                        cfg_.control.visual_stale_ms);
    if (vision_stale) {
        out.mode = ControlMode::kDegradedHold;
        out.degraded_reason = DegradedReason::kVisionStale;
        return FinishAndLog("视觉追踪结果超龄");
    }

    // ---- ② 判丢 → 零速刹车（§6.4：tracked == false 执行 kBrakeHover） ----
    if (!snapshot.track.tracked) {
        no_distance_active_ = false;  // 刹车期间不计 kExit 无距离时长
        if (last_mode_ != ControlMode::kBrakeHover) {
            // 进入刹车：清积分与限幅器历史，恢复跟踪后指令从零渐变（S6 首条限幅）
            ResetInternalControllers();
        }
        out.mode = ControlMode::kBrakeHover;  // 速度分量保持默认全零
        out.valid = true;
        return FinishAndLog("判丢，零速刹车");
    }

    // ---- ③ Coast：is_predicted == true → 清积分防饱和（§6.4） ----
    if (snapshot.track.is_predicted) {
        distance_pid_.ResetIntegral();
        // 角度通道的积分**保留**：Coast 只是坐标来源换成预测，角速度估计仍然
        // 有效；清掉会让恢复实测瞬间丢失稳态角速率、重新引入偏差。
        // 距离积分清空是因为预测距离不可信（§6.4）。
        out.coast_active = true;
        // 输入滤波：Coast 使用追踪器预测框，不把预测值灌入实测滤波器；
        // 恢复实测首帧重新初始化，避免旧滤波状态在长 Coast 后残留。
        los_filter_initialized_ = false;
        distance_filter_initialized_ = false;
        filtered_distance_m_ = 0.0;
        distance_input_limiter_.Reset(0.0);
        target_velocity_h_filter_initialized_ = false;
        target_velocity_d_filter_initialized_ = false;
        feedforward_filter_initialized_ = false;
        filtered_heading_ff_dps_ = 0.0;
        filtered_vertical_ff_mps_ = 0.0;
        filtered_range_ff_mps_ = 0.0;
    }

    // ---- ④ 像素坐标 → 视线角（§4.1 水平 / §5.1 垂直） ----
    // 视觉链路延迟预测外推（2026-12-04）：用追踪器卡尔曼速度将像素中心前推
    // prediction_lead_frames 帧补偿推理+传输滞后；钳位到画面内防异常速度飞出视野。
    double track_cx = snapshot.track.center_x;
    double track_cy = snapshot.track.center_y;
    const bool vel_finite =
        std::isfinite(snapshot.track.velocity_x_px_per_frame) &&
        std::isfinite(snapshot.track.velocity_y_px_per_frame);
    if (cfg_.control.prediction_lead_frames > 0.0 && vel_finite) {
        track_cx = Clamp(
            track_cx + snapshot.track.velocity_x_px_per_frame *
                           cfg_.control.prediction_lead_frames,
            0.0, static_cast<double>(cfg_.camera.image_width));
        track_cy = Clamp(
            track_cy + snapshot.track.velocity_y_px_per_frame *
                           cfg_.control.prediction_lead_frames,
            0.0, static_cast<double>(cfg_.camera.image_height));
    }
    // 2026-12-29 控制端 LOS 输入滤波（30Hz 外环）：
    //   像素中心 → 相机系角度（度）→ 一阶低通 → 输入变化率限幅，
    // 再进入姿态旋转、延迟预测与 PID。只在非预测实测帧更新；Coast 直接
    // 使用追踪器预测框（已在 ③ 复位滤波状态），恢复实测首帧重新初始化。
    double beta_rad = pixel_to_beta_.Convert(track_cx);
    double alpha_cam_rad = pixel_to_alpha_.Convert(track_cy);
    if (cfg_.input_filter.enabled && !snapshot.track.is_predicted) {
        const auto& if_cfg = cfg_.input_filter;
        const double raw_beta_deg = beta_rad * kRadToDeg;
        const double raw_alpha_deg = alpha_cam_rad * kRadToDeg;
        if (!los_filter_initialized_) {
            filtered_beta_cam_deg_ = raw_beta_deg;
            filtered_alpha_cam_deg_ = raw_alpha_deg;
            bearing_input_limiter_.Reset(filtered_beta_cam_deg_);
            elevation_input_limiter_.Reset(filtered_alpha_cam_deg_);
            los_filter_initialized_ = true;
        } else {
            filtered_beta_cam_deg_ =
                if_cfg.bearing_alpha * raw_beta_deg +
                (1.0 - if_cfg.bearing_alpha) * filtered_beta_cam_deg_;
            filtered_alpha_cam_deg_ =
                if_cfg.elevation_alpha * raw_alpha_deg +
                (1.0 - if_cfg.elevation_alpha) * filtered_alpha_cam_deg_;
            if (if_cfg.bearing_max_rate_dps > 0.0) {
                filtered_beta_cam_deg_ = bearing_input_limiter_.Limit(
                    filtered_beta_cam_deg_, dt_s);
            }
            if (if_cfg.elevation_max_rate_dps > 0.0) {
                filtered_alpha_cam_deg_ = elevation_input_limiter_.Limit(
                    filtered_alpha_cam_deg_, dt_s);
            }
        }
        beta_rad = filtered_beta_cam_deg_ * kDegToRad;
        alpha_cam_rad = filtered_alpha_cam_deg_ * kDegToRad;
    }
    // 内参式：偏移自主点（标定 cx/cy）量起，右正/下正；PixelToAngle 内部
    // 完成 (pixel − c)/f + atan。这里得到的是**相机系**角度 β_cam/α_cam，
    // 仅用于构造视线方向；两个通道的误差角一律取旋到 NED 之后的角度。
    // 视线方向**去姿态耦合**（2026-12-04 数据驱动修复，详见 §7.2）：
    // 相机固连机体，像素角里混入了机体姿态。把视线按 (右/下/前) → 机体 FRD
    // → 局部 NED 旋转后取真实角度。
    // SITL 实测证据：减速时 pitch 回正使 α 由 −0.8° 跳到 +6.9°，vz 给出 +0.69 m/s，
    // 1.2 s 把 1 m 悬停压到 0.29 m，触发整定包线安全回收——纯 P(α_cam) 无法区分
    // "目标真在下方"与"机体抬头导致目标落在画面下方"。
    // 相机系(右/下/前) → 机体 FRD(前/右/下)：(bx,by,bz) = (cam_z, cam_x, cam_y)，
    // 取单位前向 cam_z=1，故机体向量为 (1, tanβ, tanα_cam)；
    // R = Rz(yaw)·Ry(pitch)·Rx(roll)（与 perception::VisualCameraToLocalNed 同一约定）。
    const double tan_beta = std::tan(beta_rad);
    const double tan_alpha = std::tan(alpha_cam_rad);
    const double cr = std::cos(snapshot.roll_rad);
    const double sr = std::sin(snapshot.roll_rad);
    const double cp = std::cos(snapshot.pitch_rad);
    const double sp = std::sin(snapshot.pitch_rad);
    const double cyw = std::cos(snapshot.yaw_rad);
    const double syw = std::sin(snapshot.yaw_rad);
    double ned_n = cyw * cp + (cyw * sp * sr - syw * cr) * tan_beta +
                   (cyw * sp * cr + syw * sr) * tan_alpha;
    double ned_e = syw * cp + (syw * sp * sr + cyw * cr) * tan_beta +
                   (syw * sp * cr - cyw * sr) * tan_alpha;
    double ned_d = -sp + cp * sr * tan_beta + cp * cr * tan_alpha;

    // 目标距离可用性（提前判定，供延迟预测、垂直通道与距离通道共用）
    const bool distance_available =
        snapshot.distance_valid && snapshot.target_distance_m > 0.0 &&
        StalenessChecker::IsStale(snapshot.distance_time_ms, now_ms,
                                  cfg_.control.distance_stale_ms) == false;
    // 2026-12-29 距离输入滤波：双目已做滑窗中值+EMA，这里再做一层控制端
    // 一阶低通 + 输入变化率限幅，重点抑制未过滤的远/近野值与跨帧抖动；
    // 无效/Coast/判丢/降级时复位，恢复首帧直接取实测值（不产生爬升延迟）。
    double filtered_distance_m =
        distance_available ? snapshot.target_distance_m : 0.0;
    if (!distance_available) {
        distance_filter_initialized_ = false;
        filtered_distance_m_ = 0.0;
        distance_input_limiter_.Reset(0.0);
    } else if (cfg_.input_filter.enabled) {
        const auto& if_cfg = cfg_.input_filter;
        if (!distance_filter_initialized_) {
            filtered_distance_m_ = snapshot.target_distance_m;
            distance_input_limiter_.Reset(filtered_distance_m_);
            distance_filter_initialized_ = true;
        } else {
            filtered_distance_m_ =
                if_cfg.distance_alpha * snapshot.target_distance_m +
                (1.0 - if_cfg.distance_alpha) * filtered_distance_m_;
            if (if_cfg.distance_max_rate_mps > 0.0) {
                filtered_distance_m_ = distance_input_limiter_.Limit(
                    filtered_distance_m_, dt_s);
            }
        }
        filtered_distance_m = filtered_distance_m_;
    }

    // 目标 NED 速度（预测与前馈共用）先做一阶低通：TargetEstimator 的目标
    // 速度按固定周期发布并零阶保持，30Hz 外环会直接看到其台阶/噪声。
    // 缺轴或 Coast/判丢/降级时复位，恢复后从原始速度重新初始化。
    const bool target_velocity_h_valid =
        snapshot.target_velocity_valid_n &&
        snapshot.target_velocity_valid_e &&
        std::isfinite(snapshot.target_velocity_n_mps) &&
        std::isfinite(snapshot.target_velocity_e_mps);
    const bool target_velocity_d_valid =
        snapshot.target_velocity_valid_d &&
        std::isfinite(snapshot.target_velocity_d_mps);
    double target_vn_mps = snapshot.target_velocity_n_mps;
    double target_ve_mps = snapshot.target_velocity_e_mps;
    double target_vd_mps = snapshot.target_velocity_d_mps;
    if (cfg_.input_filter.enabled && !snapshot.track.is_predicted) {
        const double alpha = cfg_.input_filter.velocity_alpha;
        if (target_velocity_h_valid) {
            if (!target_velocity_h_filter_initialized_) {
                filtered_target_vn_mps_ = target_vn_mps;
                filtered_target_ve_mps_ = target_ve_mps;
                target_velocity_h_filter_initialized_ = true;
            } else {
                filtered_target_vn_mps_ =
                    alpha * target_vn_mps +
                    (1.0 - alpha) * filtered_target_vn_mps_;
                filtered_target_ve_mps_ =
                    alpha * target_ve_mps +
                    (1.0 - alpha) * filtered_target_ve_mps_;
            }
            target_vn_mps = filtered_target_vn_mps_;
            target_ve_mps = filtered_target_ve_mps_;
        } else {
            target_velocity_h_filter_initialized_ = false;
        }
        if (target_velocity_d_valid) {
            if (!target_velocity_d_filter_initialized_) {
                filtered_target_vd_mps_ = target_vd_mps;
                target_velocity_d_filter_initialized_ = true;
            } else {
                filtered_target_vd_mps_ =
                    alpha * target_vd_mps +
                    (1.0 - alpha) * filtered_target_vd_mps_;
            }
            target_vd_mps = filtered_target_vd_mps_;
        } else {
            target_velocity_d_filter_initialized_ = false;
        }
    }

    double predicted_distance_m = filtered_distance_m;
    out.predicted_distance_m = predicted_distance_m;

    // ---- ④b 时间戳延迟预测（2026-12-29） ----
    // 观测年龄 = 控制执行时刻 − 采集/源时间。capture_time_ms 为帧进入
    // 视觉链路后的源时间戳（当前为解码/拆分完成时刻），e2e_latency_ms 为
    // ingress→推理完成时延：
    //   - 有 capture_time 且不晚于 now：age = now − capture_time，并取
    //     max(age, e2e_latency_ms) 防上游时间戳晚于 ingress 造成低估；
    //   - capture_time 缺失/为 0：用 e2e_latency_ms + (now − track_time_ms)
    //     兜底（缺状态发布后的排队时间近似）；
    //   - capture_time 在未来（钟域错乱）：禁用预测。
    // 该年龄只用于本拍预测，不参与超龄判定、不刷新任何新鲜度。
    double observation_age_ms = 0.0;
    bool observation_age_valid = false;
    if (snapshot.capture_time_ms > 0) {
        if (now_ms >= snapshot.capture_time_ms) {
            observation_age_ms =
                static_cast<double>(now_ms - snapshot.capture_time_ms);
            observation_age_valid = true;
            if (std::isfinite(snapshot.e2e_latency_ms) &&
                snapshot.e2e_latency_ms > 0.0) {
                observation_age_ms =
                    std::max(observation_age_ms, snapshot.e2e_latency_ms);
            }
        }
    } else if (std::isfinite(snapshot.e2e_latency_ms) &&
               snapshot.e2e_latency_ms > 0.0) {
        observation_age_ms = snapshot.e2e_latency_ms;
        if (snapshot.track_time_ms > 0 && now_ms >= snapshot.track_time_ms) {
            observation_age_ms +=
                static_cast<double>(now_ms - snapshot.track_time_ms);
        }
        observation_age_valid = true;
    }
    out.observation_age_ms =
        observation_age_valid ? observation_age_ms : 0.0;

    const auto& pred_cfg = cfg_.prediction;
    const bool prediction_gate =
        pred_cfg.enabled && observation_age_valid &&
        observation_age_ms <=
            static_cast<double>(pred_cfg.max_observation_age_ms) &&
        !snapshot.track.is_predicted && distance_available &&
        snapshot.track.consecutive_detected_frames >= pred_cfg.min_stable_frames;
    if (prediction_gate && observation_age_ms > 0.0) {
        // 预测强度：正常段 = gain；超过 attenuation_start_ms 后线性衰减，
        // 到 max_observation_age_ms 降为 0，大延迟时自动退出预测。
        const double age_cap =
            static_cast<double>(pred_cfg.max_observation_age_ms);
        const double fade_start =
            static_cast<double>(pred_cfg.attenuation_start_ms);
        const double fade =
            observation_age_ms <= fade_start || age_cap <= fade_start
                ? 1.0
                : std::clamp((age_cap - observation_age_ms) /
                                 (age_cap - fade_start),
                             0.0, 1.0);
        const double prediction_gain =
            std::clamp(pred_cfg.gain, 0.0, 1.0);
        // 输入低通群延迟补偿（2026-12-29）：一阶低通 y[n]=αx[n]+(1-α)y[n-1]
        // 对缓变信号的等效时间常数为 τ=-dt/ln(1-α)。预测若只用观测年龄，
        // 30Hz 控制端的输入滤波会把刚补偿掉的时延重新加回来；这里把本模块
        // 新增的测量/距离滤波群延迟按比例加回 lead，仅作用于本拍预测，
        // 不改变观测年龄上限、新鲜度判定和位移限幅。
        double filter_lead_ms = 0.0;
        if (cfg_.input_filter.enabled &&
            cfg_.input_filter.lag_compensation > 0.0) {
            const auto filter_tau_s = [dt_s](double alpha) {
                if (!(alpha > 0.0) || alpha >= 1.0) {
                    return 0.0;
                }
                return -dt_s / std::log(1.0 - alpha);
            };
            const double tau_s = std::max(
                {filter_tau_s(cfg_.input_filter.bearing_alpha),
                 filter_tau_s(cfg_.input_filter.elevation_alpha),
                 filter_tau_s(cfg_.input_filter.distance_alpha)});
            filter_lead_ms = tau_s * 1000.0 *
                std::clamp(cfg_.input_filter.lag_compensation, 0.0, 1.0);
        }
        const double lead_ms =
            observation_age_ms * prediction_gain * fade + filter_lead_ms;
        const double age_s = observation_age_ms / 1000.0;
        const double lead_s = lead_ms / 1000.0;

        const bool own_velocity_finite =
            std::isfinite(snapshot.velocity_x_mps) &&
            std::isfinite(snapshot.velocity_y_mps) &&
            std::isfinite(snapshot.velocity_z_mps);
        const bool target_horizontal_valid = target_velocity_h_valid;
        const bool target_down_valid = target_velocity_d_valid;
        const bool rates_valid =
            snapshot.attitude_rates_valid &&
            std::isfinite(snapshot.roll_rate_radps) &&
            std::isfinite(snapshot.pitch_rate_radps) &&
            std::isfinite(snapshot.yaw_rate_radps);
        // 角速率字段存在但非有限：按不安全输入处理，本拍禁用预测；
        // 字段本就不可用（旧快照/无 ATTITUDE 速率）时只跳过自转动补偿。
        const bool rates_safe =
            !snapshot.attitude_rates_valid || rates_valid;

        if (lead_s > 0.0 && own_velocity_finite &&
            target_horizontal_valid && rates_safe) {
            // 采集时刻机体坐标下的视线向量（相机 Z 前向→机体 X 前向）：
            // b_body = (1, tanβ, tanα)。用 ATTITUDE 三轴角速率把视线按
            // 右乘逆旋转回采集时刻：b_capture ≈ b_body − (ω × b_body)·age。
            // 一阶近似在 200ms × 典型机体角速率下误差可忽略；角速率无效
            // 时跳过该补偿，只用相对速度外推。
            double body_x = 1.0;
            double body_y = tan_beta;
            double body_z = tan_alpha;
            if (rates_valid) {
                const double wx = snapshot.roll_rate_radps;
                const double wy = snapshot.pitch_rate_radps;
                const double wz = snapshot.yaw_rate_radps;
                const double cross_x = wy * body_z - wz * body_y;
                const double cross_y = wz * body_x - wx * body_z;
                const double cross_z = wx * body_y - wy * body_x;
                body_x -= cross_x * age_s;
                body_y -= cross_y * age_s;
                body_z -= cross_z * age_s;
            }
            if (body_x > 0.2) {
                // 采集时刻相对本机的 NED 向量：r0 = d_capture · R(t_now)·b_capture。
                // 目标距离为相机前向分量（Z），沿射线 b_body 的比例因此为 d/1。
                const double distance_base = filtered_distance_m;
                const double r0_n =
                    distance_base *
                    (cyw * cp * body_x +
                     (cyw * sp * sr - syw * cr) * body_y +
                     (cyw * sp * cr + syw * sr) * body_z);
                const double r0_e =
                    distance_base *
                    (syw * cp * body_x +
                     (syw * sp * sr + cyw * cr) * body_y +
                     (syw * sp * cr - cyw * sr) * body_z);
                const double r0_d =
                    distance_base *
                    (-sp * body_x + cp * sr * body_y + cp * cr * body_z);

                // 相对 NED 速度：TargetEstimator 目标速度 − 本机 PX4 地速。
                // 垂直目标速度无效时按 0 处理，但仍扣减本机垂直速度。
                const double vrel_n = target_vn_mps - snapshot.velocity_x_mps;
                const double vrel_e = target_ve_mps - snapshot.velocity_y_mps;
                const double vrel_d =
                    (target_down_valid ? target_vd_mps : 0.0) -
                    snapshot.velocity_z_mps;
                double delta_n = vrel_n * lead_s;
                double delta_e = vrel_e * lead_s;
                double delta_d = vrel_d * lead_s;
                const double delta_norm =
                    std::sqrt(delta_n * delta_n + delta_e * delta_e +
                              delta_d * delta_d);
                if (std::isfinite(delta_norm) && std::isfinite(r0_n) &&
                    std::isfinite(r0_e) && std::isfinite(r0_d)) {
                    if (delta_norm > pred_cfg.max_displacement_m &&
                        delta_norm > 0.0) {
                        const double scale =
                            pred_cfg.max_displacement_m / delta_norm;
                        delta_n *= scale;
                        delta_e *= scale;
                        delta_d *= scale;
                    }
                    const double rp_n = r0_n + delta_n;
                    const double rp_e = r0_e + delta_e;
                    const double rp_d = r0_d + delta_d;
                    // 预测后的相机前向距离（机体 X 轴在 NED 的投影）。
                    const double forward_ned_n = cyw * cp;
                    const double forward_ned_e = syw * cp;
                    const double forward_ned_d = -sp;
                    const double predicted_forward =
                        rp_n * forward_ned_n + rp_e * forward_ned_e +
                        rp_d * forward_ned_d;
                    // 预测落点必须在相机前方；否则说明速度/姿态异常，
                    // 整拍回退实测值，绝不把目标预测到机后。
                    if (std::isfinite(predicted_forward) &&
                        predicted_forward > 0.2) {
                        ned_n = rp_n;
                        ned_e = rp_e;
                        ned_d = rp_d;
                        predicted_distance_m = predicted_forward;
                        out.latency_compensated = true;
                        out.latency_lead_ms = lead_ms;
                        out.predicted_distance_m = predicted_forward;
                    }
                }
            }
        }
    }
    const double alpha_deg =
        std::atan2(ned_d, std::hypot(ned_n, ned_e)) * kRadToDeg;
    // 水平相对方位角同样取 NED 量（2026-12-04）：视线方位角减去当前航向。
    // 为什么不能用 β_cam：相机固连机体，横滚会把高度方向的偏差混进图像横向
    // 偏移——目标真方位 0、仰角 10°、横滚 20° 时 β_cam≈−3.45°，纯 P 会给出
    // −3.1 dps 的错误偏航，闭环最终停在真方位 +3.67°（4 m 处 0.26 m）。
    // 水平姿态下本式与 β_cam 恒等（回归安全）；俯仰对 β 的残余耦合也一并消除。
    const double beta_rel_deg = WrapDeg180(std::atan2(ned_e, ned_n) * kRadToDeg -
                                           snapshot.yaw_rad * kRadToDeg);
    out.beta_rel_deg = beta_rel_deg;
    out.alpha_deg = alpha_deg;

    // ---- ④c 目标 NED 速度前馈（2026-12-29） ----
    // 前馈只在“稳定实测锁定 + 测距新鲜有效”时启用，与预测共用重捕获
    // 稳定帧数门控；Coast、失锁、测距无效时保持 0，不凭估计速度继续推进。
    out.heading_feedforward_dps = 0.0;
    out.vertical_feedforward_mps = 0.0;
    out.range_feedforward_mps = 0.0;
    const auto& ff_cfg = cfg_.feedforward;
    const bool ff_gate =
        ff_cfg.enabled && !snapshot.track.is_predicted && distance_available &&
        snapshot.track.consecutive_detected_frames >= pred_cfg.min_stable_frames;
    if (ff_gate) {
        const bool target_h_valid = target_velocity_h_valid;
        const bool target_d_valid = target_velocity_d_valid;
        const bool own_v_finite =
            std::isfinite(snapshot.velocity_x_mps) &&
            std::isfinite(snapshot.velocity_y_mps) &&
            std::isfinite(snapshot.velocity_z_mps);
        if (target_h_valid || target_d_valid) {
            // 用与角度通道同一份视线方向（预测启用时为预测后向量），换回米制。
            const double metric_scale =
                out.latency_compensated ? 1.0 : predicted_distance_m;
            const double rel_n = ned_n * metric_scale;
            const double rel_e = ned_e * metric_scale;
            const double rho = std::hypot(rel_n, rel_e);
            if (std::isfinite(rho) && rho > 1e-3) {
                // 航向：视线方位角速度前馈（相对 NED 运动，含自机平移）。
                if (target_h_valid && own_v_finite) {
                    const double vrel_n = target_vn_mps - snapshot.velocity_x_mps;
                    const double vrel_e = target_ve_mps - snapshot.velocity_y_mps;
                    const double omega_az_radps =
                        (rel_n * vrel_e - rel_e * vrel_n) / (rho * rho);
                    if (std::isfinite(omega_az_radps)) {
                        out.heading_feedforward_dps = Clamp(
                            ff_cfg.heading_gain * omega_az_radps * kRadToDeg,
                            -cfg_.heading.yaw_rate_limit_dps,
                            cfg_.heading.yaw_rate_limit_dps);
                    }
                }
                // 垂直：目标 NED 垂直速度（下正）作为本机 vz 前馈。
                if (target_d_valid) {
                    out.vertical_feedforward_mps = Clamp(
                        ff_cfg.vertical_gain * target_vd_mps,
                        -cfg_.vertical.vz_limit_mps,
                        cfg_.vertical.vz_limit_mps);
                }
                // 距离：目标速度在机体前向（相机 Z）的投影作为 vx 前馈。
                if (target_h_valid) {
                    const double target_d = target_d_valid ? target_vd_mps : 0.0;
                    const double forward_speed =
                        target_vn_mps * (cyw * cp) +
                        target_ve_mps * (syw * cp) +
                        target_d * (-sp);
                    if (std::isfinite(forward_speed)) {
                        out.range_feedforward_mps = Clamp(
                            ff_cfg.range_gain * forward_speed,
                            -cfg_.distance.retreat_velocity_limit_mps,
                            cfg_.distance.approach_velocity_limit_mps);
                    }
                }
            }
        }
    }
    // 三路前馈输出再做一层一阶低通：上游目标速度即使已 33ms 更新仍会有
    // 台阶/噪声，直接叠加到角速度和速度通道会在 30Hz 下形成抖动；门控
    // 关闭（Coast/失锁/测距无效）时立即清零并复位，不做拖尾。
    if (!ff_gate) {
        feedforward_filter_initialized_ = false;
        filtered_heading_ff_dps_ = 0.0;
        filtered_vertical_ff_mps_ = 0.0;
        filtered_range_ff_mps_ = 0.0;
    } else if (cfg_.input_filter.enabled) {
        const double alpha = cfg_.input_filter.feedforward_alpha;
        if (!feedforward_filter_initialized_) {
            filtered_heading_ff_dps_ = out.heading_feedforward_dps;
            filtered_vertical_ff_mps_ = out.vertical_feedforward_mps;
            filtered_range_ff_mps_ = out.range_feedforward_mps;
            feedforward_filter_initialized_ = true;
        } else {
            filtered_heading_ff_dps_ =
                alpha * out.heading_feedforward_dps +
                (1.0 - alpha) * filtered_heading_ff_dps_;
            filtered_vertical_ff_mps_ =
                alpha * out.vertical_feedforward_mps +
                (1.0 - alpha) * filtered_vertical_ff_mps_;
            filtered_range_ff_mps_ =
                alpha * out.range_feedforward_mps +
                (1.0 - alpha) * filtered_range_ff_mps_;
        }
        out.heading_feedforward_dps = filtered_heading_ff_dps_;
        out.vertical_feedforward_mps = filtered_vertical_ff_mps_;
        out.range_feedforward_mps = filtered_range_ff_mps_;
    }

    // 视觉目标像素速度前馈（2026-12-04，默认 0.0 关闭）：
    // 警示（2026-12-07 审查）：此处为未补偿自机角速率的图像表观光流，在接入 IMU
    // (p,q,r) 做 ω_target = ω_cam + ω_self 补偿及真实 dt 换算前，禁止在实机/SITL 开启。
    double heading_ff_dps = 0.0;
    double alpha_rate_ff_radps = 0.0;
    if (cfg_.control.velocity_feedforward_gain > 0.0 && vel_finite) {
        const double vx_pxps =
            snapshot.track.velocity_x_px_per_frame * cfg_.control.visual_fps_hz;
        const double vy_pxps =
            snapshot.track.velocity_y_px_per_frame * cfg_.control.visual_fps_hz;
        const double beta_cam_rate_radps =
            (vx_pxps / cfg_.camera.fx_px) / (1.0 + tan_beta * tan_beta);
        const double alpha_cam_rate_radps =
            (vy_pxps / cfg_.camera.fy_px) / (1.0 + tan_alpha * tan_alpha);
        const double beta_rate_radps =
            cr * beta_cam_rate_radps - sr * alpha_cam_rate_radps;
        alpha_rate_ff_radps =
            sr * beta_cam_rate_radps + cr * alpha_cam_rate_radps;
        heading_ff_dps =
            cfg_.control.velocity_feedforward_gain * beta_rate_radps * kRadToDeg;
    }

    // ---- ⑤ 水平航向通道（§4.2：PI + 速度前馈 → slew → 角速度限幅） ----
    if (cfg_.heading.mode == HeadingMode::kRate) {
        // 速率式：NED 相对方位角 → 偏航角速度指令，先变化率限幅再角速度限幅
        // （FR-033）。integral_gain=0 时退化为纯 P（gain×β_rel）。
        // 积分项在匀速横移下累积到 ω 所需的角速率，使 β_rel 归零；否则纯 P
        // 稳态偏差 β_ss = ω/gain（10 dps → 11.1°，4 m 处瞄准偏 0.78 m）。
        const double target_rate =
            yaw_pid_.Update(beta_rel_deg, dt_s) + heading_ff_dps +
            out.heading_feedforward_dps;
        const double slewed = yaw_rate_limiter_.Limit(target_rate, dt_s);
        out.yaw_rate_dps = Clamp(slewed, -cfg_.heading.yaw_rate_limit_dps,
                                 cfg_.heading.yaw_rate_limit_dps);
    } else {
        // 位置式：保持纯 P。输出是绝对航向偏置而非速率，积分语义不同
        // （会变成航向零点偏置且无自回中），生产默认 rate 模式，不在闭环路径。
        // β_rel → 航向修正量，变化率限幅（方向变化率上限，FR-033）后与当前
        // 航向合成为绝对 NED 航向——ID 84 的 yaw 字段是绝对值，直接发修正量
        // 会让机体转向"修正角"方向（A2 修复）。姿态已在 ① 通过超龄校验。
        const double target_yaw = cfg_.heading.gain * beta_rel_deg;
        const double correction_deg = yaw_deg_limiter_.Limit(target_yaw, dt_s);
        out.yaw_deg = WrapDeg180(snapshot.yaw_rad * kRadToDeg + correction_deg);
    }

    // ---- ⑥ 垂直速度通道（§5：统一速度支路） ----
    // 符号约定：α 下正（目标偏低）→ NED 下正 → vz 为正（下降趋近目标高度）。
    // 2026-12-24 安全修复：只有当前测距有效且未超龄时才允许按视线仰角控高；
    // 无可靠距离时冻结高度（vz 指令=0），避免目标在上方时持续爬升；航向通道
    // 仍按像素方位工作，保持镜头对准目标。
    {
        if (!distance_available) {
            // 清积分与变化率状态：测距恢复后从零高度速度平滑重建，不沿用
            // 失距前的爬升/下降惯性指令。
            vz_pid_.Reset();
            vz_limiter_.Reset(0.0);
            out.vz_mps = 0.0;
        } else {
            // integral_gain=0 时退化为纯 P（vz_gain×α）。纯 P 跟匀速升降目标有
            // 稳态偏差 α_ss = v_down/gain（下降 1 m/s 需 +10°，而画面下缘只到
            // +10.56°）；积分的贡献等效于持续的 vz 偏置，把 α 拉回 0。
            double vz_ff_mps = 0.0;
            if (cfg_.control.velocity_feedforward_gain > 0.0) {
                vz_ff_mps = Clamp(cfg_.control.velocity_feedforward_gain *
                                      snapshot.target_distance_m *
                                      alpha_rate_ff_radps,
                                  -cfg_.vertical.vz_limit_mps,
                                  cfg_.vertical.vz_limit_mps);
            }
            const double vz_target =
                vz_pid_.Update(alpha_deg, dt_s) + vz_ff_mps +
                out.vertical_feedforward_mps;
            const double slewed = vz_limiter_.Limit(vz_target, dt_s);  // 加速度限幅（§8）
            out.vz_mps = Clamp(slewed, -cfg_.vertical.vz_limit_mps,
                               cfg_.vertical.vz_limit_mps);
        }
    }

    // ---- ⑦ 距离通道（§6.2 / §6.3） ----
    // 目标距离来自检测框自身的双目测距：仅 distance_valid 且未超龄才可用
    // （§6.3、FR-041）。无距离时仅允许无距离档位显式配置的前向行为，默认 hold。
    if (distance_available) {
        no_distance_active_ = false;  // 任一有效距离帧重置 kExit 计时
        // Δd = d − d_exp：d > d_exp 前向接近，d < d_exp 减速/后退（§6.2）
        // 先按非对称速度边界钳位再送入加速度限幅器，防止 vx_limiter_ 内部状态卷绕超过
        // retreat_velocity_limit_mps 导致切入无距离分支时泄漏超限退速。
        const double delta_d = predicted_distance_m - cfg_.distance.d_exp_m;
        // 制动包络（2026-12-04 数据驱动）：可用制动距离就是剩余误差 |Δd|，
        // 因此本拍允许的合速度不得超过 √(2·ax·|Δd|)。这与 P 增益是**两条独立防线**：
        // P 靠增益线性收缩，包络给的是物理可达上界；远距放行、近端强制收敛，
        // 不依赖 D 项"刹车"（实测 D 只有 −0.2 m/s，作用有限）。
        // 注意：只有当 |Δd| > 2·ax 时包络才真正低于 P 项（即 >6 m），
        // 所以在生产误差域（|Δd| ≤ 3.95 m）内它不改变既有行为。
        // 含执行机构滞后的制动包络（2026-12-04 数据驱动）：
        // 要求 v²/(2·ax) + v·t_lag ≤ |Δd|，解出允许速度
        //   v ≤ −ax·t_lag + √((ax·t_lag)² + 2·ax·|Δd|)
        // t_lag=0 时退化为纯运动学 √(2·ax·|Δd|)。SITL 复核表明 kp=1.0 时包络
        // 在误差域内不构成瓶颈且 lag>0 会拖慢收敛，故生产/SITL 暂置 velocity_lag_s=0.0。
        const double lag_term = cfg_.accel_limit.ax_mps2 *
                                std::max(0.0, cfg_.distance.velocity_lag_s);
        const double envelope_mps =
            -lag_term + std::sqrt(lag_term * lag_term +
                                  2.0 * cfg_.accel_limit.ax_mps2 *
                                      std::fabs(delta_d));
        const double forward_cap =
            std::min(cfg_.distance.approach_velocity_limit_mps, envelope_mps);
        const double retreat_cap =
            std::min(cfg_.distance.retreat_velocity_limit_mps, envelope_mps);
        // 距离 PID 只负责相对误差（含制动包络）；目标前向速度前馈在包络
        // 外单独叠加，再经绝对速度限幅与加速度限幅，避免匀速远离目标时
        // 被固定目标制动包络强行压到 0。
        const double vx_pid = Clamp(distance_pid_.Update(delta_d, dt_s),
                                    -retreat_cap, forward_cap);
        const double vx_raw = Clamp(
            vx_pid + out.range_feedforward_mps,
            -cfg_.distance.retreat_velocity_limit_mps,
            cfg_.distance.approach_velocity_limit_mps);
        // 2026-12-04：把本拍误差与三项分解带出去（整定 CSV 用）。放在 Clamp 之后：
        // PID 内部的 raw/output 是未再钳位的值，最外层这个 Clamp 是控制律自己的
        // 非对称速度边界，两者口径要分开记录。
        out.distance_pid_terms = distance_pid_.LastTerms();
        const double slewed = vx_limiter_.Limit(vx_raw, dt_s);  // 加速度限幅（§8）
        // 制动包络已在 vx_raw 处生效；slew 之后仅保留硬速度边界，避免近零点
        // 包络塌缩时绕过加速度限幅产生指令跳变，并与 vx_limiter_ 内部状态脱节。
        out.vx_mps = Clamp(slewed, -cfg_.distance.retreat_velocity_limit_mps,
                           cfg_.distance.approach_velocity_limit_mps);
        out.distance_pid_terms.output = out.vx_mps;  // 最终下发值（含 slew）
    } else {
        // 无可用目标距离：2026-12-03 P1-07 清空 PID 完整状态（含微分历史），
        // 避免无距离闪烁恢复瞬间用旧误差差分产生 D 项尖峰。
        distance_pid_.Reset();
        switch (cfg_.distance.no_distance_action) {
            case NoDistanceAction::kHold:
                // 保持：前向指令清零（安全占位语义；接入主工程后可改为保持当前速度）
                out.vx_mps = 0.0;
                vx_limiter_.Reset(0.0);
                break;
            case NoDistanceAction::kSlowApproach:
                // 限速接近：缓速前向，同样经加速度限幅与速度边界钳位
                out.vx_mps = Clamp(
                    vx_limiter_.Limit(
                        cfg_.distance.no_distance_approach_limit_mps, dt_s),
                    -cfg_.distance.retreat_velocity_limit_mps,
                    cfg_.distance.approach_velocity_limit_mps);
                break;
            case NoDistanceAction::kExit:
                // 退出近距操作：双目有效域外无距离是常态（D4 远场定速接近），
                // 首个无效拍不退出；持续无距离达 no_distance_exit_grace_ms
                // （疑似传感器级故障）才降级。grace 期间按 kSlowApproach 行为
                // 执行（经加速度限幅，vx 平滑过渡）；grace=0 保留旧"立即退出"
                // 行为
                if (!no_distance_active_) {
                    no_distance_active_ = true;
                    no_distance_since_ms_ = now_ms;
                }
                if (now_ms - no_distance_since_ms_ >=
                    cfg_.distance.no_distance_exit_grace_ms) {
                    out.mode = ControlMode::kDegradedHold;
                    out.degraded_reason = DegradedReason::kNoDistanceExit;
                    return FinishAndLog("持续无距离达门限，退出近距操作");
                }
                out.vx_mps = Clamp(
                    vx_limiter_.Limit(
                        cfg_.distance.no_distance_approach_limit_mps, dt_s),
                    -cfg_.distance.retreat_velocity_limit_mps,
                    cfg_.distance.approach_velocity_limit_mps);
                break;
        }
    }

    // ---- ⑧ 机体系 → 局部 NED 旋转（§2.3，A4 修复） ----
    // 到此为止各通道限幅均在机体系完成（旋转为正交变换，合速度不变，
    // 限幅约束不被破坏）；输出端随快照航向旋转为北/东/地，与网关的
    // MAV_FRAME_LOCAL_NED 一致。姿态已在 ① 通过超龄校验，yaw_rad 可用。
    RotateBodyToNed(out.vx_mps, out.vy_mps, out.vz_mps, snapshot.yaw_rad);

    out.valid = true;
    return FinishAndLog(out.coast_active ? "Coast 预测跟踪" : "正常跟踪");
}

void TrackingControlLaw::ResetInputFilters() {
    los_filter_initialized_ = false;
    filtered_beta_cam_deg_ = 0.0;
    filtered_alpha_cam_deg_ = 0.0;
    bearing_input_limiter_.Reset(0.0);
    elevation_input_limiter_.Reset(0.0);
    distance_filter_initialized_ = false;
    filtered_distance_m_ = 0.0;
    distance_input_limiter_.Reset(0.0);
    target_velocity_h_filter_initialized_ = false;
    target_velocity_d_filter_initialized_ = false;
    filtered_target_vn_mps_ = 0.0;
    filtered_target_ve_mps_ = 0.0;
    filtered_target_vd_mps_ = 0.0;
    feedforward_filter_initialized_ = false;
    filtered_heading_ff_dps_ = 0.0;
    filtered_vertical_ff_mps_ = 0.0;
    filtered_range_ff_mps_ = 0.0;
}

void TrackingControlLaw::Reset() {
    // 停止视觉闭环时清全部状态（§6.4）
    distance_pid_.Reset();
    yaw_pid_.Reset();
    vz_pid_.Reset();
    yaw_deg_limiter_.Reset();
    yaw_rate_limiter_.Reset();
    vx_limiter_.Reset();
    vz_limiter_.Reset();
    ResetInputFilters();
    no_distance_active_ = false;
    last_now_ms_ = 0;
    last_mode_ = ControlMode::kDegradedHold;
}

}  // namespace drone::control
