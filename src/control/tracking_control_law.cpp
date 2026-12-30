// =============================================================================
// tracking_control_law.cpp —— 视觉跟踪主控律实现
//
// 2026-12-30 完整重构：目标状态/速度/预测/门控全部来自 RelativeTargetEstimate
// （RelativeTargetEstimator 统一融合 OC-SORT 平滑 LOS 与同帧双目测距，完成
// 时间对齐、新息门控与 Coast/Invalid 状态机）。控制律只做：
//   - 模式门控：姿态超龄 → 视觉流超龄 → 未锁定刹车 → 估计位置无效降级；
//   - 相对 NED 制导几何：β_rel = wrap(atan2(E,N) − yaw)，
//     α = atan2(D, hypot(N,E))；
//   - 目标 NED 速度三路前馈（航向/垂直/前向，仅 feedforward.enabled &&
//     target_velocity_valid && 几何有效；垂直/前向另需 range_valid）；
//   - 航向：PI + 航向前馈 → slew → ±yaw_rate_limit（或位置式纯 P）；
//   - 垂直：仅 range_valid，PI(α) + 垂直前馈 → slew → ±vz_limit；否则冻结；
//   - 距离：仅 range_valid，PID(forward_range − d_exp) → 制动包络钳位 →
//     叠加前向速度前馈 → 非对称速度硬限幅 → slew → 最终硬限幅；否则冻结；
//   - 输出前随机体航向把机体系速度旋转为局部 NED。
//
// 已删除（旧路径）：像素→视线角换算、输入变化率限幅（input_filter）、
// 时间戳延迟预测外推（prediction/lead/fade）、像素速度前馈、旧 TargetState
// 速度与逐轴 validity、no_distance_action（hold/slow/exit 及计时）以及
// Coast 清距离积分——距离/位置有效性现在完全由估计器的 range_valid /
// position_valid 表达；coast_active 仅作诊断。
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
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kMaxDtS = 0.5;  // 单步 dt 上限（秒）：异常节拍保护
/// 水平相对几何有效的最小水平斜距（米）：避免航向前馈除以 rho² 时奇异。
constexpr double kMinHorizontalRangeM = 1e-3;

/// 角度回绕到 [-180, 180)（相对方位角与位置式绝对航向合成用）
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

/// 由距离配置构造 PID 参数（§6.2）：写入非对称限幅，使后退段
/// （-retreat_velocity_limit_mps）与接近段独立触发 anti-windup。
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
/// 纯比例。输出限幅取各自的速度/角速度上限：让条件积分在撞限幅时真正生效。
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

/// 三维位置/速度标准差 → 单标量诊断值：取各轴标准差平方的最大值再开方
/// （即最大轴标准差，保守反映最不确定方向）。
double MaxAxisStd(double std_x, double std_y, double std_z) {
    const double xx = std_x * std_x;
    const double yy = std_y * std_y;
    const double zz = std_z * std_z;
    return std::sqrt(std::max({xx, yy, zz}));
}

}  // namespace

TrackingControlLaw::TrackingControlLaw(const TrackingConfig& cfg,
                                       VisualProfile profile)
    : cfg_(cfg),
      profile_(profile),
      distance_pid_(BuildDistancePidParams(cfg)),
      yaw_pid_(BuildHeadingPidParams(cfg)),
      vz_pid_(BuildVerticalPidParams(cfg)),
      yaw_deg_limiter_(cfg.heading.yaw_slew_limit_dps2),
      yaw_rate_limiter_(cfg.heading.yaw_slew_limit_dps2),
      vx_limiter_(cfg.accel_limit.ax_mps2),
      vz_limiter_(cfg.accel_limit.az_mps2) {}

ControlOutput TrackingControlLaw::Update(const ControlSnapshot& snapshot,
                                         std::int64_t now_ms) {
    // ---- 节拍推算（§7.1 固定周期；异常节拍用配置频率兜底） ----
    // 时钟回拨或 now_ms 未前进（同值）时不信任差值，回退配置频率：
    // 单拍误差由限幅器与超龄判定兜底，不引入额外状态。
    double dt_s = 1.0 / cfg_.control.frequency_hz;
    if (last_now_ms_ > 0 && now_ms > last_now_ms_) {
        dt_s = std::min(static_cast<double>(now_ms - last_now_ms_) / 1000.0,
                        kMaxDtS);
    }
    last_now_ms_ = now_ms;

    ControlOutput out;
    out.mode = ControlMode::kVelocityHeading;  // 正常路径默认模式，分支可覆盖

    // 相对估计器诊断只读回显（所有模式都填，便于退场/日志定位）。
    // 不参与任何控制决策。
    const RelativeTargetEstimate& target = snapshot.target;
    out.estimate_position_valid = target.position_valid;
    out.estimate_range_valid = target.range_valid;
    out.estimate_coasting = target.is_coasting;
    out.measurement_age_ms = target.measurement_age_ms;
    out.range_age_ms = target.range_age_ms;
    out.position_std_m = MaxAxisStd(target.position_std_n_m,
                                    target.position_std_e_m,
                                    target.position_std_d_m);
    out.velocity_std_mps = MaxAxisStd(target.velocity_std_n_mps,
                                      target.velocity_std_e_mps,
                                      target.velocity_std_d_mps);
    out.forward_range_m = target.forward_range_m;
    out.forward_range_std_m = target.forward_range_std_m;

    // 状态切换日志辅助：仅模式变化时打印（刹车进出、降级切换等）
    auto FinishAndLog = [&](const char* reason) {
        if (out.mode != last_mode_) {
            // 进入降级保持时同步复位 PID 与速率限幅器，防止姿态/视觉恢复
            // 瞬间沿用旧积分/旧限幅状态猛冲。
            if (out.mode == ControlMode::kDegradedHold) {
                ResetInternalControllers();
            }
            spdlog::info("[ControlLaw] 状态切换: {} -> {} ({})",
                         ModeName(last_mode_), ModeName(out.mode), reason);
            last_mode_ = out.mode;
        }
        return out;
    };

    // ---- ① 姿态超龄判定（§7.1 / §9.2） ----
    // 姿态过期或缺失：禁止空间转换和控制，立即退出正常控制，并复位内部
    // PID/限幅状态，防止恢复瞬间沿用旧积分/旧限幅猛冲。
    if (!snapshot.attitude_present ||
        StalenessChecker::IsStale(snapshot.attitude_time_ms, now_ms,
                                  cfg_.control.attitude_stale_ms)) {
        out.mode = ControlMode::kDegradedHold;
        out.degraded_reason = DegradedReason::kAttitudeStale;
        ResetInternalControllers();
        return FinishAndLog("姿态过期/缺失，禁止控制");
    }

    // ---- ② 视觉观测流超龄/断流（§7.1） ----
    // 观测流新鲜度由上游统一判定（含 Coast 兜底与链路存活），控制律只消费
    // 布尔门控；超龄即禁止继续生成正常指令并复位内部状态。
    if (snapshot.visual_stream_stale) {
        out.mode = ControlMode::kDegradedHold;
        out.degraded_reason = DegradedReason::kVisionStale;
        ResetInternalControllers();
        return FinishAndLog("视觉观测流超龄/断流");
    }

    // ---- ③ 未视觉锁定 → 零速刹车（§6.4） ----
    if (!snapshot.visual_locked) {
        if (last_mode_ != ControlMode::kBrakeHover) {
            // 进入刹车：清积分与限幅器历史，恢复跟踪后指令从零渐变（S6 首条限幅）
            ResetInternalControllers();
        }
        out.mode = ControlMode::kBrakeHover;  // 速度分量保持默认全零
        out.valid = true;
        return FinishAndLog("未锁定，零速刹车");
    }

    // ---- ④ 已锁定但相对估计位置无效 → 降级保持（预测超走零速刹车） ----
    // 估计器处于 Invalid（初始化失败/Coast 超时/不确定性超限）时禁止正常
    // 控制并复位内部状态。若当前视觉仍处于预测（Coast）帧，说明视觉链路
    // 还活着但目标位置已不可信（250ms 估计超时早于 800ms 流超时），此时输出
    // 有效零速刹车而不是停发意图，避免 FlightController 超龄后直接 COAST
    // 导致约 550ms 无控窗口；S7 仍按流超时/距离丢失门限退出。
    if (!target.position_valid) {
        ResetInternalControllers();
        if (snapshot.visual_predicted) {
            out.mode = ControlMode::kBrakeHover;
            out.valid = true;
            out.degraded_reason = DegradedReason::kNone;
            return FinishAndLog("预测超时，零速刹车");
        }
        out.mode = ControlMode::kDegradedHold;
        out.degraded_reason = DegradedReason::kRelativeEstimateInvalid;
        return FinishAndLog("相对估计位置无效");
    }

    // ---- ⑤ 相对 NED 制导几何（§4 / §5） ----
    // 相对于本机的 NED 位置（目标 − 本机）直接来自估计器，已预测到当前时刻。
    const double rel_n = target.position_n_m;
    const double rel_e = target.position_e_m;
    const double rel_d = target.position_d_m;
    const double rho = std::hypot(rel_n, rel_e);

    // 水平相对方位角：目标 NED 方位角减去当前航向，回绕到 [-180, 180)。
    const double beta_rel_deg =
        WrapDeg180((std::atan2(rel_e, rel_n) - snapshot.yaw_rad) * kRadToDeg);
    // 真实俯仰角：α 下正（目标偏低）→ NED 下正 → vz 为正（下降趋近目标高度）。
    const double alpha_deg =
        std::atan2(rel_d, rho) * kRadToDeg;
    out.beta_rel_deg = beta_rel_deg;
    out.alpha_deg = alpha_deg;

    // 前向距离有效性完全由估计器给出：无效时距离/垂直通道冻结，仅保留航向。
    const bool range_available = target.range_valid;
    // Coast 诊断：任一路径表明当前控制输入来自估计器运动预测或距离不可用。
    out.coast_active =
        snapshot.visual_predicted || target.is_coasting || !range_available;

    // ---- ⑥ 目标 NED 速度三路前馈（§6 前馈组） ----
    // 仅在配置启用、估计器目标速度有效且相对几何有效时计算；垂直/前向
    // 前馈另要求当前测距有效（range_available）。Coast 不单独关闭前馈：
    // 目标速度/预测可信度由估计器的 target_velocity_valid/position_valid 表达。
    out.heading_feedforward_dps = 0.0;
    out.vertical_feedforward_mps = 0.0;
    out.range_feedforward_mps = 0.0;
    const auto& ff_cfg = cfg_.feedforward;
    const double tg_vn = target.target_velocity_n_mps;
    const double tg_ve = target.target_velocity_e_mps;
    const double tg_vd = target.target_velocity_d_mps;
    const bool target_velocity_finite = std::isfinite(tg_vn) &&
                                        std::isfinite(tg_ve) &&
                                        std::isfinite(tg_vd);
    const bool geometry_valid = std::isfinite(rel_n) &&
                                std::isfinite(rel_e) &&
                                std::isfinite(rel_d) &&
                                std::isfinite(rho) &&
                                rho > kMinHorizontalRangeM;
    const bool ff_enabled = ff_cfg.enabled && target.target_velocity_valid &&
                            target_velocity_finite && geometry_valid;
    if (ff_enabled) {
        // 航向：相对 NED 速度（目标速度 − 自机 NED 速度）引起的视线方位角速率
        //   ω = (N·vrelE − E·vrelN) / (N² + E²)，乘增益并限幅到偏航角速度上限。
        const bool own_velocity_finite =
            std::isfinite(snapshot.velocity_x_mps) &&
            std::isfinite(snapshot.velocity_y_mps) &&
            std::isfinite(snapshot.velocity_z_mps);
        if (own_velocity_finite && rho * rho > 0.0) {
            const double vrel_n = tg_vn - snapshot.velocity_x_mps;
            const double vrel_e = tg_ve - snapshot.velocity_y_mps;
            const double omega_az_radps =
                (rel_n * vrel_e - rel_e * vrel_n) / (rho * rho);
            if (std::isfinite(omega_az_radps)) {
                out.heading_feedforward_dps = Clamp(
                    ff_cfg.heading_gain * omega_az_radps * kRadToDeg,
                    -cfg_.heading.yaw_rate_limit_dps,
                    cfg_.heading.yaw_rate_limit_dps);
            }
        }
        if (range_available) {
            // 垂直：目标 NED 垂直速度（下正）作为 vz 前馈（限幅到垂直速度上限）。
            out.vertical_feedforward_mps = Clamp(
                ff_cfg.vertical_gain * tg_vd,
                -cfg_.vertical.vz_limit_mps,
                cfg_.vertical.vz_limit_mps);
            // 前向：目标速度在机体前向（body X 在 NED 的单位向量）上的投影。
            // R = Rz(yaw)·Ry(pitch)·Rx(roll)，e_x 经旋转后与 roll 无关：
            //   forward = (cosψ·cosθ, sinψ·cosθ, −sinθ)
            const double cyaw = std::cos(snapshot.yaw_rad);
            const double syaw = std::sin(snapshot.yaw_rad);
            const double cpitch = std::cos(snapshot.pitch_rad);
            const double spitch = std::sin(snapshot.pitch_rad);
            const double forward_speed = tg_vn * (cyaw * cpitch) +
                                         tg_ve * (syaw * cpitch) +
                                         tg_vd * (-spitch);
            if (std::isfinite(forward_speed)) {
                out.range_feedforward_mps = Clamp(
                    ff_cfg.range_gain * forward_speed,
                    -cfg_.distance.retreat_velocity_limit_mps,
                    cfg_.distance.approach_velocity_limit_mps);
            }
        }
    }

    // ---- ⑦ 水平航向通道（§4.2：PI + 前馈 → slew → 角速度限幅） ----
    if (cfg_.heading.mode == HeadingMode::kRate) {
        // 速率式：NED 相对方位角 → 偏航角速度指令，先变化率限幅再角速度限幅
        // （FR-033）。integral_gain=0 时退化为纯 P（gain×β_rel）+ 航向前馈。
        const double target_rate =
            yaw_pid_.Update(beta_rel_deg, dt_s) + out.heading_feedforward_dps;
        const double slewed = yaw_rate_limiter_.Limit(target_rate, dt_s);
        out.yaw_rate_dps = Clamp(slewed, -cfg_.heading.yaw_rate_limit_dps,
                                 cfg_.heading.yaw_rate_limit_dps);
        // 速率式通道恒有效：对准后 yaw_rate_dps=0 是“显式保持航向”，
        // 必须由有效位表达，不能靠数值非零推断。
        out.yaw_rate_valid = true;
    } else {
        // 位置式：只用 β_rel（无旧像素前馈）。输出是绝对 NED 航向 =
        // 当前航向 + 限幅修正量，回绕 [-180, 180)；姿态已通过超龄校验。
        const double target_yaw = cfg_.heading.gain * beta_rel_deg;
        const double correction_deg = yaw_deg_limiter_.Limit(target_yaw, dt_s);
        out.yaw_deg = WrapDeg180(snapshot.yaw_rad * kRadToDeg + correction_deg);
        // 位置式通道恒有效：yaw_deg=0°（正北）同样必须生效。
        out.yaw_valid = true;
    }

    // ---- ⑧ 垂直速度通道（§5：统一速度支路，仅测距有效时） ----
    // 符号约定：α 下正（目标偏低）→ NED 下正 → vz 为正（下降趋近目标高度）。
    // 无可靠测距（range_valid=false）时冻结高度（vz=0）并清 PID/slew 状态，
    // 避免目标在上方时持续爬升；航向通道仍继续工作以保持镜头对准目标。
    if (!range_available) {
        vz_pid_.Reset();
        vz_limiter_.Reset(0.0);
        out.vz_mps = 0.0;
    } else {
        const double vz_target =
            vz_pid_.Update(alpha_deg, dt_s) + out.vertical_feedforward_mps;
        const double slewed = vz_limiter_.Limit(vz_target, dt_s);  // 加速度限幅（§8）
        out.vz_mps = Clamp(slewed, -cfg_.vertical.vz_limit_mps,
                           cfg_.vertical.vz_limit_mps);
    }

    // ---- ⑨ 距离通道（§6.2） ----
    // 前向距离由估计器在输出时刻给出（机体 X 在 NED 的投影）。无效时冻结
    // 前向速度（vx=0）并清 PID/slew 状态；不再有 no_distance_action 分支。
    if (!range_available) {
        distance_pid_.Reset();
        vx_limiter_.Reset(0.0);
        out.vx_mps = 0.0;
    } else {
        // Δd = forward_range − d_exp：d > d_exp 前向接近，d < d_exp 减速/后退。
        const double delta_d = target.forward_range_m - cfg_.distance.d_exp_m;
        // 制动包络（含执行机构速度滞后）：v²/(2·ax) + v·t_lag ≤ |Δd|
        //   → v ≤ −ax·t_lag + √((ax·t_lag)² + 2·ax·|Δd|)
        // 与 P 增益是两条独立防线：远距放行、近端强制收敛。先按包络与速度
        // 上限钳位再送入加速度限幅器，防止 vx_limiter_ 状态卷绕超限。
        // 2026-12-30：包络作为运行期动态限幅直接传给 PID（而非 PID 后再
        // Clamp），使 anti-windup 与输出钳位都感知包络——否则包络外钳位时
        // 积分持续风饱和，距离反向后旧积分仍把输出顶在正向（不后退）。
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
        // 距离 PID 只负责相对误差（含制动包络）；目标前向速度前馈在包络外
        // 单独叠加，再经非对称速度硬限幅与加速度限幅。
        const double vx_pid =
            distance_pid_.Update(delta_d, dt_s, -retreat_cap, forward_cap);
        const double vx_raw = Clamp(
            vx_pid + out.range_feedforward_mps,
            -cfg_.distance.retreat_velocity_limit_mps,
            cfg_.distance.approach_velocity_limit_mps);
        // 本拍误差与三项分解（整定 CSV 用）；output 在最终下发改写。
        out.distance_pid_terms = distance_pid_.LastTerms();
        const double slewed = vx_limiter_.Limit(vx_raw, dt_s);  // 加速度限幅（§8）
        // 制动包络已在 vx_raw 处生效；slew 之后仅保留硬速度边界。
        out.vx_mps = Clamp(slewed, -cfg_.distance.retreat_velocity_limit_mps,
                           cfg_.distance.approach_velocity_limit_mps);
        out.distance_pid_terms.output = out.vx_mps;  // 最终下发值（含 slew）
    }

    // ---- ⑩ 机体系 → 局部 NED 旋转（§2.3） ----
    // 各通道限幅均在机体系完成（旋转为正交变换，合速度不变，限幅约束不被
    // 破坏）；输出端随快照航向旋转为北/东/地，与 MAV_FRAME_LOCAL_NED 一致。
    // 姿态已通过超龄校验，yaw_rad 可用；vy 机体系恒 0。
    RotateBodyToNed(out.vx_mps, out.vy_mps, out.vz_mps, snapshot.yaw_rad);

    out.valid = true;
    return FinishAndLog(out.coast_active ? "Coast/估计预测跟踪" : "正常跟踪");
}

void TrackingControlLaw::ResetInternalControllers() {
    distance_pid_.Reset();
    yaw_pid_.Reset();
    vz_pid_.Reset();
    yaw_deg_limiter_.Reset();
    yaw_rate_limiter_.Reset();
    vx_limiter_.Reset();
    vz_limiter_.Reset();
}

void TrackingControlLaw::Reset() {
    // 停止视觉闭环时清全部状态（§6.4）
    ResetInternalControllers();
    last_now_ms_ = 0;
    last_mode_ = ControlMode::kDegradedHold;
}

}  // namespace drone::control
