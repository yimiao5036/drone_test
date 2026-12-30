#pragma once

// =============================================================================
// visual_response_simulation_harness.h —— 30Hz 视觉跟踪闭环确定性仿真夹具
//
// 目的：在不依赖本机时钟、不启动线程的前提下，把生产链路
//   RelativeTargetEstimator（真实 6 状态 KF）
//     → TrackingControlLaw（真实主控律，含摩擦/限幅/前馈/降级）
//     → ControlIntent（按 VisualHandoverCoordinator::BuildVisualIntent 同构映射）
//     → FlightController（真实限幅流水线、控制权门禁、COAST/高度包线）
//     → 一阶多旋翼速度/偏航动力学
// 串成一个 33ms 固定节拍闭环，用于量化阶跃/机动/噪声/故障注入响应。
//
// 仿真模型假设（与实机差异见测试报告）：
//   1. 相机为水平安装针孔模型（标定内参与生产默认一致），roll/pitch 视为 0
//      （等价于云台稳像或小角度忽略），仅建模偏航角速率动力学；
//   2. PX4 速度内环用一阶滞后 τ + 加速度硬限幅近似，偏航角速率同为
//      一阶滞后 + 角加速度限幅；
//   3. 视觉帧 30Hz 与控制器同拍，采集时刻 capture = now - latency；
//      attitude/velocity 历史以 33ms 采样存储，估计器自行按采集时刻插值；
//   4. 目标真值由解析轨迹给出（可含位置/速度阶跃与正弦机动）；
//   5. 无新 setpoint（控制器 IDLE 停发）按“速度为 0 的悬停指令”处理，
//      即忽略 PX4 offboard 失链 failsafe（仿真时长内足以覆盖恢复段）。
//
// 本文件仅被 tests/control 下自建仿真测试包含，不参与生产构建。
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "common/topic.h"
#include "common/types.h"
#include "communication/px4_link.h"
#include "config/config.h"
#include "control/flight_controller.h"
#include "control/relative_target_estimator.h"
#include "control/staleness_checker.h"
#include "control/tracking_control_law.h"
#include "control/tracking_config.h"

namespace drone::control::visual_sim {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

inline double WrapRad(double rad) {
    return std::atan2(std::sin(rad), std::cos(rad));
}

inline double WrapDeg180(double deg) {
    double d = std::fmod(deg + 180.0, 360.0);
    if (d < 0.0) {
        d += 360.0;
    }
    return d - 180.0;
}

inline double ClampValue(double v, double lo, double hi) {
    return std::min(std::max(v, lo), hi);
}

/// 目标真值（局部 NED，位置 + 速度）。
struct TargetState {
    double n = 0.0;
    double e = 0.0;
    double d = 0.0;   // 向下为正；目标在地面以上为负
    double vn = 0.0;
    double ve = 0.0;
    double vd = 0.0;
};

using TargetFunction = std::function<TargetState(double t_s)>;

/// 视觉/测距/姿态故障注入模式。
enum class VisualMode : std::uint8_t {
    kReal = 0,       ///< 正常实测帧（目标出视场时本拍自动变 LOST）
    kPredicted = 1,  ///< OC-SORT Coast 预测帧（is_predicted=true，帧序号不推进）
    kLost = 2,       ///< 明确 LOST（visual_locked=false → 零速刹车）
    kSilent = 3,     ///< 整条视觉流静默（完全不发布新状态，触发流超龄）
};

struct FaultState {
    VisualMode visual = VisualMode::kReal;
    bool range_valid = true;       ///< false = 本拍双目测距无效（LOS-only）
    bool attitude_fresh = true;    ///< false = 冻结姿态时间戳（姿态超龄注入）
};

using FaultFunction = std::function<FaultState(double t_s)>;

/// 仿真配置：真实控制配置 + 物理/传感器假设参数。
struct SimConfig {
    TrackingConfig tracking;                  ///< 生产视觉跟踪配置（值拷贝）
    config::FlightControllerConfig controller;  ///< 生产飞行控制器配置

    std::uint64_t start_time_ms = 10000;  ///< 单调时钟起点（避免 0 时间戳）
    std::uint64_t dt_ms = 33;             ///< 固定节拍（生产 30Hz → 33ms）

    // ---- 初始真值 ----
    double own_n_m = 0.0;
    double own_e_m = 0.0;
    double own_d_m = -5.0;  ///< NED 下负 = 海拔 5m
    double own_yaw_rad = 0.0;

    // ---- 多旋翼一阶动力学假设 ----
    double tau_xy_s = 0.15;          ///< 水平速度环一阶时间常数
    double tau_z_s = 0.20;           ///< 垂直速度环一阶时间常数
    double tau_yaw_s = 0.15;         ///< 偏航角速率一阶时间常数
    double accel_xy_max_mps2 = 6.0;  ///< PX4 内环可实现的水平加速度上限
    double accel_z_max_mps2 = 4.0;   ///< 垂直加速度上限
    double yaw_accel_max_dps2 = 120.0;  ///< 偏航角加速度上限（deg/s^2）

    // ---- 视觉/双目测量模型 ----
    double capture_latency_ms = 50.0;  ///< 采集时刻 → 控制时刻的链路延迟
    double pixel_sigma_px = 0.8;       ///< 像素中心高斯噪声 σ
    double range_sigma_floor_m = 0.05;  ///< 测距噪声下限
    double range_sigma_ratio = 0.02;    ///< 测距噪声 = ratio × 前向距离
    double outlier_prob = 0.0;          ///< 单帧野值概率（只注入孤立野值）
    double pixel_outlier_px = 250.0;    ///< 像素野值基础幅度
    double range_outlier_m = 3.0;       ///< 测距野值幅度
    std::uint32_t seed = 20261230;      ///< 固定随机种子（确定性）
    bool fov_gate = true;               ///< 出视场则本拍无实测（真实相机 FOV）
    /// 双目测距到达延迟（控制拍数）：0=与视觉同拍到达；1=视觉 N 在拍 k 到达、
    /// 距离 N 在拍 k+1 才到达（下一拍视觉已是 N+1）——用于复现异步到达路径。
    int distance_delay_ticks = 0;
    /// 延迟仅在该时间窗内生效（秒）；默认始终生效（start < 0）。
    double distance_delay_start_s = -1.0;
    double distance_delay_end_s = 1.0e9;
};

/// 生产视觉跟踪配置镜像（与 config/config.json + tracking_config.h 缺省一致，
/// 仅测试内使用；任何生产配置修改都需同步更新此处，否则本仿真对比失真）。
/// 2026-12-30 生产落盘：heading.gain=1.2、distance.velocity_lag_s=0.2、
/// accel_limit.az_mps2=3.0；distance.ki=0.25 / integral_limit=6.0 保持
/// （主代理为避免违反现有配置积分权限不变量而暂不调整）。
/// relative_estimator 新增字段：range_bind_wait_ms=100、max_velocity_std_mps=1.0
/// （与 config.json 显式值一致）。
inline TrackingConfig MakeProductionTrackingConfig() {
    TrackingConfig cfg;
    cfg.control.frequency_hz = 30.0;
    cfg.control.visual_stale_ms = 200;
    cfg.control.distance_stale_ms = 500;
    cfg.control.attitude_stale_ms = 300;
    cfg.feedforward.enabled = true;
    cfg.feedforward.heading_gain = 1.0;
    cfg.feedforward.vertical_gain = 1.0;
    cfg.feedforward.range_gain = 1.0;
    cfg.camera.image_width = 1280;
    cfg.camera.image_height = 720;
    cfg.camera.fx_px = 1006.59;   // stereo_rectify_uvc_1280x720.json K_ref
    cfg.camera.fy_px = 1006.07;
    cfg.camera.cx_px = 674.76;
    cfg.camera.cy_px = 526.70;
    cfg.heading.mode = HeadingMode::kRate;
    cfg.heading.gain = 1.2;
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
    cfg.distance.velocity_lag_s = 0.2;  // 2026-12-30 生产落盘（制动包络计入滞后）
    cfg.distance.approach_velocity_limit_mps = 10.0;
    cfg.distance.retreat_velocity_limit_mps = 1.0;
    cfg.accel_limit.ax_mps2 = 3.0;
    cfg.accel_limit.ay_mps2 = 2.0;
    cfg.accel_limit.az_mps2 = 3.0;      // 2026-12-30 生产落盘（修复垂直 FOV 丢锁）
    cfg.relative_estimator.max_coast_ms = 250;
    cfg.relative_estimator.max_range_coast_ms = 250;
    cfg.relative_estimator.range_bind_wait_ms = 100;  // 视觉先到/测距后到的配对宽限
    cfg.relative_estimator.max_position_std_m = 1.0;
    cfg.relative_estimator.max_forward_std_m = 0.5;
    cfg.relative_estimator.max_velocity_std_mps = 1.0;  // 取头文件缺省=生产缺省
    cfg.relative_estimator.process_accel_std_mps2 = 8.0;
    cfg.relative_estimator.los_angle_std_rad = 0.01;
    cfg.relative_estimator.range_sigma_floor_m = 0.05;
    cfg.relative_estimator.range_sigma_ratio = 0.02;
    cfg.relative_estimator.measurement_gate_chi2 = 16.266;
    cfg.relative_estimator.init_confirm_frames = 3;
    cfg.relative_estimator.init_max_step_m = 0.8;
    cfg.relative_estimator.reset_confirm_frames = 4;
    cfg.relative_estimator.reset_max_step_m = 1.0;
    cfg.relative_estimator.min_range_m = 0.3;
    cfg.relative_estimator.max_range_m = 20.0;
    cfg.relative_estimator.min_forward_m = 0.2;
    cfg.relative_estimator.max_target_speed_mps = 20.0;
    return cfg;
}

/// 生产飞行控制器配置镜像（config/config.json controller 段）。
inline config::FlightControllerConfig MakeProductionControllerConfig() {
    config::FlightControllerConfig cfg;
    cfg.period = std::chrono::milliseconds(33);
    cfg.max_speed_mps = 10.0;
    cfg.max_accel_mps2 = 3.0;
    cfg.max_feedforward_mps = 10.0;      // 省略时派生 = max_speed_mps
    cfg.position_guide_speed_mps = 10.0;  // 省略时派生 = max_speed_mps
    cfg.position_guide_vz_mps = 1.5;
    cfg.enable_position_velocity_feedforward = true;
    cfg.velocity_altitude_guard_enabled = true;
    cfg.velocity_altitude_max_above_takeoff_m = 25.0;
    cfg.velocity_altitude_min_above_takeoff_m = 0.5;
    cfg.velocity_altitude_margin_m = 0.5;
    cfg.velocity_altitude_brake_fraction = 0.5;
    cfg.velocity_altitude_response_lag_s = 0.2;
    cfg.intent_timeout = std::chrono::milliseconds(300);
    cfg.coast_timeout = std::chrono::milliseconds(1000);
    return cfg;
}

/// 基础仿真配置：生产配置 + 默认物理/测量假设（各场景可覆盖）。
inline SimConfig MakeProductionSimConfig() {
    SimConfig cfg;
    cfg.tracking = MakeProductionTrackingConfig();
    cfg.controller = MakeProductionControllerConfig();
    return cfg;
}

/// 可复现场景：配置 + 目标真值轨迹 + 故障注入时间表 + 时长。
struct Scenario {
    std::string name;
    SimConfig sim;
    TargetFunction target;
    FaultFunction fault;
    double duration_s = 25.0;
};

namespace scenario_detail {
inline TargetState Static(double n, double e, double d) {
    TargetState s;
    s.n = n;
    s.e = e;
    s.d = d;
    return s;
}
}  // namespace scenario_detail

/// 接近段基线：目标静止在正前方 6m、同高（d_exp=2m，闭合 4m）。
inline Scenario MakeApproachScenario() {
    Scenario s;
    s.name = "approach_6to2m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.duration_s = 25.0;
    return s;
}

/// 远距横向位置阶跃：目标初始 10m 正前方，t=1s 横向跳变 +3m（≈17°方位阶跃，
/// 触发估计器连续 4 帧重置流程与航向环响应）。
inline Scenario MakeLateralStepFarScenario() {
    Scenario s;
    s.name = "lateral_step_3m_at_10m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(10.0, t >= 1.0 ? 3.0 : 0.0, -5.0);
    };
    s.duration_s = 25.0;
    return s;
}

/// 近距横向位置阶跃：目标初始 2m 正前方并已稳态；t=12s 横向跳变 +1m
/// （≈26.6°方位阶跃，仍在水平 FOV 内）。
inline Scenario MakeLateralStepCloseScenario() {
    Scenario s;
    s.name = "lateral_step_1m_at_2m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(2.0, t >= 12.0 ? 1.0 : 0.0, -5.0);
    };
    s.duration_s = 24.0;
    return s;
}

/// 远距垂直位置阶跃：目标初始 8m 正前方，t=1s 下沉 1m（初始 α≈7°），
/// 随后在接近过程中由垂直通道追平（初始下缘 FOV 仅 10.8°）。
inline Scenario MakeVerticalStepScenario() {
    Scenario s;
    s.name = "vertical_step_1m_at_8m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(8.0, 0.0, t >= 1.0 ? -4.0 : -5.0);
    };
    s.duration_s = 25.0;
    return s;
}

/// 远距垂直位置小幅阶跃：目标初始 8m 正前方，t=1s 下沉 0.4m（初始 α≈2.9°），
/// 生产垂直通道可闭环收敛的对照工况。
inline Scenario MakeVerticalStepSmallScenario() {
    Scenario s;
    s.name = "vertical_step_0.4m_at_8m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(8.0, 0.0, t >= 1.0 ? -4.6 : -5.0);
    };
    s.duration_s = 25.0;
    return s;
}

/// 近距垂直位置阶跃：目标初始 2m 正前方并已稳态；t=12s 下沉 0.35m
/// （≈9.9°，刚好落在画面下缘 10.8° 权限内）。
inline Scenario MakeVerticalStepCloseScenario() {
    Scenario s;
    s.name = "vertical_step_0.35m_at_2m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(2.0, 0.0, t >= 12.0 ? -4.65 : -5.0);
    };
    s.duration_s = 24.0;
    return s;
}

/// 距离外扩阶跃：已稳态 2m，t=12s 目标后退 2m 到 4m（重新接近）。
inline Scenario MakeDistanceStepOutScenario() {
    Scenario s;
    s.name = "distance_step_out_2m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(t >= 12.0 ? 4.0 : 2.0, 0.0, -5.0);
    };
    s.duration_s = 24.0;
    return s;
}

/// 距离内缩阶跃：已稳态 2m，t=12s 目标靠近 0.5m 到 1.5m（后退通道，限速 1m/s）。
inline Scenario MakeDistanceStepInScenario() {
    Scenario s;
    s.name = "distance_step_in_0.5m";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        return scenario_detail::Static(t >= 12.0 ? 1.5 : 2.0, 0.0, -5.0);
    };
    s.duration_s = 22.0;
    return s;
}

/// 匀速横移目标：初始 8m 正前方，t=1s 起向东 1.5m/s 匀速横移（逼近后形成
/// 追尾平行段；近距视线角速率可达 ~40°/s，考验航向 PI+前馈与 60dps 限幅）。
inline Scenario MakeLateralVelocityScenario() {
    Scenario s;
    s.name = "lateral_velocity_1.5mps";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        TargetState st = scenario_detail::Static(8.0, 0.0, -5.0);
        if (t > 1.0) {
            const double dt = t - 1.0;
            st.e = 1.5 * dt;
            st.ve = 1.5;
        }
        return st;
    };
    s.duration_s = 22.0;
    return s;
}

/// 匀速下降目标：初始 6m 正前方，t=1s 起以 0.3m/s 下降 8s（共 2.4m），
/// 验证垂直前馈（不触发 1m 最低高度包线）。
inline Scenario MakeVerticalVelocityScenario() {
    Scenario s;
    s.name = "vertical_velocity_0.3mps";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        TargetState st = scenario_detail::Static(6.0, 0.0, -5.0);
        if (t > 1.0 && t < 9.0) {
            const double dt = t - 1.0;
            st.d = -5.0 - 0.3 * dt;
            st.vd = 0.3;
        } else if (t >= 9.0) {
            st.d = -7.4;
        }
        return st;
    };
    s.duration_s = 20.0;
    return s;
}

/// 三轴中等正弦机动（保持在固定相机 FOV 内）：横向 ±0.5m@0.25Hz、
/// 垂直 ±0.2m@0.2Hz、距离 ±0.5m@0.15Hz。
inline Scenario MakeSineManeuverScenario() {
    Scenario s;
    s.name = "sine_maneuver_3axis_moderate";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        TargetState st = scenario_detail::Static(6.0, 0.0, -5.0);
        if (t > 1.0) {
            const double dt = t - 1.0;
            st.e = 0.5 * std::sin(2.0 * kPi * 0.25 * dt);
            st.ve = 0.5 * 2.0 * kPi * 0.25 * std::cos(2.0 * kPi * 0.25 * dt);
            st.d = -5.0 + 0.2 * std::sin(2.0 * kPi * 0.20 * dt);
            st.vd = 0.2 * 2.0 * kPi * 0.20 * std::cos(2.0 * kPi * 0.20 * dt);
            st.n += 0.5 * std::sin(2.0 * kPi * 0.15 * dt);
            st.vn = 0.5 * 2.0 * kPi * 0.15 * std::cos(2.0 * kPi * 0.15 * dt);
        }
        return st;
    };
    s.duration_s = 28.0;
    return s;
}

/// 三轴激进正弦机动（超出固定相机 FOV 余量的压力工况）：横向 ±1.0m@0.3Hz、
/// 垂直 ±0.4m@0.25Hz、距离 ±0.8m@0.2Hz。用于验证失锁后的安全退化与可恢复性，
/// 不要求保持锁定。
inline Scenario MakeAggressiveSineScenario() {
    Scenario s;
    s.name = "sine_maneuver_3axis_aggressive";
    s.sim = MakeProductionSimConfig();
    s.target = [](double t) {
        TargetState st = scenario_detail::Static(6.0, 0.0, -5.0);
        if (t > 1.0) {
            const double dt = t - 1.0;
            st.e = 1.0 * std::sin(2.0 * kPi * 0.30 * dt);
            st.ve = 1.0 * 2.0 * kPi * 0.30 * std::cos(2.0 * kPi * 0.30 * dt);
            st.d = -5.0 + 0.4 * std::sin(2.0 * kPi * 0.25 * dt);
            st.vd = 0.4 * 2.0 * kPi * 0.25 * std::cos(2.0 * kPi * 0.25 * dt);
            st.n += 0.8 * std::sin(2.0 * kPi * 0.20 * dt);
            st.vn = 0.8 * 2.0 * kPi * 0.20 * std::cos(2.0 * kPi * 0.20 * dt);
        }
        return st;
    };
    s.duration_s = 20.0;
    return s;
}

/// 相机 LOS 噪声 + 孤立野值：静态目标 6m，像素 σ=1.0px、3% 帧野值
/// （像素 250px 级或测距 3m 级，单帧孤立）。期望 NIS 门控拒绝且不触发 reset。
inline Scenario MakeNoiseOutlierScenario() {
    Scenario s;
    s.name = "noise_outlier_3pct";
    s.sim = MakeProductionSimConfig();
    s.sim.pixel_sigma_px = 1.0;
    s.sim.outlier_prob = 0.03;
    s.sim.seed = 777;
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.duration_s = 25.0;
    return s;
}

/// 双目测距间歇缺失：t∈[12,13.2)s 无有效测距（视觉帧仍为 LOCKED 实测），
/// 验证 LOS-only → range_valid=false 冻结前向/垂直 → 不确定性超限 Invalid。
inline Scenario MakeRangeOutageScenario() {
    Scenario s;
    s.name = "range_outage_1.2s";
    s.sim = MakeProductionSimConfig();
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.fault = [](double t) {
        FaultState f;
        f.range_valid = !(t >= 12.0 && t < 13.2);
        return f;
    };
    s.duration_s = 20.0;
    return s;
}

/// 视觉短时丢失（OC-SORT 预测帧）：t∈[12,12.6)s 只发 is_predicted 帧。
inline Scenario MakeVisionPredictedLossScenario() {
    Scenario s;
    s.name = "vision_predicted_loss_0.6s";
    s.sim = MakeProductionSimConfig();
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.fault = [](double t) {
        FaultState f;
        if (t >= 12.0 && t < 12.6) {
            f.visual = VisualMode::kPredicted;
        }
        return f;
    };
    s.duration_s = 20.0;
    return s;
}

/// 视觉流静默 1.2s：完全不发布新状态，验证流超龄（200ms）→ 降级 → 恢复。
inline Scenario MakeVisionSilentLossScenario() {
    Scenario s;
    s.name = "vision_silent_loss_1.2s";
    s.sim = MakeProductionSimConfig();
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.fault = [](double t) {
        FaultState f;
        if (t >= 12.0 && t < 13.2) {
            f.visual = VisualMode::kSilent;
        }
        return f;
    };
    s.duration_s = 20.0;
    return s;
}

/// 姿态时间戳冻结 0.6s：验证姿态超龄（300ms）→ DegradedHold → 恢复。
inline Scenario MakeAttitudeStaleScenario() {
    Scenario s;
    s.name = "attitude_stale_0.6s";
    s.sim = MakeProductionSimConfig();
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.fault = [](double t) {
        FaultState f;
        if (t >= 12.0 && t < 12.6) {
            f.attitude_fresh = false;
        }
        return f;
    };
    s.duration_s = 20.0;
    return s;
}

/// 长时稳定性：静态目标 6m，含默认噪声，运行 120s（3600 拍）。
inline Scenario MakeLongStabilityScenario() {
    Scenario s;
    s.name = "long_stability_120s";
    s.sim = MakeProductionSimConfig();
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.duration_s = 120.0;
    return s;
}

/// 异步到达（重点候选 bug）：视觉帧 N 在控制拍 k 到达，同帧距离 N 延迟 1 拍
/// 在 k+1 才到达（此时视觉输入已是 N+1）。验证估计器是否因先走 LOS-only 并推进
/// last_frame_sequence_、随后同帧完整测距被去重而永远吃不到完整测量。
inline Scenario MakeAsyncDistanceScenario() {
    Scenario s;
    s.name = "async_distance_delay_1tick";
    s.sim = MakeProductionSimConfig();
    s.sim.distance_delay_ticks = 1;
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.duration_s = 20.0;
    return s;
}

/// 异步到达 2 拍：距离 N 与视觉 N+2 同拍到达。
inline Scenario MakeAsyncDistanceTwoTicksScenario() {
    Scenario s;
    s.name = "async_distance_delay_2ticks";
    s.sim = MakeProductionSimConfig();
    s.sim.distance_delay_ticks = 2;
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.duration_s = 20.0;
    return s;
}

/// 异步到达窗口：先正常对齐跟踪到 2m 稳态，t∈[12,14)s 距离固定晚 1 拍到达，
/// 之后恢复同拍对齐——验证已初始化轨道在异步窗口内是否丢完整测量，以及恢复行为。
inline Scenario MakeAsyncDistanceWindowScenario() {
    Scenario s;
    s.name = "async_distance_window_12to14s";
    s.sim = MakeProductionSimConfig();
    s.sim.distance_delay_ticks = 1;
    s.sim.distance_delay_start_s = 12.0;
    s.sim.distance_delay_end_s = 14.0;
    s.target = [](double) { return scenario_detail::Static(6.0, 0.0, -5.0); };
    s.duration_s = 22.0;
    return s;
}

/// 每拍闭环记录（含真值误差、估计器/控制律/控制器状态），供指标后处理。
struct TickRecord {
    std::uint64_t now_ms = 0;
    double t_s = 0.0;

    // ---- 自机真值 ----
    double own_n = 0.0;
    double own_e = 0.0;
    double own_d = 0.0;
    double own_vn = 0.0;
    double own_ve = 0.0;
    double own_vd = 0.0;
    double own_yaw_rad = 0.0;
    double own_yaw_rate_dps = 0.0;

    // ---- 目标真值与相对真值误差（投影到自机机体系）----
    double target_n = 0.0;
    double target_e = 0.0;
    double target_d = 0.0;
    double rel_n = 0.0;
    double rel_e = 0.0;
    double rel_d = 0.0;
    double lat_err_m = 0.0;      ///< 目标在机体右向的横向偏差（理想 0）
    double fwd_err_m = 0.0;      ///< 目标在机体前向的距离（距离通道目标 d_exp）
    double vert_err_m = 0.0;     ///< 目标相对自机的 NED 垂直偏差（理想 0）
    double heading_err_deg = 0.0;  ///< 真值 LOS 相对机头的方位角（理想 0）

    // ---- 控制律输出（ControlOutput；速度还原到机体系前向/右向，vz 为 NED 下正）----
    bool law_valid = false;
    ControlMode mode = ControlMode::kDegradedHold;
    DegradedReason degraded_reason = DegradedReason::kNone;
    double cmd_vx_mps = 0.0;       ///< 机体系前向速度指令（由 NED 输出还原）
    double cmd_vy_mps = 0.0;       ///< 机体系右向速度指令（应恒 ≈ 0）
    double cmd_vz_mps = 0.0;       ///< NED 下正（= 机体系下向）
    double cmd_yaw_rate_dps = 0.0;
    bool coast_active = false;
    double beta_rel_deg = 0.0;
    double alpha_deg = 0.0;

    // ---- FlightController 实际下发 setpoint ----
    bool fc_setpoint_valid = false;
    double fc_vx_mps = 0.0;   ///< NED 北
    double fc_vy_mps = 0.0;   ///< NED 东
    double fc_vz_mps = 0.0;   ///< NED 下
    double fc_speed_mps = 0.0;
    double fc_vx_body_mps = 0.0;  ///< 机体系前向分量（诊断）
    double fc_yaw_rate_dps = 0.0;
    bool fc_use_yaw = false;
    bool fc_use_yaw_rate = false;
    ControlAuthority authority = ControlAuthority::kIdle;

    // ---- 估计器输出与诊断 ----
    RelativeEstimateState est_state = RelativeEstimateState::kUninitialized;
    bool est_position_valid = false;
    bool est_range_valid = false;
    bool est_coasting = false;
    bool est_target_velocity_valid = false;
    double est_n = 0.0;
    double est_e = 0.0;
    double est_d = 0.0;
    double est_forward_range_m = 0.0;
    double est_slant_range_m = 0.0;
    double est_forward_std_m = 0.0;
    double est_pos_std_max_m = 0.0;
    double est_vel_std_max_m = 0.0;
    double est_last_nis = 0.0;
    std::uint32_t est_reset_count = 0;
    std::uint32_t est_reject_count = 0;
    std::uint32_t est_accepted_full_count = 0;
    std::uint32_t est_accepted_bearing_count = 0;
    std::int64_t est_measurement_age_ms = -1;
    std::int64_t est_range_age_ms = -1;

    // ---- 控制快照/视觉链路状态 ----
    bool visual_locked = false;
    bool visual_predicted = false;
    bool visual_stream_stale = false;
    VisualMode visual_mode = VisualMode::kReal;
    bool visual_real_detected = false;

    // ---- 距离 PID 分解（整定诊断）----
    bool pid_valid = false;
    double pid_error = 0.0;
    double pid_p_term = 0.0;
    double pid_i_term = 0.0;
    double pid_d_term = 0.0;
    double pid_integral = 0.0;
    double pid_output = 0.0;
    double ff_heading_dps = 0.0;
    double ff_vertical_mps = 0.0;
    double ff_range_mps = 0.0;
};

/// PX4 链路只读快照 mock（与 visual_safety_closed_loop_test 同构）。
class SimPx4Link final : public communication::IPx4Link {
public:
    bool Start() override { return true; }
    void Stop() override {}
    bool IsRunning() const override { return true; }
    bool IsConnected() const override { return true; }
    void SetInput(common::Topic<common::Px4Setpoint>&) override {}
    common::Topic<common::FlightStateSnapshot>& StateOutput() override {
        return state_topic_;
    }
    common::FlightStateSnapshot LatestState() const override { return state_; }
    std::uint64_t SetpointSendCount() const override { return 0; }
    std::uint64_t ReceiveCount() const override { return 0; }
    std::uint64_t ErrorCount() const override { return 0; }
    bool SendCommand(std::uint16_t, float, float, float, float, float, float,
                     float) override {
        return true;
    }
    std::uint64_t AckMatchCount() const override { return 0; }
    std::uint64_t AckTimeoutCount() const override { return 0; }
    common::CommandAckStatus AckStatus() const override { return {}; }
    void CancelPendingCommands() override {}

    void SetState(const common::FlightStateSnapshot& s) { state_ = s; }

private:
    common::Topic<common::FlightStateSnapshot> state_topic_;
    common::FlightStateSnapshot state_{};
};

/// 30Hz 闭环仿真器。
class VisualResponseSimulation {
public:
    VisualResponseSimulation(SimConfig cfg, TargetFunction target,
                             FaultFunction fault = FaultFunction{})
        : cfg_(std::move(cfg)),
          target_(std::move(target)),
          fault_(std::move(fault)),
          law_(cfg_.tracking),
          estimator_(cfg_.tracking.camera, cfg_.tracking.relative_estimator),
          controller_(cfg_.controller) {
        controller_.SetInput(intents_);
        controller_.SetPx4LinkSource(&px4_link_);
        sub_ = controller_.SetpointOutput().Subscribe(64);
        controller_.TestForceAuthority(ControlAuthority::kActive);
        own_n_ = cfg_.own_n_m;
        own_e_ = cfg_.own_e_m;
        own_d_ = cfg_.own_d_m;
        yaw_rad_ = cfg_.own_yaw_rad;
        rng_.seed(cfg_.seed);
        attitude_time_ms_ = cfg_.start_time_ms;
    }

    /// 按固定节拍推进 duration_s 秒（0ms 真实时间依赖）。
    void Run(double duration_s) {
        const int ticks = static_cast<int>(std::llround(
            duration_s * 1000.0 / static_cast<double>(cfg_.dt_ms)));
        for (int k = 0; k < ticks; ++k) {
            Step(k);
        }
    }

    const std::vector<TickRecord>& Records() const { return records_; }
    const SimConfig& Config() const { return cfg_; }

private:
    struct OwnSample {
        std::uint64_t time_ms = 0;
        double n = 0.0;
        double e = 0.0;
        double d = 0.0;
        double yaw_rad = 0.0;
    };

    struct Measurement {
        bool detected = false;
        std::uint64_t capture_ms = 0;
        double px = 0.0;
        double py = 0.0;
        double forward_m = 0.0;
        bool range_in_domain = false;
    };

    struct PendingDistance {
        int due_tick = 0;
        common::StereoTargetDistance dist;
    };

    static constexpr int kTrackId = 1;

    double Gaussian(double sigma) {
        if (!(sigma > 0.0)) {
            return 0.0;
        }
        std::normal_distribution<double> dist(0.0, sigma);
        return dist(rng_);
    }

    double Uniform01() {
        std::uniform_real_distribution<double> dist(0.0, 1.0);
        return dist(rng_);
    }

    OwnSample OwnAt(std::uint64_t time_ms) const {
        if (history_.empty()) {
            return {time_ms, own_n_, own_e_, own_d_, yaw_rad_};
        }
        if (time_ms <= history_.front().time_ms) {
            OwnSample s = history_.front();
            s.time_ms = time_ms;
            return s;
        }
        if (time_ms >= history_.back().time_ms) {
            OwnSample s = history_.back();
            s.time_ms = time_ms;
            return s;
        }
        for (std::size_t i = history_.size(); i > 0; --i) {
            const OwnSample& a = history_[i - 1];
            if (a.time_ms <= time_ms) {
                const OwnSample& b = history_[i];
                const double span =
                    static_cast<double>(b.time_ms - a.time_ms);
                const double w =
                    span > 0.0
                        ? static_cast<double>(time_ms - a.time_ms) / span
                        : 0.0;
                OwnSample s;
                s.time_ms = time_ms;
                s.n = a.n + (b.n - a.n) * w;
                s.e = a.e + (b.e - a.e) * w;
                s.d = a.d + (b.d - a.d) * w;
                s.yaw_rad = WrapRad(a.yaw_rad +
                                    WrapRad(b.yaw_rad - a.yaw_rad) * w);
                return s;
            }
        }
        return history_.front();
    }

    /// 由采集时刻真值 + 相机针孔模型合成像素/前向距离并叠加确定性噪声。
    Measurement Synthesize(std::uint64_t now_ms) {
        Measurement m;
        const double latency = std::max(0.0, cfg_.capture_latency_ms);
        const std::uint64_t lat_ms =
            static_cast<std::uint64_t>(std::llround(latency));
        m.capture_ms = now_ms > lat_ms ? now_ms - lat_ms : 0;
        const double t_cap =
            (static_cast<double>(static_cast<std::int64_t>(m.capture_ms)) -
             static_cast<double>(cfg_.start_time_ms)) /
            1000.0;
        const TargetState target = target_(t_cap);
        const OwnSample own = OwnAt(m.capture_ms);
        const double rel_n = target.n - own.n;
        const double rel_e = target.e - own.e;
        const double rel_d = target.d - own.d;
        const double cy = std::cos(own.yaw_rad);
        const double sy = std::sin(own.yaw_rad);
        // yaw-only 旋转：机体系前/右/下（FRD）。
        const double b_x = cy * rel_n + sy * rel_e;
        const double b_y = -sy * rel_n + cy * rel_e;
        const double b_z = rel_d;
        if (!(b_x > 0.2) || !std::isfinite(b_x) || !std::isfinite(b_y) ||
            !std::isfinite(b_z)) {
            return m;  // 目标在身后/过近：无有效检测
        }
        const TrackingCameraGroupConfig& cam = cfg_.tracking.camera;
        double px = cam.cx_px + cam.fx_px * (b_y / b_x);
        double py = cam.cy_px + cam.fy_px * (b_z / b_x);
        const double sigma_r =
            std::max(cfg_.range_sigma_floor_m, cfg_.range_sigma_ratio * b_x);
        px += Gaussian(cfg_.pixel_sigma_px);
        py += Gaussian(cfg_.pixel_sigma_px);
        double forward = b_x + Gaussian(sigma_r);
        // 孤立野值：单帧像素跳变或测距跳变（确定性 RNG）。
        if (cfg_.outlier_prob > 0.0 && Uniform01() < cfg_.outlier_prob) {
            const double sign = Uniform01() < 0.5 ? -1.0 : 1.0;
            if (Uniform01() < 0.5) {
                px += sign * cfg_.pixel_outlier_px * (0.7 + 0.6 * Uniform01());
                py += sign * 0.5 * cfg_.pixel_outlier_px *
                      (0.7 + 0.6 * Uniform01());
            } else {
                forward += sign * cfg_.range_outlier_m * (0.7 + 0.6 * Uniform01());
            }
        }
        m.px = px;
        m.py = py;
        m.forward_m = forward;
        m.range_in_domain =
            std::isfinite(forward) &&
            forward >= cfg_.tracking.relative_estimator.min_range_m &&
            forward <= cfg_.tracking.relative_estimator.max_range_m;
        if (cfg_.fov_gate &&
            (!(px >= 0.0) || px > static_cast<double>(cam.image_width) ||
             !(py >= 0.0) || py > static_cast<double>(cam.image_height))) {
            return m;  // 出视场：本拍无实测
        }
        m.detected = true;
        return m;
    }

    static void FillVisualFrame(common::VisualTargetStatus& v,
                                std::uint64_t now_ms) {
        v.header.receive_time_ms = now_ms;
        v.header.source_time_ms = now_ms;
        v.header.source_id = 1;
        v.header.health = 1;
        v.frame_width = 1280;
        v.frame_height = 720;
        v.confidence = 0.9f;
        v.bbox_w = 100.0f;
        v.bbox_h = 50.0f;
        v.raw_match_valid = true;
        v.track_id = VisualResponseSimulation::kTrackId;
        v.last_observation_ms = now_ms;
    }

    static void FillDistance(common::StereoTargetDistance& d,
                             std::uint64_t now_ms, std::uint64_t frame_seq,
                             bool valid, double forward_m,
                             bool predicted_reuse) {
        d.header.receive_time_ms = now_ms;
        d.header.source_time_ms = now_ms;
        d.frame_sequence = frame_seq;
        d.track_id = static_cast<std::uint32_t>(VisualResponseSimulation::kTrackId);
        d.valid = valid;
        d.is_predicted_reuse = predicted_reuse;
        d.forward_distance_m =
            valid ? static_cast<float>(forward_m)
                  : std::numeric_limits<float>::quiet_NaN();
        d.slant_range_m = d.forward_distance_m;
        d.bbox_w = 100.0f;
        d.bbox_h = 50.0f;
    }

    bool LatestVisualStreamStale(std::uint64_t now_ms) const {
        if (!has_latest_visual_) {
            return true;
        }
        const common::VisualTargetStatus& v = latest_visual_;
        if (v.state == common::VisualTargetState::kLocked && v.is_predicted &&
            v.last_observation_ms > 0) {
            const std::int64_t coast_max_ms = std::max<std::int64_t>(
                cfg_.tracking.control.visual_stale_ms,
                kVisualCoastMaxFloorMs);
            return StalenessChecker::IsStale(
                       static_cast<std::int64_t>(v.last_observation_ms),
                       static_cast<std::int64_t>(now_ms),
                       cfg_.tracking.control.visual_stale_ms) ||
                   StalenessChecker::IsStale(
                       static_cast<std::int64_t>(v.header.receive_time_ms),
                       static_cast<std::int64_t>(now_ms), coast_max_ms);
        }
        return StalenessChecker::IsStale(
            static_cast<std::int64_t>(v.header.receive_time_ms),
            static_cast<std::int64_t>(now_ms),
            cfg_.tracking.control.visual_stale_ms);
    }

    void Integrate(double dt_s) {
        const auto axis = [&](double v, double cmd, double tau,
                              double accel_max) {
            const double tau_safe = std::max(tau, 1e-3);
            const double a =
                ClampValue((cmd - v) / tau_safe, -accel_max, accel_max);
            return v + a * dt_s;
        };
        const double prev_vn = own_vn_;
        const double prev_ve = own_ve_;
        const double prev_vd = own_vd_;
        own_vn_ = axis(own_vn_, cmd_n_, cfg_.tau_xy_s, cfg_.accel_xy_max_mps2);
        own_ve_ = axis(own_ve_, cmd_e_, cfg_.tau_xy_s, cfg_.accel_xy_max_mps2);
        own_vd_ = axis(own_vd_, cmd_d_, cfg_.tau_z_s, cfg_.accel_z_max_mps2);
        own_n_ += 0.5 * (prev_vn + own_vn_) * dt_s;
        own_e_ += 0.5 * (prev_ve + own_ve_) * dt_s;
        own_d_ += 0.5 * (prev_vd + own_vd_) * dt_s;
        const double prev_yaw_rate = yaw_rate_dps_;
        const double yaw_acc = ClampValue(
            (cmd_yaw_rate_dps_ - yaw_rate_dps_) / std::max(cfg_.tau_yaw_s, 1e-3),
            -cfg_.yaw_accel_max_dps2, cfg_.yaw_accel_max_dps2);
        yaw_rate_dps_ += yaw_acc * dt_s;
        yaw_rad_ = WrapRad(yaw_rad_ + 0.5 * (prev_yaw_rate + yaw_rate_dps_) *
                                           kDegToRad * dt_s);
    }

    void Step(int tick_index) {
        const std::uint64_t now_ms =
            cfg_.start_time_ms +
            static_cast<std::uint64_t>(tick_index) * cfg_.dt_ms;
        const double t_s =
            static_cast<double>(tick_index) * static_cast<double>(cfg_.dt_ms) /
            1000.0;
        const double dt_s = static_cast<double>(cfg_.dt_ms) / 1000.0;
        if (tick_index > 0) {
            Integrate(dt_s);
        }
        // 自身状态历史（供采集时刻插值与估计器自身速度积分）。
        history_.push_back({now_ms, own_n_, own_e_, own_d_, yaw_rad_});
        while (history_.size() > 256) {
            history_.pop_front();
        }

        const FaultState fault = fault_ ? fault_(t_s) : FaultState{};
        if (fault.attitude_fresh) {
            attitude_time_ms_ = now_ms;
        }

        // ---- 飞行状态快照（生产 30Hz 控制拍拿到的 PX4 状态）----
        common::FlightStateSnapshot flight;
        flight.header.receive_time_ms = now_ms;
        flight.connected = true;
        flight.armed = true;
        flight.flight_mode = 6;      // Offboard main mode
        flight.flight_sub_mode = 0;  // Offboard sub mode
        flight.attitude_valid = true;
        flight.attitude_time_valid = true;
        flight.attitude_time_ms = attitude_time_ms_;
        flight.roll_rad = 0.0f;
        flight.pitch_rad = 0.0f;
        flight.yaw_rad = static_cast<float>(yaw_rad_);
        flight.local_position_valid = true;
        flight.local_position_time_valid = true;
        flight.local_position_time_ms = now_ms;
        flight.local_x_m = static_cast<float>(own_n_);
        flight.local_y_m = static_cast<float>(own_e_);
        flight.local_z_m = static_cast<float>(own_d_);
        flight.vx_mps = static_cast<float>(own_vn_);
        flight.vy_mps = static_cast<float>(own_ve_);
        flight.vz_mps = static_cast<float>(own_vd_);
        flight.takeoff_ref_valid = true;
        flight.takeoff_ref_local_z_m = 0.0f;
        flight.home_local_z_valid = true;
        flight.home_local_z_m = 0.0f;
        px4_link_.SetState(flight);

        // ---- 视觉/测距输入 ----
        // 异步到达：先弹出本拍应到达的测距（延迟队列）。
        while (!pending_distances_.empty() &&
               pending_distances_.front().due_tick <= tick_index) {
            latest_distance_ = pending_distances_.front().dist;
            has_latest_distance_ = true;
            pending_distances_.pop_front();
        }
        bool real_detected = false;
        std::optional<common::VisualTargetStatus> visual_input;
        std::optional<common::StereoTargetDistance> distance_input;
        switch (fault.visual) {
            case VisualMode::kReal: {
                const Measurement obs = Synthesize(now_ms);
                common::VisualTargetStatus v;
                FillVisualFrame(v, now_ms);
                v.capture_time_ms = obs.capture_ms;
                v.last_seen_ms = obs.capture_ms;
                common::StereoTargetDistance dist;
                if (obs.detected) {
                    ++frame_seq_;
                    real_detected = true;
                    last_real_capture_ms_ = obs.capture_ms;
                    last_px_ = obs.px;
                    last_py_ = obs.py;
                    last_range_valid_ = fault.range_valid && obs.range_in_domain;
                    last_range_m_ = obs.forward_m;
                    v.state = common::VisualTargetState::kLocked;
                    v.valid = true;
                    v.is_predicted = false;
                    v.frame_sequence = frame_seq_;
                    v.center_pixel_x = static_cast<float>(obs.px);
                    v.center_pixel_y = static_cast<float>(obs.py);
                    FillDistance(dist, now_ms, frame_seq_, last_range_valid_,
                                 obs.forward_m, false);
                    const bool delay_active =
                        cfg_.distance_delay_ticks > 0 &&
                        (cfg_.distance_delay_start_s < 0.0 ||
                         (t_s >= cfg_.distance_delay_start_s &&
                          t_s < cfg_.distance_delay_end_s));
                    if (!delay_active) {
                        latest_distance_ = dist;
                        has_latest_distance_ = true;
                    } else {
                        pending_distances_.push_back(
                            {tick_index + cfg_.distance_delay_ticks, dist});
                    }
                } else {
                    // 目标出视场：视觉监视器丢锁定，本拍无测距。
                    v.state = common::VisualTargetState::kLost;
                    v.valid = false;
                    v.is_predicted = false;
                    v.frame_sequence = frame_seq_;
                    v.center_pixel_x =
                        static_cast<float>(cfg_.tracking.camera.cx_px);
                    v.center_pixel_y =
                        static_cast<float>(cfg_.tracking.camera.cy_px);
                    FillDistance(dist, now_ms, frame_seq_, false, 0.0, false);
                    latest_distance_ = dist;
                    has_latest_distance_ = true;
                }
                latest_visual_ = v;
                has_latest_visual_ = true;
                visual_input = v;
                if (has_latest_distance_) {
                    distance_input = latest_distance_;
                }
                break;
            }
            case VisualMode::kPredicted: {
                common::VisualTargetStatus v;
                FillVisualFrame(v, now_ms);
                v.state = common::VisualTargetState::kLocked;
                v.valid = true;
                v.is_predicted = true;
                v.frame_sequence = frame_seq_;
                v.capture_time_ms = last_real_capture_ms_;
                v.last_seen_ms = last_real_capture_ms_;
                v.center_pixel_x = static_cast<float>(last_px_);
                v.center_pixel_y = static_cast<float>(last_py_);
                common::StereoTargetDistance dist;
                FillDistance(dist, now_ms, frame_seq_, last_range_valid_,
                             last_range_m_, true);
                latest_visual_ = v;
                has_latest_visual_ = true;
                latest_distance_ = dist;
                has_latest_distance_ = true;
                visual_input = v;
                distance_input = latest_distance_;
                break;
            }
            case VisualMode::kLost: {
                common::VisualTargetStatus v;
                FillVisualFrame(v, now_ms);
                v.state = common::VisualTargetState::kLost;
                v.valid = false;
                v.is_predicted = false;
                v.frame_sequence = frame_seq_;
                v.capture_time_ms = last_real_capture_ms_;
                v.last_seen_ms = last_real_capture_ms_;
                latest_visual_ = v;
                has_latest_visual_ = true;
                common::StereoTargetDistance dist;
                FillDistance(dist, now_ms, frame_seq_, false, 0.0, false);
                latest_distance_ = dist;
                has_latest_distance_ = true;
                visual_input = v;
                distance_input = latest_distance_;
                break;
            }
            case VisualMode::kSilent:
                // 静默：不发布新状态；估计器仍拿到上一帧（同帧序号去重）。
                if (has_latest_visual_) {
                    visual_input = latest_visual_;
                }
                if (has_latest_distance_) {
                    distance_input = latest_distance_;
                }
                break;
        }

        // ---- 真实估计器 ----
        const RelativeTargetEstimate estimate = estimator_.Update(
            &flight, visual_input ? &(*visual_input) : nullptr,
            distance_input ? &(*distance_input) : nullptr, now_ms);

        // ---- 控制快照（与 VisualHandoverCoordinator::BuildVisualIntent 同构）----
        ControlSnapshot snapshot;
        snapshot.target = estimate;
        snapshot.visual_locked =
            has_latest_visual_ &&
            latest_visual_.state == common::VisualTargetState::kLocked;
        snapshot.visual_predicted =
            has_latest_visual_ && latest_visual_.is_predicted;
        snapshot.visual_stream_stale = LatestVisualStreamStale(now_ms);
        const bool attitude_timed = flight.attitude_valid &&
                                    flight.attitude_time_valid &&
                                    flight.attitude_time_ms > 0;
        snapshot.attitude_present = attitude_timed;
        snapshot.attitude_time_ms =
            attitude_timed ? static_cast<std::int64_t>(flight.attitude_time_ms)
                           : 0;
        snapshot.roll_rad = static_cast<double>(flight.roll_rad);
        snapshot.pitch_rad = static_cast<double>(flight.pitch_rad);
        snapshot.yaw_rad = static_cast<double>(flight.yaw_rad);
        if (flight.local_position_valid) {
            snapshot.velocity_x_mps = static_cast<double>(flight.vx_mps);
            snapshot.velocity_y_mps = static_cast<double>(flight.vy_mps);
            snapshot.velocity_z_mps = static_cast<double>(flight.vz_mps);
        }

        // ---- 真实控制律 ----
        const ControlOutput output = law_.Update(snapshot, now_ms);

        // ---- ControlIntent 映射（同构 VisualHandoverCoordinator）----
        std::optional<common::ControlIntent> intent;
        if (output.valid &&
            output.mode != ControlMode::kDegradedHold) {
            common::ControlIntent out;
            out.header.source_time_ms = now_ms;
            out.header.receive_time_ms = now_ms;
            out.header.valid_for_ms = 300;
            out.header.source_id = 1;
            out.header.health = 1;
            out.header.frame_id = 0;  // 局部 NED
            out.control_source = 1;   // 视觉
            out.valid_until_ms = now_ms + 300;
            if (output.mode == ControlMode::kVelocityHeading) {
                out.type = common::ControlIntentType::kVelocityHeading;
                out.target_x = static_cast<float>(output.vx_mps);
                out.target_y = static_cast<float>(output.vy_mps);
                out.target_z = static_cast<float>(output.vz_mps);
                out.yaw_deg = static_cast<float>(output.yaw_deg);
                out.yaw_rate_dps = static_cast<float>(output.yaw_rate_dps);
                out.reason_code =
                    common::kControlIntentReasonRequestControl | 100u;
                intent = out;
            } else if (output.mode == ControlMode::kBrakeHover) {
                out.type = common::ControlIntentType::kBrakeHover;
                out.reason_code =
                    common::kControlIntentReasonRequestControl | 102u;
                intent = out;
            }
        }
        if (intent.has_value()) {
            (void)intents_.Publish(
                std::make_shared<const common::ControlIntent>(*intent));
        }

        // ---- 真实 FlightController（33ms 节拍）----
        controller_.TestTick(now_ms);
        std::optional<common::Px4Setpoint> setpoint;
        while (auto msg = sub_.TryTake()) {
            setpoint = **msg;
        }

        // ---- 下发到多旋翼动力学（下一拍生效）----
        bool fc_valid = false;
        double fc_n = 0.0;
        double fc_e = 0.0;
        double fc_d = 0.0;
        double fc_yaw_rate = 0.0;
        if (setpoint.has_value() && setpoint->valid &&
            setpoint->type == common::SetpointType::kVelocity) {
            fc_valid = true;
            fc_n = static_cast<double>(setpoint->x);
            fc_e = static_cast<double>(setpoint->y);
            fc_d = static_cast<double>(setpoint->z);
            fc_yaw_rate = setpoint->use_yaw_rate
                              ? static_cast<double>(setpoint->yaw_rate_dps)
                              : 0.0;
        }
        // 无新 setpoint（IDLE 停发）按零速悬停指令近似（忽略 offboard failsafe）。
        cmd_n_ = fc_valid ? fc_n : 0.0;
        cmd_e_ = fc_valid ? fc_e : 0.0;
        cmd_d_ = fc_valid ? fc_d : 0.0;
        cmd_yaw_rate_dps_ = fc_valid ? fc_yaw_rate : 0.0;

        // ---- 记录一拍 ----
        const TargetState truth = target_(t_s);
        const double cyaw = std::cos(yaw_rad_);
        const double syaw = std::sin(yaw_rad_);
        const double rel_n = truth.n - own_n_;
        const double rel_e = truth.e - own_e_;
        const double rel_d = truth.d - own_d_;
        TickRecord rec;
        rec.now_ms = now_ms;
        rec.t_s = t_s;
        rec.own_n = own_n_;
        rec.own_e = own_e_;
        rec.own_d = own_d_;
        rec.own_vn = own_vn_;
        rec.own_ve = own_ve_;
        rec.own_vd = own_vd_;
        rec.own_yaw_rad = yaw_rad_;
        rec.own_yaw_rate_dps = yaw_rate_dps_;
        rec.target_n = truth.n;
        rec.target_e = truth.e;
        rec.target_d = truth.d;
        rec.rel_n = rel_n;
        rec.rel_e = rel_e;
        rec.rel_d = rel_d;
        // 真值 LOS 投影到机体系：前向 = 机头方向投影，横向 = 右向投影。
        rec.lat_err_m = -syaw * rel_n + cyaw * rel_e;
        rec.fwd_err_m = cyaw * rel_n + syaw * rel_e;
        rec.vert_err_m = rel_d;
        rec.heading_err_deg =
            WrapDeg180(std::atan2(rel_e, rel_n) * kRadToDeg -
                       yaw_rad_ * kRadToDeg);
        rec.law_valid = output.valid;
        rec.mode = output.mode;
        rec.degraded_reason = output.degraded_reason;
        // 输出端已随机体航向旋转为 NED；还原机体系前向分量用于限幅/饱和诊断。
        rec.cmd_vx_mps = cyaw * output.vx_mps + syaw * output.vy_mps;
        rec.cmd_vy_mps = -syaw * output.vx_mps + cyaw * output.vy_mps;
        rec.cmd_vz_mps = output.vz_mps;
        rec.cmd_yaw_rate_dps = output.yaw_rate_dps;
        rec.coast_active = output.coast_active;
        rec.beta_rel_deg = output.beta_rel_deg;
        rec.alpha_deg = output.alpha_deg;
        rec.fc_setpoint_valid = fc_valid;
        rec.fc_vx_mps = fc_n;
        rec.fc_vy_mps = fc_e;
        rec.fc_vz_mps = fc_d;
        rec.fc_speed_mps = std::sqrt(fc_n * fc_n + fc_e * fc_e + fc_d * fc_d);
        rec.fc_vx_body_mps = cyaw * fc_n + syaw * fc_e;
        rec.fc_yaw_rate_dps = fc_yaw_rate;
        rec.fc_use_yaw = setpoint.has_value() && setpoint->use_yaw;
        rec.fc_use_yaw_rate = setpoint.has_value() && setpoint->use_yaw_rate;
        rec.authority = controller_.Authority();
        rec.est_state = estimate.state;
        rec.est_position_valid = estimate.position_valid;
        rec.est_range_valid = estimate.range_valid;
        rec.est_coasting = estimate.is_coasting;
        rec.est_target_velocity_valid = estimate.target_velocity_valid;
        rec.est_n = estimate.position_n_m;
        rec.est_e = estimate.position_e_m;
        rec.est_d = estimate.position_d_m;
        rec.est_forward_range_m = estimate.forward_range_m;
        rec.est_slant_range_m = estimate.slant_range_m;
        rec.est_forward_std_m = estimate.forward_range_std_m;
        rec.est_pos_std_max_m =
            std::max({estimate.position_std_n_m, estimate.position_std_e_m,
                      estimate.position_std_d_m});
        rec.est_vel_std_max_m =
            std::max({estimate.velocity_std_n_mps, estimate.velocity_std_e_mps,
                      estimate.velocity_std_d_mps});
        rec.est_last_nis = estimate.last_nis;
        rec.est_reset_count = estimate.reset_count;
        rec.est_reject_count = estimate.reject_count;
        rec.est_accepted_full_count = estimate.accepted_full_count;
        rec.est_accepted_bearing_count = estimate.accepted_bearing_count;
        rec.est_measurement_age_ms = estimate.measurement_age_ms;
        rec.est_range_age_ms = estimate.range_age_ms;
        rec.visual_locked = snapshot.visual_locked;
        rec.visual_predicted = snapshot.visual_predicted;
        rec.visual_stream_stale = snapshot.visual_stream_stale;
        rec.visual_mode = fault.visual;
        rec.visual_real_detected = real_detected;
        rec.pid_valid = output.distance_pid_terms.valid;
        rec.pid_error = output.distance_pid_terms.error;
        rec.pid_p_term = output.distance_pid_terms.p_term;
        rec.pid_i_term = output.distance_pid_terms.i_term;
        rec.pid_d_term = output.distance_pid_terms.d_term;
        rec.pid_integral = output.distance_pid_terms.integral;
        rec.pid_output = output.distance_pid_terms.output;
        rec.ff_heading_dps = output.heading_feedforward_dps;
        rec.ff_vertical_mps = output.vertical_feedforward_mps;
        rec.ff_range_mps = output.range_feedforward_mps;
        records_.push_back(rec);
    }

    SimConfig cfg_;
    TargetFunction target_;
    FaultFunction fault_;

    TrackingControlLaw law_;
    RelativeTargetEstimator estimator_;
    FlightController controller_;
    SimPx4Link px4_link_;
    common::Topic<common::ControlIntent> intents_;
    common::Topic<common::Px4Setpoint>::Subscription sub_;

    std::mt19937_64 rng_;
    std::deque<OwnSample> history_;

    // 自机真值状态
    double own_n_ = 0.0;
    double own_e_ = 0.0;
    double own_d_ = -5.0;
    double own_vn_ = 0.0;
    double own_ve_ = 0.0;
    double own_vd_ = 0.0;
    double yaw_rad_ = 0.0;
    double yaw_rate_dps_ = 0.0;

    // 上一拍 setpoint（下一拍生效）
    double cmd_n_ = 0.0;
    double cmd_e_ = 0.0;
    double cmd_d_ = 0.0;
    double cmd_yaw_rate_dps_ = 0.0;

    // 视觉链路缓存
    bool has_latest_visual_ = false;
    bool has_latest_distance_ = false;
    common::VisualTargetStatus latest_visual_{};
    common::StereoTargetDistance latest_distance_{};
    std::uint64_t frame_seq_ = 0;
    std::uint64_t last_real_capture_ms_ = 0;
    double last_px_ = 0.0;
    double last_py_ = 0.0;
    bool last_range_valid_ = false;
    double last_range_m_ = 0.0;
    std::uint64_t attitude_time_ms_ = 0;
    std::deque<PendingDistance> pending_distances_;

    std::vector<TickRecord> records_;
};

// =============================================================================
// 指标后处理（仅依赖 TickRecord，确定性）
// =============================================================================

struct WindowStats {
    double mean = 0.0;
    double rms = 0.0;
    double max_abs = 0.0;
    double final_abs = 0.0;
};

inline WindowStats ComputeWindowStats(
    const std::vector<TickRecord>& records, double t_begin, double t_end,
    const std::function<double(const TickRecord&)>& getter) {
    WindowStats s;
    double sum = 0.0;
    double sum_sq = 0.0;
    int count = 0;
    for (const TickRecord& r : records) {
        if (r.t_s < t_begin || r.t_s > t_end) {
            continue;
        }
        const double v = getter(r);
        const double a = std::fabs(v);
        sum += a;
        sum_sq += a * a;
        s.max_abs = std::max(s.max_abs, a);
        s.final_abs = a;
        ++count;
    }
    if (count > 0) {
        s.mean = sum / static_cast<double>(count);
        s.rms = std::sqrt(sum_sq / static_cast<double>(count));
    }
    return s;
}

/// 阶跃响应指标（误差信号在 t0 附近发生阶跃后应回到 0）。
struct StepMetrics {
    double reference_abs = 0.0;   ///< 阶跃后 [t0, t0+1s] 内最大 |e|
    double peak_abs = 0.0;        ///< 全窗口最大 |e|
    double overshoot = 0.0;       ///< 越过 0 的反向峰值（超过 0 的部分）
    double rise_time_s = -1.0;    ///< 10%→90% 回落时间；未达到为 -1
    double settling_time_s = -1.0;  ///< 最后一次越过 settle_band 的时刻；未收敛为 -1
    double steady_state_abs = 0.0;  ///< 末尾 2s 平均 |e|
    double t_peak_s = 0.0;
};

inline StepMetrics AnalyzeStep(
    const std::vector<TickRecord>& records, double t0, double t_end,
    const std::function<double(const TickRecord&)>& getter,
    double settle_band, double hold_s = 1.0) {
    StepMetrics m;
    double ref_signed = 0.0;
    double peak_signed = 0.0;
    for (const TickRecord& r : records) {
        const double e = getter(r);
        const double a = std::fabs(e);
        if (r.t_s >= t0 && r.t_s <= t0 + 1.0 && a > m.reference_abs) {
            m.reference_abs = a;
            ref_signed = e;
        }
        if (r.t_s >= t0 && r.t_s <= t_end) {
            if (a > m.peak_abs) {
                m.peak_abs = a;
                peak_signed = e;
                m.t_peak_s = r.t_s;
            }
        }
    }
    const double sign = ref_signed >= 0.0 ? 1.0 : -1.0;
    // 超调：目标侧反向越过 0 的峰（仅在同号参考存在时统计）。
    if (m.reference_abs > 1e-9) {
        for (const TickRecord& r : records) {
            if (r.t_s < t0 || r.t_s > t_end) {
                continue;
            }
            const double e = getter(r);
            m.overshoot = std::max(m.overshoot, -sign * e);
        }
    }
    // 上升时间：|e| 从 90% 参考值降到 10% 参考值的首次时刻差。
    bool got10 = false;
    bool got90 = false;
    double t10 = 0.0;
    double t90 = 0.0;
    for (const TickRecord& r : records) {
        if (r.t_s < t0 || r.t_s > t_end) {
            continue;
        }
        const double a = std::fabs(getter(r));
        if (!got90 && a <= 0.9 * m.reference_abs) {
            got90 = true;
            t90 = r.t_s;
        }
        if (!got10 && a <= 0.1 * m.reference_abs) {
            got10 = true;
            t10 = r.t_s;
            break;
        }
    }
    if (m.reference_abs > 1e-9 && got10 && got90) {
        m.rise_time_s = t10 - t90;
    }
    // 调节时间：最后一次 |e| > band 的时刻；若在结束窗口前 hold_s 内仍超带则判未收敛。
    bool exceeded = false;
    double last_exceed_t = t0;
    for (const TickRecord& r : records) {
        if (r.t_s < t0 || r.t_s > t_end) {
            continue;
        }
        if (std::fabs(getter(r)) > settle_band) {
            exceeded = true;
            last_exceed_t = r.t_s;
        }
    }
    if (!exceeded) {
        m.settling_time_s = 0.0;
    } else if (last_exceed_t <= t_end - hold_s) {
        m.settling_time_s = last_exceed_t - t0;
    } else {
        m.settling_time_s = -1.0;
    }
    const WindowStats tail = ComputeWindowStats(
        records, std::max(t0, t_end - 2.0), t_end, getter);
    m.steady_state_abs = tail.mean;
    (void)peak_signed;
    return m;
}

/// 运行摘要：模式/饱和/估计器统计与安全不变量检查。
struct RunSummary {
    int ticks = 0;
    int velocity_ticks = 0;
    int brake_ticks = 0;
    int degraded_ticks = 0;
    int degraded_attitude_ticks = 0;
    int degraded_vision_ticks = 0;
    int degraded_estimate_ticks = 0;
    int est_tracking_ticks = 0;
    int est_coasting_ticks = 0;
    int est_invalid_ticks = 0;
    int est_uninitialized_ticks = 0;
    int fc_active_ticks = 0;
    int fc_coast_ticks = 0;
    int fc_idle_ticks = 0;
    int fc_setpoint_valid_ticks = 0;
    int fc_speed_cap_ticks = 0;
    int yaw_rate_sat_ticks = 0;
    int yaw_slew_sat_ticks = 0;
    int vx_slew_sat_ticks = 0;
    int vz_slew_sat_ticks = 0;
    int visual_real_detected_ticks = 0;
    int visual_real_lost_ticks = 0;
    int visual_predicted_ticks = 0;
    int visual_lost_ticks = 0;
    int visual_silent_ticks = 0;
    int nonfinite_ticks = 0;
    int range_valid_ticks = 0;
    int position_valid_ticks = 0;
    double max_abs_cmd_vx = 0.0;
    double max_abs_cmd_vy = 0.0;
    double max_abs_cmd_vz = 0.0;
    double max_abs_yaw_rate = 0.0;
    double max_abs_fc_speed = 0.0;
    double max_abs_cmd_accel_x = 0.0;
    double max_abs_cmd_accel_z = 0.0;
    double max_abs_yaw_accel = 0.0;
    double max_abs_fc_accel = 0.0;  ///< ACTIVE 连续拍内 setpoint 逐拍加速度峰值
    double max_abs_fc_brake_jump = 0.0;  ///< ACTIVE→COAST 紧急刹车单拍跳变（不走 slew）
    double max_pos_std = 0.0;
    double max_forward_std = 0.0;
    double max_abs_estimate_pos_error_m = 0.0;
    int final_est_resets = 0;
    int final_accepted_full = 0;
    int final_accepted_bearing = 0;
    int final_rejects = 0;
    double duration_s = 0.0;
    double final_lat_err_m = 0.0;
    double final_fwd_m = 0.0;
    double final_vert_err_m = 0.0;
};

inline RunSummary Summarize(const std::vector<TickRecord>& records,
                            const SimConfig& cfg) {
    RunSummary s;
    const double dt_s = static_cast<double>(cfg.dt_ms) / 1000.0;
    const double ax_limit = cfg.tracking.accel_limit.ax_mps2;
    const double az_limit = cfg.tracking.accel_limit.az_mps2;
    const double yaw_slew_limit = cfg.tracking.heading.yaw_slew_limit_dps2;
    s.ticks = static_cast<int>(records.size());
    for (std::size_t i = 0; i < records.size(); ++i) {
        const TickRecord& r = records[i];
        s.duration_s = r.t_s;
        s.final_lat_err_m = r.lat_err_m;
        s.final_fwd_m = r.fwd_err_m;
        s.final_vert_err_m = r.vert_err_m;
        const double vals[] = {r.own_n, r.own_e, r.own_d, r.own_vn,
                               r.own_ve, r.cmd_vx_mps, r.cmd_vz_mps,
                               r.cmd_yaw_rate_dps, r.fc_vx_mps, r.fc_vy_mps,
                               r.fc_vz_mps, r.est_n, r.est_e, r.est_d};
        bool finite = true;
        for (double v : vals) {
            if (!std::isfinite(v)) {
                finite = false;
            }
        }
        if (!finite) {
            ++s.nonfinite_ticks;
        }
        switch (r.mode) {
            case ControlMode::kVelocityHeading:
                ++s.velocity_ticks;
                break;
            case ControlMode::kBrakeHover:
                ++s.brake_ticks;
                break;
            case ControlMode::kDegradedHold:
                ++s.degraded_ticks;
                break;
        }
        if (r.mode == ControlMode::kDegradedHold) {
            switch (r.degraded_reason) {
                case DegradedReason::kAttitudeStale:
                    ++s.degraded_attitude_ticks;
                    break;
                case DegradedReason::kVisionStale:
                    ++s.degraded_vision_ticks;
                    break;
                case DegradedReason::kRelativeEstimateInvalid:
                    ++s.degraded_estimate_ticks;
                    break;
                case DegradedReason::kNone:
                    break;
            }
        }
        switch (r.est_state) {
            case RelativeEstimateState::kTracking:
                ++s.est_tracking_ticks;
                break;
            case RelativeEstimateState::kCoasting:
                ++s.est_coasting_ticks;
                break;
            case RelativeEstimateState::kInvalid:
                ++s.est_invalid_ticks;
                break;
            case RelativeEstimateState::kUninitialized:
                ++s.est_uninitialized_ticks;
                break;
        }
        switch (r.authority) {
            case ControlAuthority::kActive:
                ++s.fc_active_ticks;
                break;
            case ControlAuthority::kCoast:
                ++s.fc_coast_ticks;
                break;
            case ControlAuthority::kIdle:
                ++s.fc_idle_ticks;
                break;
            case ControlAuthority::kBootstrap:
                break;
        }
        if (r.fc_setpoint_valid) {
            ++s.fc_setpoint_valid_ticks;
        }
        if (r.fc_speed_mps >= cfg.controller.max_speed_mps - 1e-3) {
            ++s.fc_speed_cap_ticks;
        }
        if (r.est_range_valid) {
            ++s.range_valid_ticks;
        }
        if (r.est_position_valid) {
            ++s.position_valid_ticks;
        }
        if (r.est_reset_count > 0) {
            s.final_est_resets = static_cast<int>(r.est_reset_count);
        }
        s.final_accepted_full =
            std::max(s.final_accepted_full,
                     static_cast<int>(r.est_accepted_full_count));
        s.final_accepted_bearing =
            std::max(s.final_accepted_bearing,
                     static_cast<int>(r.est_accepted_bearing_count));
        s.final_rejects =
            std::max(s.final_rejects, static_cast<int>(r.est_reject_count));
        s.max_pos_std = std::max(s.max_pos_std, r.est_pos_std_max_m);
        s.max_forward_std = std::max(s.max_forward_std, r.est_forward_std_m);
        const double est_err = std::sqrt(
            (r.est_n - r.rel_n) * (r.est_n - r.rel_n) +
            (r.est_e - r.rel_e) * (r.est_e - r.rel_e) +
            (r.est_d - r.rel_d) * (r.est_d - r.rel_d));
        if (r.est_position_valid) {
            s.max_abs_estimate_pos_error_m =
                std::max(s.max_abs_estimate_pos_error_m, est_err);
        }
        switch (r.visual_mode) {
            case VisualMode::kReal:
                if (r.visual_real_detected) {
                    ++s.visual_real_detected_ticks;
                } else {
                    ++s.visual_real_lost_ticks;
                }
                break;
            case VisualMode::kPredicted:
                ++s.visual_predicted_ticks;
                break;
            case VisualMode::kLost:
                ++s.visual_lost_ticks;
                break;
            case VisualMode::kSilent:
                ++s.visual_silent_ticks;
                break;
        }
        if (std::fabs(r.cmd_yaw_rate_dps) >=
            cfg.tracking.heading.yaw_rate_limit_dps - 1e-6) {
            ++s.yaw_rate_sat_ticks;
        }
        s.max_abs_cmd_vx =
            std::max(s.max_abs_cmd_vx, std::fabs(r.cmd_vx_mps));
        s.max_abs_cmd_vy =
            std::max(s.max_abs_cmd_vy, std::fabs(r.cmd_vy_mps));
        s.max_abs_cmd_vz =
            std::max(s.max_abs_cmd_vz, std::fabs(r.cmd_vz_mps));
        s.max_abs_yaw_rate =
            std::max(s.max_abs_yaw_rate, std::fabs(r.cmd_yaw_rate_dps));
        s.max_abs_fc_speed =
            std::max(s.max_abs_fc_speed, r.fc_speed_mps);
        if (i == 0) {
            continue;
        }
        const TickRecord& p = records[i - 1];
        if (r.fc_setpoint_valid && p.fc_setpoint_valid) {
            const double fa_x = std::fabs(r.fc_vx_mps - p.fc_vx_mps) / dt_s;
            const double fa_y = std::fabs(r.fc_vy_mps - p.fc_vy_mps) / dt_s;
            const double fa_z = std::fabs(r.fc_vz_mps - p.fc_vz_mps) / dt_s;
            const double fa_max = std::max({fa_x, fa_y, fa_z});
            if (r.authority == ControlAuthority::kActive &&
                p.authority == ControlAuthority::kActive) {
                s.max_abs_fc_accel = std::max(s.max_abs_fc_accel, fa_max);
            } else if (r.authority == ControlAuthority::kCoast &&
                       p.authority == ControlAuthority::kActive) {
                // COAST 紧急兜底 PublishBrake 立即归零（设计如此，不走加速度斜坡），
                // 单独统计供报告提示，不计入 ACTIVE 限幅不变量。
                s.max_abs_fc_brake_jump =
                    std::max(s.max_abs_fc_brake_jump, fa_max);
            }
        }
        if (r.mode == ControlMode::kVelocityHeading && p.mode == r.mode) {
            const double ax = std::fabs(r.cmd_vx_mps - p.cmd_vx_mps) / dt_s;
            const double az = std::fabs(r.cmd_vz_mps - p.cmd_vz_mps) / dt_s;
            const double ay =
                std::fabs(r.cmd_yaw_rate_dps - p.cmd_yaw_rate_dps) / dt_s;
            s.max_abs_cmd_accel_x = std::max(s.max_abs_cmd_accel_x, ax);
            s.max_abs_cmd_accel_z = std::max(s.max_abs_cmd_accel_z, az);
            s.max_abs_yaw_accel = std::max(s.max_abs_yaw_accel, ay);
            if (ax >= 0.95 * ax_limit) {
                ++s.vx_slew_sat_ticks;
            }
            if (az >= 0.95 * az_limit) {
                ++s.vz_slew_sat_ticks;
            }
            if (ay >= 0.95 * yaw_slew_limit) {
                ++s.yaw_slew_sat_ticks;
            }
        }
    }
    return s;
}

}  // namespace drone::control::visual_sim
