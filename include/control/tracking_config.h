#pragma once

// =============================================================================
// tracking_config.h —— 视觉跟踪控制律配置（TrackingConfig）
//
// 对应规格：docs/物理追踪思路.md
//   §8  限幅、阈值与配置化（所有阈值集中配置，不得散落在代码中，
//       需求分析.md NFR-007）
//   §4  水平航向控制（模式、增益、限幅）
//   §5  垂直/高度控制（垂直速度增益与限幅；统一速度支路）
//   §6  距离控制（射程、PID、限幅）
//   §7  控制周期与时序（频率、各输入超龄阈值）
//
// 移植说明（2026-09-23，自 visual_track_control/vtc_config.h）：
//   - camera 组从 FOV 改为标定内参（fx/fy/cx/cy），默认值即 2026-09-23
//     左目实测（1280×720 档）；分辨率与内参绑定，换档位必须重新标定；
//   - 主工程约定：字段解析在 config.cpp（配置段缺席时用默认值），本文件
//     只保留跨字段/取值校验 Validate()（构造/初始化抛异常规范）；
//   - 热路径不触碰配置源；调参重启生效。
// =============================================================================

#include <cstdint>

namespace drone::control {

/// 视觉 Coast 纯预测（LOCKED + is_predicted）最长兜底时长下限（毫秒）：
/// TrackingControlLaw 与 MissionStateMachine 共享本单一常量，避免两处各自硬编码 800ms
/// 导致状态机与控制律对 Coast 超时口径分裂。实际封顶取 max(visual_stale_ms, 本常量)。
inline constexpr std::int64_t kVisualCoastMaxFloorMs = 800;

/// 航向通道模式（§4.2：位置式/速率式按 PX4 Offboard 实测选择）
///
/// 默认速率式：yaw_rate 指令天然是相对量，无坐标系歧义。位置式输出为
/// 绝对 NED 航向（当前航向 + 限幅修正量合成），依赖新鲜自机姿态；
/// 姿态接线未完成前不得用于实飞。
enum class HeadingMode : std::uint8_t {
    kRate,      // 速率式（默认）：β → 偏航角速度，输出 yaw_rate_dps
    kPosition,  // 位置式：β → 修正量，与当前航向合成绝对航向输出 yaw_deg
};

/// control 组：控制周期与各输入超龄阈值（§7）
struct TrackingControlGroupConfig {
    double frequency_hz = 30.0;             // 控制频率（Hz）：S7/状态机真实调度频率（生产 30Hz）
    std::int64_t visual_stale_ms = 200;     // 视觉追踪结果超龄阈值（毫秒）
    std::int64_t distance_stale_ms = 500;   // 目标距离超龄阈值（毫秒）
    std::int64_t attitude_stale_ms = 300;   // 自机姿态超龄阈值（毫秒）
};

/// feedforward 组：目标 NED 速度前馈（2026-12-29）。
///
/// 唯一的相对估计器（relative_estimator）负责把测量时间对齐到执行时刻，
/// 本组把相对估计器输出的目标 NED 速度转成三路速度/角速度前馈，
/// 消除纯 P 跟随匀速目标时的稳态偏差：
///   - heading：视线方位角速度 ω_az = (r_N·vrel_E − r_E·vrel_N)/(r_N²+r_E²)，
///     其中 vrel = v_target − v_self；作为偏航角速度前馈加到航向 PI 后；
///   - vertical：目标 NED 垂直速度 v_target_D 作为 vz 前馈（只在测距有效时）；
///   - range：目标速度在机体前向的投影作为 vx 前馈；距离 PID 仍只负责
///     相对误差/制动包络，前馈叠加后再经绝对速度限幅与加速度限幅。
/// 所有前馈在相对估计输出无效、测距无效/超龄或对应速度轴无效时禁用。
struct TrackingFeedforwardGroupConfig {
    bool enabled = false;  ///< 总开关
    double heading_gain = 1.0;   ///< 航向 LOS 角速度前馈增益 [0,1]
    double vertical_gain = 1.0;  ///< 垂直目标速度前馈增益 [0,1]
    double range_gain = 1.0;     ///< 前向目标速度前馈增益 [0,1]
};

/// camera 组：标定内参（2026-09-23 物理左目实测 @1280×720，对应 SBS 右半幅 =
/// `stereo_rectify_uvc_1280x720.json` 的 `K_ref` = 主工程左目 Topic `LeftOutput()`；
/// 主点 cy 偏离画面中心约 167px，不得假设居中）。
/// 内参只对采集档位（2560×720 SBS → 单目 1280×720）有效；换档位必须重新
/// 标定并重跑 `export_rectify.py`，`config.cpp` 在启用双目测距时会与 `K_ref` 交叉校验。
struct TrackingCameraGroupConfig {
    int image_width = 1280;      // 画面宽度 W（像素）
    int image_height = 720;      // 画面高度 H（像素）
    double fx_px = 1006.59;      // 水平像素焦距（物理左目 K_ref 标定实测）
    double fy_px = 1006.07;      // 垂直像素焦距（物理左目 K_ref 标定实测）
    double cx_px = 674.76;       // 主点 x（物理左目 K_ref 标定实测，非画面中心 640）
    double cy_px = 526.70;       // 主点 y（物理左目 K_ref 标定实测，非画面中心 360）
};

/// heading 组：水平航向通道（§4）
struct TrackingHeadingGroupConfig {
    HeadingMode mode = HeadingMode::kRate;  // 默认速率式（§4.2，见 HeadingMode 注释）
    double gain = 1.0;                  // 比例增益：相对方位角(度) → 角速度(度/秒)
    /// 积分增益（度/秒 per 度·秒；0=纯比例，与 2026-10 整定行为完全等价）。
    /// 为什么必须有：速率型输出要求"非零角速率 ⇒ 非零方位角"，纯 P 在目标匀速
    /// 横移时稳态偏差 β_ss = ω/gain（10 dps 需 11.1°、2.1 m/s 横移在 4 m 处
    /// 正好 30 dps），画面永久偏一侧、瞄准点随目标速度偏移。积分项累积到足以
    /// 单独提供 ω 时 β 才归零（等价于慢速估计目标角速率）。
    double integral_gain = 0.0;
    /// 积分状态钳位（积分∫β dt 的上限，度·秒；启用积分时必须为正）。
    /// 积分项满幅 = integral_gain × integral_limit（度/秒），应覆盖
    /// yaw_rate_limit_dps，否则匀速目标仍会留残余偏差。
    double integral_limit = 0.0;
    /// 积分分离门限（度，0=关闭）：|β_rel| 超过该值时冻结积分累积。
    /// 2026-12-04 SITL 实测：11°~22° 阶跃时指令未到 30 dps 上限，条件积分不触发，
    /// 积分随阶跃累积并叠加 PI 慢零点导致超调回卷，收敛时间从 4.02 s 恶化至 7.9~10.0 s。
    double integral_separation_deg = 0.0;
    /// 偏航角速度上限（度/秒，FR-033）。30Hz 下目标快速横移时视线角速率
    /// 峰值可达约 30°/s，旧 30dps 上限会长期贴边饱和；提高到 60dps 留出
    /// 瞬态余量，仍由下游 PX4 姿态/角速率环与 SlewRateLimiter 兜底。
    double yaw_rate_limit_dps = 60.0;
    /// 方向变化率上限（度/秒^2，FR-033、S6 首条限幅）。60dps^2 从 0 到
    /// 60dps 需要 1s，无法跟上快速视线机动；提高到 180dps^2（30Hz 每拍
    /// 6dps），仍远低于 PX4 offboard 角速度指令变化冲击。
    double yaw_slew_limit_dps2 = 180.0;
};

/// vertical 组：垂直/高度控制（§5）
///
/// 规格 §5.2 原设"小误差姿态微调 / 大误差垂直速度"双支路，实测评审后
/// 统一为速度支路：切换阈值与姿态微调参数随之移除。小误差经 vz_gain
/// 线性映射为小垂直速度，行为连续且无模式翻转。
struct TrackingVerticalGroupConfig {
    double vz_gain_mps_per_deg = 0.1;    // 比例增益：α(度) → 垂直速度(米/秒)
    /// 积分增益（米/秒 per 度·秒；0=纯比例，与既有整定行为等价）。
    /// 纯 P 跟匀速升降目标时稳态俯仰偏差 α_ss = v_down/gain：下降 1 m/s 需
    /// α=+10°，而画面下缘只到 +10.56°（主点 cy=532 偏下），权限只剩 5%；
    /// 积分把该偏差压到 0，同时把向下速度权限从 P 项的 1.06 m/s 扩到分限幅。
    double integral_gain = 0.0;
    /// 积分状态钳位（∫α dt 的上限，度·秒；启用积分时必须为正）。
    /// 积分项满幅 = integral_gain × integral_limit（米/秒），应覆盖 vz_limit_mps。
    double integral_limit = 0.0;
    /// 积分分离门限（度，0=关闭）：|α| 超过该值时冻结积分累积，防大阶跃超调。
    double integral_separation_deg = 0.0;
    double vz_limit_mps = 2.0;           // 垂直速度限幅（米/秒）
};

/// distance 组：距离通道（§6）；PID 参数为占位，待双目测距落地后整定
struct TrackingDistanceGroupConfig {
    double d_exp_m = 10.0;          // 射程 d_exp（米，由拦截设备接口给出，待定）
    double kp = 0.0;                // PID 比例（待定）
    double ki = 0.0;                // PID 积分
    double kd = 0.0;                // PID 微分
    double integral_limit = 0.0;    // 积分项限幅
    double derivative_filter_coef = 0.0;  // 微分一阶低通系数 ∈ [0,1)：0=不滤波
    /// 积分分离门限（米，0=关闭）：|Δd| 超过该值时冻结积分累积。
    /// 2026-12-04 SITL 实测：远距大误差下条件积分不触发（输出未饱和），
    /// 积分一路打满后在过冲段残留 +0.7~0.8 m/s 反向拖慢恢复，过冲 1.59 m。
    double integral_separation_m = 0.0;
    /// 执行机构速度跟踪滞后（秒，0=不计）：制动包络要把这段"指令已降到 0、
    /// 飞机还在往前冲"的滞后一起算进去，否则终段必然过冲。
    /// 2026-12-04 SITL 实测：e→0 时指令已降到 +0.04 m/s，飞机仍以约 0.75 m/s
    /// 惯性前冲 0.45 m 才被反向拉回。
    double velocity_lag_s = 0.0;
    double approach_velocity_limit_mps = 3.0;  // 接近速度限幅（米/秒，§8）
    double retreat_velocity_limit_mps = 1.0;   // 后退速度限幅（米/秒，§8）
    // 无有效测距时不再提供无距降级档位：相对估计器输出 range_valid=false，
    // 控制律冻结距离与垂直通道（不前进、不后退、不升降），仅保留航向对准。
};

/// accel_limit 组：各轴加速度限幅（§8，待定）
struct TrackingAccelLimitConfig {
    double ax_mps2 = 2.0;  // 前向加速度限幅（米/秒^2）
    double ay_mps2 = 2.0;  // 侧向加速度限幅（米/秒^2，预留）
    double az_mps2 = 1.5;  // 垂直加速度限幅（米/秒^2）
};

/// relative_estimator 组：视觉相对目标状态估计器（2026-12-30 完整重构）。
///
/// 唯一融合入口：OC-SORT 平滑像素 LOS + 同帧双目前向距离，状态为相对 NED
/// 位置与目标 NED 速度（目标相对本机运动，本机速度作为已知输入）。输出经过
/// 时间对齐并预测到当前控制时刻，供 S7 控制律直接使用，不再在控制端重复 EMA。
struct TrackingRelativeEstimatorConfig {
    /// 无新测量时允许用运动模型预测的最长时间；超过后 position_valid=false。
    std::int64_t max_coast_ms = 250;
    /// 距离测量（完整 LOS+range 更新或 confirmed reset）的最长年龄；超过后
    /// range_valid=false，只保留航向/LOS 控制，距离与垂直通道冻结。
    std::int64_t max_range_coast_ms = 250;
    /// 视觉帧与同帧双目距离的异步配对等待上限（ms）：视觉通常先于测距一个
    /// 处理拍到达，等待同帧完整测距后再做 full 更新；超时才退化为 LOS-only。
    /// 0=立即 LOS-only（旧同步语义）；不得大于 max_range_coast_ms。
    std::int64_t range_bind_wait_ms = 100;
    /// 位置/前向距离标准差门限：超过后对应 valid 置 false（不确定性太大）。
    double max_position_std_m = 1.0;
    double max_forward_std_m = 0.5;
    /// Coast 期间目标速度最大轴标准差门限：超过后 target_velocity_valid=false，
    /// 关闭三路速度前馈（速度协方差膨胀时防止噪声放大控制）；本拍有完整测量时
    /// 不因此门限关闭（初始化/重置后的首拍仍可使用速度估计）。
    double max_velocity_std_mps = 1.0;
    /// 目标加速度过程噪声标准差（m/s²）。
    double process_accel_std_mps2 = 8.0;
    /// OC-SORT 平滑中心换算 LOS 的等效角噪声标准差（rad）。
    double los_angle_std_rad = 0.01;
    /// 双目距离测量噪声模型：max(floor, ratio * z)。
    double range_sigma_floor_m = 0.05;
    double range_sigma_ratio = 0.02;
    /// 新息门限：χ²(3, 0.999)=16.266（3 维位置测量）。
    double measurement_gate_chi2 = 16.266;
    /// 新轨初始化：连续 N 帧完整测量、相邻差不超过阈值才建立状态。
    int init_confirm_frames = 3;
    double init_max_step_m = 0.8;
    /// 已初始化轨道连续超门测量：连续 N 帧彼此一致才允许 reset 到新水平。
    /// 取 4 帧以拒绝 1~3 帧的短时野值/遮挡误匹配；真实新水平约 133ms 后接受。
    int reset_confirm_frames = 4;
    double reset_max_step_m = 1.0;
    /// 距离合法域；complete measurement 的 forward range 必须在其中。
    double min_range_m = 0.3;
    double max_range_m = 20.0;
    double min_forward_m = 0.2;
    /// 目标速度合理性上限；初速度估计超过该值时置 0 并放大速度方差。
    double max_target_speed_mps = 20.0;
};

/// 视觉跟踪控制律全量配置（§8：所有阈值集中于此）
struct TrackingConfig {
    TrackingControlGroupConfig control;
    TrackingFeedforwardGroupConfig feedforward;
    TrackingCameraGroupConfig camera;
    TrackingHeadingGroupConfig heading;
    TrackingVerticalGroupConfig vertical;
    TrackingDistanceGroupConfig distance;
    TrackingAccelLimitConfig accel_limit;
    TrackingRelativeEstimatorConfig relative_estimator;

    /// 跨字段/取值校验；非法抛 std::invalid_argument 并携带字段名
    /// （启动期由 config.cpp 解析后调用）。
    void Validate() const;
};

}  // namespace drone::control
