#pragma once

// =============================================================================
// tracking_config.h —— 视觉跟踪控制律配置（TrackingConfig）
//
// 对应规格：docs/物理追踪思路.md
//   §8  限幅、阈值与配置化（所有阈值集中配置，不得散落在代码中，
//       需求分析.md NFR-007）
//   §4  水平航向控制（模式、增益、限幅）
//   §5  垂直/高度控制（垂直速度增益与限幅；统一速度支路）
//   §6  距离控制（射程、PID、限幅、无距离降级动作）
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

/// 目标距离不可用（无效/超龄）时的距离通道降级动作（§6.3）
enum class NoDistanceAction : std::uint8_t {
    kHold,         // 保持：前向速度指令清零（安全占位语义）
    kSlowApproach, // 限速接近：按 no_distance_approach_limit_mps 缓速接近
    kExit,         // 退出近距操作：持续无距离达 no_distance_exit_grace_ms 才
                   // 降级保持（kDegradedHold）；grace 期间按 kSlowApproach 行为
};

/// control 组：控制周期与各输入超龄阈值（§7）
struct TrackingControlGroupConfig {
    double frequency_hz = 30.0;             // 控制频率（Hz）：S7/状态机真实调度频率（生产 30Hz）
    std::int64_t visual_stale_ms = 200;     // 视觉追踪结果超龄阈值（毫秒）
    std::int64_t distance_stale_ms = 500;   // 目标距离超龄阈值（毫秒）
    std::int64_t attitude_stale_ms = 300;   // 自机姿态超龄阈值（毫秒）
    /// 视觉链路延迟预测外推步长（帧，0=关闭，上限 5.0 帧）：
    /// 用追踪器卡尔曼像素速度将目标中心前推若干帧再换算视线角，补偿推理+传输滞后。
    /// 注意（2026-12-07 审查）：相机固连机体，像素速度反映的是相对表观光流
    /// (ω_target - ω_self) 而非惯性目标速度，且当前未融合自机角速率与真实帧间隔 dt；
    /// 生产/SITL 必须保持 0.0 关闭，待接入 IMU 角速率补偿后再评估启用。
    double prediction_lead_frames = 0.0;
    /// 视觉目标像素速度前馈增益（0=关闭，上限 2.0）：
    /// 将卡尔曼像素速度经内参折算为目标表观角速率（度/秒）前馈到航向（速率式）与
    /// 垂直通道（距离可用时折算为 m/s）。
    /// 警示（2026-12-07 审查）：未叠加自机角速率 (p,q,r) 补偿前，直接用表观像素速度
    /// 前馈会在转向阶跃时对抗 P 项、在俯仰变化时重新引入垂直耦合；当前必须保持 0.0 关闭。
    double velocity_feedforward_gain = 0.0;
    /// 像素速度换算到每秒的标称视觉帧率（Hz，>0）；仅 velocity_feedforward_gain > 0 时使用。
    double visual_fps_hz = 30.0;
};

/// prediction 组：时间戳延迟预测（2026-12-29）。
///
/// 用“采集/源时间 → 当前控制时刻”的真实观测年龄，把目标视线与距离预测到
/// 控制执行时刻，补偿 YOLO/双目处理与状态发布延迟：
///   - 目标相对运动：TargetEstimator 的 NED 目标速度 − 本机 NED 速度；
///   - 自机转动补偿：ATTITUDE 携带的机体三轴角速率，把采集时刻的视线反向
///     旋回当前姿态；
///   - 预测只改变本拍控制输入，不刷新 monitor/TargetEstimator 的新鲜度；
///   - Coast（is_predicted）、重捕获未稳定、测距无效/超龄、目标速度无效、
///     观测年龄超过 max_observation_age_ms 时禁用；
///   - 预测位移按 max_displacement_m 限幅；年龄超过 attenuation_start_ms
///     后线性衰减，到 max_observation_age_ms 衰减为 0。
/// 与旧 control.prediction_lead_frames（未补偿表观光流像素外推）相互独立，
/// 生产/SITL 只应使用本组。
struct TrackingPredictionGroupConfig {
    bool enabled = false;  ///< 总开关；关闭时与引入前逐位等价
    std::int64_t max_observation_age_ms = 200;  ///< 观测年龄上限（毫秒）
    std::int64_t attenuation_start_ms = 120;    ///< 开始线性衰减的年龄（毫秒）
    double gain = 1.0;          ///< 预测强度 [0,1]；<1 表示有意欠补偿
    double max_displacement_m = 0.75;  ///< 相对位移预测限幅（米）
    int min_stable_frames = 2;  ///< 重捕获后至少连续实测帧数才启用
};

/// feedforward 组：目标 NED 速度前馈（2026-12-29）。
///
/// 与 prediction 组配合：prediction 把旧测量时间对齐到执行时刻，本组把
/// 目标 NED 速度（TargetEstimator，已含视觉融合）转成三路速度/角速度前馈，
/// 消除纯 P 跟随匀速目标时的稳态偏差：
///   - heading：视线方位角速度 ω_az = (r_N·vrel_E − r_E·vrel_N)/(r_N²+r_E²)，
///     其中 vrel = v_target − v_self；作为偏航角速度前馈加到航向 PI 后；
///   - vertical：目标 NED 垂直速度 v_target_D 作为 vz 前馈（只在测距有效时）；
///   - range：目标速度在机体前向的投影作为 vx 前馈；距离 PID 仍只负责
///     相对误差/制动包络，前馈叠加后再经绝对速度限幅与加速度限幅。
/// 所有前馈在 Coast、重捕获未稳定、测距无效/超龄或对应速度轴无效时禁用。
struct TrackingFeedforwardGroupConfig {
    bool enabled = false;  ///< 总开关
    double heading_gain = 1.0;   ///< 航向 LOS 角速度前馈增益 [0,1]
    double vertical_gain = 1.0;  ///< 垂直目标速度前馈增益 [0,1]
    double range_gain = 1.0;     ///< 前向目标速度前馈增益 [0,1]
};

/// input_filter 组：控制外环输入滤波与输入变化率限幅（2026-12-29，30Hz）。
///
/// 背景：OC-SORT 的 7 维卡尔曼只平滑像素框轨迹，双目内部的滑窗中值+EMA
/// 只平滑原始测距；S7 直接消费的 LOS 像素中心与双目前向距离仍是带残留
/// 抖动/野值的控制测量。30Hz 外环会把 30Hz 视觉的每一帧抖动都送进控制，
/// 因此在这里补一层控制端输入滤波：
///   - 画面方位/俯仰：先一阶低通（alpha 越小滤波越强，1=直通），再做输入
///     变化率限幅（防单帧误关联大跳变）；只在非预测实测帧更新，Coast 直接
///     使用追踪器预测框，测距/视觉失效与判丢时复位。
///   - 距离：一阶低通 + 输入变化率限幅，防单帧远/近野值直接砸进 PID；
///     距离无效、Coast、判丢或降级时复位，恢复首帧直接取实测值。
///   - 目标 NED 速度（预测与前馈共用）：只做这一层一阶低通，抑制 10/30Hz 目标
///     速度估计噪声与零阶保持台阶；三路前馈输出不再级联第二层低通，避免重复
///     滤波叠加相位滞后（输出变化率由下游 slew/硬限幅约束）。
/// 所有 alpha ∈ (0,1]；1 等价直通（但仍经过变化率限幅）。enabled=false 时
/// 与引入前逐位等价，供回滚与旧单测使用。
struct TrackingInputFilterConfig {
    bool enabled = false;          ///< 总开关；生产配置显式开启
    double bearing_alpha = 0.7;    ///< 画面水平 LOS 输入一阶低通（0<α≤1）
    double elevation_alpha = 0.7;  ///< 画面垂直 LOS 输入一阶低通
    double distance_alpha = 0.7;   ///< 目标前向距离输入一阶低通
    double velocity_alpha = 0.75;  ///< 目标 NED 速度（预测/前馈共用）低通
    double bearing_max_rate_dps = 90.0;   ///< 方位输入变化率限幅（°/s，0=不限）
    double elevation_max_rate_dps = 60.0; ///< 俯仰输入变化率限幅（°/s，0=不限）
    double distance_max_rate_mps = 12.0;  ///< 距离输入变化率限幅（m/s，0=不限）
    /// 位置观测低通滞后补偿比例 [0,1]：在预测启用时按离散一阶低通对匀速斜坡
    /// 的稳态滞后 dt·(1-α)/α 延长 lead（LOS/距离并联取最大，不含目标速度滤波），
    /// 避免 30Hz 滤波把刚补回来的时延又加回去；仅补偿本模块新增的位置观测滤波，
    /// 不改变观测年龄上限与位移限幅。
    double lag_compensation = 1.0;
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
    // 无有效测距默认保持（不前进、不后退）；同时垂直通道无条件冻结高度，
    // 仅保留航向对准。旧 kSlowApproach/kExit 档位保留为显式配置兼容项。
    NoDistanceAction no_distance_action = NoDistanceAction::kHold;  // §6.3
    double no_distance_approach_limit_mps = 0.5;  // kSlowApproach 限速值（米/秒）
    std::int64_t no_distance_exit_grace_ms = 3000;  // kExit 门限：持续无距离达
                                                    // 此时长才退出（毫秒）
};

/// accel_limit 组：各轴加速度限幅（§8，待定）
struct TrackingAccelLimitConfig {
    double ax_mps2 = 2.0;  // 前向加速度限幅（米/秒^2）
    double ay_mps2 = 2.0;  // 侧向加速度限幅（米/秒^2，预留）
    double az_mps2 = 1.5;  // 垂直加速度限幅（米/秒^2）
};

/// 视觉跟踪控制律全量配置（§8：所有阈值集中于此）
struct TrackingConfig {
    TrackingControlGroupConfig control;
    TrackingPredictionGroupConfig prediction;
    TrackingFeedforwardGroupConfig feedforward;
    TrackingInputFilterConfig input_filter;
    TrackingCameraGroupConfig camera;
    TrackingHeadingGroupConfig heading;
    TrackingVerticalGroupConfig vertical;
    TrackingDistanceGroupConfig distance;
    TrackingAccelLimitConfig accel_limit;

    /// 跨字段/取值校验；非法抛 std::invalid_argument 并携带字段名
    /// （启动期由 config.cpp 解析后调用）。
    void Validate() const;
};

}  // namespace drone::control
