#pragma once

// =============================================================================
// tracking_types.h —— 视觉跟踪控制律的中立输入/输出结构
//
// 对应规格：docs/物理追踪思路.md
//   §2   输入输出与数据流（控制意图枚举语义）
//   §6.4 与追踪链路的行为衔接（tracked / is_predicted 语义）
//
// 移植说明（2026-09-23，自 visual_track_control/vtc_types.h）：
//   - 原库 ControlSnapshot.track 内嵌 target_tracker::TrackResult；主工程
//     视觉链路走 VisualTargetObservation/VisualTargetStatus（不接入
//     target_tracker），故换成自有精简结构 VisualTrackSample；
//   - 全部为纯值类型（POD 风格），控制律热路径零堆分配；
//   - 目标距离必须带 distance_valid 有效标志：无效值不得当作目标距离
//     （§6.3、需求分析.md FR-041）。
// =============================================================================

#include <cstdint>

#include "control/pid_controller.h"

namespace drone::control {

/// 视觉追踪样本：主工程视觉链路（VisualTargetStatus）到控制律的适配类型。
struct VisualTrackSample {
    bool tracked = false;        ///< 当前帧是否有稳定跟踪目标（kLocked）
    bool is_predicted = false;   ///< 是否为预测（Coast）结果
    double center_x = 0.0;       ///< 目标中心像素 x（tracked=true 时有效）
    double center_y = 0.0;       ///< 目标中心像素 y
    double velocity_x_px_per_frame = 0.0;  ///< 卡尔曼估计的像素速度 vx（像素/帧）
    double velocity_y_px_per_frame = 0.0;  ///< 卡尔曼估计的像素速度 vy（像素/帧）
    /// 主目标连续实测帧数（monitor 的 consecutive_detected_frames）。
    /// 用于延迟预测的重捕获门控：刚重建锁定/刚从 Coast 恢复时先按原反馈运行，
    /// 避免用未稳定的新观测直接外推。
    int consecutive_detected_frames = 0;
};

/// 控制输出模式（对应物理追踪思路 §2.2 的控制意图语义）
///
/// 注意：规格 §5.2 原设"垂直小误差姿态微调支路"（kAttitudeTrim →
/// SET_ATTITUDE_TARGET），实测评审后取消——姿态微调支路会把整个输出切成
/// 姿态消息，导致同周期的距离通道前向速度被丢弃（逼近停滞），且双消息
/// 类型逐拍翻转会扰动 PX4 offboard。现垂直通道一律走速度支路（小误差
/// 对应小 vz），全周期单一 offboard 消息。
enum class ControlMode : std::uint8_t {
    kVelocityHeading,  // 速度与航向意图：速度分量 + yaw（§4.2、§5、§6.2 主输出）
    kBrakeHover,       // 零速刹车/悬停：判丢等场景（§6.4、§9.1）
    kDegradedHold,     // 降级保持：超龄/退出近距操作，禁止正常控制（§7.1、§9.2）
};

/// 降级原因（仅 kDegradedHold 模式有意义）
enum class DegradedReason : std::uint8_t {
    kNone,             // 未降级
    kAttitudeStale,    // PX4 姿态过期：禁止空间转换和控制（§9.2）
    kVisionStale,      // 视觉追踪结果超龄：不得继续生成正常指令（§7.1）
    kNoDistanceExit,   // 无距离关联且配置为退出近距操作（§6.3）
};

/// 控制律输入快照：调用方在同一控制周期内采集并打戳
///
/// 超龄判定一律使用"取样时间 + 配置有效期阈值"（§7.1）。
struct ControlSnapshot {
    // ---- 视觉追踪结果（控制律主输入） ----
    VisualTrackSample track;
    std::int64_t track_time_ms = 0;     // 最近一次实测时间（单调时钟毫秒），<=0 视为从未取样
    // 最近一次视觉推理观测到达时间（链路存活时间，毫秒；0=未单独提供，退回 track_time_ms）。
    // Coast 期间 track_time_ms 保持最后实测时刻（P1-01），observation_time_ms 继续随空帧推进，
    // 用于区分"YOLO 仍在推理的合法 Coast"与"视觉线程卡死/断流"。
    std::int64_t observation_time_ms = 0;
    /// 最近一次实测观测的图像采集/源时间（单调时钟毫秒）；0=未提供。
    /// 与 track_time_ms/observation_time_ms（到达/处理时刻）分开，供时延补偿与诊断使用。
    std::int64_t capture_time_ms = 0;
    double e2e_latency_ms = 0.0;        ///< 最近一次实测观测 ingress→推理完成延迟（ms）
    /// 目标 NED 速度（来自 TargetEstimator 的新鲜 TargetState，逐轴有效标志）。
    /// 供时间戳延迟预测计算相对速度：v_rel = v_target − v_self；不是控制输出。
    bool target_velocity_valid_n = false;
    bool target_velocity_valid_e = false;
    bool target_velocity_valid_d = false;
    double target_velocity_n_mps = 0.0;
    double target_velocity_e_mps = 0.0;
    double target_velocity_d_mps = 0.0;

    // ---- 目标距离（双目立体测距，§6.3：distance_valid == false 时不得
    //      当作目标距离） ----
    double target_distance_m = 0.0;     // 目标距离（米，双目前向分量 Z）
    bool distance_valid = false;        // 距离有效标志（测距来自检测框自身，无跨模态关联）
    std::int64_t distance_time_ms = 0;  // 取样单调时钟（毫秒）

    // ---- 自机姿态/速度 ----
    // 姿态过期 → 禁止控制（§9.2）。`yaw_rad` 参与输出端机体系→NED 旋转
    // （§2.3）与位置式绝对航向合成；其余字段预留，由 FlightStateSnapshot 填充。
    bool attitude_present = false;      // 姿态源当前是否可用
    std::int64_t attitude_time_ms = 0;  // 姿态取样单调时钟（毫秒）
    double roll_rad = 0.0;              // 横滚（弧度，FRD）
    double pitch_rad = 0.0;             // 俯仰（弧度，FRD）
    double yaw_rad = 0.0;               // 航向（弧度，NED）
    /// 机体角速度（弧度/秒，机体系 FRD；ATTITUDE.rollspeed/pitchspeed/yawspeed）。
    /// 只用于延迟预测的自运动补偿；valid=false 时只用相对速度预测。
    bool attitude_rates_valid = false;
    double roll_rate_radps = 0.0;
    double pitch_rate_radps = 0.0;
    double yaw_rate_radps = 0.0;
    double velocity_x_mps = 0.0;        // 自机速度分量（预留）
    double velocity_y_mps = 0.0;
    double velocity_z_mps = 0.0;
};

/// 控制律输出：限幅后的控制意图（§8：所有输出必须经过限幅）
///
/// 坐标语义：速度分量在机体系（前/右/下，§2.3）内计算与限幅，输出前
/// 已随自机航向（ControlSnapshot.yaw_rad）旋转为局部 NED（北/东/地），
/// 与 MAV_FRAME_LOCAL_NED 一致；因此旋转后 vy_mps 可能非零（机体系侧向
/// 恒为 0，旋转不改变合速度大小，限幅在旋转前完成）。
struct ControlOutput {
    ControlMode mode = ControlMode::kDegradedHold;  // 输出模式
    bool valid = false;                             // 指令是否可用于发送

    // ---- 速度分量（局部 NED：北/东/地，米/秒；由机体系随航向旋转得到） ----
    double vx_mps = 0.0;   // 北向（距离通道输出经旋转，§6.2）
    double vy_mps = 0.0;   // 东向（机体系恒 0，航向旋转后可非零）
    double vz_mps = 0.0;   // 垂直（NED 下正，垂直速度支路输出，§5.2）

    // ---- 航向通道（§4.2：位置式输出 yaw_deg，速率式输出 yaw_rate_dps） ----
    double yaw_deg = 0.0;       // 目标绝对航向（度，NED，右转为正；仅位置式，
                                // 由当前航向 + 限幅修正量合成并回绕 [-180,180)）
    double yaw_rate_dps = 0.0;  // 偏航角速度指令（度/秒；速率式为默认，天然相对量）

    // ---- 状态标注 ----
    DegradedReason degraded_reason = DegradedReason::kNone;  // 降级原因
    bool coast_active = false;  // 本周期处于 Coast（is_predicted==true，§6.4）
    double beta_rel_deg = 0.0;  // 本周期去横滚耦合后的 NED 相对方位角（度，诊断/遥测用）
    double alpha_deg = 0.0;     // 本周期去姿态耦合后的真实俯仰角（度，诊断/遥测用）
    // 输入链诊断：raw 为像素/测距观测直接换算值（含观测噪声），filtered 为
    // 控制端输入变化率限幅后的值（字段名沿用 filtered，2026-12-30 起已无 EMA
    // 低通）；二者都在延迟预测和误差计算之前。仅用于仿真/排查核对“限幅在
    // 误差之前”，不参与任何控制决策。
    double raw_alpha_cam_deg = 0.0;
    double filtered_alpha_cam_deg = 0.0;
    double raw_distance_m = 0.0;
    double filtered_distance_m = 0.0;

    // ---- 距离通道 PID 分解（2026-12-04，整定/排查用） ----
    /// 只有本拍距离可用且真正进了 PID 才 valid=true；无距离/降级/刹车路径下
    /// valid=false（此时三项保持上一次值，不得据此判断闭环行为）。
    /// 调参必须看这组数：`error` 是"实际距离 − 期望距离"，`p/i/d_term` 是三项各自
    /// 贡献的 m/s，`raw` 是三项合成、`output` 是限幅后真正下发的速度。
    PidTerms distance_pid_terms;

    // ---- 时间戳延迟预测诊断（2026-12-29） ----
    bool latency_compensated = false;   // 本拍是否实际使用预测后的视线/距离
    double observation_age_ms = 0.0;    // 本拍观测年龄（采集/源时间 → now）
    double latency_lead_ms = 0.0;       // 实际预测提前量（观测年龄×gain×fade，
                                        // 不含控制端滤波滞后补偿）
    double predicted_distance_m = 0.0;  // 预测后的前向距离（未启用时=实测距离）

    // ---- 目标 NED 速度前馈诊断（2026-12-29） ----
    double heading_feedforward_dps = 0.0;  // 视线方位角速度前馈（度/秒）
    double vertical_feedforward_mps = 0.0; // 目标垂直速度前馈（NED 下正，m/s）
    double range_feedforward_mps = 0.0;    // 目标前向速度前馈（m/s）
};

}  // namespace drone::control
