#pragma once

// =============================================================================
// tracking_types.h —— 视觉跟踪控制律的中立输入/输出结构
//
// 对应规格：docs/物理追踪思路.md
//   §2   输入输出与数据流（控制意图枚举语义）
//   §6.4 与追踪链路的行为衔接（tracked / is_predicted 语义）
//
// 2026-12-30 完整重构：控制律唯一输入改为 RelativeTargetEstimate（由
// RelativeTargetEstimator 统一融合 OC-SORT LOS 与双目测距，并完成时间对齐、
// 新息门控、reset、Coast/Invalid 状态机）。删除旧的像素/距离/TargetState 速度
// 输入结构与控制端重复滤波；控制律只根据估计结果与自身姿态做制导/PID/限幅。
// =============================================================================

#include <cstdint>

#include "control/pid_controller.h"
#include "control/relative_target_estimator.h"

namespace drone::control {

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
    kRelativeEstimateInvalid,  // 相对估计器 Invalid（初始化失败/Coast 超时/不确定性超限）
};

/// 控制律输入快照：调用方在同一控制周期内采集并打戳
///
/// 超龄判定一律使用"取样时间 + 配置有效期阈值"（§7.1）。
struct ControlSnapshot {
    // ---- 唯一目标状态：相对3D估计（已预测到当前控制时刻） ----
    RelativeTargetEstimate target;

    // ---- 视觉锁定状态（仅用于控制模式选择；测量融合在估计器内） ----
    bool visual_locked = false;     ///< monitor 输出 LOCKED（含 Coast 预测帧）
    bool visual_predicted = false;  ///< 当前为 OC-SORT Coast（无新实测）
    bool visual_stream_stale = false;  ///< 观测流超龄/线程断流，禁止正常控制

    // ---- 自机姿态/速度（当前控制时刻；用于制导坐标与自身速度前馈扣除） ----
    bool attitude_present = false;      // 姿态源当前是否可用
    std::int64_t attitude_time_ms = 0;  // 姿态取样单调时钟（毫秒）
    double roll_rad = 0.0;              // 横滚（弧度，FRD）
    double pitch_rad = 0.0;             // 俯仰（弧度，FRD）
    double yaw_rad = 0.0;               // 航向（弧度，NED）
    double velocity_x_mps = 0.0;        // 自机 NED 速度（北/东/地，m/s）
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
    /// 航向/角速度通道有效位（2026-12-30）：位置式置 yaw_valid=true（yaw_deg
    /// 可为 0° 正北）；速率式置 yaw_rate_valid=true（对准后 yaw_rate_dps=0
    /// 表示显式保持航向）。刹车/降级模式两者均为 false（不指定航向）。
    /// 消费方（VisualHandoverCoordinator）须据此填充 ControlIntent 的
    /// yaw_valid / yaw_rate_valid，不得再用数值非零推断通道有效性。
    bool yaw_valid = false;
    bool yaw_rate_valid = false;

    // ---- 状态标注 ----
    DegradedReason degraded_reason = DegradedReason::kNone;  // 降级原因
    bool coast_active = false;  // 本周期处于 Coast（is_predicted==true，§6.4）
    double beta_rel_deg = 0.0;  // 本周期去横滚耦合后的 NED 相对方位角（度，诊断/遥测用）
    double alpha_deg = 0.0;     // 本周期去姿态耦合后的真实俯仰角（度，诊断/遥测用）
    // 相对估计器输入诊断（来自 ControlSnapshot.target，只读回显，不参与控制决策）。
    bool estimate_position_valid = false;
    bool estimate_range_valid = false;
    bool estimate_coasting = false;
    std::int64_t measurement_age_ms = -1;
    std::int64_t range_age_ms = -1;
    double position_std_m = 0.0;
    double velocity_std_mps = 0.0;
    double forward_range_m = 0.0;
    double forward_range_std_m = 0.0;

    // ---- 距离通道 PID 分解（2026-12-04，整定/排查用） ----
    /// 只有本拍距离可用且真正进了 PID 才 valid=true；无距离/降级/刹车路径下
    /// valid=false（此时三项保持上一次值，不得据此判断闭环行为）。
    /// 调参必须看这组数：`error` 是"实际距离 − 期望距离"，`p/i/d_term` 是三项各自
    /// 贡献的 m/s，`raw` 是三项合成、`output` 是限幅后真正下发的速度。
    PidTerms distance_pid_terms;

    // ---- 目标 NED 速度前馈诊断（来自估计器目标速度） ----
    double heading_feedforward_dps = 0.0;  // 视线方位角速度前馈（度/秒）
    double vertical_feedforward_mps = 0.0; // 目标垂直速度前馈（NED 下正，m/s）
    double range_feedforward_mps = 0.0;    // 目标前向速度前馈（m/s）
};

}  // namespace drone::control
