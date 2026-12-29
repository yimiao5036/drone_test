#pragma once

// =============================================================================
// tracking_control_law.h —— 视觉跟踪主控律（TrackingControlLaw）
//
// 对应规格：docs/物理追踪思路.md
//   §4  水平航向控制（增益 → slew → 角速度限幅，位置式/速率式按配置）
//   §5  垂直/高度控制（统一速度支路：α → 垂直速度，原双支路已合并）
//   §6  距离控制（PID(Δd) → 前向速度；距离无效按配置降级，§6.3）
//   §6.4 Coast 清积分、判丢零速刹车
//   §7.1 超龄判定（姿态/视觉超龄 → 降级保持）
//   §8   统一限幅
//   §2.3 输出端随机体航向把机体系速度旋转为局部 NED
//
// 线程模型：单线程调用（状态机与控制线程），成员无锁、无堆对象；
// 日志仅状态切换点（刹车进出、降级切换），高频热路径不打日志。
// =============================================================================

#include <cstdint>

#include "control/line_of_sight.h"
#include "control/pid_controller.h"
#include "control/rate_limiter.h"
#include "control/tracking_config.h"
#include "control/tracking_types.h"
#include "control/visual_control_law.h"

namespace drone::control {

/// 视觉跟踪主控律：消费控制快照，输出限幅后的控制意图。
///
/// 2026-11-11 起实现 IVisualControlLaw：捕网与干扰共用本实现（剖面只做
/// 日志/诊断标注，不改变数学），撞击剖面由独立实现后续接入。状态机只依赖
/// 接口，不再直接持有本类型。
class TrackingControlLaw final : public IVisualControlLaw {
public:
    /// cfg：启动期加载的全量配置（值拷贝持有，运行期不再触碰配置源）
    /// profile：所属剖面；默认捕网，保持既有直接构造点的行为不变
    explicit TrackingControlLaw(
        const TrackingConfig& cfg,
        VisualProfile profile = VisualProfile::kNetCapture);

    /// 单周期控制计算（§7.1 固定周期持续运行）。
    /// now_ms：当前单调时钟毫秒；内部据此推算 dt 并做超龄判定。
    /// 流程：①超龄判定 → ②判丢刹车 → ③Coast 清积分 → ④像素→视线角
    ///       → ⑤水平航向 → ⑥垂直速度 → ⑦距离通道 → ⑧机体系→NED 旋转输出
    ControlOutput Update(const ControlSnapshot& snapshot, std::int64_t now_ms);

    /// 停止视觉闭环时清全部状态（积分、限幅器历史、节拍时钟，§6.4）
    void Reset() override;

    /// 所属拦截剖面（仅日志/诊断；控制回路不得据此分支）
    VisualProfile Profile() const override { return profile_; }

private:
    TrackingConfig cfg_;  // 配置值拷贝（运行期只读）
    VisualProfile profile_;  // 剖面标注（不参与数学）

    // ---- 预计算构件（构造期完成，热路径零分配） ----
    PixelToAngle pixel_to_beta_;   // 水平：x_offset → β_cam（§4.1）
    PixelToAngle pixel_to_alpha_;  // 垂直：y_offset → α_cam（§5.1）
    PidController distance_pid_;   // 距离通道 PID（§6.2）
    /// 速率式航向 PI（§4.2）：误差是 NED 相对方位角（度），输出偏航角速度。
    /// integral_gain=0 时退化为 2026-10 整定的纯 P（gain×β，逐位等价）。
    PidController yaw_pid_;
    /// 垂直速度 PI（§5）：误差是去姿态耦合后的真实俯仰角（度），输出 vz。
    /// integral_gain=0 时退化为既有纯 P（vz_gain×α）。
    PidController vz_pid_;

    // ---- 变化率限幅器（§8 / S6 首条指令限幅） ----
    SlewRateLimiter yaw_deg_limiter_;    // 位置式航向变化率（度/秒^2）
    SlewRateLimiter yaw_rate_limiter_;   // 速率式角速度变化率（度/秒^2）
    SlewRateLimiter vx_limiter_;         // 前向加速度限幅（米/秒^2）
    SlewRateLimiter vz_limiter_;         // 垂直加速度限幅（米/秒^2）

    // ---- 输入滤波与输入变化率限幅（2026-12-29，30Hz 外环） ----
    // 画面 LOS 输入（相机系角度，单位度）：一阶低通 + 变化率限幅；
    // 仅非预测实测帧更新，Coast 直接使用追踪器预测框并在恢复时重新初始化。
    bool los_filter_initialized_ = false;
    double filtered_beta_cam_deg_ = 0.0;
    double filtered_alpha_cam_deg_ = 0.0;
    SlewRateLimiter bearing_input_limiter_;
    SlewRateLimiter elevation_input_limiter_;
    // 目标前向距离输入：一阶低通 + 变化率限幅；距离无效/Coast/判丢/降级复位。
    bool distance_filter_initialized_ = false;
    double filtered_distance_m_ = 0.0;
    SlewRateLimiter distance_input_limiter_;
    // 目标 NED 速度（预测与前馈共用）：水平/垂直各自一阶低通，缺轴或
    // Coast/判丢/降级时复位，恢复时从原始值重新初始化。
    bool target_velocity_h_filter_initialized_ = false;
    bool target_velocity_d_filter_initialized_ = false;
    double filtered_target_vn_mps_ = 0.0;
    double filtered_target_ve_mps_ = 0.0;
    double filtered_target_vd_mps_ = 0.0;
    // 三路前馈输出低通：仅在门控有效时平滑，门控关闭立即清零并复位。
    bool feedforward_filter_initialized_ = false;
    double filtered_heading_ff_dps_ = 0.0;
    double filtered_vertical_ff_mps_ = 0.0;
    double filtered_range_ff_mps_ = 0.0;

    /// 清空输入滤波器状态（判丢/降级/Reset 时调用）。
    void ResetInputFilters();

    // ---- 节拍与状态（仅打日志用，不参与数学） ----
    std::int64_t last_now_ms_ = 0;                       // 上次计算时刻
    ControlMode last_mode_ = ControlMode::kDegradedHold; // 上次输出模式（状态切换日志）

    // ---- kExit 无距离计时（§6.3：持续无距离达 no_distance_exit_grace_ms
    //      才退出，任一有效距离帧重置） ----
    bool no_distance_active_ = false;        // 当前是否处于连续无距离状态
    std::int64_t no_distance_since_ms_ = 0;  // 连续无距离起始时刻（单调时钟）
};

}  // namespace drone::control
