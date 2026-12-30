#pragma once

// =============================================================================
// tracking_control_law.h —— 视觉跟踪主控律（TrackingControlLaw）
//
// 2026-12-30 完整重构：目标状态/速度/预测/门控全部来自 RelativeTargetEstimate
// （由 RelativeTargetEstimator 统一融合 OC-SORT 平滑 LOS 与双目测距并做时间
// 对齐/新息门控/Coast 状态机）。控制律唯一消费 ControlSnapshot：
//   - snapshot.target（相对 NED 位置/速度、position_valid/range_valid/coasting）；
//   - snapshot.visual_locked / visual_predicted / visual_stream_stale；
//   - 自机姿态与 NED 速度。
// 控制律不再消费像素坐标/相机角度/原始距离/旧 TargetState 速度，不做输入
// 变化率限幅、延迟预测外推（lead/fade）或 no_distance_action 降级动作；仅做
// 相对 NED 制导几何、PID/速度前馈、限幅与机体系→NED 旋转。
//
// 对应规格：docs/物理追踪思路.md
//   §4  水平航向控制（增益 → slew → 角速度限幅，位置式/速率式按配置）
//   §5  垂直/高度控制（统一速度支路：α → 垂直速度，仅 range_valid）
//   §6  距离控制（PID(Δd) → 前向速度；range_valid=false 时冻结前向/垂直）
//   §6.4 Coast 使用估计器输出（coast_active 仅诊断）；刹车/降级清 PID 与限幅
//   §7.1 超龄判定（姿态/视觉流超龄 → 降级保持）
//   §8   统一限幅
//   §2.3 输出端随机体航向把机体系速度旋转为局部 NED
//
// 线程模型：单线程调用（状态机与控制线程），成员无锁、无堆对象；
// 日志仅状态切换点（刹车进出、降级切换），高频热路径不打日志。
// =============================================================================

#include <cstdint>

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
    /// now_ms：当前单调时钟毫秒；内部据此推算 dt 并做姿态超龄判定。
    /// 流程：①姿态超龄 → ②视觉流超龄 → ③未锁定刹车 → ④估计位置无效降级
    ///       → ⑤相对 NED 几何（β_rel/α）与前馈 → ⑥航向 → ⑦垂直 → ⑧距离
    ///       → ⑨机体系→NED 旋转输出。
    ControlOutput Update(const ControlSnapshot& snapshot, std::int64_t now_ms);

    /// 停止视觉闭环时清全部状态（积分、限幅器历史、节拍时钟与模式记录，§6.4）
    void Reset() override;

    /// 所属拦截剖面（仅日志/诊断；控制回路不得据此分支）
    VisualProfile Profile() const override { return profile_; }

private:
    /// 清空 PID 与全部速率限幅器状态（进入刹车/降级与 Reset 共用）。
    /// 不清节拍时钟，避免降级期间的 dt 推算被重置。
    void ResetInternalControllers();

    TrackingConfig cfg_;     // 配置值拷贝（运行期只读）
    VisualProfile profile_;  // 剖面标注（不参与数学）

    // ---- 预计算构件（构造期完成，热路径零分配） ----
    PidController distance_pid_;  // 距离通道 PID（§6.2）
    /// 速率式航向 PI（§4.2）：误差是 NED 相对方位角（度），输出偏航角速度。
    /// integral_gain=0 时退化为纯 P（gain×β，逐位等价）。
    PidController yaw_pid_;
    /// 垂直速度 PI（§5）：误差是去姿态耦合后的真实俯仰角（度），输出 vz。
    /// integral_gain=0 时退化为纯 P（vz_gain×α）。
    PidController vz_pid_;

    // ---- 变化率限幅器（§8 / S6 首条指令限幅） ----
    SlewRateLimiter yaw_deg_limiter_;   // 位置式航向修正量变化率（度/秒）
    SlewRateLimiter yaw_rate_limiter_;  // 速率式角速度变化率（度/秒^2）
    SlewRateLimiter vx_limiter_;        // 前向加速度限幅（米/秒^2）
    SlewRateLimiter vz_limiter_;        // 垂直加速度限幅（米/秒^2）

    // ---- 节拍与状态（仅打日志用，不参与数学） ----
    std::int64_t last_now_ms_ = 0;                       // 上次计算时刻
    ControlMode last_mode_ = ControlMode::kDegradedHold; // 上次输出模式（状态切换日志）
};

}  // namespace drone::control
