/**
 * @file manual_command_router.h
 * @brief 65020 地面站人工指令路由/安全准入与 PX4 246 重启等待协调器（ManualCommandRouter）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. 65020 协议版本校验、幂等 command_id 去重（仅在实际执行动作的分支占槽，
 *      被版本/类型/状态守卫拒执的指令不污染幂等槽位）；
 *   2. 全类型 65020 指令仲裁与安全准入：
 *      - `kReturnHome`（type=1）：故障态/估计器冻结（支持待确认态触发地面站自愈返航）/
 *        已在返航（重置停滞计时）/已在降落（kCompleted）/起飞阶段/空中任务态（S5~S11）/地面态分流；
 *      - `kResetState`（type=2）：非故障、遥测在线、未上锁（!armed）、已落地（PX4 landed 优先，
 *        缺失时退化相对高度 ≤0.5m）、重启最小间隔保护；
 *      - `kShutdownHost`（type=3）/ `kRestartApp`（type=4）：回调已注入、幂等保护、
 *        飞控在线强制 `!armed && on_ground`，飞控离线/故障态放行；
 *   3. 延迟终态 65021 回执管理（§11.6 E 项）：主动返航受理后登记，S14 补 `kCompleted`、
 *      S16 补 `kRejected/kMissionFault`；
 *   4. PX4 246 重启等待状态机（P4b）：首包发送、1s 有限重试、ACK 拒绝/不支持降级回 S2、
 *      先见断连再见导航恢复完成判据、超时置 65013 bit10。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - `Px4RebootPending()` 与 `PendingHostLifecycleAction()` 使用原子变量支持跨线程只读查询；
 *   - 不直接切换 MissionState 或发布 Topic，只输出结构化决策交由状态机统一落盘。
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <optional>

#include "common/types.h"
#include "config/config.h"
#include "state_machine/estimator_recovery.h"

namespace drone::communication {
class IPx4CommandSender;
}

namespace drone::state_machine {

/// 65020 协议版本常量（与 GroundStationLink 同源）。
constexpr uint8_t kManualCommandProtocolVersion = 1;
/// 重置/停机准入兜底地面高度门限（m，仅 landed_state_valid=false 时使用）。
constexpr double kManualCommandResetGroundAltM = 0.5;

/// 65020 指令路由结果动作。
enum class ManualCommandAction : uint8_t {
    kReplyAckOnly = 0,          ///< 仅发布 65021 回执（拒绝/重复/已完成）
    kTryEstimatorGcsRecover,    ///< 估计器冻结待确认态：由状态机尝试触发地面站重进 Offboard
    kContinueReturnHome,        ///< 已在 S12：重置停滞计时并回 kAccepted
    kAbortTakeoffForReturn,     ///< S3/S4：走 AbortTakeoff，由状态机按是否进入 S12 决定回执
    kAbortAirborneToReturn,     ///< S5~S11：中止空中任务切 S12 并回 kAccepted
    kResetStateAndRebootPx4,    ///< 校验通过：清任务状态并启动 PX4 246 重启等待（转 S1）
    kResetStateOnly,            ///< 校验通过：仅清任务状态不重启 PX4（转 S2）
    kInvokeHostLifecycle,       ///< 校验通过：先回 kAccepted 再触发关机/重启程序回调
};

/// 65020 单条指令路由输入快照。
struct ManualCommandInput {
    common::MissionCommand command;
    common::MissionState state = common::MissionState::kBoot;
    uint64_t now_ms = 0;
    const common::FlightStateSnapshot* flight = nullptr;
    /// 相对起飞点高度（仅 landed_state_valid=false 时用于落地兜底判定）。
    std::optional<double> relative_alt_agl_m;
    bool mission_faulted = false;
    bool estimator_degraded = false;
    bool estimator_freeze_active = false;
    EstimatorFreezeStage estimator_freeze_stage = EstimatorFreezeStage::kNone;
    bool takeoff_unavailable_latched = false;
    bool has_active_assignment = false;
    bool consumed_airborne_mission = false;
    bool assignment_terminal = false;
    bool command_sender_bound = false;
    bool host_lifecycle_bound = false;
};

/// 65020 单条指令路由决策。
struct ManualCommandDecision {
    ManualCommandAction action = ManualCommandAction::kReplyAckOnly;
    /// true 表示路由层已确定要发布的 65021 回执；kAbortTakeoffForReturn 和
    /// kTryEstimatorGcsRecover 需由调用方按执行结果决定回执。
    bool publish_ack = true;
    common::MissionCommandResult ack_result =
        common::MissionCommandResult::kRejected;
    common::MissionCommandReason ack_reason =
        common::MissionCommandReason::kNone;
    common::HostLifecycleAction lifecycle_action =
        common::HostLifecycleAction::kNone;
};

/// PX4 246 重启等待单拍输入。
struct Px4RebootStepInput {
    bool px4_connected = false;
    bool has_navigation_for_gps = false;
    communication::IPx4CommandSender* command_sender = nullptr;
    uint64_t now_ms = 0;
    /// 安全互锁：若等待重启期间飞控已解锁或离地，立即取消 246 重发并退出等待。
    bool px4_armed = false;
    bool px4_on_ground = true;
    /// 落地状态是否已知（2026-12-28）：重启/遥测未就绪时 landed_state 与相对
    /// 高度都可能不可用，此时"未知"不得当成"确认离地"触发安全互锁误报。
    bool px4_ground_state_known = true;
};

/// PX4 246 重启等待单拍决策。
struct Px4RebootStepDecision {
    bool transition_to_ready = false;
    const char* transition_reason = "";
    bool reboot_completed = false;
};

/// 65020 人工指令路由器与 PX4 246 重启协调器。
class ManualCommandRouter {
public:
    explicit ManualCommandRouter(config::MissionConfig mission_config);

    /// 判断状态是否属于可被 65020 主动返航中止的空中任务态（S5~S11）。
    static bool IsAirborneTaskState(common::MissionState state);

    /// 评估单条 65020 指令，输出路由动作、65021 回执语义，并维护幂等/延迟回执槽位。
    ManualCommandDecision RouteCommand(const ManualCommandInput& input);

    /// 登记已真正执行的 command_id（供 kTryEstimatorGcsRecover 成功时回填）。
    void RecordExecutedCommandId(uint32_t command_id);

    /// 登记待补终态 65021 的主动返航指令（§11.6 E 项）。
    void RememberDeferredReturnAck(const common::MissionCommand& command);

    /// 取出并清空待补终态 65021 指令（进入 S14/S16 时由状态机调用）。
    std::optional<common::MissionCommand> TakeDeferredReturnAck();

    /// 启动 PX4 246 重启等待并发送首次 246 命令（ResetSortie 之后调用）。
    void BeginPx4Reboot(uint64_t now_ms,
                        communication::IPx4CommandSender* command_sender);

    /// 记录一次未重启 PX4 的重置时刻（ResetSortie 之后调用）。
    void MarkResetWithoutReboot(uint64_t now_ms);

    /// PX4 246 重启等待单拍推进。
    Px4RebootStepDecision StepPx4RebootWait(const Px4RebootStepInput& input);

    /// 单次任务（per-sortie）复位：清空重启等待与延迟回执（保留 command_id 幂等记忆）。
    void ResetSortie();

    /// 启动复位：除 ResetSortie 外一并清零挂起的宿主机生命周期动作标志。
    void ResetForStart();

    /// 跨线程只读状态查询。
    bool Px4RebootPending() const {
        return px4_reboot_pending_.load(std::memory_order_acquire);
    }
    bool Px4RebootTimeoutActive() const { return px4_reboot_timeout_logged_; }
    common::HostLifecycleAction PendingHostLifecycleAction() const {
        return pending_host_lifecycle_action_.load(std::memory_order_acquire);
    }
    uint32_t LastExecutedCommandId() const { return last_mission_command_id_; }
    bool HasDeferredReturnAck() const {
        return deferred_return_ack_.has_value();
    }

private:
    ManualCommandDecision RouteResetState(const ManualCommandInput& input);
    ManualCommandDecision RouteHostLifecycle(const ManualCommandInput& input);
    bool SendPx4RebootCommand(uint64_t now_ms,
                              communication::IPx4CommandSender* command_sender);
    static bool IsFlightOnGround(const common::FlightStateSnapshot& flight,
                                 std::optional<double> relative_alt_agl_m);

    const config::MissionConfig mission_;

    uint32_t last_mission_command_id_ = 0;
    std::optional<common::MissionCommand> deferred_return_ack_;
    std::atomic<common::HostLifecycleAction> pending_host_lifecycle_action_{
        common::HostLifecycleAction::kNone};

    // PX4 246 重启等待状态（P4b）
    std::atomic<bool> px4_reboot_pending_{false};
    uint64_t px4_reboot_started_ms_ = 0;
    uint64_t px4_reboot_command_ms_ = 0;
    uint64_t px4_reboot_send_count_ = 0;
    bool px4_reboot_ack_seen_ = false;
    bool px4_reboot_offline_seen_ = false;
    bool px4_reboot_timeout_logged_ = false;
    bool px4_reboot_retry_exhausted_logged_ = false;
    uint64_t px4_reboot_fail_count_ = 0;
    uint64_t last_px4_reboot_ms_ = 0;
};

}  // namespace drone::state_machine
