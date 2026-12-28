/**
 * @file manual_command_router.cpp
 * @brief 65020 地面站人工指令路由/安全准入与 PX4 246 重启等待协调器实现。
 */
#include "state_machine/manual_command_router.h"

#include <spdlog/spdlog.h>

#include "communication/px4_link.h"

namespace drone::state_machine {

namespace {

constexpr uint16_t kMavCmdPreflightRebootShutdown = 246;
constexpr float kRebootShutdownActionReboot = 1.0F;
constexpr uint64_t kRebootRetryIntervalMs = 1000;
constexpr uint8_t kMavResultAccepted = 0;
constexpr uint8_t kMavResultDenied = 2;
constexpr uint8_t kMavResultUnsupported = 3;
constexpr uint8_t kMavResultFailed = 4;

bool ShouldLogThrottled(uint64_t count) {
    return count == 1 || (count % 100U) == 0;
}

}  // namespace

ManualCommandRouter::ManualCommandRouter(config::MissionConfig mission_config)
    : mission_(mission_config) {}

bool ManualCommandRouter::IsAirborneTaskState(common::MissionState state) {
    switch (state) {
        case common::MissionState::kGpsApproach:
        case common::MissionState::kVisualHandover:
        case common::MissionState::kVisualTracking:
        case common::MissionState::kObstacleHold:
        case common::MissionState::kInterceptReady:
        case common::MissionState::kInterceptExecuting:
        case common::MissionState::kPostIntercept:
            return true;
        default:
            return false;
    }
}

bool ManualCommandRouter::IsFlightOnGround(
    const common::FlightStateSnapshot& flight,
    std::optional<double> relative_alt_agl_m) {
    if (flight.landed_state_valid) {
        return flight.landed;
    }
    if (relative_alt_agl_m.has_value()) {
        return *relative_alt_agl_m <= kManualCommandResetGroundAltM;
    }
    return false;
}

void ManualCommandRouter::RecordExecutedCommandId(uint32_t command_id) {
    if (command_id != 0U) {
        last_mission_command_id_ = command_id;
    }
}

void ManualCommandRouter::RememberDeferredReturnAck(
    const common::MissionCommand& command) {
    deferred_return_ack_ = command;
}

std::optional<common::MissionCommand>
ManualCommandRouter::TakeDeferredReturnAck() {
    if (!deferred_return_ack_.has_value()) {
        return std::nullopt;
    }
    auto cmd = *deferred_return_ack_;
    deferred_return_ack_.reset();
    return cmd;
}

void ManualCommandRouter::ResetSortie() {
    px4_reboot_pending_.store(false, std::memory_order_release);
    px4_reboot_started_ms_ = 0;
    px4_reboot_command_ms_ = 0;
    px4_reboot_send_count_ = 0;
    px4_reboot_ack_seen_ = false;
    px4_reboot_offline_seen_ = false;
    px4_reboot_timeout_logged_ = false;
    px4_reboot_retry_exhausted_logged_ = false;
    last_px4_reboot_ms_ = 0;
    deferred_return_ack_.reset();
}

void ManualCommandRouter::ResetForStart() {
    ResetSortie();
    pending_host_lifecycle_action_.store(common::HostLifecycleAction::kNone,
                                         std::memory_order_release);
}

ManualCommandDecision ManualCommandRouter::RouteCommand(
    const ManualCommandInput& input) {
    ManualCommandDecision decision;
    const auto& command = input.command;

    // 同一条指令重发（地面站重试/链路重复）：只回执，不重复执行。
    if (command.command_id != 0U &&
        command.command_id == last_mission_command_id_) {
        SPDLOG_INFO("任务指令重复已忽略: command_id={} state={}",
                    command.command_id, static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kDuplicateCommand;
        return decision;
    }
    if (command.protocol_version != kManualCommandProtocolVersion) {
        SPDLOG_WARN("任务指令协议版本不支持: version={}（期望 {}）",
                    command.protocol_version, kManualCommandProtocolVersion);
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kUnsupportedVersion;
        return decision;
    }

    if (command.type == common::MissionCommandType::kResetState) {
        return RouteResetState(input);
    }
    if (command.type == common::MissionCommandType::kShutdownHost ||
        command.type == common::MissionCommandType::kRestartApp) {
        return RouteHostLifecycle(input);
    }
    if (command.type != common::MissionCommandType::kReturnHome) {
        SPDLOG_WARN("任务指令类型不支持: type={}",
                    static_cast<int>(command.type));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kUnsupportedCommand;
        return decision;
    }

    // ---- type=1 主动返航 ----
    if (input.mission_faulted) {
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kMissionFault;
        return decision;
    }
    if (input.estimator_freeze_active) {
        if (input.flight != nullptr &&
            input.estimator_freeze_stage ==
                EstimatorFreezeStage::kReadyForCommand) {
            decision.action = ManualCommandAction::kTryEstimatorGcsRecover;
            decision.publish_ack = false;
            return decision;
        }
        SPDLOG_WARN(
            "任务指令（主动返航）已拒绝: 估计器保护冻结中（{}）"
            " command_id={} state={}",
            input.estimator_freeze_stage == EstimatorFreezeStage::kVerifying
                ? "悬停复核中"
                : (input.estimator_freeze_stage ==
                           EstimatorFreezeStage::kReenteringOffboard
                       ? "正在重进Offboard"
                       : "永久锁死，不返航请人工接管"),
            command.command_id, static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kMissionFault;
        return decision;
    }

    if (input.state == common::MissionState::kReturnHome) {
        RecordExecutedCommandId(command.command_id);
        RememberDeferredReturnAck(command);
        SPDLOG_INFO("任务指令（主动返航）: 已在返航，按继续返航处理 command_id={}",
                    command.command_id);
        decision.action = ManualCommandAction::kContinueReturnHome;
        decision.ack_result = common::MissionCommandResult::kAccepted;
        decision.ack_reason = common::MissionCommandReason::kNone;
        return decision;
    }
    if (input.state == common::MissionState::kLanding) {
        SPDLOG_INFO("任务指令（主动返航）: 已在降落流程，回执完成 state={}",
                    static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kCompleted;
        decision.ack_reason = common::MissionCommandReason::kAlreadyReturning;
        return decision;
    }
    if (input.state == common::MissionState::kArming ||
        input.state == common::MissionState::kTakeoff) {
        RecordExecutedCommandId(command.command_id);
        decision.action = ManualCommandAction::kAbortTakeoffForReturn;
        decision.publish_ack = false;
        return decision;
    }
    if (IsAirborneTaskState(input.state)) {
        RecordExecutedCommandId(command.command_id);
        RememberDeferredReturnAck(command);
        SPDLOG_WARN("任务指令（主动返航）: state={} → S12 返航 command_id={}",
                    static_cast<int>(input.state), command.command_id);
        decision.action = ManualCommandAction::kAbortAirborneToReturn;
        decision.ack_result = common::MissionCommandResult::kAccepted;
        decision.ack_reason = common::MissionCommandReason::kNone;
        return decision;
    }

    SPDLOG_INFO("任务指令（主动返航）: 当前状态不可执行 state={}",
                static_cast<int>(input.state));
    decision.ack_result = common::MissionCommandResult::kRejected;
    decision.ack_reason = common::MissionCommandReason::kNotAirborne;
    return decision;
}

ManualCommandDecision ManualCommandRouter::RouteResetState(
    const ManualCommandInput& input) {
    ManualCommandDecision decision;
    const auto& command = input.command;

    if (input.mission_faulted) {
        SPDLOG_WARN("任务指令（重置状态）: 任务故障态拒绝，需人工处置 state={}",
                    static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kMissionFault;
        return decision;
    }

    const bool reset_reboot_requested =
        mission_.reset_reboot_px4 && input.command_sender_bound;
    const bool has_residual_latch =
        input.estimator_degraded || input.takeoff_unavailable_latched ||
        Px4RebootPending() || input.has_active_assignment ||
        input.consumed_airborne_mission;
    if (!reset_reboot_requested && !has_residual_latch &&
        (input.state == common::MissionState::kReady ||
         input.state == common::MissionState::kSelfCheck ||
         input.state == common::MissionState::kBoot)) {
        SPDLOG_INFO(
            "任务指令（重置状态）: 已在 S1/S2 且未要求重启飞控，回执完成 state={}",
            static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kCompleted;
        decision.ack_reason = common::MissionCommandReason::kNone;
        return decision;
    }

    // ① 遥测在线
    if (input.flight == nullptr || !input.flight->connected) {
        SPDLOG_WARN("任务指令（重置状态）: 飞控遥测不可用，拒绝 state={}",
                    static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kTelemetryStale;
        return decision;
    }
    const auto& flight = *input.flight;
    // ② 未上锁
    if (flight.armed) {
        SPDLOG_WARN("任务指令（重置状态）: 飞控仍上锁(armed)，拒绝 state={}",
                    static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kNotOnGround;
        return decision;
    }
    // ③ 已落地
    if (!IsFlightOnGround(flight, input.relative_alt_agl_m)) {
        SPDLOG_WARN(
            "任务指令（重置状态）: 未确认落地，拒绝 state={} landed_valid={} "
            "landed={}",
            static_cast<int>(input.state), flight.landed_state_valid ? 1 : 0,
            flight.landed ? 1 : 0);
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kNotOnGround;
        return decision;
    }
    // ④ tracker 仍在空中任务相只告警不拒绝
    if (input.consumed_airborne_mission && !input.assignment_terminal) {
        SPDLOG_WARN(
            "任务指令（重置状态）: tracker 仍在空中任务相，照常执行重置"
            "（ResetSortieState 会一并清空）");
    }
    // ⑤ 重启最小间隔保护
    if (mission_.reset_reboot_px4 && last_px4_reboot_ms_ != 0 &&
        input.now_ms >= last_px4_reboot_ms_ &&
        input.now_ms - last_px4_reboot_ms_ <
            static_cast<uint64_t>(mission_.reboot_min_interval.count())) {
        SPDLOG_WARN(
            "任务指令（重置状态）: 距上次重启仅 {}ms（最小间隔 {}ms），拒绝",
            input.now_ms - last_px4_reboot_ms_,
            mission_.reboot_min_interval.count());
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kDuplicateCommand;
        return decision;
    }

    RecordExecutedCommandId(command.command_id);
    decision.action = reset_reboot_requested
                          ? ManualCommandAction::kResetStateAndRebootPx4
                          : ManualCommandAction::kResetStateOnly;
    decision.ack_result = common::MissionCommandResult::kAccepted;
    decision.ack_reason = common::MissionCommandReason::kNone;
    return decision;
}

ManualCommandDecision ManualCommandRouter::RouteHostLifecycle(
    const ManualCommandInput& input) {
    ManualCommandDecision decision;
    const auto& command = input.command;
    const bool is_shutdown =
        command.type == common::MissionCommandType::kShutdownHost;
    const char* action_name = is_shutdown ? "整机关机" : "重启机载程序";
    const common::HostLifecycleAction action =
        is_shutdown ? common::HostLifecycleAction::kShutdownHost
                    : common::HostLifecycleAction::kRestartApp;

    if (!input.host_lifecycle_bound) {
        SPDLOG_WARN(
            "任务指令（{}）: 未注册生命周期执行器，拒绝 command_id={} state={}",
            action_name, command.command_id, static_cast<int>(input.state));
        decision.ack_result = common::MissionCommandResult::kRejected;
        decision.ack_reason = common::MissionCommandReason::kInternalError;
        return decision;
    }

    if (PendingHostLifecycleAction() != common::HostLifecycleAction::kNone) {
        SPDLOG_INFO(
            "任务指令（{}）: 生命周期动作已在执行中，回执完成 command_id={}",
            action_name, command.command_id);
        decision.ack_result = common::MissionCommandResult::kCompleted;
        decision.ack_reason = common::MissionCommandReason::kNone;
        return decision;
    }

    const bool px4_connected = input.flight != nullptr && input.flight->connected;
    if (px4_connected) {
        const auto& flight = *input.flight;
        if (flight.armed) {
            SPDLOG_WARN(
                "任务指令（{}）: 飞控已解锁(armed)，拒绝 command_id={} state={}",
                action_name, command.command_id, static_cast<int>(input.state));
            decision.ack_result = common::MissionCommandResult::kRejected;
            decision.ack_reason = common::MissionCommandReason::kNotOnGround;
            return decision;
        }
        if (!IsFlightOnGround(flight, input.relative_alt_agl_m)) {
            SPDLOG_WARN(
                "任务指令（{}）: 未确认落地，拒绝 command_id={} state={} "
                "landed_valid={} landed={}",
                action_name, command.command_id, static_cast<int>(input.state),
                flight.landed_state_valid ? 1 : 0, flight.landed ? 1 : 0);
            decision.ack_result = common::MissionCommandResult::kRejected;
            decision.ack_reason = common::MissionCommandReason::kNotOnGround;
            return decision;
        }
    } else {
        SPDLOG_WARN(
            "任务指令（{}）: 飞控遥测未连接，按地面/故障恢复策略放行 "
            "command_id={} state={}",
            action_name, command.command_id, static_cast<int>(input.state));
    }

    RecordExecutedCommandId(command.command_id);
    pending_host_lifecycle_action_.store(action, std::memory_order_release);
    SPDLOG_WARN(
        "任务指令（{}）已受理: command_id={} state={} px4_connected={} "
        "mission_faulted={}，回执后开始有序停机",
        action_name, command.command_id, static_cast<int>(input.state),
        px4_connected, input.mission_faulted);
    decision.action = ManualCommandAction::kInvokeHostLifecycle;
    decision.ack_result = common::MissionCommandResult::kAccepted;
    decision.ack_reason = common::MissionCommandReason::kNone;
    decision.lifecycle_action = action;
    return decision;
}

void ManualCommandRouter::BeginPx4Reboot(
    uint64_t now_ms, communication::IPx4CommandSender* command_sender) {
    px4_reboot_pending_.store(true, std::memory_order_release);
    px4_reboot_started_ms_ = now_ms;
    last_px4_reboot_ms_ = now_ms;
    SendPx4RebootCommand(now_ms, command_sender);
}

void ManualCommandRouter::MarkResetWithoutReboot(uint64_t now_ms) {
    last_px4_reboot_ms_ = now_ms;
}

bool ManualCommandRouter::SendPx4RebootCommand(
    uint64_t now_ms, communication::IPx4CommandSender* command_sender) {
    if (command_sender == nullptr) {
        return false;
    }
    ++px4_reboot_send_count_;
    px4_reboot_command_ms_ = now_ms;
    const bool queued = command_sender->SendCommand(
        kMavCmdPreflightRebootShutdown, kRebootShutdownActionReboot, 0.f, 0.f,
        0.f, 0.f, 0.f, 0.f);
    if (queued) {
        SPDLOG_INFO("PX4 重启命令已入队（246 param1=1，第 {} 次）",
                    px4_reboot_send_count_);
    } else {
        const uint64_t count = ++px4_reboot_fail_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("PX4 重启命令入队失败（第 {} 次，按 1s 重试）累计={}",
                        px4_reboot_send_count_, count);
        }
    }
    return queued;
}

Px4RebootStepDecision ManualCommandRouter::StepPx4RebootWait(
    const Px4RebootStepInput& input) {
    Px4RebootStepDecision decision;
    const uint64_t now_ms = input.now_ms;

    if (!input.px4_connected) {
        px4_reboot_offline_seen_ = true;
    } else if (input.px4_armed ||
               (input.px4_ground_state_known && !input.px4_on_ground)) {
        // 空中/解锁安全互锁：等待 246 重启期间若飞控被解锁或离地（例如首包丢包后飞手切遥控起飞），
        // 严禁继续重发 246 重启命令，立即中止重启等待并恢复常规监控。
        // 2026-12-28：仅在"确认离地"（landed_state 有效或相对高度可用）时触发；
        // 飞控重启/遥测未就绪导致落地状态未知时继续等待，不再误报 ERROR 并提前退出。
        px4_reboot_pending_.store(false, std::memory_order_release);
        last_px4_reboot_ms_ = 0;
        SPDLOG_ERROR(
            "PX4 重启安全互锁触发: 等待期间检测到飞控已解锁或离地"
            "（armed={} on_ground={}），立即取消 246 重发并退出重启等待",
            input.px4_armed ? 1 : 0, input.px4_on_ground ? 1 : 0);
        return decision;
    }
    // ① ACK 观察：只认本次重启之后的 ACK。
    if (!px4_reboot_ack_seen_ && input.command_sender != nullptr) {
        const common::CommandAckStatus ack = input.command_sender->AckStatus();
        if (ack.last_command == kMavCmdPreflightRebootShutdown &&
            ack.last_time_ms >= px4_reboot_started_ms_) {
            if (ack.last_result == kMavResultAccepted) {
                px4_reboot_ack_seen_ = true;
                SPDLOG_INFO(
                    "PX4 重启命令已确认（246 ACK accepted），等待飞控重新上线");
            } else if (ack.last_result == kMavResultDenied ||
                       ack.last_result == kMavResultUnsupported ||
                       ack.last_result == kMavResultFailed) {
                px4_reboot_pending_.store(false, std::memory_order_release);
                last_px4_reboot_ms_ = 0;  // 没真的重启，不占用最小间隔
                SPDLOG_WARN(
                    "PX4 拒绝重启（246 ACK result={}，2=DENIED 3=UNSUPPORTED "
                    "4=FAILED）：已清空任务状态，但飞控未重启，回 S2 READY。"
                    "原因多为固件未编入板级 reset 能力（**SITL 即如此**）或"
                    "解锁竞态；需要真重启请人工断电/重启飞控",
                    ack.last_result);
                decision.transition_to_ready = true;
                decision.transition_reason = "PX4 未执行重启（降级为只清状态）";
                return decision;
            }
        }
    }
    // ② 246 重发（未 ACK 且未用满次数）。
    const uint64_t retry_limit = static_cast<uint64_t>(mission_.reboot_retry);
    if (!px4_reboot_ack_seen_ && px4_reboot_send_count_ < retry_limit &&
        now_ms >= px4_reboot_command_ms_ &&
        now_ms - px4_reboot_command_ms_ >= kRebootRetryIntervalMs) {
        SendPx4RebootCommand(now_ms, input.command_sender);
    }
    if (!px4_reboot_ack_seen_ && !px4_reboot_retry_exhausted_logged_ &&
        px4_reboot_send_count_ >= retry_limit &&
        now_ms >= px4_reboot_command_ms_ &&
        now_ms - px4_reboot_command_ms_ >= kRebootRetryIntervalMs) {
        px4_reboot_retry_exhausted_logged_ = true;
        SPDLOG_WARN(
            "PX4 重启命令未收到 ACK（已发 {} 次，reboot_retry={}）：不再重发，"
            "继续等心跳",
            px4_reboot_send_count_, mission_.reboot_retry);
    }
    // ③ 完成判据：断连 + 恢复。
    if (input.px4_connected && px4_reboot_offline_seen_ &&
        input.has_navigation_for_gps) {
        px4_reboot_pending_.store(false, std::memory_order_release);
        decision.reboot_completed = true;
        SPDLOG_INFO(
            "PX4 重启完成: 断连已确认、心跳/3D fix/全局位置/Home 全部恢复，"
            "耗时 {:.1f}s（246 发送 {} 次 ACK={}），本拍起回到常规 S1→S2 判据",
            (now_ms - px4_reboot_started_ms_) / 1000.0, px4_reboot_send_count_,
            px4_reboot_ack_seen_ ? "已确认" : "未确认");
        return decision;
    }
    // ④ 超时：保持 S1，只报一次。
    if (!px4_reboot_timeout_logged_ &&
        now_ms >= px4_reboot_started_ms_ &&
        now_ms - px4_reboot_started_ms_ >=
            static_cast<uint64_t>(mission_.reboot_timeout.count())) {
        px4_reboot_timeout_logged_ = true;
        SPDLOG_ERROR(
            "PX4 重启超时: {}ms 内未恢复遥测（connected={} 断连已见={} "
            "246 发送 {} 次 ACK={}），保持 S1 并置 65013 bit10。"
            "重启不修复硬件（罗盘/振动会复发），请人工检查飞控与链路",
            mission_.reboot_timeout.count(), input.px4_connected ? 1 : 0,
            px4_reboot_offline_seen_ ? 1 : 0, px4_reboot_send_count_,
            px4_reboot_ack_seen_ ? "已确认" : "未确认");
    }
    return decision;
}

}  // namespace drone::state_machine
