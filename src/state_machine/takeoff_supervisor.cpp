/**
 * @file takeoff_supervisor.cpp
 * @brief S3/S4 自动起飞与爬升时序协调器实现（从 MissionStateMachine 拆出，保持既有语义与日志文案不变）
 */
#include "state_machine/takeoff_supervisor.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <spdlog/spdlog.h>

#include "communication/px4_link.h"

namespace drone::state_machine {
namespace {

constexpr uint16_t kMavCmdDoSetMode = 176;
constexpr uint16_t kMavCmdComponentArmDisarm = 400;
constexpr float kMavModeFlagCustomModeEnabled = 1.0F;
constexpr float kPx4MainModeOffboard = 6.0F;
constexpr float kPx4SubModeOffboard = 0.0F;
constexpr uint8_t kPx4FlightMainModeOffboard = 6;
constexpr uint8_t kPx4FlightSubModeOffboard = 0;
constexpr double kClimbHandoverMeters = 0.25;

}  // namespace

TakeoffSupervisor::TakeoffSupervisor(config::TakeoffConfig config)
    : config_(std::move(config)) {}

uint64_t TakeoffSupervisor::ElapsedMs(uint64_t now_ms, uint64_t since_ms) {
    return now_ms >= since_ms ? now_ms - since_ms : 0U;
}

bool TakeoffSupervisor::IsPx4Offboard(
    const common::FlightStateSnapshot& flight) {
    return flight.flight_mode == kPx4FlightMainModeOffboard &&
           flight.flight_sub_mode == kPx4FlightSubModeOffboard;
}

void TakeoffSupervisor::Reset() {
    stage_ = TakeoffStage::kNone;
    stage_ms_ = 0;
    last_tick_ms_ = 0;
    stable_since_ms_ = 0;
    z_cmd_ = 0.f;
    disarm_sent_ = false;
    ack_baseline_matched_ = 0;
}

void TakeoffSupervisor::BeginArming(
    uint64_t now_ms, float origin_x, float origin_y, float origin_z,
    communication::IPx4CommandSender* command_sender) {
    stage_ = TakeoffStage::kOriginHold;
    stage_ms_ = now_ms;
    last_tick_ms_ = now_ms;
    stable_since_ms_ = 0;
    z_cmd_ = origin_z;
    disarm_sent_ = false;
    ack_baseline_matched_ =
        command_sender != nullptr ? command_sender->AckStatus().matched_count : 0;
    SPDLOG_INFO("S3 自动起飞开始: origin=({:.2f},{:.2f},{:.2f}) "
                "bootstrap_lead={}ms mode_timeout={}ms arm_timeout={}ms",
                static_cast<double>(origin_x), static_cast<double>(origin_y),
                static_cast<double>(origin_z), config_.bootstrap_lead.count(),
                config_.mode_timeout.count(), config_.arm_timeout.count());
}

void TakeoffSupervisor::BeginClimb(uint64_t now_ms, float origin_z) {
    stage_ = TakeoffStage::kClimb;
    stage_ms_ = now_ms;
    last_tick_ms_ = now_ms;
    stable_since_ms_ = 0;
    z_cmd_ = origin_z;
    SPDLOG_INFO("S4 自动爬升开始: 高度 {:.2f}m 爬升率 {:.2f}m/s "
                "到达判据 z±{:.2f}m xy±{:.2f}m vz≤{:.2f}m/s 稳定 {}ms",
                config_.height_m, config_.climb_rate_mps,
                config_.z_tolerance_m, config_.xy_tolerance_m,
                config_.max_vz_mps, config_.stable_time.count());
}

bool TakeoffSupervisor::AckRejected(
    uint16_t command, communication::IPx4CommandSender* command_sender) const {
    if (command_sender == nullptr) {
        return false;
    }
    const auto ack = command_sender->AckStatus();
    if (ack.matched_count <= ack_baseline_matched_) {
        return false;
    }
    return ack.last_command == command && ack.last_result != 0 &&
           ack.last_result != 5;
}

bool TakeoffSupervisor::ArmCommandAccepted(
    communication::IPx4CommandSender* command_sender) const {
    if (command_sender == nullptr) {
        return false;
    }
    const auto ack = command_sender->AckStatus();
    return ack.matched_count > ack_baseline_matched_ &&
           ack.last_command == kMavCmdComponentArmDisarm &&
           ack.last_result == 0;
}

void TakeoffSupervisor::SendGroundDisarmOnce(
    communication::IPx4CommandSender* command_sender) {
    if (disarm_sent_ || command_sender == nullptr) {
        return;
    }
    disarm_sent_ = true;
    const bool queued = command_sender->SendCommand(
        kMavCmdComponentArmDisarm, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
    if (queued) {
        SPDLOG_INFO("地面中止 DISARM 命令已入队（仅一次）");
    } else {
        SPDLOG_WARN("地面中止 DISARM 入队失败（不重试，交 PX4/人工处置）");
    }
}

TakeoffStepDecision TakeoffSupervisor::StepArming(
    const TakeoffStepInput& input) {
    TakeoffStepDecision dec;
    if (input.flight == nullptr || input.command_sender == nullptr) {
        return dec;
    }
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    switch (stage_) {
        case TakeoffStage::kOriginHold: {
            const uint64_t held_ms = ElapsedMs(now_ms, input.state_entered_ms);
            if (held_ms < static_cast<uint64_t>(config_.bootstrap_lead.count())) {
                return dec;
            }
            const bool queued = input.command_sender->SendCommand(
                kMavCmdDoSetMode, kMavModeFlagCustomModeEnabled,
                kPx4MainModeOffboard, kPx4SubModeOffboard, 0.f, 0.f, 0.f, 0.f);
            if (!queued) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kBootstrapTimeout;
                dec.detail = "176 DO_SET_MODE 入队失败";
                return dec;
            }
            stage_ = TakeoffStage::kWaitOffboard;
            stage_ms_ = now_ms;
            SPDLOG_INFO("S3 起飞模式命令已入队: DO_SET_MODE(176) p1={} p2={} "
                        "p3={}（本次起飞仅一次）",
                        static_cast<double>(kMavModeFlagCustomModeEnabled),
                        static_cast<double>(kPx4MainModeOffboard),
                        static_cast<double>(kPx4SubModeOffboard));
            return dec;
        }
        case TakeoffStage::kWaitOffboard: {
            if (AckRejected(kMavCmdDoSetMode, input.command_sender)) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kModeTimeout;
                dec.detail = "176 ACK 非 ACCEPTED";
                return dec;
            }
            if (IsPx4Offboard(flight)) {
                const bool queued = input.command_sender->SendCommand(
                    kMavCmdComponentArmDisarm, 1.f, 0.f, 0.f, 0.f, 0.f, 0.f,
                    0.f);
                if (!queued) {
                    dec.outcome = TakeoffOutcome::kAbortTakeoff;
                    dec.reason = common::MissionAssignmentReason::kArmTimeout;
                    dec.detail = "400 ARM_DISARM 入队失败";
                    return dec;
                }
                stage_ = TakeoffStage::kWaitArmed;
                stage_ms_ = now_ms;
                SPDLOG_INFO("S3 已进入 Offboard(6/0)，解锁命令已入队: "
                            "ARM_DISARM(400) p1=1（本次起飞仅一次）");
                return dec;
            }
            if (ElapsedMs(now_ms, stage_ms_) >=
                static_cast<uint64_t>(config_.mode_timeout.count())) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kModeTimeout;
                dec.detail = "等待实际 Offboard(6/0) 超时";
            }
            return dec;
        }
        case TakeoffStage::kWaitArmed: {
            if (AckRejected(kMavCmdComponentArmDisarm, input.command_sender)) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kPreflightFailed;
                dec.detail = "400 ARM ACK 非 ACCEPTED（PX4 预检/健康检查未通过）";
                return dec;
            }
            if (AckRejected(kMavCmdDoSetMode, input.command_sender)) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kModeTimeout;
                dec.detail = "176 ACK 非 ACCEPTED（等待解锁期间）";
                return dec;
            }
            if (flight.armed && IsPx4Offboard(flight)) {
                dec.outcome = TakeoffOutcome::kEnterTakeoff;
                return dec;
            }
            if (!IsPx4Offboard(flight)) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kModeTimeout;
                dec.detail = "等待解锁期间 PX4 离开 Offboard";
                return dec;
            }
            if (ElapsedMs(now_ms, stage_ms_) >=
                static_cast<uint64_t>(config_.arm_timeout.count())) {
                dec.outcome = TakeoffOutcome::kAbortTakeoff;
                dec.reason = common::MissionAssignmentReason::kArmTimeout;
                dec.detail = "等待实际 armed 超时";
            }
            return dec;
        }
        case TakeoffStage::kClimb:
        case TakeoffStage::kNone:
            return dec;
    }
    return dec;
}

TakeoffStepDecision TakeoffSupervisor::StepClimb(
    const TakeoffStepInput& input) {
    TakeoffStepDecision dec;
    if (input.flight == nullptr) {
        return dec;
    }
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    if (!flight.armed || !IsPx4Offboard(flight)) {
        if (!flight.landed) {
            dec.outcome = TakeoffOutcome::kClimbAirborneToLanding;
            dec.reason = common::MissionAssignmentReason::kModeTimeout;
            dec.detail = "S4 PX4 接管/离开 Offboard";
            dec.mark_unavailable = !flight.armed;
            dec.px4_takeover = true;
            SPDLOG_WARN("S4 中 PX4 离开 Offboard 或失锁: mode={}/{} armed={} "
                        "landed={}，停止爬升并让权（S13 仅监控）",
                        flight.flight_mode, flight.flight_sub_mode,
                        flight.armed, flight.landed);
            return dec;
        }
        dec.outcome = TakeoffOutcome::kAbortTakeoff;
        dec.reason = common::MissionAssignmentReason::kModeTimeout;
        dec.detail = "S4 仍在地面但未 armed/Offboard";
        return dec;
    }

    const double goal_z = static_cast<double>(input.origin_z) - config_.height_m;
    const uint64_t dt_ms =
        now_ms >= last_tick_ms_ ? now_ms - last_tick_ms_ : 0;
    last_tick_ms_ = now_ms;
    if (dt_ms > 0) {
        const double step =
            config_.climb_rate_mps * static_cast<double>(dt_ms) / 1000.0;
        const double candidate = static_cast<double>(z_cmd_) - step;
        z_cmd_ = static_cast<float>(candidate <= goal_z ? goal_z : candidate);
    }

    if (ElapsedMs(now_ms, input.state_entered_ms) >=
        static_cast<uint64_t>(config_.height_timeout.count())) {
        if (!(flight.armed && !flight.landed)) {
            dec.outcome = TakeoffOutcome::kAbortTakeoff;
            dec.reason = common::MissionAssignmentReason::kTakeoffTimeout;
            dec.detail = "S4 等待到达任务高度超时（仍在地面）";
            return dec;
        }
        const bool offboard = IsPx4Offboard(flight);
        dec.outcome = TakeoffOutcome::kClimbAirborneToLanding;
        dec.reason = common::MissionAssignmentReason::kTakeoffTimeout;
        dec.detail = offboard ? "起飞爬升超时，AUTO.LAND"
                              : "起飞爬升超时，PX4 已接管";
        dec.px4_takeover = !offboard;
        SPDLOG_WARN("起飞爬升超时（height_timeout={}ms）：{}",
                    config_.height_timeout.count(),
                    offboard ? "PX4 仍在 Offboard，进入 S13 发 AUTO.LAND"
                             : "PX4 已离开 Offboard，停发让权并仅监控（S13）");
        return dec;
    }

    if (!flight.local_position_valid) {
        stable_since_ms_ = 0;
        return dec;
    }
    const double z_error =
        std::fabs(static_cast<double>(flight.local_z_m) - goal_z);
    const double xy_error = std::hypot(
        static_cast<double>(flight.local_x_m) - static_cast<double>(input.origin_x),
        static_cast<double>(flight.local_y_m) - static_cast<double>(input.origin_y));
    const double abs_vz = std::fabs(static_cast<double>(flight.vz_mps));
    if (z_error > config_.z_tolerance_m || xy_error > config_.xy_tolerance_m ||
        abs_vz > config_.max_vz_mps) {
        stable_since_ms_ = 0;
        return dec;
    }
    if (stable_since_ms_ == 0) {
        stable_since_ms_ = now_ms;
    }
    if (ElapsedMs(now_ms, stable_since_ms_) <
        static_cast<uint64_t>(config_.stable_time.count())) {
        return dec;
    }
    SPDLOG_INFO("起飞到达任务高度: z={:.2f}（原点 z0={:.2f}，高度 {:.2f}m），"
                "进入 GPS_APPROACH",
                static_cast<double>(flight.local_z_m),
                static_cast<double>(input.origin_z), config_.height_m);
    dec.outcome = TakeoffOutcome::kEnterGpsApproach;
    return dec;
}

TakeoffClimbIntent TakeoffSupervisor::ComputeClimbIntent(
    const common::FlightStateSnapshot& flight, float origin_z) const {
    const double goal_z = static_cast<double>(origin_z) - config_.height_m;
    const double handover_m =
        std::max(kClimbHandoverMeters, config_.z_tolerance_m);
    // 只有位置有效且已进入/越过交接高度带时才回落到终点并撤除前馈；
    // 局部位置失效期间继续使用 z_cmd_ 斜坡目标与向上爬升前馈，避免
    // target_z 直接跳到 goal_z（恢复有效后会形成回拉阶跃）。若斜坡本身已
    // 走完到 goal_z，无论位置是否有效都不再保留向上前馈，防止持续顶高。
    const bool reached_handover =
        flight.local_position_valid &&
        static_cast<double>(flight.local_z_m) <= goal_z + handover_m;
    const bool ramp_complete =
        static_cast<float>(z_cmd_) <= static_cast<float>(goal_z);
    TakeoffClimbIntent out;
    if (reached_handover || ramp_complete) {
        out.target_z = static_cast<float>(goal_z);
        out.vz_feedforward = 0.f;
    } else {
        out.target_z = z_cmd_;
        out.vz_feedforward = static_cast<float>(-config_.climb_rate_mps);
    }
    return out;
}

}  // namespace drone::state_machine
