/**
 * @file battery_guard.cpp
 * @brief 电池安全守卫实现（从 MissionStateMachine 拆出，保持既有判据与语义不变）
 */
#include "state_machine/battery_guard.h"

#include <cmath>

namespace drone::state_machine {

BatteryGuard::BatteryGuard(std::chrono::milliseconds low_debounce)
    : low_debounce_(low_debounce) {}

uint64_t BatteryGuard::ElapsedMs(uint64_t now_ms, uint64_t since_ms) {
    return now_ms >= since_ms ? now_ms - since_ms : 0U;
}

bool BatteryGuard::ParametersReady(const common::FlightStateSnapshot& flight) {
    return flight.battery_low_threshold_valid &&
           flight.low_battery_action_valid &&
           flight.battery_low_threshold_pct > 0.f &&
           flight.battery_low_threshold_pct < 100.f &&
           flight.low_battery_action == 0;
}

bool BatteryGuard::TelemetryReady(const common::FlightStateSnapshot& flight) {
    return flight.battery_valid && flight.battery_remaining_valid &&
           std::isfinite(flight.battery_remaining_pct);
}

bool BatteryGuard::AboveThreshold(const common::FlightStateSnapshot& flight) {
    return TelemetryReady(flight) &&
           flight.battery_remaining_pct > flight.battery_low_threshold_pct;
}

bool BatteryGuard::PreFlightReady(const common::FlightStateSnapshot& flight) {
    return ParametersReady(flight) && TelemetryReady(flight) &&
           AboveThreshold(flight);
}

common::MissionAssignmentReason BatteryGuard::CheckAssignment(
    const common::FlightStateSnapshot& flight) {
    if (!ParametersReady(flight)) {
        return common::MissionAssignmentReason::kBatteryConfigUnknown;
    }
    if (!TelemetryReady(flight)) {
        return common::MissionAssignmentReason::kBatteryTelemetryInvalid;
    }
    if (!AboveThreshold(flight)) {
        return common::MissionAssignmentReason::kBatteryLow;
    }
    return common::MissionAssignmentReason::kNone;
}

bool BatteryGuard::IsActiveMissionState(common::MissionState state) {
    switch (state) {
        case common::MissionState::kArming:
        case common::MissionState::kTakeoff:
        case common::MissionState::kGpsApproach:
        case common::MissionState::kVisualHandover:
        case common::MissionState::kVisualTracking:
        case common::MissionState::kObstacleHold:
        case common::MissionState::kInterceptReady:
        case common::MissionState::kInterceptExecuting:
            return true;
        default:
            return false;
    }
}

void BatteryGuard::Reset() {
    abort_latched_ = false;
    low_since_ms_.reset();
}

BatteryGuardDecision BatteryGuard::LatchAbort(
    common::MissionAssignmentReason reason, const char* detail) {
    if (abort_latched_) {
        return {};
    }
    abort_latched_ = true;
    low_since_ms_.reset();
    return BatteryGuardDecision{true, reason, detail};
}

BatteryGuardDecision BatteryGuard::Update(
    common::MissionState state,
    const std::optional<common::FlightStateSnapshot>& flight, uint64_t now_ms,
    bool has_command_sender) {
    if (!has_command_sender) {
        low_since_ms_.reset();
        return {};
    }
    if (!IsActiveMissionState(state)) {
        low_since_ms_.reset();
        return {};
    }
    if (abort_latched_) {
        return {};
    }
    if (!flight.has_value()) {
        return LatchAbort(
            common::MissionAssignmentReason::kBatteryTelemetryInvalid,
            "飞行中缺少飞行状态快照");
    }
    if (!TelemetryReady(*flight)) {
        return LatchAbort(
            common::MissionAssignmentReason::kBatteryTelemetryInvalid,
            "电池遥测失效（电压/剩余量无效）");
    }
    const bool low = ParametersReady(*flight) &&
                     flight->battery_remaining_pct <=
                         flight->battery_low_threshold_pct;
    if (!low) {
        low_since_ms_.reset();
        return {};
    }
    if (!low_since_ms_.has_value()) {
        low_since_ms_ = now_ms;
    }
    if (ElapsedMs(now_ms, *low_since_ms_) <
        static_cast<uint64_t>(low_debounce_.count())) {
        return {};
    }
    return LatchAbort(common::MissionAssignmentReason::kBatteryLow,
                      "电池剩余电量不高于 PX4 BAT_LOW_THR");
}

}  // namespace drone::state_machine
