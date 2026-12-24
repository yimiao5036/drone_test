/**
 * @file battery_guard.h
 * @brief 电池安全守卫纯逻辑模块（BatteryGuard：地面预检 + 飞行中低电/遥测失效防抖）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. 地面预检静态判据（ParametersReady / TelemetryReady / AboveThreshold /
 *      PreFlightReady / CheckAssignment）：唯一来源是 PX4 BAT_LOW_THR 与
 *      COM_LOW_BAT_ACT=0 参数以及电池遥测，机载不设本地百分比阈值；
 *   2. 飞行中每拍评估（Update）：仅在 S3/S4 与 S5~S10 且已注入控制接口时生效；
 *      遥测失效立即建议中止，电量 <= BAT_LOW_THR 连续满 `low_debounce` 后
 *      建议中止，单次架次最多锁存一次中止建议。
 *
 * 设计边界：
 *   - 无线程、不访问 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 仅返回结构化 `BatteryGuardDecision`，不直接调用 PX4 命令或切换状态。
 */
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "common/types.h"

namespace drone::state_machine {

/// 电池守卫单拍评估结论。
struct BatteryGuardDecision {
    bool should_abort = false;
    common::MissionAssignmentReason reason =
        common::MissionAssignmentReason::kNone;
    const char* detail = "";
};

/// 电池起飞门禁与飞行中守卫。
class BatteryGuard {
public:
    explicit BatteryGuard(std::chrono::milliseconds low_debounce);

    /// PX4 低电参数是否可用于自动起飞门禁：BAT_LOW_THR ∈ (0,100) 且
    /// COM_LOW_BAT_ACT == 0（Warning Only）。
    static bool ParametersReady(const common::FlightStateSnapshot& flight);

    /// 电池遥测是否可用：有效且剩余百分比为有限值。
    static bool TelemetryReady(const common::FlightStateSnapshot& flight);

    /// 剩余电量是否严格高于 PX4 低电阈值。
    static bool AboveThreshold(const common::FlightStateSnapshot& flight);

    /// 自动分配/起飞的总电池门禁：参数有效 + 遥测有效 + 高于阈值。
    static bool PreFlightReady(const common::FlightStateSnapshot& flight);

    /// 65014 分配预检：返回 kNone / kBatteryConfigUnknown /
    /// kBatteryTelemetryInvalid / kBatteryLow。
    static common::MissionAssignmentReason CheckAssignment(
        const common::FlightStateSnapshot& flight);

    /// 飞行中电池守卫生效阶段：S3/S4 与 S5~S10。
    static bool IsActiveMissionState(common::MissionState state);

    /// 飞行中每拍评估：若触发中止且未曾锁存，内部锁存并返回 should_abort=true。
    /// @param has_command_sender 是否具备控制能力（影子装配为 false 时不中止）
    BatteryGuardDecision Update(
        common::MissionState state,
        const std::optional<common::FlightStateSnapshot>& flight,
        uint64_t now_ms, bool has_command_sender);

    /// 仅重置防抖与锁存（新任务被受理或架次重置时调用）。
    void Reset();

    bool AbortLatched() const { return abort_latched_; }

private:
    static uint64_t ElapsedMs(uint64_t now_ms, uint64_t since_ms);
    BatteryGuardDecision LatchAbort(common::MissionAssignmentReason reason,
                                    const char* detail);

    std::chrono::milliseconds low_debounce_{0};
    std::optional<uint64_t> low_since_ms_;
    bool abort_latched_ = false;
};

}  // namespace drone::state_machine
