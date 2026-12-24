/**
 * @file takeoff_supervisor.h
 * @brief S3/S4 自动起飞与爬升时序协调器（TakeoffSupervisor）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. S3 ARMING 时序：原点保持满 `bootstrap_lead` 后发一次 `DO_SET_MODE(6/0)`，
 *      观察到实际 6/0 后发一次 `ARM_DISARM(400, 1)`，观察到实际 `armed && Offboard`
 *      通知进入 S4；超时、ACK 非 ACCEPTED 或入队失败一律中止，绝不重试；
 *   2. S4 TAKEOFF 爬升：按 `climb_rate_mps` 逐拍推进 `z_cmd_` 至 `origin_z - height_m`，
 *      到达判据（z/xy/vz）连续稳定 `stable_time` 后通知进入 S5；空中离开 Offboard
 *      或超时按是否仍 Offboard 分流 S13（不空中 DISARM）；
 *   3. 爬升前馈计算：仅在目标下方超过交接余量时叠加 `-climb_rate_mps` 向上前馈，
 *      末段或向上过冲立即撤掉前馈防正反馈锁死；
 *   4. 地面中止单次 DISARM（`SendGroundDisarmOnce`）：仅由地面中止路径调用，最多 1 次。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 不直接切换 MissionState，只输出结构化 `TakeoffStepDecision`。
 */
#pragma once

#include <cstdint>

#include "common/types.h"
#include "config/config.h"

namespace drone::communication {
class IPx4CommandSender;
}

namespace drone::state_machine {

/// 自动起飞（S3/S4）内部时序阶段。
enum class TakeoffStage : uint8_t {
    kNone = 0,
    kOriginHold,    ///< S3：原点保持，等待 bootstrap_lead 后发 176
    kWaitOffboard,  ///< S3：已发 176，等待实际 6/0
    kWaitArmed,     ///< S3：已发 400，等待实际 armed
    kClimb,         ///< S4：逐拍爬升到任务高度
};

/// S3/S4 单拍输入。
struct TakeoffStepInput {
    const common::FlightStateSnapshot* flight = nullptr;
    float origin_x = 0.f;
    float origin_y = 0.f;
    float origin_z = 0.f;
    uint64_t state_entered_ms = 0;
    communication::IPx4CommandSender* command_sender = nullptr;
    uint64_t now_ms = 0;
};

/// S3/S4 单拍推进结果。
enum class TakeoffOutcome : uint8_t {
    kContinue = 0,
    kEnterTakeoff,            ///< S3→S4：已解锁且处于 Offboard
    kEnterGpsApproach,        ///< S4→S5：到达任务高度并稳定满 stable_time
    kAbortTakeoff,            ///< 统一走 AbortTakeoff（地面/空中分流）
    kClimbAirborneToLanding,  ///< S4 空中失控/离开 Offboard/高度超时 → S13
};

struct TakeoffStepDecision {
    TakeoffOutcome outcome = TakeoffOutcome::kContinue;
    common::MissionAssignmentReason reason =
        common::MissionAssignmentReason::kNone;
    const char* detail = "";
    bool mark_unavailable = false;
    bool px4_takeover = false;
};

/// S4 爬升位置意图参数（z 目标 + 垂直速度前馈）。
struct TakeoffClimbIntent {
    float target_z = 0.f;
    float vz_feedforward = 0.f;
};

/// S3/S4 自动解锁与爬升时序独立模块。
class TakeoffSupervisor {
public:
    explicit TakeoffSupervisor(config::TakeoffConfig config);

    /// 进入 S3 时初始化（记录 ACK 基线与原点 z）。
    void BeginArming(uint64_t now_ms, float origin_x, float origin_y,
                     float origin_z,
                     communication::IPx4CommandSender* command_sender);

    /// 进入 S4 时初始化（爬升目标从原点开始逐拍推进）。
    void BeginClimb(uint64_t now_ms, float origin_z);

    /// S3 单拍推进（调用方保证已连飞控且已注入 command_sender）。
    TakeoffStepDecision StepArming(const TakeoffStepInput& input);

    /// S4 单拍推进（调用方保证已连飞控且已注入 command_sender）。
    TakeoffStepDecision StepClimb(const TakeoffStepInput& input);

    /// 计算 S4 当前拍应下发的爬升 z 目标与向上前馈（末段/过冲撤除向上前馈）。
    TakeoffClimbIntent ComputeClimbIntent(
        const common::FlightStateSnapshot& flight, float origin_z) const;

    /// 本轮 S3 的 400 ARM 是否已收到 ACCEPTED ACK（用于地面中止防漏 DISARM）。
    bool ArmCommandAccepted(
        communication::IPx4CommandSender* command_sender) const;

    /// 地面中止单次 DISARM（仅地面路径调用，单次起飞最多发 1 次，绝不重试）。
    void SendGroundDisarmOnce(communication::IPx4CommandSender* command_sender);

    /// 新架次复位。
    void Reset();

    TakeoffStage Stage() const { return stage_; }
    float ClimbZCmd() const { return z_cmd_; }
    bool DisarmSent() const { return disarm_sent_; }

private:
    static uint64_t ElapsedMs(uint64_t now_ms, uint64_t since_ms);
    static bool IsPx4Offboard(const common::FlightStateSnapshot& flight);
    bool AckRejected(uint16_t command,
                     communication::IPx4CommandSender* command_sender) const;

    const config::TakeoffConfig config_;
    TakeoffStage stage_ = TakeoffStage::kNone;
    uint64_t stage_ms_ = 0;
    uint64_t last_tick_ms_ = 0;
    uint64_t stable_since_ms_ = 0;
    float z_cmd_ = 0.f;
    bool disarm_sent_ = false;
    uint64_t ack_baseline_matched_ = 0;
};

}  // namespace drone::state_machine
