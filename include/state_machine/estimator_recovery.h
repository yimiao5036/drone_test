/**
 * @file estimator_recovery.h
 * @brief 估计器保护处置与悬停自愈返航协调器（EstimatorRecovery）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. 统一持有并驱动 `EstimatorGuard`（L0 观测日志 / L1 可疑仅告警 / L2 硬故障锁存）；
 *   2. L2 硬故障控制权处置：有限重试切 `AUTO.LOITER(HOLD 4/3)` 并校验 ACK/模式
 *      （飞手处于手动接管模式时绝不争控），冻结期间 10s 存活摘要；
 *   3. 悬停 5 项健康复核（链路新鲜度、飞控状态位、二次跳变、独立高度源一致、
 *      悬停姿态与速度收敛），单次架次最多 `max_recover_attempts` 次自愈机会；
 *   4. 空中 HOLD(4/3) → Offboard(6/0) 预发悬停流重入：支持自动返航或地面站 65020
 *      确认触发，切回 Offboard(6/0) 后重武装 `EstimatorGuard`（保留告警文本水位与
 *      已用自愈次数）并通知主状态机按起飞点 WGS84 重投影进入 S12 返航。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 绝不主动发送 `MAV_CMD_COMPONENT_ARM_DISARM(400)`。
 */
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "common/types.h"
#include "config/config.h"
#include "state_machine/estimator_guard.h"

namespace drone::communication {
class IPx4CommandSender;
}

namespace drone::state_machine {

/// 估计器冻结后悬停复核与自愈返航生命周期（与 65013 字段编码同源）。
enum class EstimatorFreezeStage : uint8_t {
    kNone = 0,
    kVerifying = 1,
    kReadyForCommand = 2,
    kReenteringOffboard = 3,
    kPermanentLock = 4,
};

/// 单拍评估输入（由 MissionStateMachine 组装）。
struct EstimatorRecoveryInput {
    const common::FlightStateSnapshot* flight = nullptr;
    common::MissionState mission_state = common::MissionState::kBoot;
    const char* mission_state_name = "BOOT";
    bool near_takeoff_or_landing = false;
    std::optional<double> ekf_alt_for_recovery;
    communication::IPx4CommandSender* command_sender = nullptr;
    uint64_t now_ms = 0;
};

/// 单拍评估决策输出。
struct EstimatorRecoveryDecision {
    /// true 表示重进 Offboard 阶段需发布空中悬停引导意图（bit31|bit30）。
    bool publish_reentry_hold_intent = false;
    float hold_x_m = 0.f;
    float hold_y_m = 0.f;
    float hold_z_m = 0.f;

    /// true 表示飞控已切回 Offboard(6/0) 且完成解冻，主状态机应切入 S12 WGS84 重投影返航。
    bool completed_recovery_to_return_home = false;
    bool triggered_by_gcs = false;

    /// true 表示冻结期间在 S13 观测到 landed && !armed，主状态机应正常收口 S14。
    bool transition_landing_to_disarmed = false;
};

/// 估计器 L0/L1/L2 处置、悬停 5 项复核与空中 Offboard 自愈协调器。
class EstimatorRecovery {
public:
    EstimatorRecovery(config::EstimatorGuardConfig guard_cfg,
                      config::RadarConfig radar_cfg,
                      std::chrono::milliseconds bootstrap_lead,
                      std::chrono::milliseconds command_retry);

    /// 每拍更新（含 L0 观测日志、L1 预警、L2 HOLD 处置、5 项复核与 Offboard 重入）。
    EstimatorRecoveryDecision Step(const EstimatorRecoveryInput& input);

    /// 65020 主动返航在 `kReadyForCommand` 态受理触发空中 Offboard 重入。
    /// 若当前不是 kReadyForCommand 返回 false；否则占用 1 次额度并填充悬停意图。
    bool BeginGcsTriggeredOffboard(uint64_t now_ms,
                                   const common::FlightStateSnapshot& flight,
                                   EstimatorRecoveryDecision* out_decision);

    /// 新架次复位（清空 guard 锁存、自愈次数、重试计数与观测去重）。
    void Reset();

    bool Enabled() const { return enabled_; }
    bool Degraded() const { return degraded_.load(std::memory_order_acquire); }
    EstimatorSeverity Severity() const {
        return static_cast<EstimatorSeverity>(
            severity_.load(std::memory_order_acquire));
    }
    EstimatorFreezeStage FreezeStage() const { return freeze_stage_; }
    uint32_t RecoverCount() const { return recover_count_; }
    const config::EstimatorGuardConfig& Config() const { return cfg_; }
    const EstimatorGuardThresholds& Thresholds() const {
        return guard_.Thresholds();
    }
    const EstimatorGuardResult& GuardResult() const { return guard_.result(); }

    /// PX4 主模式是否属于飞手手动接管模式（MANUAL/ALTCTL/POSCTL/ACRO/STABILIZED）。
    static bool IsPx4ManualTakeoverMode(uint8_t main_mode);
    static EstimatorGuardThresholds ToThresholds(
        const config::EstimatorGuardConfig& cfg);
    static std::string FormatThreeHeights(
        const common::FlightStateSnapshot& flight, uint64_t now_ms,
        const config::RadarConfig& radar);
    static std::string FormatEstimatorDiag(
        const common::FlightStateSnapshot& flight);

private:
    static bool ShouldLogThrottled(uint64_t count);

    const char* CheckRecoveryHealthTick(
        const EstimatorRecoveryInput& input,
        bool require_motion_convergence = true);
    void AdvanceRecoveryVerify(const EstimatorRecoveryInput& input,
                               EstimatorRecoveryDecision& decision);
    void BeginOffboardReentry(uint64_t now_ms,
                              const common::FlightStateSnapshot& flight,
                              bool by_gcs,
                              EstimatorRecoveryDecision& decision);
    void AbortOffboardReentryToLock(uint64_t now_ms,
                                    const common::FlightStateSnapshot& flight,
                                    communication::IPx4CommandSender* sender,
                                    const char* reason);
    void AdvanceOffboardReentry(const EstimatorRecoveryInput& input,
                                EstimatorRecoveryDecision& decision);
    void CompleteRecoveryToReturnHome(
        const common::FlightStateSnapshot& flight,
        EstimatorRecoveryDecision& decision);
    void UpdateHoldModeCommand(uint64_t now_ms,
                               const common::FlightStateSnapshot& flight,
                               communication::IPx4CommandSender* sender,
                               bool force_now);

    const config::EstimatorGuardConfig cfg_;
    const config::RadarConfig radar_;
    const std::chrono::milliseconds bootstrap_lead_;
    const std::chrono::milliseconds command_retry_;
    const bool enabled_;

    EstimatorGuard guard_;
    std::atomic<bool> degraded_{false};
    std::atomic<uint8_t> severity_{
        static_cast<uint8_t>(EstimatorSeverity::kOk)};

    EstimatorFreezeStage freeze_stage_ = EstimatorFreezeStage::kNone;
    uint32_t recover_count_ = 0;
    uint64_t verify_started_ms_ = 0;
    uint64_t stable_since_ms_ = 0;
    bool prev_local_valid_ = false;
    uint64_t prev_local_stamp_ms_ = 0;
    double prev_local_x_ = 0.0;
    double prev_local_y_ = 0.0;
    double prev_local_z_ = 0.0;
    double prev_local_vx_ = 0.0;
    double prev_local_vy_ = 0.0;
    double prev_local_vz_ = 0.0;
    std::string last_fail_reason_;
    uint64_t offboard_started_ms_ = 0;
    uint64_t offboard_cmd_ms_ = 0;
    uint32_t offboard_cmd_attempts_ = 0;
    bool triggered_by_gcs_ = false;
    float hold_x_ = 0.f;
    float hold_y_ = 0.f;
    float hold_z_ = 0.f;

    uint64_t degraded_since_ms_ = 0;
    bool mode_queued_ = false;
    bool mode_confirmed_ = false;
    uint64_t mode_attempts_ = 0;
    uint64_t mode_max_attempts_ = 3;
    bool mode_exhausted_logged_ = false;
    uint64_t mode_ms_ = 0;
    uint64_t mode_ack_baseline_matched_ = 0;
    bool mode_unavailable_logged_ = false;
    uint64_t freeze_diag_ms_ = 0;

    uint64_t gps_glitch_obs_count_ = 0;
    uint64_t last_gps_glitch_stamp_ms_ = 0;
    uint64_t baro_mismatch_obs_count_ = 0;
    uint64_t last_baro_mismatch_stamp_ms_ = 0;
};

}  // namespace drone::state_machine
