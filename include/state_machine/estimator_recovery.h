/**
 * @file estimator_recovery.h
 * @brief 估计器异常纯观测协调器（EstimatorRecovery，2026-12-23 分层架构下线主动抢控）
 *
 * 属于 drone/state_machine 模块。职责（2026-12-23 分层架构收口）：
 *   1. 统一持有并驱动 `EstimatorGuard`（纯观测判据，记录 L0 观测日志 / L1 预警 / L2 异常日志）；
 *   2. 严格遵守分层边界：**绝不主动发送 `DO_SET_MODE(HOLD/Offboard)` 或 `DISARM(400)`**，
 *      **绝不冻结任务（`Degraded()` 恒为 `false`、`FreezeStage()` 恒为 `kNone`）**；
 *   3. 估计器重置与底层保护完全交由 PX4 EKF2/Commander 原生处理，上层仅被动跟随 PX4 模式与
 *      `local_position_valid` 权威状态。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 保留既有查询接口签名与枚举以兼容状态机、65013 与测试编译，内部不再执行主动抢控或悬停自愈。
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

/// 估计器冻结阶段枚举（与 65013 字段编码同源；2026-12-23 下线主动冻结后恒为 kNone）。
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

/// 单拍评估决策输出（2026-12-23 纯观测模式下所有控制动作字段恒为 false）。
struct EstimatorRecoveryDecision {
    bool publish_reentry_hold_intent = false;
    float hold_x_m = 0.f;
    float hold_y_m = 0.f;
    float hold_z_m = 0.f;
    bool completed_recovery_to_return_home = false;
    bool triggered_by_gcs = false;
    bool transition_landing_to_disarmed = false;
};

/// 估计器异常纯观测协调器（不抢控、不切模式、不冻结任务）。
class EstimatorRecovery {
public:
    EstimatorRecovery(config::EstimatorGuardConfig guard_cfg,
                      config::RadarConfig radar_cfg,
                      std::chrono::milliseconds bootstrap_lead,
                      std::chrono::milliseconds command_retry);

    /// 每拍纯观测评估（仅记录 L0/L1/L2 日志与观测严重度，绝不发命令、不冻结任务）。
    EstimatorRecoveryDecision Step(const EstimatorRecoveryInput& input);

    /// 兼容接口：已下线冻结与空中 Offboard 重入，恒返回 false。
    bool BeginGcsTriggeredOffboard(uint64_t now_ms,
                                   const common::FlightStateSnapshot& flight,
                                   EstimatorRecoveryDecision* out_decision);

    /// 新架次复位（清空 guard 观测状态与节流计数）。
    void Reset();

    bool Enabled() const { return enabled_; }
    /// 已下线主动冻结：恒返回 false。
    bool Degraded() const { return false; }
    EstimatorSeverity Severity() const {
        return static_cast<EstimatorSeverity>(
            severity_.load(std::memory_order_acquire));
    }
    /// 已下线主动冻结：恒返回 kNone。
    EstimatorFreezeStage FreezeStage() const {
        return EstimatorFreezeStage::kNone;
    }
    /// 已下线空中自愈返航：恒返回 0。
    uint32_t RecoverCount() const { return 0U; }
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

    const config::EstimatorGuardConfig cfg_;
    const config::RadarConfig radar_;
    const bool enabled_;

    EstimatorGuard guard_;
    std::atomic<uint8_t> severity_{
        static_cast<uint8_t>(EstimatorSeverity::kOk)};

    uint64_t gps_glitch_obs_count_ = 0;
    uint64_t last_gps_glitch_stamp_ms_ = 0;
    uint64_t baro_mismatch_obs_count_ = 0;
    uint64_t last_baro_mismatch_stamp_ms_ = 0;
};

}  // namespace drone::state_machine
