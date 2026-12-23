/**
 * @file landing_supervisor.h
 * @brief S13 两段降落协调器（LandingSupervisor：S13a 受控下降 + 雷达迟滞 + S13b 交 PX4 AUTO.LAND）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. S13a 机载受控下降：Home 围栏前置检查、8m 雷达量程边界迟滞（防边缘闪切）、
 *      高空水平预归中、低空水平漂移防抖、过冲直交 AUTO.LAND、只降不升位置目标与
 *      分段线性下降速度剖面、下降超时与交段保持判据；
 *   2. S13b 交 PX4 AUTO.LAND：确认前原高度保持控制权并按 `command_retry` 重试
 *      `DO_SET_MODE(4/6)`，确认（模式或 ACK result=0）后停发意图；
 *   3. 安全红线（裁决 D5）：**物理上绝不发送 `MAV_CMD_COMPONENT_ARM_DISARM(400)`**，
 *      仅监视 `landed_state_valid && landed && !armed` 通知主状态机收口 S14。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 私有状态完全内聚，进入 S13 调用 `Enter()`、架次重置调用 `Reset()`。
 */
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "common/types.h"
#include "config/config.h"

namespace drone::communication {
class IPx4CommandSender;
}

namespace drone::state_machine {

/// S13a/S13b 共享常量（冻结值，与 docs/降落与估计器保护重构方案-2026-11-25.md 同源）。
constexpr double kLandingMinSpeedMps = 0.05;
constexpr double kLandingOvershootEpsilonM = 0.05;

/// S13 降落位置意图输出（由 MissionStateMachine 发布到 ControlIntent Topic）。
struct LandingIntentCommand {
    common::Vec2Ned home_xy{};
    double target_z = 0.0;
    double speed_limit_mps = 0.0;
};

/// S13 单拍输入（由 MissionStateMachine 组装）。
struct LandingStepInput {
    const common::FlightStateSnapshot* flight = nullptr;
    std::optional<common::Vec2Ned> home_xy;
    std::optional<double> base_z;
    bool home_inside_fence = true;
    communication::IPx4CommandSender* command_sender = nullptr;
    uint64_t now_ms = 0;
};

/// S13 单拍决策输出。
struct LandingStepDecision {
    /// true 表示已观测到 landed_state_valid && landed && !armed，可收口 S14。
    bool transition_to_disarmed = false;
    /// 非空表示本拍需要发布降落位置意图（S13a 下降或 S13b 确认前保持）。
    std::optional<LandingIntentCommand> intent;
};

/// S13a/S13b 两段降落独立模块。
class LandingSupervisor {
public:
    LandingSupervisor(config::LandingConfig landing_config,
                      config::RadarConfig radar_config,
                      std::chrono::milliseconds command_retry);

    /// 进入 S13 LANDING 时初始化两段降落状态。
    void Enter(uint64_t now_ms, bool has_command_sender, bool px4_takeover);

    /// 单拍推进 S13a/S13b（仅在状态机处于 kLanding 时调用）。
    LandingStepDecision Step(const LandingStepInput& input);

    /// 新架次复位（清理接管、重试与 S13a 内部状态）。
    void Reset();

    /// 外部已确认 PX4 接管降落（例如任务中离开 Offboard 转被动监控）。
    void MarkTakeover() { takeover_ = true; }

    bool Takeover() const { return takeover_; }
    bool InDescentPhase() const { return descent_phase_; }
    bool HandoverConfirmed() const { return handover_confirmed_; }

    /// S13a 分段线性下降速度剖面（纯函数，单调连续、恒 >= min_speed > 0）。
    static double ComputeDescentSpeed(double relative_alt_m,
                                      const config::LandingConfig& cfg);

private:
    struct Geometry {
        common::Vec2Ned home_xy{};
        double base_z = 0.0;
        double relative_alt_m = 0.0;
        common::HeightSource height_source = common::HeightSource::kNone;
        std::optional<double> ekf_relative_alt_m;
        common::RadarRejectReason radar_reject =
            common::RadarRejectReason::kNone;
        double horizontal_m = 0.0;
        double ground_speed_mps = 0.0;
    };

    static bool ShouldLogThrottled(uint64_t count);

    std::optional<Geometry> ComputeGeometry(
        const LandingStepInput& input) const;
    void ApplyRadarHysteresis(const common::FlightStateSnapshot& flight,
                              uint64_t now_ms, Geometry& geo);
    void EnterHandover();
    void StepDescent(const LandingStepInput& input,
                     LandingStepDecision& decision);
    void StepHandover(const LandingStepInput& input,
                      LandingStepDecision& decision);

    const config::LandingConfig landing_;
    const config::RadarConfig radar_;
    const std::chrono::milliseconds command_retry_;

    bool command_sent_ = false;
    uint64_t command_ms_ = 0;
    uint64_t ack_baseline_matched_ = 0;
    bool takeover_ = false;
    bool command_unavailable_logged_ = false;
    uint64_t command_fail_count_ = 0;
    bool wait_px4_disarm_logged_ = false;

    bool descent_phase_ = false;
    uint64_t descent_started_ms_ = 0;
    bool fence_checked_ = false;
    uint64_t handover_hold_since_ms_ = 0;
    bool handover_confirmed_ = false;
    bool handover_confirmed_logged_ = false;
    uint64_t intent_unusable_streak_ = 0;
    uint64_t drift_since_ms_ = 0;
    bool pre_center_active_ = false;
    bool pre_center_done_ = false;
    uint64_t pre_center_started_ms_ = 0;
    double pre_center_hold_z_ = 0.0;
    bool descent_timeout_warned_ = false;
    bool height_source_logged_ = false;
    bool radar_locked_ = false;
    bool radar_hold_valid_ = false;
    uint32_t radar_acquire_streak_ = 0;
    uint32_t radar_lost_streak_ = 0;
    double last_radar_agl_m_ = 0.0;
    double last_radar_local_z_m_ = 0.0;
    bool px4_reject_warned_ = false;
    uint64_t intent_fail_count_ = 0;
    uint64_t diag_last_ms_ = 0;
    uint64_t hold_intent_ms_ = 0;
};

}  // namespace drone::state_machine
