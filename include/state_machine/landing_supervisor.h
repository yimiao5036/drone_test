/**
 * @file landing_supervisor.h
 * @brief S13 两段降落协调器（LandingSupervisor：高空纯垂直线性减速至 5m 内 + S13b 交 PX4 AUTO.LAND）
 *
 * 属于 drone/state_machine 模块。职责（2026-12-23 分层降落重构）：
 *   1. S13 入口高度直判：进入 S13 时若相对高度已 ≤ `descend_target_ag_m`（默认 5.0m）
 *      且垂速平稳（|vz| ≤ `handover_vz_mps`），当拍直接转 S13b 下发 `DO_SET_MODE(AUTO.LAND 4/6)`；
 *   2. S13a 高空纯垂直线性减速：高于 5.0m 时一次性锁存进入时刻的实际水平位置 `(locked_xy_)`
 *      与当前航向 `(locked_yaw_deg_)`，只改 Z 向下推进（彻底消除斜降与低速横向拖拽漂移）；
 *      在 `[descend_target_ag_m, descend_slow_zone_m]`（默认 5m~7m）内沿单一线性斜坡将降速从
 *      `descend_speed_mps`（1.0 m/s）平滑收敛至 `descend_slow_speed_mps`（0.25 m/s），
 *      保留 8m 雷达边界迟滞、只降不升、过冲直交与超时兜底；
 *   3. S13b 交 PX4 AUTO.LAND：确认前按锁存 XY/航向与当前高度原地稳住并按 `command_retry`
 *      重试 `DO_SET_MODE(4/6)`，确认（模式或 ACK result=0）后停发意图由状态机 1 拍撤控；
 *   4. 安全红线（裁决 D5）：**物理上绝不发送 `MAV_CMD_COMPONENT_ARM_DISARM(400)`**，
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

/// S13a/S13b 共享常量。
constexpr double kLandingMinSpeedMps = 0.05;
constexpr double kLandingOvershootEpsilonM = 0.05;

/// S13 降落位置意图输出（由 MissionStateMachine 发布到 ControlIntent Topic）。
struct LandingIntentCommand {
    common::Vec2Ned home_xy{};  ///< S13a/S13b 锁存的当前水平锚点（纯垂直降落，不再拉向旧 Home）
    double target_z = 0.0;
    double speed_limit_mps = 0.0;
    bool yaw_valid = false;
    double yaw_deg = 0.0;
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
    /// 非空表示本拍需要发布降落位置意图（S13a 纯垂直下降或 S13b 确认前原地保持）。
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

    /// S13a 线性下降速度剖面（纯函数，单调连续、恒 >= min_speed > 0）：
    /// - alt >= descend_slow_zone_m：descend_speed_mps；
    /// - descend_target_ag_m < alt < descend_slow_zone_m：线性减速 descend_speed_mps → descend_slow_speed_mps；
    /// - alt <= descend_target_ag_m：descend_slow_speed_mps。
    static double ComputeDescentSpeed(double relative_alt_m,
                                      const config::LandingConfig& cfg);

private:
    struct Geometry {
        common::Vec2Ned anchor_xy{};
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

    void LockCurrentHorizontalAndYaw(const common::FlightStateSnapshot& flight);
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
    bool entry_alt_checked_ = false;
    bool xy_locked_ = false;
    common::Vec2Ned locked_xy_{};
    bool yaw_locked_ = false;
    double locked_yaw_deg_ = 0.0;
    uint64_t handover_hold_since_ms_ = 0;
    bool handover_confirmed_ = false;
    bool handover_confirmed_logged_ = false;
    uint64_t intent_unusable_streak_ = 0;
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
