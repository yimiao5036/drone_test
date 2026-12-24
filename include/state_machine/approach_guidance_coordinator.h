/**
 * @file approach_guidance_coordinator.h
 * @brief S5 接近制导、围栏预测限速/贴边保持、目标失效保持与看门狗协调器
 *        （ApproachGuidanceCoordinator）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. S5 接近段速度律驱动（`control::ApproachSpeedLaw`）：将目标估计与本机快照
 *      映射为带前馈与机头朝向的局部 NED `PositionIntentTarget`；
 *   2. 围栏停止点预测限速（`PredictiveFenceSpeedCap`）：沿实测速度方向计算刹停点，
 *      供 S5 接近、S6 冻结续发、S7 视觉伺服三条路径共用，并输出 bit8 预测越界标志；
 *   3. S5 贴边保持（`ApplyGuideEdgeHold`）：目标出区时在制导层将引导点钳回边界内、
 *      清零前馈并将限速压到 0.5m/s（带滞回释放），不中止任务；
 *   4. S5 目标失效“原地保持”与恢复迟滞（连续 `kHoldReleaseFreshFrames` 拍新鲜估计
 *      才退出保持），以及 S5 累计保持时长统计；
 *   5. S5 目标等待/丢失/累计保持看门狗（`StepTargetWatchdog`）；
 *   6. S5→S6 交接冻结目标管理（含 500ms 记忆新鲜度校验与估计点兜底）与 S6/S7 首拍前
 *      冻结位置意图续发。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 不直接切换 MissionState 或发布 Topic，只输出结构化意图与看门狗中止决策。
 */
#pragma once

#include <cstdint>
#include <optional>

#include "common/types.h"
#include "config/config.h"
#include "control/approach_speed_law.h"

namespace drone::state_machine {

/// 位置类意图目标（S5/S6 引导、目标保持、围栏保持、S12 返航、S13 降落共用）。
struct PositionIntentTarget {
    float x = 0.f;
    float y = 0.f;
    float z = 0.f;
    uint8_t frame_id = 0;
    float feedforward_vx_mps = 0.f;
    float feedforward_vy_mps = 0.f;
    float feedforward_vz_mps = 0.f;
    uint8_t feedforward_valid_mask = 0;
    bool yaw_valid = false;
    float yaw_deg = 0.f;
    float max_speed_mps = 0.f;
};

/// 位置类意图来源。
enum class PositionIntentSource : uint8_t {
    kNone = 0,
    kEstimate,
    kFrozen,
    kHold,
    kTargetOutsideHold,
    kFenceHold,
};

/// 构造配置（收敛 ApproachSpeedLaw + Fence + Takeoff 看门狗子集）。
struct ApproachGuidanceConfig {
    config::ApproachConfig approach;
    double max_speed_mps = 10.0;
    config::FenceConfig fence;
    config::TakeoffConfig takeoff;
};

/// S5 目标等待/丢失/累计保持看门狗输入。
struct TargetWatchdogInput {
    common::MissionState state = common::MissionState::kBoot;
    bool command_sender_bound = false;
    bool mission_abort_latched = false;
    bool has_fresh_assigned_target = false;
    uint64_t now_ms = 0;
};

/// S5 目标看门狗决策。
struct TargetWatchdogDecision {
    bool should_abort = false;
    common::MissionAssignmentReason reason =
        common::MissionAssignmentReason::kNone;
    const char* detail = "";
};

/// 位置引导意图单拍评估输入（S5/S6/S7）。
struct ApproachPositionInput {
    common::MissionState state = common::MissionState::kBoot;
    bool estimation_inputs_active = false;
    bool command_sender_bound = false;
    bool s7_servo_started = false;
    uint32_t assigned_target_id = 0;
    bool has_fresh_estimate = false;
    const common::TargetState* latest_estimated = nullptr;
    const common::FlightStateSnapshot* latest_flight = nullptr;
    common::FencePolygonNed fence_polygon;
    uint64_t now_ms = 0;
};

/// 位置引导意图单拍输出。
struct ApproachPositionOutput {
    bool publish_intent = false;
    PositionIntentTarget target;
    /// 低位原因码（7=地面站任务，9=目标失效原地保持）。
    uint32_t reason_low = 7;
};

/// S5 接近制导、贴边保持、目标保持与看门狗独立模块（无线程、显式时间戳）。
class ApproachGuidanceCoordinator {
public:
    explicit ApproachGuidanceCoordinator(const ApproachGuidanceConfig& config);

    /// 每拍开头清零预测越界告警标记并按拍累计 S5 目标保持时长。
    void BeginTick(uint64_t now_ms);

    /// 进入 S5 时启动目标等待/丢失/保持看门狗。
    void BeginTargetWatchdog(uint64_t now_ms, bool command_sender_bound,
                             uint32_t assigned_target_id);

    /// 目标保持簿记复位（per-S5 语义）。
    void ResetTargetHold();

    /// S5 看门狗单拍评估。
    TargetWatchdogDecision StepTargetWatchdog(const TargetWatchdogInput& input);

    /// 围栏停止点预测限速（供 S5/S6/S7 共用）；命中时置位 `FencePredictedBreach()`。
    std::optional<double> PredictiveFenceSpeedCap(
        const common::FencePolygonNed& polygon,
        const common::FlightStateSnapshot* flight);

    /// S5/S6/S7 位置类意图单拍评估。
    ApproachPositionOutput StepPositionIntent(const ApproachPositionInput& input);

    /// S5→S6 冻结最后位置目标（优先新鲜 S5 意图记忆，过期/缺失退回估计点兜底）。
    void FreezeHandoverTarget(const common::FlightStateSnapshot* flight,
                              const common::TargetState* latest_estimated,
                              uint64_t now_ms);

    /// 停止位置类意图发布（幂等；若当前处于目标保持则按统一口径打印结束日志）。
    void StopPositionIntent(const char* reason, uint64_t now_ms);

    /// 交接段收口：清空冻结目标、S5 记忆并复位接近速度律。
    void ResetHandoverSegment();

    /// 标记外层发布了目标出区保持或围栏原地保持意图（维护来源状态机）。
    void MarkExternalHoldSource(PositionIntentSource source);

    /// 新分配接受时复位看门狗与保持计数。
    void ResetForNewAssignment();

    /// 新架次全量复位。
    void ResetSortie();

    /// 清除目标丢失计时器（中止时调用）。
    void ClearTargetLostTimer() { target_lost_since_ms_.reset(); }

    /// 诊断/状态查询。
    PositionIntentSource IntentSource() const { return position_intent_source_; }
    bool TargetHoldActive() const {
        return position_intent_source_ == PositionIntentSource::kHold;
    }
    bool FencePredictedBreach() const { return fence_predicted_breach_; }
    bool* GuideEdgeHoldPtr() { return &guide_edge_hold_; }
    bool GuideEdgeHold() const { return guide_edge_hold_; }
    bool HasFrozenTarget() const { return frozen_position_target_.has_value(); }
    uint64_t TargetHoldAccumulatedMs() const {
        return target_hold_accumulated_ms_;
    }

private:
    static uint64_t ElapsedMs(uint64_t now_ms, uint64_t since_ms);
    static void ApplyHeadingToward(PositionIntentTarget& target,
                                   const common::FlightStateSnapshot* flight,
                                   double px, double py);
    bool HoldAllowed(const ApproachPositionInput& input) const;
    ApproachPositionOutput BuildHoldIntent(const ApproachPositionInput& input);
    void ReleaseHoldIfActive(const char* reason, uint64_t now_ms);
    ApproachPositionOutput BuildEstimateGuidedIntent(
        const ApproachPositionInput& input);
    ApproachPositionOutput BuildFrozenHandoverIntent(
        const ApproachPositionInput& input);
    void ApplyGuideEdgeHold(PositionIntentTarget& position_target,
                            const common::TargetState& target,
                            const common::FencePolygonNed& polygon,
                            const common::FlightStateSnapshot* flight);

    const config::FenceConfig fence_;
    const config::TakeoffConfig takeoff_;
    control::ApproachSpeedLaw approach_law_;

    PositionIntentSource position_intent_source_ = PositionIntentSource::kNone;
    bool guide_edge_hold_ = false;
    uint64_t guide_edge_hold_count_ = 0;
    bool fence_predicted_breach_ = false;
    uint64_t fence_predict_count_ = 0;

    bool approach_speed_law_logged_ = false;
    uint64_t approach_law_skip_count_ = 0;
    uint64_t approach_diag_last_ms_ = 0;

    std::optional<PositionIntentTarget> frozen_position_target_;
    std::optional<PositionIntentTarget> last_s5_position_target_;
    uint64_t last_s5_position_target_ms_ = 0;
    std::optional<common::TargetState> last_intent_target_;
    uint64_t intent_stale_count_ = 0;

    uint64_t target_wait_started_ms_ = 0;
    bool assigned_target_acquired_ = false;
    std::optional<uint64_t> target_lost_since_ms_;
    std::optional<uint64_t> target_hold_started_ms_;
    uint64_t target_hold_accumulated_ms_ = 0;
    uint64_t target_hold_count_ = 0;
    uint32_t fresh_estimate_streak_ = 0;
    uint64_t last_evaluate_ms_ = 0;
    bool hold_logged_ = false;
};

}  // namespace drone::state_machine
