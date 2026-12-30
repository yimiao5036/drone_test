/**
 * @file visual_handover_coordinator.h
 * @brief S5~S7 视觉交接与视觉伺服制导协调器（VisualHandoverCoordinator）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. 主目标视觉状态与双目测距输入归口与换轨防污染（0035 复盘）：
 *      视觉换轨立即作废旧轨道距离快照与最近有效测距缓存；晚到的旧轨道测距
 *      样本仅作为无效占位驱动失效计时，绝不污染最近有效测距；
 *   2. 交接层独立迟滞计数（LOCKED 按 `frame_sequence` 去重递增、LOST 按条递增）；
 *   3. 四边非对称视场余量 + 测距新鲜度 + 视觉创新门限的交接进入判据；
 *   4. S5→S6→S7 状态推进与 S7 四条独立退出路径（视觉断流含合法 Coast 口径、
 *      测距连续失效、视觉 LOST 连续帧、伺服未启动超时）；
 *   5. S7 视觉伺服意图计算：封装 `IVisualControlLaw`（机体系→NED 速度/刹车）、
 *      围栏预测限速/贴边悬停清零平移速度、遥测异步 CSV 记录与 1Hz 摘要/降级节流；
 *   6. S7 期间 1Hz 热备份（卡尔曼估计）断粮核对（只告警不退出）。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 不直接切换 MissionState 或发布 Topic，只输出结构化决策与待发布 ControlIntent。
 */
#pragma once

#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>

#include "common/types.h"
#include "config/config.h"
#include "control/line_of_sight.h"
#include "control/relative_target_estimator.h"
#include "control/tracking_types.h"
#include "control/visual_control_law.h"

namespace drone::state_machine {

/// 视觉交接进入判据输入（纯数据，便于单测与诊断复现）。
struct HandoverInputs {
    common::VisualTargetStatus visual;  ///< 最新视觉稳定性状态
    bool distance_valid = false;        ///< 双目距离有效
    bool distance_fresh = false;        ///< 双目距离未超龄
    double los_azimuth_deg = 0.0;       ///< 视线方位角（左负右正，度）
    double los_elevation_deg = 0.0;     ///< 视线俯仰角（上负下正，度）
    double fow_half_left_deg = 0.0;     ///< 视场左侧半角（正值，度）
    double fow_half_right_deg = 0.0;    ///< 视场右侧半角（正值，度）
    double fow_half_up_deg = 0.0;       ///< 视场上方半角（正值，度）
    double fow_half_down_deg = 0.0;     ///< 视场下方半角（正值，度）
    double innovation_distance_m =
        std::numeric_limits<double>::quiet_NaN();  ///< 视觉观测与预测水平距离
};

/// 四边非对称视场余量判定纯函数。
bool AzimuthExceedsFov(const HandoverInputs& in, double margin_deg);
bool ElevationExceedsFov(const HandoverInputs& in, double margin_deg);
bool HandoverEntryConditionsMet(const HandoverInputs& in,
                                const config::HandoverConfig& cfg);

/// 构造参数（直接对应 MissionStateMachineConfig 中的视觉/交接子集）。
struct VisualHandoverConfig {
    config::HandoverConfig handover;
    int64_t visual_stale_ms = 200;
    int64_t distance_stale_ms = 500;
    uint64_t intent_valid_for_ms = 300;
    control::TrackingConfig tracking;
    control::VisualProfile visual_profile =
        control::VisualProfile::kNetCapture;
};

/// 交接状态推进单拍输入（S5/S6/S7）。
struct HandoverStepInput {
    common::MissionState state = common::MissionState::kBoot;
    bool has_fresh_estimate = false;
    double innovation_distance_m = std::numeric_limits<double>::quiet_NaN();
    uint64_t now_ms = 0;
    /// 当前飞控状态（可空）。用于在 S5/S6 提前运行相对估计器，进入 S7 时
    /// 估计器已处于 Tracking/Coasting，避免入口首帧才初始化造成空窗。
    const common::FlightStateSnapshot* flight = nullptr;
};

/// 交接状态推进单拍动作。
enum class HandoverStepAction : uint8_t {
    kStay = 0,
    kEnterVisualHandover,    ///< S5→S6：调用方先冻结位置目标再切 S6
    kEnterVisualTracking,    ///< S6→S7：验证通过切 S7
    kFallbackToGpsApproach,  ///< S6/S7→S5：已复位本段交接迟滞，调用方清冻结目标并切 S5
};

struct HandoverStepDecision {
    HandoverStepAction action = HandoverStepAction::kStay;
    const char* transition_reason = "";
};

/// S7/S9/S10 视觉伺服单拍输入。
struct VisualServoStepInput {
    const common::FlightStateSnapshot* flight = nullptr;
    /// 围栏停止点预测限速（nullopt 表示不限速）。
    std::optional<double> fence_speed_cap_mps;
    double fence_hold_speed_mps = 0.15;
    uint64_t now_ms = 0;
};

/// S7/S9/S10 视觉伺服单拍输出。
struct VisualServoStepDecision {
    /// 待发布的局部 NED 速度/零速刹车意图（调用方补填 sequence 后发布）。
    std::optional<common::ControlIntent> intent;
    bool servo_active = false;
};

/// S5~S7 视觉交接与视觉伺服制导独立模块（无线程、无锁、显式时间戳）。
class VisualHandoverCoordinator {
public:
    explicit VisualHandoverCoordinator(const VisualHandoverConfig& config);

    /// 接收一条视觉状态消息：换轨清旧距 + 刷新快照 + 推进独立迟滞计数。
    void OnVisualStatus(const common::VisualTargetStatus& status);

    /// 接收一条双目测距消息：核对当前主目标轨道身份后更新快照/有效缓存。
    void OnStereoDistance(const common::StereoTargetDistance& distance);

    /// S5/S6/S7 交接判据单拍推进。
    HandoverStepDecision StepHandover(const HandoverStepInput& input);

    /// S7/S9/S10 视觉伺服控制律单拍计算。
    VisualServoStepDecision StepVisualServo(const VisualServoStepInput& input);

    /// S7 期间 1Hz 热备份（卡尔曼估计）断粮检查；返回是否处于断粮状态。
    bool EvaluateHotBackup(common::MissionState state, bool has_fresh_estimate,
                           uint64_t now_ms);

    /// 交接段收口复位（不清去重记忆 `last_counted_locked_frame_`；S6/S7 回退调用）。
    void ResetHandoverSegment();

    /// 新架次全量复位（同时清空 `last_counted_locked_frame_`）。
    void ResetSortie();

    /// 显式清零本拍伺服活跃标记（离开 S7 或目标出区保持时调用）。
    void ClearServoActive() { servo_intent_active_ = false; }

    /// 视觉与测距新鲜度/锁定只读查询（供看门狗、S9 拦截入口与诊断复用）。
    bool VisualStatusStale(uint64_t now_ms) const;
    bool VisualStreamStaleInTracking(uint64_t now_ms) const;
    bool VisualLockedNow(uint64_t now_ms) const;
    bool DistanceFresh(uint64_t now_ms) const;
    bool LastValidDistanceFresh(uint64_t now_ms) const;
    bool DistanceLost(uint64_t now_ms) const;
    /// 最近 enter_s6_range_window_frames 个去重测距观测中，未超龄且相邻跳变一致的
    /// 有效帧数是否达到 enter_s6_range_min_valid_frames。入口与 S7 授权共用该窗口。
    bool RangeWindowSatisfied(uint64_t now_ms) const;
    uint32_t ConsistentRangeFrameCount(uint64_t now_ms) const;
    uint32_t RangeWindowSize() const;

    /// 返回当前有效的最近双目距离（供 S9 拦截入口使用，与 S6 交接同防抖口径）。
    std::optional<double> LastValidDistanceM(uint64_t now_ms) const;

    /// 诊断只读接口。
    uint64_t ConsecutiveLockFrames() const { return consecutive_lock_frames_; }
    uint64_t ConsecutiveLostFrames() const { return consecutive_lost_frames_; }
    bool S7ServoStarted() const { return s7_servo_started_; }
    bool ServoIntentActive() const { return servo_intent_active_; }
    bool HotBackupStarved() const { return hot_backup_starved_; }
    const control::PidTerms& LastVisualDistanceTerms() const {
        return last_visual_distance_terms_;
    }
    control::VisualProfile VisualProfile() const {
        return visual_law_->Profile();
    }
    double FowHalfLeftDeg() const { return fow_half_left_deg_; }
    double FowHalfRightDeg() const { return fow_half_right_deg_; }
    double FowHalfUpDeg() const { return fow_half_up_deg_; }
    double FowHalfDownDeg() const { return fow_half_down_deg_; }
    const std::optional<common::VisualTargetStatus>& LatestVisualStatus() const {
        return latest_visual_status_;
    }
    const std::optional<common::StereoTargetDistance>& LatestDistance() const {
        return latest_distance_;
    }
    const control::RelativeTargetEstimate& LatestRelativeEstimate() const {
        return latest_relative_estimate_;
    }

private:
    void UpdateVisualHysteresis(const common::VisualTargetStatus& status);
    void UpdateDistanceLostTimer(uint64_t now_ms);
    void RecordRangeObservation(const common::StereoTargetDistance& distance);
    bool HandoverEntrySatisfied(const HandoverStepInput& input) const;
    HandoverInputs BuildHandoverInputs(double innovation_distance_m,
                                       uint64_t now_ms) const;
    void MaybeLogHandoverDiag(const HandoverStepInput& input);
    /// 将本拍收到的全部视觉状态/测距按到达顺序喂入相对估计器（避免单槽覆盖丢帧）。
    void FeedEstimator(const common::FlightStateSnapshot* flight,
                       uint64_t now_ms);
    std::optional<common::ControlIntent> BuildVisualIntent(
        const common::FlightStateSnapshot* flight, uint64_t now_ms);

    const config::HandoverConfig handover_;
    const uint64_t handover_timeout_ms_;
    const int64_t visual_stale_ms_;
    const int64_t distance_stale_ms_;
    const uint64_t intent_valid_for_ms_;

    std::unique_ptr<control::IVisualControlLaw> visual_law_;
    std::unique_ptr<control::RelativeTargetEstimator> relative_estimator_;
    control::RelativeTargetEstimate latest_relative_estimate_;
    control::PixelToAngle azimuth_converter_;
    control::PixelToAngle elevation_converter_;
    double fow_half_left_deg_ = 0.0;
    double fow_half_right_deg_ = 0.0;
    double fow_half_up_deg_ = 0.0;
    double fow_half_down_deg_ = 0.0;

    std::optional<common::VisualTargetStatus> latest_visual_status_;
    std::optional<common::StereoTargetDistance> latest_distance_;
    std::optional<common::StereoTargetDistance> last_valid_distance_;
    /// 估计器输入有界 FIFO：一控制拍可能收到多条异步视觉状态/测距，不能只保留最新。
    std::deque<common::VisualTargetStatus> estimator_visual_queue_;
    std::deque<common::StereoTargetDistance> estimator_distance_queue_;
    uint64_t estimator_fed_at_ms_ = 0;
    bool estimator_fed_valid_ = false;
    struct RangeObservation {
        uint64_t frame_sequence = 0;
        uint64_t timestamp_ms = 0;
        double distance_m = 0.0;
        bool valid = false;
    };
    /// 只保留最近窗口长度条观测（按 frame_sequence 去重，带时间戳与距离）；
    /// 换轨/复位清空；判定时按时间窗过期 + 相邻跳变一致性过滤。
    std::deque<RangeObservation> range_history_;

    uint64_t consecutive_lock_frames_ = 0;
    uint64_t consecutive_lost_frames_ = 0;
    std::optional<uint64_t> last_counted_locked_frame_;
    std::optional<uint64_t> s6_invalid_since_ms_;
    uint64_t s6_lock_baseline_ = 0;
    uint64_t s6_entered_ms_ = 0;
    uint64_t s7_entered_ms_ = 0;
    std::optional<uint64_t> distance_lost_since_ms_;

    bool s7_servo_started_ = false;
    bool servo_intent_active_ = false;
    uint64_t servo_degraded_count_ = 0;
    control::DegradedReason last_degraded_reason_ =
        control::DegradedReason::kNone;
    control::PidTerms last_visual_distance_terms_{};

    uint64_t hot_backup_check_ms_ = 0;
    bool hot_backup_starved_ = false;
    uint64_t hot_backup_starved_count_ = 0;

    uint64_t handover_diag_last_ms_ = 0;
    uint64_t s7_diag_last_ms_ = 0;
};

}  // namespace drone::state_machine
