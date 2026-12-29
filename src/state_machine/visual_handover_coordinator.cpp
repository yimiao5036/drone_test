/**
 * @file visual_handover_coordinator.cpp
 * @brief S5~S7 视觉交接与视觉伺服制导协调器实现。
 */
#include "state_machine/visual_handover_coordinator.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <spdlog/spdlog.h>

#include "common/logger.h"
#include "control/staleness_checker.h"

namespace drone::state_machine {

namespace {

constexpr uint8_t kFrameLocalNed = 3;
constexpr uint32_t kReasonVisualTracking = 100;
constexpr uint32_t kReasonVisualBrake = 102;
constexpr uint64_t kHotBackupCheckIntervalMs = 1000;
constexpr double kRadToDeg = 57.29577951308232;

constexpr const char* kReasonEnterHandover =
    "交接进入判据满足（连续锁定/测距有效/视场余量/创新门限）";
constexpr const char* kReasonHandoverVerified =
    "交接验证通过（视觉链持续推进），进入VISUAL_TRACKING";
constexpr const char* kReasonHandoverRevoked =
    "交接验证失败（进入判据失效），撤销回GPS_APPROACH";
constexpr const char* kReasonHandoverTimeout =
    "S6驻留超时（首条视觉指令未生效），回GPS_APPROACH";
constexpr const char* kReasonVisualTrackingExit =
    "视觉连续丢失达退出迟滞门限，回退GPS_APPROACH";
constexpr const char* kReasonVisionStreamLost =
    "视觉状态断流超龄（监视器/链路中断），退出VISUAL_TRACKING回GPS_APPROACH";
constexpr const char* kReasonDistanceLostExit =
    "双目测距失效达距离丢失门限，退出VISUAL_TRACKING回GPS_APPROACH";
constexpr const char* kReasonServoNotStartedTimeout =
    "S7伺服未启动超时（首条视觉伺服意图未生效），回GPS_APPROACH";

bool ShouldLogThrottled(uint64_t count) {
    return count == 1 || (count % 100U) == 0;
}

const char* VisualTargetStateName(common::VisualTargetState state) {
    switch (state) {
        case common::VisualTargetState::kSearching:
            return "SEARCHING";
        case common::VisualTargetState::kAcquiring:
            return "ACQUIRING";
        case common::VisualTargetState::kLocked:
            return "LOCKED";
        case common::VisualTargetState::kLost:
            return "LOST";
    }
    return "UNKNOWN";
}

const char* IntentTypeName(common::ControlIntentType type) {
    switch (type) {
        case common::ControlIntentType::kNone:
            return "无";
        case common::ControlIntentType::kPositionGuide:
            return "位置引导";
        case common::ControlIntentType::kVelocityHeading:
            return "速度航向";
        case common::ControlIntentType::kBrakeHover:
            return "零速刹车";
        case common::ControlIntentType::kTakeoff:
            return "起飞";
        case common::ControlIntentType::kLand:
            return "降落";
        case common::ControlIntentType::kRtl:
            return "返航";
        case common::ControlIntentType::kManualOverride:
            return "人工接管";
    }
    return "未知";
}

const char* DegradedReasonName(control::DegradedReason reason) {
    switch (reason) {
        case control::DegradedReason::kNone:
            return "none";
        case control::DegradedReason::kAttitudeStale:
            return "姿态无效或超龄";
        case control::DegradedReason::kVisionStale:
            return "视觉观测超龄";
        case control::DegradedReason::kNoDistanceExit:
            return "无有效双目测距超龄";
    }
    return "unknown";
}

}  // namespace

bool AzimuthExceedsFov(const HandoverInputs& in, double margin_deg) {
    return (in.los_azimuth_deg < -(in.fow_half_left_deg - margin_deg)) ||
           (in.los_azimuth_deg > (in.fow_half_right_deg - margin_deg));
}

bool ElevationExceedsFov(const HandoverInputs& in, double margin_deg) {
    return (in.los_elevation_deg < -(in.fow_half_up_deg - margin_deg)) ||
           (in.los_elevation_deg > (in.fow_half_down_deg - margin_deg));
}

bool HandoverEntryConditionsMet(const HandoverInputs& in,
                                const config::HandoverConfig& cfg) {
    if (in.visual.state != common::VisualTargetState::kLocked) {
        return false;
    }
    if (!in.distance_valid || !in.distance_fresh) {
        return false;
    }
    if (AzimuthExceedsFov(in, cfg.fow_margin_deg)) {
        return false;
    }
    if (ElevationExceedsFov(in, cfg.fow_margin_deg)) {
        return false;
    }
    if (!std::isfinite(in.innovation_distance_m) ||
        in.innovation_distance_m > cfg.innovation_gate_m) {
        return false;
    }
    return true;
}

VisualHandoverCoordinator::VisualHandoverCoordinator(
    const VisualHandoverConfig& config)
    : handover_(config.handover),
      handover_timeout_ms_(
          static_cast<uint64_t>(config.handover.timeout.count())),
      visual_stale_ms_(config.visual_stale_ms),
      distance_stale_ms_(config.distance_stale_ms),
      intent_valid_for_ms_(config.intent_valid_for_ms),
      visual_law_(control::CreateVisualControlLaw(config.visual_profile,
                                                  config.tracking)),
      azimuth_converter_(config.tracking.camera.fx_px,
                         config.tracking.camera.cx_px),
      elevation_converter_(config.tracking.camera.fy_px,
                           config.tracking.camera.cy_px) {
    const double width = static_cast<double>(config.tracking.camera.image_width);
    const double height = static_cast<double>(config.tracking.camera.image_height);
    fow_half_left_deg_ =
        std::atan(config.tracking.camera.cx_px /
                  config.tracking.camera.fx_px) *
        kRadToDeg;
    fow_half_right_deg_ =
        std::atan((width - config.tracking.camera.cx_px) /
                  config.tracking.camera.fx_px) *
        kRadToDeg;
    fow_half_up_deg_ =
        std::atan(config.tracking.camera.cy_px /
                  config.tracking.camera.fy_px) *
        kRadToDeg;
    fow_half_down_deg_ =
        std::atan((height - config.tracking.camera.cy_px) /
                  config.tracking.camera.fy_px) *
        kRadToDeg;
}

void VisualHandoverCoordinator::OnVisualStatus(
    const common::VisualTargetStatus& status) {
    // 换轨时立即作废旧目标的距离快照、可信窗口与连续锁定计数（0035 主目标绑定复盘）：
    // 既与旧测距 track_id 对比，也与上一帧视觉 LOCKED 的 track_id 对比，防止
    // "尚无测距时切换目标 ID"白嫖旧目标连续锁定帧数。
    bool track_changed = false;
    if (status.state == common::VisualTargetState::kLocked &&
        status.track_id >= 0) {
        const uint32_t new_tid = static_cast<uint32_t>(status.track_id);
        if ((latest_visual_status_.has_value() &&
             latest_visual_status_->state ==
                 common::VisualTargetState::kLocked &&
             latest_visual_status_->track_id >= 0 &&
             latest_visual_status_->track_id != status.track_id) ||
            (last_valid_distance_.has_value() &&
             last_valid_distance_->track_id != new_tid) ||
            (latest_distance_.has_value() &&
             latest_distance_->track_id != new_tid) ||
            (last_trusted_distance_.has_value() &&
             last_trusted_distance_->track_id != new_tid)) {
            track_changed = true;
            latest_distance_.reset();
            last_valid_distance_.reset();
            last_trusted_distance_.reset();
        }
    }
    if (track_changed) {
        range_history_.clear();
        // 旧轨道的连续锁定帧数不得计入新轨道，否则换轨后可能靠旧计数直接交接。
        consecutive_lock_frames_ = 0;
        last_counted_locked_frame_.reset();
        s6_invalid_since_ms_.reset();
    }
    // 视觉未锁定/已丢失时，清空测距可信窗口与微桥接缓存，禁止把失锁前距离
    // 延续给新目标或无锁状态。
    if (status.state != common::VisualTargetState::kLocked) {
        range_history_.clear();
        last_trusted_distance_.reset();
    }
    latest_visual_status_ = status;
    UpdateVisualHysteresis(status);
}

void VisualHandoverCoordinator::RecordRangeObservation(
    const common::StereoTargetDistance& distance) {
    // 只用当前主目标锁定后收到的观测；预测帧复用旧距离不增加窗口内有效帧。
    const bool visual_locked =
        latest_visual_status_.has_value() &&
        latest_visual_status_->state == common::VisualTargetState::kLocked;
    const bool predicted = latest_visual_status_.has_value() &&
                           latest_visual_status_->is_predicted;
    bool usable = visual_locked &&
                  (distance.track_id == 0 ||
                   !latest_visual_status_.has_value() ||
                   latest_visual_status_->track_id < 0 ||
                   distance.track_id == static_cast<uint32_t>(
                                            latest_visual_status_->track_id)) &&
                  distance.valid && std::isfinite(distance.forward_distance_m) &&
                  distance.forward_distance_m > 0.0f &&
                  distance.header.receive_time_ms > 0;
    if (predicted) {
        usable = false;
    }
    const uint32_t window =
        handover_.enter_s6_range_window_frames > 0
            ? handover_.enter_s6_range_window_frames
            : 1U;
    const RangeObservation obs{
        distance.frame_sequence,
        distance.header.receive_time_ms,
        usable ? static_cast<double>(distance.forward_distance_m) : 0.0,
        usable,
    };
    // 同一帧的多条测距只占一个窗口槽位；有效样本优先于无效占位。
    if (distance.frame_sequence != 0 && !range_history_.empty() &&
        range_history_.back().frame_sequence == distance.frame_sequence) {
        if (usable && !range_history_.back().valid) {
            range_history_.back() = obs;
        }
    } else {
        range_history_.push_back(obs);
    }
    while (range_history_.size() > window) {
        range_history_.pop_front();
    }
    // 只有当窗口满足（多帧新鲜一致有效）且本帧有效时，才刷新 S7 微桥接缓存；
    // 单帧假近距永远无法写入 last_trusted_distance_。
    if (usable && RangeWindowSatisfied(distance.header.receive_time_ms)) {
        last_trusted_distance_ = distance;
    }
}

void VisualHandoverCoordinator::OnStereoDistance(
    const common::StereoTargetDistance& distance) {
    bool belongs_to_current_primary = true;
    if (latest_visual_status_.has_value()) {
        if (latest_visual_status_->state !=
            common::VisualTargetState::kLocked) {
            belongs_to_current_primary = false;
        } else if (latest_visual_status_->track_id >= 0 &&
                   distance.track_id !=
                       static_cast<uint32_t>(
                           latest_visual_status_->track_id)) {
            belongs_to_current_primary = false;
        }
    }
    if (belongs_to_current_primary) {
        latest_distance_ = distance;
        if (distance.valid && distance.header.receive_time_ms > 0) {
            last_valid_distance_ = distance;
        }
        RecordRangeObservation(distance);
    } else {
        // 旧轨道/无主目标样本不得成为有效快照；保留无效占位驱动失效计时。
        common::StereoTargetDistance rejected = distance;
        rejected.valid = false;
        rejected.forward_distance_m =
            std::numeric_limits<float>::quiet_NaN();
        latest_distance_ = std::move(rejected);
        if (last_valid_distance_.has_value() &&
            latest_visual_status_.has_value() &&
            latest_visual_status_->track_id >= 0 &&
            last_valid_distance_->track_id !=
                static_cast<uint32_t>(latest_visual_status_->track_id)) {
            last_valid_distance_.reset();
        }
    }
}

void VisualHandoverCoordinator::UpdateVisualHysteresis(
    const common::VisualTargetStatus& status) {
    // S5→S6 的连续锁定计数只统计非预测（实测）LOCKED 帧（2026-12-28 实飞复盘）：
    // COASTING 预测帧会篡改/延续计数，使"长时间预测框 + 单帧实测"也能凑满连锁。
    // 预测帧不计数且打断连续实测链；S6 验证基线同步降为 0，下一帧真实实测
    // LOCKED 即可继续验证（锁定轨迹本身未丢失，仍受 300ms 宽限与总超时约束）。
    if (status.state == common::VisualTargetState::kLocked &&
        status.is_predicted) {
        consecutive_lock_frames_ = 0;
        consecutive_lost_frames_ = 0;
        s6_lock_baseline_ = 0;
        return;
    }
    if (status.state == common::VisualTargetState::kLocked) {
        consecutive_lost_frames_ = 0;
        if (!last_counted_locked_frame_.has_value() ||
            *last_counted_locked_frame_ != status.frame_sequence) {
            last_counted_locked_frame_ = status.frame_sequence;
            ++consecutive_lock_frames_;
        }
        return;
    }
    consecutive_lock_frames_ = 0;
    // 非 LOCKED 帧同样打断实测锁定链：必须同步清零 S6 验证基线，
    // 否则宽限期内恢复实测后需等待 N+1 帧才能完成验证（与预测帧语义不一致）。
    s6_lock_baseline_ = 0;
    if (status.state == common::VisualTargetState::kLost) {
        ++consecutive_lost_frames_;
    } else {
        consecutive_lost_frames_ = 0;
    }
}

void VisualHandoverCoordinator::ResetHandoverSegment() {
    consecutive_lock_frames_ = 0;
    consecutive_lost_frames_ = 0;
    s6_lock_baseline_ = 0;
    s6_entered_ms_ = 0;
    s7_entered_ms_ = 0;
    s6_invalid_since_ms_.reset();
    distance_lost_since_ms_.reset();
    last_valid_distance_.reset();
    last_trusted_distance_.reset();
    range_history_.clear();
    s7_servo_started_ = false;
    servo_intent_active_ = false;
    hot_backup_check_ms_ = 0;
    hot_backup_starved_ = false;
    visual_law_->Reset();
}

void VisualHandoverCoordinator::ResetSortie() {
    ResetHandoverSegment();
    last_counted_locked_frame_.reset();
}

bool VisualHandoverCoordinator::VisualStatusStale(uint64_t now_ms) const {
    if (!latest_visual_status_) {
        return true;
    }
    return control::StalenessChecker::IsStale(
        static_cast<int64_t>(latest_visual_status_->header.receive_time_ms),
        static_cast<int64_t>(now_ms), visual_stale_ms_);
}

bool VisualHandoverCoordinator::VisualStreamStaleInTracking(
    uint64_t now_ms) const {
    if (!latest_visual_status_) {
        return true;
    }
    if (latest_visual_status_->state == common::VisualTargetState::kLocked &&
        latest_visual_status_->is_predicted &&
        latest_visual_status_->last_observation_ms > 0) {
        const int64_t coast_max_ms = std::max<int64_t>(
            visual_stale_ms_, control::kVisualCoastMaxFloorMs);
        return control::StalenessChecker::IsStale(
                   static_cast<int64_t>(
                       latest_visual_status_->last_observation_ms),
                   static_cast<int64_t>(now_ms), visual_stale_ms_) ||
               control::StalenessChecker::IsStale(
                   static_cast<int64_t>(
                       latest_visual_status_->header.receive_time_ms),
                   static_cast<int64_t>(now_ms), coast_max_ms);
    }
    return VisualStatusStale(now_ms);
}

bool VisualHandoverCoordinator::VisualLockedNow(uint64_t now_ms) const {
    return !VisualStatusStale(now_ms) && latest_visual_status_.has_value() &&
           latest_visual_status_->state == common::VisualTargetState::kLocked;
}

bool VisualHandoverCoordinator::DistanceFresh(uint64_t now_ms) const {
    if (!latest_distance_) {
        return false;
    }
    return !control::StalenessChecker::IsStale(
        static_cast<int64_t>(latest_distance_->header.receive_time_ms),
        static_cast<int64_t>(now_ms), distance_stale_ms_);
}

bool VisualHandoverCoordinator::LastValidDistanceFresh(uint64_t now_ms) const {
    if (!last_valid_distance_ || !last_valid_distance_->valid ||
        last_valid_distance_->header.receive_time_ms == 0) {
        return false;
    }
    return !control::StalenessChecker::IsStale(
        static_cast<int64_t>(last_valid_distance_->header.receive_time_ms),
        static_cast<int64_t>(now_ms), distance_stale_ms_);
}

bool VisualHandoverCoordinator::DistanceLost(uint64_t now_ms) const {
    if (!latest_distance_ || !latest_distance_->valid) {
        return true;
    }
    return !DistanceFresh(now_ms);
}

uint32_t VisualHandoverCoordinator::ConsistentRangeFrameCount(
    uint64_t now_ms) const {
    if (handover_.enter_s6_range_window_frames == 0 ||
        handover_.enter_s6_range_min_valid_frames == 0 || now_ms == 0) {
        return 0;
    }
    const uint64_t max_age_ms = static_cast<uint64_t>(
        handover_.enter_s6_range_window_max_age.count());
    // 相邻有效测距允许的最大相对接近/远离速度裕量（覆盖 10m/s 逼近 + 噪声）。
    constexpr double kMaxConsistentRangeRateMps = 12.0;

    // 从最新一条未超龄的有效测距向前回溯统计连续一致链长度：
    // - 任何超龄（> max_age_ms）样本不计数，杜绝旧窗口被单帧假近距借壳激活；
    // - 相邻有效样本跳变超过 (max_jump_m + 12*dt_s) 立即截断，拦截 0.8m↔7.5m 杂波；
    // - 早期单帧异常会被后续连续稳定样本自然淘汰，不影响恢复。
    uint32_t consistent = 0;
    bool has_ref = false;
    double ref_dist_m = 0.0;
    uint64_t ref_ts_ms = 0;
    for (auto it = range_history_.rbegin(); it != range_history_.rend(); ++it) {
        if (!it->valid || it->timestamp_ms == 0 || now_ms < it->timestamp_ms ||
            now_ms - it->timestamp_ms > max_age_ms) {
            continue;
        }
        if (!has_ref) {
            has_ref = true;
            ref_dist_m = it->distance_m;
            ref_ts_ms = it->timestamp_ms;
            consistent = 1;
            continue;
        }
        const double dt_s =
            ref_ts_ms >= it->timestamp_ms
                ? static_cast<double>(ref_ts_ms - it->timestamp_ms) * 1e-3
                : 0.0;
        const double allowed_jump =
            handover_.enter_s6_range_max_jump_m +
            kMaxConsistentRangeRateMps * dt_s;
        if (std::fabs(ref_dist_m - it->distance_m) > allowed_jump) {
            break;
        }
        ref_dist_m = it->distance_m;
        ref_ts_ms = it->timestamp_ms;
        ++consistent;
    }
    return consistent;
}

bool VisualHandoverCoordinator::RangeWindowSatisfied(uint64_t now_ms) const {
    return ConsistentRangeFrameCount(now_ms) >=
           handover_.enter_s6_range_min_valid_frames;
}

uint32_t VisualHandoverCoordinator::RangeWindowSize() const {
    return static_cast<uint32_t>(range_history_.size());
}

std::optional<double> VisualHandoverCoordinator::LastValidDistanceM(
    uint64_t now_ms) const {
    if (!LastValidDistanceFresh(now_ms)) {
        return std::nullopt;
    }
    const double range_m =
        static_cast<double>(last_valid_distance_->forward_distance_m);
    if (!std::isfinite(range_m)) {
        return std::nullopt;
    }
    return range_m;
}

void VisualHandoverCoordinator::UpdateDistanceLostTimer(uint64_t now_ms) {
    if (DistanceLost(now_ms)) {
        if (!distance_lost_since_ms_.has_value()) {
            distance_lost_since_ms_ = now_ms;
        }
        return;
    }
    distance_lost_since_ms_.reset();
}

HandoverInputs VisualHandoverCoordinator::BuildHandoverInputs(
    double innovation_distance_m, uint64_t now_ms) const {
    HandoverInputs in;
    in.fow_half_left_deg = fow_half_left_deg_;
    in.fow_half_right_deg = fow_half_right_deg_;
    in.fow_half_up_deg = fow_half_up_deg_;
    in.fow_half_down_deg = fow_half_down_deg_;
    if (latest_visual_status_) {
        in.visual = *latest_visual_status_;
        in.los_azimuth_deg =
            azimuth_converter_.Convert(
                static_cast<double>(in.visual.center_pixel_x)) *
            kRadToDeg;
        in.los_elevation_deg =
            elevation_converter_.Convert(
                static_cast<double>(in.visual.center_pixel_y)) *
            kRadToDeg;
    }
    // 入口只认“最新一帧”的有效性与新鲜度；last_valid_distance_ 仅保留给
    // 诊断/S9 量程判断，绝不再作为交接或视觉控制的当前距离。
    if (latest_distance_) {
        in.distance_valid = latest_distance_->valid;
        in.distance_fresh = DistanceFresh(now_ms);
    }
    in.innovation_distance_m = innovation_distance_m;
    return in;
}

bool VisualHandoverCoordinator::HandoverEntrySatisfied(
    const HandoverStepInput& input) const {
    if (VisualStatusStale(input.now_ms)) {
        return false;
    }
    if (latest_visual_status_.has_value() &&
        latest_visual_status_->is_predicted) {
        return false;  // 只用本帧实测锁定进入交接，Coast 预测不能解锁控制
    }
    if (!input.has_fresh_estimate) {
        return false;
    }
    if (!RangeWindowSatisfied(input.now_ms)) {
        return false;
    }
    return HandoverEntryConditionsMet(
        BuildHandoverInputs(input.innovation_distance_m, input.now_ms),
        handover_);
}

void VisualHandoverCoordinator::MaybeLogHandoverDiag(
    const HandoverStepInput& input) {
    if (!latest_visual_status_.has_value()) {
        return;
    }
    const auto vstate = latest_visual_status_->state;
    const bool active_visual =
        vstate == common::VisualTargetState::kAcquiring ||
        vstate == common::VisualTargetState::kLocked ||
        consecutive_lock_frames_ > 0;
    if (!active_visual) {
        return;
    }
    if (input.now_ms - handover_diag_last_ms_ < 1000) {
        return;
    }
    handover_diag_last_ms_ = input.now_ms;

    const HandoverInputs in =
        BuildHandoverInputs(input.innovation_distance_m, input.now_ms);
    std::string blockers;
    auto add_blocker = [&](const char* item) {
        if (!blockers.empty()) {
            blockers += '|';
        }
        blockers += item;
    };
    if (VisualStatusStale(input.now_ms)) add_blocker("视觉超龄");
    if (!input.has_fresh_estimate) add_blocker("估计失效");
    if (in.visual.state != common::VisualTargetState::kLocked) {
        add_blocker("未锁定");
    }
    if (in.visual.state == common::VisualTargetState::kLocked &&
        in.visual.is_predicted) {
        add_blocker("预测帧");
    }
    if (consecutive_lock_frames_ < handover_.enter_s6_lock_frames) {
        add_blocker("连锁不足");
    }
    if (!in.distance_valid) {
        add_blocker("双目无效");
    } else if (!in.distance_fresh) {
        add_blocker("双目超龄");
    }
    if (!RangeWindowSatisfied(input.now_ms)) {
        add_blocker("测距窗口不足");
    }
    if (AzimuthExceedsFov(in, handover_.fow_margin_deg)) {
        add_blocker("方位超视场");
    }
    if (ElevationExceedsFov(in, handover_.fow_margin_deg)) {
        add_blocker("俯仰超视场");
    }
    if (!std::isfinite(in.innovation_distance_m)) {
        add_blocker("残差无效");
    } else if (in.innovation_distance_m > handover_.innovation_gate_m) {
        add_blocker("残差超限");
    }
    if (blockers.empty()) {
        blockers = "无";
    }
    std::string dist_text = "无效";
    if (latest_distance_.has_value() && latest_distance_->valid) {
        char buf[32];
        std::snprintf(
            buf, sizeof(buf), "%.2fm%s",
            static_cast<double>(latest_distance_->forward_distance_m),
            in.distance_fresh ? "" : "(超龄)");
        dist_text = buf;
    }
    std::string innov_text = "--";
    if (std::isfinite(in.innovation_distance_m)) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.2fm/%.1fm",
                      in.innovation_distance_m, handover_.innovation_gate_m);
        innov_text = buf;
    }
    SPDLOG_INFO(
        "S5 交接门禁: state={} 连锁={}/{} conf={:.2f} 中心=({:.0f},{:.0f}) "
        "视线角=({:.1f},{:.1f})°/([-{:.1f},+{:.1f}],[-{:.1f},+{:.1f}])° "
        "双目={} 残差={} 阻断=[{}]",
        VisualTargetStateName(in.visual.state), consecutive_lock_frames_,
        handover_.enter_s6_lock_frames,
        static_cast<double>(in.visual.confidence),
        static_cast<double>(in.visual.center_pixel_x),
        static_cast<double>(in.visual.center_pixel_y), in.los_azimuth_deg,
        in.los_elevation_deg,
        std::max(0.0, in.fow_half_left_deg - handover_.fow_margin_deg),
        std::max(0.0, in.fow_half_right_deg - handover_.fow_margin_deg),
        std::max(0.0, in.fow_half_up_deg - handover_.fow_margin_deg),
        std::max(0.0, in.fow_half_down_deg - handover_.fow_margin_deg),
        dist_text, innov_text, blockers);
}

HandoverStepDecision VisualHandoverCoordinator::StepHandover(
    const HandoverStepInput& input) {
    HandoverStepDecision decision;
    const uint64_t now_ms = input.now_ms;

    if (input.state == common::MissionState::kGpsApproach) {
        if (consecutive_lock_frames_ < handover_.enter_s6_lock_frames ||
            !HandoverEntrySatisfied(input)) {
            MaybeLogHandoverDiag(input);
            return decision;
        }
        const HandoverInputs in =
            BuildHandoverInputs(input.innovation_distance_m, now_ms);
        SPDLOG_INFO(
            "S5→S6 交接判据满足: 连锁={}/{} conf={:.2f} 中心=({:.0f},{:.0f}) "
            "视线角=({:.1f},{:.1f})° 双目={:.2f}m 有效窗口={}/{} 残差={:.2f}m",
            consecutive_lock_frames_, handover_.enter_s6_lock_frames,
            static_cast<double>(in.visual.confidence),
            static_cast<double>(in.visual.center_pixel_x),
            static_cast<double>(in.visual.center_pixel_y), in.los_azimuth_deg,
            in.los_elevation_deg,
            latest_distance_.has_value() && latest_distance_->valid
                ? static_cast<double>(latest_distance_->forward_distance_m)
                : 0.0,
            ConsistentRangeFrameCount(now_ms),
            handover_.enter_s6_range_min_valid_frames,
            in.innovation_distance_m);
        s6_lock_baseline_ = consecutive_lock_frames_;
        s6_entered_ms_ = now_ms;
        s6_invalid_since_ms_.reset();
        consecutive_lost_frames_ = 0;
        decision.action = HandoverStepAction::kEnterVisualHandover;
        decision.transition_reason = kReasonEnterHandover;
        return decision;
    }

    if (input.state == common::MissionState::kVisualHandover) {
        const bool entry_ok = HandoverEntrySatisfied(input);
        if (!entry_ok) {
            // 交接验证期允许短时缺帧/单帧测距抖动：不立刻撤销回退，先留在 S6
            // 冻结位置目标；连续失效超过宽限才回退，避免 S5↔S6 反复抖动。
            if (!s6_invalid_since_ms_.has_value()) {
                s6_invalid_since_ms_ = now_ms;
            }
            if (now_ms >= *s6_invalid_since_ms_ &&
                now_ms - *s6_invalid_since_ms_ >=
                    static_cast<uint64_t>(handover_.s6_revoke_grace.count())) {
                ResetHandoverSegment();
                decision.action = HandoverStepAction::kFallbackToGpsApproach;
                decision.transition_reason = kReasonHandoverRevoked;
                return decision;
            }
        } else {
            s6_invalid_since_ms_.reset();
        }
        if (entry_ok && consecutive_lock_frames_ > s6_lock_baseline_) {
            consecutive_lost_frames_ = 0;
            s7_entered_ms_ = now_ms;
            decision.action = HandoverStepAction::kEnterVisualTracking;
            decision.transition_reason = kReasonHandoverVerified;
            return decision;
        }
        if (now_ms >= s6_entered_ms_ &&
            now_ms - s6_entered_ms_ >= handover_timeout_ms_) {
            ResetHandoverSegment();
            decision.action = HandoverStepAction::kFallbackToGpsApproach;
            decision.transition_reason = kReasonHandoverTimeout;
            return decision;
        }
        return decision;
    }

    if (input.state == common::MissionState::kVisualTracking) {
        if (VisualStreamStaleInTracking(now_ms)) {
            ResetHandoverSegment();
            decision.action = HandoverStepAction::kFallbackToGpsApproach;
            decision.transition_reason = kReasonVisionStreamLost;
            return decision;
        }
        UpdateDistanceLostTimer(now_ms);
        if (distance_lost_since_ms_.has_value() &&
            now_ms >= *distance_lost_since_ms_ &&
            now_ms - *distance_lost_since_ms_ >=
                static_cast<uint64_t>(handover_.distance_lost_ms.count())) {
            ResetHandoverSegment();
            decision.action = HandoverStepAction::kFallbackToGpsApproach;
            decision.transition_reason = kReasonDistanceLostExit;
            return decision;
        }
        if (consecutive_lost_frames_ >= handover_.exit_lost_frames) {
            ResetHandoverSegment();
            decision.action = HandoverStepAction::kFallbackToGpsApproach;
            decision.transition_reason = kReasonVisualTrackingExit;
            return decision;
        }
        if (!s7_servo_started_ && s7_entered_ms_ != 0 &&
            now_ms >= s7_entered_ms_ &&
            now_ms - s7_entered_ms_ >= handover_timeout_ms_) {
            ResetHandoverSegment();
            decision.action = HandoverStepAction::kFallbackToGpsApproach;
            decision.transition_reason = kReasonServoNotStartedTimeout;
            return decision;
        }
    }

    return decision;
}

std::optional<common::ControlIntent>
VisualHandoverCoordinator::BuildVisualIntent(
    const common::FlightStateSnapshot* flight,
    const common::TargetState* target, uint64_t now_ms) {
    control::ControlSnapshot snapshot;
    if (latest_visual_status_.has_value() &&
        latest_visual_status_->header.receive_time_ms > 0) {
        snapshot.track.tracked =
            latest_visual_status_->state == common::VisualTargetState::kLocked;
        snapshot.track.is_predicted = latest_visual_status_->is_predicted;
        snapshot.track.center_x =
            static_cast<double>(latest_visual_status_->center_pixel_x);
        snapshot.track.center_y =
            static_cast<double>(latest_visual_status_->center_pixel_y);
        snapshot.track.velocity_x_px_per_frame =
            static_cast<double>(latest_visual_status_->velocity_pixel_x);
        snapshot.track.velocity_y_px_per_frame =
            static_cast<double>(latest_visual_status_->velocity_pixel_y);
        snapshot.track.consecutive_detected_frames =
            latest_visual_status_->consecutive_detected_frames;
        snapshot.track_time_ms = static_cast<int64_t>(
            latest_visual_status_->header.receive_time_ms);
        snapshot.observation_time_ms = static_cast<int64_t>(
            latest_visual_status_->last_observation_ms);
        snapshot.capture_time_ms = static_cast<int64_t>(
            latest_visual_status_->capture_time_ms);
        snapshot.e2e_latency_ms =
            static_cast<double>(latest_visual_status_->e2e_latency_ms);
    }
    // 目标 NED 速度：只接受本地 NED 坐标系且逐轴有限的新鲜 TargetState。
    // 新鲜度/分配匹配由调用方（HasFreshEstimate）保证；这里再做有限值与
    // 坐标系检查，避免把异常状态带入预测。
    if (target != nullptr && target->valid &&
        target->header.frame_id == kFrameLocalNed) {
        if ((target->velocity_valid_mask & common::kVelocityValidNorth) != 0 &&
            std::isfinite(target->vel_x_mps)) {
            snapshot.target_velocity_valid_n = true;
            snapshot.target_velocity_n_mps = static_cast<double>(target->vel_x_mps);
        }
        if ((target->velocity_valid_mask & common::kVelocityValidEast) != 0 &&
            std::isfinite(target->vel_y_mps)) {
            snapshot.target_velocity_valid_e = true;
            snapshot.target_velocity_e_mps = static_cast<double>(target->vel_y_mps);
        }
        if ((target->velocity_valid_mask & common::kVelocityValidDown) != 0 &&
            std::isfinite(target->vel_z_mps)) {
            snapshot.target_velocity_valid_d = true;
            snapshot.target_velocity_d_mps = static_cast<double>(target->vel_z_mps);
        }
    }
    // S7 距离授权分层：
    // 1) 当前帧实测锁定 + 当前测距新鲜有效 + 测距窗口新鲜一致满足 → 直接使用当前测距
    //    并刷新 last_trusted_distance_；
    // 2) 偶发 1~3 帧丢测距或 1 帧 Coast，但测距窗口依然满足（≥min_valid 新鲜一致帧）
    //    且 last_trusted_distance_ 同轨且年龄 ≤ s7_range_dropout_bridge → 短时微桥接，
    //    避免 60~70% 有效率双目下每丢 1 帧就砸零清 PID 导致锯齿顿挫；
    // 3) 窗口跌破或超时 → 立即清空微桥接缓存并置 distance_valid=false，控制律立刻冻结
    //    高度（vz=0）与前向（vx=0），仅保留航向跟踪；恢复控高必须重新攒满一致窗口。
    const bool visual_locked =
        latest_visual_status_.has_value() &&
        latest_visual_status_->state == common::VisualTargetState::kLocked;
    const bool window_ok = visual_locked && RangeWindowSatisfied(now_ms);
    if (!window_ok) {
        last_trusted_distance_.reset();
    } else if (latest_distance_.has_value() && latest_distance_->valid &&
               latest_distance_->header.receive_time_ms > 0 &&
               !latest_visual_status_->is_predicted && DistanceFresh(now_ms)) {
        last_trusted_distance_ = *latest_distance_;
        snapshot.target_distance_m =
            static_cast<double>(latest_distance_->forward_distance_m);
        snapshot.distance_valid = true;
        snapshot.distance_time_ms =
            static_cast<int64_t>(latest_distance_->header.receive_time_ms);
    } else if (handover_.s7_range_dropout_bridge.count() > 0 &&
               last_trusted_distance_.has_value() &&
               last_trusted_distance_->valid &&
               last_trusted_distance_->header.receive_time_ms > 0 &&
               (latest_visual_status_->track_id < 0 ||
                last_trusted_distance_->track_id ==
                    static_cast<uint32_t>(latest_visual_status_->track_id)) &&
               now_ms >= last_trusted_distance_->header.receive_time_ms &&
               now_ms - last_trusted_distance_->header.receive_time_ms <=
                   static_cast<uint64_t>(
                       handover_.s7_range_dropout_bridge.count())) {
        snapshot.target_distance_m =
            static_cast<double>(last_trusted_distance_->forward_distance_m);
        snapshot.distance_valid = true;
        snapshot.distance_time_ms = static_cast<int64_t>(
            last_trusted_distance_->header.receive_time_ms);
    }
    if (flight != nullptr) {
        // 姿态新鲜度必须使用 ATTITUDE 真实到达时刻（attitude_time_ms），
        // 不得回退到每 100ms 刷新的快照 header.receive_time_ms，否则姿态流
        // 中断时仍会被误判为新鲜并输出正常控制。
        const bool attitude_timed =
            flight->attitude_valid && flight->attitude_time_valid &&
            flight->attitude_time_ms > 0;
        snapshot.attitude_present =
            attitude_timed;
        snapshot.attitude_time_ms =
            attitude_timed ? static_cast<int64_t>(flight->attitude_time_ms) : 0;
        snapshot.roll_rad = static_cast<double>(flight->roll_rad);
        snapshot.pitch_rad = static_cast<double>(flight->pitch_rad);
        snapshot.yaw_rad = static_cast<double>(flight->yaw_rad);
        snapshot.attitude_rates_valid = flight->attitude_rates_valid;
        snapshot.roll_rate_radps = static_cast<double>(flight->roll_rate_radps);
        snapshot.pitch_rate_radps = static_cast<double>(flight->pitch_rate_radps);
        snapshot.yaw_rate_radps = static_cast<double>(flight->yaw_rate_radps);
        snapshot.velocity_x_mps = static_cast<double>(flight->vx_mps);
        snapshot.velocity_y_mps = static_cast<double>(flight->vy_mps);
        snapshot.velocity_z_mps = static_cast<double>(flight->vz_mps);
    }

    const auto output =
        visual_law_->Update(snapshot, static_cast<int64_t>(now_ms));
    last_visual_distance_terms_ = output.distance_pid_terms;
    last_degraded_reason_ = output.degraded_reason;

    if (auto csv = spdlog::get(common::kVisualTelemetryCsvLoggerName)) {
        const char* mode_code =
            output.mode == control::ControlMode::kVelocityHeading
                ? "velocity_heading"
                : (output.mode == control::ControlMode::kBrakeHover
                       ? "brake_hover"
                       : "degraded_hold");
        const char* deg_code = "none";
        switch (output.degraded_reason) {
            case control::DegradedReason::kAttitudeStale:
                deg_code = "attitude_stale";
                break;
            case control::DegradedReason::kVisionStale:
                deg_code = "vision_stale";
                break;
            case control::DegradedReason::kNoDistanceExit:
                deg_code = "no_distance_exit";
                break;
            case control::DegradedReason::kNone:
                break;
        }
        const auto& vs = latest_visual_status_.has_value()
                             ? *latest_visual_status_
                             : common::VisualTargetStatus{};
        const int64_t age_ms =
            (snapshot.track_time_ms > 0 &&
             static_cast<int64_t>(now_ms) >= snapshot.track_time_ms)
                ? (static_cast<int64_t>(now_ms) - snapshot.track_time_ms)
                : 0;
        csv->info(
            "{},s7,{},{},{},{},{:.3f},{:.1f},{:.1f},{:.2f},{:.2f},{:.1f},"
            "{:.1f},{},{},{},{},{:.3f},{},{},{:.3f},{:.3f},{:.3f},{:.2f},,,,,"
            "{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f}"
            ",{},{:.1f},{:.1f},{:.3f},{:.2f},{:.2f},{:.2f}",
            now_ms, vs.frame_sequence, VisualTargetStateName(vs.state),
            vs.track_id, output.coast_active ? 1 : 0, vs.confidence,
            vs.center_pixel_x, vs.center_pixel_y, vs.velocity_pixel_x,
            vs.velocity_pixel_y, vs.bbox_w, vs.bbox_h,
            vs.consecutive_detected_frames, vs.consecutive_missed_frames,
            age_ms, snapshot.distance_valid ? 1 : 0,
            snapshot.distance_valid ? snapshot.target_distance_m : 0.0,
            mode_code, deg_code, output.vx_mps, output.vy_mps, output.vz_mps,
            output.yaw_rate_dps, output.beta_rel_deg, output.alpha_deg,
            snapshot.roll_rad * kRadToDeg, snapshot.pitch_rad * kRadToDeg,
            snapshot.yaw_rad * kRadToDeg, snapshot.velocity_x_mps,
            snapshot.velocity_y_mps, snapshot.velocity_z_mps,
            output.latency_compensated ? 1 : 0, output.observation_age_ms,
            output.latency_lead_ms, output.predicted_distance_m,
            output.heading_feedforward_dps, output.vertical_feedforward_mps,
            output.range_feedforward_mps);
    }

    if (!output.valid) {
        return std::nullopt;
    }

    common::ControlIntent intent;
    intent.header.source_time_ms = now_ms;
    intent.header.receive_time_ms = now_ms;
    intent.header.valid_for_ms = intent_valid_for_ms_;
    intent.header.source_id = 1;
    intent.header.health = 1;
    intent.header.frame_id = kFrameLocalNed;
    intent.control_source = 1;  // 1=视觉
    intent.valid_until_ms = now_ms + intent_valid_for_ms_;
    switch (output.mode) {
        case control::ControlMode::kVelocityHeading:
            intent.type = common::ControlIntentType::kVelocityHeading;
            intent.target_x = static_cast<float>(output.vx_mps);
            intent.target_y = static_cast<float>(output.vy_mps);
            intent.target_z = static_cast<float>(output.vz_mps);
            intent.yaw_deg = static_cast<float>(output.yaw_deg);
            intent.yaw_rate_dps = static_cast<float>(output.yaw_rate_dps);
            intent.reason_code = common::kControlIntentReasonRequestControl |
                                 kReasonVisualTracking;
            return intent;
        case control::ControlMode::kBrakeHover:
            intent.type = common::ControlIntentType::kBrakeHover;
            intent.reason_code = common::kControlIntentReasonRequestControl |
                                 kReasonVisualBrake;
            return intent;
        case control::ControlMode::kDegradedHold:
            break;
    }
    return std::nullopt;
}

VisualServoStepDecision VisualHandoverCoordinator::StepVisualServo(
    const VisualServoStepInput& input) {
    VisualServoStepDecision decision;
    servo_intent_active_ = false;
    auto intent = BuildVisualIntent(input.flight, input.target, input.now_ms);
    if (!intent.has_value()) {
        const uint64_t count = ++servo_degraded_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("S7 视觉伺服停发意图: 控制律降级（{}）count={}",
                        DegradedReasonName(last_degraded_reason_), count);
        }
        return decision;
    }

    if (input.fence_speed_cap_mps.has_value()) {
        const double existing =
            intent->max_speed_mps > 0.f
                ? static_cast<double>(intent->max_speed_mps)
                : std::numeric_limits<double>::infinity();
        const double applied = std::min(existing, *input.fence_speed_cap_mps);
        intent->max_speed_mps = static_cast<float>(applied);
        if (applied <= input.fence_hold_speed_mps) {
            intent->target_x = 0.f;
            intent->target_y = 0.f;
            intent->target_z = 0.f;
        }
    }

    if (!s7_servo_started_) {
        s7_servo_started_ = true;
        s7_diag_last_ms_ = input.now_ms;
        SPDLOG_INFO(
            "S7 视觉伺服意图启动: type={} vx={:.2f} vy={:.2f} vz={:.2f} "
            "yaw_rate={:.1f}dps",
            IntentTypeName(intent->type), static_cast<double>(intent->target_x),
            static_cast<double>(intent->target_y),
            static_cast<double>(intent->target_z),
            static_cast<double>(intent->yaw_rate_dps));
    } else if (input.now_ms - s7_diag_last_ms_ >= 1000) {
        s7_diag_last_ms_ = input.now_ms;
        const char* vstate = latest_visual_status_.has_value()
                                 ? VisualTargetStateName(
                                       latest_visual_status_->state)
                                 : "NONE";
        const double conf = latest_visual_status_.has_value()
                                ? static_cast<double>(
                                      latest_visual_status_->confidence)
                                : 0.0;
        const double cx = latest_visual_status_.has_value()
                              ? static_cast<double>(
                                    latest_visual_status_->center_pixel_x)
                              : 0.0;
        const double cy = latest_visual_status_.has_value()
                              ? static_cast<double>(
                                    latest_visual_status_->center_pixel_y)
                              : 0.0;
        const double bw = latest_distance_.has_value()
                              ? static_cast<double>(latest_distance_->bbox_w)
                              : 0.0;
        const double bh = latest_distance_.has_value()
                              ? static_cast<double>(latest_distance_->bbox_h)
                              : 0.0;
        std::string dist_text = "--";
        if (latest_distance_.has_value() && latest_distance_->valid &&
            DistanceFresh(input.now_ms)) {
            char buf[32];
            std::snprintf(
                buf, sizeof(buf), "%.2fm",
                static_cast<double>(latest_distance_->forward_distance_m));
            dist_text = buf;
        }
        SPDLOG_INFO(
            "S7 视觉跟踪摘要: state={} conf={:.2f} 中心=({:.0f},{:.0f}) "
            "框={:.0f}x{:.0f}px 双目={} type={} v=({:.2f},{:.2f},{:.2f}) "
            "yaw_rate={:.1f}dps",
            vstate, conf, cx, cy, bw, bh, dist_text,
            IntentTypeName(intent->type), static_cast<double>(intent->target_x),
            static_cast<double>(intent->target_y),
            static_cast<double>(intent->target_z),
            static_cast<double>(intent->yaw_rate_dps));
    }

    servo_intent_active_ = true;
    decision.servo_active = true;
    decision.intent = std::move(intent);
    return decision;
}

bool VisualHandoverCoordinator::EvaluateHotBackup(common::MissionState state,
                                                  bool has_fresh_estimate,
                                                  uint64_t now_ms) {
    if (state != common::MissionState::kVisualTracking) {
        hot_backup_starved_ = false;
        return false;
    }
    if (hot_backup_check_ms_ != 0 && now_ms >= hot_backup_check_ms_ &&
        now_ms - hot_backup_check_ms_ < kHotBackupCheckIntervalMs) {
        return hot_backup_starved_;
    }
    hot_backup_check_ms_ = now_ms;
    hot_backup_starved_ = !has_fresh_estimate;
    if (hot_backup_starved_) {
        const uint64_t count = ++hot_backup_starved_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN(
                "S7 热备份断粮: 卡尔曼状态年龄超窗（估计无效/超龄/未收到），"
                "不退出 S7 count={}",
                count);
        }
    }
    return hot_backup_starved_;
}

}  // namespace drone::state_machine
