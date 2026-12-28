/**
 * @file approach_guidance_coordinator.cpp
 * @brief S5 接近制导、围栏预测限速/贴边保持、目标失效保持与看门狗协调器实现。
 */
#include "state_machine/approach_guidance_coordinator.h"

#include <algorithm>
#include <cmath>

#include <spdlog/spdlog.h>

#include "control/fence_geometry.h"

namespace drone::state_machine {

namespace {

constexpr uint8_t kFrameLocalNed = 3;
constexpr uint32_t kReasonGroundStationTask = 7;
constexpr uint32_t kReasonTargetHold = 9;
constexpr uint32_t kHoldReleaseFreshFrames = 3;
constexpr double kGuideHoldMinCapMps = 0.1;
constexpr double kFencePredictMinSpeedMps = 0.5;
constexpr uint64_t kS5IntentMemoValidMs = 500;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

bool ShouldLogThrottled(uint64_t count) {
    return count == 1 || (count % 100U) == 0;
}

}  // namespace

ApproachGuidanceCoordinator::ApproachGuidanceCoordinator(
    const ApproachGuidanceConfig& config)
    : fence_(config.fence),
      takeoff_(config.takeoff),
      approach_law_(config.approach.speed_law, config.max_speed_mps) {}

uint64_t ApproachGuidanceCoordinator::ElapsedMs(uint64_t now_ms,
                                                uint64_t since_ms) {
    return now_ms >= since_ms ? now_ms - since_ms : 0U;
}

void ApproachGuidanceCoordinator::BeginTick(uint64_t now_ms) {
    fence_predicted_breach_ = false;
    if (last_evaluate_ms_ != 0 && now_ms > last_evaluate_ms_ &&
        position_intent_source_ == PositionIntentSource::kHold) {
        target_hold_accumulated_ms_ += now_ms - last_evaluate_ms_;
    }
    last_evaluate_ms_ = now_ms;
}

void ApproachGuidanceCoordinator::BeginTargetWatchdog(
    uint64_t now_ms, bool command_sender_bound, uint32_t assigned_target_id) {
    target_lost_since_ms_.reset();
    ResetTargetHold();
    if (!command_sender_bound) {
        target_wait_started_ms_ = 0;
        assigned_target_acquired_ = false;
        return;
    }
    target_wait_started_ms_ = now_ms;
    assigned_target_acquired_ = false;
    SPDLOG_INFO(
        "S5 目标看门狗启动: target_id={} wait_timeout={}ms "
        "lost_timeout={}ms hold_max={}ms",
        assigned_target_id, takeoff_.target_wait_timeout.count(),
        takeoff_.target_lost_timeout.count(), takeoff_.target_hold_max.count());
}

void ApproachGuidanceCoordinator::ResetTargetHold() {
    target_hold_started_ms_.reset();
    target_hold_accumulated_ms_ = 0;
    target_hold_count_ = 0;
    fresh_estimate_streak_ = 0;
    hold_logged_ = false;
    last_evaluate_ms_ = 0;
}

void ApproachGuidanceCoordinator::ResetForNewAssignment() {
    target_wait_started_ms_ = 0;
    assigned_target_acquired_ = false;
    target_lost_since_ms_.reset();
    ResetTargetHold();
}

void ApproachGuidanceCoordinator::ResetHandoverSegment() {
    if (frozen_position_target_.has_value()) {
        SPDLOG_INFO("交接段收口: 停止冻结位置续发/视觉伺服意图");
    }
    frozen_position_target_.reset();
    last_s5_position_target_.reset();
    last_s5_position_target_ms_ = 0;
    approach_law_.Reset();
}

void ApproachGuidanceCoordinator::ResetSortie() {
    ResetHandoverSegment();
    ResetForNewAssignment();
    position_intent_source_ = PositionIntentSource::kNone;
    last_intent_target_.reset();
    guide_edge_hold_ = false;
    fence_predicted_breach_ = false;
}

void ApproachGuidanceCoordinator::MarkExternalHoldSource(
    PositionIntentSource source) {
    position_intent_source_ = source;
}

TargetWatchdogDecision ApproachGuidanceCoordinator::StepTargetWatchdog(
    const TargetWatchdogInput& input) {
    TargetWatchdogDecision dec;
    if (!input.command_sender_bound ||
        input.state != common::MissionState::kGpsApproach ||
        input.mission_abort_latched) {
        return dec;
    }
    if (input.has_fresh_assigned_target) {
        assigned_target_acquired_ = true;
        target_lost_since_ms_.reset();
        return dec;
    }
    if (target_hold_accumulated_ms_ >=
        static_cast<uint64_t>(takeoff_.target_hold_max.count())) {
        dec.should_abort = true;
        dec.reason = assigned_target_acquired_
                         ? common::MissionAssignmentReason::kTargetLost
                         : common::MissionAssignmentReason::kTargetWaitTimeout;
        dec.detail = "目标保持累计超时（target_hold_max_ms）";
        return dec;
    }
    if (!assigned_target_acquired_) {
        if (ElapsedMs(input.now_ms, target_wait_started_ms_) >=
            static_cast<uint64_t>(takeoff_.target_wait_timeout.count())) {
            dec.should_abort = true;
            dec.reason = common::MissionAssignmentReason::kTargetWaitTimeout;
            dec.detail = "起飞后等待分配目标超时";
        }
        return dec;
    }
    if (!target_lost_since_ms_.has_value()) {
        target_lost_since_ms_ = input.now_ms;
    }
    if (ElapsedMs(input.now_ms, *target_lost_since_ms_) >=
        static_cast<uint64_t>(takeoff_.target_lost_timeout.count())) {
        dec.should_abort = true;
        dec.reason = common::MissionAssignmentReason::kTargetLost;
        dec.detail = "分配目标持续丢失超时";
    }
    return dec;
}

void ApproachGuidanceCoordinator::ApplyHeadingToward(
    PositionIntentTarget& target, const common::FlightStateSnapshot* flight,
    double px, double py) {
    if (flight == nullptr || !flight->local_position_valid) {
        return;
    }
    const double dn = px - static_cast<double>(flight->local_x_m);
    const double de = py - static_cast<double>(flight->local_y_m);
    if (std::hypot(dn, de) < 0.5) {
        return;
    }
    target.yaw_valid = true;
    target.yaw_deg = static_cast<float>(std::atan2(de, dn) * kRadToDeg);
}

std::optional<double> ApproachGuidanceCoordinator::PredictiveFenceSpeedCap(
    const common::FencePolygonNed& polygon,
    const common::FlightStateSnapshot* flight) {
    if (fence_.guard_decel_mps2 <= 0.0 || flight == nullptr ||
        !flight->local_position_valid) {
        return std::nullopt;
    }
    const double vx = std::isfinite(flight->vx_mps) ? flight->vx_mps : 0.0;
    const double vy = std::isfinite(flight->vy_mps) ? flight->vy_mps : 0.0;
    const double speed = std::hypot(vx, vy);
    if (speed < kFencePredictMinSpeedMps) {
        return std::nullopt;
    }
    const common::Vec2Ned own{static_cast<double>(flight->local_x_m),
                              static_cast<double>(flight->local_y_m)};
    const common::Vec2Ned direction{vx / speed, vy / speed};
    const double boundary_m = control::fence::RayDistanceToBoundary(
        polygon.vertices, own, direction);
    if (!std::isfinite(boundary_m)) {
        return std::nullopt;
    }
    const double margin = std::max(0.0, fence_.boundary_margin_m);
    const double usable = boundary_m - margin;
    const double stop_m = control::fence::StopDistance(
        speed, fence_.guard_decel_mps2, fence_.guard_reaction_s);
    if (usable > 0.0 && stop_m <= usable) {
        return std::nullopt;
    }
    const double allowed = control::fence::AllowedSpeedForStop(
        usable, fence_.guard_decel_mps2, fence_.guard_reaction_s);
    fence_predicted_breach_ = true;
    const uint64_t count = ++fence_predict_count_;
    if (ShouldLogThrottled(count)) {
        SPDLOG_WARN(
            "围栏停止点预测: 速度={:.2f}m/s 允许={:.2f}m/s 距边界={:.2f}m "
            "余量={:.1f}m 累计={}",
            speed, allowed, boundary_m, margin, count);
    }
    return std::max(allowed, kGuideHoldMinCapMps);
}

void ApproachGuidanceCoordinator::ApplyGuideEdgeHold(
    PositionIntentTarget& position_target, const common::TargetState& target,
    const common::FencePolygonNed& polygon,
    const common::FlightStateSnapshot* flight) {
    if (!fence_.guide_hold_enabled) {
        return;
    }
    if (!polygon.valid()) {
        guide_edge_hold_ = false;
        return;
    }
    const double margin = std::max(0.0, fence_.boundary_margin_m);
    if (const auto cap = PredictiveFenceSpeedCap(polygon, flight)) {
        const float allowed_cap = std::min(
            position_target.max_speed_mps, static_cast<float>(*cap));
        position_target.max_speed_mps = allowed_cap;
        // 预测限速命中时，速度前馈必须与位置引导共享同一允许速度上限：
        // 水平前馈保方向等比缩放，垂直前馈保号钳制，避免高速前馈绕过限速。
        const double ff_horizontal = std::hypot(
            static_cast<double>(position_target.feedforward_vx_mps),
            static_cast<double>(position_target.feedforward_vy_mps));
        if (std::isfinite(ff_horizontal) && ff_horizontal > 0.0 &&
            ff_horizontal > static_cast<double>(allowed_cap)) {
            const double scale =
                static_cast<double>(allowed_cap) / ff_horizontal;
            position_target.feedforward_vx_mps = static_cast<float>(
                static_cast<double>(position_target.feedforward_vx_mps) *
                scale);
            position_target.feedforward_vy_mps = static_cast<float>(
                static_cast<double>(position_target.feedforward_vy_mps) *
                scale);
        }
        const double ff_vz =
            static_cast<double>(position_target.feedforward_vz_mps);
        if (std::isfinite(ff_vz) &&
            std::fabs(ff_vz) > static_cast<double>(allowed_cap)) {
            position_target.feedforward_vz_mps = static_cast<float>(
                ff_vz > 0.0 ? static_cast<double>(allowed_cap)
                            : -static_cast<double>(allowed_cap));
        }
    }
    const common::Vec2Ned ref{static_cast<double>(position_target.x),
                              static_cast<double>(position_target.y)};
    const double signed_distance =
        control::fence::SignedDistanceToBoundary(polygon.vertices, ref);
    const double release_m = std::max(margin, fence_.guide_hold_release_m);
    const bool engaged_now =
        guide_edge_hold_ ? signed_distance < release_m : signed_distance < margin;
    if (!engaged_now) {
        if (guide_edge_hold_) {
            guide_edge_hold_ = false;
            SPDLOG_INFO("S5 贴边保持解除: 目标回界内 zone={}/{} 距边界={:.2f}m",
                        polygon.zone_id, polygon.version, signed_distance);
        }
        return;
    }
    const common::Vec2Ned clamped =
        control::fence::ClampIntoPolygon(polygon.vertices, ref, margin);
    position_target.x = static_cast<float>(clamped.north_m);
    position_target.y = static_cast<float>(clamped.east_m);
    position_target.feedforward_vx_mps = 0.f;
    position_target.feedforward_vy_mps = 0.f;
    position_target.feedforward_vz_mps = 0.f;
    position_target.feedforward_valid_mask = 0;
    position_target.max_speed_mps =
        std::min(position_target.max_speed_mps, 0.5f);
    if (!guide_edge_hold_) {
        guide_edge_hold_ = true;
        const uint64_t count = ++guide_edge_hold_count_;
        SPDLOG_WARN(
            "S5 贴边保持: 目标越出区域 target_id={} 目标=({:.2f},{:.2f}) "
            "引导钳到=({:.2f},{:.2f}) zone={}/{} 距边界={:.2f}m "
            "—— 保持贴边不中止任务，目标回界内后自动恢复",
            target.target_id, static_cast<double>(target.pos_x_m),
            static_cast<double>(target.pos_y_m), clamped.north_m, clamped.east_m,
            polygon.zone_id, polygon.version, signed_distance);
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("S5 贴边保持累计进入次数={}", count);
        }
    }
}

bool ApproachGuidanceCoordinator::HoldAllowed(
    const ApproachPositionInput& input) const {
    if (!input.command_sender_bound ||
        input.state != common::MissionState::kGpsApproach ||
        input.latest_flight == nullptr) {
        return false;
    }
    return input.latest_flight->connected &&
           input.latest_flight->local_position_valid;
}

ApproachPositionOutput ApproachGuidanceCoordinator::BuildHoldIntent(
    const ApproachPositionInput& input) {
    const auto& flight = *input.latest_flight;
    if (!hold_logged_) {
        hold_logged_ = true;
        target_hold_started_ms_ = input.now_ms;
        ++target_hold_count_;
        SPDLOG_INFO(
            "S5 目标失效，进入原地保持: target_id={} hold=({:.2f},{:.2f},{:.2f}) "
            "reason={} accumulated_ms={}",
            input.assigned_target_id, static_cast<double>(flight.local_x_m),
            static_cast<double>(flight.local_y_m),
            static_cast<double>(flight.local_z_m), kReasonTargetHold,
            target_hold_accumulated_ms_);
    }
    ApproachPositionOutput out;
    out.publish_intent = true;
    out.reason_low = kReasonTargetHold;
    out.target.x = flight.local_x_m;
    out.target.y = flight.local_y_m;
    out.target.z = flight.local_z_m;
    out.target.frame_id = kFrameLocalNed;
    position_intent_source_ = PositionIntentSource::kHold;
    last_intent_target_.reset();
    return out;
}

void ApproachGuidanceCoordinator::ReleaseHoldIfActive(const char* reason,
                                                      uint64_t now_ms) {
    if (position_intent_source_ != PositionIntentSource::kHold) {
        return;
    }
    const uint64_t held_ms =
        target_hold_started_ms_.has_value() && now_ms >= *target_hold_started_ms_
            ? now_ms - *target_hold_started_ms_
            : 0;
    SPDLOG_INFO(
        "S5 原地保持结束: {} held_ms={} hold_count={} accumulated_ms={}",
        reason, held_ms, target_hold_count_, target_hold_accumulated_ms_);
    position_intent_source_ = PositionIntentSource::kNone;
    last_intent_target_.reset();
    target_hold_started_ms_.reset();
    hold_logged_ = false;
    fresh_estimate_streak_ = 0;
}

void ApproachGuidanceCoordinator::StopPositionIntent(const char* reason,
                                                     uint64_t now_ms) {
    if (position_intent_source_ == PositionIntentSource::kNone) {
        return;
    }
    if (position_intent_source_ == PositionIntentSource::kHold) {
        ReleaseHoldIfActive(reason, now_ms);
        return;
    }
    position_intent_source_ = PositionIntentSource::kNone;
    last_intent_target_.reset();
    SPDLOG_INFO("位置引导意图停止: {}", reason);
}

void ApproachGuidanceCoordinator::FreezeHandoverTarget(
    const common::FlightStateSnapshot* flight,
    const common::TargetState* latest_estimated, uint64_t now_ms) {
    if (last_s5_position_target_.has_value() &&
        (last_s5_position_target_ms_ == 0 ||
         now_ms < last_s5_position_target_ms_ ||
         now_ms - last_s5_position_target_ms_ > kS5IntentMemoValidMs)) {
        SPDLOG_WARN("S5 位置意图记忆过期（{}ms），交接冻结改用估计点兜底",
                    now_ms >= last_s5_position_target_ms_
                        ? now_ms - last_s5_position_target_ms_
                        : last_s5_position_target_ms_ - now_ms);
        last_s5_position_target_.reset();
        last_s5_position_target_ms_ = 0;
    }
    if (last_s5_position_target_.has_value()) {
        frozen_position_target_ = *last_s5_position_target_;
        frozen_position_target_->feedforward_vx_mps = 0.f;
        frozen_position_target_->feedforward_vy_mps = 0.f;
        frozen_position_target_->feedforward_vz_mps = 0.f;
        frozen_position_target_->feedforward_valid_mask = 0;
        frozen_position_target_->max_speed_mps = 2.0f;
        SPDLOG_INFO(
            "交接冻结最后位置目标: pos=({:.2f},{:.2f},{:.2f}) frame_id={}",
            static_cast<double>(frozen_position_target_->x),
            static_cast<double>(frozen_position_target_->y),
            static_cast<double>(frozen_position_target_->z),
            frozen_position_target_->frame_id);
        return;
    }
    if (latest_estimated == nullptr) {
        return;
    }
    PositionIntentTarget target;
    target.x = latest_estimated->pos_x_m;
    target.y = latest_estimated->pos_y_m;
    target.z = latest_estimated->pos_z_m;
    target.frame_id = latest_estimated->header.frame_id;
    target.max_speed_mps = 2.0f;
    ApplyHeadingToward(target, flight, static_cast<double>(target.x),
                       static_cast<double>(target.y));
    frozen_position_target_ = target;
    SPDLOG_INFO("交接冻结最后位置目标（兜底估计点）: pos=({:.2f},{:.2f},{:.2f})",
                static_cast<double>(target.x), static_cast<double>(target.y),
                static_cast<double>(target.z));
}

ApproachPositionOutput ApproachGuidanceCoordinator::BuildFrozenHandoverIntent(
    const ApproachPositionInput& input) {
    ApproachPositionOutput out;
    if (!frozen_position_target_.has_value()) {
        return out;
    }
    if (position_intent_source_ != PositionIntentSource::kFrozen) {
        position_intent_source_ = PositionIntentSource::kFrozen;
        last_intent_target_.reset();
        SPDLOG_INFO("交接冻结位置意图续发: 滚动续期直至视觉伺服接续");
    }
    PositionIntentTarget target = *frozen_position_target_;
    if (input.fence_polygon.valid()) {
        if (const auto cap =
                PredictiveFenceSpeedCap(input.fence_polygon, input.latest_flight)) {
            target.max_speed_mps =
                std::min(target.max_speed_mps, static_cast<float>(*cap));
        }
    }
    out.publish_intent = true;
    out.reason_low = kReasonGroundStationTask;
    out.target = target;
    return out;
}

ApproachPositionOutput ApproachGuidanceCoordinator::BuildEstimateGuidedIntent(
    const ApproachPositionInput& input) {
    ApproachPositionOutput out;
    if (input.latest_estimated == nullptr) {
        return out;
    }
    const auto& target = *input.latest_estimated;
    PositionIntentTarget position_target;
    position_target.x = target.pos_x_m;
    position_target.y = target.pos_y_m;
    position_target.z = target.pos_z_m;
    position_target.frame_id = target.header.frame_id;
    const uint8_t target_ff_mask =
        target.velocity_valid_mask & common::kVelocityValidAll;
    if ((target_ff_mask & common::kVelocityValidNorth) != 0 &&
        std::isfinite(target.vel_x_mps)) {
        position_target.feedforward_vx_mps = target.vel_x_mps;
        position_target.feedforward_valid_mask |= common::kVelocityValidNorth;
    }
    if ((target_ff_mask & common::kVelocityValidEast) != 0 &&
        std::isfinite(target.vel_y_mps)) {
        position_target.feedforward_vy_mps = target.vel_y_mps;
        position_target.feedforward_valid_mask |= common::kVelocityValidEast;
    }
    if ((target_ff_mask & common::kVelocityValidDown) != 0 &&
        std::isfinite(target.vel_z_mps)) {
        position_target.feedforward_vz_mps = target.vel_z_mps;
        position_target.feedforward_valid_mask |= common::kVelocityValidDown;
    }

    if (!target.valid || target.header.frame_id != kFrameLocalNed ||
        !std::isfinite(target.pos_x_m) || !std::isfinite(target.pos_y_m) ||
        input.latest_flight == nullptr ||
        !input.latest_flight->local_position_valid) {
        const uint64_t count = ++approach_law_skip_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("S5 速度律跳过：目标/局部位置无效 count={}", count);
        }
        return out;
    }

    const auto& flight = *input.latest_flight;
    control::ApproachInput law_input;
    law_input.own_valid = true;
    law_input.target_valid = true;
    law_input.own_n_m = static_cast<double>(flight.local_x_m);
    law_input.own_e_m = static_cast<double>(flight.local_y_m);
    law_input.own_d_m = static_cast<double>(flight.local_z_m);
    law_input.own_vn_mps =
        std::isfinite(flight.vx_mps) ? static_cast<double>(flight.vx_mps) : 0.0;
    law_input.own_ve_mps =
        std::isfinite(flight.vy_mps) ? static_cast<double>(flight.vy_mps) : 0.0;
    law_input.own_vd_mps =
        std::isfinite(flight.vz_mps) ? static_cast<double>(flight.vz_mps) : 0.0;
    law_input.target_n_m = static_cast<double>(target.pos_x_m);
    law_input.target_e_m = static_cast<double>(target.pos_y_m);
    law_input.target_d_m = std::isfinite(target.pos_z_m)
                               ? static_cast<double>(target.pos_z_m)
                               : law_input.own_d_m;
    law_input.target_vn_mps = std::isfinite(target.vel_x_mps)
                                  ? static_cast<double>(target.vel_x_mps)
                                  : 0.0;
    law_input.target_ve_mps = std::isfinite(target.vel_y_mps)
                                  ? static_cast<double>(target.vel_y_mps)
                                  : 0.0;
    law_input.target_vd_mps = std::isfinite(target.vel_z_mps)
                                  ? static_cast<double>(target.vel_z_mps)
                                  : 0.0;
    law_input.target_sample_ms = static_cast<std::int64_t>(
        target.last_observed_ms > 0 ? target.last_observed_ms
                                    : target.header.receive_time_ms);

    const control::ApproachOutput law_out =
        approach_law_.Update(law_input, static_cast<std::int64_t>(input.now_ms));
    if (!law_out.valid) {
        const uint64_t count = ++approach_law_skip_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("S5 速度律输出无效（输入不完整）count={}", count);
        }
        return out;
    }

    position_target.x = static_cast<float>(law_out.ref_n_m);
    position_target.y = static_cast<float>(law_out.ref_e_m);
    position_target.z = static_cast<float>(law_out.ref_d_m);
    position_target.feedforward_vx_mps = static_cast<float>(law_out.v_n_mps);
    position_target.feedforward_vy_mps = static_cast<float>(law_out.v_e_mps);
    position_target.feedforward_vz_mps = static_cast<float>(law_out.v_d_mps);
    position_target.feedforward_valid_mask = common::kVelocityValidAll;
    const double law_speed = std::hypot(law_out.v_n_mps, law_out.v_e_mps);
    position_target.max_speed_mps =
        static_cast<float>(std::max(law_speed, 0.5));
    ApplyHeadingToward(position_target, input.latest_flight, target.pos_x_m,
                       target.pos_y_m);
    ApplyGuideEdgeHold(position_target, target, input.fence_polygon,
                       input.latest_flight);

    if (input.now_ms - approach_diag_last_ms_ >= 1000) {
        approach_diag_last_ms_ = input.now_ms;
        SPDLOG_INFO(
            "S5 速度律: d={:.2f}m |v_ref|={:.2f} max_speed={:.2f} "
            "phase={} ref=({:.2f},{:.2f},{:.2f}) own=({:.2f},{:.2f},"
            "{:.2f}) v_own=({:.2f},{:.2f},{:.2f})",
            law_out.distance_m, law_speed,
            static_cast<double>(position_target.max_speed_mps),
            control::ApproachPhaseName(law_out.phase),
            static_cast<double>(position_target.x),
            static_cast<double>(position_target.y),
            static_cast<double>(position_target.z),
            static_cast<double>(flight.local_x_m),
            static_cast<double>(flight.local_y_m),
            static_cast<double>(flight.local_z_m),
            static_cast<double>(flight.vx_mps),
            static_cast<double>(flight.vy_mps),
            static_cast<double>(flight.vz_mps));
    }
    if (!approach_speed_law_logged_) {
        approach_speed_law_logged_ = true;
        SPDLOG_INFO(
            "S5 接近速度律启动: target_id={} d={:.2f}m closing={:.2f}m/s "
            "phase={} ref=({:.2f},{:.2f},{:.2f}) v=({:.2f},{:.2f},"
            "{:.2f})",
            target.target_id, law_out.distance_m, law_out.closing_mps,
            control::ApproachPhaseName(law_out.phase),
            static_cast<double>(position_target.x),
            static_cast<double>(position_target.y),
            static_cast<double>(position_target.z),
            static_cast<double>(position_target.feedforward_vx_mps),
            static_cast<double>(position_target.feedforward_vy_mps),
            static_cast<double>(position_target.feedforward_vz_mps));
    }

    if (position_intent_source_ != PositionIntentSource::kEstimate) {
        SPDLOG_INFO(
            "GPS_APPROACH 位置引导意图启动: target_id={} pos=({:.2f},{:.2f},{:.2f}) "
            "ff_mask=0x{:02x} ff=({:.2f},{:.2f},{:.2f})",
            target.target_id, static_cast<double>(target.pos_x_m),
            static_cast<double>(target.pos_y_m),
            static_cast<double>(target.pos_z_m),
            position_target.feedforward_valid_mask,
            static_cast<double>(position_target.feedforward_vx_mps),
            static_cast<double>(position_target.feedforward_vy_mps),
            static_cast<double>(position_target.feedforward_vz_mps));
        position_intent_source_ = PositionIntentSource::kEstimate;
    }
    last_s5_position_target_ = position_target;
    last_s5_position_target_ms_ = input.now_ms;
    last_intent_target_ = target;

    out.publish_intent = true;
    out.reason_low = kReasonGroundStationTask;
    out.target = position_target;
    return out;
}

ApproachPositionOutput ApproachGuidanceCoordinator::StepPositionIntent(
    const ApproachPositionInput& input) {
    ApproachPositionOutput out;
    if (!input.estimation_inputs_active) {
        return out;
    }
    switch (input.state) {
        case common::MissionState::kGpsApproach: {
            if (input.has_fresh_estimate) {
                if (fresh_estimate_streak_ < kHoldReleaseFreshFrames) {
                    ++fresh_estimate_streak_;
                }
                if (position_intent_source_ == PositionIntentSource::kHold &&
                    fresh_estimate_streak_ < kHoldReleaseFreshFrames &&
                    HoldAllowed(input)) {
                    return BuildHoldIntent(input);
                }
                ReleaseHoldIfActive("目标恢复", input.now_ms);
                return BuildEstimateGuidedIntent(input);
            }
            fresh_estimate_streak_ = 0;
            if (HoldAllowed(input)) {
                return BuildHoldIntent(input);
            }
            ReleaseHoldIfActive("目标失效且无有效局部位置", input.now_ms);
            if (position_intent_source_ != PositionIntentSource::kNone) {
                position_intent_source_ = PositionIntentSource::kNone;
                last_intent_target_.reset();
                const uint64_t count = ++intent_stale_count_;
                if (ShouldLogThrottled(count)) {
                    SPDLOG_WARN(
                        "GPS_APPROACH 位置引导意图停止: 估计无效或超龄 count={}",
                        count);
                }
            }
            return out;
        }
        case common::MissionState::kVisualHandover:
            return BuildFrozenHandoverIntent(input);
        case common::MissionState::kVisualTracking:
            if (!input.s7_servo_started &&
                frozen_position_target_.has_value()) {
                return BuildFrozenHandoverIntent(input);
            }
            StopPositionIntent("视觉伺服接续", input.now_ms);
            return out;
        default:
            StopPositionIntent("离开位置引导段", input.now_ms);
            return out;
    }
}

}  // namespace drone::state_machine
