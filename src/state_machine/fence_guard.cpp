/**
 * @file fence_guard.cpp
 * @brief 多边形围栏守护与目标出区保持实现（从 MissionStateMachine 拆出，保持既有判据与日志语义不变）
 */
#include "state_machine/fence_guard.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <spdlog/spdlog.h>

#include "config/zone_store.h"
#include "control/fence_geometry.h"
#include "perception/geodetic_converter.h"

namespace drone::state_machine {

FenceGuard::FenceGuard(config::FenceConfig config)
    : config_(std::move(config)) {}

uint64_t FenceGuard::ElapsedMs(uint64_t now_ms, uint64_t since_ms) {
    return now_ms >= since_ms ? now_ms - since_ms : 0U;
}

bool FenceGuard::ShouldLogThrottled(uint64_t count) {
    return count == 1U || (count % 100U) == 0U;
}

void FenceGuard::LoadCachedZone() {
    if (!config_.enabled || config_.zone_cache_path.empty()) {
        return;
    }
    const auto cached = config::ZoneStore::Load(config_.zone_cache_path);
    if (cached.has_value()) {
        zone_ = *cached;
        dirty_ = true;
        SPDLOG_INFO("围栏区域缓存已装载: path={} zone={}/{} 顶点={}",
                    config_.zone_cache_path, cached->zone_id, cached->version,
                    cached->vertices.size());
    } else {
        SPDLOG_WARN(
            "围栏区域缓存不可用: path={}（收到 65018 之前按 no_zone 处理）",
            config_.zone_cache_path);
    }
}

void FenceGuard::ResetSortie() {
    abort_latched_ = false;
    altitude_ok_ = true;
}

void FenceGuard::ResetTargetOutsideHold() {
    target_outside_hold_active_ = false;
    target_outside_hold_point_valid_ = false;
    target_outside_release_since_ms_ = 0;
}

common::FencePolygonNed FenceGuard::LatestPolygon() const {
    std::lock_guard<std::mutex> lock(polygon_mutex_);
    return polygon_;
}

bool FenceGuard::MatchesAssignmentZone(uint32_t zone_id,
                                       uint32_t zone_version) const {
    if (!config_.enabled || zone_id == 0U) {
        return true;
    }
    return zone_.has_value() && zone_id == zone_->zone_id &&
           zone_version == zone_->version;
}

std::optional<double> FenceGuard::RelativeAltMaxM() const {
    if (zone_.has_value() && zone_->altitude_reference != 0U &&
        zone_->alt_max_m > 0.0) {
        return zone_->alt_max_m;
    }
    return std::nullopt;
}

void FenceGuard::FillMissionStatus(common::MissionStatus& status) const {
    status.zone_id = zone_.has_value() ? zone_->zone_id : 0U;
    status.zone_version = zone_.has_value() ? zone_->version : 0U;
    status.fence_state = static_cast<uint8_t>(
        config_.enabled ? state_ : common::FenceState::kNoZone);
}

common::FenceStatus FenceGuard::BuildStatus(
    uint64_t now_ms, uint32_t sequence, uint32_t valid_for_ms,
    const std::optional<common::FlightStateSnapshot>& flight) const {
    common::FenceStatus status;
    status.header.sequence = sequence;
    status.header.source_time_ms = now_ms;
    status.header.receive_time_ms = now_ms;
    status.header.valid_for_ms = valid_for_ms;
    status.header.source_id = 1;
    status.header.health = 1;
    status.zone_id = zone_.has_value() ? zone_->zone_id : 0U;
    status.version = zone_.has_value() ? zone_->version : 0U;
    status.state = state_;
    status.distance_to_boundary_m = distance_m_;
    status.violation_duration_ms = violation_ms_;
    status.action_pending =
        hold_active_ || abort_latched_ || target_outside_hold_active_;
    if (flight.has_value() && flight->local_position_valid) {
        status.local_north_m = flight->local_x_m;
        status.local_east_m = flight->local_y_m;
        status.local_down_m = flight->local_z_m;
    }
    return status;
}

std::optional<std::string> FenceGuard::ApplyZone(
    const common::FenceZone& zone) {
    std::string invalid_reason;
    if (!control::fence::ValidateZone(zone, &invalid_reason)) {
        const uint64_t count = ++invalid_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN(
                "围栏区域非法已忽略: zone={}/{} 顶点={} 原因={} count={}",
                zone.zone_id, zone.version, zone.vertices.size(),
                invalid_reason, count);
        }
        return std::nullopt;
    }
    const bool changed = !zone_.has_value() || ZoneContentChanged(*zone_, zone);
    zone_ = zone;
    dirty_ = true;
    report_pending_ = true;
    if (!changed) {
        return std::nullopt;
    }
    SPDLOG_INFO(
        "围栏区域已更新: zone={}/{} 顶点={} 动作={} 高度带=[{:.1f},{:.1f}]m "
        "基准={}",
        zone.zone_id, zone.version, zone.vertices.size(),
        static_cast<int>(zone.action), zone.alt_min_m, zone.alt_max_m,
        static_cast<int>(zone.altitude_reference));
    std::optional<std::string> write_err;
    if (!config_.zone_cache_path.empty() &&
        !config::ZoneStore::Save(config_.zone_cache_path, zone)) {
        write_err = "围栏区域缓存写入失败: " + config_.zone_cache_path;
    }
    violation_since_ms_.reset();
    depth_violated_ = false;
    return write_err;
}

bool FenceGuard::ZoneContentChanged(const common::FenceZone& lhs,
                                    const common::FenceZone& rhs) {
    constexpr double kVertexToleranceM = 0.5;
    constexpr double kMetersPerDegreeLat = 111320.0;
    constexpr double kDegToRad = 0.017453292519943295;
    if (lhs.zone_id != rhs.zone_id || lhs.version != rhs.version ||
        lhs.type != rhs.type || lhs.action != rhs.action ||
        lhs.altitude_reference != rhs.altitude_reference ||
        std::abs(lhs.alt_min_m - rhs.alt_min_m) > 1e-6 ||
        std::abs(lhs.alt_max_m - rhs.alt_max_m) > 1e-6 ||
        lhs.vertices.size() != rhs.vertices.size()) {
        return true;
    }
    for (std::size_t i = 0; i < lhs.vertices.size(); ++i) {
        const double mean_lat_deg =
            0.5 * (lhs.vertices[i].latitude_deg + rhs.vertices[i].latitude_deg);
        const double dn = (lhs.vertices[i].latitude_deg -
                           rhs.vertices[i].latitude_deg) *
                          kMetersPerDegreeLat;
        const double de =
            (lhs.vertices[i].longitude_deg - rhs.vertices[i].longitude_deg) *
            kMetersPerDegreeLat * std::cos(mean_lat_deg * kDegToRad);
        if (std::hypot(dn, de) > kVertexToleranceM) {
            return true;
        }
    }
    return false;
}

bool FenceGuard::IsActionActiveState(common::MissionState state) {
    switch (state) {
        case common::MissionState::kArming:
        case common::MissionState::kTakeoff:
        case common::MissionState::kGpsApproach:
        case common::MissionState::kVisualHandover:
        case common::MissionState::kVisualTracking:
        case common::MissionState::kObstacleHold:
        case common::MissionState::kInterceptReady:
        case common::MissionState::kInterceptExecuting:
        case common::MissionState::kPostIntercept:
            return true;
        default:
            return false;
    }
}

bool FenceGuard::IsTargetOutsideHoldState(common::MissionState state) {
    return state == common::MissionState::kGpsApproach ||
           state == common::MissionState::kVisualHandover ||
           state == common::MissionState::kVisualTracking;
}

std::optional<double> FenceGuard::AltitudeForFence(
    uint8_t altitude_reference, const common::FlightStateSnapshot& flight) {
    if (!flight.local_position_valid) {
        return std::nullopt;
    }
    if (altitude_reference != 0U) {
        const auto base_z = common::RelativeAltitudeBaseZ(flight);
        if (!base_z.has_value()) {
            return std::nullopt;
        }
        return *base_z - static_cast<double>(flight.local_z_m);
    }
    if (!flight.ned_ref_valid) {
        return std::nullopt;
    }
    return static_cast<double>(flight.ned_ref_alt_mm) * 1e-3 -
           static_cast<double>(flight.local_z_m);
}

double FenceGuard::EffectiveAltMin(const common::FenceZone& zone,
                                   common::MissionState state) {
    if (zone.altitude_reference != 0U) {
        return 0.0;
    }
    switch (state) {
        case common::MissionState::kBoot:
        case common::MissionState::kSelfCheck:
        case common::MissionState::kReady:
        case common::MissionState::kArming:
        case common::MissionState::kTakeoff:
            return 0.0;
        default:
            return zone.alt_min_m;
    }
}

std::optional<std::string> FenceGuard::EnsureDefaultZone(
    const std::optional<common::FlightStateSnapshot>& flight,
    uint64_t now_ms) {
    if (!config_.enabled || zone_.has_value() || !flight.has_value()) {
        return std::nullopt;
    }
    if (!flight->home_valid || config_.default_half_side_m <= 0.0 ||
        config_.default_zone_id == 0U || config_.default_version == 0U) {
        return std::nullopt;
    }
    const double lat0 = static_cast<double>(flight->home_lat_1e7) * 1e-7;
    const double lon0 = static_cast<double>(flight->home_lon_1e7) * 1e-7;
    if (lat0 == 0.0 && lon0 == 0.0) {
        return std::nullopt;
    }
    const double dlat = config_.default_half_side_m / 111320.0;
    const double dlon =
        config_.default_half_side_m /
        (111320.0 * std::max(0.1, std::cos(lat0 * 0.017453292519943295)));
    common::FenceZone zone;
    zone.header.sequence = 0;
    zone.header.receive_time_ms = now_ms;
    zone.header.valid_for_ms = 0;
    zone.header.source_id = 0;
    zone.header.health = 1;
    zone.protocol_version = 1;
    zone.zone_id = config_.default_zone_id;
    zone.version = config_.default_version;
    zone.type = common::FenceZoneType::kPolygon;
    zone.action = config_.default_action;
    zone.altitude_reference = 1;
    zone.alt_min_m = config_.default_alt_min_m;
    zone.alt_max_m = config_.default_alt_max_m;
    zone.ref_lat_1e7 = flight->home_lat_1e7;
    zone.ref_lon_1e7 = flight->home_lon_1e7;
    zone.vertices = {{lat0 - dlat, lon0 - dlon},
                     {lat0 - dlat, lon0 + dlon},
                     {lat0 + dlat, lon0 + dlon},
                     {lat0 + dlat, lon0 - dlon}};
    zone.received_ms = now_ms;
    SPDLOG_INFO(
        "围栏默认区域已生成: zone={}/{} 半边长={:.1f}m 高度带=[{:.1f},{:.1f}]m "
        "动作={}（地面站可覆盖）",
        zone.zone_id, zone.version, config_.default_half_side_m, zone.alt_min_m,
        zone.alt_max_m, static_cast<int>(zone.action));
    return ApplyZone(zone);
}

std::optional<common::FenceZone> FenceGuard::TakePendingZoneReport(
    uint64_t now_ms) {
    if (!zone_.has_value()) {
        return std::nullopt;
    }
    const uint64_t period_ms =
        static_cast<uint64_t>(config_.report_period.count());
    const bool due =
        report_pending_ || report_last_ms_ == 0 ||
        (period_ms > 0U && ElapsedMs(now_ms, report_last_ms_) >= period_ms);
    if (!due) {
        return std::nullopt;
    }
    report_pending_ = false;
    report_last_ms_ = now_ms;
    return *zone_;
}

bool FenceGuard::RebuildPolygon(
    const std::optional<common::FlightStateSnapshot>& flight) {
    common::FencePolygonNed polygon;
    bool ok = false;
    if (zone_.has_value() && zone_->vertices.size() >= 3U &&
        flight.has_value() && flight->ned_ref_valid) {
        const perception::GeodeticCoordinate anchor{
            static_cast<double>(flight->ned_ref_lat_1e7) * 1e-7,
            static_cast<double>(flight->ned_ref_lon_1e7) * 1e-7,
            static_cast<double>(flight->ned_ref_alt_mm) * 1e-3};
        polygon.zone_id = zone_->zone_id;
        polygon.version = zone_->version;
        polygon.action = zone_->action;
        polygon.altitude_reference = zone_->altitude_reference;
        polygon.alt_min_m = zone_->alt_min_m;
        polygon.alt_max_m = zone_->alt_max_m;
        polygon.vertices.reserve(zone_->vertices.size());
        for (const auto& vertex : zone_->vertices) {
            const perception::GeodeticCoordinate point{
                vertex.latitude_deg, vertex.longitude_deg, 0.0};
            const auto ned = perception::GeodeticToLocalNed(anchor, point);
            if (!ned.has_value()) {
                ok = false;
                break;
            }
            polygon.vertices.push_back(
                common::Vec2Ned{ned->north_m, ned->east_m});
        }
        ok = polygon.valid();
    }
    {
        std::lock_guard<std::mutex> lock(polygon_mutex_);
        polygon_ = ok ? polygon : common::FencePolygonNed{};
    }
    return ok;
}

void FenceGuard::UpdateTargetOutsideHold(
    common::MissionState state, uint64_t now_ms,
    const common::FencePolygonNed& polygon,
    const std::optional<common::FlightStateSnapshot>& flight,
    const std::optional<common::TargetState>& fresh_target) {
    if (!IsTargetOutsideHoldState(state) || !polygon.valid() ||
        !flight.has_value() || !flight->local_position_valid) {
        ResetTargetOutsideHold();
        return;
    }
    const common::Vec2Ned own{static_cast<double>(flight->local_x_m),
                              static_cast<double>(flight->local_y_m)};
    const double own_distance =
        control::fence::SignedDistanceToBoundary(polygon.vertices, own);
    if (!fresh_target.has_value()) {
        target_outside_release_since_ms_ = 0;
        return;
    }
    const auto& target = *fresh_target;
    if (!target.valid || target.header.frame_id != kFrameLocalNed ||
        !std::isfinite(target.pos_x_m) || !std::isfinite(target.pos_y_m)) {
        target_outside_release_since_ms_ = 0;
        return;
    }
    const common::Vec2Ned target_point{static_cast<double>(target.pos_x_m),
                                       static_cast<double>(target.pos_y_m)};
    const double target_distance =
        control::fence::SignedDistanceToBoundary(polygon.vertices, target_point);
    if (!target_outside_hold_active_) {
        if (target_distance >= 0.0) {
            return;
        }
        target_outside_hold_active_ = true;
        target_outside_hold_point_valid_ = true;
        if (own_distance >= 0.0) {
            target_outside_hold_point_ = own;
        } else {
            target_outside_hold_point_ = control::fence::ClampIntoPolygon(
                polygon.vertices, own,
                std::max(0.0, config_.boundary_margin_m));
        }
        target_outside_hold_z_m_ = flight->local_z_m;
        target_outside_release_since_ms_ = 0;
        SPDLOG_WARN(
            "目标出区保持: 目标=({:.2f},{:.2f}) 距边界={:.2f}m "
            "自机距边界={:.2f}m 保持点=({:.2f},{:.2f}) "
            "—— 停止追击、位置保持，不中止任务",
            static_cast<double>(target.pos_x_m),
            static_cast<double>(target.pos_y_m), target_distance, own_distance,
            target_outside_hold_point_.north_m,
            target_outside_hold_point_.east_m);
        return;
    }
    if (target_distance < config_.target_outside_release_m) {
        target_outside_release_since_ms_ = 0;
        return;
    }
    if (target_outside_release_since_ms_ == 0) {
        target_outside_release_since_ms_ = now_ms;
    }
    if (own_distance < 0.0) {
        return;
    }
    const uint64_t hold_ms =
        static_cast<uint64_t>(config_.target_outside_release_hold.count());
    if (ElapsedMs(now_ms, target_outside_release_since_ms_) < hold_ms) {
        return;
    }
    target_outside_hold_active_ = false;
    target_outside_hold_point_valid_ = false;
    target_outside_release_since_ms_ = 0;
    SPDLOG_INFO("目标出区保持解除: 目标距边界={:.2f}m 自机距边界={:.2f}m"
                " —— 恢复跟随",
                target_distance, own_distance);
}

FenceGuardDecision FenceGuard::Update(
    common::MissionState mission_state,
    const std::optional<common::FlightStateSnapshot>& flight,
    const std::optional<common::TargetState>& fresh_target, uint64_t now_ms) {
    FenceGuardDecision decision;
    decision.cache_write_error = EnsureDefaultZone(flight, now_ms);
    decision.zone_to_report = TakePendingZoneReport(now_ms);

    if (dirty_) {
        dirty_ = !RebuildPolygon(flight);
    }
    const common::FencePolygonNed polygon = LatestPolygon();
    const bool zone_present = zone_.has_value();
    const bool have_position =
        flight.has_value() && flight->local_position_valid;

    common::FenceState state = common::FenceState::kNoZone;
    double distance_m = 0.0;
    bool violated = false;
    if (zone_present && !polygon.valid()) {
        state = common::FenceState::kZoneInvalid;
    } else if (polygon.valid() && have_position) {
        const common::Vec2Ned point{static_cast<double>(flight->local_x_m),
                                    static_cast<double>(flight->local_y_m)};
        distance_m =
            control::fence::SignedDistanceToBoundary(polygon.vertices, point);
        const double depth = config_.violation_depth_m;
        const double hysteresis = config_.violation_hysteresis_m;
        const double clear_threshold = -depth + hysteresis;
        const bool horizontally_violated =
            depth_violated_ ? (distance_m < clear_threshold)
                            : (distance_m < -depth);
        depth_violated_ = horizontally_violated;

        const double alt_min_m = EffectiveAltMin(*zone_, mission_state);
        bool altitude_ok = true;
        if (polygon.alt_max_m > 0.0 || alt_min_m > 0.0) {
            const auto altitude =
                AltitudeForFence(zone_->altitude_reference, *flight);
            if (!altitude.has_value()) {
                altitude_ok = true;
            } else {
                const double margin_m =
                    altitude_ok_ ? 0.0 : kAltitudeHysteresisM;
                altitude_ok =
                    (polygon.alt_max_m <= 0.0 ||
                     *altitude <= polygon.alt_max_m - margin_m) &&
                    (alt_min_m <= 0.0 || *altitude >= alt_min_m + margin_m);
            }
        }
        altitude_ok_ = altitude_ok;
        violated = horizontally_violated || !altitude_ok;
        if (violated) {
            state = common::FenceState::kViolated;
        } else {
            state = distance_m <= config_.boundary_warn_m
                        ? common::FenceState::kNearBoundary
                        : common::FenceState::kNormal;
        }
    }

    if (violated) {
        if (!violation_since_ms_.has_value()) {
            violation_since_ms_ = now_ms;
        }
    } else {
        violation_since_ms_.reset();
    }
    const uint32_t violation_ms =
        violation_since_ms_.has_value()
            ? static_cast<uint32_t>(ElapsedMs(now_ms, *violation_since_ms_))
            : 0U;
    state_ = state;
    distance_m_ = distance_m;
    violation_ms_ = violation_ms;
    hold_active_ = false;
    if (hold_logged_ &&
        (!violated || !config_.enabled ||
         !IsActionActiveState(mission_state) || abort_latched_)) {
        hold_logged_ = false;
        SPDLOG_INFO("围栏越界保持解除: 距边界={:.2f}m", distance_m);
    }

    UpdateTargetOutsideHold(mission_state, now_ms, polygon, flight,
                            fresh_target);

    decision.distance_m = distance_m;
    decision.violation_ms = violation_ms;
    decision.target_outside_hold_active =
        target_outside_hold_active_ && IsTargetOutsideHoldState(mission_state);

    if (!config_.enabled || !violated || abort_latched_) {
        return decision;
    }
    if (!IsActionActiveState(mission_state)) {
        return decision;
    }
    if (violation_ms <
        static_cast<uint64_t>(config_.violation_debounce.count())) {
        return decision;
    }
    if (target_outside_hold_active_) {
        return decision;
    }

    const common::FenceAction action =
        config_.follow_zone_action ? polygon.action : config_.violation_action;
    if (mission_state == common::MissionState::kArming ||
        mission_state == common::MissionState::kTakeoff) {
        decision.should_abort = true;
        decision.abort_action = action;
        decision.abort_polygon = polygon;
        return decision;
    }
    if (action == common::FenceAction::kHold) {
        hold_active_ = true;
        decision.hold_active = true;
        if (!hold_logged_) {
            hold_logged_ = true;
            SPDLOG_WARN(
                "围栏越界保持: zone={}/{} 距边界={:.2f}m 持续={}ms"
                "（开始原地保持，不做 return/land）",
                polygon.zone_id, polygon.version, distance_m, violation_ms);
        }
        return decision;
    }
    decision.should_abort = true;
    decision.abort_action =
        action == common::FenceAction::kLand ? common::FenceAction::kLand
                                             : common::FenceAction::kReturn;
    decision.abort_polygon = polygon;
    return decision;
}

bool FenceGuard::EvaluateGuideOutside(common::MissionState state,
                                      bool mission_abort_latched,
                                      bool guide_point_valid,
                                      common::Vec2Ned guide_point,
                                      bool* guide_edge_hold) {
    const bool tracking = IsTargetOutsideHoldState(state);
    if (mission_abort_latched || !tracking) {
        if (guide_edge_hold != nullptr) {
            *guide_edge_hold = false;
        }
        guide_outside_fence_ = false;
        return false;
    }
    if (guide_edge_hold != nullptr && *guide_edge_hold) {
        guide_outside_fence_ = true;
        return true;
    }
    if (!guide_point_valid) {
        guide_outside_fence_ = false;
        return false;
    }
    const common::FencePolygonNed polygon = LatestPolygon();
    if (!polygon.valid()) {
        guide_outside_fence_ = false;
        return false;
    }
    const bool outside =
        !control::fence::PointInPolygon(polygon.vertices, guide_point);
    if (outside && !guide_outside_fence_) {
        SPDLOG_WARN("引导点越出围栏: 引导=({:.2f},{:.2f}) zone={} v{} "
                    "—— 控制器会把设定值钳到边界，飞机将贴边悬停",
                    guide_point.north_m, guide_point.east_m, polygon.zone_id,
                    polygon.version);
    }
    guide_outside_fence_ = outside;
    return outside;
}

}  // namespace drone::state_machine
