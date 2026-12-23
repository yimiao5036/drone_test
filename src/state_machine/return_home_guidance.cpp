/**
 * @file return_home_guidance.cpp
 * @brief S12 返航制导与起飞原点锚定独立模块实现。
 */
#include "state_machine/return_home_guidance.h"

#include <algorithm>
#include <cmath>

#include <spdlog/spdlog.h>

namespace drone::state_machine {

namespace {

constexpr uint8_t kPx4FlightMainModeOffboard = 6;
constexpr uint8_t kPx4FlightSubModeOffboard = 0;
constexpr double kRadToDeg = 57.29577951308232;

bool IsValidGeodetic1e7(int32_t lat_1e7, int32_t lon_1e7) {
    return !(lat_1e7 == 0 && lon_1e7 == 0) &&
           lat_1e7 >= -900000000 && lat_1e7 <= 900000000 &&
           lon_1e7 >= -1800000000 && lon_1e7 <= 1800000000;
}

}  // namespace

ReturnHomeGuidance::ReturnHomeGuidance(config::ReturnHomeConfig config,
                                       uint64_t default_period_ms)
    : config_(config),
      default_period_ms_(default_period_ms > 0 ? default_period_ms : 50) {}

void ReturnHomeGuidance::RememberTakeoffOrigin(
    const common::FlightStateSnapshot& flight) {
    origin_valid_ = true;
    origin_x_ = flight.local_x_m;
    origin_y_ = flight.local_y_m;
    origin_z_ = flight.local_z_m;
    origin_ref_valid_ = flight.ned_ref_valid;
    origin_ref_lat_1e7_ = flight.ned_ref_lat_1e7;
    origin_ref_lon_1e7_ = flight.ned_ref_lon_1e7;
    use_wgs84_reproject_ = false;
    origin_wgs84_.reset();
    if (flight.global_position_valid &&
        IsValidGeodetic1e7(flight.latitude_1e7, flight.longitude_1e7)) {
        origin_wgs84_ = perception::GeodeticCoordinate{
            static_cast<double>(flight.latitude_1e7) * 1e-7,
            static_cast<double>(flight.longitude_1e7) * 1e-7,
            static_cast<double>(flight.altitude_mm) * 1e-3};
    } else if (flight.home_valid &&
               IsValidGeodetic1e7(flight.home_lat_1e7, flight.home_lon_1e7)) {
        origin_wgs84_ = perception::GeodeticCoordinate{
            static_cast<double>(flight.home_lat_1e7) * 1e-7,
            static_cast<double>(flight.home_lon_1e7) * 1e-7,
            static_cast<double>(flight.home_altitude_mm) * 1e-3};
    }
}

void ReturnHomeGuidance::EnableWgs84Reproject() {
    use_wgs84_reproject_ = true;
}

void ReturnHomeGuidance::ResetReturnPhase() {
    climb_phase_ = true;
    cruise_z_.reset();  // P2-2：每轮返航重新锁巡航高度
    home_wait_logged_ = false;
    best_distance_m_ = std::numeric_limits<double>::max();
    progress_ms_ = 0;
    stall_warned_ms_ = 0;
    diag_last_ms_ = 0;
    altitude_clamped_ = false;
    arrival_stable_since_ms_ = 0;
    control::ResetReturnSpeedState(speed_state_);
    speed_last_ms_ = 0;
    speed_phase_ = control::ReturnSpeedPhase::kIdle;
    heading_rate_dps_ = 0.0;
    heading_last_ms_ = 0;
}

void ReturnHomeGuidance::EnterReturn(
    std::optional<double> fence_rel_alt_max_m) {
    ResetReturnPhase();
    SPDLOG_INFO("返航开始: 水平目标={}（起飞原点优先，Home 经纬度仅兜底），"
                "高度基准=EKF 差分，返航高度 {:.1f}m，到达半径 {:.1f}m，"
                "到点速度上限 {:.2f}m/s、保持 {}ms（精准到点后交 S13 垂直降落），"
                "不设总时长上限",
                origin_valid_ ? "起飞原点" : "Home 经纬度",
                ReturnAltitudeM(fence_rel_alt_max_m), config_.arrival_radius_m,
                config_.arrival_speed_mps, config_.arrival_hold.count());
}

void ReturnHomeGuidance::ResetStallWatch() {
    best_distance_m_ = std::numeric_limits<double>::max();
    progress_ms_ = 0;
    stall_warned_ms_ = 0;
}

void ReturnHomeGuidance::Reset() {
    origin_valid_ = false;
    origin_x_ = 0.f;
    origin_y_ = 0.f;
    origin_z_ = 0.f;
    origin_wgs84_.reset();
    origin_ref_valid_ = false;
    origin_ref_lat_1e7_ = 0;
    origin_ref_lon_1e7_ = 0;
    use_wgs84_reproject_ = false;
    stall_warn_count_ = 0;
    heading_cmd_deg_ = 0.0;
    ResetReturnPhase();
}

std::optional<common::Vec2Ned> ReturnHomeGuidance::ResolveHorizontalTarget(
    const common::FlightStateSnapshot* flight) const {
    if (origin_wgs84_.has_value() && flight != nullptr &&
        flight->ned_ref_valid) {
        const bool ref_changed =
            origin_ref_valid_ &&
            (flight->ned_ref_lat_1e7 != origin_ref_lat_1e7_ ||
             flight->ned_ref_lon_1e7 != origin_ref_lon_1e7_);
        if (use_wgs84_reproject_ || ref_changed) {
            const perception::GeodeticCoordinate anchor{
                static_cast<double>(flight->ned_ref_lat_1e7) * 1e-7,
                static_cast<double>(flight->ned_ref_lon_1e7) * 1e-7,
                static_cast<double>(flight->ned_ref_alt_mm) * 1e-3};
            if (const auto ned =
                    perception::GeodeticToLocalNed(anchor, *origin_wgs84_);
                ned.has_value()) {
                return common::Vec2Ned{static_cast<float>(ned->north_m),
                                       static_cast<float>(ned->east_m)};
            }
        }
    }
    if (origin_valid_) {
        return common::Vec2Ned{origin_x_, origin_y_};
    }
    if (flight == nullptr) {
        return std::nullopt;
    }
    if (!flight->home_valid || !flight->ned_ref_valid) {
        return std::nullopt;
    }
    const perception::GeodeticCoordinate anchor{
        static_cast<double>(flight->ned_ref_lat_1e7) * 1e-7,
        static_cast<double>(flight->ned_ref_lon_1e7) * 1e-7,
        static_cast<double>(flight->ned_ref_alt_mm) * 1e-3};
    const perception::GeodeticCoordinate home{
        static_cast<double>(flight->home_lat_1e7) * 1e-7,
        static_cast<double>(flight->home_lon_1e7) * 1e-7,
        static_cast<double>(flight->home_altitude_mm) * 1e-3};
    const auto ned = perception::GeodeticToLocalNed(anchor, home);
    if (!ned.has_value()) {
        return std::nullopt;
    }
    return common::Vec2Ned{static_cast<float>(ned->north_m),
                           static_cast<float>(ned->east_m)};
}

std::optional<perception::LocalNedCoordinate> ReturnHomeGuidance::HomeLocalNed(
    const common::FlightStateSnapshot* flight) {
    if (flight == nullptr) {
        return std::nullopt;
    }
    if (!flight->home_valid || !flight->ned_ref_valid ||
        !flight->local_position_valid) {
        return std::nullopt;
    }
    const perception::GeodeticCoordinate anchor{
        static_cast<double>(flight->ned_ref_lat_1e7) * 1e-7,
        static_cast<double>(flight->ned_ref_lon_1e7) * 1e-7,
        static_cast<double>(flight->ned_ref_alt_mm) * 1e-3};
    const perception::GeodeticCoordinate home{
        static_cast<double>(flight->home_lat_1e7) * 1e-7,
        static_cast<double>(flight->home_lon_1e7) * 1e-7,
        static_cast<double>(flight->home_altitude_mm) * 1e-3};
    return perception::GeodeticToLocalNed(anchor, home);
}

double ReturnHomeGuidance::ReturnAltitudeM(
    std::optional<double> fence_rel_alt_max_m) const {
    double altitude_m = config_.altitude_m;
    if (fence_rel_alt_max_m.has_value()) {
        const double capped = *fence_rel_alt_max_m - kReturnAltitudeMarginM;
        if (capped > 0.0 && altitude_m > capped) {
            altitude_m = capped;
        }
    }
    return altitude_m;
}

control::ReturnSpeedLawConfig ReturnHomeGuidance::ReturnSpeedConfig() const {
    control::ReturnSpeedLawConfig law;
    law.cruise_mps = config_.cruise_speed_mps;
    law.accel_mps2 = config_.accel_plan_mps2;
    law.decel_mps2 = config_.decel_plan_mps2;
    law.brake_safety = config_.brake_safety;
    law.final_speed_mps = config_.final_speed_mps;
    law.final_zone_m = config_.final_zone_m;
    law.arrival_radius_m = config_.arrival_radius_m;
    return law;
}

float ReturnHomeGuidance::UpdateReturnSpeed(float remaining_m,
                                            float closing_speed_mps,
                                            uint64_t now_ms) {
    control::ReturnSpeedInput input;
    input.valid = true;
    input.remaining_m = static_cast<double>(remaining_m);
    input.ground_speed_mps = static_cast<double>(closing_speed_mps);
    double dt_s = static_cast<double>(default_period_ms_) / 1000.0;
    if (speed_last_ms_ != 0 && now_ms > speed_last_ms_) {
        dt_s = static_cast<double>(now_ms - speed_last_ms_) / 1000.0;
        // 节拍异常（调度抖动/系统卡顿）时钳住 dt：过大的 dt 会让斜坡
        // 一步跨到顶速，过小会让斜坡停滞。
        dt_s = std::clamp(dt_s, 0.02, 0.5);
    }
    speed_last_ms_ = now_ms;
    input.dt_s = dt_s;
    const control::ReturnSpeedOutput out =
        control::ComputeReturnSpeed(ReturnSpeedConfig(), input, speed_state_);
    speed_phase_ = out.valid ? out.phase : control::ReturnSpeedPhase::kIdle;
    return out.valid ? static_cast<float>(out.speed_mps) : 0.f;
}

float ReturnHomeGuidance::ReturnHeadingToward(float from_x, float from_y,
                                              float to_x, float to_y,
                                              uint64_t now_ms) {
    const double north =
        static_cast<double>(to_x) - static_cast<double>(from_x);
    const double east =
        static_cast<double>(to_y) - static_cast<double>(from_y);
    if (std::hypot(north, east) < 1.0) {
        return static_cast<float>(heading_cmd_deg_);
    }
    const double bearing_deg = std::atan2(east, north) * kRadToDeg;
    double dt_s = 0.0;
    if (heading_last_ms_ != 0 && now_ms > heading_last_ms_) {
        dt_s = static_cast<double>(now_ms - heading_last_ms_) / 1000.0;
    }
    heading_last_ms_ = now_ms;
    if (dt_s <= 0.0) {
        // 首拍直接对齐方位角：返航起点即可见机头朝向，不从 0° 慢慢转。
        heading_cmd_deg_ = bearing_deg;
        heading_rate_dps_ = 0.0;
    } else {
        // 最短角差（-180~180）+ 角速度限幅 + 角加速度限幅。
        const double delta =
            std::fmod(bearing_deg - heading_cmd_deg_ + 540.0, 360.0) - 180.0;
        const double desired_rate = std::clamp(
            delta / dt_s, -config_.heading_rate_limit_dps,
            config_.heading_rate_limit_dps);
        const double max_dv = config_.heading_accel_limit_dps2 * dt_s;
        heading_rate_dps_ = std::clamp(desired_rate,
                                       heading_rate_dps_ - max_dv,
                                       heading_rate_dps_ + max_dv);
        heading_cmd_deg_ =
            std::fmod(heading_cmd_deg_ + heading_rate_dps_ * dt_s + 540.0,
                      360.0) -
            180.0;
    }
    return static_cast<float>(heading_cmd_deg_);
}

ReturnHomeStepDecision ReturnHomeGuidance::Step(
    const ReturnHomeStepInput& input) {
    ReturnHomeStepDecision decision;
    if (!config_.enabled || input.flight == nullptr) {
        return decision;
    }
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    // 进入返航前 PX4 已自行落地并上锁：不再发返航设定值，直接交 S13 收口。
    if (flight.landed_state_valid && flight.landed && !flight.armed) {
        SPDLOG_INFO("返航前 PX4 已落地并上锁，直接进入降落收口");
        decision.outcome = ReturnHomeOutcome::kEnterLanding;
        decision.transition_reason = "返航前已落地/上锁";
        return decision;
    }
    if (flight.flight_mode != kPx4FlightMainModeOffboard ||
        flight.flight_sub_mode != kPx4FlightSubModeOffboard) {
        SPDLOG_WARN("返航中 PX4 已离开 Offboard（mode={}/{}），停止返航设定值",
                    flight.flight_mode, flight.flight_sub_mode);
        decision.outcome = ReturnHomeOutcome::kEnterLanding;
        decision.px4_takeover = true;
        decision.transition_reason = "PX4 接管返航/降落";
        return decision;
    }
    if (!flight.local_position_valid) {
        if (!home_wait_logged_) {
            SPDLOG_WARN("返航等待 PX4 局部位置有效");
            home_wait_logged_ = true;
        }
        return decision;
    }

    const auto home_xy = ResolveHorizontalTarget(input.flight);
    if (!home_xy.has_value()) {
        if (!home_wait_logged_) {
            SPDLOG_WARN("返航等待起飞原点/Home/EKF 锚点有效（无局部返航基准）");
            home_wait_logged_ = true;
        }
        // 无基准时原地悬停，按 cruise 限速，避免 max_speed_mps=0 落回控制器硬上限。
        decision.outcome = ReturnHomeOutcome::kPublishIntent;
        decision.has_intent = true;
        decision.intent.x = flight.local_x_m;
        decision.intent.y = flight.local_y_m;
        decision.intent.z = flight.local_z_m;
        decision.intent.max_speed_mps =
            static_cast<float>(config_.cruise_speed_mps);
        return decision;
    }

    // 高度基准统一走 RelativeAltitudeBaseZ，仅有 Home 基准的老装配退回 Home 换算。
    double base_z = 0.0;
    bool altitude_known = false;
    if (const auto ekf_base = common::RelativeAltitudeBaseZ(flight);
        ekf_base.has_value()) {
        base_z = *ekf_base;
        altitude_known = true;
    } else if (const auto home = HomeLocalNed(input.flight); home.has_value()) {
        base_z = home->down_m;
        altitude_known = true;
    }
    if (!altitude_known) {
        if (!home_wait_logged_) {
            SPDLOG_WARN("返航等待相对高度基准（HOME_POSITION/起飞快照/Home）");
            home_wait_logged_ = true;
        }
        decision.outcome = ReturnHomeOutcome::kPublishIntent;
        decision.has_intent = true;
        decision.intent.x = flight.local_x_m;
        decision.intent.y = flight.local_y_m;
        decision.intent.z = flight.local_z_m;
        decision.intent.max_speed_mps =
            static_cast<float>(config_.cruise_speed_mps);
        return decision;
    }

    // 返航高度：低于目标高度（默认 5m，受区域上限约束）先原地爬升；已达到则锁存巡航高度。
    const double return_altitude_m = ReturnAltitudeM(input.fence_rel_alt_max_m);
    if (return_altitude_m < config_.altitude_m && !altitude_clamped_) {
        altitude_clamped_ = true;
        SPDLOG_WARN("返航高度受区域高度带上限约束: {:.1f}m -> {:.1f}m"
                    "（否则飞控钳制后垂直差永远超限、无法判到达）",
                    config_.altitude_m, return_altitude_m);
    }
    const double relative_alt_m =
        base_z - static_cast<double>(flight.local_z_m);
    double target_z = static_cast<double>(flight.local_z_m);
    if (relative_alt_m < return_altitude_m) {
        target_z = base_z - return_altitude_m;
        cruise_z_.reset();
    } else {
        climb_phase_ = false;
        if (!cruise_z_.has_value()) {
            cruise_z_ = target_z;
            SPDLOG_INFO("返航巡航高度锁定: local_z={:.2f}m（相对起飞点 "
                        "{:.1f}m），水平段按该高度保持",
                        target_z, relative_alt_m);
        }
        target_z = *cruise_z_;
    }
    if (climb_phase_) {
        const bool climbed =
            std::fabs(static_cast<double>(flight.local_z_m) - target_z) <=
                config_.arrival_vertical_m &&
            std::fabs(static_cast<double>(flight.vz_mps)) <=
                config_.arrival_speed_mps;
        if (climbed) {
            climb_phase_ = false;
            SPDLOG_INFO("返航爬升完成（相对起飞点 {:.1f}m），开始水平返航",
                        return_altitude_m);
        }
    }

    const double target_x = climb_phase_
                                ? static_cast<double>(flight.local_x_m)
                                : static_cast<double>(home_xy->north_m);
    const double target_y = climb_phase_
                                ? static_cast<double>(flight.local_y_m)
                                : static_cast<double>(home_xy->east_m);
    const bool heading_valid = !climb_phase_ && config_.heading_mode != 0U;
    const float heading_deg =
        heading_valid ? ReturnHeadingToward(flight.local_x_m, flight.local_y_m,
                                            static_cast<float>(target_x),
                                            static_cast<float>(target_y), now_ms)
                      : 0.f;

    float return_speed_mps = static_cast<float>(config_.climb_rate_mps);
    double home_dir_n = 0.0;
    double home_dir_e = 0.0;
    double return_ff_scale = 0.0;
    if (!climb_phase_) {
        const double dx_home = static_cast<double>(home_xy->north_m) -
                               static_cast<double>(flight.local_x_m);
        const double dy_home = static_cast<double>(home_xy->east_m) -
                               static_cast<double>(flight.local_y_m);
        const double remaining_m = std::hypot(dx_home, dy_home);
        if (remaining_m > 1e-3) {
            home_dir_n = dx_home / remaining_m;
            home_dir_e = dy_home / remaining_m;
        }
        const double vx = std::isfinite(flight.vx_mps)
                              ? static_cast<double>(flight.vx_mps)
                              : 0.0;
        const double vy = std::isfinite(flight.vy_mps)
                              ? static_cast<double>(flight.vy_mps)
                              : 0.0;
        const double closing_speed_mps =
            remaining_m > 1e-3
                ? std::max(0.0, (vx * dx_home + vy * dy_home) / remaining_m)
                : 0.0;
        return_speed_mps = UpdateReturnSpeed(
            static_cast<float>(remaining_m),
            static_cast<float>(closing_speed_mps), now_ms);
        // 2026-12-23 流畅返航：距 Home 在 [arrival_radius_m, arrival_radius_m + 1.5m] 内
        // 线性平滑衰减水平速度前馈（1.0→0.0），消除边界前馈硬台阶；进入 arrival_radius_m 内
        // 前馈严格为 0，防 180° 过冲震荡。
        constexpr double kFeedforwardTaperWidthM = 1.5;
        if (remaining_m > config_.arrival_radius_m) {
            return_ff_scale = std::clamp(
                (remaining_m - config_.arrival_radius_m) /
                    kFeedforwardTaperWidthM,
                0.0, 1.0);
        }
    }

    const float ff_vn_mps = static_cast<float>(
        return_speed_mps * return_ff_scale * home_dir_n);
    const float ff_ve_mps = static_cast<float>(
        return_speed_mps * return_ff_scale * home_dir_e);

    decision.outcome = ReturnHomeOutcome::kPublishIntent;
    decision.has_intent = true;
    decision.intent.x = static_cast<float>(target_x);
    decision.intent.y = static_cast<float>(target_y);
    decision.intent.z = static_cast<float>(target_z);
    decision.intent.heading_valid = heading_valid;
    decision.intent.heading_deg = heading_deg;
    decision.intent.max_speed_mps = return_speed_mps;
    decision.intent.ff_vn_mps = ff_vn_mps;
    decision.intent.ff_ve_mps = ff_ve_mps;

    if (climb_phase_) {
        return decision;
    }

    const double horizontal_m = std::hypot(
        static_cast<double>(home_xy->north_m) -
            static_cast<double>(flight.local_x_m),
        static_cast<double>(home_xy->east_m) -
            static_cast<double>(flight.local_y_m));

    // 停滞诊断（只告警，不中止）。
    if (horizontal_m + kReturnStallProgressM < best_distance_m_) {
        best_distance_m_ = horizontal_m;
        progress_ms_ = now_ms;
    } else if (progress_ms_ != 0 && now_ms >= progress_ms_) {
        const uint64_t stalled_ms = now_ms - progress_ms_;
        const uint64_t warn_interval =
            static_cast<uint64_t>(config_.timeout.count());
        if (stalled_ms >= warn_interval &&
            (stall_warned_ms_ == 0 ||
             now_ms - stall_warned_ms_ >= warn_interval)) {
            stall_warned_ms_ = now_ms;
            ++stall_warn_count_;
            SPDLOG_WARN("返航停滞: {:.1f}s 未靠近返航目标（距目标 {:.1f}m，"
                        "检查逆风/区域钳制/遥控接管），继续返航",
                        static_cast<double>(stalled_ms) / 1000.0, horizontal_m);
        }
    }

    const double vertical_m =
        std::fabs(target_z - static_cast<double>(flight.local_z_m));
    const double horizontal_speed_mps =
        std::hypot(static_cast<double>(flight.vx_mps),
                   static_cast<double>(flight.vy_mps));
    if (now_ms - diag_last_ms_ >= 1000) {
        diag_last_ms_ = now_ms;
        SPDLOG_INFO(
            "S12 返航摘要: 距目标={:.1f}m 垂直差={:.2f}m 地速={:.2f}m/s "
            "指令上限={:.2f}m/s 剖面={} 爬升段={} 相对高度={:.1f}m",
            horizontal_m, vertical_m, horizontal_speed_mps,
            static_cast<double>(return_speed_mps),
            control::ReturnSpeedPhaseName(speed_phase_),
            climb_phase_ ? "是" : "否", relative_alt_m);
    }

    const bool inside = horizontal_m <= config_.arrival_radius_m &&
                        vertical_m <= config_.arrival_vertical_m &&
                        horizontal_speed_mps <= config_.arrival_speed_mps;
    if (!inside) {
        arrival_stable_since_ms_ = 0;
        return decision;
    }
    if (arrival_stable_since_ms_ == 0) {
        arrival_stable_since_ms_ = now_ms;
    }
    const uint64_t arrival_held_ms =
        now_ms >= arrival_stable_since_ms_ ? now_ms - arrival_stable_since_ms_
                                           : 0;
    if (arrival_held_ms >=
        static_cast<uint64_t>(config_.arrival_hold.count())) {
        decision.outcome = ReturnHomeOutcome::kEnterLanding;
        decision.transition_reason = "到达 Home 点，进入垂直降落";
    }
    return decision;
}

}  // namespace drone::state_machine
