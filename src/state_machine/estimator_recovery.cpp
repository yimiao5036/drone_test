/**
 * @file estimator_recovery.cpp
 * @brief 估计器异常纯观测协调器实现（2026-12-23 分层架构：仅记录观测日志与严重度，绝不主动抢控或冻结任务）
 */
#include "state_machine/estimator_recovery.h"

#include <cmath>
#include <cstdio>
#include <utility>

#include <spdlog/spdlog.h>

namespace drone::state_machine {
namespace {

constexpr double kBaroMismatchObsThresholdM = 3.0;

}  // namespace

EstimatorGuardThresholds EstimatorRecovery::ToThresholds(
    const config::EstimatorGuardConfig& cfg) {
    EstimatorGuardThresholds thresholds;
    thresholds.z_jump_m = cfg.z_jump_m;
    thresholds.z_jump_speed_margin_m = cfg.z_jump_speed_margin_m;
    thresholds.xy_jump_m = cfg.xy_jump_m;
    thresholds.xy_jump_speed_margin_m = cfg.xy_jump_speed_margin_m;
    thresholds.height_mismatch_m = cfg.height_mismatch_m;
    thresholds.radar_height_mismatch_m = cfg.radar_height_mismatch_m;
    thresholds.height_mismatch_hold_ms =
        static_cast<uint64_t>(cfg.height_mismatch_hold.count());
    thresholds.local_position_stale_ms =
        static_cast<uint64_t>(cfg.local_position_stale.count());
    thresholds.bad_estimator_flag_mask = cfg.bad_estimator_flag_mask;
    thresholds.required_estimator_flag_mask = cfg.required_estimator_flag_mask;
    return thresholds;
}

bool EstimatorRecovery::IsPx4ManualTakeoverMode(uint8_t main_mode) {
    return main_mode == 1U || main_mode == 2U || main_mode == 3U ||
           main_mode == 5U || main_mode == 7U;
}

bool EstimatorRecovery::ShouldLogThrottled(uint64_t count) {
    return count == 1U || (count % 100U) == 0U;
}

std::string EstimatorRecovery::FormatThreeHeights(
    const common::FlightStateSnapshot& flight, uint64_t now_ms,
    const config::RadarConfig& radar) {
    auto fmt = [](const std::optional<double>& value) -> std::string {
        if (!value.has_value()) {
            return "N/A";
        }
        char buf[32] = {};
        std::snprintf(buf, sizeof(buf), "%.2fm", *value);
        return std::string(buf);
    };
    const auto radar_agl =
        common::RadarAglM(flight, now_ms, radar.ToGateParams());
    const auto baro_agl = common::BaroAboveTakeoffM(flight);
    const auto ekf_agl = common::EkfAboveTakeoffLockedM(flight);
    return "雷达=" + fmt(radar_agl) + " 真气压=" + fmt(baro_agl) +
           " EKF=" + fmt(ekf_agl);
}

std::string EstimatorRecovery::FormatEstimatorDiag(
    const common::FlightStateSnapshot& flight) {
    if (!flight.estimator_status_valid) {
        return "est=N/A";
    }
    char buf[128] = {};
    std::snprintf(buf, sizeof(buf),
                  "flags=0x%x ratios(v=%.2f ph=%.2f pv=%.2f mag=%.2f)",
                  static_cast<unsigned int>(flight.estimator_flags),
                  flight.estimator_vel_ratio, flight.estimator_pos_horiz_ratio,
                  flight.estimator_pos_vert_ratio, flight.estimator_mag_ratio);
    return std::string(buf);
}

EstimatorRecovery::EstimatorRecovery(
    config::EstimatorGuardConfig guard_cfg, config::RadarConfig radar_cfg,
    std::chrono::milliseconds /*bootstrap_lead*/,
    std::chrono::milliseconds /*command_retry*/)
    : cfg_(std::move(guard_cfg)),
      radar_(std::move(radar_cfg)),
      enabled_(cfg_.enabled),
      guard_(ToThresholds(cfg_)) {}

void EstimatorRecovery::Reset() {
    guard_.Reset();
    gps_glitch_obs_count_ = 0;
    last_gps_glitch_stamp_ms_ = 0;
    baro_mismatch_obs_count_ = 0;
    last_baro_mismatch_stamp_ms_ = 0;
    severity_.store(static_cast<uint8_t>(EstimatorSeverity::kOk),
                    std::memory_order_release);
}

bool EstimatorRecovery::BeginGcsTriggeredOffboard(
    uint64_t /*now_ms*/, const common::FlightStateSnapshot& /*flight*/,
    EstimatorRecoveryDecision* /*out_decision*/) {
    // 2026-12-23 分层架构下线主动冻结与空中 Offboard 重入，恒返回 false。
    return false;
}

EstimatorRecoveryDecision EstimatorRecovery::Step(
    const EstimatorRecoveryInput& input) {
    EstimatorRecoveryDecision decision;
    if (!enabled_ || input.flight == nullptr) {
        return decision;
    }
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    // L0 观测：GPS_GLITCH 节流日志
    if (flight.armed && flight.estimator_status_valid &&
        (flight.estimator_flags & kEstimatorFlagGpsGlitch) != 0 &&
        (guard_.Thresholds().bad_estimator_flag_mask &
         kEstimatorFlagGpsGlitch) == 0 &&
        (flight.estimator_status_time_ms == 0 ||
         flight.estimator_status_time_ms != last_gps_glitch_stamp_ms_)) {
        last_gps_glitch_stamp_ms_ = flight.estimator_status_time_ms;
        ++gps_glitch_obs_count_;
        if (ShouldLogThrottled(gps_glitch_obs_count_)) {
            SPDLOG_WARN(
                "PX4 GNSS 新息拒收观测（GPS_GLITCH，飞控已自主隔离，仅观测不干预）: "
                "{} state={} count={}",
                FormatEstimatorDiag(flight), input.mission_state_name,
                gps_glitch_obs_count_);
        }
    }

    // L0 观测：height_mismatch_m==0 时裸气压 vs EKF 差异节流日志
    if (flight.armed && guard_.Thresholds().height_mismatch_m <= 0.0 &&
        (flight.local_position_time_ms == 0 ||
         flight.local_position_time_ms != last_baro_mismatch_stamp_ms_)) {
        const auto baro_agl = common::BaroAboveTakeoffM(flight);
        const auto ekf_alt = common::EkfAboveTakeoffLockedM(flight);
        if (baro_agl.has_value() && ekf_alt.has_value()) {
            const double diff = std::fabs(*baro_agl - *ekf_alt);
            if (diff > kBaroMismatchObsThresholdM) {
                last_baro_mismatch_stamp_ms_ = flight.local_position_time_ms;
                ++baro_mismatch_obs_count_;
                if (ShouldLogThrottled(baro_mismatch_obs_count_)) {
                    SPDLOG_WARN(
                        "真气压与 EKF 高度差异观测（纯观测，不切模式）: 差={:.2f}m "
                        "{} {} state={} count={}",
                        diff, FormatThreeHeights(flight, now_ms, radar_),
                        FormatEstimatorDiag(flight), input.mission_state_name,
                        baro_mismatch_obs_count_);
                }
            }
        }
    }

    // 纯观测评估：仅更新 severity_ 与记日志，绝不发 DO_SET_MODE、绝不冻结任务。
    const EstimatorGuardResult result =
        guard_.Update(flight, now_ms, flight.armed, radar_.ToGateParams(),
                      input.near_takeoff_or_landing);
    if (result.severity == EstimatorSeverity::kOk) {
        return decision;
    }

    const auto prev_severity = Severity();
    if (result.severity == EstimatorSeverity::kHeightWarning) {
        if (prev_severity != EstimatorSeverity::kHeightWarning) {
            SPDLOG_WARN(
                "估计器异常观测 [L1可疑预警]（纯观测，不切模式、不冻结任务）: "
                "判据={}({}) 数值={:.2f} {} {} state={}",
                EstimatorIssueLabel(result.issue),
                HeightCompareSourceLabel(result.height_compare_source),
                result.magnitude, FormatThreeHeights(flight, now_ms, radar_),
                FormatEstimatorDiag(flight), input.mission_state_name);
            severity_.store(
                static_cast<uint8_t>(EstimatorSeverity::kHeightWarning),
                std::memory_order_release);
        }
        return decision;
    }

    if (prev_severity != EstimatorSeverity::kFault) {
        SPDLOG_WARN(
            "估计器异常观测 [L2异常事件]（纯观测，已下线主动切HOLD与任务冻结，交由PX4原生保护处理）: "
            "判据={} 数值={:.2f} {} {} armed={} mode={}/{} state={}",
            EstimatorIssueLabel(result.issue), result.magnitude,
            FormatThreeHeights(flight, now_ms, radar_),
            FormatEstimatorDiag(flight), flight.armed ? 1 : 0,
            flight.flight_mode, flight.flight_sub_mode,
            input.mission_state_name);
        severity_.store(static_cast<uint8_t>(EstimatorSeverity::kFault),
                        std::memory_order_release);
    }
    return decision;
}

}  // namespace drone::state_machine
