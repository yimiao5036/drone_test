/**
 * @file estimator_recovery.cpp
 * @brief 估计器保护处置与悬停自愈返航协调器实现（从 MissionStateMachine 拆出，保持既有语义与日志文案不变）
 */
#include "state_machine/estimator_recovery.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include <spdlog/spdlog.h>

#include "communication/px4_link.h"

namespace drone::state_machine {
namespace {

constexpr uint16_t kMavCmdDoSetMode = 176;
constexpr float kMavModeFlagCustomModeEnabled = 1.0F;
constexpr float kPx4MainModeAuto = 4.0F;
constexpr float kPx4SubModeAutoLoiter = 3.0F;
constexpr float kPx4MainModeOffboard = 6.0F;
constexpr float kPx4SubModeOffboard = 0.0F;
constexpr uint8_t kPx4FlightMainModeAuto = 4;
constexpr uint8_t kPx4FlightSubModeAutoLoiter = 3;
constexpr uint8_t kPx4FlightMainModeOffboard = 6;
constexpr uint8_t kPx4FlightSubModeOffboard = 0;
constexpr uint8_t kMavResultAccepted = 0;

constexpr uint64_t kModeMaxAttempts = 3;
constexpr uint64_t kFreezeDiagIntervalMs = 10000;
constexpr double kBaroMismatchObsThresholdM = 3.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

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

EstimatorRecovery::EstimatorRecovery(config::EstimatorGuardConfig guard_cfg,
                                     config::RadarConfig radar_cfg,
                                     std::chrono::milliseconds bootstrap_lead,
                                     std::chrono::milliseconds command_retry)
    : cfg_(std::move(guard_cfg)),
      radar_(std::move(radar_cfg)),
      bootstrap_lead_(bootstrap_lead),
      command_retry_(command_retry),
      enabled_(cfg_.enabled),
      guard_(ToThresholds(cfg_)) {}

void EstimatorRecovery::Reset() {
    guard_.Reset();
    gps_glitch_obs_count_ = 0;
    last_gps_glitch_stamp_ms_ = 0;
    baro_mismatch_obs_count_ = 0;
    last_baro_mismatch_stamp_ms_ = 0;
    degraded_.store(false, std::memory_order_release);
    severity_.store(static_cast<uint8_t>(EstimatorSeverity::kOk),
                    std::memory_order_release);
    mode_queued_ = false;
    mode_confirmed_ = false;
    mode_attempts_ = 0;
    mode_max_attempts_ = kModeMaxAttempts;
    mode_exhausted_logged_ = false;
    mode_ms_ = 0;
    mode_ack_baseline_matched_ = 0;
    mode_unavailable_logged_ = false;
    degraded_since_ms_ = 0;
    freeze_diag_ms_ = 0;
    freeze_stage_ = EstimatorFreezeStage::kNone;
    recover_count_ = 0;
    verify_started_ms_ = 0;
    stable_since_ms_ = 0;
    prev_local_valid_ = false;
    prev_local_stamp_ms_ = 0;
    prev_local_x_ = 0.0;
    prev_local_y_ = 0.0;
    prev_local_z_ = 0.0;
    prev_local_vx_ = 0.0;
    prev_local_vy_ = 0.0;
    prev_local_vz_ = 0.0;
    last_fail_reason_.clear();
    offboard_started_ms_ = 0;
    offboard_cmd_ms_ = 0;
    offboard_cmd_attempts_ = 0;
    triggered_by_gcs_ = false;
    hold_x_ = 0.f;
    hold_y_ = 0.f;
    hold_z_ = 0.f;
}

const char* EstimatorRecovery::CheckRecoveryHealthTick(
    const EstimatorRecoveryInput& input, bool require_motion_convergence) {
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;
    const auto& th = guard_.Thresholds();

    if (!flight.connected || !flight.armed) {
        return "未连接或已上锁";
    }
    if (!flight.local_position_valid || !flight.local_position_time_valid ||
        flight.local_position_time_ms == 0 ||
        now_ms < flight.local_position_time_ms ||
        now_ms - flight.local_position_time_ms > th.local_position_stale_ms) {
        return "局部位置失效或超龄";
    }
    if (!flight.estimator_status_valid) {
        return "无ESTIMATOR_STATUS";
    }
    if (th.bad_estimator_flag_mask != 0 &&
        (flight.estimator_flags & th.bad_estimator_flag_mask) != 0) {
        return "飞控故障位仍置位";
    }
    if (th.required_estimator_flag_mask != 0 &&
        (flight.estimator_flags & th.required_estimator_flag_mask) !=
            th.required_estimator_flag_mask) {
        return "核心解算位缺失";
    }

    if (prev_local_valid_ &&
        flight.local_position_time_ms != prev_local_stamp_ms_) {
        const double dt_s =
            flight.local_position_time_ms > prev_local_stamp_ms_
                ? static_cast<double>(flight.local_position_time_ms -
                                      prev_local_stamp_ms_) /
                      1000.0
                : 0.0;
        const double dz =
            std::fabs(static_cast<double>(flight.local_z_m) - prev_local_z_);
        const double vz =
            std::min(std::fabs(prev_local_vz_), kEstimatorJumpMaxVerticalSpeedMps);
        const double dxy =
            std::hypot(static_cast<double>(flight.local_x_m) - prev_local_x_,
                       static_cast<double>(flight.local_y_m) - prev_local_y_);
        const double vxy = std::min(std::hypot(prev_local_vx_, prev_local_vy_),
                                    kEstimatorJumpMaxHorizontalSpeedMps);
        const bool z_jumped =
            dz > th.z_jump_m && dz > vz * dt_s + th.z_jump_speed_margin_m;
        const bool xy_jumped =
            dxy > th.xy_jump_m && dxy > vxy * dt_s + th.xy_jump_speed_margin_m;
        prev_local_stamp_ms_ = flight.local_position_time_ms;
        prev_local_x_ = static_cast<double>(flight.local_x_m);
        prev_local_y_ = static_cast<double>(flight.local_y_m);
        prev_local_z_ = static_cast<double>(flight.local_z_m);
        prev_local_vx_ = static_cast<double>(flight.vx_mps);
        prev_local_vy_ = static_cast<double>(flight.vy_mps);
        prev_local_vz_ = static_cast<double>(flight.vz_mps);
        if (z_jumped || xy_jumped) {
            return "复核期间发生二次跳变";
        }
    } else if (!prev_local_valid_) {
        prev_local_valid_ = true;
        prev_local_stamp_ms_ = flight.local_position_time_ms;
        prev_local_x_ = static_cast<double>(flight.local_x_m);
        prev_local_y_ = static_cast<double>(flight.local_y_m);
        prev_local_z_ = static_cast<double>(flight.local_z_m);
        prev_local_vx_ = static_cast<double>(flight.vx_mps);
        prev_local_vy_ = static_cast<double>(flight.vy_mps);
        prev_local_vz_ = static_cast<double>(flight.vz_mps);
    }

    if (!input.ekf_alt_for_recovery.has_value()) {
        return "缺少EKF相对高度基准";
    }
    const double ekf_alt = *input.ekf_alt_for_recovery;
    bool checked_independent_height = false;
    if (const auto baro_agl = common::BaroAboveTakeoffM(flight);
        baro_agl.has_value()) {
        checked_independent_height = true;
        if (std::fabs(*baro_agl - ekf_alt) > cfg_.recover_max_height_diff_m) {
            return "真气压与EKF高度仍不一致";
        }
    }
    if (input.near_takeoff_or_landing && radar_.enabled) {
        if (const auto radar_agl =
                common::RadarAglM(flight, now_ms, radar_.ToGateParams());
            radar_agl.has_value()) {
            checked_independent_height = true;
            if (std::fabs(*radar_agl - ekf_alt) >
                cfg_.recover_max_height_diff_m) {
                return "雷达与EKF高度仍不一致";
            }
        }
    }
    if (!checked_independent_height) {
        return "缺少独立高度源核验";
    }

    if (!require_motion_convergence) {
        return nullptr;
    }
    if (!flight.attitude_valid) {
        return "姿态无效";
    }
    const double roll_deg =
        std::fabs(static_cast<double>(flight.roll_rad) * kRadToDeg);
    const double pitch_deg =
        std::fabs(static_cast<double>(flight.pitch_rad) * kRadToDeg);
    if (roll_deg > cfg_.recover_max_tilt_deg ||
        pitch_deg > cfg_.recover_max_tilt_deg) {
        return "悬停倾角过大";
    }
    const double horiz_speed = std::hypot(static_cast<double>(flight.vx_mps),
                                          static_cast<double>(flight.vy_mps));
    const double vert_speed = std::fabs(static_cast<double>(flight.vz_mps));
    if (horiz_speed > cfg_.recover_max_horiz_speed_mps ||
        vert_speed > cfg_.recover_max_vert_speed_mps) {
        return "悬停速度未收敛";
    }
    return nullptr;
}

void EstimatorRecovery::BeginOffboardReentry(
    uint64_t now_ms, const common::FlightStateSnapshot& flight, bool by_gcs,
    EstimatorRecoveryDecision& decision) {
    ++recover_count_;
    freeze_stage_ = EstimatorFreezeStage::kReenteringOffboard;
    offboard_started_ms_ = now_ms;
    offboard_cmd_ms_ = 0;
    offboard_cmd_attempts_ = 0;
    triggered_by_gcs_ = by_gcs;
    hold_x_ = flight.local_x_m;
    hold_y_ = flight.local_y_m;
    hold_z_ = flight.local_z_m;
    decision.publish_reentry_hold_intent = true;
    decision.hold_x_m = hold_x_;
    decision.hold_y_m = hold_y_;
    decision.hold_z_m = hold_z_;
}

bool EstimatorRecovery::BeginGcsTriggeredOffboard(
    uint64_t now_ms, const common::FlightStateSnapshot& flight,
    EstimatorRecoveryDecision* out_decision) {
    if (freeze_stage_ != EstimatorFreezeStage::kReadyForCommand) {
        return false;
    }
    EstimatorRecoveryDecision decision;
    BeginOffboardReentry(now_ms, flight, /*by_gcs=*/true, decision);
    if (out_decision != nullptr) {
        *out_decision = decision;
    }
    return true;
}

void EstimatorRecovery::AdvanceRecoveryVerify(
    const EstimatorRecoveryInput& input, EstimatorRecoveryDecision& decision) {
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    if (!flight.armed || IsPx4ManualTakeoverMode(flight.flight_mode)) {
        freeze_stage_ = EstimatorFreezeStage::kPermanentLock;
        SPDLOG_WARN(
            "估计器悬停复核中止并永久锁死: {}（mode={}/{} armed={}）",
            !flight.armed ? "已上锁" : "飞手手动接管", flight.flight_mode,
            flight.flight_sub_mode, flight.armed ? 1 : 0);
        return;
    }
    if (now_ms >= verify_started_ms_ &&
        now_ms - verify_started_ms_ >=
            static_cast<uint64_t>(cfg_.recover_verify_timeout.count())) {
        freeze_stage_ = EstimatorFreezeStage::kPermanentLock;
        SPDLOG_ERROR(
            "估计器悬停复核超时（{}ms 内未能连续稳定 {}ms，末次未达标原因={}），"
            "判定为真实故障，永久锁死 HOLD 冻结（严禁返航）",
            cfg_.recover_verify_timeout.count(),
            cfg_.recover_verify_hold.count(),
            last_fail_reason_.empty() ? "未进入HOLD" : last_fail_reason_);
        return;
    }
    const bool in_hold = flight.flight_mode == kPx4FlightMainModeAuto &&
                         flight.flight_sub_mode == kPx4FlightSubModeAutoLoiter;
    if (!in_hold) {
        stable_since_ms_ = 0;
        last_fail_reason_ = "等待飞控确认进入HOLD(4/3)";
        return;
    }
    if (const char* fail_reason = CheckRecoveryHealthTick(input)) {
        stable_since_ms_ = 0;
        last_fail_reason_ = fail_reason;
        return;
    }
    if (stable_since_ms_ == 0) {
        stable_since_ms_ = now_ms;
        last_fail_reason_.clear();
    }
    const uint64_t stable_ms =
        now_ms >= stable_since_ms_ ? now_ms - stable_since_ms_ : 0;
    if (stable_ms < static_cast<uint64_t>(cfg_.recover_verify_hold.count())) {
        return;
    }
    if (cfg_.auto_recover_return) {
        SPDLOG_WARN(
            "估计器悬停复核通过（连续稳定 {}ms，第 {}/{} 次机会，{} {}），"
            "开始重进 Offboard 并按起飞点 WGS84 重投影返航",
            stable_ms, recover_count_ + 1, cfg_.max_recover_attempts,
            FormatThreeHeights(flight, now_ms, radar_),
            FormatEstimatorDiag(flight));
        BeginOffboardReentry(now_ms, flight, /*by_gcs=*/false, decision);
    } else {
        freeze_stage_ = EstimatorFreezeStage::kReadyForCommand;
        SPDLOG_WARN(
            "估计器悬停复核通过（连续稳定 {}ms，第 {}/{} 次机会，{} {}），"
            "已解除 65020 返航拒绝，保持 HOLD 等待地面站确认返航",
            stable_ms, recover_count_ + 1, cfg_.max_recover_attempts,
            FormatThreeHeights(flight, now_ms, radar_),
            FormatEstimatorDiag(flight));
    }
}

void EstimatorRecovery::AbortOffboardReentryToLock(
    uint64_t now_ms, const common::FlightStateSnapshot& flight,
    communication::IPx4CommandSender* sender, const char* reason) {
    freeze_stage_ = EstimatorFreezeStage::kPermanentLock;
    mode_confirmed_ = false;
    mode_attempts_ = 0;
    mode_max_attempts_ = kModeMaxAttempts;
    mode_exhausted_logged_ = false;
    UpdateHoldModeCommand(now_ms, flight, sender, /*force_now=*/true);
    SPDLOG_ERROR(
        "估计器自愈重进 Offboard 失败并永久锁死 HOLD: 原因={} mode={}/{} "
        "已用额度={}/{}",
        reason, flight.flight_mode, flight.flight_sub_mode, recover_count_,
        cfg_.max_recover_attempts);
}

void EstimatorRecovery::CompleteRecoveryToReturnHome(
    const common::FlightStateSnapshot& flight,
    EstimatorRecoveryDecision& decision) {
    guard_.RearmAfterRecovery(flight);
    degraded_.store(false, std::memory_order_release);
    severity_.store(static_cast<uint8_t>(EstimatorSeverity::kOk),
                    std::memory_order_release);
    freeze_stage_ = EstimatorFreezeStage::kNone;
    mode_queued_ = false;
    mode_confirmed_ = false;
    mode_attempts_ = 0;
    mode_max_attempts_ = kModeMaxAttempts;
    mode_exhausted_logged_ = false;
    mode_ms_ = 0;
    degraded_since_ms_ = 0;
    freeze_diag_ms_ = 0;
    decision.completed_recovery_to_return_home = true;
    decision.triggered_by_gcs = triggered_by_gcs_;
}

void EstimatorRecovery::AdvanceOffboardReentry(
    const EstimatorRecoveryInput& input, EstimatorRecoveryDecision& decision) {
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    if (!flight.armed || IsPx4ManualTakeoverMode(flight.flight_mode)) {
        freeze_stage_ = EstimatorFreezeStage::kPermanentLock;
        SPDLOG_WARN(
            "估计器自愈重进 Offboard 中止: {}（mode={}/{} armed={}），永久锁死",
            !flight.armed ? "已上锁" : "飞手手动接管", flight.flight_mode,
            flight.flight_sub_mode, flight.armed ? 1 : 0);
        return;
    }
    if (const char* fail_reason =
            CheckRecoveryHealthTick(input,
                                    /*require_motion_convergence=*/false)) {
        AbortOffboardReentryToLock(now_ms, flight, input.command_sender,
                                   fail_reason);
        return;
    }
    const bool in_offboard = flight.flight_mode == kPx4FlightMainModeOffboard &&
                             flight.flight_sub_mode == kPx4FlightSubModeOffboard;
    if (in_offboard) {
        CompleteRecoveryToReturnHome(flight, decision);
        return;
    }
    if (now_ms >= offboard_started_ms_ &&
        now_ms - offboard_started_ms_ >=
            static_cast<uint64_t>(cfg_.recover_offboard_timeout.count())) {
        AbortOffboardReentryToLock(now_ms, flight, input.command_sender,
                                   "等待切回Offboard(6/0)超时");
        return;
    }

    decision.publish_reentry_hold_intent = true;
    decision.hold_x_m = hold_x_;
    decision.hold_y_m = hold_y_;
    decision.hold_z_m = hold_z_;

    const uint64_t elapsed_ms =
        now_ms >= offboard_started_ms_ ? now_ms - offboard_started_ms_ : 0;
    const uint64_t lead_ms = static_cast<uint64_t>(bootstrap_lead_.count());
    const uint64_t retry_ms = static_cast<uint64_t>(command_retry_.count());
    if (elapsed_ms >= lead_ms && input.command_sender != nullptr &&
        (offboard_cmd_attempts_ == 0 ||
         (now_ms >= offboard_cmd_ms_ &&
          now_ms - offboard_cmd_ms_ >= retry_ms))) {
        ++offboard_cmd_attempts_;
        offboard_cmd_ms_ = now_ms;
        (void)input.command_sender->SendCommand(
            kMavCmdDoSetMode, kMavModeFlagCustomModeEnabled,
            kPx4MainModeOffboard, kPx4SubModeOffboard, 0.f, 0.f, 0.f, 0.f);
        SPDLOG_INFO("估计器自愈返航: 已发 DO_SET_MODE(Offboard 6/0) 尝试第 {} 次",
                    offboard_cmd_attempts_);
    }
}

void EstimatorRecovery::UpdateHoldModeCommand(
    uint64_t now_ms, const common::FlightStateSnapshot& flight,
    communication::IPx4CommandSender* sender, bool force_now) {
    if (mode_confirmed_ || sender == nullptr) {
        return;
    }
    const bool in_hold = flight.flight_mode == kPx4FlightMainModeAuto &&
                         flight.flight_sub_mode == kPx4FlightSubModeAutoLoiter;
    if (in_hold) {
        mode_confirmed_ = true;
        SPDLOG_INFO(
            "估计器保护: 飞控已确认处于 AUTO.LOITER(HOLD 4/3)，停止发送切模式命令");
        return;
    }
    if (IsPx4ManualTakeoverMode(flight.flight_mode)) {
        mode_confirmed_ = true;
        SPDLOG_WARN(
            "估计器保护: 飞控处于飞手手动接管模式（mode={}/{}），"
            "不再下发切 AUTO.LOITER(HOLD 4/3) 与飞手争控（仅保留 bit14 与任务冻结）",
            flight.flight_mode, flight.flight_sub_mode);
        return;
    }
    bool retry_window_elapsed = false;
    if (mode_attempts_ > 0) {
        const common::CommandAckStatus ack = sender->AckStatus();
        if (ack.matched_count > mode_ack_baseline_matched_ &&
            ack.last_command == kMavCmdDoSetMode &&
            ack.last_time_ms >= mode_ms_ &&
            ack.last_result == kMavResultAccepted) {
            mode_confirmed_ = true;
            SPDLOG_INFO(
                "估计器保护: DO_SET_MODE(AUTO.LOITER 4/3) 已收到 ACCEPTED ACK，停止重试");
            return;
        }
        retry_window_elapsed =
            now_ms >= mode_ms_ &&
            now_ms - mode_ms_ >= static_cast<uint64_t>(command_retry_.count());
    }
    if (mode_attempts_ >= mode_max_attempts_) {
        if (!retry_window_elapsed) {
            return;
        }
        if (!mode_exhausted_logged_) {
            mode_exhausted_logged_ = true;
            SPDLOG_ERROR(
                "估计器保护: 切 AUTO.LOITER(HOLD 4/3) 连续 {} 次未确认/入队失败，"
                "当前模式={}/{}，依赖飞控 COM_OBL_RC_ACT=5(Hold) 或人工接管",
                mode_attempts_, flight.flight_mode, flight.flight_sub_mode);
        }
        return;
    }
    if (!force_now && mode_attempts_ > 0 && !retry_window_elapsed) {
        return;
    }
    ++mode_attempts_;
    mode_ms_ = now_ms;
    mode_ack_baseline_matched_ = sender->AckStatus().matched_count;
    const bool queued = sender->SendCommand(
        kMavCmdDoSetMode, kMavModeFlagCustomModeEnabled, kPx4MainModeAuto,
        kPx4SubModeAutoLoiter, 0.f, 0.f, 0.f, 0.f);
    if (queued) {
        mode_queued_ = true;
    }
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
                "PX4 GNSS 新息拒收观测（GPS_GLITCH，飞控已自主隔离，不冻结任务）: "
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
                        "真气压与 EKF 高度差异观测（仅记录，不切HOLD）: 差={:.2f}m "
                        "{} {} state={} count={}",
                        diff, FormatThreeHeights(flight, now_ms, radar_),
                        FormatEstimatorDiag(flight), input.mission_state_name,
                        baro_mismatch_obs_count_);
                }
            }
        }
    }

    const EstimatorGuardResult result =
        guard_.Update(flight, now_ms, flight.armed, radar_.ToGateParams(),
                      input.near_takeoff_or_landing);
    if (result.severity == EstimatorSeverity::kOk) {
        return decision;
    }

    const auto prev_severity = Severity();
    if (result.severity == EstimatorSeverity::kHeightWarning) {
        if (prev_severity != EstimatorSeverity::kHeightWarning) {
            severity_.store(
                static_cast<uint8_t>(EstimatorSeverity::kHeightWarning),
                std::memory_order_release);
            SPDLOG_WARN(
                "估计器保护预警 [L1可疑预警]（仅记录+告警，不切模式、不冻结任务）: "
                "判据={}({}) 数值={:.2f} {} {} state={}",
                EstimatorIssueLabel(result.issue),
                HeightCompareSourceLabel(result.height_compare_source),
                result.magnitude, FormatThreeHeights(flight, now_ms, radar_),
                FormatEstimatorDiag(flight), input.mission_state_name);
        }
        return decision;
    }

    if (input.command_sender == nullptr) {
        severity_.store(static_cast<uint8_t>(EstimatorSeverity::kFault),
                        std::memory_order_release);
        if (!mode_unavailable_logged_) {
            mode_unavailable_logged_ = true;
            SPDLOG_WARN(
                "估计器保护判据命中（命令接口未注入：只读运行，不处置）: "
                "级别={} 判据={} 数值={:.2f} {} {} armed={}",
                EstimatorSeverityLabel(result.severity),
                EstimatorIssueLabel(result.issue), result.magnitude,
                FormatThreeHeights(flight, now_ms, radar_),
                FormatEstimatorDiag(flight), flight.armed ? 1 : 0);
        }
        return decision;
    }

    if (!Degraded()) {
        degraded_.store(true, std::memory_order_release);
        severity_.store(static_cast<uint8_t>(result.severity),
                        std::memory_order_release);
        degraded_since_ms_ = result.since_ms;
        mode_queued_ = false;
        mode_confirmed_ = false;
        mode_attempts_ = 0;
        mode_max_attempts_ = kModeMaxAttempts;
        mode_exhausted_logged_ = false;
        UpdateHoldModeCommand(now_ms, flight, input.command_sender,
                              /*force_now=*/true);

        const bool can_verify =
            cfg_.max_recover_attempts > 0 &&
            recover_count_ < cfg_.max_recover_attempts &&
            input.mission_state != common::MissionState::kLanding &&
            flight.armed;
        if (can_verify) {
            freeze_stage_ = EstimatorFreezeStage::kVerifying;
            verify_started_ms_ = now_ms;
            stable_since_ms_ = 0;
            prev_local_valid_ = flight.local_position_valid;
            prev_local_stamp_ms_ = flight.local_position_time_ms;
            prev_local_x_ = static_cast<double>(flight.local_x_m);
            prev_local_y_ = static_cast<double>(flight.local_y_m);
            prev_local_z_ = static_cast<double>(flight.local_z_m);
            prev_local_vx_ = static_cast<double>(flight.vx_mps);
            prev_local_vy_ = static_cast<double>(flight.vy_mps);
            prev_local_vz_ = static_cast<double>(flight.vz_mps);
            last_fail_reason_.clear();
        } else {
            freeze_stage_ = EstimatorFreezeStage::kPermanentLock;
        }

        const std::string heights = FormatThreeHeights(flight, now_ms, radar_);
        const std::string est_diag = FormatEstimatorDiag(flight);
        const char* mode_state =
            mode_confirmed_
                ? "已确认（HOLD 4/3）"
                : (mode_queued_ ? "已入队（HOLD 4/3，待确认）"
                                : "入队失败（将重试）");
        if (prev_severity == EstimatorSeverity::kHeightWarning) {
            SPDLOG_ERROR(
                "估计器保护升级 [L1可疑预警 -> L2严重故障]: 切 AUTO.LOITER(HOLD 4/3) "
                "悬停并冻结任务: 判据={} 数值={:.2f} {} {} 模式命令={} 阶段={}({}/{}) state={}",
                EstimatorIssueLabel(result.issue), result.magnitude, heights,
                est_diag, mode_state, can_verify ? "悬停复核" : "永久锁死",
                recover_count_, cfg_.max_recover_attempts,
                input.mission_state_name);
        } else {
            SPDLOG_ERROR(
                "估计器保护触发 [{}]: 切 AUTO.LOITER(HOLD 4/3) 悬停并冻结任务: "
                "判据={} 数值={:.2f} {} {} 模式命令={} 阶段={}({}/{}) state={}",
                EstimatorSeverityLabel(result.severity),
                EstimatorIssueLabel(result.issue), result.magnitude, heights,
                est_diag, mode_state, can_verify ? "悬停复核" : "永久锁死",
                recover_count_, cfg_.max_recover_attempts,
                input.mission_state_name);
        }
    } else {
        switch (freeze_stage_) {
            case EstimatorFreezeStage::kVerifying:
                UpdateHoldModeCommand(now_ms, flight, input.command_sender,
                                      /*force_now=*/false);
                AdvanceRecoveryVerify(input, decision);
                break;
            case EstimatorFreezeStage::kReadyForCommand:
                UpdateHoldModeCommand(now_ms, flight, input.command_sender,
                                      /*force_now=*/false);
                if (!flight.armed ||
                    IsPx4ManualTakeoverMode(flight.flight_mode)) {
                    freeze_stage_ = EstimatorFreezeStage::kPermanentLock;
                } else if (const char* fail_reason =
                               CheckRecoveryHealthTick(input)) {
                    freeze_stage_ = EstimatorFreezeStage::kVerifying;
                    verify_started_ms_ = now_ms;
                    stable_since_ms_ = 0;
                    last_fail_reason_ = fail_reason;
                    SPDLOG_WARN(
                        "估计器待返航确认期间指标退化（{}），退回悬停复核",
                        fail_reason);
                }
                break;
            case EstimatorFreezeStage::kReenteringOffboard:
                AdvanceOffboardReentry(input, decision);
                if (!Degraded()) {
                    return decision;
                }
                break;
            case EstimatorFreezeStage::kPermanentLock:
            case EstimatorFreezeStage::kNone:
                UpdateHoldModeCommand(now_ms, flight, input.command_sender,
                                      /*force_now=*/false);
                break;
        }
    }

    if (input.mission_state == common::MissionState::kLanding &&
        flight.landed_state_valid && flight.landed && !flight.armed) {
        decision.transition_landing_to_disarmed = true;
        return decision;
    }

    if (freeze_diag_ms_ == 0 ||
        (now_ms >= freeze_diag_ms_ &&
         now_ms - freeze_diag_ms_ >= kFreezeDiagIntervalMs)) {
        freeze_diag_ms_ = now_ms;
        const char* stage_label = "永久锁死";
        switch (freeze_stage_) {
            case EstimatorFreezeStage::kVerifying:
                stage_label = "悬停复核中";
                break;
            case EstimatorFreezeStage::kReadyForCommand:
                stage_label = "复核通过待65020返航";
                break;
            case EstimatorFreezeStage::kReenteringOffboard:
                stage_label = "重进Offboard中";
                break;
            case EstimatorFreezeStage::kPermanentLock:
            case EstimatorFreezeStage::kNone:
                stage_label = "永久锁死";
                break;
        }
        SPDLOG_INFO(
            "估计器保护冻结中 [{}]: state={} 判据={} 阶段={} 额度={}/{} 已持续={}s "
            "HOLD确认={} 尝试={}/{} 飞控模式={}/{}",
            EstimatorSeverityLabel(Severity()), input.mission_state_name,
            EstimatorIssueLabel(guard_.result().issue), stage_label,
            recover_count_, cfg_.max_recover_attempts,
            now_ms >= degraded_since_ms_
                ? (now_ms - degraded_since_ms_) / 1000
                : 0,
            mode_confirmed_ ? "是" : "否", mode_attempts_, mode_max_attempts_,
            flight.flight_mode, flight.flight_sub_mode);
    }

    return decision;
}

}  // namespace drone::state_machine
