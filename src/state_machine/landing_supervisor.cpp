/**
 * @file landing_supervisor.cpp
 * @brief S13 两段降落协调器实现（从 MissionStateMachine 拆出，保持既有判据与日志语义不变）
 */
#include "state_machine/landing_supervisor.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

#include <spdlog/spdlog.h>

#include "communication/px4_link.h"

namespace drone::state_machine {
namespace {

constexpr uint16_t kMavCmdDoSetMode = 176;
constexpr float kMavModeFlagCustomModeEnabled = 1.0F;
constexpr float kPx4MainModeAuto = 4.0F;
constexpr float kPx4SubModeAutoLand = 6.0F;
constexpr uint8_t kPx4FlightMainModeAuto = 4;
constexpr uint8_t kPx4FlightSubModeAutoLand = 6;
constexpr uint8_t kPx4FlightMainModeOffboard = 6;
constexpr uint8_t kPx4FlightSubModeOffboard = 0;

constexpr uint64_t kIntentRepublishIntervalMs = 100;
constexpr double kLowAltitudeDriftM = 1.0;
constexpr double kLowAltitudeDriftSpeedMps = 0.5;
constexpr uint64_t kLowAltitudeDriftHoldMs = 500;
constexpr double kPreCenterStartM = 0.8;
constexpr double kPreCenterDoneM = 0.6;
constexpr double kPreCenterDoneSpeedMps = 0.4;
constexpr double kPreCenterSpeedMps = 0.5;
constexpr uint64_t kPreCenterTimeoutMs = 10000;
constexpr uint64_t kIntentUnusableFrames = 10;
constexpr uint64_t kDiagIntervalMs = 1000;
constexpr double kSlowRampWidthM = 1.5;
constexpr double kFinalDecelWidthM = 0.6;
constexpr double kRadarAcquireMaxM = 7.5;
constexpr double kRadarImmediateLockM = 5.0;
constexpr uint32_t kRadarAcquireFrames = 5;
constexpr uint32_t kRadarReleaseFrames = 5;

}  // namespace

LandingSupervisor::LandingSupervisor(config::LandingConfig landing_config,
                                     config::RadarConfig radar_config,
                                     std::chrono::milliseconds command_retry)
    : landing_(std::move(landing_config)),
      radar_(std::move(radar_config)),
      command_retry_(command_retry) {}

bool LandingSupervisor::ShouldLogThrottled(uint64_t count) {
    return count == 1U || (count % 100U) == 0U;
}

double LandingSupervisor::ComputeDescentSpeed(
    double relative_alt_m, const config::LandingConfig& cfg) {
    const double fast_speed =
        std::max(kLandingMinSpeedMps, cfg.descend_speed_mps);
    const double slow_speed = std::clamp(cfg.descend_slow_speed_mps,
                                         kLandingMinSpeedMps, fast_speed);
    const double min_speed = std::min(kLandingMinSpeedMps, slow_speed);
    const double target_alt = std::max(0.0, cfg.descend_target_ag_m);
    const double slow_zone = std::max(target_alt, cfg.descend_slow_zone_m);

    if (relative_alt_m >= slow_zone + kSlowRampWidthM) {
        return fast_speed;
    }
    if (relative_alt_m > slow_zone) {
        const double ratio = (relative_alt_m - slow_zone) / kSlowRampWidthM;
        return slow_speed + (fast_speed - slow_speed) * ratio;
    }

    const double final_decel_width =
        std::min(kFinalDecelWidthM, slow_zone - target_alt);
    const double final_decel_top = target_alt + final_decel_width;
    if (relative_alt_m >= final_decel_top) {
        return slow_speed;
    }
    if (relative_alt_m <= target_alt || final_decel_width <= 1e-6) {
        return min_speed;
    }
    const double ratio = (relative_alt_m - target_alt) / final_decel_width;
    return min_speed + (slow_speed - min_speed) * ratio;
}

void LandingSupervisor::Reset() {
    command_sent_ = false;
    command_ms_ = 0;
    ack_baseline_matched_ = 0;
    takeover_ = false;
    command_unavailable_logged_ = false;
    command_fail_count_ = 0;
    wait_px4_disarm_logged_ = false;
    descent_phase_ = false;
    descent_started_ms_ = 0;
    fence_checked_ = false;
    handover_hold_since_ms_ = 0;
    handover_confirmed_ = false;
    handover_confirmed_logged_ = false;
    intent_unusable_streak_ = 0;
    drift_since_ms_ = 0;
    pre_center_active_ = false;
    pre_center_done_ = false;
    pre_center_started_ms_ = 0;
    pre_center_hold_z_ = 0.0;
    descent_timeout_warned_ = false;
    height_source_logged_ = false;
    radar_locked_ = false;
    radar_hold_valid_ = false;
    radar_acquire_streak_ = 0;
    radar_lost_streak_ = 0;
    last_radar_agl_m_ = 0.0;
    last_radar_local_z_m_ = 0.0;
    px4_reject_warned_ = false;
    intent_fail_count_ = 0;
    diag_last_ms_ = 0;
    hold_intent_ms_ = 0;
}

void LandingSupervisor::Enter(uint64_t now_ms, bool has_command_sender,
                              bool px4_takeover) {
    Reset();
    takeover_ = px4_takeover;
    descent_phase_ = landing_.enabled && has_command_sender && !takeover_;
    descent_started_ms_ = descent_phase_ ? now_ms : 0;
    if (descent_phase_) {
        SPDLOG_INFO(
            "S13a 机载受控下降开始: 交段相对高度={:.2f}m 主降速={:.2f}m/s "
            "低速档={:.2f}m/s(≤{:.1f}m) 超时={}ms",
            landing_.descend_target_ag_m, landing_.descend_speed_mps,
            landing_.descend_slow_speed_mps, landing_.descend_slow_zone_m,
            landing_.descent_timeout.count());
    }
    SPDLOG_INFO("降落阶段: {}",
                descent_phase_
                    ? "S13a 机载受控下降（到交段判据后发 AUTO.LAND 4/6）"
                    : (takeover_
                           ? "PX4 已接管，停止发设定值并等待 landed/disarmed"
                           : "发 AUTO.LAND（4/6）"));
}

void LandingSupervisor::EnterHandover() {
    descent_phase_ = false;
    handover_hold_since_ms_ = 0;
    intent_unusable_streak_ = 0;
    drift_since_ms_ = 0;
    pre_center_active_ = false;
    pre_center_done_ = true;
    radar_locked_ = false;
    radar_hold_valid_ = false;
    radar_acquire_streak_ = 0;
    radar_lost_streak_ = 0;
}

std::optional<LandingSupervisor::Geometry> LandingSupervisor::ComputeGeometry(
    const LandingStepInput& input) const {
    if (input.flight == nullptr || !input.flight->local_position_valid ||
        !input.home_xy.has_value() || !input.base_z.has_value()) {
        return std::nullopt;
    }
    const auto& flight = *input.flight;
    const double ekf_relative_alt =
        *input.base_z - static_cast<double>(flight.local_z_m);
    const auto height = common::AboveTakeoffM(
        flight, input.now_ms, radar_.ToGateParams(), ekf_relative_alt);
    if (!height.has_value()) {
        return std::nullopt;
    }
    Geometry geo;
    geo.home_xy = *input.home_xy;
    geo.base_z = *input.base_z;
    geo.relative_alt_m = height->agl_m;
    geo.height_source = height->source;
    geo.radar_reject = height->radar_reject;
    geo.ekf_relative_alt_m = ekf_relative_alt;
    geo.horizontal_m = std::hypot(
        static_cast<double>(input.home_xy->north_m) -
            static_cast<double>(flight.local_x_m),
        static_cast<double>(input.home_xy->east_m) -
            static_cast<double>(flight.local_y_m));
    geo.ground_speed_mps =
        std::hypot(std::isfinite(flight.vx_mps)
                       ? static_cast<double>(flight.vx_mps)
                       : 0.0,
                   std::isfinite(flight.vy_mps)
                       ? static_cast<double>(flight.vy_mps)
                       : 0.0);
    return geo;
}

void LandingSupervisor::ApplyRadarHysteresis(
    const common::FlightStateSnapshot& flight, uint64_t now_ms, Geometry& geo) {
    if (!radar_.enabled) {
        return;
    }
    common::RadarRejectReason radar_reject = common::RadarRejectReason::kNone;
    const auto radar_raw = common::RadarAglM(
        flight, now_ms, radar_.ToGateParams(), &radar_reject);

    if (radar_locked_) {
        if (radar_raw.has_value()) {
            radar_lost_streak_ = 0;
            last_radar_agl_m_ = *radar_raw;
            last_radar_local_z_m_ = static_cast<double>(flight.local_z_m);
            radar_hold_valid_ = true;
            geo.relative_alt_m = *radar_raw;
            geo.height_source = common::HeightSource::kRadar;
            geo.radar_reject = common::RadarRejectReason::kNone;
            return;
        }
        ++radar_lost_streak_;
        if (radar_lost_streak_ < kRadarReleaseFrames && radar_hold_valid_) {
            const double held_agl = std::max(
                0.0, last_radar_agl_m_ + (last_radar_local_z_m_ -
                                          static_cast<double>(flight.local_z_m)));
            geo.relative_alt_m = held_agl;
            geo.height_source = common::HeightSource::kRadar;
            geo.radar_reject = radar_reject;
            return;
        }
        radar_locked_ = false;
        radar_hold_valid_ = false;
        radar_acquire_streak_ = 0;
        SPDLOG_INFO(
            "S13a 雷达连续无效 {} 拍，高度源退化为 {}（{:.2f}m，原因={}）",
            radar_lost_streak_, common::HeightSourceText(geo.height_source),
            geo.relative_alt_m, common::RadarRejectReasonText(radar_reject));
        return;
    }

    if (radar_raw.has_value()) {
        if (*radar_raw <= kRadarImmediateLockM) {
            radar_locked_ = true;
            radar_acquire_streak_ = kRadarAcquireFrames;
        } else if (*radar_raw <= kRadarAcquireMaxM) {
            ++radar_acquire_streak_;
            if (radar_acquire_streak_ >= kRadarAcquireFrames) {
                radar_locked_ = true;
            }
        } else {
            radar_acquire_streak_ = 0;
        }
    } else {
        radar_acquire_streak_ = 0;
    }

    if (radar_locked_) {
        radar_lost_streak_ = 0;
        last_radar_agl_m_ = *radar_raw;
        last_radar_local_z_m_ = static_cast<double>(flight.local_z_m);
        radar_hold_valid_ = true;
        geo.relative_alt_m = *radar_raw;
        geo.height_source = common::HeightSource::kRadar;
        geo.radar_reject = common::RadarRejectReason::kNone;
        if (height_source_logged_) {
            SPDLOG_INFO(
                "S13a 高度源切入雷达AGL: 雷达={:.2f}m（连续有效 {} 拍）",
                *radar_raw, radar_acquire_streak_);
        }
        return;
    }

    if (geo.height_source == common::HeightSource::kRadar) {
        if (geo.ekf_relative_alt_m.has_value()) {
            geo.relative_alt_m = *geo.ekf_relative_alt_m;
            geo.height_source = common::HeightSource::kEkf;
        }
        geo.radar_reject = common::RadarRejectReason::kNone;
    }
}

void LandingSupervisor::StepDescent(const LandingStepInput& input,
                                    LandingStepDecision& decision) {
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    if (!fence_checked_) {
        fence_checked_ = true;
        if (!input.home_inside_fence) {
            SPDLOG_WARN(
                "S13a 跳过: Home 水平目标不在围栏区域内（或水平目标不可用），"
                "直接交 PX4 AUTO.LAND（避免控制器钳制把落点带偏）");
            EnterHandover();
            return;
        }
    }

    const bool offboard = flight.flight_mode == kPx4FlightMainModeOffboard &&
                          flight.flight_sub_mode == kPx4FlightSubModeOffboard;
    if (!offboard) {
        const bool auto_land =
            flight.flight_mode == kPx4FlightMainModeAuto &&
            flight.flight_sub_mode == kPx4FlightSubModeAutoLand;
        if (auto_land) {
            SPDLOG_INFO("S13a→S13b: PX4 已在 AUTO.LAND（4/6），停止发布下降意图");
            handover_confirmed_ = true;
        } else {
            takeover_ = true;
            SPDLOG_WARN(
                "S13a PX4 已离开 Offboard 且非 AUTO.LAND（mode={}/{}），"
                "停止下降与命令重试，等待降落",
                flight.flight_mode, flight.flight_sub_mode);
        }
        EnterHandover();
        return;
    }

    auto geo = ComputeGeometry(input);
    if (!geo.has_value()) {
        ++intent_unusable_streak_;
        const uint64_t count = ++intent_fail_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN(
                "S13a 下降意图停发: 局部位置/高度基准/Home 水平目标不可用"
                "（连续 {} 拍）累计={}",
                intent_unusable_streak_, count);
        }
        if (intent_unusable_streak_ >= kIntentUnusableFrames) {
            SPDLOG_WARN("S13a 连续 {} 拍无法发布下降意图，提前交 PX4",
                        intent_unusable_streak_);
            EnterHandover();
        }
        return;
    }

    ApplyRadarHysteresis(flight, now_ms, *geo);

    if (radar_.enabled && !height_source_logged_) {
        height_source_logged_ = true;
        if (geo->height_source == common::HeightSource::kRadar) {
            SPDLOG_INFO("S13a 高度源: 雷达AGL（{:.2f}m）", geo->relative_alt_m);
        } else {
            const char* const reason_text =
                (geo->radar_reject == common::RadarRejectReason::kNone)
                    ? "等待量程边界迟滞锁定(≤7.5m连续稳定)"
                    : common::RadarRejectReasonText(geo->radar_reject);
            SPDLOG_INFO(
                "S13a 高度源: {}（{:.2f}m）——雷达未用上，原因={}；"
                "这是设计内的雷达→EKF退化，不是故障",
                common::HeightSourceText(geo->height_source),
                geo->relative_alt_m, reason_text);
        }
    }

    if (!descent_timeout_warned_ && now_ms >= descent_started_ms_ &&
        now_ms - descent_started_ms_ >=
            static_cast<uint64_t>(landing_.descent_timeout.count())) {
        descent_timeout_warned_ = true;
        SPDLOG_WARN("S13a 下降超时（{}ms，相对高度仍有 {:.2f}m），提前交 PX4",
                    now_ms - descent_started_ms_, geo->relative_alt_m);
        EnterHandover();
        return;
    }

    if (!pre_center_done_) {
        if (!pre_center_active_) {
            if (geo->relative_alt_m > landing_.descend_slow_zone_m &&
                geo->horizontal_m > kPreCenterStartM) {
                pre_center_active_ = true;
                pre_center_started_ms_ = now_ms;
                pre_center_hold_z_ = static_cast<double>(flight.local_z_m);
                SPDLOG_INFO(
                    "S13a 先高空水平归中: 高度={:.2f}m 水平误差={:.2f}m(>{:.1f}m)，"
                    "保持当前高度按 {:.2f}m/s 归中至 ≤{:.1f}m 再下降",
                    geo->relative_alt_m, geo->horizontal_m, kPreCenterStartM,
                    kPreCenterSpeedMps, kPreCenterDoneM);
            } else {
                pre_center_done_ = true;
            }
        }
        if (pre_center_active_) {
            const bool centered =
                geo->horizontal_m <= kPreCenterDoneM &&
                geo->ground_speed_mps <= kPreCenterDoneSpeedMps;
            const bool below_slow_zone =
                geo->relative_alt_m <= landing_.descend_slow_zone_m;
            const bool timed_out =
                now_ms >= pre_center_started_ms_ &&
                now_ms - pre_center_started_ms_ >= kPreCenterTimeoutMs;
            if (centered || below_slow_zone || timed_out) {
                pre_center_active_ = false;
                pre_center_done_ = true;
                if (timed_out) {
                    SPDLOG_WARN(
                        "S13a 高空水平归中超时（{}ms，水平误差={:.2f}m 地速={:.2f}m/s），"
                        "转入受控下降",
                        now_ms - pre_center_started_ms_, geo->horizontal_m,
                        geo->ground_speed_mps);
                } else {
                    SPDLOG_INFO(
                        "S13a 高空水平归中完成（高度={:.2f}m 水平误差={:.2f}m 地速={:.2f}m/s），"
                        "开始受控下降",
                        geo->relative_alt_m, geo->horizontal_m,
                        geo->ground_speed_mps);
                }
            } else {
                decision.intent = LandingIntentCommand{
                    geo->home_xy, pre_center_hold_z_, kPreCenterSpeedMps};
                intent_unusable_streak_ = 0;
                drift_since_ms_ = 0;
                return;
            }
        }
    }

    const bool low_alt_drifting =
        geo->relative_alt_m <= landing_.descend_slow_zone_m &&
        (geo->horizontal_m > kLowAltitudeDriftM ||
         geo->ground_speed_mps > kLowAltitudeDriftSpeedMps);
    if (!low_alt_drifting) {
        drift_since_ms_ = 0;
    } else {
        if (drift_since_ms_ == 0) {
            drift_since_ms_ = now_ms;
        }
        if (now_ms >= drift_since_ms_ &&
            now_ms - drift_since_ms_ >= kLowAltitudeDriftHoldMs) {
            SPDLOG_WARN(
                "S13a 低空水平漂移（持续 {}ms）: 相对高度={:.2f}m 水平误差={:.2f}m "
                "地速={:.2f}m/s（门限 {:.1f}m / {:.1f}m/s），立即交 PX4",
                now_ms - drift_since_ms_, geo->relative_alt_m,
                geo->horizontal_m, geo->ground_speed_mps, kLowAltitudeDriftM,
                kLowAltitudeDriftSpeedMps);
            EnterHandover();
            return;
        }
    }

    const bool landing_overshoot =
        geo->relative_alt_m <=
            landing_.descend_target_ag_m - kLandingOvershootEpsilonM &&
        geo->horizontal_m <= landing_.handover_horizontal_m &&
        geo->ground_speed_mps <= kLowAltitudeDriftSpeedMps;
    if (landing_overshoot) {
        SPDLOG_WARN(
            "S13a 高度过冲（高度={:.2f}m@{} 目标={:.2f}m 水平={:.2f}m "
            "地速={:.2f}m/s），不再向上修正，直接交 PX4 AUTO.LAND",
            geo->relative_alt_m, common::HeightSourceText(geo->height_source),
            landing_.descend_target_ag_m, geo->horizontal_m,
            geo->ground_speed_mps);
        EnterHandover();
        return;
    }

    const bool low_zone = geo->relative_alt_m <= landing_.descend_slow_zone_m;
    const double speed_limit = ComputeDescentSpeed(geo->relative_alt_m, landing_);
    double descent_target_z =
        (geo->height_source == common::HeightSource::kEkf)
            ? (geo->base_z - landing_.descend_target_ag_m)
            : (static_cast<double>(flight.local_z_m) +
               (geo->relative_alt_m - landing_.descend_target_ag_m));
    // 只降不升：任何高度源绝不允许把目标点往当前高度上方抬。
    descent_target_z =
        std::max(descent_target_z, static_cast<double>(flight.local_z_m));
    decision.intent =
        LandingIntentCommand{geo->home_xy, descent_target_z, speed_limit};
    intent_unusable_streak_ = 0;

    const bool at_target =
        geo->relative_alt_m <=
            landing_.descend_target_ag_m + landing_.handover_alt_tolerance_m &&
        std::isfinite(flight.vz_mps) &&
        std::fabs(static_cast<double>(flight.vz_mps)) <=
            landing_.handover_vz_mps &&
        geo->horizontal_m <= landing_.handover_horizontal_m;
    if (!at_target) {
        handover_hold_since_ms_ = 0;
    } else if (handover_hold_since_ms_ == 0) {
        handover_hold_since_ms_ = now_ms;
    } else if (now_ms >= handover_hold_since_ms_ &&
               now_ms - handover_hold_since_ms_ >=
                   static_cast<uint64_t>(landing_.handover_hold.count())) {
        SPDLOG_INFO(
            "S13a 交段判据满足（高度={:.2f}m@{} 垂速={:.2f}m/s "
            "水平误差={:.2f}m 保持={}ms），发 AUTO.LAND（4/6）交 PX4",
            geo->relative_alt_m, common::HeightSourceText(geo->height_source),
            static_cast<double>(flight.vz_mps), geo->horizontal_m,
            now_ms - handover_hold_since_ms_);
        EnterHandover();
        return;
    }

    if (now_ms >= diag_last_ms_ && now_ms - diag_last_ms_ >= kDiagIntervalMs) {
        diag_last_ms_ = now_ms;
        std::string height_cmp;
        if (const auto baro = common::BaroAboveTakeoffM(flight);
            baro.has_value()) {
            char buf[96];
            if (geo->ekf_relative_alt_m.has_value()) {
                std::snprintf(buf, sizeof(buf), " 真气压=%.2fm(差=%+.2fm)",
                              *baro, *baro - *geo->ekf_relative_alt_m);
            } else {
                std::snprintf(buf, sizeof(buf), " 真气压=%.2fm", *baro);
            }
            height_cmp += buf;
        }
        if (radar_.enabled) {
            if (const auto rng =
                    common::RadarAglM(flight, now_ms, radar_.ToGateParams());
                rng.has_value()) {
                char buf[64];
                std::snprintf(buf, sizeof(buf), " 雷达=%.2fm", *rng);
                height_cmp += buf;
            }
        }
        SPDLOG_INFO(
            "S13a 下降摘要: 高度={:.2f}m@{}{} 目标={:.2f}m 垂速={:.2f}m/s "
            "水平误差={:.2f}m 地速={:.2f}m/s 限速={:.2f}m/s 低空档={}",
            geo->relative_alt_m, common::HeightSourceText(geo->height_source),
            height_cmp, landing_.descend_target_ag_m,
            static_cast<double>(flight.vz_mps), geo->horizontal_m,
            geo->ground_speed_mps, speed_limit, low_zone ? "是" : "否");
    }
}

void LandingSupervisor::StepHandover(const LandingStepInput& input,
                                     LandingStepDecision& decision) {
    if (takeover_) {
        return;
    }
    if (input.command_sender == nullptr) {
        if (!command_unavailable_logged_) {
            SPDLOG_ERROR("S13 无法发 AUTO.LAND：命令接口未注入");
            command_unavailable_logged_ = true;
        }
        return;
    }
    const auto& flight = *input.flight;
    const uint64_t now_ms = input.now_ms;

    const bool offboard = flight.flight_mode == kPx4FlightMainModeOffboard &&
                          flight.flight_sub_mode == kPx4FlightSubModeOffboard;
    if (!offboard) {
        const bool auto_land =
            flight.flight_mode == kPx4FlightMainModeAuto &&
            flight.flight_sub_mode == kPx4FlightSubModeAutoLand;
        if (!auto_land) {
            takeover_ = true;
            SPDLOG_WARN(
                "S13 PX4 已离开 Offboard 且非 AUTO.LAND（mode={}/{}），"
                "停止命令重试，等待降落",
                flight.flight_mode, flight.flight_sub_mode);
            return;
        }
        handover_confirmed_ = true;
    }

    auto check_ack = [&]() {
        if (handover_confirmed_ || !command_sent_) {
            return;
        }
        const common::CommandAckStatus ack = input.command_sender->AckStatus();
        if (ack.matched_count > ack_baseline_matched_ &&
            ack.last_command == kMavCmdDoSetMode &&
            ack.last_time_ms >= command_ms_) {
            if (ack.last_result == 0) {
                handover_confirmed_ = true;
            } else if (!px4_reject_warned_) {
                px4_reject_warned_ = true;
                SPDLOG_WARN(
                    "PX4 拒绝 AUTO.LAND（DO_SET_MODE result={}），继续重试并"
                    "保持控制权",
                    ack.last_result);
            }
        }
    };

    // 先核对上一拍已发 AUTO.LAND 的回执：若 PX4 已 ACCEPTED，本拍立即确认交段，
    // 不再多发一拍保持意图，也不在重试边界误覆盖 ack_baseline_matched_。
    check_ack();

    const bool already_landed = flight.landed_state_valid && flight.landed;
    if (landing_.enabled && !handover_confirmed_ && !already_landed) {
        if (const auto geo = ComputeGeometry(input); geo.has_value()) {
            if (now_ms >= hold_intent_ms_ &&
                now_ms - hold_intent_ms_ >= kIntentRepublishIntervalMs) {
                hold_intent_ms_ = now_ms;
                decision.intent = LandingIntentCommand{
                    geo->home_xy, static_cast<double>(flight.local_z_m),
                    landing_.descend_slow_speed_mps};
            }
        }
    }

    if (!handover_confirmed_ &&
        (command_ms_ == 0 ||
         (now_ms >= command_ms_ &&
          now_ms - command_ms_ >=
              static_cast<uint64_t>(command_retry_.count())))) {
        ack_baseline_matched_ = input.command_sender->AckStatus().matched_count;
        const bool queued = input.command_sender->SendCommand(
            kMavCmdDoSetMode, kMavModeFlagCustomModeEnabled, kPx4MainModeAuto,
            kPx4SubModeAutoLand, 0.f, 0.f, 0.f, 0.f);
        command_ms_ = now_ms;
        if (queued) {
            if (!command_sent_) {
                command_sent_ = true;
                SPDLOG_INFO("S13b AUTO.LAND 命令已入队（下降已交 PX4）");
            }
        } else {
            const uint64_t count = ++command_fail_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("AUTO.LAND 入队失败（下拍重试）累计={}", count);
            }
        }
        // 兼容同步应答的 mock 发送器：若 SendCommand 当拍即产生 ACCEPTED，立即确认并撤除本拍保持意图。
        check_ack();
        if (handover_confirmed_) {
            decision.intent.reset();
        }
    }

    if (handover_confirmed_ && !handover_confirmed_logged_) {
        handover_confirmed_logged_ = true;
        SPDLOG_INFO(
            "S13 交段确认: PX4 已接管降落（AUTO.LAND），{}",
            landing_.enabled ? "停止发布 intent，只监视 landed/armed"
                             : "仅监视 landed/armed（回滚路径不发降落意图）");
    }
}

LandingStepDecision LandingSupervisor::Step(const LandingStepInput& input) {
    LandingStepDecision decision;
    if (input.flight == nullptr) {
        return decision;
    }
    const auto& flight = *input.flight;
    if (flight.landed_state_valid && flight.landed) {
        if (!flight.armed) {
            decision.transition_to_disarmed = true;
            return decision;
        }
        const bool still_offboard =
            flight.flight_mode == kPx4FlightMainModeOffboard &&
            flight.flight_sub_mode == kPx4FlightSubModeOffboard;
        if (descent_phase_) {
            SPDLOG_WARN(
                "S13a 检测到 PX4 已报 landed（仍 armed，mode={}/{}），"
                "立即停发下降意图并转 S13b 交 PX4 AUTO.LAND（4/6）",
                flight.flight_mode, flight.flight_sub_mode);
            EnterHandover();
        }
        if (still_offboard && !handover_confirmed_ && !takeover_) {
            StepHandover(input, decision);
            return decision;
        }
        if (!wait_px4_disarm_logged_) {
            wait_px4_disarm_logged_ = true;
            SPDLOG_INFO(
                "S13b 已检测到 PX4 landed（仍 armed），机载不主动发 DISARM，"
                "等待 PX4 COM_DISARM_LAND 或人工上锁");
        }
        return decision;
    }

    if (descent_phase_) {
        StepDescent(input, decision);
    } else {
        StepHandover(input, decision);
    }
    return decision;
}

}  // namespace drone::state_machine
