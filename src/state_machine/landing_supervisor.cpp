/**
 * @file landing_supervisor.cpp
 * @brief S13 两段降落协调器实现（2026-12-23 分层降落：沿 Home 点垂直线归位 + 纯垂直线性减速至 5m 内 → 切 PX4 AUTO.LAND）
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
/// 这些阈值必须按墙钟而非控制拍计数：状态机外环由 10Hz 调到 30Hz 后，
/// 原“10 拍/5 拍”会从 1000ms/500ms 缩短到 333ms/167ms，导致雷达仅 2 个
/// 样本即锁定、意图不可用 0.33s 就提前交 PX4 AUTO.LAND。
constexpr uint64_t kIntentUnusableTimeoutMs = 1000;
constexpr uint64_t kDiagIntervalMs = 1000;
constexpr double kRadarAcquireMaxM = 7.5;
constexpr double kRadarImmediateLockM = 5.0;
constexpr uint64_t kRadarAcquireHoldMs = 500;
constexpr uint64_t kRadarReleaseHoldMs = 500;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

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
    const double target_alt = std::max(0.0, cfg.descend_target_ag_m);
    const double slow_zone = std::max(target_alt, cfg.descend_slow_zone_m);

    if (relative_alt_m >= slow_zone) {
        return fast_speed;
    }
    if (relative_alt_m <= target_alt || (slow_zone - target_alt) <= 1e-6) {
        return slow_speed;
    }
    // 线性减速带 [target_alt, slow_zone]：从 fast_speed 连续线性减速至 slow_speed，
    // 消除带着 1.0 m/s 垂速切换 AUTO.LAND 的垂向顿挫。
    const double ratio =
        (relative_alt_m - target_alt) / (slow_zone - target_alt);
    return slow_speed + (fast_speed - slow_speed) * ratio;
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
    entry_alt_checked_ = false;
    fallback_xy_latched_ = false;
    fallback_xy_ = common::Vec2Ned{};
    yaw_locked_ = false;
    locked_yaw_deg_ = 0.0;
    handover_hold_since_ms_ = 0;
    handover_confirmed_ = false;
    handover_confirmed_logged_ = false;
    intent_unusable_streak_ = 0;
    intent_unusable_since_ms_ = 0;
    descent_timeout_warned_ = false;
    height_source_logged_ = false;
    radar_locked_ = false;
    radar_hold_valid_ = false;
    radar_acquire_streak_ = 0;
    radar_lost_streak_ = 0;
    radar_acquire_since_ms_ = 0;
    radar_lost_since_ms_ = 0;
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
            "S13a Home 垂直线分层纯垂直降落开始: 交接高度={:.2f}m 主降速={:.2f}m/s "
            "线性减速带={:.1f}m→{:.1f}m({:.2f}→{:.2f}m/s) 超时={}ms",
            landing_.descend_target_ag_m, landing_.descend_speed_mps,
            landing_.descend_slow_zone_m, landing_.descend_target_ag_m,
            landing_.descend_speed_mps, landing_.descend_slow_speed_mps,
            landing_.descent_timeout.count());
    }
    SPDLOG_INFO("降落阶段: {}",
                descent_phase_
                    ? "S13a 高度判定（在 Home 点垂直线归位后线性减速纯垂直下降，≤交接高度且水平到位直切 AUTO.LAND）"
                    : (takeover_
                           ? "PX4 已接管，停止发设定值并等待 landed/disarmed"
                           : "发 AUTO.LAND（4/6）"));
}

void LandingSupervisor::EnterHandover() {
    descent_phase_ = false;
    handover_hold_since_ms_ = 0;
    intent_unusable_streak_ = 0;
    intent_unusable_since_ms_ = 0;
    radar_locked_ = false;
    radar_hold_valid_ = false;
    radar_acquire_streak_ = 0;
    radar_lost_streak_ = 0;
    radar_acquire_since_ms_ = 0;
    radar_lost_since_ms_ = 0;
}

void LandingSupervisor::LockYawOnly(
    const common::FlightStateSnapshot& flight) {
    if (!yaw_locked_ && flight.attitude_valid && std::isfinite(flight.yaw_rad)) {
        locked_yaw_deg_ = static_cast<double>(flight.yaw_rad) * kRadToDeg;
        yaw_locked_ = true;
    }
}

common::Vec2Ned LandingSupervisor::ResolveAnchorXy(
    const LandingStepInput& input) {
    const auto& flight = *input.flight;
    if (input.home_xy.has_value()) {
        return *input.home_xy;
    }
    // Home 水平基准不可用（正常 S12 到达路径不会发生）：退化为一次性锁存当前 XY
    // 纯垂直下降，宁可在当前位置垂直落地也不乱飞。
    if (!fallback_xy_latched_ && flight.local_position_valid) {
        fallback_xy_ = common::Vec2Ned{flight.local_x_m, flight.local_y_m};
        fallback_xy_latched_ = true;
        SPDLOG_WARN(
            "S13 Home 水平基准不可用，退化为锁存当前 XY({:.2f},{:.2f}) 纯垂直下降",
            fallback_xy_.north_m, fallback_xy_.east_m);
    }
    if (fallback_xy_latched_) {
        return fallback_xy_;
    }
    return common::Vec2Ned{flight.local_x_m, flight.local_y_m};
}

std::optional<LandingSupervisor::Geometry> LandingSupervisor::ComputeGeometry(
    const LandingStepInput& input) {
    if (input.flight == nullptr || !input.flight->local_position_valid ||
        !input.base_z.has_value()) {
        return std::nullopt;
    }
    const auto& flight = *input.flight;
    // 水平锚点始终是 Home 点（WGS84 经当前 EKF 锚点重投影）：S12 先飞到 Home 点，
    // S13 在 Home 点正上方垂直下降，消除"到达半径残差 = 落点偏差"。
    const common::Vec2Ned anchor_xy = ResolveAnchorXy(input);
    const double ekf_relative_alt =
        *input.base_z - static_cast<double>(flight.local_z_m);
    const auto height = common::AboveTakeoffM(
        flight, input.now_ms, radar_.ToGateParams(), ekf_relative_alt);
    if (!height.has_value()) {
        return std::nullopt;
    }
    Geometry geo;
    geo.anchor_xy = anchor_xy;
    geo.base_z = *input.base_z;
    geo.relative_alt_m = height->agl_m;
    geo.height_source = height->source;
    geo.radar_reject = height->radar_reject;
    geo.ekf_relative_alt_m = ekf_relative_alt;
    geo.horizontal_m = std::hypot(
        static_cast<double>(anchor_xy.north_m) -
            static_cast<double>(flight.local_x_m),
        static_cast<double>(anchor_xy.east_m) -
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
            radar_lost_since_ms_ = 0;
            last_radar_agl_m_ = *radar_raw;
            last_radar_local_z_m_ = static_cast<double>(flight.local_z_m);
            radar_hold_valid_ = true;
            geo.relative_alt_m = *radar_raw;
            geo.height_source = common::HeightSource::kRadar;
            geo.radar_reject = common::RadarRejectReason::kNone;
            return;
        }
        ++radar_lost_streak_;
        if (radar_lost_since_ms_ == 0) {
            radar_lost_since_ms_ = now_ms;
        }
        const bool release_hold =
            now_ms >= radar_lost_since_ms_ &&
            now_ms - radar_lost_since_ms_ < kRadarReleaseHoldMs;
        if (release_hold && radar_hold_valid_) {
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
            "S13a 雷达连续无效约 {}ms（{} 个决策拍），高度源退化为 {}（{:.2f}m，原因={}）",
            radar_lost_streak_ > 0 && now_ms >= radar_lost_since_ms_
                ? now_ms - radar_lost_since_ms_
                : 0,
            radar_lost_streak_, common::HeightSourceText(geo.height_source),
            geo.relative_alt_m, common::RadarRejectReasonText(radar_reject));
        radar_lost_since_ms_ = 0;
        return;
    }

    if (radar_raw.has_value()) {
        if (*radar_raw <= kRadarImmediateLockM) {
            radar_locked_ = true;
            radar_acquire_streak_ += 1;
            radar_acquire_since_ms_ = 0;
        } else if (*radar_raw <= kRadarAcquireMaxM) {
            ++radar_acquire_streak_;
            if (radar_acquire_since_ms_ == 0) {
                radar_acquire_since_ms_ = now_ms;
            }
            if (now_ms >= radar_acquire_since_ms_ &&
                now_ms - radar_acquire_since_ms_ >= kRadarAcquireHoldMs) {
                radar_locked_ = true;
            }
        } else {
            radar_acquire_streak_ = 0;
            radar_acquire_since_ms_ = 0;
        }
    } else {
        radar_acquire_streak_ = 0;
        radar_acquire_since_ms_ = 0;
    }

    if (radar_locked_) {
        radar_lost_streak_ = 0;
        radar_lost_since_ms_ = 0;
        radar_acquire_since_ms_ = 0;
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
                "S13a 跳过: 落点不在围栏区域内，直接交 PX4 AUTO.LAND");
            EnterHandover();
            StepHandover(input, decision);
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

    // 只锁存进入时的航向；水平目标由 ResolveAnchorXy 每拍跟随 Home 点。
    LockYawOnly(flight);

    auto geo = ComputeGeometry(input);
    if (!geo.has_value()) {
        ++intent_unusable_streak_;
        if (intent_unusable_since_ms_ == 0) {
            intent_unusable_since_ms_ = now_ms;
        }
        const uint64_t count = ++intent_fail_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN(
                "S13a 下降意图停发: 局部位置或高度基准不可用（连续 {} 拍）累计={}",
                intent_unusable_streak_, count);
        }
        if (now_ms >= intent_unusable_since_ms_ &&
            now_ms - intent_unusable_since_ms_ >= kIntentUnusableTimeoutMs) {
            SPDLOG_WARN(
                "S13a 连续约 {}ms（{} 拍）无法发布下降意图，提前交 PX4",
                now_ms - intent_unusable_since_ms_, intent_unusable_streak_);
            EnterHandover();
            StepHandover(input, decision);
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

    const bool vz_settled =
        std::isfinite(flight.vz_mps) &&
        std::fabs(static_cast<double>(flight.vz_mps)) <=
            landing_.handover_vz_mps;
    // "先到 Home 点、再下降"门槛：水平必须位于 Home 点垂直线允许半径内。
    const bool centered =
        geo->horizontal_m <= landing_.handover_horizontal_m;

    // 入口高度直判（2026-12-23）：返航到位进入 S13 时若相对高度已 ≤ descend_target_ag_m(5m)
    // 且垂速平稳、水平已在 Home 点垂直线允许半径内，直接切 PX4 AUTO.LAND(4/6)；
    // 水平尚未到位则留在 S13a 先保持高度归位，绝不带水平偏差直接落地。
    if (!entry_alt_checked_) {
        entry_alt_checked_ = true;
        if (geo->relative_alt_m <= landing_.descend_target_ag_m && vz_settled &&
            centered) {
            SPDLOG_INFO(
                "S13 入口相对高度 {:.2f}m@{} ≤ 交接高度 {:.2f}m（垂速={:.2f}m/s），"
                "水平偏移={:.2f}m ≤ {:.2f}m（已在 Home 点垂直线），"
                "直接切 PX4 AUTO.LAND（4/6）",
                geo->relative_alt_m, common::HeightSourceText(geo->height_source),
                landing_.descend_target_ag_m,
                static_cast<double>(flight.vz_mps), geo->horizontal_m,
                landing_.handover_horizontal_m);
            EnterHandover();
            StepHandover(input, decision);
            return;
        }
    }

    if (!descent_timeout_warned_ && now_ms >= descent_started_ms_ &&
        now_ms - descent_started_ms_ >=
            static_cast<uint64_t>(landing_.descent_timeout.count())) {
        descent_timeout_warned_ = true;
        SPDLOG_WARN("S13a 下降超时（{}ms，相对高度仍有 {:.2f}m），提前交 PX4",
                    now_ms - descent_started_ms_, geo->relative_alt_m);
        EnterHandover();
        StepHandover(input, decision);
        return;
    }

    // 过冲保护：相对高度已低于交接高度、垂速收敛且水平已在 Home 垂直线允许半径内，
    // 不再向上拉，直接切 AUTO.LAND；水平未到位则继续保持在当前高度归位。
    const bool landing_overshoot =
        geo->relative_alt_m <=
            landing_.descend_target_ag_m - kLandingOvershootEpsilonM &&
        vz_settled && centered;
    if (landing_overshoot) {
        SPDLOG_WARN(
            "S13a 高度已低于交接高度（高度={:.2f}m@{} 目标={:.2f}m 垂速={:.2f}m/s），"
            "不向上修正，直接交 PX4 AUTO.LAND",
            geo->relative_alt_m, common::HeightSourceText(geo->height_source),
            landing_.descend_target_ag_m, static_cast<double>(flight.vz_mps));
        EnterHandover();
        StepHandover(input, decision);
        return;
    }

    const double descent_speed_limit =
        ComputeDescentSpeed(geo->relative_alt_m, landing_);
    // 水平未归位时只做慢速归位（交叉限速取交接末端慢速），不动高度。
    const double speed_limit =
        centered ? descent_speed_limit
                 : std::min(descent_speed_limit,
                            landing_.descend_slow_speed_mps);
    double descent_target_z =
        (geo->height_source == common::HeightSource::kEkf)
            ? (geo->base_z - landing_.descend_target_ag_m)
            : (static_cast<double>(flight.local_z_m) +
               (geo->relative_alt_m - landing_.descend_target_ag_m));
    if (!centered) {
        // 未到达 Home 点垂直线：保持当前高度，先向 Home 点归位，归位后再开始纯垂直下降。
        descent_target_z = static_cast<double>(flight.local_z_m);
    }
    // 只降不升：任何高度源绝不允许把目标点往当前高度上方抬。
    descent_target_z =
        std::max(descent_target_z, static_cast<double>(flight.local_z_m));

    LandingIntentCommand cmd;
    cmd.home_xy = geo->anchor_xy;
    cmd.target_z = descent_target_z;
    cmd.speed_limit_mps = speed_limit;
    cmd.yaw_valid = yaw_locked_;
    cmd.yaw_deg = locked_yaw_deg_;
    decision.intent = cmd;
    intent_unusable_streak_ = 0;
    intent_unusable_since_ms_ = 0;

    // 交段判据：落入交接高度内（≤ 5.0m + 容差）、垂速已随线性斜坡收敛（≤ handover_vz_mps）
    // 且相对 Home 点水平稳定在允许半径内，持续 handover_hold 后切 PX4 AUTO.LAND(4/6)。
    const bool at_target =
        geo->relative_alt_m <=
            landing_.descend_target_ag_m + landing_.handover_alt_tolerance_m &&
        vz_settled &&
        geo->horizontal_m <= landing_.handover_horizontal_m;
    if (!at_target) {
        handover_hold_since_ms_ = 0;
    } else if (handover_hold_since_ms_ == 0) {
        handover_hold_since_ms_ = now_ms;
    }
    if (at_target && now_ms >= handover_hold_since_ms_ &&
        now_ms - handover_hold_since_ms_ >=
            static_cast<uint64_t>(landing_.handover_hold.count())) {
        SPDLOG_INFO(
            "S13a 交段判据满足（高度={:.2f}m@{} 垂速={:.2f}m/s "
            "水平偏移={:.2f}m 保持={}ms），发 AUTO.LAND（4/6）交 PX4",
            geo->relative_alt_m, common::HeightSourceText(geo->height_source),
            static_cast<double>(flight.vz_mps), geo->horizontal_m,
            now_ms - handover_hold_since_ms_);
        decision.intent.reset();
        EnterHandover();
        StepHandover(input, decision);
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
            "S13a Home 垂直线下降摘要: 高度={:.2f}m@{}{} 目标={:.2f}m 垂速={:.2f}m/s "
            "距Home水平={:.2f}m 已归位={} 地速={:.2f}m/s 线性限速={:.2f}m/s",
            geo->relative_alt_m, common::HeightSourceText(geo->height_source),
            height_cmp, landing_.descend_target_ag_m,
            static_cast<double>(flight.vz_mps), geo->horizontal_m,
            centered ? "是" : "否", geo->ground_speed_mps, speed_limit);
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

    check_ack();

    // 等待 AUTO.LAND ACK 确认的极短窗口内，保持 Home 点水平目标（随当前锚点重投影）、
    // 当前高度与进入时锁存的航向；水平已收敛在允许半径内，保持的是 Home 点而非旧基准。
    LockYawOnly(flight);
    const common::Vec2Ned anchor_xy = ResolveAnchorXy(input);
    const bool already_landed = flight.landed_state_valid && flight.landed;
    if (landing_.enabled && !handover_confirmed_ && !already_landed &&
        flight.local_position_valid) {
        if (hold_intent_ms_ == 0 ||
            (now_ms >= hold_intent_ms_ &&
             now_ms - hold_intent_ms_ >= kIntentRepublishIntervalMs)) {
            hold_intent_ms_ = now_ms;
            LandingIntentCommand hold;
            hold.home_xy = anchor_xy;
            hold.target_z = static_cast<double>(flight.local_z_m);
            hold.speed_limit_mps = landing_.descend_slow_speed_mps;
            hold.yaw_valid = yaw_locked_;
            hold.yaw_deg = locked_yaw_deg_;
            decision.intent = hold;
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
        check_ack();
        if (handover_confirmed_) {
            decision.intent.reset();
        }
    }

    if (handover_confirmed_ && !handover_confirmed_logged_) {
        handover_confirmed_logged_ = true;
        SPDLOG_INFO(
            "S13 交段确认: PX4 已接管降落（AUTO.LAND），{}",
            landing_.enabled ? "停止发布 intent 并即时撤控，只监视 landed/armed"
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
