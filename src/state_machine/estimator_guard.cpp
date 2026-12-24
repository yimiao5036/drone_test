/**
 * @file estimator_guard.cpp
 * @brief 估计器健康判据实现（判据阈值与极性说明见 estimator_guard.h）
 */
#include "state_machine/estimator_guard.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace drone::state_machine {
namespace {

// MAV_SEVERITY_WARNING = 4；0~4 表示 WARNING 及以上。
constexpr uint8_t kSeverityWarning = 4;

/// 文本里是否出现估计器相关关键字（大小写不敏感）。
/// 只匹配 EKF/estimator：`Arming denied: ...` 这类解锁拒绝属于另一条链路，
/// 交给 STATUSTEXT 日志与起飞前门禁，不在飞行中触发估计器预警。
bool HasEstimatorKeyword(const std::string& text) {
    std::string lower;
    lower.reserve(text.size());
    for (char ch : text) {
        lower.push_back(static_cast<char>(
            std::tolower(static_cast<unsigned char>(ch))));
    }
    return lower.find("ekf") != std::string::npos ||
           lower.find("estimator") != std::string::npos;
}

}  // namespace

const char* EstimatorSeverityLabel(EstimatorSeverity severity) {
    switch (severity) {
        case EstimatorSeverity::kOk:
            return "正常";
        case EstimatorSeverity::kHeightWarning:
            return "L1可疑预警";
        case EstimatorSeverity::kFault:
            return "L2严重故障";
    }
    return "未知级别";
}

const char* EstimatorIssueLabel(EstimatorIssue issue) {
    switch (issue) {
        case EstimatorIssue::kNone:
            return "正常";
        case EstimatorIssue::kVerticalJump:
            return "EKF 高度单拍跳变";
        case EstimatorIssue::kHorizontalJump:
            return "EKF 水平位置单拍跳变";
        case EstimatorIssue::kEstimatorFlag:
            return "估计器状态位异常";
        case EstimatorIssue::kHeightMismatch:
            return "高度源与 EKF 高度不一致";
        case EstimatorIssue::kStatustext:
            return "PX4 估计器告警文本";
        case EstimatorIssue::kLocalPositionStale:
            return "局部位置遥测超时";
        case EstimatorIssue::kEstimatorSolutionLost:
            return "飞控核心解算不可用";
    }
    return "未知判据";
}

const char* HeightCompareSourceLabel(HeightCompareSource source) {
    switch (source) {
        case HeightCompareSource::kNone:
            return "无";
        case HeightCompareSource::kRadarVsEkf:
            return "雷达AGL vs EKF";
        case HeightCompareSource::kBaroVsEkf:
            return "真气压AGL vs EKF";
    }
    return "未知";
}

EstimatorGuard::EstimatorGuard(EstimatorGuardThresholds thresholds)
    : thresholds_(thresholds) {}

void EstimatorGuard::Reset() {
    const EstimatorGuardThresholds thresholds = thresholds_;
    *this = EstimatorGuard(thresholds);
}

void EstimatorGuard::RearmAfterRecovery(
    const common::FlightStateSnapshot& state) {
    const EstimatorGuardThresholds thresholds = thresholds_;
    *this = EstimatorGuard(thresholds);
    // 保留当前告警文本水位：旧 EKF 告警文本仍留在 Px4Link 缓冲里，
    // 解冻后的首拍不得因 watermark 归零而重复命中 L1 并刷告警。
    statustext_checked_ms_ = state.warn_statustext_time_ms;
    mismatch_since_ms_ = 0;
    RememberLocalPosition(state);
    if (thresholds_.required_estimator_flag_mask != 0 &&
        state.estimator_status_valid &&
        (state.estimator_flags & thresholds_.required_estimator_flag_mask) ==
            thresholds_.required_estimator_flag_mask) {
        seen_required_flags_healthy_ = true;
    }
}

bool EstimatorGuard::Hold(uint64_t now_ms, uint64_t hold_ms, uint64_t* since_ms) {
    if (*since_ms == 0) {
        *since_ms = now_ms;
        return hold_ms == 0;
    }
    if (now_ms < *since_ms) {  // 单调时钟回绕/重启：重新计时
        *since_ms = now_ms;
        return false;
    }
    return now_ms - *since_ms >= hold_ms;
}

void EstimatorGuard::RememberLocalPosition(
    const common::FlightStateSnapshot& state) {
    has_prev_local_ = state.local_position_valid;
    prev_local_stamp_ms_ = state.local_position_time_ms;
    prev_local_x_ = static_cast<double>(state.local_x_m);
    prev_local_y_ = static_cast<double>(state.local_y_m);
    prev_local_z_ = static_cast<double>(state.local_z_m);
    prev_local_vx_ = static_cast<double>(state.vx_mps);
    prev_local_vy_ = static_cast<double>(state.vy_mps);
    prev_local_vz_ = static_cast<double>(state.vz_mps);
}

EstimatorGuardResult EstimatorGuard::HitWarning(
    EstimatorIssue issue, uint64_t now_ms, double magnitude,
    HeightCompareSource compare_source) {
    if (result_.severity == EstimatorSeverity::kOk) {
        result_.degraded = true;
        result_.severity = EstimatorSeverity::kHeightWarning;
        result_.issue = issue;
        result_.height_compare_source = compare_source;
        result_.since_ms = now_ms;
        result_.magnitude = magnitude;
    }
    return result_;
}

EstimatorGuardResult EstimatorGuard::HitFault(EstimatorIssue issue,
                                              uint64_t now_ms,
                                              double magnitude) {
    if (result_.severity != EstimatorSeverity::kFault) {
        result_.degraded = true;
        result_.severity = EstimatorSeverity::kFault;
        result_.issue = issue;
        result_.height_compare_source = HeightCompareSource::kNone;
        result_.since_ms = now_ms;
        result_.magnitude = magnitude;
    }
    return result_;
}

EstimatorGuardResult EstimatorGuard::Update(
    const common::FlightStateSnapshot& state, uint64_t now_ms, bool armed,
    const common::RadarGateParams& radar_gate, bool allow_radar_compare) {
    // 已锁存 L2（最高级）：一律返回缓存结果，不因后续帧好转而自动恢复。
    if (result_.severity == EstimatorSeverity::kFault) {
        return result_;
    }

    // 未上锁或飞控已确认落地：只维护基线与 warn_statustext 水位，并记录核心可用位是否已就绪。
    // 地面上的 EKF 重置/着地冲击无害；触地后等待 PX4 自动上锁的窗口内 armed 仍为 true，
    // 若仍按空中判据评估，着地冲击触发的 ACCEL_ERROR/高度跳变会向已着地飞机抢切 HOLD。
    // 若之前已锁存 L1 则保持 L1。
    const bool on_ground = !armed || (state.landed_state_valid && state.landed);
    if (on_ground) {
        RememberLocalPosition(state);
        mismatch_since_ms_ = 0;
        statustext_checked_ms_ = state.warn_statustext_time_ms;
        if (thresholds_.required_estimator_flag_mask != 0 &&
            state.estimator_status_valid &&
            (state.estimator_flags & thresholds_.required_estimator_flag_mask) ==
                thresholds_.required_estimator_flag_mask) {
            seen_required_flags_healthy_ = true;
        }
        return result_;
    }

    // ---- L2 严重故障判据（即使当前处于 L1 预警也每拍继续评估，命中即升级为 kFault）----

    // 1) 局部位置新鲜度：断链/串口丢帧本身就是"不可用"，不再往下用陈旧值判断。
    if (!state.local_position_time_valid ||
        state.local_position_time_ms == 0 ||
        now_ms < state.local_position_time_ms ||
        now_ms - state.local_position_time_ms >
            thresholds_.local_position_stale_ms) {
        return HitFault(EstimatorIssue::kLocalPositionStale, now_ms,
                        static_cast<double>(state.local_position_time_ms));
    }

    // 2) 单拍跳变：只在收到更新的一帧时比较，且要扣掉上一健康帧速度带来的位移。
    //    速度补偿必须用上一帧速度并钳制在物理上限内：当前帧速度可能已被 EKF 崩坏污染，
    //    不能拿崩坏值反过来扩大允许位移；时间戳不前进（相等/倒退）时跳过比较并重建基线，
    //    避免无符号时间差下溢成天文数字令判据静默失效。
    if (has_prev_local_ &&
        state.local_position_time_ms > prev_local_stamp_ms_) {
        const double dt_s = static_cast<double>(
                                state.local_position_time_ms -
                                prev_local_stamp_ms_) /
                            1000.0;
        const double dz =
            std::fabs(static_cast<double>(state.local_z_m) - prev_local_z_);
        const double vz = std::min(std::fabs(prev_local_vz_),
                                   kEstimatorJumpMaxVerticalSpeedMps);
        const double allowed_z = vz * dt_s + thresholds_.z_jump_speed_margin_m;
        if (dz > thresholds_.z_jump_m && dz > allowed_z) {
            return HitFault(EstimatorIssue::kVerticalJump, now_ms, dz);
        }
        const double dx =
            static_cast<double>(state.local_x_m) - prev_local_x_;
        const double dy =
            static_cast<double>(state.local_y_m) - prev_local_y_;
        const double dxy = std::hypot(dx, dy);
        const double ground_speed =
            std::min(std::hypot(prev_local_vx_, prev_local_vy_),
                     kEstimatorJumpMaxHorizontalSpeedMps);
        const double allowed_xy =
            ground_speed * dt_s + thresholds_.xy_jump_speed_margin_m;
        if (dxy > thresholds_.xy_jump_m && dxy > allowed_xy) {
            return HitFault(EstimatorIssue::kHorizontalJump, now_ms, dxy);
        }
    }
    RememberLocalPosition(state);

    // 3) PX4 文本告警（消费独立缓冲 warn_statustext_*，绝不被 INFO/NOTICE 覆盖）。
    //    2026-12-14 信号分级：自由文本只作为 L1 可疑证据（只记录+告警，不抢控制）。
    //    真正硬故障由下面的 ESTIMATOR_STATUS 故障位/核心可用位、局部位置超时与
    //    单拍跳变等结构化输入判 L2；这里只记 L1 不提前 return，确保同一拍若
    //    命中结构化硬故障能当拍直接升级 L2（PBT 2026-12-23 修复）。
    if (state.warn_statustext_valid &&
        state.warn_statustext_time_ms > statustext_checked_ms_) {
        statustext_checked_ms_ = state.warn_statustext_time_ms;
        if (state.warn_statustext_severity <= kSeverityWarning &&
            HasEstimatorKeyword(state.warn_statustext_text)) {
            HitWarning(EstimatorIssue::kStatustext, now_ms,
                       static_cast<double>(state.warn_statustext_severity),
                       HeightCompareSource::kNone);
        }
    }

    // 4) ESTIMATOR_STATUS.flags：PX4 自述的估计器故障位（默认 0x800 = 仅 bit11
    //    ACCEL_ERROR；bit10 GPS_GLITCH 仅为单帧新息拒收，不作瞬时拉闸故障位）。
    if (thresholds_.bad_estimator_flag_mask != 0 &&
        state.estimator_status_valid &&
        (state.estimator_flags & thresholds_.bad_estimator_flag_mask) != 0) {
        return HitFault(EstimatorIssue::kEstimatorFlag, now_ms,
                        static_cast<double>(state.estimator_flags &
                                            thresholds_.bad_estimator_flag_mask));
    }

    // 4b) ESTIMATOR_STATUS.flags 核心解算可用位丢失（默认 0x13 = 姿态 | 水平速度 |
    //     绝对水平位置）：仅在已观测过健康基线后触发，防止未就绪或合成 0 标志误报。
    if (thresholds_.required_estimator_flag_mask != 0 &&
        state.estimator_status_valid) {
        const uint16_t missing_bits = static_cast<uint16_t>(
            thresholds_.required_estimator_flag_mask & ~state.estimator_flags);
        if (missing_bits == 0) {
            seen_required_flags_healthy_ = true;
        } else if (seen_required_flags_healthy_) {
            return HitFault(EstimatorIssue::kEstimatorSolutionLost, now_ms,
                            static_cast<double>(missing_bits));
        }
    }

    // ---- L1 高度不一致预警（已处于 L1 时保持原结果，等待 L2 升级或 Reset）----
    if (result_.severity == EstimatorSeverity::kHeightWarning) {
        return result_;
    }

    // 5) 高度不一致：低空雷达优先（radar_height_mismatch_m 默认 1.5m），
    //    高空/无雷达回退真气压 AGL（altitude_monotonic，height_mismatch_m 默认 2.5m）。
    //    EKF 侧优先用解锁同刻锁定的 takeoff_ref_local_z_m（EkfAboveTakeoffLockedM），
    //    与 baro_takeoff_ref_monotonic_m 同基准对齐，防止空中 HOME_POSITION 重设平移
    //    home_local_z_m 掩盖真实 EKF 高度漂移（2026-12-02 实飞日志 0006）。
    //    只回答"不一致、差多少、对比哪两路"，不猜测谁坏。
    const auto ekf_alt = common::EkfAboveTakeoffLockedM(state);
    bool mismatch = false;
    double divergence = 0.0;
    HeightCompareSource compare_source = HeightCompareSource::kNone;
    if (ekf_alt.has_value()) {
        if (allow_radar_compare && radar_gate.enabled) {
            if (const auto radar_agl = common::RadarAglM(state, now_ms, radar_gate);
                radar_agl.has_value()) {
                compare_source = HeightCompareSource::kRadarVsEkf;
                divergence = std::fabs(*radar_agl - *ekf_alt);
                mismatch = divergence > thresholds_.radar_height_mismatch_m;
            }
        }
        if (compare_source == HeightCompareSource::kNone &&
            thresholds_.height_mismatch_m > 0.0) {
            if (const auto baro_agl = common::BaroAboveTakeoffM(state);
                baro_agl.has_value()) {
                compare_source = HeightCompareSource::kBaroVsEkf;
                divergence = std::fabs(*baro_agl - *ekf_alt);
                mismatch = divergence > thresholds_.height_mismatch_m;
            }
        }
    }
    if (!mismatch) {
        mismatch_since_ms_ = 0;
    } else if (Hold(now_ms, thresholds_.height_mismatch_hold_ms,
                    &mismatch_since_ms_)) {
        return HitWarning(EstimatorIssue::kHeightMismatch, now_ms, divergence,
                          compare_source);
    }

    return result_;
}

}  // namespace drone::state_machine
