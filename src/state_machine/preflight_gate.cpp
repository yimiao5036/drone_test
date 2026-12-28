/**
 * @file preflight_gate.cpp
 * @brief 起飞前门禁实现（从 MissionStateMachine 拆出，保持既有判据与日志语义不变）
 */
#include "state_machine/preflight_gate.h"

#include <algorithm>
#include <utility>

#include <spdlog/spdlog.h>

namespace drone::state_machine {
namespace {

/// 刚连上飞控时心跳早于 SYS_STATUS 到达，等满 2s 仍缺失才告警。
constexpr uint64_t kSensorStatusMissingGraceMs = 2000U;

}  // namespace

PreflightGate::PreflightGate(config::PreflightGateConfig config,
                             config::RadarConfig radar_config)
    : config_(std::move(config)), radar_(std::move(radar_config)) {
    config_.Validate();
}

uint64_t PreflightGate::ElapsedMs(uint64_t now_ms, uint64_t since_ms) {
    return now_ms >= since_ms ? now_ms - since_ms : 0U;
}

std::string PreflightGate::SensorMaskText(uint32_t mask) {
    std::string text;
    const auto append = [&text](const char* name) {
        if (!text.empty()) {
            text += '|';
        }
        text += name;
    };
    if ((mask & (1U << 0U)) != 0U) append("陀螺");
    if ((mask & (1U << 1U)) != 0U) append("加速度计");
    if ((mask & (1U << 2U)) != 0U) append("磁罗盘");
    if ((mask & (1U << 21U)) != 0U) append("AHRS");
    return text.empty() ? "无" : text;
}

void PreflightGate::Reset() {
    sensor_unhealthy_mask_ = 0;
    sensor_unhealthy_since_ms_ = 0;
    sensor_blocked_ = false;
    missing_mag_warned_ = false;
    sensor_status_missing_warned_ = false;
    sensor_status_missing_since_ms_ = 0;
    vibration_since_ms_ = 0;
    vibration_warned_ = false;
    vibration_blocked_ = false;
    vibration_peak_mps2_ = 0.0;
    radar_unavailable_since_ms_ = 0;
    radar_blocked_ = false;
}

bool PreflightGate::BlocksAvailability() const {
    return config_.require_sensor_health && sensor_blocked_;
}

uint32_t PreflightGate::Update(const common::FlightStateSnapshot& flight,
                               uint64_t now_ms, bool on_ground) {
    if (!on_ground) {
        return 0;
    }
    uint32_t warnings = 0;

    // ---- 1. 传感器健康 ----
    uint32_t unhealthy = 0;
    if (config_.require_sensor_health) {
        if (!flight.sensors_status_valid) {
            // 收不到 SYS_STATUS：清掉锁存、满 2s 仍缺失则告警一次。
            sensor_unhealthy_mask_ = 0;
            sensor_unhealthy_since_ms_ = 0;
            sensor_blocked_ = false;
            if (sensor_status_missing_since_ms_ == 0) {
                sensor_status_missing_since_ms_ = now_ms;
            }
            if (!sensor_status_missing_warned_ &&
                ElapsedMs(now_ms, sensor_status_missing_since_ms_) >=
                    kSensorStatusMissingGraceMs) {
                sensor_status_missing_warned_ = true;
                SPDLOG_WARN(
                    "起飞前门禁: 连续 2s 未收到 SYS_STATUS，传感器健康门禁暂不生效"
                    "（ARM 时仍由 PX4 自己的预检兜底）");
            }
        } else {
            sensor_status_missing_since_ms_ = 0;
            sensor_status_missing_warned_ = false;
            const uint32_t critical_present =
                flight.sensors_present & kPreflightCriticalSensorMask;
            unhealthy = critical_present & ~flight.sensors_health;
            sensor_unhealthy_mask_ = unhealthy;
        }
    }
    if (unhealthy == 0U) {
        sensor_unhealthy_since_ms_ = 0;
        if (sensor_blocked_) {
            sensor_blocked_ = false;
            SPDLOG_INFO("起飞前门禁: 关键传感器健康位恢复，允许接受任务分配");
        }
        missing_mag_warned_ = false;
    } else {
        if (sensor_unhealthy_since_ms_ == 0) {
            sensor_unhealthy_since_ms_ = now_ms;
        }
        if (!sensor_blocked_ &&
            ElapsedMs(now_ms, sensor_unhealthy_since_ms_) >=
                static_cast<uint64_t>(config_.sensor_health_hold.count())) {
            sensor_blocked_ = true;
            SPDLOG_ERROR(
                "起飞前门禁: 关键传感器健康位持续掉线（掩码=0x{:x}，position={}）"
                "→ 拒绝新的任务分配（65015 reason=23 kSensorUnhealthy）。"
                "常见原因：罗盘未接线/驱动不报数/磁故障；未校准不在本判据内",
                unhealthy, SensorMaskText(unhealthy));
        }
        if (sensor_blocked_) {
            warnings |= kWarningPreflightSensorUnhealthy;
        }
    }
    if (flight.sensors_status_valid &&
        (flight.sensors_present & (1U << 2U)) == 0U) {
        if (!missing_mag_warned_) {
            missing_mag_warned_ = true;
            SPDLOG_WARN(
                "起飞前门禁: SYS_STATUS 未声明磁罗盘（SYS_HAS_MAG=0？）——"
                "PX4 不会做磁力计预检，估计器无航向观测；如非有意配置请检查罗盘");
        }
    }

    // ---- 2. 振动（默认只告警） ----
    if (flight.vibration_valid) {
        const double vibration_z = static_cast<double>(flight.vibration_z);
        vibration_peak_mps2_ = std::max(vibration_peak_mps2_, vibration_z);
        const bool above_warn = config_.vibration_warn_mps2 > 0.0 &&
                                vibration_z >= config_.vibration_warn_mps2;
        const bool above_block = config_.vibration_block_mps2 > 0.0 &&
                                 vibration_z >= config_.vibration_block_mps2;
        if (!above_warn && !above_block) {
            vibration_since_ms_ = 0;
            vibration_peak_mps2_ = 0.0;
            if (vibration_blocked_ || vibration_warned_) {
                vibration_blocked_ = false;
                vibration_warned_ = false;
                SPDLOG_INFO("起飞前门禁: 振动回落到告警阈值以下");
            }
        } else {
            if (vibration_since_ms_ == 0) {
                vibration_since_ms_ = now_ms;
            }
            const bool held =
                ElapsedMs(now_ms, vibration_since_ms_) >=
                static_cast<uint64_t>(config_.vibration_hold.count());
            if (held && above_warn) {
                warnings |= kWarningVibrationHigh;
            }
            if (held && !vibration_warned_) {
                vibration_warned_ = true;
                SPDLOG_WARN(
                    "起飞前门禁: 振动 {:.2f} m/s² 超过告警阈值 {:.2f}（加速度计高频指标，"
                    "非磁力计）——建议检查桨平衡/电机轴承/减振，本项默认只告警不阻断",
                    vibration_z, config_.vibration_warn_mps2);
            }
            if (held && above_block && !vibration_blocked_) {
                vibration_blocked_ = true;
                SPDLOG_ERROR(
                    "起飞前门禁: 振动 {:.2f} m/s² 超过阻断阈值 {:.2f}→ 拒绝新的任务分配"
                    "（65015 reason=24 kVibrationHigh）。把 "
                    "preflight_gate.vibration_block_mps2 设为 0 可回到只告警",
                    vibration_z, config_.vibration_block_mps2);
            }
        }
    }

    // ---- 3. 雷达可用性（只在 radar.preflight_required 时硬判） ----
    if (radar_.preflight_required) {
        const bool radar_ok = common::RadarAlive(
            flight, now_ms, static_cast<uint64_t>(radar_.stale.count()));
        if (radar_ok) {
            radar_unavailable_since_ms_ = 0;
            if (radar_blocked_) {
                radar_blocked_ = false;
                SPDLOG_INFO("起飞前门禁: 雷达恢复报数，允许接受任务分配");
            }
        } else {
            if (radar_unavailable_since_ms_ == 0) {
                radar_unavailable_since_ms_ = now_ms;
            }
            if (!radar_blocked_ &&
                ElapsedMs(now_ms, radar_unavailable_since_ms_) >=
                    static_cast<uint64_t>(config_.sensor_health_hold.count())) {
                radar_blocked_ = true;
                SPDLOG_ERROR(
                    "起飞前门禁: 雷达持续不报数（≥{}ms，判据=收到过 DISTANCE_SENSOR "
                    "且时效≤{}ms，不判量程）→ 拒绝新的任务分配"
                    "（65015 reason=25 kRadarUnavailable）。检查：接线/供电、"
                    "PX4 驱动是否起来（`dmesg`/`distance_sensor` 实例）、"
                    "`SYS_HAS_NUM_DIST`；radar.preflight_required=false 可关掉该门禁",
                    config_.sensor_health_hold.count(), radar_.stale.count());
            }
            if (radar_blocked_) {
                warnings |= kWarningRadarUnavailable;
            }
        }
    }

    return warnings;
}

common::MissionAssignmentReason PreflightGate::CheckAssignment(
    const common::FlightStateSnapshot& flight) const {
    if (config_.require_sensor_health) {
        if (!flight.sensors_status_valid) {
            SPDLOG_WARN(
                "任务指令（分配预检）: 未收到 SYS_STATUS，本次跳过传感器健康门禁"
                "（PX4 仍会在 ARM 时做自己的预检）");
        } else if (sensor_blocked_) {
            SPDLOG_WARN(
                "任务指令（分配预检）: 关键传感器健康位持续掉线（掩码=0x{:x} 已持续≥{}ms），"
                "拒绝分配（kSensorUnhealthy）",
                sensor_unhealthy_mask_, config_.sensor_health_hold.count());
            return common::MissionAssignmentReason::kSensorUnhealthy;
        }
    }
    if (config_.vibration_block_mps2 > 0.0 && vibration_blocked_) {
        SPDLOG_WARN(
            "任务指令（分配预检）: 振动 {:.2f} m/s² 超过阻断阈值 {:.2f}（已持续≥{}ms），"
            "拒绝分配（kVibrationHigh）",
            vibration_peak_mps2_, config_.vibration_block_mps2,
            config_.vibration_hold.count());
        return common::MissionAssignmentReason::kVibrationHigh;
    }
    if (radar_.preflight_required && radar_blocked_) {
        SPDLOG_WARN(
            "任务指令（分配预检）: 雷达持续不报数（已≥{}ms），"
            "拒绝分配（kRadarUnavailable）",
            config_.sensor_health_hold.count());
        return common::MissionAssignmentReason::kRadarUnavailable;
    }
    return common::MissionAssignmentReason::kNone;
}

}  // namespace drone::state_machine
