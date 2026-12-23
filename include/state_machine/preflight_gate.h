/**
 * @file preflight_gate.h
 * @brief 起飞前门禁纯逻辑模块（PreflightGate：传感器健康 / 振动 / 雷达报数）
 *
 * 属于 drone/state_machine 模块。职责：在地面待命阶段每拍评估三路起飞前门禁：
 *   1. 传感器健康：`SYS_STATUS` 关键位（陀螺/加速度计/磁罗盘/AHRS）持续掉线
 *      满 `sensor_health_hold` 后锁存阻断（65015 reason=23 + 65013 bit11）；
 *   2. 振动：`VIBRATION.vibration_z` 持续超告警/阻断阈值满 `vibration_hold` 后
 *      输出告警位（bit12）及可选阻断（65015 reason=24，默认只告警不阻断）；
 *   3. 雷达报数：`radar.preflight_required=true` 时，按 `common::RadarAlive`
 *      持续无有效报数满 `sensor_health_hold` 后锁存阻断（65015 reason=25 + bit13）。
 *
 * 设计边界：
 *   - 无线程、不访问 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 私有状态完全内聚，架次重置只需调用 `Reset()`；
 *   - 仅输出告警位掩码与分配预检结论，不直接切换 MissionState 或发送 PX4 命令。
 */
#pragma once

#include <cstdint>
#include <string>

#include "common/types.h"
#include "config/config.h"

namespace drone::state_machine {

/// 65013 告警位 bit11~bit13（2026-11-18 H/P5 项，起飞前门禁）：
/// - bit11：关键传感器健康位持续掉线（地面待命期间亮）；
/// - bit12：振动超过 `preflight_gate.vibration_warn_mps2`（默认只告警）；
/// - bit13：雷达不可用（仅 `radar.preflight_required=true` 地面待命期间置位）。
constexpr uint32_t kWarningPreflightSensorUnhealthy = 1U << 11U;
constexpr uint32_t kWarningVibrationHigh = 1U << 12U;
constexpr uint32_t kWarningRadarUnavailable = 1U << 13U;

/// 起飞前门禁关注的关键传感器位（MAV_SYS_STATUS_SENSOR_*，不含 GPS）：
/// bit0 陀螺 | bit1 加速度计 | bit2 磁罗盘 | bit21 AHRS。
constexpr uint32_t kPreflightCriticalSensorMask =
    (1U << 0U) | (1U << 1U) | (1U << 2U) | (1U << 21U);

/// 地面起飞前门禁守卫（传感器健康 / 振动 / 雷达可用性）。
class PreflightGate {
public:
    PreflightGate(config::PreflightGateConfig config,
                  config::RadarConfig radar_config);

    /// 每拍更新门禁防抖与锁存，返回 65013 告警位（bit11/bit12/bit13）。
    /// 非地面状态直接返回 0 且不修改内部锁存。
    uint32_t Update(const common::FlightStateSnapshot& flight, uint64_t now_ms,
                    bool on_ground);

    /// 65014 任务分配预检（只读已锁存门禁状态，不改变任何成员）。
    /// 通过返回 kNone，否则返回 kSensorUnhealthy / kVibrationHigh / kRadarUnavailable。
    common::MissionAssignmentReason CheckAssignment(
        const common::FlightStateSnapshot& flight) const;

    /// 是否因传感器持续掉线阻断地面站可调度状态（65013 availability=unavailable）。
    bool BlocksAvailability() const;

    /// 重置全部防抖计时器、锁存与日志去重标志（新架次/状态复位时调用）。
    void Reset();

    const config::PreflightGateConfig& Config() const { return config_; }
    bool SensorBlocked() const { return sensor_blocked_; }
    bool VibrationBlocked() const { return vibration_blocked_; }
    bool RadarBlocked() const { return radar_blocked_; }
    uint32_t SensorUnhealthyMask() const { return sensor_unhealthy_mask_; }
    double VibrationPeakMps2() const { return vibration_peak_mps2_; }

    /// 传感器掩码 → 中文可读文本（日志排障用）。
    static std::string SensorMaskText(uint32_t mask);

private:
    static uint64_t ElapsedMs(uint64_t now_ms, uint64_t since_ms);

    const config::PreflightGateConfig config_;
    const config::RadarConfig radar_;

    uint32_t sensor_unhealthy_mask_ = 0;
    uint64_t sensor_unhealthy_since_ms_ = 0;
    bool sensor_blocked_ = false;
    bool missing_mag_warned_ = false;
    bool sensor_status_missing_warned_ = false;
    uint64_t sensor_status_missing_since_ms_ = 0;

    uint64_t vibration_since_ms_ = 0;
    bool vibration_warned_ = false;
    bool vibration_blocked_ = false;
    double vibration_peak_mps2_ = 0.0;

    uint64_t radar_unavailable_since_ms_ = 0;
    bool radar_blocked_ = false;
};

}  // namespace drone::state_machine
