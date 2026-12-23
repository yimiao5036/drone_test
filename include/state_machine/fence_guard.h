/**
 * @file fence_guard.h
 * @brief 多边形围栏守护与目标出区保持纯逻辑模块（FenceGuard）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. 区域快照管理：启动装载 `zone.json` 缓存、65018 几何/高度带校验与落盘、
 *      无区时按 Home 生成默认方形区域、按周期触发 65022 区域回读；
 *   2. 局部 NED 多边形重建与线程安全只读快照（`LatestPolygon()` 供
 *      `FlightController` 控制线程做位置意图钳制）；
 *   3. 越界判定与防抖：水平带符号距离 + 深度容差/回界滞回、高度带迟滞
 *      （相对起飞点不判下限、AMSL 起飞阶段不判下限）、越界防抖与动作决策；
 *   4. 目标出区保持（S5/S6/S7）：目标越界冻结保持点或钳回区内、目标深入区内且
 *      自机回区持续满时长后解除，保持期间抑制 return/land；
 *   5. 65019 状态与 65013 围栏字段组装、65014 区域版本一致预检。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 不直接切换 MissionState 或下发控制意图，只输出结构化 `FenceGuardDecision`。
 */
#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "common/types.h"
#include "config/config.h"

namespace drone::state_machine {

/// 围栏守卫单拍评估输出。
struct FenceGuardDecision {
    /// 非空时表示本拍需要向 65022 区域回读 Topic 发布该区域快照。
    std::optional<common::FenceZone> zone_to_report;
    /// 本拍需要以"围栏原地保持"接管位置意图（action=kHold 且满防抖）。
    bool hold_active = false;
    /// 目标出区保持是否激活（仅在 S5/S6/S7 有效）。
    bool target_outside_hold_active = false;
    /// 是否触发越界中止（kReturn / kLand，或 S3/S4 起飞段统一分流中止）。
    bool should_abort = false;
    common::FenceAction abort_action = common::FenceAction::kReturn;
    common::FencePolygonNed abort_polygon;
    double distance_m = 0.0;
    uint32_t violation_ms = 0;
    /// 若自动生成默认区写盘失败，返回中文错误说明供状态机 RecordError。
    std::optional<std::string> cache_write_error;
};

/// 多边形围栏守护与目标出区保持模块。
class FenceGuard {
public:
    explicit FenceGuard(config::FenceConfig config);

    /// 启动时从 `fence.zone_cache_path` 装载上次缓存的区域（仅 enabled 时执行）。
    void LoadCachedZone();

    /// 处理 65018 围栏区域更新：几何校验、内容变化判定、落盘缓存与计时复位。
    /// 若写盘失败返回中文错误说明供上层 RecordError，否则返回 std::nullopt。
    std::optional<std::string> ApplyZone(const common::FenceZone& zone);

    /// 每拍更新围栏状态、目标出区保持与越界动作决策。
    /// @param state 当前任务状态
    /// @param flight 最新飞行状态快照（可空）
    /// @param fresh_target 新鲜且有效的目标估计（仅 HasFreshEstimate(now_ms) 时传入）
    /// @param now_ms 调用方单调时钟（毫秒）
    FenceGuardDecision Update(
        common::MissionState state,
        const std::optional<common::FlightStateSnapshot>& flight,
        const std::optional<common::TargetState>& fresh_target,
        uint64_t now_ms);

    /// 评估引导点是否越出围栏（仅 S5/S6/S7，抬 65013 bit7 告警）。
    /// @param guide_edge_hold 贴边保持标志（离开跟踪链或中止时会被清零）
    bool EvaluateGuideOutside(common::MissionState state,
                              bool mission_abort_latched,
                              bool guide_point_valid,
                              common::Vec2Ned guide_point,
                              bool* guide_edge_hold);

    /// 65014 分配区域一致性检查：未启用或 assignment.zone_id==0 时返回 true。
    bool MatchesAssignmentZone(uint32_t zone_id, uint32_t zone_version) const;

    /// 构造 65019 围栏状态快照（调用方负责周期门控与发布 Topic）。
    common::FenceStatus BuildStatus(
        uint64_t now_ms, uint32_t sequence, uint32_t valid_for_ms,
        const std::optional<common::FlightStateSnapshot>& flight) const;

    /// 填充 65013 MissionStatus 中的围栏字段（zone_id/zone_version/fence_state）。
    void FillMissionStatus(common::MissionStatus& status) const;

    /// 相对起飞点高度上限（m）：仅当已装载相对高度区且 alt_max_m>0 时有值，
    /// 供 S12 返航巡航高度封顶。
    std::optional<double> RelativeAltMaxM() const;

    /// 线程安全读取最新 NED 多边形（供 FlightController 控制线程钳制）。
    common::FencePolygonNed LatestPolygon() const;

    /// 标记本次架次已执行越界中止（避免重复触发）。
    void MarkAbortLatched() { abort_latched_ = true; }
    void ClearAbortLatched() { abort_latched_ = false; }
    bool AbortLatched() const { return abort_latched_; }

    /// 复位越界持续计时（S3 接受新任务前使用）。
    void ResetViolationTimer() { violation_since_ms_.reset(); }

    /// 复位目标出区保持态。
    void ResetTargetOutsideHold();

    /// 新架次复位：清越界中止锁存与高度带迟滞（保留已装载的区域快照与缓存）。
    void ResetSortie();

    const config::FenceConfig& Config() const { return config_; }
    const std::optional<common::FenceZone>& CurrentZone() const { return zone_; }
    common::FenceState State() const { return state_; }
    double DistanceM() const { return distance_m_; }
    uint32_t ViolationMs() const { return violation_ms_; }
    bool HoldActive() const { return hold_active_; }
    bool TargetOutsideHoldActive() const { return target_outside_hold_active_; }
    bool TargetOutsideHoldPointValid() const {
        return target_outside_hold_point_valid_;
    }
    common::Vec2Ned TargetOutsideHoldPoint() const {
        return target_outside_hold_point_;
    }
    float TargetOutsideHoldZM() const { return target_outside_hold_z_m_; }

    // ---- 纯静态判定工具 ----
    static bool ZoneContentChanged(const common::FenceZone& lhs,
                                   const common::FenceZone& rhs);
    static bool IsActionActiveState(common::MissionState state);
    static bool IsTargetOutsideHoldState(common::MissionState state);
    static std::optional<double> AltitudeForFence(
        uint8_t altitude_reference,
        const common::FlightStateSnapshot& flight);
    static double EffectiveAltMin(const common::FenceZone& zone,
                                  common::MissionState state);

private:
    static constexpr double kAltitudeHysteresisM = 1.5;
    static constexpr uint8_t kFrameLocalNed = 3;

    static uint64_t ElapsedMs(uint64_t now_ms, uint64_t since_ms);
    static bool ShouldLogThrottled(uint64_t count);

    std::optional<std::string> EnsureDefaultZone(
        const std::optional<common::FlightStateSnapshot>& flight,
        uint64_t now_ms);
    std::optional<common::FenceZone> TakePendingZoneReport(uint64_t now_ms);
    bool RebuildPolygon(
        const std::optional<common::FlightStateSnapshot>& flight);
    void UpdateTargetOutsideHold(
        common::MissionState state, uint64_t now_ms,
        const common::FencePolygonNed& polygon,
        const std::optional<common::FlightStateSnapshot>& flight,
        const std::optional<common::TargetState>& fresh_target);

    const config::FenceConfig config_;

    std::optional<common::FenceZone> zone_;
    mutable std::mutex polygon_mutex_;
    common::FencePolygonNed polygon_;
    bool dirty_ = true;

    std::optional<uint64_t> violation_since_ms_;
    bool abort_latched_ = false;
    bool hold_active_ = false;
    bool hold_logged_ = false;
    bool depth_violated_ = false;
    bool altitude_ok_ = true;
    common::FenceState state_ = common::FenceState::kNoZone;
    double distance_m_ = 0.0;
    uint32_t violation_ms_ = 0;
    uint64_t invalid_count_ = 0;

    bool target_outside_hold_active_ = false;
    bool target_outside_hold_point_valid_ = false;
    common::Vec2Ned target_outside_hold_point_{};
    float target_outside_hold_z_m_ = 0.f;
    uint64_t target_outside_release_since_ms_ = 0;

    bool guide_outside_fence_ = false;

    uint64_t report_last_ms_ = 0;
    bool report_pending_ = false;
};

}  // namespace drone::state_machine
