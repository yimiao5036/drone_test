/**
 * @file return_home_guidance.h
 * @brief S12 返航制导与起飞原点锚定独立模块（ReturnHomeGuidance）
 *
 * 属于 drone/state_machine 模块。职责：
 *   1. 起飞原点记录与 WGS84 重投影锚定：常规飞行优先使用 S3 记录的局部 NED 原点（零漂移），
 *      当 EKF 锚点（GPS_GLOBAL_ORIGIN）切换或触发估计器自愈返航时，将物理起飞点 WGS84
 *      按最新锚点重投影为局部 NED；无起飞原点时兜底使用 Home 经纬度换算；
 *   2. 返航高度与巡航高度锁（P2-2）：低于安全返航高度（受围栏高度上限约束）先原地爬升，
 *      到达后锁存水平巡航高度，避免“每拍目标=当前高度”导致的高度棘轮上漂；
 *   3. 返航速度剖面与水平前馈（P1-05 + 0021 过冲修复）：接入 `control::ComputeReturnSpeed`，
 *      按沿指向 Home 方向的有符号投影速率推进加减速斜坡；仅在到达半径外叠加水平速度前馈，
 *      进入 `arrival_radius_m` 后撤除水平前馈由位置环无超调刹停；
 *   4. 返航航向二阶平滑（角速度 + 角加速度限幅，距离 <1m 保持原航向）；
 *   5. 精准到点判定：返航终点是固定物理 Home 点（起飞锁定原点 WGS84/局部 NED），
 *      与追踪的"接近目标"不同，必须真正收敛到 Home 点（水平偏差 ≤ `arrival_radius_m`、
 *      水平地速 ≤ `arrival_speed_mps`、高度误差 ≤ `arrival_vertical_m` 连续保持
 *      `arrival_hold`）才交 S13 垂直降落；停滞只告警不中止诊断；
 *   6. 提前落地/PX4 离开 Offboard 检出，输出 `kEnterLanding` 交由 S13 接管。
 *
 * 设计边界：
 *   - 无线程、不持有 Topic、不读取系统时钟（所有时间戳由调用方显式传入）；
 *   - 不直接切换 MissionState 或发布 Topic，只输出结构化 `ReturnHomeStepDecision`。
 */
#pragma once

#include <cstdint>
#include <limits>
#include <optional>

#include "common/types.h"
#include "config/config.h"
#include "control/return_speed_law.h"
#include "perception/geodetic_converter.h"

namespace drone::state_machine {

/// S12 单拍待发布的位置返航意图参数。
struct ReturnHomeIntentCommand {
    float x = 0.f;
    float y = 0.f;
    float z = 0.f;
    bool heading_valid = false;
    float heading_deg = 0.f;
    float max_speed_mps = 0.f;
    float ff_vn_mps = 0.f;
    float ff_ve_mps = 0.f;
};

/// S12 单拍输入快照。
struct ReturnHomeStepInput {
    const common::FlightStateSnapshot* flight = nullptr;
    /// 围栏高度带相对上限（无围栏或未配置高度带时为 nullopt）。
    std::optional<double> fence_rel_alt_max_m;
    uint64_t now_ms = 0;
};

/// S12 单拍推进结果。
enum class ReturnHomeOutcome : uint8_t {
    kContinue = 0,       ///< 本拍无意图发布、继续停留在 S12
    kPublishIntent,      ///< 本拍发布返航位置意图、继续停留在 S12
    kEnterLanding,       ///< 切入 S13（可选先发布最后一拍意图）
};

/// S12 单拍决策结构。
struct ReturnHomeStepDecision {
    ReturnHomeOutcome outcome = ReturnHomeOutcome::kContinue;
    bool has_intent = false;
    ReturnHomeIntentCommand intent;
    /// true 表示 S12 中 PX4 已离开 Offboard（停止争控，S13 仅监控降落）。
    bool px4_takeover = false;
    const char* transition_reason = "";
};

/// S12 返航制导独立模块（无线程、无锁、显式时间戳）。
class ReturnHomeGuidance {
public:
    explicit ReturnHomeGuidance(config::ReturnHomeConfig config,
                                uint64_t default_period_ms = 50);

    /// 记录本次任务的起飞原点（S3 接受分配时）：保存局部 NED、EKF 锚点与物理起飞点 WGS84。
    void RememberTakeoffOrigin(const common::FlightStateSnapshot& flight);

    /// 启用起飞点 WGS84 重投影（估计器自愈返航时调用）。
    void EnableWgs84Reproject();

    /// 进入 S12 返航阶段：重置阶段状态并输出返航启动日志。
    void EnterReturn(std::optional<double> fence_rel_alt_max_m);

    /// 仅重置 S12 返航阶段内部状态（保留起飞原点与 WGS84 锚定）。
    void ResetReturnPhase();

    /// 重置停滞诊断计时（65020 已在返航按“继续返航”处理时调用）。
    void ResetStallWatch();

    /// 新架次全量复位（清空起飞原点、WGS84 锚定、返航阶段与速度/航向状态）。
    void Reset();

    /// S12 单拍推进。
    ReturnHomeStepDecision Step(const ReturnHomeStepInput& input);

    /// 解析当前拍返航水平目标（局部 NED）：重投影 WGS84 优先 → 起飞局部原点 → Home 经纬度兜底。
    std::optional<common::Vec2Ned> ResolveHorizontalTarget(
        const common::FlightStateSnapshot* flight) const;

    /// 将 PX4 Home 经纬度换算为局部 NED（Home/锚点/局部位置任一无效返回 nullopt）。
    static std::optional<perception::LocalNedCoordinate> HomeLocalNed(
        const common::FlightStateSnapshot* flight);

    /// 计算受围栏高度上限约束后的目标返航高度（m，相对起飞点）。
    double ReturnAltitudeM(std::optional<double> fence_rel_alt_max_m) const;

    /// 诊断只读接口。
    bool OriginValid() const { return origin_valid_; }
    const std::optional<perception::GeodeticCoordinate>& OriginWgs84() const {
        return origin_wgs84_;
    }
    bool Wgs84ReprojectEnabled() const { return use_wgs84_reproject_; }
    bool InClimbPhase() const { return climb_phase_; }
    std::optional<double> LockedCruiseZ() const { return cruise_z_; }
    control::ReturnSpeedPhase SpeedPhase() const { return speed_phase_; }
    uint64_t StallWarnCount() const { return stall_warn_count_; }

private:
    control::ReturnSpeedLawConfig ReturnSpeedConfig() const;
    float UpdateReturnSpeed(float remaining_m, float closing_speed_mps,
                            uint64_t now_ms);
    float ReturnHeadingToward(float from_x, float from_y, float to_x,
                              float to_y, uint64_t now_ms);

    static constexpr double kReturnStallProgressM = 0.3;
    static constexpr double kReturnAltitudeMarginM = 0.5;

    const config::ReturnHomeConfig config_;
    const uint64_t default_period_ms_;

    // 起飞原点与 WGS84 锚定
    bool origin_valid_ = false;
    float origin_x_ = 0.f;
    float origin_y_ = 0.f;
    float origin_z_ = 0.f;
    std::optional<perception::GeodeticCoordinate> origin_wgs84_;
    bool origin_ref_valid_ = false;
    int32_t origin_ref_lat_1e7_ = 0;
    int32_t origin_ref_lon_1e7_ = 0;
    bool use_wgs84_reproject_ = false;

    // S12 返航阶段状态
    bool climb_phase_ = true;
    std::optional<double> cruise_z_;
    bool home_wait_logged_ = false;
    double best_distance_m_ = std::numeric_limits<double>::max();
    uint64_t progress_ms_ = 0;
    uint64_t stall_warned_ms_ = 0;
    uint64_t stall_warn_count_ = 0;
    uint64_t diag_last_ms_ = 0;
    bool altitude_clamped_ = false;
    uint64_t arrival_stable_since_ms_ = 0;

    // 速度剖面与航向平滑状态
    control::ReturnSpeedState speed_state_;
    uint64_t speed_last_ms_ = 0;
    control::ReturnSpeedPhase speed_phase_ = control::ReturnSpeedPhase::kIdle;
    double heading_cmd_deg_ = 0.0;
    double heading_rate_dps_ = 0.0;
    uint64_t heading_last_ms_ = 0;
};

}  // namespace drone::state_machine
