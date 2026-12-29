/**
 * @file estimator_guard.h
 * @brief 估计器健康判据（2026-12-14 信号分级：L0 观测 / L1 可疑仅告警 / L2 硬故障）
 *
 * 背景：2026-11-17 10:24 现场 GNSS 垂直解算持续拉偏 17~20 m，EKF 踢掉气压计后
 * 报 `fs_bad_acc_vertical` 并将高度重置（delta_z≈9 m），当时已交 `AUTO.LAND`
 * 放手导致翻滚。2026-11-25 重构方案（历史设计，见 `docs/archive/降落与估计器保护重构方案-2026-11-25.md`）：
 *
 * 本模块只做**判据**：输入一帧 PX4 快照与雷达门禁参数，输出严重度与判据原因。
 * 不切模式、不发指令、不持有 Topic —— 只有 L2 硬故障才由状态机处置（切
 * `AUTO.LOITER(4/3)` HOLD 悬停、置 65013 bit14、停发意图并冻结任务）。
 *
 * 信号分级（2026-12-14 收口；模糊信号不得触发不可逆的控制权切换）：
 * - **L0 观测**：正常日志与统计。`GPS_GLITCH`、裸气压与 EKF 差异超限的节流 WARN
 *   均由状态机记录，不进入本模块的 `degraded`/`kFault`，不抢控制。
 * - **L1 可疑预警（`kHeightWarning`，历史枚举名保留）——只记录 + 告警，不抢控制**：
 *   5. `kHeightMismatch`：低空雷达有效时优先比较 `|雷达 AGL − EKF 相对高度| > radar_height_mismatch_m`
 *      （默认 1.5 m），无雷达时回退真气压 `|真气压 AGL (altitude_monotonic) − EKF 相对高度| > height_mismatch_m`
 *      （默认 2.5 m），持续 `height_mismatch_hold_ms`（默认 3000 ms）锁存 L1；
 *   6. `kStatustext`：`warn_statustext_valid` 有新时间戳、severity ≤ WARNING 且文本含
 *      `ekf`/`estimator`（大小写不敏感）。自由文本可能只是主 EKF 切换/正常重置，
 *      结构化状态正常时只记 L1 可疑告警，不再单凭子串切 HOLD。
 *      **L1 期间后续每拍仍继续评估 L2 判据，命中则升级为 L2（不互锁）**。
 * - **L2 严重估计器故障（`kFault`，瞬时命中即锁存，不可降级）**：
 *   1. `kEstimatorFlag`：`estimator_status_valid` 且 `(estimator_flags & bad_estimator_flag_mask) != 0`
 *      （默认 `0x800` = 仅 bit11 `ACCEL_ERROR`，位语义经 PX4 v1.17
 *      `ekf_helper.cpp::get_ekf_soln_status()` 核实；bit10 `GPS_GLITCH` 仅为 EKF2 单帧拒收
 *      GNSS 新息，飞控已自主隔离，不再作 L2 瞬时拉闸故障位）；
 *   2. `kEstimatorSolutionLost`：在观测过核心可用位健康基线后，空中解锁态下
 *      `(estimator_flags & required_estimator_flag_mask) != required_estimator_flag_mask`
 *      （默认 `0x13` = bit0 `ATTITUDE` | bit1 `VELOCITY_HORIZ` | bit4 `POS_HORIZ_ABS`，
 *      代表 PX4 自己宣布核心解算失效）；
 *   3. `kLocalPositionStale`：`local_position_time_ms` 距今 > `local_position_stale_ms`（默认 1000 ms）；
 *   4. `kVerticalJump` / `kHorizontalJump`：单拍跳变（扣上一帧速度位移 + 余量）。
 *
 * **明确不做**：不判传感器健康位（归 PX4 解锁门禁与起飞前门禁）、不看振动、
 * 不用新息检验比、不猜测高度分歧时“谁坏”。
 */
#pragma once

#include <cstdint>

#include "common/types.h"

namespace drone::state_machine {

/// 估计器保护级别：允许 kOk → kHeightWarning(L1 仅告警) → kFault(L2 才处置) 升级，不可自动降级。
enum class EstimatorSeverity : uint8_t {
    kOk = 0,
    kHeightWarning = 1,  ///< L1：可疑预警（历史枚举名；只记录告警，不抢控制，允许被 L2 升级）
    kFault = 2,          ///< L2：确认的硬故障（锁存，唯一允许触发 HOLD 的级别）
};

/// 级别中文文案（日志与事件用）。
const char* EstimatorSeverityLabel(EstimatorSeverity severity);

/// 判据原因。L1 升级到 L2 时更新为触发 L2 的判据。
enum class EstimatorIssue : uint8_t {
    kNone = 0,
    kVerticalJump,        ///< EKF local z 单拍跳变（L2）
    kHorizontalJump,      ///< EKF local xy 单拍跳变（L2）
    kEstimatorFlag,       ///< ESTIMATOR_STATUS.flags 命中配置的掩码（L2）
    kHeightMismatch,      ///< 雷达/真气压 AGL 与 EKF 相对高度持续不一致（L1）
    kStatustext,          ///< warn_statustext 出现 EKF/估计器关键字（L1 可疑，仅告警）
    kLocalPositionStale,  ///< LOCAL_POSITION_NED 长时间未更新（L2）
    kEstimatorSolutionLost,  ///< PX4 核心解算可用位（姿态/水平速度/绝对位置）丢失（L2）
};

/// 判据中文文案（日志与事件用，禁止在别处另写一份）。
const char* EstimatorIssueLabel(EstimatorIssue issue);

/// L1 高度不一致判据实际使用的对比源（仅用于日志排障，不猜测谁坏）。
enum class HeightCompareSource : uint8_t {
    kNone = 0,
    kRadarVsEkf = 1,  ///< 低空雷达 AGL vs EKF 相对高度
    kBaroVsEkf = 2,   ///< 真气压 AGL (altitude_monotonic) vs EKF 相对高度
};

/// 高度对比源中文文案。
const char* HeightCompareSourceLabel(HeightCompareSource source);

/// `ESTIMATOR_STATUS.flags` 的核心可用位与故障位（PX4 v1.17 `ekf_helper.cpp::get_ekf_soln_status()`）。
/// - bit0~bit9 为"可用性"语义：核心位正常飞行时恒为 1，掉 0 代表飞控自己宣布解算失效；
/// - bit10 `GPS_GLITCH` 仅代表单帧 GNSS pos/vel 新息 test_ratio > 1（PX4 EKF2 已自主拒收），
///   不再作为 L2 瞬时拉闸故障位，仅作观测日志；
/// - bit11 `ACCEL_ERROR` 为真实加速度计故障/削波，保留为 L2 瞬时故障位。
constexpr uint16_t kEstimatorFlagAttitude = 1u << 0;         ///< 1：姿态解算可用
constexpr uint16_t kEstimatorFlagVelocityHoriz = 1u << 1;    ///< 2：水平速度解算可用
constexpr uint16_t kEstimatorFlagPosHorizAbs = 1u << 4;      ///< 16：绝对水平位置解算可用
constexpr uint16_t kEstimatorFlagRequiredCore =
    kEstimatorFlagAttitude | kEstimatorFlagVelocityHoriz |
    kEstimatorFlagPosHorizAbs;                               ///< 0x13：核心解算必选位
constexpr uint16_t kEstimatorFlagGpsGlitch = 1u << 10;       ///< 1024：GNSS pos/vel 单帧新息拒收（仅观测）
constexpr uint16_t kEstimatorFlagAccelError = 1u << 11;      ///< 2048：bad_acc_vertical || bad_acc_clipping
/// 单拍跳变速度补偿上限（m/s）：只在上一帧速度的物理合理范围内扣减正常位移。
/// 2026-12-14 审查修复：旧实现直接用“当前帧”速度做豁免，EKF 崩坏当帧若同时吐出
/// 假大速度（如 11-17 的 -17.9 m/s），会把允许位移撑大从而漏掉真实跳变；
/// 现改为使用上一帧速度并钳制到下列上限（垂直 6 m/s、水平 15 m/s 远高于本机
/// 正常起降/巡航速度，仅防崩坏帧污染）。
constexpr double kEstimatorJumpMaxVerticalSpeedMps = 6.0;
constexpr double kEstimatorJumpMaxHorizontalSpeedMps = 15.0;

/// 判据阈值。生产值来自 `config.json` 的 `estimator_guard` 节，由 `MissionStateMachine`
/// 构造期换算注入（`config::EstimatorGuardConfig` → 本结构，唯一转换点）；
/// 这里的默认值与配置默认值同源，字段语义见 `include/config/配置管理.md`。
struct EstimatorGuardThresholds {
    /// 单拍 z 跳变门限（m）。2026-12-10 放宽至 2.0 m：避免普通 GNSS（2m CEP）低空切入
    /// 雷达融合对齐高度时的良性修正被误判为 L2 故障；真崩溃（如 11-17）为 9 m 级。
    double z_jump_m = 2.0;
    /// |vz|·dt 之外的余量：高速下降/爬升本身就有单拍位移，不能当跳变。
    double z_jump_speed_margin_m = 0.1;
    double xy_jump_m = 2.0;
    double xy_jump_speed_margin_m = 0.3;
    /// 高空/远离 Home 回退真气压不一致门限（m）：|真气压 AGL − EKF 相对高度| 超过本值并持续 hold 判 L1。
    /// 2026-12-11（实飞日志 0025，飞控已切 EKF2_HGT_REF=0 气压主高）：默认 0.0（关闭该
    /// 交叉 L1 预警，改由状态机打节流 WARN 观测日志，避免高速前飞动压产生告警噪声）；
    /// 设为 >0 时恢复启用（只锁存 L1 可疑预警，仍不抢控制）。
    double height_mismatch_m = 0.0;
    /// Home 附近 / 降落段雷达优先高度不一致门限（m）：仅在起降区平坦范围启用。
    double radar_height_mismatch_m = 2.0;
    uint64_t height_mismatch_hold_ms = 3000;
    /// LOCAL_POSITION_NED 新鲜度门限（默认 1000 ms，抗串口偶发抖动，仍远小于 2000 ms telemetry_timeout）。
    uint64_t local_position_stale_ms = 1000;
    /// `ESTIMATOR_STATUS.flags` 故障掩码：置位的位视为 L2 故障。
    /// 默认 `0x800` = 仅 bit11 `ACCEL_ERROR`（2026-12-09 实飞复盘移除 bit10 `GPS_GLITCH`）。
    /// 设为 0 可关闭该判据。
    uint16_t bad_estimator_flag_mask = kEstimatorFlagAccelError;
    /// `ESTIMATOR_STATUS.flags` 核心可用性掩码：在观测过健康基线后，空中解锁态下
    /// 任一必选位掉 0 视为飞控自己宣布解算失效（L2 `kEstimatorSolutionLost`）。
    /// 默认 `0x13` = bit0 `ATTITUDE` | bit1 `VELOCITY_HORIZ` | bit4 `POS_HORIZ_ABS`。
    /// 设为 0 可关闭该判据。
    uint16_t required_estimator_flag_mask = kEstimatorFlagRequiredCore;
};

/// 判据结果。
struct EstimatorGuardResult {
    bool degraded = false;                                      ///< 等价于 severity != kOk
    EstimatorSeverity severity = EstimatorSeverity::kOk;        ///< kOk / L1 kHeightWarning / L2 kFault
    EstimatorIssue issue = EstimatorIssue::kNone;               ///< 当前级别的命中判据
    HeightCompareSource height_compare_source = HeightCompareSource::kNone;  ///< L1 高度对比源
    uint64_t since_ms = 0;                                      ///< 当前级别首次命中时刻（单调时钟）
    double magnitude = 0.0;                                     ///< 触发时的关键数值（跳变量/标志位/高度差）
};

class EstimatorGuard {
public:
    explicit EstimatorGuard(EstimatorGuardThresholds thresholds = {});

    /// 喂一帧快照。只有 `armed` 为真时判据才生效：
    /// 地面上的 EKF 重置无害，且上电阶段的对齐抖动会被误报成降级。
    /// 未上锁或飞控已确认落地（`landed_state_valid && landed`，覆盖触地后等待
    /// PX4 自动上锁的 armed=true 窗口）时只刷新基线（上一拍位置与 warn_statustext
    /// 水位），不置位——地面上的 EKF 重置/着地冲击无害，不该再抢切 HOLD。
    ///
    /// 两级可升级锁存：
    /// - 命中 L1（`kHeightWarning`）后不自动清除，但**后续每拍仍继续评估 L2 判据**，
    ///   命中 L2 时升级为 `kFault`；
    /// - 命中 L2（`kFault`）后彻底锁存，仅经 `Reset()`（65020 type=2 或重启）清除。
    ///
    /// @param radar_gate 低空雷达可用性门禁；enabled=true 且雷达有效时 L1 优先对比雷达 vs EKF。
    /// @param allow_radar_compare 是否允许本次比较使用雷达 AGL vs EKF（远离 Home 巡航/追击
    ///        经过非平坦地形时传 false，强制回退不受地形起伏影响的真气压对比）。
    EstimatorGuardResult Update(const common::FlightStateSnapshot& state,
                                uint64_t now_ms, bool armed,
                                const common::RadarGateParams& radar_gate = {},
                                bool allow_radar_compare = true);

    bool degraded() const { return result_.degraded; }
    EstimatorSeverity severity() const { return result_.severity; }
    const EstimatorGuardResult& result() const { return result_; }
    /// 当前生效阈值（只读）。启动日志与排查必须以这里为准，不能回读配置文件。
    const EstimatorGuardThresholds& Thresholds() const { return thresholds_; }
    void Reset();
    /// 自愈返航解冻后的重新武装：清除 L1/L2 锁存并把位置基线与 warn_statustext 水位
    /// 对齐到当前快照，但**不把水位归零**——旧 PX4 告警文本会一直留在 Px4Link
    /// 独立缓冲里直到断连，若归零会在解冻后的下一拍重复命中 L1 并重复告警。
    /// Reset() 仅用于新架次。
    void RearmAfterRecovery(const common::FlightStateSnapshot& state);

private:
    /// 锁存 L1 可疑预警（仅在当前为 kOk 时生效）。状态机只记录告警，不抢控制。
    EstimatorGuardResult HitWarning(EstimatorIssue issue, uint64_t now_ms,
                                    double magnitude,
                                    HeightCompareSource compare_source);
    /// 锁存 L2 严重故障（可从 kOk 或 kHeightWarning 升级到 kFault）。
    EstimatorGuardResult HitFault(EstimatorIssue issue, uint64_t now_ms,
                                  double magnitude);
    /// 持续型判据的滞回：首次满足记时刻，满足超过 hold 才返回 true。
    bool Hold(uint64_t now_ms, uint64_t hold_ms, uint64_t* since_ms);
    void RememberLocalPosition(const common::FlightStateSnapshot& state);

    EstimatorGuardThresholds thresholds_;
    EstimatorGuardResult result_;
    bool has_prev_local_ = false;
    uint64_t prev_local_stamp_ms_ = 0;
    double prev_local_x_ = 0.0;
    double prev_local_y_ = 0.0;
    double prev_local_z_ = 0.0;
    double prev_local_vx_ = 0.0;
    double prev_local_vy_ = 0.0;
    double prev_local_vz_ = 0.0;
    uint64_t mismatch_since_ms_ = 0;
    uint64_t statustext_checked_ms_ = 0;
    /// 是否已观测过核心可用位全部健康（避免未初始化/合成 0 标志误判解算丢失）。
    bool seen_required_flags_healthy_ = false;
};

}  // namespace drone::state_machine
