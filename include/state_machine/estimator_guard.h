/**
 * @file estimator_guard.h
 * @brief 估计器健康判据（降落与估计器保护 P1）
 *
 * 背景：2026-11-17 10:24 现场 EKF 全状态重置（delta_z≈9m）+ fs_bad_acc_vertical，
 * AUTO.LAND 过程中姿态设定值外扩到 45° 后翻滚。当时机载对估计器状态**零可见性**：
 * 没有 EKF 重置检测、没有传感器健康判据、也没有 PX4 文本告警（"Arming denied: ..."）
 * 的通道，因此"7 秒的止损窗口"里我们什么也做不了。
 *
 * 本模块只做**判据**：输入一帧 PX4 快照，输出"是否已判为降级"与首个命中的原因。
 * 不切模式、不发指令、不持有 Topic —— 处置（P3：切 POSCTL 悬停 + 告警）由状态机决定。
 * 单独成模块是为了可被单测覆盖：这些阈值和极性错了就是漏报或误报，必须能回归。
 *
 * 判据分三类（2026-11-19 修订 v2，见 docs/降落与估计器保护设计-2026-11-17.md §15.4）：
 * 1. **接口契约**：EKF 位置单拍跳变（我方的控制输入不连续）、局部位置遥测超时；
 * 2. **上层结论**：PX4 自述的估计器故障——STATUSTEXT 出现 EKF/estimator 关键字、
 *    `ESTIMATOR_STATUS.flags` 命中 bit9(GPS_GLITCH)/bit10(ACCEL_ERROR)；
 * 3. **接口自洽**：气压 AGL 与 EKF 相对高度**不一致**（只报差值，不判谁坏）。
 *
 * **明确不做（分层口径 R4）**：不判传感器健康位（PX4 解锁时已判）、不看振动（机架层）、
 * 不用新息检验比（估计器层内部指标，本次事故全程 ≤0.5 而两源差 20 m，无保护价值）。
 *
 * 关于 `ESTIMATOR_STATUS.flags`：PX4 v1.17 的 `mavlink/streams/ESTIMATOR_STATUS.hpp`
 * 直接透传 `solution_status_flags`；bit0~bit8 是"该路可用"（不能当故障位），
 * bit9=GPS_GLITCH、bit10=ACCEL_ERROR（`ekf_helper.cpp::updateSolutionStatusFlags()`）。
 * 掩码默认 `0x600`。
 */
#pragma once

#include <cstdint>

#include "common/types.h"

namespace drone::state_machine {

/// 判据原因（首个命中项，锁存后不再变化）。
enum class EstimatorIssue : uint8_t {
    kNone = 0,
    kVerticalJump,        ///< EKF local z 单拍跳变
    kHorizontalJump,      ///< EKF local xy 单拍跳变
    kEstimatorFlag,       ///< ESTIMATOR_STATUS.flags 命中配置的掩码
    kHeightMismatch,      ///< 气压 AGL 与 EKF 相对高度持续不一致（只报差值，不判谁坏）
    kStatustext,          ///< STATUSTEXT 出现 EKF/估计器关键字（WARN 及以上）
    kLocalPositionStale,  ///< LOCAL_POSITION_NED 长时间未更新
};

/// 判据中文文案（日志与事件用，禁止在别处另写一份）。
const char* EstimatorIssueLabel(EstimatorIssue issue);

/// `ESTIMATOR_STATUS.flags` 的故障位（PX4 v1.17 `ekf_helper.cpp::get_ekf_soln_status()`）。
/// bit0~bit9 是"该路可用/可用性"语义（attitude、vel、pos、pred_pos_horiz_abs…），
/// **不能**当故障位；故障位只有下面两个。
constexpr uint16_t kEstimatorFlagGpsGlitch = 1u << 10;    ///< 1024：GNSS pos/vel 新息 test_ratio > 1
constexpr uint16_t kEstimatorFlagAccelError = 1u << 11;   ///< 2048：bad_acc_vertical || bad_acc_clipping

/// 判据阈值。生产值来自 `config.json` 的 `estimator_guard` 节（2026-11-17 P3 起
/// 外置，`enabled=false` 是回滚开关），由 `MissionStateMachine` 构造期换算注入
/// （`config::EstimatorGuardConfig` → 本结构，唯一转换点）；这里的默认值与
/// 配置默认值同源，字段语义见 `include/config/配置管理.md`。
struct EstimatorGuardThresholds {
    /// 单拍 z 跳变门限。本次现场是约 9m；0.5m 对 EKF 重置足够灵敏。
    double z_jump_m = 0.5;
    /// |vz|·dt 之外的余量：高速下降/爬升本身就有单拍位移，不能当跳变。
    double z_jump_speed_margin_m = 0.1;
    double xy_jump_m = 1.0;
    double xy_jump_speed_margin_m = 0.3;
    /// 两路高度不一致门限（m）：|气压 AGL − EKF 相对高度| 超过本值并持续 hold 才判。
    /// 只回答"不一致"，**不判谁对**——谁对需要物理真相，机上没有（设计 §15.3 规则 2）。
    double height_mismatch_m = 2.0;
    uint64_t height_mismatch_hold_ms = 3000;
    /// LOCAL_POSITION_NED 新鲜度门限。
    uint64_t local_position_stale_ms = 500;
    /// `ESTIMATOR_STATUS.flags` 掩码：置位的位视为退化。
    /// 默认 `0xC00` = bit10 GPS_GLITCH + bit11 ACCEL_ERROR（位语义已由 PX4
    /// `ekf_helper.cpp::get_ekf_soln_status()` 确认；bit0~bit9 是"可用"语义，
    /// 误当故障位会在每次正常飞行都触发）。设为 0 可关闭该判据。
    uint16_t bad_estimator_flag_mask = kEstimatorFlagGpsGlitch |
                                       kEstimatorFlagAccelError;
};

/// 判据结果。
struct EstimatorGuardResult {
    bool degraded = false;
    EstimatorIssue issue = EstimatorIssue::kNone;
    uint64_t since_ms = 0;     ///< 首次命中时刻（单调时钟）
    double magnitude = 0.0;    ///< 触发时的关键数值（跳变量/比值/偏差），供日志与告警
};

class EstimatorGuard {
public:
    explicit EstimatorGuard(EstimatorGuardThresholds thresholds = {});

    /// 喂一帧快照。只有 `armed` 为真时判据才生效：
    /// 地面上的 EKF 重置无害，且上电阶段的对齐抖动会被误报成降级。
    /// 未上锁时只刷新基线（上一拍位置），不置位。
    ///
    /// 判据一旦置位即**锁存**，不自动恢复——避免抖动下反复切模式；
    /// 清理由"重置任务状态"或程序重启完成。
    EstimatorGuardResult Update(const common::FlightStateSnapshot& state,
                               uint64_t now_ms, bool armed);

    bool degraded() const { return result_.degraded; }
    const EstimatorGuardResult& result() const { return result_; }
    /// 当前生效阈值（只读）。启动日志与排查必须以这里为准，不能回读配置文件
    /// （配置可能缺省，本结构的默认值是唯一事实上限）。
    const EstimatorGuardThresholds& Thresholds() const { return thresholds_; }
    void Reset();

private:
    /// 记录一次命中并锁存；已锁存时直接返回缓存结果。
    EstimatorGuardResult Hit(EstimatorIssue issue, uint64_t now_ms, double magnitude);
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
    uint64_t mismatch_since_ms_ = 0;
    uint64_t statustext_checked_ms_ = 0;
};

}  // namespace drone::state_machine
