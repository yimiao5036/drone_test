// 估计器健康判据单测（降落与估计器保护 P1/P6'，2026-11-17 首版、2026-11-19 修订 v2）。
//
// 现场依据：2026-11-17 10:24 现场，GNSS 垂直解算先坏（T+80 起与气压计分歧扩到 20 m，
// 而 epv/test_ratio/pos_vert_accuracy 全都报"好"）→ T+105.19 `fs_bad_acc_vertical` →
// T+106.93 高度被重置到 GNSS 观测（+9.211 m）→ AUTO.LAND 收推力 → 翻滚。
//
// 这组用例锁住四件事：
// 1. 9 m 级 z 跳变必须**一帧**命中（那 1.7 s 里唯一来得及的信号）；
// 2. 正常下降/悬停不能误报（误报会打断任务、切错模式）；
// 3. **判据收窄**（2026-11-19 v2）：传感器健康位/新息检验比不再参与判据，
//    高度不一致只报差值、不判谁坏；
// 4. 锁存、未上锁不判（地面 EKF 重置无害）。
#include "state_machine/estimator_guard.h"

#include <gtest/gtest.h>

#include <string>

namespace drone::state_machine {
namespace {

using drone::common::FlightStateSnapshot;

/// 构造一帧"一切正常"的空中快照：10m 高、悬停、位置遥测新鲜、两路高度一致。
FlightStateSnapshot NormalState(uint64_t stamp_ms) {
    FlightStateSnapshot state;
    state.connected = true;
    state.armed = true;
    state.local_position_valid = true;
    state.local_position_time_valid = true;
    state.local_position_time_ms = stamp_ms;
    state.local_x_m = 0.f;
    state.local_y_m = 0.f;
    state.local_z_m = -10.f;  // NED 向下为正 → 离地 10m
    state.vx_mps = 0.f;
    state.vy_mps = 0.f;
    state.vz_mps = 0.f;
    state.home_local_z_valid = true;
    state.home_local_z_m = 0.f;  // 相对高度 = base - local_z = 10m
    state.baro_altitude_valid = true;
    state.baro_monotonic_m = 500.f;
    state.baro_takeoff_ref_valid = true;
    state.baro_takeoff_ref_monotonic_m = 490.f;  // 气压 AGL = 10m，与 EKF 一致
    state.sensors_status_valid = true;
    state.sensors_present = 0x200007u;  // GYRO|ACCEL|MAG|AHRS
    state.sensors_health = state.sensors_present;
    return state;
}

TEST(EstimatorGuardTest, 未上锁时地面EKF重置不判降级) {
    EstimatorGuard guard;
    auto first = NormalState(1000);
    ASSERT_FALSE(guard.Update(first, 1000, false).degraded);
    auto jumped = NormalState(1040);
    jumped.local_z_m = -1.f;  // 9m 跳变
    // 未上锁：地面上的重置无害，只刷新基线。
    EXPECT_FALSE(guard.Update(jumped, 1040, false).degraded);
    EXPECT_EQ(guard.result().issue, EstimatorIssue::kNone);
}

TEST(EstimatorGuardTest, EKF高度单拍跳变一帧命中) {
    EstimatorGuard guard;
    ASSERT_FALSE(guard.Update(NormalState(1000), 1000, true).degraded);
    auto jumped = NormalState(1040);
    jumped.local_z_m = 1.f;  // 现场是 z 从 -8.32 跳到 +0.74（+9.211m）
    const auto result = guard.Update(jumped, 1040, true);
    ASSERT_TRUE(result.degraded);
    EXPECT_EQ(result.issue, EstimatorIssue::kVerticalJump);
    EXPECT_EQ(result.since_ms, 1040u);
    EXPECT_NEAR(result.magnitude, 11.0, 0.01);
}

TEST(EstimatorGuardTest, 正常下降不因单拍位移误报) {
    EstimatorGuard guard;
    double z = -10.0;
    uint64_t stamp = 1000;
    // 0.8 m/s 慢降（P2 的下降速度），每 40ms 一帧：单拍位移 0.032m。
    for (int i = 0; i < 100; ++i) {
        auto state = NormalState(stamp);
        state.local_z_m = static_cast<float>(z);
        state.vz_mps = 0.8f;  // 向下为正
        state.baro_monotonic_m = 490.f + static_cast<float>(-z);
        ASSERT_FALSE(guard.Update(state, stamp, true).degraded) << "第 " << i << " 帧误报";
        z += 0.8 * 0.04;
        stamp += 40;
    }
}

TEST(EstimatorGuardTest, 水平位置跳变命中但被真实高速位移排除) {
    EstimatorGuard guard;
    ASSERT_FALSE(guard.Update(NormalState(1000), 1000, true).degraded);
    auto jumped = NormalState(1040);
    jumped.local_x_m = 5.f;  // 5m/40ms = 125m/s，不是机动
    jumped.vx_mps = 0.f;
    const auto result = guard.Update(jumped, 1040, true);
    ASSERT_TRUE(result.degraded);
    EXPECT_EQ(result.issue, EstimatorIssue::kHorizontalJump);

    // 反向：真的 10m/s 水平机动（40ms 内 0.4m）不该判跳变。
    EstimatorGuard fast;
    auto first = NormalState(2000);
    first.vx_mps = 10.f;
    ASSERT_FALSE(fast.Update(first, 2000, true).degraded);
    auto second = NormalState(2040);
    second.vx_mps = 10.f;
    second.local_x_m = 0.4f;
    EXPECT_FALSE(fast.Update(second, 2040, true).degraded);
}

TEST(EstimatorGuardTest, 局部位置遥测超时默认1000ms判L2故障) {
    EstimatorGuard guard;
    auto state = NormalState(1000);
    // 默认超时 1000ms：600ms 和 1000ms 都不应触发（抗串口偶发抖动）。
    EXPECT_FALSE(guard.Update(state, 1600, true).degraded);
    EXPECT_FALSE(guard.Update(state, 2000, true).degraded);
    // 1001ms 超过默认 1000ms 门限，一拍命中 L2 kFault。
    const auto result = guard.Update(state, 2001, true);
    ASSERT_TRUE(result.degraded);
    EXPECT_EQ(result.severity, EstimatorSeverity::kFault);
    EXPECT_EQ(result.issue, EstimatorIssue::kLocalPositionStale);
}

TEST(EstimatorGuardTest, 默认裸气压不一致不触发L1但起降区雷达与L2照常保护) {
    common::RadarGateParams gate;
    gate.enabled = true;
    gate.min_signal_quality = 30;
    gate.stale_ms = 200;

    // 1) 默认 height_mismatch_m=0.0：高速前飞裸气压虚高 4.4m（实飞 0025 复现）持续 5s 不触发 L1。
    {
        EstimatorGuard guard;
        uint64_t stamp = 1000;
        for (int i = 0; i < 50; ++i) {
            auto state = NormalState(stamp);
            state.local_z_m = -6.9f;           // EKF 6.9m
            state.baro_monotonic_m = 501.3f;   // 裸气压 AGL = 11.3m（差 4.4m）
            EXPECT_FALSE(guard.Update(state, stamp, true, gate,
                                      /*allow_radar_compare=*/false).degraded);
            stamp += 100;
        }
    }

    // 2) 起降区低空雷达不一致（>2.0m 持续 3s）仍正常触发 L1 kHeightWarning。
    {
        EstimatorGuard guard;
        uint64_t stamp = 1000;
        EstimatorGuardResult hit;
        for (int i = 0; i < 40; ++i) {
            auto state = NormalState(stamp);
            state.local_z_m = -4.0f;
            state.distance_valid = true;
            state.distance_time_valid = true;
            state.distance_time_ms = stamp;
            state.distance_m = 1.5f;  // 差 2.5m > 2.0m
            state.distance_min_m = 0.2f;
            state.distance_max_m = 8.0f;
            state.distance_orientation = common::kDistanceOrientationDownward;
            hit = guard.Update(state, stamp, true, gate, /*allow_radar_compare=*/true);
            if (hit.degraded) {
                break;
            }
            stamp += 100;
        }
        ASSERT_TRUE(hit.degraded);
        EXPECT_EQ(hit.severity, EstimatorSeverity::kHeightWarning);
        EXPECT_EQ(hit.height_compare_source, HeightCompareSource::kRadarVsEkf);
    }
}

TEST(EstimatorGuardTest, 无雷达时显式开启真气压3_0m持续三秒命中L1) {
    EstimatorGuardThresholds thresholds;
    thresholds.height_mismatch_m = 3.0;
    EstimatorGuard guard(thresholds);
    uint64_t stamp = 1000;
    // 先验证 2.8m（<= 默认 3.0m 门限）持续 4s 不会误报（兼容普通 GNSS 2m CEP 波动）。
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.baro_monotonic_m = 497.2f;  // 气压 AGL = 7.2m，与 EKF 10m 差 2.8m
        EXPECT_FALSE(guard.Update(state, stamp, true).degraded);
        stamp += 100;
    }

    // EKF 说 10m、真气压说 1m（差 9m > 3.0m）：持续 3000ms 命中 L1 kHeightWarning。
    const uint64_t diverge_start = stamp;
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.baro_monotonic_m = 491.f;  // 气压 AGL = 1m → 差 9m
        const auto result = guard.Update(state, stamp, true);
        if (result.degraded) {
            EXPECT_EQ(result.severity, EstimatorSeverity::kHeightWarning);
            EXPECT_EQ(result.issue, EstimatorIssue::kHeightMismatch);
            EXPECT_EQ(result.height_compare_source, HeightCompareSource::kBaroVsEkf);
            EXPECT_GE(stamp - diverge_start, 3000u)
                << "应持续 3000ms 才判，实际在第 " << i << " 帧就报了";
            return;
        }
        stamp += 100;
    }
    FAIL() << "两路高度差 9m 持续 3.9s 仍未判 L1 预警";
}

TEST(EstimatorGuardTest, 高度不一致只报差值不判谁坏) {
    EstimatorGuardThresholds thresholds;
    thresholds.height_mismatch_m = 3.0;
    EstimatorGuard guard(thresholds);
    uint64_t stamp = 1000;
    EstimatorGuardResult last;
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.baro_monotonic_m = 494.f;  // 气压 AGL = 4m，与 EKF 的 10m 差 6m
        last = guard.Update(state, stamp, true);
        if (last.degraded) {
            break;
        }
        stamp += 100;
    }
    ASSERT_TRUE(last.degraded);
    EXPECT_EQ(last.severity, EstimatorSeverity::kHeightWarning);
    EXPECT_EQ(last.issue, EstimatorIssue::kHeightMismatch);
    EXPECT_EQ(last.height_compare_source, HeightCompareSource::kBaroVsEkf);
    // 结果里只有"差多少"，没有"谁坏"：magnitude 是两个高度量的绝对差。
    EXPECT_NEAR(last.magnitude, 6.0, 0.01);
}

TEST(EstimatorGuardTest, 低空雷达有效时优先使用2_0m门限不可用时回退真气压3_0m) {
    common::RadarGateParams gate;
    gate.enabled = true;
    gate.min_signal_quality = 30;
    gate.stale_ms = 200;

    // 1) 雷达有效：EKF 4.0m、真气压 4.0m（一致），但雷达 1.5m（差 2.5m > 2.0m）→ 命中 L1（雷达 vs EKF）。
    {
        EstimatorGuard guard;
        uint64_t stamp = 1000;
        EstimatorGuardResult hit;
        for (int i = 0; i < 40; ++i) {
            auto state = NormalState(stamp);
            state.local_z_m = -4.0f;          // EKF 4.0m
            state.baro_monotonic_m = 494.0f;  // 真气压 4.0m（与 EKF 一致）
            state.distance_valid = true;
            state.distance_time_valid = true;
            state.distance_time_ms = stamp;
            state.distance_m = 1.5f;          // 雷达 1.5m，差 2.5m > 2.0m
            state.distance_min_m = 0.2f;
            state.distance_max_m = 8.0f;
            state.distance_orientation = common::kDistanceOrientationDownward;
            state.distance_signal_quality = 0;
            hit = guard.Update(state, stamp, true, gate, /*allow_radar_compare=*/true);
            if (hit.degraded) {
                break;
            }
            stamp += 100;
        }
        ASSERT_TRUE(hit.degraded);
        EXPECT_EQ(hit.severity, EstimatorSeverity::kHeightWarning);
        EXPECT_EQ(hit.issue, EstimatorIssue::kHeightMismatch);
        EXPECT_EQ(hit.height_compare_source, HeightCompareSource::kRadarVsEkf);
        EXPECT_NEAR(hit.magnitude, 2.5, 0.01);
    }

    // 2) 雷达超量程/过期（不可用）：显式启用真气压 3.0m 门限（差 2.8m 不触发，差 3.5m 触发 kBaroVsEkf）。
    {
        EstimatorGuardThresholds thresholds;
        thresholds.height_mismatch_m = 3.0;
        EstimatorGuard guard(thresholds);
        uint64_t stamp = 1000;
        for (int i = 0; i < 40; ++i) {
            auto state = NormalState(stamp);
            state.local_z_m = -10.0f;          // EKF 10.0m
            state.baro_monotonic_m = 497.2f;   // 真气压 7.2m（差 2.8m <= 3.0m）
            state.distance_valid = false;      // 高空超量程无测量
            state.distance_time_valid = true;
            state.distance_time_ms = stamp;
            EXPECT_FALSE(guard.Update(state, stamp, true, gate).degraded);
            stamp += 100;
        }
        EstimatorGuardResult hit;
        for (int i = 0; i < 40; ++i) {
            auto state = NormalState(stamp);
            state.local_z_m = -10.0f;          // EKF 10.0m
            state.baro_monotonic_m = 496.5f;   // 真气压 6.5m（差 3.5m > 3.0m）
            state.distance_valid = false;
            state.distance_time_valid = true;
            state.distance_time_ms = stamp;
            hit = guard.Update(state, stamp, true, gate);
            if (hit.degraded) {
                break;
            }
            stamp += 100;
        }
        ASSERT_TRUE(hit.degraded);
        EXPECT_EQ(hit.severity, EstimatorSeverity::kHeightWarning);
        EXPECT_EQ(hit.height_compare_source, HeightCompareSource::kBaroVsEkf);
        EXPECT_NEAR(hit.magnitude, 3.5, 0.01);
    }
}

TEST(EstimatorGuardTest, 远离Home巡航禁用雷达交叉比回退真气压且小跳变不误报) {
    common::RadarGateParams gate;
    gate.enabled = true;
    gate.min_signal_quality = 30;
    gate.stale_ms = 200;

    EstimatorGuard guard;
    uint64_t stamp = 1000;
    // 1) 飞掠 2.5m 非平坦坡地（radar=1.5m vs EKF=4.0m），真气压与 EKF 一致（4.0m）：
    //    allow_radar_compare=false（远离 Home 巡航）不得误触 L1。
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.local_z_m = -4.0f;
        state.baro_monotonic_m = 494.0f;
        state.distance_valid = true;
        state.distance_time_valid = true;
        state.distance_time_ms = stamp;
        state.distance_m = 1.5f;
        state.distance_min_m = 0.2f;
        state.distance_max_m = 8.0f;
        state.distance_orientation = common::kDistanceOrientationDownward;
        ASSERT_FALSE(guard.Update(state, stamp, true, gate,
                                  /*allow_radar_compare=*/false).degraded);
        stamp += 100;
    }
    // 2) 低空切入雷达条件融合产生 1.2m 良性高度对齐（<= 默认 2.0m 门限）不得误杀 L2。
    auto aligned = NormalState(stamp);
    aligned.local_z_m = -2.8f;  // 从 -4.0 修正到 -2.8（1.2m <= 2.0m）
    aligned.baro_monotonic_m = 492.8f;
    EXPECT_FALSE(guard.Update(aligned, stamp, true, gate,
                              /*allow_radar_compare=*/false).degraded);
}

TEST(EstimatorGuardTest, L1预警后可被跳变或Flags或WarnStatustext升级为L2故障) {
    auto trigger_l1 = [](EstimatorGuard& guard, uint64_t& stamp) {
        for (int i = 0; i < 40; ++i) {
            auto state = NormalState(stamp);
            state.baro_monotonic_m = 491.f;  // 气压 AGL 1m vs EKF 10m
            const auto r = guard.Update(state, stamp, true);
            if (r.degraded) {
                ASSERT_EQ(r.severity, EstimatorSeverity::kHeightWarning);
                ASSERT_EQ(r.issue, EstimatorIssue::kHeightMismatch);
                return;
            }
            stamp += 100;
        }
        FAIL() << "前置条件：未能触发 L1";
    };

    // 1) L1 → L2（EKF 单拍跳变升级）
    {
        EstimatorGuardThresholds thresholds;
        thresholds.height_mismatch_m = 3.0;
        EstimatorGuard guard(thresholds);
        uint64_t stamp = 1000;
        trigger_l1(guard, stamp);
        stamp += 40;
        auto jumped = NormalState(stamp);
        jumped.local_z_m = 1.f;  // 跳变 11m
        const auto upgraded = guard.Update(jumped, stamp, true);
        EXPECT_EQ(upgraded.severity, EstimatorSeverity::kFault);
        EXPECT_EQ(upgraded.issue, EstimatorIssue::kVerticalJump);
        EXPECT_NEAR(upgraded.magnitude, 11.0, 0.01);
    }

    // 2) L1 → L2（ESTIMATOR_STATUS.flags 升级）
    {
        EstimatorGuardThresholds thresholds;
        thresholds.height_mismatch_m = 3.0;
        EstimatorGuard guard(thresholds);
        uint64_t stamp = 1000;
        trigger_l1(guard, stamp);
        stamp += 100;
        auto flagged = NormalState(stamp);
        flagged.estimator_status_valid = true;
        flagged.estimator_flags = kEstimatorFlagAccelError;
        const auto upgraded = guard.Update(flagged, stamp, true);
        EXPECT_EQ(upgraded.severity, EstimatorSeverity::kFault);
        EXPECT_EQ(upgraded.issue, EstimatorIssue::kEstimatorFlag);
    }

    // 3) L1 期间出现自由文本告警：按信号分级仅为 L1 可疑证据，不得升级 L2，
    //    已有 L1 判据保持不变，且不会被普通 INFO statustext 干扰。
    {
        EstimatorGuardThresholds thresholds;
        thresholds.height_mismatch_m = 3.0;
        EstimatorGuard guard(thresholds);
        uint64_t stamp = 1000;
        trigger_l1(guard, stamp);
        stamp += 100;
        auto warn_state = NormalState(stamp);
        warn_state.statustext_valid = true;
        warn_state.statustext_severity = 6;  // INFO 留在普通缓冲
        warn_state.statustext_text = "EKF2 IMU0 is using GPS";
        warn_state.statustext_time_ms = stamp;
        warn_state.warn_statustext_valid = true;
        warn_state.warn_statustext_severity = 4;  // WARNING 保留在独立缓冲
        warn_state.warn_statustext_text = "[ekf2] primary EKF changed 0 -> 1";
        warn_state.warn_statustext_time_ms = stamp;
        const auto upgraded = guard.Update(warn_state, stamp, true);
        EXPECT_EQ(upgraded.severity, EstimatorSeverity::kHeightWarning);
        EXPECT_EQ(upgraded.issue, EstimatorIssue::kHeightMismatch);
    }
}

TEST(EstimatorGuardTest, 传感器健康位掉线不再判降级) {
    // 2026-11-19 v2 回归：传感器健康位归 PX4 解锁时判断，机载不再参与判据。
    // 现场 PX4 始终认为 MAG 健康（唯一启用的外置罗盘间歇超时也不掉健康位），
    // 这条判据当时一次都没亮过。
    EstimatorGuard guard;
    uint64_t stamp = 1000;
    for (int i = 0; i < 30; ++i) {
        auto state = NormalState(stamp);
        state.sensors_health = state.sensors_present & ~0x4u;  // MAG 不健康
        EXPECT_FALSE(guard.Update(state, stamp, true).degraded) << "第 " << i << " 帧";
        stamp += 100;
    }
}

TEST(EstimatorGuardTest, 新息检验比不再判降级) {
    // 2026-11-19 v2 回归：本次事故全程 test_ratio ≤ 0.5 而两源差 20 m，
    // 该判据无保护价值，降为遥测。
    EstimatorGuard guard;
    uint64_t stamp = 1000;
    for (int i = 0; i < 30; ++i) {
        auto state = NormalState(stamp);
        state.estimator_status_valid = true;
        state.estimator_pos_vert_ratio = 3.0f;
        state.estimator_pos_horiz_ratio = 3.0f;
        state.estimator_vel_ratio = 3.0f;
        EXPECT_FALSE(guard.Update(state, stamp, true).degraded) << "第 " << i << " 帧";
        stamp += 100;
    }
}

TEST(EstimatorGuardTest, PX4估计器告警文本仅判L1可疑且结构化硬故障仍可升级L2) {
    EstimatorGuard guard;
    auto info = NormalState(1000);
    info.statustext_valid = true;
    info.statustext_severity = 6;  // INFO 不进 warn_statustext_*
    info.statustext_text = "EKF2 IMU0 is using GPS";
    info.statustext_time_ms = 1000;
    EXPECT_FALSE(guard.Update(info, 1000, true).degraded);

    // 现场原文：severity=WARNING，含 "primary EKF changed ... (filter fault)"。
    // 2026-12-14 信号分级：自由文本只作 L1 可疑证据，结构化状态正常时绝不切 HOLD。
    auto warning = NormalState(1100);
    warning.warn_statustext_valid = true;
    warning.warn_statustext_severity = 4;  // WARNING
    warning.warn_statustext_text = "[ekf2] primary EKF changed 0 (filter fault) -> 1";
    warning.warn_statustext_time_ms = 1100;
    const auto result = guard.Update(warning, 1100, true);
    ASSERT_TRUE(result.degraded);
    EXPECT_EQ(result.severity, EstimatorSeverity::kHeightWarning);
    EXPECT_EQ(result.issue, EstimatorIssue::kStatustext);
    EXPECT_NEAR(result.magnitude, 4.0, 0.01);

    // 同一文本之后真正出现 ACCEL_ERROR：结构化硬故障仍必须把 L1 升级为 L2。
    auto hard_fault = NormalState(1200);
    hard_fault.estimator_status_valid = true;
    hard_fault.estimator_flags = kEstimatorFlagAccelError;
    const auto upgraded = guard.Update(hard_fault, 1200, true);
    ASSERT_EQ(upgraded.severity, EstimatorSeverity::kFault);
    EXPECT_EQ(upgraded.issue, EstimatorIssue::kEstimatorFlag);

    // 大跳变/核心位缺失同样可直接独立判 L2，不依赖自由文本。
    EstimatorGuard jump_guard;
    auto base = NormalState(2000);
    ASSERT_FALSE(jump_guard.Update(base, 2000, true).degraded);
    auto jumped = NormalState(2040);
    jumped.local_z_m = 9.f;
    const auto jump = jump_guard.Update(jumped, 2040, true);
    ASSERT_EQ(jump.severity, EstimatorSeverity::kFault);
    EXPECT_EQ(jump.issue, EstimatorIssue::kVerticalJump);
}

TEST(EstimatorGuardTest, 判据锁存后不因恢复自动清除) {
    EstimatorGuard guard;
    ASSERT_FALSE(guard.Update(NormalState(1000), 1000, true).degraded);
    auto jumped = NormalState(1040);
    jumped.local_z_m = 1.f;
    ASSERT_TRUE(guard.Update(jumped, 1040, true).degraded);
    // 后续帧完全正常：锁存必须保持，避免抖动下反复切模式。
    uint64_t stamp = 1080;
    for (int i = 0; i < 50; ++i) {
        const auto result = guard.Update(NormalState(stamp), stamp, true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(result.issue, EstimatorIssue::kVerticalJump);
        stamp += 40;
    }
    // 重置后（清任务状态/程序重启）才允许重新判定。
    guard.Reset();
    EXPECT_FALSE(guard.degraded());
    EXPECT_FALSE(guard.Update(NormalState(stamp), stamp, true).degraded);
}

TEST(EstimatorGuardTest, 默认掩码仅识别accel_error不因单帧gps_glitch或可用位误判) {
    // 2026-12-09 实飞复盘（日志 0019）：默认掩码改为 0x800（仅 bit11 ACCEL_ERROR）；
    // bit10 GPS_GLITCH 仅为 PX4 EKF2 单帧拒收 GNSS 新息，飞控已自主隔离，不再瞬时拉闸。
    {
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
        const auto result = guard.Update(state, 1000, true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(result.issue, EstimatorIssue::kEstimatorFlag);
        // magnitude 是**命中的那几位**，便于日志区分是哪类故障。
        EXPECT_EQ(static_cast<uint16_t>(result.magnitude), kEstimatorFlagAccelError);
    }
    {
        // 默认配置下，核心解算仍健康时单帧 GPS_GLITCH 不触发 L2 冻结。
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = kEstimatorFlagRequiredCore | kEstimatorFlagGpsGlitch;
        EXPECT_FALSE(guard.Update(state, 1000, true).degraded);
    }
    {
        // 若用户显式把 bit10 配进 bad_estimator_flag_mask，仍按显式掩码触发。
        EstimatorGuardThresholds thresholds;
        thresholds.bad_estimator_flag_mask =
            kEstimatorFlagGpsGlitch | kEstimatorFlagAccelError;
        EstimatorGuard guard(thresholds);
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = kEstimatorFlagRequiredCore | kEstimatorFlagGpsGlitch;
        const auto result = guard.Update(state, 1000, true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(result.issue, EstimatorIssue::kEstimatorFlag);
        EXPECT_EQ(static_cast<uint16_t>(result.magnitude), kEstimatorFlagGpsGlitch);
    }
    {
        // bit0~bit9 全部"可用"（含 512 PRED_POS_HORIZ_ABS）是正常状态，绝不能当故障。
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = 0x3FFu;
        EXPECT_FALSE(guard.Update(state, 1000, true).degraded);
    }
    {
        // 从未观测过健康基线时，0 值不能算命中（兼容未填写 flags 的合成场景）。
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = 0;
        EXPECT_FALSE(guard.Update(state, 1000, true).degraded);
    }
}

TEST(EstimatorGuardTest, 核心解算可用位在空中掉位触发L2且未观测健康基线不误报) {
    // 1) 地面阶段已观测过核心可用位全部就绪（0x13），空中解锁后丢失 POS_HORIZ_ABS(bit4)
    //    → 立即判 L2 飞控核心解算不可用，magnitude 为缺失位掩码 0x10。
    {
        EstimatorGuard guard;
        auto ground = NormalState(1000);
        ground.estimator_status_valid = true;
        ground.estimator_flags = 0x37Fu;
        ASSERT_FALSE(guard.Update(ground, 1000, /*armed=*/false).degraded);

        auto lost_pos = NormalState(1200);
        lost_pos.estimator_status_valid = true;
        lost_pos.estimator_flags =
            static_cast<uint16_t>(0x37Fu & ~kEstimatorFlagPosHorizAbs);
        const auto result = guard.Update(lost_pos, 1200, /*armed=*/true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(result.severity, EstimatorSeverity::kFault);
        EXPECT_EQ(result.issue, EstimatorIssue::kEstimatorSolutionLost);
        EXPECT_EQ(static_cast<uint16_t>(result.magnitude),
                  kEstimatorFlagPosHorizAbs);
    }
    // 2) 空中健康后丢失 ATTITUDE(bit0) → 触发 L2，magnitude 为 0x01。
    {
        EstimatorGuard guard;
        auto ok = NormalState(1000);
        ok.estimator_status_valid = true;
        ok.estimator_flags = kEstimatorFlagRequiredCore;
        ASSERT_FALSE(guard.Update(ok, 1000, true).degraded);

        auto lost_att = NormalState(1200);
        lost_att.estimator_status_valid = true;
        lost_att.estimator_flags =
            static_cast<uint16_t>(kEstimatorFlagRequiredCore & ~kEstimatorFlagAttitude);
        const auto result = guard.Update(lost_att, 1200, true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(result.severity, EstimatorSeverity::kFault);
        EXPECT_EQ(result.issue, EstimatorIssue::kEstimatorSolutionLost);
        EXPECT_EQ(static_cast<uint16_t>(result.magnitude), kEstimatorFlagAttitude);
    }
    // 3) required_estimator_flag_mask = 0 关闭该判据。
    {
        EstimatorGuardThresholds thresholds;
        thresholds.required_estimator_flag_mask = 0;
        EstimatorGuard guard(thresholds);
        auto ok = NormalState(1000);
        ok.estimator_status_valid = true;
        ok.estimator_flags = 0x3FFu;
        ASSERT_FALSE(guard.Update(ok, 1000, true).degraded);

        auto lost = NormalState(1200);
        lost.estimator_status_valid = true;
        lost.estimator_flags = 0;
        EXPECT_FALSE(guard.Update(lost, 1200, true).degraded);
    }
}

TEST(EstimatorGuardTest, flags掩码为0时关闭该判据) {
    EstimatorGuardThresholds thresholds;
    thresholds.bad_estimator_flag_mask = 0;
    EstimatorGuard guard(thresholds);
    auto state = NormalState(1000);
    state.estimator_status_valid = true;
    state.estimator_flags = 0xFFFFu;
    EXPECT_FALSE(guard.Update(state, 1000, true).degraded);
}

TEST(EstimatorGuardTest, 判据文案非空且可读) {
    for (auto sev : {EstimatorSeverity::kOk, EstimatorSeverity::kHeightWarning,
                     EstimatorSeverity::kFault}) {
        const char* label = EstimatorSeverityLabel(sev);
        ASSERT_NE(label, nullptr);
        EXPECT_GT(std::string(label).size(), 0u);
    }
    for (auto src : {HeightCompareSource::kNone, HeightCompareSource::kRadarVsEkf,
                     HeightCompareSource::kBaroVsEkf}) {
        const char* label = HeightCompareSourceLabel(src);
        ASSERT_NE(label, nullptr);
        EXPECT_GT(std::string(label).size(), 0u);
    }
    for (auto issue : {EstimatorIssue::kNone, EstimatorIssue::kVerticalJump,
                       EstimatorIssue::kHorizontalJump,
                       EstimatorIssue::kEstimatorFlag,
                       EstimatorIssue::kHeightMismatch,
                       EstimatorIssue::kStatustext,
                       EstimatorIssue::kLocalPositionStale,
                       EstimatorIssue::kEstimatorSolutionLost}) {
        const char* label = EstimatorIssueLabel(issue);
        ASSERT_NE(label, nullptr);
        EXPECT_GT(std::string(label).size(), 0u);
    }
}

// 回归用例（2026-12-02 实飞日志 0006）：解锁起飞瞬间同刻锁定了 takeoff_ref_local_z_m
// 与 baro_takeoff_ref_monotonic_m；空中 GPS 高度漂移导致真机被抬高（真气压 AGL 9.6m
// 而 EKF 相对起飞仅 4.61m），同时 PX4 重设 HOME_POSITION 平移 home_local_z_m（14.94m）
// 使 home.z - local_z 表面上等于 9.6m。交叉校验必须以 takeoff_ref_local_z_m 对齐，
// 不被 home_local_z_m 平移掩盖，持续 3s 命中 L1。
TEST(EstimatorGuardTest, 空中Home重设平移不掩盖真气压与EKF起飞基准分歧) {
    EstimatorGuardThresholds thresholds;
    thresholds.height_mismatch_m = 3.0;
    EstimatorGuard guard(thresholds);
    uint64_t stamp = 1000;
    EstimatorGuardResult hit;
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.takeoff_ref_valid = true;
        state.takeoff_ref_local_z_m = 9.95f;
        state.local_z_m = 5.34f;  // 相对起飞 EKF = 9.95 - 5.34 = 4.61m
        // PX4 空中重设 HOME_POSITION，使 home_local_z_m - local_z_m = 14.94 - 5.34 = 9.60m
        state.home_local_z_valid = true;
        state.home_local_z_m = 14.94f;
        state.baro_takeoff_ref_valid = true;
        state.baro_takeoff_ref_monotonic_m = 273.37f;
        state.baro_altitude_valid = true;
        state.baro_monotonic_m = 282.97f;  // 真气压 AGL = 9.60m（差 4.99m > 2.5m）
        hit = guard.Update(state, stamp, true);
        if (hit.degraded) {
            break;
        }
        stamp += 100;
    }
    ASSERT_TRUE(hit.degraded) << "home_local_z_m 平移不得掩盖起飞锁定基准与真气压的 5m 分歧";
    EXPECT_EQ(hit.severity, EstimatorSeverity::kHeightWarning);
    EXPECT_EQ(hit.issue, EstimatorIssue::kHeightMismatch);
    EXPECT_EQ(hit.height_compare_source, HeightCompareSource::kBaroVsEkf);
    EXPECT_NEAR(hit.magnitude, 4.99, 0.02);
}

// 回归（2026-12-14）：自愈解冻重新武装必须保留 warn_statustext 水位，旧文本不得
// 在解冻后重复产生 L1 预警。L2 由结构化 ACCEL_ERROR 触发，不由自由文本触发。
TEST(EstimatorGuardTest, RearmAfterRecovery保留告警水位旧文本不重复预警新文本仍判L1) {
    EstimatorGuard guard;
    ASSERT_FALSE(guard.Update(NormalState(1000), 1000, true).degraded);

    auto warning = NormalState(1100);
    warning.estimator_status_valid = true;
    warning.estimator_flags = kEstimatorFlagRequiredCore;
    warning.warn_statustext_valid = true;
    warning.warn_statustext_severity = 4;  // WARNING
    warning.warn_statustext_text =
        "[ekf2] primary EKF changed 0 (filter fault) -> 1";
    warning.warn_statustext_time_ms = 1100;
    const auto l1 = guard.Update(warning, 1100, true);
    ASSERT_EQ(l1.severity, EstimatorSeverity::kHeightWarning);
    ASSERT_EQ(l1.issue, EstimatorIssue::kStatustext);
    // 下一拍结构化 ACCEL_ERROR 命中，把 L1 升级为 L2。
    auto fault_frame = warning;
    fault_frame.estimator_flags =
        static_cast<uint16_t>(kEstimatorFlagRequiredCore | kEstimatorFlagAccelError);
    fault_frame.local_position_time_ms = 1120;
    const auto fault = guard.Update(fault_frame, 1120, true);
    ASSERT_EQ(fault.severity, EstimatorSeverity::kFault);
    ASSERT_EQ(fault.issue, EstimatorIssue::kEstimatorFlag);

    // 模拟自愈返航完成：解冻重新武装；结构化故障恢复健康，旧文本仍在缓冲。
    auto healthy = warning;
    healthy.estimator_flags = kEstimatorFlagRequiredCore;
    guard.RearmAfterRecovery(healthy);
    auto next = warning;
    next.estimator_flags = kEstimatorFlagRequiredCore;
    next.local_position_time_ms = 1140;
    const auto after_rearm = guard.Update(next, 1140, true);
    EXPECT_FALSE(after_rearm.degraded)
        << "同一条已消费的旧告警文本不得在解冻后重复触发 L1";

    // 之后新到的文本（时间戳推进）仍判 L1 可疑，而不是静默丢失或升级 L2。
    auto new_warning = next;
    new_warning.local_position_time_ms = 1180;
    new_warning.warn_statustext_time_ms = 1180;
    new_warning.warn_statustext_text = "[ekf2] emergency yaw reset";
    const auto again = guard.Update(new_warning, 1180, true);
    ASSERT_EQ(again.severity, EstimatorSeverity::kHeightWarning);
    EXPECT_EQ(again.issue, EstimatorIssue::kStatustext);
}

// 回归（2026-12-14 审查 #2）：单拍跳变的速度豁免不得使用崩坏当帧的假大速度，
// 否则 EKF 同时吐出假大速度与大位移时反而漏判；只信上一健康帧速度并钳制物理上限。
TEST(EstimatorGuardTest, 单拍跳变速度豁免只信上一帧速度不被崩坏帧假大速度屏蔽) {
    // 垂直：上一帧静止；500ms 后 z 跳 7m 且当前帧同时报 -50m/s 假大垂速。
    // 旧实现 allowed_z = 50*0.5 + 0.1 = 25.1m > 7m → 漏判；修复后 allowed=0.1m → 命中。
    {
        EstimatorGuard guard;
        auto base = NormalState(1000);
        base.local_z_m = -10.f;
        base.vz_mps = 0.f;
        ASSERT_FALSE(guard.Update(base, 1000, true).degraded);
        auto corrupt = NormalState(1500);
        corrupt.local_z_m = -3.f;  // dz = 7m
        corrupt.vz_mps = -50.f;    // 崩坏当帧假大速度
        const auto result = guard.Update(corrupt, 1500, true);
        ASSERT_TRUE(result.degraded) << "不得用崩坏帧假大速度豁免 7m 高度跳变";
        EXPECT_EQ(result.severity, EstimatorSeverity::kFault);
        EXPECT_EQ(result.issue, EstimatorIssue::kVerticalJump);
        EXPECT_NEAR(result.magnitude, 7.0, 0.01);
    }
    // 水平：上一帧静止；500ms 后水平跳 4m 且当前帧报 100m/s 假大地速。
    {
        EstimatorGuard guard;
        auto base = NormalState(2000);
        base.local_x_m = 0.f;
        base.vx_mps = 0.f;
        ASSERT_FALSE(guard.Update(base, 2000, true).degraded);
        auto corrupt = NormalState(2500);
        corrupt.local_x_m = 4.f;  // dxy = 4m
        corrupt.vx_mps = 100.f;   // 崩坏当帧假大地速
        const auto result = guard.Update(corrupt, 2500, true);
        ASSERT_TRUE(result.degraded) << "不得用崩坏帧假大地速豁免 4m 水平跳变";
        EXPECT_EQ(result.severity, EstimatorSeverity::kFault);
        EXPECT_EQ(result.issue, EstimatorIssue::kHorizontalJump);
        EXPECT_NEAR(result.magnitude, 4.0, 0.01);
    }
    // 正常高速位移（上一帧 10m/s，500ms 内 5m）仍应被上一帧速度合法豁免，不得误报。
    {
        EstimatorGuard guard;
        auto base = NormalState(3000);
        base.local_x_m = 0.f;
        base.vx_mps = 10.f;
        ASSERT_FALSE(guard.Update(base, 3000, true).degraded);
        auto moving = NormalState(3500);
        moving.local_x_m = 5.f;
        moving.vx_mps = 10.f;
        EXPECT_FALSE(guard.Update(moving, 3500, true).degraded);
    }
}

// 回归（2026-12-14 审查 #6）：触地后等待 PX4 自动上锁的窗口（landed=true 但 armed 仍为
// true）内，着地冲击带来的跳变/ACCEL_ERROR/告警文本不得再触发切 HOLD。
TEST(EstimatorGuardTest, 已确认落地待上锁窗口不因着地冲击触发L2) {
    EstimatorGuard guard;
    ASSERT_FALSE(guard.Update(NormalState(1000), 1000, true).degraded);

    auto touchdown = NormalState(1040);
    touchdown.armed = true;
    touchdown.landed_state_valid = true;
    touchdown.landed = true;
    touchdown.local_z_m = 0.f;  // 相对上一帧 -10m 跳 10m（着地冲击）
    touchdown.vz_mps = 0.f;
    touchdown.estimator_status_valid = true;
    touchdown.estimator_flags = kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
    touchdown.warn_statustext_valid = true;
    touchdown.warn_statustext_severity = 4;
    touchdown.warn_statustext_text = "[ekf2] accel bad vertical";
    touchdown.warn_statustext_time_ms = 1040;
    const auto result = guard.Update(touchdown, 1040, /*armed=*/true);
    EXPECT_FALSE(result.degraded)
        << "飞控已确认落地（landed=true）后不得再抢切 HOLD";

    // 落地后的帧已重建位置基线：继续被报告为落地不误报。
    auto settled = NormalState(1080);
    settled.armed = true;
    settled.landed_state_valid = true;
    settled.landed = true;
    settled.local_z_m = 0.f;
    EXPECT_FALSE(guard.Update(settled, 1080, /*armed=*/true).degraded);

    // landed_state_valid=false 时仍按原空中判据（不能靠未确认落地字段绕过保护）。
    EstimatorGuard air_guard;
    ASSERT_FALSE(air_guard.Update(NormalState(2000), 2000, true).degraded);
    auto air_jump = NormalState(2040);
    air_jump.armed = true;
    air_jump.landed_state_valid = false;
    air_jump.local_z_m = 0.f;
    EXPECT_TRUE(air_guard.Update(air_jump, 2040, /*armed=*/true).degraded);
}

// 回归（2026-12-23，PBT 检出）：同一拍同时收到 L1 自由文本告警与 L2 结构化
// ACCEL_ERROR/核心可用位丢失时，当拍必须直接升至 L2，不得被 L1 提前返回遮蔽。
TEST(EstimatorGuardTest, SameTickWarnStatustextDoesNotMaskL2HardFault) {
    EstimatorGuard guard;
    ASSERT_FALSE(guard.Update(NormalState(1000), 1000, true).degraded);

    auto both = NormalState(1050);
    both.warn_statustext_valid = true;
    both.warn_statustext_severity = 4;
    both.warn_statustext_text = "[ekf2] estimator primary switched";
    both.warn_statustext_time_ms = 1050;
    both.estimator_status_valid = true;
    both.estimator_flags =
        static_cast<uint16_t>(kEstimatorFlagRequiredCore | kEstimatorFlagAccelError);

    const auto res = guard.Update(both, 1050, /*armed=*/true);
    EXPECT_TRUE(res.degraded);
    EXPECT_EQ(res.severity, EstimatorSeverity::kFault);
    EXPECT_EQ(res.issue, EstimatorIssue::kEstimatorFlag);
}

}  // namespace
}  // namespace drone::state_machine
