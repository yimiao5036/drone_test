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
    state.baro_amsl_m = 500.f;
    state.baro_takeoff_ref_valid = true;
    state.baro_takeoff_ref_amsl_m = 490.f;  // 气压 AGL = 10m，与 EKF 一致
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
        state.baro_amsl_m = 490.f + static_cast<float>(-z);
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

TEST(EstimatorGuardTest, 局部位置遥测超时判降级) {
    EstimatorGuard guard;
    auto state = NormalState(1000);
    // 600ms 没更新超过 500ms 门限，且位置值本身没变。
    const auto result = guard.Update(state, 1600, true);
    ASSERT_TRUE(result.degraded);
    EXPECT_EQ(result.issue, EstimatorIssue::kLocalPositionStale);
}

TEST(EstimatorGuardTest, 两路高度不一致持续三秒命中) {
    EstimatorGuard guard;
    uint64_t stamp = 1000;
    // EKF 说 10m、气压说 1m（EKF 被重置但 z 是"自洽"的缓慢平移，跳变判据抓不到）。
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.baro_amsl_m = 491.f;  // 气压 AGL = 1m → 差 9m
        const auto result = guard.Update(state, stamp, true);
        if (result.degraded) {
            EXPECT_EQ(result.issue, EstimatorIssue::kHeightMismatch);
            EXPECT_GE(stamp, 4000u)
                << "应持续 3000ms 才判，实际在第 " << i << " 帧就报了";
            return;
        }
        stamp += 100;
    }
    FAIL() << "两路高度差 9m 持续 3.9s 仍未判降级";
}

TEST(EstimatorGuardTest, 高度不一致只报差值不判谁坏) {
    EstimatorGuard guard;
    uint64_t stamp = 1000;
    EstimatorGuardResult last;
    for (int i = 0; i < 40; ++i) {
        auto state = NormalState(stamp);
        state.baro_amsl_m = 494.f;  // 气压 AGL = 4m，与 EKF 的 10m 差 6m
        last = guard.Update(state, stamp, true);
        if (last.degraded) {
            break;
        }
        stamp += 100;
    }
    ASSERT_TRUE(last.degraded);
    EXPECT_EQ(last.issue, EstimatorIssue::kHeightMismatch);
    // 结果里只有"差多少"，没有"谁坏"：magnitude 是两个高度量的绝对差。
    EXPECT_NEAR(last.magnitude, 6.0, 0.01);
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

TEST(EstimatorGuardTest, PX4估计器告警文本触发但INFO不触发) {
    EstimatorGuard guard;
    auto info = NormalState(1000);
    info.statustext_valid = true;
    info.statustext_severity = 6;  // INFO
    info.statustext_text = "EKF2 IMU0 is using GPS";
    info.statustext_time_ms = 1000;
    EXPECT_FALSE(guard.Update(info, 1000, true).degraded);

    // 现场原文：severity=WARNING，含 "primary EKF changed ... (filter fault)"。
    auto warning = NormalState(1100);
    warning.statustext_valid = true;
    warning.statustext_severity = 4;  // WARNING
    warning.statustext_text = "[ekf2] primary EKF changed 0 (filter fault) -> 1";
    warning.statustext_time_ms = 1100;
    const auto result = guard.Update(warning, 1100, true);
    ASSERT_TRUE(result.degraded);
    EXPECT_EQ(result.issue, EstimatorIssue::kStatustext);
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

TEST(EstimatorGuardTest, 默认掩码识别accel_error与gps_glitch但不把可用位当故障) {
    // 默认 0xC00 = bit10 GPS_GLITCH + bit11 ACCEL_ERROR（PX4 get_ekf_soln_status 确认）。
    {
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = kEstimatorFlagAccelError;
        const auto result = guard.Update(state, 1000, true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(result.issue, EstimatorIssue::kEstimatorFlag);
        // magnitude 是**命中的那几位**，便于日志区分是哪类故障。
        EXPECT_EQ(static_cast<uint16_t>(result.magnitude), kEstimatorFlagAccelError);
    }
    {
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = kEstimatorFlagGpsGlitch;
        const auto result = guard.Update(state, 1000, true);
        ASSERT_TRUE(result.degraded);
        EXPECT_EQ(static_cast<uint16_t>(result.magnitude), kEstimatorFlagGpsGlitch);
    }
    {
        // bit0（ESTIMATOR_ATTITUDE）= "姿态可用"，是**正常**状态，绝不能当故障。
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = 0x3FFu;  // bit0~bit9 全部"可用"（含 512 PRED_POS_HORIZ_ABS）
        EXPECT_FALSE(guard.Update(state, 1000, true).degraded);
    }
    {
        // 0 值不能算命中（掩码与结果都为 0 时不能误判）。
        EstimatorGuard guard;
        auto state = NormalState(1000);
        state.estimator_status_valid = true;
        state.estimator_flags = 0;
        EXPECT_FALSE(guard.Update(state, 1000, true).degraded);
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
    for (auto issue : {EstimatorIssue::kNone, EstimatorIssue::kVerticalJump,
                       EstimatorIssue::kHorizontalJump,
                       EstimatorIssue::kEstimatorFlag,
                       EstimatorIssue::kHeightMismatch,
                       EstimatorIssue::kStatustext,
                       EstimatorIssue::kLocalPositionStale}) {
        const char* label = EstimatorIssueLabel(issue);
        ASSERT_NE(label, nullptr);
        EXPECT_GT(std::string(label).size(), 0u);
    }
}

}  // namespace
}  // namespace drone::state_machine
