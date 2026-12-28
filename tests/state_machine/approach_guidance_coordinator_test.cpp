/**
 * @file approach_guidance_coordinator_test.cpp
 * @brief S5 接近制导、贴边保持、目标失效保持与看门狗独立模块
 *        （ApproachGuidanceCoordinator）0ms 单元测试 + Stateful PBT。
 */
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "state_machine/approach_guidance_coordinator.h"

#include "../common/property_test.h"

namespace drone::state_machine {
namespace {

using namespace std::chrono_literals;
using drone::test::CheckStatefulProperty;
using drone::test::PbtConfig;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

ApproachGuidanceConfig MakeConfig() {
    ApproachGuidanceConfig cfg;
    cfg.max_speed_mps = 10.0;
    cfg.fence.enabled = true;
    cfg.fence.guide_hold_enabled = true;
    cfg.fence.boundary_margin_m = 5.0;
    cfg.fence.guide_hold_release_m = 8.0;
    cfg.fence.guard_decel_mps2 = 2.0;
    cfg.fence.guard_reaction_s = 0.4;
    cfg.takeoff.target_wait_timeout = 1000ms;
    cfg.takeoff.target_lost_timeout = 800ms;
    cfg.takeoff.target_hold_max = 1500ms;
    return cfg;
}

common::FencePolygonNed MakeSquareFence(double half_m = 50.0) {
    common::FencePolygonNed poly;
    poly.zone_id = 1;
    poly.version = 1;
    poly.vertices = {
        {half_m, -half_m},
        {half_m, half_m},
        {-half_m, half_m},
        {-half_m, -half_m},
    };
    return poly;
}

common::FlightStateSnapshot MakeFlight(float x, float y, float z,
                                       float vx = 0.f, float vy = 0.f) {
    common::FlightStateSnapshot f;
    f.connected = true;
    f.local_position_valid = true;
    f.local_x_m = x;
    f.local_y_m = y;
    f.local_z_m = z;
    f.vx_mps = vx;
    f.vy_mps = vy;
    return f;
}

common::TargetState MakeTarget(uint64_t now_ms, float x, float y, float z) {
    common::TargetState t;
    t.header.receive_time_ms = now_ms;
    t.header.frame_id = 3;
    t.last_observed_ms = now_ms;
    t.valid = true;
    t.target_id = 7;
    t.pos_x_m = x;
    t.pos_y_m = y;
    t.pos_z_m = z;
    return t;
}

TEST(ApproachGuidanceCoordinatorTest, TargetHoldHysteresisAndWatchdogAbort) {
    ScopedLogMute mute;
    ApproachGuidanceCoordinator coord(MakeConfig());
    coord.BeginTargetWatchdog(1000, true, 7);

    auto f = MakeFlight(10.f, 5.f, -6.f);
    auto t_est = MakeTarget(1100, 30.f, 5.f, -6.f);
    auto fence = MakeSquareFence(100.0);

    // 1. 目标失效进入原地保持（目标=本机当前位置，原因码 9）
    coord.BeginTick(1100);
    ApproachPositionInput in;
    in.state = common::MissionState::kGpsApproach;
    in.estimation_inputs_active = true;
    in.command_sender_bound = true;
    in.assigned_target_id = 7;
    in.has_fresh_estimate = false;
    in.latest_flight = &f;
    in.fence_polygon = fence;
    in.now_ms = 1100;
    auto out_hold = coord.StepPositionIntent(in);
    ASSERT_TRUE(out_hold.publish_intent);
    EXPECT_EQ(out_hold.reason_low, 9U);
    EXPECT_FLOAT_EQ(out_hold.target.x, 10.f);
    EXPECT_FLOAT_EQ(out_hold.target.y, 5.f);
    EXPECT_TRUE(coord.TargetHoldActive());

    // 2. 估计恢复前 2 拍仍保持（连续 3 拍才退出保持防抖）
    in.has_fresh_estimate = true;
    in.latest_estimated = &t_est;
    for (int i = 0; i < 2; ++i) {
        in.now_ms += 100;
        coord.BeginTick(in.now_ms);
        auto o = coord.StepPositionIntent(in);
        EXPECT_EQ(o.reason_low, 9U);
        EXPECT_TRUE(coord.TargetHoldActive());
    }
    in.now_ms += 100;
    coord.BeginTick(in.now_ms);
    auto o_guide = coord.StepPositionIntent(in);
    EXPECT_EQ(o_guide.reason_low, 7U);
    EXPECT_FALSE(coord.TargetHoldActive());

    // 3. 目标持续丢失超 800ms → 看门狗中止（kTargetLost）
    auto wd_acq = coord.StepTargetWatchdog(
        {common::MissionState::kGpsApproach, true, false, true, in.now_ms});
    EXPECT_FALSE(wd_acq.should_abort);

    auto wd_start = coord.StepTargetWatchdog(
        {common::MissionState::kGpsApproach, true, false, false, in.now_ms + 100});
    EXPECT_FALSE(wd_start.should_abort);

    auto wd_abort = coord.StepTargetWatchdog(
        {common::MissionState::kGpsApproach, true, false, false, in.now_ms + 950});
    EXPECT_TRUE(wd_abort.should_abort);
    EXPECT_EQ(wd_abort.reason, common::MissionAssignmentReason::kTargetLost);
}

TEST(ApproachGuidanceCoordinatorTest, GuideEdgeHoldAndPredictiveSpeedCap) {
    ScopedLogMute mute;
    ApproachGuidanceCoordinator coord(MakeConfig());
    auto fence = MakeSquareFence(50.0);

    // 1. 飞机高速朝北逼近北边界（42m，距边界 8m，速度 8m/s）：参考点尚未进 5m 缓冲带，
    //    但停止点预测已提前介入限速（max_speed 被压低到远小于 8m/s）
    auto f_fast = MakeFlight(42.f, 0.f, -5.f, 8.f, 0.f);
    auto t_out = MakeTarget(1000, 80.f, 0.f, -5.f);  // 目标在围栏外

    coord.BeginTick(1000);
    ApproachPositionInput in;
    in.state = common::MissionState::kGpsApproach;
    in.estimation_inputs_active = true;
    in.command_sender_bound = true;
    in.has_fresh_estimate = true;
    in.latest_estimated = &t_out;
    in.latest_flight = &f_fast;
    in.fence_polygon = fence;
    in.now_ms = 1000;
    auto out_early = coord.StepPositionIntent(in);
    ASSERT_TRUE(out_early.publish_intent);
    EXPECT_TRUE(coord.FencePredictedBreach());
    EXPECT_LT(out_early.target.max_speed_mps, 4.0f);

    // 2. 参考点越出北边界（own.x = 52m）：触发贴边保持，钳回边界内 <=45m、清前馈、限速 <=0.5m/s
    auto f_edge = MakeFlight(52.f, 0.f, -5.f, 2.f, 0.f);
    in.latest_flight = &f_edge;
    in.now_ms = 1100;
    coord.BeginTick(1100);
    auto out = coord.StepPositionIntent(in);
    ASSERT_TRUE(out.publish_intent);
    EXPECT_TRUE(coord.GuideEdgeHold());
    EXPECT_LE(out.target.x, 45.01f);
    EXPECT_EQ(out.target.feedforward_valid_mask, 0U);
    EXPECT_FLOAT_EQ(out.target.feedforward_vx_mps, 0.f);
    EXPECT_LE(out.target.max_speed_mps, 0.5f);
}

// 回归（2026-12-28）：S5 预测性围栏限速命中时，速度前馈必须与位置引导共享
// 同一允许速度上限（水平保方向等比缩放、垂直保号钳制），不得出现
// max_speed_mps 已压低而前馈仍按高速律下发的绕过路径。
TEST(ApproachGuidanceCoordinatorTest,
     PredictiveFenceSpeedCapBoundsNominalFeedforwardMagnitude) {
    ScopedLogMute mute;
    auto cfg = MakeConfig();
    // 缩短参考点前瞻，保证参考点仍在贴边保持缓冲带之外（只触发预测限速，
    // 不被贴边保持清零前馈），从而单独验证预测限速对前馈的约束。
    cfg.approach.speed_law.ref_lead_max_m = 1.0;
    // 放大垂直速度上限，让垂直前馈能明确超过预测限速并验证保号钳制。
    cfg.approach.speed_law.vertical_speed_cap_mps = 4.0;
    cfg.approach.speed_law.vertical_accel_cap_mps2 = 4.0;
    ApproachGuidanceCoordinator coord(cfg);
    auto fence = MakeSquareFence(50.0);
    // 自机在 x=42m 以 8m/s 朝北逼近北边界：预测限速命中（cap≈2.76m/s）。
    // 目标位于北偏东且高于自机（z=-15m），使水平/垂直前馈均非零。
    auto f = MakeFlight(42.f, 0.f, -5.f, 8.f, 0.f);

    ApproachPositionInput in;
    in.state = common::MissionState::kGpsApproach;
    in.estimation_inputs_active = true;
    in.command_sender_bound = true;
    in.has_fresh_estimate = true;
    in.latest_flight = &f;
    in.fence_polygon = fence;

    ApproachPositionOutput out;
    for (int i = 0; i < 12; ++i) {
        const uint64_t now = 1000 + static_cast<uint64_t>(i) * 100;
        auto t = MakeTarget(now, 80.f, 10.f, -15.f);
        in.latest_estimated = &t;
        in.now_ms = now;
        coord.BeginTick(now);
        out = coord.StepPositionIntent(in);
        ASSERT_TRUE(out.publish_intent);
    }
    ASSERT_TRUE(coord.FencePredictedBreach());
    ASSERT_FALSE(coord.GuideEdgeHold());
    const float cap = out.target.max_speed_mps;
    ASSERT_LT(cap, 4.0f);
    ASSERT_GT(cap, 0.0f);
    const double ff_xy = std::hypot(
        static_cast<double>(out.target.feedforward_vx_mps),
        static_cast<double>(out.target.feedforward_vy_mps));
    // 水平前馈非零且已按同一 cap 约束（旧实现此处为 ~10m/s，直接绕过限速）。
    EXPECT_GT(ff_xy, 0.5);
    EXPECT_LE(ff_xy, static_cast<double>(cap) + 1e-4);
    EXPECT_EQ(out.target.feedforward_valid_mask, common::kVelocityValidAll);
    // 保方向：目标相对自机为北偏东，前馈应保持同一 LOS 方向。
    EXPECT_GT(out.target.feedforward_vx_mps, 0.f);
    EXPECT_GT(out.target.feedforward_vy_mps, 0.f);
    EXPECT_NEAR(out.target.feedforward_vy_mps / out.target.feedforward_vx_mps,
                10.0 / 38.0, 1e-3);
    // 垂直前馈（向上，NED 为负）同样不得超过同一允许速度上限且保持符号。
    EXPECT_LT(out.target.feedforward_vz_mps, 0.f);
    EXPECT_LE(std::fabs(static_cast<double>(out.target.feedforward_vz_mps)),
              static_cast<double>(cap) + 1e-4);
}

TEST(ApproachGuidanceCoordinatorTest, HandoverFreezeClearsFeedforwardAndExpiresStaleMemo) {
    ScopedLogMute mute;
    ApproachGuidanceCoordinator coord(MakeConfig());
    auto fence = MakeSquareFence(100.0);
    auto f = MakeFlight(0.f, 0.f, -5.f);
    auto t1 = MakeTarget(1000, 30.f, 0.f, -5.f);

    coord.BeginTick(1000);
    ApproachPositionInput in;
    in.state = common::MissionState::kGpsApproach;
    in.estimation_inputs_active = true;
    in.command_sender_bound = true;
    in.has_fresh_estimate = true;
    in.latest_estimated = &t1;
    in.latest_flight = &f;
    in.fence_polygon = fence;
    in.now_ms = 1000;
    ASSERT_TRUE(coord.StepPositionIntent(in).publish_intent);

    // 新鲜窗口（<=500ms）内冻结 S5 记忆：清前馈、限速 2.0m/s
    coord.FreezeHandoverTarget(&f, &t1, 1200);
    EXPECT_TRUE(coord.HasFrozenTarget());
    in.state = common::MissionState::kVisualHandover;
    in.now_ms = 1250;
    auto s6 = coord.StepPositionIntent(in);
    ASSERT_TRUE(s6.publish_intent);
    EXPECT_EQ(s6.target.feedforward_valid_mask, 0U);
    EXPECT_LE(s6.target.max_speed_mps, 2.0f);

    // 记忆超 500ms 过期后冻结：必须丢弃旧记忆、改用最新估计点兜底
    auto t2 = MakeTarget(2000, 12.f, 8.f, -6.f);
    coord.FreezeHandoverTarget(&f, &t2, 2000);
    in.now_ms = 2050;
    auto s6_fb = coord.StepPositionIntent(in);
    ASSERT_TRUE(s6_fb.publish_intent);
    EXPECT_FLOAT_EQ(s6_fb.target.x, 12.f);
    EXPECT_FLOAT_EQ(s6_fb.target.y, 8.f);
}

struct ApproachAction {
    int kind = 0;  // 0=s5_fresh, 1=s5_lost, 2=freeze_s6, 3=s7_wait, 4=s7_servo
    float own_x = 0.f;
    float own_y = 0.f;
    float vx = 0.f;
    float vy = 0.f;
    float tgt_x = 20.f;
    float tgt_y = 0.f;
    uint64_t dt_ms = 100;
};

TEST(ApproachGuidanceCoordinatorTest, StatefulPbtSafetyInvariants) {
    ScopedLogMute mute;
    const auto cfg = MakeConfig();
    const auto fence = MakeSquareFence(50.0);
    PbtConfig pbt;
    pbt.trials = 150;
    pbt.max_steps = 60;

    auto gen = [](std::mt19937_64& rng) {
        std::uniform_int_distribution<int> kind_d(0, 4);
        std::uniform_real_distribution<float> own_d(-48.f, 48.f);
        std::uniform_real_distribution<float> vel_d(-9.f, 9.f);
        std::uniform_real_distribution<float> tgt_d(-90.f, 90.f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 300);
        ApproachAction a;
        a.kind = kind_d(rng);
        a.own_x = own_d(rng);
        a.own_y = own_d(rng);
        a.vx = vel_d(rng);
        a.vy = vel_d(rng);
        a.tgt_x = tgt_d(rng);
        a.tgt_y = tgt_d(rng);
        a.dt_ms = dt_d(rng);
        return a;
    };

    auto run = [&](const std::vector<ApproachAction>& actions)
        -> std::optional<std::string> {
        ApproachGuidanceCoordinator coord(cfg);
        uint64_t now_ms = 1000;
        coord.BeginTargetWatchdog(now_ms, true, 7);

        for (size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;
            coord.BeginTick(now_ms);
            auto f = MakeFlight(a.own_x, a.own_y, -5.f, a.vx, a.vy);
            auto t = MakeTarget(now_ms, a.tgt_x, a.tgt_y, -5.f);

            ApproachPositionInput in;
            in.estimation_inputs_active = true;
            in.command_sender_bound = true;
            in.assigned_target_id = 7;
            in.latest_flight = &f;
            in.latest_estimated = &t;
            in.fence_polygon = fence;
            in.now_ms = now_ms;

            if (a.kind == 0) {
                in.state = common::MissionState::kGpsApproach;
                in.has_fresh_estimate = true;
            } else if (a.kind == 1) {
                in.state = common::MissionState::kGpsApproach;
                in.has_fresh_estimate = false;
            } else if (a.kind == 2) {
                coord.FreezeHandoverTarget(&f, &t, now_ms);
                in.state = common::MissionState::kVisualHandover;
            } else if (a.kind == 3) {
                in.state = common::MissionState::kVisualTracking;
                in.s7_servo_started = false;
            } else {
                in.state = common::MissionState::kVisualTracking;
                in.s7_servo_started = true;
            }

            const auto out = coord.StepPositionIntent(in);

            // 不变量 1：任何发布的位置意图均有限且前馈仅在非保持/非冻结态有效
            if (out.publish_intent) {
                if (!std::isfinite(out.target.x) || !std::isfinite(out.target.y) ||
                    !std::isfinite(out.target.z) ||
                    !std::isfinite(out.target.max_speed_mps)) {
                    return "步骤 " + std::to_string(i) + ": 位置意图含非有限值";
                }
                if ((out.reason_low == 9U ||
                     in.state == common::MissionState::kVisualHandover) &&
                    out.target.feedforward_valid_mask != 0U) {
                    return "步骤 " + std::to_string(i) +
                           ": 保持或 S6 冻结段违规携带速度前馈";
                }
                // 不变量 2：S5 贴边保持激活时，前馈清零且限速 <= 0.5m/s
                if (in.state == common::MissionState::kGpsApproach &&
                    out.reason_low == 7U && coord.GuideEdgeHold()) {
                    if (out.target.feedforward_valid_mask != 0U ||
                        out.target.max_speed_mps > 0.5f + 1e-4f) {
                        return "步骤 " + std::to_string(i) +
                               ": 贴边保持期间未清前馈或限速超 0.5m/s";
                    }
                }
            }
            // 不变量 3：S7 伺服已启动后绝不再发位置意图
            if (in.state == common::MissionState::kVisualTracking &&
                in.s7_servo_started && out.publish_intent) {
                return "步骤 " + std::to_string(i) +
                       ": S7 伺服接续后违规继续发布位置意图";
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const ApproachAction& a) {
        std::ostringstream oss;
        oss << "Act(k=" << a.kind << ", own=(" << a.own_x << "," << a.own_y
            << "), tgt=(" << a.tgt_x << "," << a.tgt_y << "))";
        return oss.str();
    };

    CheckStatefulProperty(
        "ApproachGuidanceCoordinator 贴边保持/冻结去前馈/伺服接续不变量", pbt,
        gen, run, fmt);
}

}  // namespace
}  // namespace drone::state_machine
