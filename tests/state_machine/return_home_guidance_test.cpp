/**
 * @file return_home_guidance_test.cpp
 * @brief S12 返航制导独立模块（ReturnHomeGuidance）0ms 单元测试 + Stateful PBT。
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

#include "state_machine/return_home_guidance.h"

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

config::ReturnHomeConfig MakeConfig() {
    config::ReturnHomeConfig cfg;
    cfg.enabled = true;
    cfg.altitude_m = 5.0;
    cfg.climb_rate_mps = 1.5;
    cfg.cruise_speed_mps = 4.0;
    cfg.accel_plan_mps2 = 1.5;
    cfg.decel_plan_mps2 = 1.5;
    cfg.brake_safety = 0.7;
    cfg.final_speed_mps = 0.6;
    cfg.final_zone_m = 2.0;
    cfg.arrival_radius_m = 1.5;
    cfg.arrival_vertical_m = 0.6;
    cfg.arrival_speed_mps = 0.5;
    cfg.arrival_hold = 300ms;
    cfg.timeout = 5000ms;
    cfg.heading_mode = 1;
    cfg.heading_rate_limit_dps = 60.0;
    cfg.heading_accel_limit_dps2 = 120.0;
    return cfg;
}

common::FlightStateSnapshot MakeOffboardFlight(float x, float y, float z,
                                               float vx = 0.f, float vy = 0.f,
                                               float vz = 0.f) {
    common::FlightStateSnapshot f;
    f.armed = true;
    f.flight_mode = 6;
    f.flight_sub_mode = 0;
    f.local_position_valid = true;
    f.local_x_m = x;
    f.local_y_m = y;
    f.local_z_m = z;
    f.vx_mps = vx;
    f.vy_mps = vy;
    f.vz_mps = vz;
    f.takeoff_ref_valid = true;
    f.takeoff_ref_local_z_m = 0.f;
    f.ned_ref_valid = true;
    f.ned_ref_lat_1e7 = 300000000;
    f.ned_ref_lon_1e7 = 1200000000;
    f.ned_ref_alt_mm = 10000;
    f.global_position_valid = true;
    f.latitude_1e7 = 300000000;
    f.longitude_1e7 = 1200000000;
    f.altitude_mm = 10000;
    f.home_valid = true;
    f.home_lat_1e7 = 300000000;
    f.home_lon_1e7 = 1200000000;
    f.home_altitude_mm = 10000;
    return f;
}

TEST(ReturnHomeGuidanceTest, ClimbThenLockCruiseAndArriveToLanding) {
    ScopedLogMute mute;
    ReturnHomeGuidance guidance(MakeConfig());
    auto origin = MakeOffboardFlight(0.f, 0.f, 0.f);
    guidance.RememberTakeoffOrigin(origin);
    guidance.EnterReturn(std::nullopt);

    // 1. 相对高度 2m < 5m：原地爬升，水平目标=当前位置，无水平前馈，无航向
    auto f_low = MakeOffboardFlight(20.f, 10.f, -2.f, 0.f, 0.f, 0.f);
    auto d1 = guidance.Step({&f_low, std::nullopt, 1000});
    EXPECT_EQ(d1.outcome, ReturnHomeOutcome::kPublishIntent);
    ASSERT_TRUE(d1.has_intent);
    EXPECT_TRUE(guidance.InClimbPhase());
    EXPECT_FLOAT_EQ(d1.intent.x, 20.f);
    EXPECT_FLOAT_EQ(d1.intent.y, 10.f);
    EXPECT_NEAR(d1.intent.z, -5.f, 1e-4f);
    EXPECT_FALSE(d1.intent.heading_valid);
    EXPECT_FLOAT_EQ(d1.intent.ff_vn_mps, 0.f);
    EXPECT_FLOAT_EQ(d1.intent.ff_ve_mps, 0.f);

    // 2. 到达 6m（>= 5m）：退出爬升并锁定巡航高度 -6.0m；向原点飞且带朝 Home 前馈与航向
    auto f_high = MakeOffboardFlight(20.f, 0.f, -6.f, -1.f, 0.f, 0.f);
    auto d2 = guidance.Step({&f_high, std::nullopt, 1050});
    EXPECT_EQ(d2.outcome, ReturnHomeOutcome::kPublishIntent);
    EXPECT_FALSE(guidance.InClimbPhase());
    ASSERT_TRUE(guidance.LockedCruiseZ().has_value());
    EXPECT_NEAR(*guidance.LockedCruiseZ(), -6.0, 1e-6);
    EXPECT_FLOAT_EQ(d2.intent.x, 0.f);
    EXPECT_FLOAT_EQ(d2.intent.y, 0.f);
    EXPECT_FLOAT_EQ(d2.intent.z, -6.f);
    EXPECT_TRUE(d2.intent.heading_valid);
    EXPECT_NEAR(std::fabs(d2.intent.heading_deg), 180.f, 1e-2f);
    EXPECT_LT(d2.intent.ff_vn_mps, 0.f);

    // 3. 风扰把高度抬高到 -6.8m：由于巡航高度已锁在 -6.0m，target_z 仍应锚定 -6.0m 防棘轮
    auto f_gust = MakeOffboardFlight(15.f, 0.f, -6.8f, -2.f, 0.f, 0.f);
    auto d3 = guidance.Step({&f_gust, std::nullopt, 1100});
    EXPECT_FLOAT_EQ(d3.intent.z, -6.f);

    // 4. 距 Home 进入 [arrival_radius_m(1.5), arrival_radius_m+1.5(3.0)] 过渡区：
    //    前馈按距离线性平滑衰减（中点 2.25m 处缩放约 0.5），无硬台阶。
    auto f_taper = MakeOffboardFlight(2.25f, 0.f, -6.f, -0.5f, 0.f, 0.f);
    auto d_taper = guidance.Step({&f_taper, std::nullopt, 1500});
    EXPECT_EQ(d_taper.outcome, ReturnHomeOutcome::kPublishIntent);
    EXPECT_LT(d_taper.intent.ff_vn_mps, 0.f);
    EXPECT_NEAR(std::fabs(d_taper.intent.ff_vn_mps),
                d_taper.intent.max_speed_mps * 0.5f, 0.05f)
        << "距 Home 进入 1.5m 前馈过渡带中点时，水平前馈应线性衰减至约一半";

    // 5. 进入到达半径内（0.5m <= 1.5m）：必须撤除水平速度前馈防 180° 震荡
    auto f_arr = MakeOffboardFlight(0.5f, 0.f, -6.f, 0.f, 0.f, 0.f);
    auto d4 = guidance.Step({&f_arr, std::nullopt, 2000});
    EXPECT_EQ(d4.outcome, ReturnHomeOutcome::kPublishIntent);
    EXPECT_FLOAT_EQ(d4.intent.ff_vn_mps, 0.f);
    EXPECT_FLOAT_EQ(d4.intent.ff_ve_mps, 0.f);

    // 稳定满 arrival_hold(300ms) → S13
    auto d5 = guidance.Step({&f_arr, std::nullopt, 2300});
    EXPECT_EQ(d5.outcome, ReturnHomeOutcome::kEnterLanding);
    EXPECT_TRUE(d5.has_intent);
    EXPECT_FALSE(d5.px4_takeover);
}

TEST(ReturnHomeGuidanceTest, FenceCapClampsReturnAltitudeAndReprojectsOnRefShift) {
    ScopedLogMute mute;
    ReturnHomeGuidance guidance(MakeConfig());
    auto origin = MakeOffboardFlight(2.f, -3.f, 0.f);
    guidance.RememberTakeoffOrigin(origin);

    // 围栏高度上限 4.0m → 返航高度收敛为 3.5m（保留 0.5m 余量）
    EXPECT_NEAR(guidance.ReturnAltitudeM(4.0), 3.5, 1e-6);
    EXPECT_NEAR(guidance.ReturnAltitudeM(10.0), 5.0, 1e-6);

    // 锚点未变时返回局部起飞原点 (2, -3)
    auto xy_same = guidance.ResolveHorizontalTarget(&origin);
    ASSERT_TRUE(xy_same.has_value());
    EXPECT_FLOAT_EQ(xy_same->north_m, 2.f);
    EXPECT_FLOAT_EQ(xy_same->east_m, -3.f);

    // EKF 锚点切换（北偏 ~11.1m）后自动按物理起飞点 WGS84 重投影，结果偏南约 -11.1m
    auto shifted = origin;
    shifted.ned_ref_lat_1e7 = 300001000;
    auto xy_reproj = guidance.ResolveHorizontalTarget(&shifted);
    ASSERT_TRUE(xy_reproj.has_value());
    EXPECT_LT(xy_reproj->north_m, -8.f);
    EXPECT_NEAR(xy_reproj->east_m, 0.f, 0.5f);
}

TEST(ReturnHomeGuidanceTest, PreLandedPx4TakeoverAndMissingReferenceSafety) {
    ScopedLogMute mute;
    ReturnHomeGuidance guidance(MakeConfig());
    guidance.EnterReturn(std::nullopt);

    // 已落地且已上锁：不发意图，直接进 S13
    auto landed = MakeOffboardFlight(5.f, 5.f, 0.f);
    landed.armed = false;
    landed.landed_state_valid = true;
    landed.landed = true;
    auto d_landed = guidance.Step({&landed, std::nullopt, 1000});
    EXPECT_EQ(d_landed.outcome, ReturnHomeOutcome::kEnterLanding);
    EXPECT_FALSE(d_landed.has_intent);
    EXPECT_FALSE(d_landed.px4_takeover);

    // PX4 离开 Offboard：标记 px4_takeover 并进 S13
    auto takeover = MakeOffboardFlight(5.f, 5.f, -5.f);
    takeover.flight_mode = 4;
    takeover.flight_sub_mode = 5;
    auto d_to = guidance.Step({&takeover, std::nullopt, 1100});
    EXPECT_EQ(d_to.outcome, ReturnHomeOutcome::kEnterLanding);
    EXPECT_FALSE(d_to.has_intent);
    EXPECT_TRUE(d_to.px4_takeover);

    // 无任何 Home/原点基准时：原地悬停且限速 = cruise（不得传 0 落回硬上限）
    auto no_home = MakeOffboardFlight(12.f, -4.f, -6.f);
    no_home.home_valid = false;
    no_home.ned_ref_valid = false;
    auto d_hold = guidance.Step({&no_home, std::nullopt, 1200});
    EXPECT_EQ(d_hold.outcome, ReturnHomeOutcome::kPublishIntent);
    EXPECT_FLOAT_EQ(d_hold.intent.x, 12.f);
    EXPECT_FLOAT_EQ(d_hold.intent.y, -4.f);
    EXPECT_FLOAT_EQ(d_hold.intent.z, -6.f);
    EXPECT_FLOAT_EQ(d_hold.intent.max_speed_mps, 4.f);
    EXPECT_FLOAT_EQ(d_hold.intent.ff_vn_mps, 0.f);
    EXPECT_FLOAT_EQ(d_hold.intent.ff_ve_mps, 0.f);
}

// 精准到点（2026-12-23）：生产默认配置下，返航终点是固定物理 Home 点，不是"Home 附近"。
// 0.5m 处（旧 1.0m 到达圈内、新 0.30m 圈外）即使静止也不得提前交 S13；
// 必须水平≤0.30m、地速≤0.20m/s 连续保持 500ms 才允许进入垂直降落。
TEST(ReturnHomeGuidanceTest,
     DefaultConfigRequiresConvergenceAtHomePointBeforeHandover) {
    ScopedLogMute mute;
    const config::ReturnHomeConfig cfg;  // 生产默认值
    EXPECT_DOUBLE_EQ(cfg.arrival_radius_m, 0.30);
    EXPECT_DOUBLE_EQ(cfg.arrival_speed_mps, 0.20);
    EXPECT_EQ(cfg.arrival_hold.count(), 500);
    ReturnHomeGuidance guidance(cfg);
    auto origin = MakeOffboardFlight(0.f, 0.f, 0.f);
    guidance.RememberTakeoffOrigin(origin);
    guidance.EnterReturn(std::nullopt);

    // 0.50m 处静止：位于旧 1.0m 到达圈内但未到 Home 点，500ms 后仍必须停留在 S12。
    auto f_off = MakeOffboardFlight(0.5f, 0.f, -5.f, 0.f, 0.f, 0.f);
    ReturnHomeStepDecision d_off;
    for (uint64_t t = 1000; t <= 2500; t += 50) {
        d_off = guidance.Step({&f_off, std::nullopt, t});
        EXPECT_EQ(d_off.outcome, ReturnHomeOutcome::kPublishIntent)
            << "距 Home 0.50m > 0.30m 时不得提前进入降落 (t=" << t << ")";
        ASSERT_TRUE(d_off.has_intent);
    }
    EXPECT_FLOAT_EQ(d_off.intent.x, 0.f);
    EXPECT_FLOAT_EQ(d_off.intent.y, 0.f);
    EXPECT_FLOAT_EQ(d_off.intent.z, -5.f);
    // 0.50m 位于过渡带 [0.30, 1.80] 内：前馈已线性衰减到 ≤0.02m/s 但目标仍严格是 Home 点。
    EXPECT_LE(std::fabs(d_off.intent.ff_vn_mps), 0.02f);
    EXPECT_FLOAT_EQ(d_off.intent.ff_ve_mps, 0.f);

    // 收敛到 0.20m 但地速 0.25m/s > 0.20m/s：仍不得交段。
    auto f_fast = MakeOffboardFlight(0.2f, 0.f, -5.f, -0.25f, 0.f, 0.f);
    EXPECT_EQ(guidance.Step({&f_fast, std::nullopt, 2550}).outcome,
              ReturnHomeOutcome::kPublishIntent);

    // 0.20m ≤ 0.30m 且地速 0：必须连续稳定满 500ms 才交 S13。
    auto f_ok = MakeOffboardFlight(0.2f, 0.f, -5.f, 0.f, 0.f, 0.f);
    EXPECT_EQ(guidance.Step({&f_ok, std::nullopt, 2600}).outcome,
              ReturnHomeOutcome::kPublishIntent)
        << "刚进入 0.30m/0.20m/s 门限尚未保持满 500ms，不得交段";
    EXPECT_EQ(guidance.Step({&f_ok, std::nullopt, 3000}).outcome,
              ReturnHomeOutcome::kPublishIntent)
        << "稳定 400ms < 500ms，不得交段";
    const auto d_arrive = guidance.Step({&f_ok, std::nullopt, 3100});
    EXPECT_EQ(d_arrive.outcome, ReturnHomeOutcome::kEnterLanding);
    EXPECT_TRUE(d_arrive.has_intent);
}

struct ReturnAction {
    int kind = 0;  // 0=reset_stall, 1=reproj, 2=takeover, 3=no_lpos, 4=no_home, 5..6=normal
    float x = 0.f;
    float y = 0.f;
    float z = -5.f;
    float vx = 0.f;
    float vy = 0.f;
    float vz = 0.f;
    uint64_t dt_ms = 50;
    std::optional<double> fence_cap;
};

TEST(ReturnHomeGuidanceTest, StatefulPbtSafetyInvariants) {
    ScopedLogMute mute;
    const auto rcfg = MakeConfig();
    PbtConfig pbt;
    pbt.trials = 150;
    pbt.max_steps = 60;

    auto gen = [](std::mt19937_64& rng) {
        std::uniform_int_distribution<int> kind_dist(0, 6);
        std::uniform_real_distribution<float> pos_dist(-30.f, 30.f);
        std::uniform_real_distribution<float> z_dist(-12.f, -0.5f);
        std::uniform_real_distribution<float> vel_dist(-6.f, 6.f);
        std::uniform_real_distribution<float> vz_dist(-2.f, 2.f);
        std::uniform_int_distribution<uint64_t> dt_dist(20, 250);
        std::uniform_int_distribution<int> cap_pick(0, 2);
        std::uniform_real_distribution<double> cap_dist(2.0, 12.0);
        ReturnAction a;
        a.kind = kind_dist(rng);
        a.x = pos_dist(rng);
        a.y = pos_dist(rng);
        a.z = z_dist(rng);
        a.vx = vel_dist(rng);
        a.vy = vel_dist(rng);
        a.vz = vz_dist(rng);
        a.dt_ms = dt_dist(rng);
        if (cap_pick(rng) == 0) {
            a.fence_cap = cap_dist(rng);
        }
        return a;
    };

    auto run = [&](const std::vector<ReturnAction>& actions)
        -> std::optional<std::string> {
        ReturnHomeGuidance guidance(rcfg);
        uint64_t now_ms = 1000;
        auto origin = MakeOffboardFlight(0.f, 0.f, 0.f);
        guidance.RememberTakeoffOrigin(origin);
        guidance.EnterReturn(std::nullopt);

        for (size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;
            if (a.kind == 0) {
                guidance.ResetStallWatch();
                continue;
            }
            if (a.kind == 1) {
                guidance.EnableWgs84Reproject();
                continue;
            }
            auto f = MakeOffboardFlight(a.x, a.y, a.z, a.vx, a.vy, a.vz);
            if (a.kind == 2) {
                f.flight_mode = 4;
            } else if (a.kind == 3) {
                f.local_position_valid = false;
            } else if (a.kind == 4) {
                f.home_valid = false;
                f.ned_ref_valid = false;
            }
            const auto dec = guidance.Step({&f, a.fence_cap, now_ms});

            // 不变量 1：非 Offboard 绝不输出意图且必标记 px4_takeover
            if (f.flight_mode != 6 || f.flight_sub_mode != 0) {
                if (dec.outcome != ReturnHomeOutcome::kEnterLanding ||
                    dec.has_intent || !dec.px4_takeover) {
                    return "步骤 " + std::to_string(i) +
                           ": 非 Offboard 必须停发意图并标记 px4_takeover";
                }
                guidance.EnterReturn(a.fence_cap);
                continue;
            }

            // 不变量 2：所有输出意图必须为有限值且 max_speed > 0
            if (dec.has_intent) {
                const auto& it = dec.intent;
                if (!std::isfinite(it.x) || !std::isfinite(it.y) ||
                    !std::isfinite(it.z) || !std::isfinite(it.max_speed_mps) ||
                    !std::isfinite(it.ff_vn_mps) ||
                    !std::isfinite(it.ff_ve_mps) || it.max_speed_mps <= 0.f) {
                    return "步骤 " + std::to_string(i) +
                           ": 返航意图出现非有限值或非正限速";
                }
                // 不变量 3：爬升段或进入到达半径内，水平前馈必须严格为 0
                const double dist = std::hypot(static_cast<double>(a.x),
                                               static_cast<double>(a.y));
                if ((guidance.InClimbPhase() || dist <= rcfg.arrival_radius_m) &&
                    (it.ff_vn_mps != 0.f || it.ff_ve_mps != 0.f)) {
                    return "步骤 " + std::to_string(i) +
                           ": 爬升段或到达半径内违规输出水平速度前馈";
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const ReturnAction& a) {
        std::ostringstream oss;
        oss << "Act(k=" << a.kind << ", x=" << a.x << ", y=" << a.y
            << ", z=" << a.z << ", dt=" << a.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("ReturnHomeGuidance 返航限速/前馈禁震荡/接管退让不变量",
                          pbt, gen, run, fmt);
}

}  // namespace
}  // namespace drone::state_machine
