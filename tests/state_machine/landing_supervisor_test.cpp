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

#include "state_machine/landing_supervisor.h"

#include "../common/property_test.h"
#include "../communication/fake_command_sender.h"

namespace {

using namespace drone;
using namespace drone::state_machine;
using drone::test::CheckStatefulProperty;
using drone::test::FakeCommandSender;
using drone::test::PbtConfig;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

common::FlightStateSnapshot MakeAirborneLandingFlight(uint64_t now_ms,
                                                      float local_z_m,
                                                      float vz_mps = 0.0f) {
    common::FlightStateSnapshot f;
    f.connected = true;
    f.armed = true;
    f.flight_mode = 6;
    f.flight_sub_mode = 0;
    f.landed_state_valid = true;
    f.landed = false;
    f.attitude_valid = true;
    f.yaw_rad = 0.5f;  // ~28.65 deg
    f.local_position_valid = true;
    f.local_x_m = 0.1f;
    f.local_y_m = 0.1f;
    f.local_z_m = local_z_m;
    f.vx_mps = 0.05f;
    f.vy_mps = 0.05f;
    f.vz_mps = vz_mps;
    f.takeoff_ref_valid = true;
    f.takeoff_ref_local_z_m = 0.0f;
    f.distance_valid = true;
    f.distance_time_valid = true;
    f.distance_time_ms = now_ms;
    f.distance_orientation = common::kDistanceOrientationDownward;
    f.distance_m = std::max(0.2f, -local_z_m);
    f.distance_min_m = 0.1f;
    f.distance_max_m = 8.0f;
    f.distance_signal_quality = 90;
    return f;
}

TEST(LandingSupervisorTest, DescentSpeedProfileIsLinearMonotonicAndAlwaysPositive) {
    config::LandingConfig cfg;  // 默认 5.0m 交接 / 7.0m 起点 / 1.0→0.25 m/s 线性减速
    EXPECT_DOUBLE_EQ(LandingSupervisor::ComputeDescentSpeed(10.0, cfg), 1.0);
    EXPECT_DOUBLE_EQ(LandingSupervisor::ComputeDescentSpeed(7.0, cfg), 1.0);
    EXPECT_NEAR(LandingSupervisor::ComputeDescentSpeed(6.5, cfg), 0.8125, 1e-9);
    EXPECT_NEAR(LandingSupervisor::ComputeDescentSpeed(6.0, cfg), 0.625, 1e-9);
    EXPECT_NEAR(LandingSupervisor::ComputeDescentSpeed(5.5, cfg), 0.4375, 1e-9);
    EXPECT_DOUBLE_EQ(LandingSupervisor::ComputeDescentSpeed(5.0, cfg), 0.25);
    EXPECT_DOUBLE_EQ(LandingSupervisor::ComputeDescentSpeed(3.0, cfg), 0.25);

    double prev = LandingSupervisor::ComputeDescentSpeed(-1.0, cfg);
    EXPECT_GE(prev, kLandingMinSpeedMps - 1e-9);
    for (double alt = 0.0; alt <= 12.0; alt += 0.1) {
        const double spd = LandingSupervisor::ComputeDescentSpeed(alt, cfg);
        EXPECT_GE(spd, kLandingMinSpeedMps - 1e-9);
        EXPECT_LE(spd, cfg.descend_speed_mps + 1e-9);
        EXPECT_GE(spd + 1e-9, prev);
        prev = spd;
    }
}

TEST(LandingSupervisorTest, BelowFiveMetersHandsOverDirectlyToAutoLand) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;  // descend_target_ag_m=5.0m
    config::RadarConfig rcfg;
    rcfg.enabled = false;
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, /*has_command_sender=*/true, /*px4_takeover=*/false);
    ASSERT_TRUE(sup.InDescentPhase());

    // 入口相对高度 4.6m <= 5.0m 且垂速平稳：首拍直接退出 S13a 并下发 AUTO.LAND(4/6)
    auto f = MakeAirborneLandingFlight(1100, -4.6f, 0.05f);
    LandingStepInput in;
    in.flight = &f;
    in.home_xy = common::Vec2Ned{0.0, 0.0};
    in.base_z = 0.0;
    in.command_sender = &sender;
    in.now_ms = 1100;
    sup.Step(in);
    EXPECT_FALSE(sup.InDescentPhase());
    ASSERT_EQ(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);
    EXPECT_FLOAT_EQ(sender.History().back().params[1], 4.0f);
    EXPECT_FLOAT_EQ(sender.History().back().params[2], 6.0f);
}

TEST(LandingSupervisorTest,
     AboveFiveMetersDescendsOnHomeVerticalLineLocksYawAndRamps) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;  // 5.0m / 7.0m / 1.0→0.25 m/s / vz<=0.3
    config::RadarConfig rcfg;
    rcfg.enabled = false;
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, true, false);

    // 在 (0.20, -0.10, -9.0m) 航向 0.5 rad 进入 S13，Home 在 (0, 0)：
    // 已在 Home 垂直线允许半径 0.40m 内，直接在 Home 点 (0, 0) 正上方垂直下降。
    auto f1 = MakeAirborneLandingFlight(1100, -9.0f, 0.0f);
    f1.local_x_m = 0.20f;
    f1.local_y_m = -0.10f;
    f1.yaw_rad = 0.5f;
    LandingStepInput in;
    in.flight = &f1;
    in.home_xy = common::Vec2Ned{0.0, 0.0};
    in.base_z = 0.0;
    in.command_sender = &sender;
    in.now_ms = 1100;
    const auto d1 = sup.Step(in);
    ASSERT_TRUE(d1.intent.has_value());
    EXPECT_NEAR(d1.intent->home_xy.north_m, 0.0f, 1e-4f)
        << "S13a 水平目标必须是 Home 点(0,0) 而非进入时刻的当前位置";
    EXPECT_NEAR(d1.intent->home_xy.east_m, 0.0f, 1e-4f);
    EXPECT_TRUE(d1.intent->yaw_valid);
    EXPECT_NEAR(d1.intent->yaw_deg, 0.5 * 180.0 / 3.14159265358979323846, 0.1);
    EXPECT_NEAR(d1.intent->target_z, -5.0, 1e-4);
    EXPECT_DOUBLE_EQ(d1.intent->speed_limit_mps, 1.0);
    EXPECT_EQ(sender.CallCount(), 0U);

    // 降到 6.0m（线性减速带中点）：速度线性降至 0.625 m/s，水平目标仍是 Home(0,0)
    auto f2 = MakeAirborneLandingFlight(1200, -6.0f, 0.7f);
    f2.local_x_m = 0.15f;
    f2.local_y_m = -0.05f;
    f2.yaw_rad = 0.6f;
    in.flight = &f2;
    in.now_ms = 1200;
    const auto d2 = sup.Step(in);
    ASSERT_TRUE(d2.intent.has_value());
    EXPECT_NEAR(d2.intent->home_xy.north_m, 0.0f, 1e-4f);
    EXPECT_NEAR(d2.intent->home_xy.east_m, 0.0f, 1e-4f);
    EXPECT_NEAR(d2.intent->speed_limit_mps, 0.625, 1e-4);
    EXPECT_EQ(sender.CallCount(), 0U);

    // 刚到 5.0m 但垂速仍有 0.8 m/s（> 0.3）：不得带着高速切 AUTO.LAND！
    auto f3 = MakeAirborneLandingFlight(1300, -5.0f, 0.8f);
    f3.local_x_m = 0.15f;
    f3.local_y_m = -0.05f;
    in.flight = &f3;
    in.now_ms = 1300;
    const auto d3 = sup.Step(in);
    ASSERT_TRUE(d3.intent.has_value());
    EXPECT_TRUE(sup.InDescentPhase());
    EXPECT_DOUBLE_EQ(d3.intent->speed_limit_mps, 0.25);
    EXPECT_EQ(sender.CallCount(), 0U);

    // 垂速收敛到 0.20 m/s（≤ 0.3）并保持满 200ms → 切 PX4 AUTO.LAND(4/6)
    auto f4 = MakeAirborneLandingFlight(1400, -5.0f, 0.2f);
    f4.local_x_m = 0.15f;
    f4.local_y_m = -0.05f;
    in.flight = &f4;
    in.now_ms = 1400;
    sup.Step(in);
    EXPECT_TRUE(sup.InDescentPhase());

    f4.distance_time_ms = 1650;
    in.now_ms = 1650;
    sup.Step(in);
    EXPECT_FALSE(sup.InDescentPhase());
    ASSERT_EQ(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);
}

TEST(LandingSupervisorTest,
     HorizontalOffsetHoldsAltitudeAndCentersOnHomeBeforeDescending) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;  // handover_horizontal_m=0.40m
    config::RadarConfig rcfg;
    rcfg.enabled = false;
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, true, false);
    LandingStepInput in;
    in.home_xy = common::Vec2Ned{0.0, 0.0};
    in.base_z = 0.0;
    in.command_sender = &sender;

    // 1) 8.0m 高空但水平偏离 Home 0.92m（>0.40m）：先保持当前高度、慢速归位到 Home，
    //    绝不在未到达 Home 垂直线时开始下降。
    auto f1 = MakeAirborneLandingFlight(1100, -8.0f, 0.0f);
    f1.local_x_m = 0.85f;
    f1.local_y_m = -0.35f;
    in.flight = &f1;
    in.now_ms = 1100;
    const auto d1 = sup.Step(in);
    ASSERT_TRUE(d1.intent.has_value());
    EXPECT_NEAR(d1.intent->home_xy.north_m, 0.0f, 1e-4f)
        << "归位目标必须是 Home 点而不是进入时的偏移位置";
    EXPECT_NEAR(d1.intent->home_xy.east_m, 0.0f, 1e-4f);
    EXPECT_NEAR(d1.intent->target_z, -8.0, 1e-4)
        << "水平未到位前必须保持当前高度，不得斜降";
    EXPECT_DOUBLE_EQ(d1.intent->speed_limit_mps, 0.25)
        << "归位阶段交叉限速取交接末端慢速 0.25m/s";
    EXPECT_TRUE(sup.InDescentPhase());
    EXPECT_EQ(sender.CallCount(), 0U);

    // 2) 水平逼近但仍差 0.50m（>0.40m）：仍然保持高度不下降。
    auto f2 = MakeAirborneLandingFlight(1200, -8.0f, 0.0f);
    f2.local_x_m = 0.50f;
    f2.local_y_m = 0.0f;
    in.flight = &f2;
    in.now_ms = 1200;
    const auto d2 = sup.Step(in);
    ASSERT_TRUE(d2.intent.has_value());
    EXPECT_NEAR(d2.intent->target_z, -8.0, 1e-4);

    // 3) 水平进入 Home 垂直线 0.20m（≤0.40m）：立即恢复按高度线性限速下降。
    auto f3 = MakeAirborneLandingFlight(1300, -8.0f, 0.0f);
    f3.local_x_m = 0.20f;
    f3.local_y_m = 0.0f;
    in.flight = &f3;
    in.now_ms = 1300;
    const auto d3 = sup.Step(in);
    ASSERT_TRUE(d3.intent.has_value());
    EXPECT_NEAR(d3.intent->target_z, -5.0, 1e-4);
    EXPECT_DOUBLE_EQ(d3.intent->speed_limit_mps, 1.0);

    // 4) 入口高度已 ≤5m 但水平偏移 0.92m：不得直接切 AUTO.LAND，先保持在当前高度归位；
    //    归位进入 0.40m 并保持满 200ms 后才交 PX4 AUTO.LAND。
    sup.Enter(2000, true, false);
    auto f4 = MakeAirborneLandingFlight(2100, -5.0f, 0.0f);
    f4.local_x_m = 0.85f;
    f4.local_y_m = -0.35f;
    in.flight = &f4;
    in.now_ms = 2100;
    const auto d4 = sup.Step(in);
    ASSERT_TRUE(d4.intent.has_value());
    EXPECT_NEAR(d4.intent->target_z, -5.0, 1e-4);
    EXPECT_EQ(sender.CallCount(), 0U)
        << "水平未到 Home 垂直线允许半径内不得直接切 AUTO.LAND";

    auto f5 = MakeAirborneLandingFlight(2200, -5.0f, 0.1f);
    f5.local_x_m = 0.15f;
    f5.local_y_m = 0.0f;
    in.flight = &f5;
    in.now_ms = 2200;
    sup.Step(in);
    EXPECT_EQ(sender.CallCount(), 0U);
    in.now_ms = 2400;
    f5.distance_time_ms = 2400;
    sup.Step(in);
    EXPECT_FALSE(sup.InDescentPhase());
    ASSERT_EQ(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);
}

TEST(LandingSupervisorTest, NeverCommandsUpwardAndOvershootHandsOverDirectly) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;  // 5.0m 交接
    config::RadarConfig rcfg;
    rcfg.enabled = true;
    rcfg.stale = std::chrono::milliseconds(200);
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, /*has_command_sender=*/true, /*px4_takeover=*/false);
    ASSERT_TRUE(sup.InDescentPhase());

    // 先从 6.0m 进入 S13a（>5.0m）
    auto f0 = MakeAirborneLandingFlight(1050, -6.0f, 0.5f);
    f0.distance_m = 6.0f;
    LandingStepInput in;
    in.flight = &f0;
    in.home_xy = common::Vec2Ned{0.0, 0.0};
    in.base_z = 0.0;
    in.command_sender = &sender;
    in.now_ms = 1050;
    ASSERT_TRUE(sup.Step(in).intent.has_value());

    // 高度 4.98m（略低于 5.00m，垂速未收敛）：目标 z 必须 >= local_z_m（只降不升）
    auto f1 = MakeAirborneLandingFlight(1100, -4.98f, 0.5f);
    f1.distance_m = 4.98f;
    in.flight = &f1;
    in.now_ms = 1100;
    const auto d1 = sup.Step(in);
    ASSERT_TRUE(d1.intent.has_value());
    EXPECT_GE(d1.intent->target_z, static_cast<double>(f1.local_z_m) - 1e-6);

    // 高度 4.80m（低于 5.00 - 0.05 = 4.95m 过冲）且垂速收敛：直接退出 S13a 转 S13b 发 AUTO.LAND
    auto f2 = MakeAirborneLandingFlight(1200, -4.80f, 0.1f);
    f2.distance_m = 4.80f;
    in.flight = &f2;
    in.now_ms = 1200;
    sup.Step(in);
    EXPECT_FALSE(sup.InDescentPhase());
    ASSERT_GE(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);
}

TEST(LandingSupervisorTest, TouchdownInS13aHandsOverAutoLandAndNeverDisarms) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;
    config::RadarConfig rcfg;
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(300));
    sup.Enter(1000, true, false);

    // 意外在 S13a 仍 Offboard+armed 时直接报 landed=true：退 S13a 并切 AUTO.LAND(176)，绝不发 400
    auto landed = MakeAirborneLandingFlight(1100, -0.1f);
    landed.landed = true;
    LandingStepInput in;
    in.flight = &landed;
    in.home_xy = common::Vec2Ned{0.0, 0.0};
    in.base_z = 0.0;
    in.command_sender = &sender;
    in.now_ms = 1100;
    const auto d1 = sup.Step(in);
    EXPECT_FALSE(d1.transition_to_disarmed);
    EXPECT_FALSE(d1.intent.has_value());
    EXPECT_FALSE(sup.InDescentPhase());
    ASSERT_GE(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);

    // PX4 自主上锁后（landed && !armed）：通知主状态机收口 S14
    landed.armed = false;
    in.now_ms = 3200;
    const auto d2 = sup.Step(in);
    EXPECT_TRUE(d2.transition_to_disarmed);
    for (const auto& rec : sender.History()) {
        EXPECT_NE(rec.command, 400U) << "S13 降落段绝不允许主动发送 DISARM(400)";
    }
}

TEST(LandingSupervisorTest, RadarAcquireHoldIsWallClock500ms) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;
    config::RadarConfig rcfg;
    rcfg.enabled = true;
    rcfg.stale = std::chrono::milliseconds(200);
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, /*has_command_sender=*/true, /*px4_takeover=*/false);

    const auto step = [&](uint64_t now_ms, float radar_agl, bool radar_valid) {
        auto f = MakeAirborneLandingFlight(now_ms, -8.0f, 0.0f);
        f.distance_m = radar_agl;
        f.distance_valid = radar_valid;
        f.distance_time_ms = now_ms;
        LandingStepInput in;
        in.flight = &f;
        in.home_xy = common::Vec2Ned{0.0, 0.0};
        in.base_z = 0.0;
        in.command_sender = &sender;
        in.now_ms = now_ms;
        return sup.Step(in);
    };

    // 雷达 6.0m 落入 (5.0, 7.5] 迟滞带：未满 500ms 仍用 EKF（8m → target_z -5m）。
    auto d0 = step(1000, 6.0f, true);
    ASSERT_TRUE(d0.intent.has_value());
    EXPECT_NEAR(d0.intent->target_z, -5.0, 1e-6);
    auto d1 = step(1499, 6.0f, true);
    ASSERT_TRUE(d1.intent.has_value());
    EXPECT_NEAR(d1.intent->target_z, -5.0, 1e-6)
        << "499ms 未满锁定保持时间，不得提前切雷达";

    // 满 500ms 当拍锁定：雷达 AGL 6m → target_z = -8 + (6-5) = -7m。
    auto d2 = step(1500, 6.0f, true);
    ASSERT_TRUE(d2.intent.has_value());
    EXPECT_NEAR(d2.intent->target_z, -7.0, 1e-6)
        << "500ms 边界当拍应已锁定雷达";
    EXPECT_TRUE(sup.InDescentPhase());
}

TEST(LandingSupervisorTest, RadarReleaseHoldIsWallClock500ms) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;
    config::RadarConfig rcfg;
    rcfg.enabled = true;
    rcfg.stale = std::chrono::milliseconds(200);
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, /*has_command_sender=*/true, /*px4_takeover=*/false);

    const auto step = [&](uint64_t now_ms, float radar_agl, bool radar_valid) {
        auto f = MakeAirborneLandingFlight(now_ms, -8.0f, 0.0f);
        f.distance_m = radar_agl;
        f.distance_valid = radar_valid;
        f.distance_time_ms = now_ms;
        LandingStepInput in;
        in.flight = &f;
        in.home_xy = common::Vec2Ned{0.0, 0.0};
        in.base_z = 0.0;
        in.command_sender = &sender;
        in.now_ms = now_ms;
        return sup.Step(in);
    };

    // 先用 5.5m 走满 500ms 锁定（5.5 > 5.0 不会进入 5m 交接，且 > 5.15 交段容差）。
    auto d0 = step(1000, 5.5f, true);
    ASSERT_TRUE(d0.intent.has_value());
    EXPECT_NEAR(d0.intent->target_z, -5.0, 1e-6);
    auto d1 = step(1500, 5.5f, true);
    ASSERT_TRUE(d1.intent.has_value());
    EXPECT_NEAR(d1.intent->target_z, -7.5, 1e-6);
    ASSERT_TRUE(sup.InDescentPhase());

    // 雷达丢失后 500ms 内保持上次雷达 AGL（沿 EKF 高度变化补偿）：499ms 仍为雷达高度。
    auto lost0 = step(1501, 5.5f, false);
    ASSERT_TRUE(lost0.intent.has_value());
    EXPECT_NEAR(lost0.intent->target_z, -7.5, 1e-6);
    auto lost1 = step(2000, 5.5f, false);
    ASSERT_TRUE(lost1.intent.has_value());
    EXPECT_NEAR(lost1.intent->target_z, -7.5, 1e-6)
        << "丢雷达 499ms 未满释放保持时间，不得提前退 EKF";

    // 满 500ms 释放：退回 EKF 8m → target_z=-5m。
    auto released = step(2001, 5.5f, false);
    ASSERT_TRUE(released.intent.has_value());
    EXPECT_NEAR(released.intent->target_z, -5.0, 1e-6)
        << "丢雷达满 500ms 应退回 EKF 高度源";
    EXPECT_TRUE(sup.InDescentPhase());
}

TEST(LandingSupervisorTest, IntentUnusableTimeoutIsWallClock1000ms) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;
    config::RadarConfig rcfg;
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, /*has_command_sender=*/true, /*px4_takeover=*/false);

    const auto step_unusable = [&](uint64_t now_ms) {
        auto f = MakeAirborneLandingFlight(now_ms, -8.0f, 0.0f);
        f.local_position_valid = false;  // 局部位置不可用 → ComputeGeometry 失败
        LandingStepInput in;
        in.flight = &f;
        in.home_xy = common::Vec2Ned{0.0, 0.0};
        in.base_z = 0.0;
        in.command_sender = &sender;
        in.now_ms = now_ms;
        return sup.Step(in);
    };

    auto d0 = step_unusable(1000);
    EXPECT_FALSE(d0.intent.has_value());
    EXPECT_TRUE(sup.InDescentPhase());
    auto d1 = step_unusable(1999);
    EXPECT_FALSE(d1.intent.has_value());
    EXPECT_TRUE(sup.InDescentPhase())
        << "下降意图不可用 999ms 未满 1000ms 门限，不得提前交 PX4";

    // 满 1000ms 当拍提前交 PX4 AUTO.LAND(176)，结束 S13a。
    auto d2 = step_unusable(2000);
    EXPECT_FALSE(d2.intent.has_value());
    EXPECT_FALSE(sup.InDescentPhase());
    ASSERT_GE(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);
}

struct LandingStep {
    bool reenter = false;
    bool offboard = true;
    bool auto_land = false;
    bool armed = true;
    bool landed = false;
    bool local_valid = true;
    bool radar_valid = true;
    float local_z = -8.0f;
    float radar_agl = 8.0f;
    float horiz_err = 0.2f;
    float speed = 0.1f;
    bool ack_auto_land = false;
    uint64_t dt_ms = 100;
};

TEST(LandingSupervisorPbt, NeverSendsDisarmAndRespectsDescendOnlySafetyInvariants) {
    ScopedLogMute mute;
    PbtConfig cfg;
    cfg.trials = 180;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0x513B0001ULL;

    auto gen = [](std::mt19937_64& rng) -> LandingStep {
        std::bernoulli_distribution small_d(0.08);
        std::bernoulli_distribution med_d(0.75);
        std::uniform_real_distribution<float> z_d(-12.0f, -0.1f);
        std::uniform_real_distribution<float> r_d(0.2f, 9.0f);
        std::uniform_real_distribution<float> h_d(0.0f, 2.0f);
        std::uniform_real_distribution<float> v_d(0.0f, 1.0f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 600);
        LandingStep s;
        s.reenter = small_d(rng);
        s.offboard = med_d(rng);
        s.auto_land = !s.offboard && med_d(rng);
        s.armed = !small_d(rng);
        s.landed = small_d(rng);
        s.local_valid = !small_d(rng);
        s.radar_valid = med_d(rng);
        s.local_z = z_d(rng);
        s.radar_agl = r_d(rng);
        s.horiz_err = h_d(rng);
        s.speed = v_d(rng);
        s.ack_auto_land = small_d(rng);
        s.dt_ms = dt_d(rng);
        return s;
    };

    auto run = [](const std::vector<LandingStep>& steps)
        -> std::optional<std::string> {
        config::LandingConfig lcfg;
        config::RadarConfig rcfg;
        rcfg.enabled = true;
        rcfg.stale = std::chrono::milliseconds(200);
        FakeCommandSender sender;
        LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(400));
        uint64_t now_ms = 5000;
        sup.Enter(now_ms, true, false);

        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& s = steps[i];
            now_ms += s.dt_ms;
            if (s.reenter) {
                sup.Enter(now_ms, true, false);
                continue;
            }
            if (s.ack_auto_land) {
                sender.SimulateAck(176, 0, now_ms);
            }
            auto f = MakeAirborneLandingFlight(now_ms, s.local_z, 0.1f);
            f.armed = s.armed;
            f.landed_state_valid = true;
            f.landed = s.landed;
            f.local_position_valid = s.local_valid;
            f.local_x_m = s.horiz_err;
            f.local_y_m = 0.0f;
            f.vx_mps = s.speed;
            f.vy_mps = 0.0f;
            f.flight_mode = s.offboard ? 6 : (s.auto_land ? 4 : 3);
            f.flight_sub_mode = s.offboard ? 0 : (s.auto_land ? 6 : 0);
            f.distance_valid = s.radar_valid;
            f.distance_m = s.radar_agl;

            const bool was_descent = sup.InDescentPhase();
            LandingStepInput in;
            in.flight = &f;
            in.home_xy = common::Vec2Ned{0.0, 0.0};
            in.base_z = 0.0;
            in.home_inside_fence = true;
            in.command_sender = &sender;
            in.now_ms = now_ms;
            const auto dec = sup.Step(in);

            // 不变量 1（最高红线）：绝不发送 MAV_CMD_COMPONENT_ARM_DISARM(400)
            for (const auto& rec : sender.History()) {
                if (rec.command == 400U) {
                    return "步骤 " + std::to_string(i) +
                           ": S13 降落段违规发送了 DISARM(400)";
                }
            }
            // 不变量 2：仅当 landed && !armed 才允许收口 S14
            if (dec.transition_to_disarmed && (!s.landed || s.armed)) {
                return "步骤 " + std::to_string(i) +
                       ": 非 landed+disarmed 态返回了 transition_to_disarmed";
            }
            // 不变量 3：已落地/已确认交段/已接管后不得再输出下降或保持意图
            if ((s.landed || sup.HandoverConfirmed() || sup.Takeover()) &&
                dec.intent.has_value()) {
                return "步骤 " + std::to_string(i) +
                       ": landed/已确认交段/已接管后仍输出了位置意图";
            }
            // 不变量 4：下发意图限速恒正且有限，S13a 下降目标 z 严格只降不升
            if (dec.intent.has_value()) {
                if (!std::isfinite(dec.intent->target_z) ||
                    !std::isfinite(dec.intent->speed_limit_mps) ||
                    dec.intent->speed_limit_mps < kLandingMinSpeedMps - 1e-9) {
                    return "步骤 " + std::to_string(i) +
                           ": 降落意图出现非有限值或限速低于正下界";
                }
                if (was_descent &&
                    dec.intent->target_z <
                        static_cast<double>(f.local_z_m) - 1e-6) {
                    return "步骤 " + std::to_string(i) +
                           ": S13a 下降目标向上抬升（违反只降不升）";
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const LandingStep& s) {
        std::ostringstream oss;
        oss << (s.reenter ? "ReEnter" : "Step") << "(off=" << s.offboard
            << ", land=" << s.auto_land << ", arm=" << s.armed
            << ", lnd=" << s.landed << ", z=" << s.local_z
            << ", r=" << s.radar_agl << ", dt=" << s.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("LandingSupervisor S13 安全红线与只降不升不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
