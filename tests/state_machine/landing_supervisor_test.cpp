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

TEST(LandingSupervisorTest, DescentSpeedProfileIsMonotonicAndAlwaysPositive) {
    config::LandingConfig cfg;
    double prev = LandingSupervisor::ComputeDescentSpeed(-1.0, cfg);
    EXPECT_GE(prev, kLandingMinSpeedMps - 1e-9);
    for (double alt = 0.0; alt <= 10.0; alt += 0.1) {
        const double spd = LandingSupervisor::ComputeDescentSpeed(alt, cfg);
        EXPECT_GE(spd, kLandingMinSpeedMps - 1e-9);
        EXPECT_LE(spd, cfg.descend_speed_mps + 1e-9);
        EXPECT_GE(spd + 1e-9, prev);
        prev = spd;
    }
}

TEST(LandingSupervisorTest, NeverCommandsUpwardAndOvershootHandsOverDirectly) {
    ScopedLogMute mute;
    config::LandingConfig lcfg;
    config::RadarConfig rcfg;
    rcfg.enabled = true;
    rcfg.stale = std::chrono::milliseconds(200);
    FakeCommandSender sender;
    LandingSupervisor sup(lcfg, rcfg, std::chrono::milliseconds(500));
    sup.Enter(1000, /*has_command_sender=*/true, /*px4_takeover=*/false);
    ASSERT_TRUE(sup.InDescentPhase());

    // 高度 1.18m（略低于 1.20m，未超 0.05m 过冲容差）：目标 z 必须 >= local_z_m（只降不升）
    auto f1 = MakeAirborneLandingFlight(1100, -1.18f);
    f1.distance_m = 1.18f;
    LandingStepInput in1;
    in1.flight = &f1;
    in1.home_xy = common::Vec2Ned{0.0, 0.0};
    in1.base_z = 0.0;
    in1.command_sender = &sender;
    in1.now_ms = 1100;
    const auto d1 = sup.Step(in1);
    ASSERT_TRUE(d1.intent.has_value());
    EXPECT_GE(d1.intent->target_z, static_cast<double>(f1.local_z_m) - 1e-6);

    // 高度 1.05m（低于 1.20 - 0.05 = 1.15m 过冲）：直接退出 S13a 转 S13b
    auto f2 = MakeAirborneLandingFlight(1200, -1.05f);
    f2.distance_m = 1.05f;
    in1.flight = &f2;
    in1.now_ms = 1200;
    const auto d2 = sup.Step(in1);
    EXPECT_FALSE(d2.intent.has_value());
    EXPECT_FALSE(sup.InDescentPhase());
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

struct LandingStep {
    bool reenter = false;
    bool offboard = true;
    bool auto_land = false;
    bool armed = true;
    bool landed = false;
    bool local_valid = true;
    bool radar_valid = true;
    float local_z = -5.0f;
    float radar_agl = 5.0f;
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
            // 不变量 4：下发意图限速恒正且有限，非预归中下降阶段目标 z 只降不升
            if (dec.intent.has_value()) {
                if (!std::isfinite(dec.intent->target_z) ||
                    !std::isfinite(dec.intent->speed_limit_mps) ||
                    dec.intent->speed_limit_mps < kLandingMinSpeedMps - 1e-9) {
                    return "步骤 " + std::to_string(i) +
                           ": 降落意图出现非有限值或限速低于正下界";
                }
                if (was_descent &&
                    dec.intent->speed_limit_mps != 0.5 &&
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
