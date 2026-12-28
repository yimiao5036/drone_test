#include <chrono>
#include <cstdint>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "state_machine/takeoff_supervisor.h"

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

config::TakeoffConfig MakeTakeoffConfig() {
    config::TakeoffConfig c;
    c.height_m = 5.0;
    c.climb_rate_mps = 1.0;
    c.bootstrap_lead = std::chrono::milliseconds(500);
    c.mode_timeout = std::chrono::milliseconds(2000);
    c.arm_timeout = std::chrono::milliseconds(2000);
    c.height_timeout = std::chrono::milliseconds(15000);
    c.stable_time = std::chrono::milliseconds(500);
    c.z_tolerance_m = 0.3;
    c.xy_tolerance_m = 0.8;
    c.max_vz_mps = 0.3;
    return c;
}

common::FlightStateSnapshot MakeFlight(uint8_t mode, uint8_t sub, bool armed,
                                       bool landed, float z = 0.f) {
    common::FlightStateSnapshot f;
    f.connected = true;
    f.flight_mode = mode;
    f.flight_sub_mode = sub;
    f.armed = armed;
    f.landed_state_valid = true;
    f.landed = landed;
    f.local_position_valid = true;
    f.local_x_m = 0.0f;
    f.local_y_m = 0.0f;
    f.local_z_m = z;
    f.vz_mps = 0.0f;
    return f;
}

TEST(TakeoffSupervisorTest, NominalArmingAndClimbReachesGpsApproach) {
    ScopedLogMute mute;
    FakeCommandSender sender;
    TakeoffSupervisor sup(MakeTakeoffConfig());
    sup.BeginArming(1000, 0.f, 0.f, 0.f, &sender);

    TakeoffStepInput in;
    in.origin_x = 0.f;
    in.origin_y = 0.f;
    in.origin_z = 0.f;
    in.state_entered_ms = 1000;
    in.command_sender = &sender;

    // 1) bootstrap_lead 未满不发 176
    auto f = MakeFlight(4, 3, false, true, 0.f);
    in.flight = &f;
    in.now_ms = 1300;
    EXPECT_EQ(sup.StepArming(in).outcome, TakeoffOutcome::kContinue);
    EXPECT_EQ(sender.CallCount(), 0U);

    // 2) 满 500ms 发一次 176(Offboard)
    in.now_ms = 1500;
    EXPECT_EQ(sup.StepArming(in).outcome, TakeoffOutcome::kContinue);
    ASSERT_EQ(sender.CallCount(), 1U);
    EXPECT_EQ(sender.LastCommand(), 176U);
    EXPECT_EQ(sup.Stage(), TakeoffStage::kWaitOffboard);

    // 3) 实际 6/0 后发一次 400(ARM)
    f = MakeFlight(6, 0, false, true, 0.f);
    in.now_ms = 1600;
    EXPECT_EQ(sup.StepArming(in).outcome, TakeoffOutcome::kContinue);
    ASSERT_EQ(sender.CallCount(), 2U);
    EXPECT_EQ(sender.LastCommand(), 400U);
    EXPECT_FLOAT_EQ(sender.LastParams()[0], 1.f);

    // 4) 实际 armed+6/0 → 转 S4
    f = MakeFlight(6, 0, true, false, -0.5f);
    in.now_ms = 1700;
    EXPECT_EQ(sup.StepArming(in).outcome, TakeoffOutcome::kEnterTakeoff);

    // 5) S4 爬升过冲时撤除向上前馈，到达稳定满 500ms → 转 S5
    sup.BeginClimb(1700, 0.f);
    in.state_entered_ms = 1700;
    f = MakeFlight(6, 0, true, false, -5.8f);  // 向上过冲 0.8m
    const auto overshoot_cmd = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(overshoot_cmd.vz_feedforward, 0.f);
    EXPECT_FLOAT_EQ(overshoot_cmd.target_z, -5.0f);

    f = MakeFlight(6, 0, true, false, -5.0f);
    in.now_ms = 3000;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    in.now_ms = 3600;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kEnterGpsApproach);
}

TEST(TakeoffSupervisorTest, ArmRejectedReturnsPreflightFailedAndDisarmOnce) {
    ScopedLogMute mute;
    FakeCommandSender sender;
    TakeoffSupervisor sup(MakeTakeoffConfig());
    sup.BeginArming(1000, 0.f, 0.f, 0.f, &sender);

    TakeoffStepInput in;
    in.state_entered_ms = 1000;
    in.command_sender = &sender;

    auto f = MakeFlight(4, 3, false, true);
    in.flight = &f;
    in.now_ms = 1600;
    sup.StepArming(in);  // 发 176
    f = MakeFlight(6, 0, false, true);
    in.now_ms = 1700;
    sup.StepArming(in);  // 发 400

    sender.SimulateAck(400, 4, 1750);  // FAILED
    in.now_ms = 1800;
    const auto dec = sup.StepArming(in);
    EXPECT_EQ(dec.outcome, TakeoffOutcome::kAbortTakeoff);
    EXPECT_EQ(dec.reason, common::MissionAssignmentReason::kPreflightFailed);

    // 地面中止 DISARM 只发一次
    sup.SendGroundDisarmOnce(&sender);
    sup.SendGroundDisarmOnce(&sender);
    int disarm_count = 0;
    for (const auto& rec : sender.History()) {
        if (rec.command == 400U && rec.params[0] == 0.f) {
            ++disarm_count;
        }
    }
    EXPECT_EQ(disarm_count, 1);
}

// 回归（2026-12-28）：S4 爬升中局部位置失效时，ComputeClimbIntent 不得把
// climbing 误判为 false 而直接跳到 goal_z；应继续使用 z_cmd_ 斜坡目标与向上
// 前馈，StepClimb 斜坡照常推进；位置恢复有效后不产生回拉阶跃，只有位置
// 有效且进入/越过 handover 带后才回落到 goal_z。
TEST(TakeoffSupervisorTest, LocalPositionLossKeepsClimbRampTarget) {
    ScopedLogMute mute;
    FakeCommandSender sender;
    TakeoffSupervisor sup(MakeTakeoffConfig());
    sup.BeginClimb(1000, 0.f);

    TakeoffStepInput in;
    in.origin_x = 0.f;
    in.origin_y = 0.f;
    in.origin_z = 0.f;
    in.state_entered_ms = 1000;
    in.command_sender = &sender;

    // 以 0.5s 节拍正常爬升到 z_cmd_=-1.0m（目标高度 -5.0m，仍在爬升段）。
    auto f = MakeFlight(6, 0, true, false, 0.f);
    in.flight = &f;
    in.now_ms = 1000;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    f.local_z_m = -0.5f;
    in.now_ms = 1500;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    f.local_z_m = -1.0f;
    in.now_ms = 2000;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    ASSERT_FLOAT_EQ(sup.ClimbZCmd(), -1.0f);
    const auto mid_cmd = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(mid_cmd.target_z, -1.0f);
    EXPECT_FLOAT_EQ(mid_cmd.vz_feedforward, -1.0f);  // NED 负=向上

    // 1) 局部位置失效：目标保持 z_cmd_ 而非跳到 goal_z(-5m)；前馈仍向上。
    f.local_position_valid = false;
    const auto lost_cmd = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(lost_cmd.target_z, -1.0f)
        << "位置失效期间不得把 target_z 跳到 goal_z";
    EXPECT_FLOAT_EQ(lost_cmd.vz_feedforward, -1.0f)
        << "位置失效期间应保持向上爬升前馈（NED 负）";
    EXPECT_NE(lost_cmd.target_z, -5.0f);

    // 2) StepClimb 斜坡照常推进，失效期间目标继续跟随 z_cmd_。
    in.now_ms = 2500;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    EXPECT_FLOAT_EQ(sup.ClimbZCmd(), -1.5f);
    const auto lost_cmd2 = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(lost_cmd2.target_z, -1.5f);
    EXPECT_FLOAT_EQ(lost_cmd2.vz_feedforward, -1.0f);

    // 3) 位置恢复有效且仍在爬升段：目标 = 当前 z_cmd_，不出现跳向 goal 的回拉阶跃。
    f.local_position_valid = true;
    f.local_z_m = -1.5f;
    in.now_ms = 3000;
    EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    EXPECT_FLOAT_EQ(sup.ClimbZCmd(), -2.0f);
    const auto recovered_cmd = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(recovered_cmd.target_z, sup.ClimbZCmd());
    EXPECT_NEAR(recovered_cmd.target_z, -2.0f, 1e-5f);
    EXPECT_FLOAT_EQ(recovered_cmd.vz_feedforward, -1.0f);

    // 4) 位置有效但尚未进入 handover 带（goal+0.3=-4.7m，z=-4.6m）→ 仍爬升。
    f.local_z_m = -4.6f;
    const auto above_band = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(above_band.target_z, sup.ClimbZCmd());
    EXPECT_FLOAT_EQ(above_band.vz_feedforward, -1.0f);

    // 5) 位置有效且已到/越过 handover 带（z=-4.8m <= -4.7m）→ 回落 goal_z、撤前馈。
    f.local_z_m = -4.8f;
    const auto band_cmd = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(band_cmd.target_z, -5.0f);
    EXPECT_FLOAT_EQ(band_cmd.vz_feedforward, 0.f);

    // 6) 位置持续失效直至斜坡自身走完到 goal_z：目标保持 goal_z，且必须
    // 撤除向上前馈，不能在无法确认到达高度时持续顶高。
    f.local_position_valid = false;
    for (uint64_t now = 3500; now <= 6000; now += 500) {
        in.now_ms = now;
        EXPECT_EQ(sup.StepClimb(in).outcome, TakeoffOutcome::kContinue);
    }
    ASSERT_FLOAT_EQ(sup.ClimbZCmd(), -5.0f);
    const auto ramp_done_cmd = sup.ComputeClimbIntent(f, 0.f);
    EXPECT_FLOAT_EQ(ramp_done_cmd.target_z, -5.0f);
    EXPECT_FLOAT_EQ(ramp_done_cmd.vz_feedforward, 0.f)
        << "斜坡已到 goal_z 后不得因位置无效而保留向上前馈";
}

struct TakeoffAction {
    bool in_climb = false;
    bool offboard = true;
    bool armed = false;
    bool landed = true;
    float z = 0.f;
    uint64_t dt_ms = 150;
};

TEST(TakeoffSupervisorPbt, SingleShotCommandsAndNoAirborneDisarmInvariants) {
    ScopedLogMute mute;
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 25;
    cfg.max_steps = 90;
    cfg.base_seed = 0x53040001ULL;

    auto gen = [](std::mt19937_64& rng) -> TakeoffAction {
        std::bernoulli_distribution med_d(0.6);
        std::uniform_real_distribution<float> z_d(-8.0f, 0.5f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 600);
        TakeoffAction a;
        a.offboard = med_d(rng);
        a.armed = med_d(rng);
        a.landed = !a.armed || med_d(rng);
        a.z = z_d(rng);
        a.dt_ms = dt_d(rng);
        return a;
    };

    auto run = [](const std::vector<TakeoffAction>& actions)
        -> std::optional<std::string> {
        const auto tcfg = MakeTakeoffConfig();
        FakeCommandSender sender;
        TakeoffSupervisor sup(tcfg);
        uint64_t now_ms = 1000;
        uint64_t entered_ms = now_ms;
        bool in_climb = false;
        sup.BeginArming(now_ms, 0.f, 0.f, 0.f, &sender);

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;
            auto f = MakeFlight(a.offboard ? 6 : 4, a.offboard ? 0 : 3,
                                a.armed, a.landed, a.z);
            TakeoffStepInput in;
            in.flight = &f;
            in.origin_x = 0.f;
            in.origin_y = 0.f;
            in.origin_z = 0.f;
            in.state_entered_ms = entered_ms;
            in.command_sender = &sender;
            in.now_ms = now_ms;

            if (!in_climb) {
                const auto dec = sup.StepArming(in);
                if (dec.outcome == TakeoffOutcome::kEnterTakeoff) {
                    in_climb = true;
                    entered_ms = now_ms;
                    sup.BeginClimb(now_ms, 0.f);
                } else if (dec.outcome == TakeoffOutcome::kAbortTakeoff) {
                    break;
                }
            } else {
                const float prev_z_cmd = sup.ClimbZCmd();
                const auto dec = sup.StepClimb(in);
                // 不变量：爬升 z 目标单调向上（NED z 单调不增）且绝不越过 goal_z
                if (sup.ClimbZCmd() > prev_z_cmd + 1e-5f ||
                    sup.ClimbZCmd() < static_cast<float>(-tcfg.height_m) - 1e-5f) {
                    return "步骤 " + std::to_string(i) + ": 爬升 z_cmd 非单调或越界";
                }
                const auto intent = sup.ComputeClimbIntent(f, 0.f);
                // 不变量：过冲时绝不再给向上前馈（vz_feedforward 必须为 0）
                if (f.local_z_m <= static_cast<float>(-tcfg.height_m) &&
                    intent.vz_feedforward != 0.f) {
                    return "步骤 " + std::to_string(i) +
                           ": 爬升过冲仍保留向上前馈";
                }
                if (dec.outcome != TakeoffOutcome::kContinue) {
                    break;
                }
            }

            // 不变量：单次起飞 176 最多 1 次、400 ARM 最多 1 次、Step 内部 400 DISARM 恒为 0
            int mode_cnt = 0;
            int arm_cnt = 0;
            int disarm_cnt = 0;
            for (const auto& rec : sender.History()) {
                if (rec.command == 176U) ++mode_cnt;
                if (rec.command == 400U && rec.params[0] > 0.5f) ++arm_cnt;
                if (rec.command == 400U && rec.params[0] < 0.5f) ++disarm_cnt;
            }
            if (mode_cnt > 1 || arm_cnt > 1 || disarm_cnt > 0) {
                return "步骤 " + std::to_string(i) +
                       ": 起飞命令计数违背不变量 mode=" +
                       std::to_string(mode_cnt) + " arm=" +
                       std::to_string(arm_cnt) + " disarm=" +
                       std::to_string(disarm_cnt);
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const TakeoffAction& a) {
        std::ostringstream oss;
        oss << "Step(off=" << a.offboard << ", arm=" << a.armed
            << ", lnd=" << a.landed << ", z=" << a.z << ", dt=" << a.dt_ms
            << ")";
        return oss.str();
    };

    CheckStatefulProperty("TakeoffSupervisor 单次命令/禁空中DISARM/防过冲不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
