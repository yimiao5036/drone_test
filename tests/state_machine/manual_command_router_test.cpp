/**
 * @file manual_command_router_test.cpp
 * @brief 65020 人工指令路由与 PX4 246 重启等待独立模块（ManualCommandRouter）
 *        0ms 单元测试 + Stateful PBT。
 */
#include <chrono>
#include <cstdint>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "state_machine/manual_command_router.h"

#include "../common/property_test.h"
#include "../communication/fake_command_sender.h"

namespace drone::state_machine {
namespace {

using namespace std::chrono_literals;
using drone::test::CheckStatefulProperty;
using drone::test::FakeCommandSender;
using drone::test::PbtConfig;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

config::MissionConfig MakeMissionConfig() {
    config::MissionConfig cfg;
    cfg.reset_reboot_px4 = true;
    cfg.reboot_timeout = 10000ms;
    cfg.reboot_retry = 3;
    cfg.reboot_min_interval = 5000ms;
    return cfg;
}

common::MissionCommand MakeCmd(uint32_t id, common::MissionCommandType type,
                               uint8_t ver = 1) {
    common::MissionCommand c;
    c.protocol_version = ver;
    c.command_id = id;
    c.type = type;
    c.received_ms = 1000;
    return c;
}

common::FlightStateSnapshot MakeGroundFlight(bool armed = false,
                                             bool landed = true,
                                             bool connected = true) {
    common::FlightStateSnapshot f;
    f.connected = connected;
    f.armed = armed;
    f.landed_state_valid = true;
    f.landed = landed;
    return f;
}

TEST(ManualCommandRouterTest, ReturnHomeRoutingDeduplicationAndDeferredAck) {
    ScopedLogMute mute;
    ManualCommandRouter router(MakeMissionConfig());

    // 地面态拒执不占幂等槽位
    ManualCommandInput in;
    in.command = MakeCmd(42, common::MissionCommandType::kReturnHome);
    in.state = common::MissionState::kReady;
    auto d1 = router.RouteCommand(in);
    EXPECT_EQ(d1.action, ManualCommandAction::kReplyAckOnly);
    EXPECT_EQ(d1.ack_result, common::MissionCommandResult::kRejected);
    EXPECT_EQ(d1.ack_reason, common::MissionCommandReason::kNotAirborne);
    EXPECT_EQ(router.LastExecutedCommandId(), 0U);

    // 同一 command_id=42 在 S5 空中态应成功受理，并登记延迟回执
    in.state = common::MissionState::kGpsApproach;
    auto d2 = router.RouteCommand(in);
    EXPECT_EQ(d2.action, ManualCommandAction::kAbortAirborneToReturn);
    EXPECT_EQ(d2.ack_result, common::MissionCommandResult::kAccepted);
    EXPECT_EQ(router.LastExecutedCommandId(), 42U);
    EXPECT_TRUE(router.HasDeferredReturnAck());

    // 重发 command_id=42 判重复
    auto d3 = router.RouteCommand(in);
    EXPECT_EQ(d3.action, ManualCommandAction::kReplyAckOnly);
    EXPECT_EQ(d3.ack_reason, common::MissionCommandReason::kDuplicateCommand);

    // S14 取出延迟回执
    auto deferred = router.TakeDeferredReturnAck();
    ASSERT_TRUE(deferred.has_value());
    EXPECT_EQ(deferred->command_id, 42U);
    EXPECT_FALSE(router.HasDeferredReturnAck());
}

TEST(ManualCommandRouterTest, ResetStateGroundGateAndPx4RebootLifecycle) {
    ScopedLogMute mute;
    ManualCommandRouter router(MakeMissionConfig());
    FakeCommandSender sender;

    auto armed_f = MakeGroundFlight(true, true, true);
    ManualCommandInput in;
    in.command = MakeCmd(10, common::MissionCommandType::kResetState);
    in.state = common::MissionState::kDisarmed;
    in.now_ms = 2000;
    in.flight = &armed_f;
    in.command_sender_bound = true;

    // 解锁态必须拒绝
    auto d_arm = router.RouteCommand(in);
    EXPECT_EQ(d_arm.ack_result, common::MissionCommandResult::kRejected);
    EXPECT_EQ(d_arm.ack_reason, common::MissionCommandReason::kNotOnGround);

    // 地面未解锁放行并进入 246 重启等待
    auto ground_f = MakeGroundFlight(false, true, true);
    in.flight = &ground_f;
    auto d_ok = router.RouteCommand(in);
    EXPECT_EQ(d_ok.action, ManualCommandAction::kResetStateAndRebootPx4);
    EXPECT_EQ(d_ok.ack_result, common::MissionCommandResult::kAccepted);

    router.ResetSortie();
    router.BeginPx4Reboot(2000, &sender);
    EXPECT_TRUE(router.Px4RebootPending());
    ASSERT_EQ(sender.History().size(), 1U);
    EXPECT_EQ(sender.History()[0].command, 246U);

    // ACK ACCEPTED → 等待先断连再恢复
    sender.SimulateAck(246U, 0, 2100);
    auto r1 = router.StepPx4RebootWait({true, true, &sender, 2200});
    EXPECT_FALSE(r1.reboot_completed);
    EXPECT_TRUE(router.Px4RebootPending());

    // 断连一次
    auto r2 = router.StepPx4RebootWait({false, false, &sender, 3000});
    EXPECT_FALSE(r2.reboot_completed);
    EXPECT_TRUE(router.Px4RebootPending());

    // 重连且导航恢复 → 完成重启
    auto r3 = router.StepPx4RebootWait({true, true, &sender, 4500});
    EXPECT_TRUE(r3.reboot_completed);
    EXPECT_FALSE(router.Px4RebootPending());
    // 已 ACK 后绝不再重发 246
    EXPECT_EQ(sender.History().size(), 1U);
}

TEST(ManualCommandRouterTest, RebootWaitTreatsUnknownGroundStateAsUnknownNotAirborne) {
    // 2026-12-28：飞控重启/遥测未就绪时 landed_state 与相对高度都不可用，
    // 此时"落地状态未知"不得触发安全互锁 ERROR 并退出等待；只有确认离地/解锁才中止。
    ScopedLogMute mute;
    FakeCommandSender sender;
    ManualCommandRouter router(MakeMissionConfig());
    router.BeginPx4Reboot(2000, &sender);
    ASSERT_TRUE(router.Px4RebootPending());

    Px4RebootStepInput unknown;
    unknown.px4_connected = true;
    unknown.has_navigation_for_gps = false;
    unknown.command_sender = &sender;
    unknown.now_ms = 2200;
    unknown.px4_armed = false;
    unknown.px4_on_ground = false;          // 状态未知时状态机填 false
    unknown.px4_ground_state_known = false; // 但明确标记未知
    auto r_wait = router.StepPx4RebootWait(unknown);
    EXPECT_FALSE(r_wait.reboot_completed);
    EXPECT_FALSE(r_wait.transition_to_ready);
    EXPECT_TRUE(router.Px4RebootPending()) << "落地状态未知不应取消重启等待";

    // 确认离地（landed_state 有效且 not landed 或 AGL 超阈值）→ 仍必须触发互锁退出。
    unknown.px4_on_ground = false;
    unknown.px4_ground_state_known = true;
    unknown.now_ms = 2400;
    auto r_air = router.StepPx4RebootWait(unknown);
    EXPECT_FALSE(r_air.reboot_completed);
    EXPECT_FALSE(r_air.transition_to_ready);
    EXPECT_FALSE(router.Px4RebootPending());
}

TEST(ManualCommandRouterTest, HostLifecycleSafetyAndDeniedRebootFallback) {
    ScopedLogMute mute;
    ManualCommandRouter router(MakeMissionConfig());
    FakeCommandSender sender;

    // 1. 246 返回 DENIED(2) 时立即回 S2 且不占用最小间隔
    router.BeginPx4Reboot(1000, &sender);
    sender.SimulateAck(246U, 2, 1100);
    auto r_denied = router.StepPx4RebootWait({true, true, &sender, 1200});
    EXPECT_TRUE(r_denied.transition_to_ready);
    EXPECT_FALSE(router.Px4RebootPending());

    // 2. 宿主机重启：飞控在线且在空中拒绝；飞控离线（即使故障态）放行
    auto airborne = MakeGroundFlight(false, false, true);
    ManualCommandInput in;
    in.command = MakeCmd(77, common::MissionCommandType::kRestartApp);
    in.state = common::MissionState::kFailsafe;
    in.mission_faulted = true;
    in.host_lifecycle_bound = true;
    in.flight = &airborne;
    auto d_air = router.RouteCommand(in);
    EXPECT_EQ(d_air.ack_result, common::MissionCommandResult::kRejected);
    EXPECT_EQ(d_air.ack_reason, common::MissionCommandReason::kNotOnGround);

    in.flight = nullptr;
    auto d_off = router.RouteCommand(in);
    EXPECT_EQ(d_off.action, ManualCommandAction::kInvokeHostLifecycle);
    EXPECT_EQ(d_off.ack_result, common::MissionCommandResult::kAccepted);
    EXPECT_EQ(router.PendingHostLifecycleAction(),
              common::HostLifecycleAction::kRestartApp);
}

struct CmdAction {
    int type_idx = 0;  // 0=return, 1=reset, 2=shutdown, 3=restart, 4=invalid
    uint32_t cmd_id = 1;
    int state_idx = 0;
    bool armed = false;
    bool landed = true;
    bool connected = true;
    bool faulted = false;
    bool freeze = false;
    uint64_t dt_ms = 500;
};

TEST(ManualCommandRouterTest, StatefulPbtSafetyInvariants) {
    ScopedLogMute mute;
    const auto mcfg = MakeMissionConfig();
    PbtConfig pbt;
    pbt.trials = 150;
    pbt.max_steps = 50;

    auto gen = [](std::mt19937_64& rng) {
        std::uniform_int_distribution<int> type_d(0, 4);
        std::uniform_int_distribution<uint32_t> id_d(1, 30);
        std::uniform_int_distribution<int> state_d(0, 12);
        std::bernoulli_distribution half(0.5);
        std::bernoulli_distribution rare(0.2);
        std::uniform_int_distribution<uint64_t> dt_d(100, 2500);
        CmdAction a;
        a.type_idx = type_d(rng);
        a.cmd_id = id_d(rng);
        a.state_idx = state_d(rng);
        a.armed = half(rng);
        a.landed = half(rng);
        a.connected = !rare(rng);
        a.faulted = rare(rng);
        a.freeze = rare(rng);
        a.dt_ms = dt_d(rng);
        return a;
    };

    const common::MissionState states[] = {
        common::MissionState::kBoot,
        common::MissionState::kSelfCheck,
        common::MissionState::kReady,
        common::MissionState::kArming,
        common::MissionState::kTakeoff,
        common::MissionState::kGpsApproach,
        common::MissionState::kVisualHandover,
        common::MissionState::kVisualTracking,
        common::MissionState::kInterceptReady,
        common::MissionState::kReturnHome,
        common::MissionState::kLanding,
        common::MissionState::kDisarmed,
        common::MissionState::kFailsafe,
    };

    auto run = [&](const std::vector<CmdAction>& actions)
        -> std::optional<std::string> {
        ManualCommandRouter router(mcfg);
        FakeCommandSender sender;
        uint64_t now_ms = 1000;

        for (size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;
            auto f = MakeGroundFlight(a.armed, a.landed, a.connected);

            ManualCommandInput in;
            in.state = states[a.state_idx];
            in.now_ms = now_ms;
            in.flight = &f;
            in.mission_faulted = a.faulted;
            in.estimator_freeze_active = a.freeze;
            in.estimator_freeze_stage =
                a.freeze ? EstimatorFreezeStage::kPermanentLock
                         : EstimatorFreezeStage::kNone;
            in.command_sender_bound = true;
            in.host_lifecycle_bound = true;

            common::MissionCommandType ctype =
                common::MissionCommandType::kReturnHome;
            if (a.type_idx == 1) ctype = common::MissionCommandType::kResetState;
            else if (a.type_idx == 2)
                ctype = common::MissionCommandType::kShutdownHost;
            else if (a.type_idx == 3)
                ctype = common::MissionCommandType::kRestartApp;
            else if (a.type_idx == 4)
                ctype = static_cast<common::MissionCommandType>(99);
            in.command = MakeCmd(a.cmd_id, ctype);

            const auto dec = router.RouteCommand(in);

            // 不变量 1：解锁或在空中时，绝不允许执行 kResetState 或宿主机关机/重启
            if (a.connected && (a.armed || !a.landed)) {
                if (dec.action == ManualCommandAction::kResetStateAndRebootPx4 ||
                    dec.action == ManualCommandAction::kResetStateOnly ||
                    dec.action == ManualCommandAction::kInvokeHostLifecycle) {
                    return "步骤 " + std::to_string(i) +
                           ": 飞控在线且解锁/未落地时违规放行重置或停机";
                }
            }
            // 不变量 2：S16 故障态下绝不允许执行主动返航或状态重置
            if (a.faulted) {
                if (dec.action == ManualCommandAction::kAbortAirborneToReturn ||
                    dec.action == ManualCommandAction::kAbortTakeoffForReturn ||
                    dec.action == ManualCommandAction::kContinueReturnHome ||
                    dec.action == ManualCommandAction::kResetStateAndRebootPx4 ||
                    dec.action == ManualCommandAction::kResetStateOnly) {
                    return "步骤 " + std::to_string(i) +
                           ": 故障态违规放行返航或状态重置";
                }
            }
            // 不变量 3：永久冻结锁死时，绝不允许放行主动返航
            if (a.freeze &&
                (dec.action == ManualCommandAction::kAbortAirborneToReturn ||
                 dec.action == ManualCommandAction::kContinueReturnHome ||
                 dec.action == ManualCommandAction::kTryEstimatorGcsRecover)) {
                return "步骤 " + std::to_string(i) +
                       ": 估计器永久锁死态违规放行主动返航";
            }

            if (dec.action == ManualCommandAction::kResetStateAndRebootPx4) {
                router.ResetSortie();
                router.BeginPx4Reboot(now_ms, &sender);
            }
            if (router.Px4RebootPending()) {
                (void)router.StepPx4RebootWait(
                    {a.connected, a.connected, &sender, now_ms});
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const CmdAction& a) {
        std::ostringstream oss;
        oss << "Cmd(t=" << a.type_idx << ", id=" << a.cmd_id
            << ", st=" << a.state_idx << ", arm=" << a.armed
            << ", lnd=" << a.landed << ", conn=" << a.connected
            << ", flt=" << a.faulted << ", frz=" << a.freeze << ")";
        return oss.str();
    };

    CheckStatefulProperty("ManualCommandRouter 65020安全准入与重启不变量",
                          pbt, gen, run, fmt);
}

}  // namespace
}  // namespace drone::state_machine
