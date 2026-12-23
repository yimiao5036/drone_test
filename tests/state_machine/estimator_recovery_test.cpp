#include <chrono>
#include <cstdint>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "state_machine/estimator_recovery.h"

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

common::FlightStateSnapshot MakeFlight(uint64_t now_ms, uint8_t mode = 6,
                                       uint8_t sub_mode = 0) {
    common::FlightStateSnapshot f;
    f.connected = true;
    f.armed = true;
    f.flight_mode = mode;
    f.flight_sub_mode = sub_mode;
    f.landed_state_valid = true;
    f.landed = false;
    f.attitude_valid = true;
    f.roll_rad = 0.02f;
    f.pitch_rad = 0.02f;
    f.local_position_valid = true;
    f.local_position_time_valid = true;
    f.local_position_time_ms = now_ms;
    f.local_x_m = 5.0f;
    f.local_y_m = 2.0f;
    f.local_z_m = -6.0f;
    f.vx_mps = 0.05f;
    f.vy_mps = 0.05f;
    f.vz_mps = 0.02f;
    f.takeoff_ref_valid = true;
    f.takeoff_ref_local_z_m = 0.0f;
    f.baro_altitude_valid = true;
    f.baro_takeoff_ref_valid = true;
    f.baro_takeoff_ref_monotonic_m = 100.0f;
    f.baro_monotonic_m = 106.0f;
    f.estimator_status_valid = true;
    f.estimator_flags = kEstimatorFlagRequiredCore;
    return f;
}

TEST(EstimatorRecoveryTest, L2TriggersHoldVerifiesAndAutoRecoversCappedAtTwo) {
    ScopedLogMute mute;
    config::EstimatorGuardConfig gcfg;
    gcfg.enabled = true;
    gcfg.auto_recover_return = true;
    gcfg.max_recover_attempts = 2;
    gcfg.recover_verify_hold = std::chrono::milliseconds(500);
    gcfg.recover_verify_timeout = std::chrono::milliseconds(4000);
    gcfg.recover_offboard_timeout = std::chrono::milliseconds(2000);
    config::RadarConfig rcfg;
    FakeCommandSender sender;
    EstimatorRecovery rec(gcfg, rcfg, std::chrono::milliseconds(200),
                          std::chrono::milliseconds(300));

    uint64_t now_ms = 1000;
    for (uint32_t attempt = 1; attempt <= 2; ++attempt) {
        // 触发 L2 硬故障（ACCEL_ERROR）
        auto fault = MakeFlight(now_ms, 6, 0);
        fault.estimator_flags =
            kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
        EstimatorRecoveryInput in;
        in.flight = &fault;
        in.mission_state = common::MissionState::kGpsApproach;
        in.mission_state_name = "GPS_APPROACH";
        in.ekf_alt_for_recovery = 6.0;
        in.command_sender = &sender;
        in.now_ms = now_ms;
        rec.Step(in);
        ASSERT_TRUE(rec.Degraded());
        ASSERT_EQ(rec.FreezeStage(), EstimatorFreezeStage::kVerifying);
        ASSERT_GE(sender.CallCount(), 1U);
        EXPECT_EQ(sender.LastCommand(), 176U);

        // PX4 进入 HOLD(4/3) 且健康稳定满 500ms → 自动进入重进 Offboard
        now_ms += 100;
        auto hold_ok = MakeFlight(now_ms, 4, 3);
        in.flight = &hold_ok;
        in.now_ms = now_ms;
        rec.Step(in);
        now_ms += 600;
        hold_ok.local_position_time_ms = now_ms;
        in.now_ms = now_ms;
        const auto d_reenter = rec.Step(in);
        EXPECT_TRUE(d_reenter.publish_reentry_hold_intent);
        EXPECT_EQ(rec.FreezeStage(), EstimatorFreezeStage::kReenteringOffboard);
        EXPECT_EQ(rec.RecoverCount(), attempt);

        // PX4 切回 Offboard(6/0) → 完成解冻返航
        now_ms += 300;
        auto back_offboard = MakeFlight(now_ms, 6, 0);
        in.flight = &back_offboard;
        in.now_ms = now_ms;
        const auto d_done = rec.Step(in);
        EXPECT_TRUE(d_done.completed_recovery_to_return_home);
        EXPECT_FALSE(rec.Degraded());
        EXPECT_EQ(rec.FreezeStage(), EstimatorFreezeStage::kNone);
        now_ms += 200;
    }

    // 第 3 次 L2 硬故障：超过 max_recover_attempts=2，直接永久锁死！
    auto fault3 = MakeFlight(now_ms, 6, 0);
    fault3.estimator_flags =
        kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
    EstimatorRecoveryInput in3;
    in3.flight = &fault3;
    in3.mission_state = common::MissionState::kReturnHome;
    in3.mission_state_name = "RETURN_HOME";
    in3.ekf_alt_for_recovery = 6.0;
    in3.command_sender = &sender;
    in3.now_ms = now_ms;
    rec.Step(in3);
    EXPECT_TRUE(rec.Degraded());
    EXPECT_EQ(rec.FreezeStage(), EstimatorFreezeStage::kPermanentLock);
}

TEST(EstimatorRecoveryTest, ManualModeDoesNotFightPilotForControl) {
    ScopedLogMute mute;
    config::EstimatorGuardConfig gcfg;
    gcfg.enabled = true;
    config::RadarConfig rcfg;
    FakeCommandSender sender;
    EstimatorRecovery rec(gcfg, rcfg, std::chrono::milliseconds(200),
                          std::chrono::milliseconds(300));

    // 飞手已在 POSCTL(3/0) 手动模式时命中 L2：冻结但绝不发切 HOLD 命令争控
    auto manual_fault = MakeFlight(1000, 3, 0);
    manual_fault.estimator_flags =
        kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
    EstimatorRecoveryInput in;
    in.flight = &manual_fault;
    in.mission_state = common::MissionState::kGpsApproach;
    in.mission_state_name = "GPS_APPROACH";
    in.ekf_alt_for_recovery = 6.0;
    in.command_sender = &sender;
    in.now_ms = 1000;
    rec.Step(in);
    EXPECT_TRUE(rec.Degraded());
    EXPECT_EQ(sender.CallCount(), 0U);
}

struct RecoveryStep {
    bool reset = false;
    bool l2_fault = false;
    bool manual_mode = false;
    bool in_hold = false;
    bool in_offboard = true;
    bool baro_diverged = false;
    bool armed = true;
    bool gcs_return_cmd = false;
    uint64_t dt_ms = 100;
};

TEST(EstimatorRecoveryPbt, AttemptCapPermanentLockAndNeverDisarmInvariants) {
    ScopedLogMute mute;
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0xE5720001ULL;

    auto gen = [](std::mt19937_64& rng) -> RecoveryStep {
        std::bernoulli_distribution small_d(0.08);
        std::bernoulli_distribution mid_d(0.45);
        std::uniform_int_distribution<uint64_t> dt_d(50, 800);
        RecoveryStep s;
        s.reset = small_d(rng);
        s.l2_fault = small_d(rng);
        s.manual_mode = small_d(rng);
        s.in_hold = !s.manual_mode && mid_d(rng);
        s.in_offboard = !s.manual_mode && !s.in_hold;
        s.baro_diverged = small_d(rng);
        s.armed = !small_d(rng);
        s.gcs_return_cmd = small_d(rng);
        s.dt_ms = dt_d(rng);
        return s;
    };

    auto run = [](const std::vector<RecoveryStep>& steps)
        -> std::optional<std::string> {
        config::EstimatorGuardConfig gcfg;
        gcfg.enabled = true;
        gcfg.auto_recover_return = false;
        gcfg.max_recover_attempts = 2;
        gcfg.recover_verify_hold = std::chrono::milliseconds(400);
        gcfg.recover_verify_timeout = std::chrono::milliseconds(3000);
        gcfg.recover_offboard_timeout = std::chrono::milliseconds(1500);
        config::RadarConfig rcfg;
        FakeCommandSender sender;
        EstimatorRecovery rec(gcfg, rcfg, std::chrono::milliseconds(200),
                              std::chrono::milliseconds(300));
        uint64_t now_ms = 5000;
        bool permanent_locked = false;

        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& s = steps[i];
            now_ms += s.dt_ms;
            if (s.reset) {
                rec.Reset();
                permanent_locked = false;
                if (rec.Degraded() || rec.RecoverCount() != 0U ||
                    rec.FreezeStage() != EstimatorFreezeStage::kNone) {
                    return "步骤 " + std::to_string(i) + ": Reset 后状态未清零";
                }
                continue;
            }
            const uint8_t mode = s.manual_mode ? 3 : (s.in_hold ? 4 : 6);
            const uint8_t sub = s.manual_mode ? 0 : (s.in_hold ? 3 : 0);
            auto f = MakeFlight(now_ms, mode, sub);
            f.armed = s.armed;
            if (s.l2_fault) {
                f.estimator_flags =
                    kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
            }
            if (s.baro_diverged) {
                f.baro_monotonic_m = 115.0f;  // 与 6m 差 9m
            }

            if (s.gcs_return_cmd) {
                EstimatorRecoveryDecision gcs_dec;
                const bool ok =
                    rec.BeginGcsTriggeredOffboard(now_ms, f, &gcs_dec);
                if (ok && permanent_locked) {
                    return "步骤 " + std::to_string(i) +
                           ": 永久锁死态被 65020 非法解冻";
                }
            }

            EstimatorRecoveryInput in;
            in.flight = &f;
            in.mission_state = common::MissionState::kGpsApproach;
            in.mission_state_name = "GPS_APPROACH";
            in.ekf_alt_for_recovery = 6.0;
            in.command_sender = &sender;
            in.now_ms = now_ms;
            const auto dec = rec.Step(in);

            // 不变量 1：绝不发送 DISARM(400)
            for (const auto& call : sender.History()) {
                if (call.command == 400U) {
                    return "步骤 " + std::to_string(i) +
                           ": EstimatorRecovery 违规发送 DISARM(400)";
                }
            }
            // 不变量 2：单次架次自愈次数绝不超过上限
            if (rec.RecoverCount() > gcfg.max_recover_attempts) {
                return "步骤 " + std::to_string(i) + ": 自愈次数超上限";
            }
            // 不变量 3：永久锁死在 Reset 前不可逆，且绝不能恢复返航
            if (rec.FreezeStage() == EstimatorFreezeStage::kPermanentLock) {
                permanent_locked = true;
            }
            if (permanent_locked) {
                if (!rec.Degraded() ||
                    rec.FreezeStage() != EstimatorFreezeStage::kPermanentLock ||
                    dec.completed_recovery_to_return_home) {
                    return "步骤 " + std::to_string(i) +
                           ": 永久锁死态被非法解除";
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const RecoveryStep& s) {
        std::ostringstream oss;
        oss << (s.reset ? "Reset" : "Step") << "(l2=" << s.l2_fault
            << ", man=" << s.manual_mode << ", hold=" << s.in_hold
            << ", baroBad=" << s.baro_diverged << ", arm=" << s.armed
            << ", gcs=" << s.gcs_return_cmd << ", dt=" << s.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("EstimatorRecovery 额度上限/永久锁死/禁DISARM不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
