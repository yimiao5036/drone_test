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

TEST(EstimatorRecoveryTest, ObservesL1AndL2SeverityWithoutSendingCommandsOrFreezing) {
    ScopedLogMute mute;
    config::EstimatorGuardConfig gcfg;
    gcfg.enabled = true;
    config::RadarConfig rcfg;
    FakeCommandSender sender;
    EstimatorRecovery rec(gcfg, rcfg, std::chrono::milliseconds(200),
                          std::chrono::milliseconds(300));

    uint64_t now_ms = 1000;
    // 1) L1 告警文本：记录 L1 观测严重度，不冻结、不发任何命令
    auto warn_snap = MakeFlight(now_ms, 6, 0);
    warn_snap.warn_statustext_valid = true;
    warn_snap.warn_statustext_severity = 4;
    warn_snap.warn_statustext_text = "[ekf2] baro height reset";
    warn_snap.warn_statustext_time_ms = now_ms;
    EstimatorRecoveryInput in;
    in.flight = &warn_snap;
    in.mission_state = common::MissionState::kGpsApproach;
    in.mission_state_name = "GPS_APPROACH";
    in.ekf_alt_for_recovery = 6.0;
    in.command_sender = &sender;
    in.now_ms = now_ms;
    const auto d1 = rec.Step(in);
    EXPECT_EQ(rec.Severity(), EstimatorSeverity::kHeightWarning);
    EXPECT_FALSE(rec.Degraded());
    EXPECT_EQ(rec.FreezeStage(), EstimatorFreezeStage::kNone);
    EXPECT_EQ(rec.RecoverCount(), 0U);
    EXPECT_FALSE(d1.publish_reentry_hold_intent);
    EXPECT_FALSE(d1.completed_recovery_to_return_home);
    EXPECT_FALSE(d1.transition_landing_to_disarmed);
    EXPECT_EQ(sender.CallCount(), 0U);

    // 2) L2 异常（ACCEL_ERROR + 大幅 Z 跳变）：升级为 kFault 纯观测记录，仍 0 命令、不冻结
    now_ms += 100;
    auto fault_snap = MakeFlight(now_ms, 6, 0);
    fault_snap.local_z_m = -14.0f;
    fault_snap.estimator_flags =
        kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
    in.flight = &fault_snap;
    in.now_ms = now_ms;
    const auto d2 = rec.Step(in);
    EXPECT_EQ(rec.Severity(), EstimatorSeverity::kFault);
    EXPECT_FALSE(rec.Degraded());
    EXPECT_EQ(rec.FreezeStage(), EstimatorFreezeStage::kNone);
    EXPECT_EQ(rec.RecoverCount(), 0U);
    EXPECT_FALSE(d2.publish_reentry_hold_intent);
    EXPECT_FALSE(d2.completed_recovery_to_return_home);
    EXPECT_FALSE(d2.transition_landing_to_disarmed);
    EXPECT_EQ(sender.CallCount(), 0U);

    // 3) 兼容入口 BeginGcsTriggeredOffboard 恒返回 false；Reset 清空观测严重度
    EstimatorRecoveryDecision gcs_dec;
    EXPECT_FALSE(rec.BeginGcsTriggeredOffboard(now_ms, fault_snap, &gcs_dec));
    rec.Reset();
    EXPECT_EQ(rec.Severity(), EstimatorSeverity::kOk);
    EXPECT_FALSE(rec.Degraded());
}

TEST(EstimatorRecoveryTest, DisabledByDefaultDoesNothing) {
    ScopedLogMute mute;
    config::EstimatorGuardConfig gcfg;  // 默认 enabled=false
    EXPECT_FALSE(gcfg.enabled);
    config::RadarConfig rcfg;
    FakeCommandSender sender;
    EstimatorRecovery rec(gcfg, rcfg, std::chrono::milliseconds(200),
                          std::chrono::milliseconds(300));

    auto fault = MakeFlight(1000, 6, 0);
    fault.estimator_flags =
        kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
    EstimatorRecoveryInput in;
    in.flight = &fault;
    in.mission_state = common::MissionState::kGpsApproach;
    in.mission_state_name = "GPS_APPROACH";
    in.ekf_alt_for_recovery = 6.0;
    in.command_sender = &sender;
    in.now_ms = 1000;
    rec.Step(in);
    EXPECT_EQ(rec.Severity(), EstimatorSeverity::kOk);
    EXPECT_FALSE(rec.Degraded());
    EXPECT_EQ(sender.CallCount(), 0U);
}

struct RecoveryStep {
    bool reset = false;
    bool l2_fault = false;
    bool z_jump = false;
    bool manual_mode = false;
    bool in_hold = false;
    bool baro_diverged = false;
    bool armed = true;
    bool gcs_return_cmd = false;
    uint64_t dt_ms = 100;
};

TEST(EstimatorRecoveryPbt, PureObservationNeverSendsCommandsOrFreezesInvariants) {
    ScopedLogMute mute;
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0xE5720001ULL;

    auto gen = [](std::mt19937_64& rng) -> RecoveryStep {
        std::bernoulli_distribution small_d(0.12);
        std::bernoulli_distribution mid_d(0.45);
        std::uniform_int_distribution<uint64_t> dt_d(50, 800);
        RecoveryStep s;
        s.reset = small_d(rng);
        s.l2_fault = small_d(rng);
        s.z_jump = small_d(rng);
        s.manual_mode = small_d(rng);
        s.in_hold = !s.manual_mode && mid_d(rng);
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
        config::RadarConfig rcfg;
        FakeCommandSender sender;
        EstimatorRecovery rec(gcfg, rcfg, std::chrono::milliseconds(200),
                              std::chrono::milliseconds(300));
        uint64_t now_ms = 5000;
        float cur_z = -6.0f;

        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& s = steps[i];
            now_ms += s.dt_ms;
            if (s.reset) {
                rec.Reset();
                if (rec.Severity() != EstimatorSeverity::kOk ||
                    rec.Degraded() || rec.RecoverCount() != 0U ||
                    rec.FreezeStage() != EstimatorFreezeStage::kNone) {
                    return "步骤 " + std::to_string(i) + ": Reset 后观测状态未清零";
                }
                continue;
            }
            if (s.z_jump) {
                cur_z -= 5.0f;
            }
            const uint8_t mode = s.manual_mode ? 3 : (s.in_hold ? 4 : 6);
            const uint8_t sub = s.manual_mode ? 0 : (s.in_hold ? 3 : 0);
            auto f = MakeFlight(now_ms, mode, sub);
            f.armed = s.armed;
            f.local_z_m = cur_z;
            if (s.l2_fault) {
                f.estimator_flags =
                    kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
            }
            if (s.baro_diverged) {
                f.baro_monotonic_m = 115.0f;
            }

            if (s.gcs_return_cmd) {
                EstimatorRecoveryDecision gcs_dec;
                if (rec.BeginGcsTriggeredOffboard(now_ms, f, &gcs_dec)) {
                    return "步骤 " + std::to_string(i) +
                           ": 纯观测模式下 BeginGcsTriggeredOffboard 违规返回 true";
                }
            }

            EstimatorRecoveryInput in;
            in.flight = &f;
            in.mission_state = common::MissionState::kGpsApproach;
            in.mission_state_name = "GPS_APPROACH";
            in.ekf_alt_for_recovery = -static_cast<double>(cur_z);
            in.command_sender = &sender;
            in.now_ms = now_ms;
            const auto dec = rec.Step(in);

            // 不变量 1：纯观测模式绝不发送任何 MAVLink 命令（0 次 176 / 400）
            if (sender.CallCount() != 0U) {
                return "步骤 " + std::to_string(i) +
                       ": EstimatorRecovery 违规发送命令 count=" +
                       std::to_string(sender.CallCount());
            }
            // 不变量 2：绝不冻结任务、绝不触发自愈重入
            if (rec.Degraded() ||
                rec.FreezeStage() != EstimatorFreezeStage::kNone ||
                rec.RecoverCount() != 0U ||
                dec.publish_reentry_hold_intent ||
                dec.completed_recovery_to_return_home ||
                dec.transition_landing_to_disarmed) {
                return "步骤 " + std::to_string(i) +
                       ": 纯观测模式下违规触发冻结或控制动作";
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const RecoveryStep& s) {
        std::ostringstream oss;
        oss << (s.reset ? "Reset" : "Step") << "(l2=" << s.l2_fault
            << ", zJump=" << s.z_jump << ", man=" << s.manual_mode
            << ", hold=" << s.in_hold << ", baroBad=" << s.baro_diverged
            << ", arm=" << s.armed << ", gcs=" << s.gcs_return_cmd
            << ", dt=" << s.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("EstimatorRecovery 纯观测零命令零冻结不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
