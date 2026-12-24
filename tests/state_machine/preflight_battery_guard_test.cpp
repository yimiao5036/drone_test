#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "state_machine/battery_guard.h"
#include "state_machine/preflight_gate.h"

#include "../common/property_test.h"

namespace {

using namespace drone;
using namespace drone::state_machine;
using drone::test::CheckStatefulProperty;
using drone::test::PbtConfig;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

common::FlightStateSnapshot MakeHealthyGroundFlight(uint64_t now_ms) {
    common::FlightStateSnapshot s;
    s.connected = true;
    s.sensors_status_valid = true;
    s.sensors_present = kPreflightCriticalSensorMask;
    s.sensors_health = kPreflightCriticalSensorMask;
    s.vibration_valid = true;
    s.vibration_z = 2.0f;
    s.distance_valid = true;
    s.distance_time_valid = true;
    s.distance_time_ms = now_ms;
    s.distance_m = 0.2f;
    s.battery_valid = true;
    s.battery_remaining_valid = true;
    s.battery_remaining_pct = 80.f;
    s.battery_low_threshold_valid = true;
    s.battery_low_threshold_pct = 15.f;
    s.low_battery_action_valid = true;
    s.low_battery_action = 0;
    return s;
}

// =============================================================================
// 1. PreflightGate 0ms 确定性单元测试
// =============================================================================

TEST(PreflightGateTest, SensorUnhealthyDebouncesBlocksAndRecovers) {
    ScopedLogMute mute;
    config::PreflightGateConfig pcfg;
    pcfg.require_sensor_health = true;
    pcfg.sensor_health_hold = std::chrono::milliseconds(500);
    config::RadarConfig rcfg;
    rcfg.preflight_required = false;

    PreflightGate gate(pcfg, rcfg);
    auto flight = MakeHealthyGroundFlight(1000);
    // 磁罗盘（bit2）掉健康位
    flight.sensors_health = kPreflightCriticalSensorMask & ~(1U << 2U);

    // 持续不足 500ms：尚未阻断
    EXPECT_EQ(gate.Update(flight, 1000, /*on_ground=*/true), 0U);
    EXPECT_EQ(gate.Update(flight, 1400, /*on_ground=*/true), 0U);
    EXPECT_FALSE(gate.SensorBlocked());
    EXPECT_FALSE(gate.BlocksAvailability());
    EXPECT_EQ(gate.CheckAssignment(flight),
              common::MissionAssignmentReason::kNone);

    // 满 500ms：锁存阻断 + bit11 + availability 不可用
    EXPECT_EQ(gate.Update(flight, 1500, /*on_ground=*/true),
              kWarningPreflightSensorUnhealthy);
    EXPECT_TRUE(gate.SensorBlocked());
    EXPECT_TRUE(gate.BlocksAvailability());
    EXPECT_EQ(gate.CheckAssignment(flight),
              common::MissionAssignmentReason::kSensorUnhealthy);

    // 健康恢复：立刻解除阻断
    flight.sensors_health = kPreflightCriticalSensorMask;
    EXPECT_EQ(gate.Update(flight, 1600, /*on_ground=*/true), 0U);
    EXPECT_FALSE(gate.SensorBlocked());
    EXPECT_EQ(gate.CheckAssignment(flight),
              common::MissionAssignmentReason::kNone);
}

TEST(PreflightGateTest, VibrationWarnsByDefaultAndBlocksWhenThresholdSet) {
    ScopedLogMute mute;
    config::PreflightGateConfig pcfg;
    pcfg.vibration_warn_mps2 = 20.0;
    pcfg.vibration_block_mps2 = 30.0;
    pcfg.vibration_hold = std::chrono::milliseconds(300);
    config::RadarConfig rcfg;
    rcfg.preflight_required = false;

    PreflightGate gate(pcfg, rcfg);
    auto flight = MakeHealthyGroundFlight(1000);
    flight.vibration_z = 25.0f;  // 仅超告警、未超阻断

    EXPECT_EQ(gate.Update(flight, 1000, true), 0U);
    EXPECT_EQ(gate.Update(flight, 1300, true), kWarningVibrationHigh);
    EXPECT_FALSE(gate.VibrationBlocked());
    EXPECT_EQ(gate.CheckAssignment(flight),
              common::MissionAssignmentReason::kNone);

    flight.vibration_z = 35.0f;  // 超阻断
    EXPECT_EQ(gate.Update(flight, 1350, true), kWarningVibrationHigh);
    EXPECT_TRUE(gate.VibrationBlocked());
    EXPECT_EQ(gate.CheckAssignment(flight),
              common::MissionAssignmentReason::kVibrationHigh);

    // 非地面态不修改锁存，直接返回 0
    EXPECT_EQ(gate.Update(flight, 1400, false), 0U);
    EXPECT_TRUE(gate.VibrationBlocked());
}

TEST(PreflightGateTest, RadarGateChecksLinkAlivenessNotRange) {
    ScopedLogMute mute;
    config::PreflightGateConfig pcfg;
    pcfg.sensor_health_hold = std::chrono::milliseconds(400);
    config::RadarConfig rcfg;
    rcfg.preflight_required = true;
    rcfg.stale = std::chrono::milliseconds(200);

    PreflightGate gate(pcfg, rcfg);
    auto flight = MakeHealthyGroundFlight(1000);
    // 读数在盲区但链路活着：不阻断
    flight.distance_m = 0.05f;
    flight.distance_min_m = 0.4f;
    flight.distance_max_m = 8.0f;
    EXPECT_EQ(gate.Update(flight, 1000, true), 0U);
    EXPECT_FALSE(gate.RadarBlocked());

    // 停更超过 stale(200ms) 且持续满 hold(400ms)：阻断并置 bit13
    flight.distance_time_ms = 1000;
    EXPECT_EQ(gate.Update(flight, 1300, true), 0U);
    EXPECT_EQ(gate.Update(flight, 1700, true), kWarningRadarUnavailable);
    EXPECT_TRUE(gate.RadarBlocked());
    EXPECT_EQ(gate.CheckAssignment(flight),
              common::MissionAssignmentReason::kRadarUnavailable);
}

// =============================================================================
// 2. BatteryGuard 0ms 确定性单元测试
// =============================================================================

TEST(BatteryGuardTest, PreFlightCheckSeparatesConfigTelemetryAndLowLevel) {
    auto f = MakeHealthyGroundFlight(1000);
    EXPECT_TRUE(BatteryGuard::PreFlightReady(f));
    EXPECT_EQ(BatteryGuard::CheckAssignment(f),
              common::MissionAssignmentReason::kNone);

    auto bad_cfg = f;
    bad_cfg.low_battery_action = 2;  // 非 Warning Only
    EXPECT_FALSE(BatteryGuard::PreFlightReady(bad_cfg));
    EXPECT_EQ(BatteryGuard::CheckAssignment(bad_cfg),
              common::MissionAssignmentReason::kBatteryConfigUnknown);

    auto bad_tel = f;
    bad_tel.battery_remaining_pct = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(BatteryGuard::CheckAssignment(bad_tel),
              common::MissionAssignmentReason::kBatteryTelemetryInvalid);

    auto low = f;
    low.battery_remaining_pct = 15.f;  // 等于阈值即不放行
    EXPECT_EQ(BatteryGuard::CheckAssignment(low),
              common::MissionAssignmentReason::kBatteryLow);
}

TEST(BatteryGuardTest, InFlightDebounceAndSingleAbortLatch) {
    BatteryGuard guard(std::chrono::milliseconds(500));
    auto low = MakeHealthyGroundFlight(1000);
    low.battery_remaining_pct = 12.f;

    // 影子模式（无命令接口）永不中止
    EXPECT_FALSE(
        guard.Update(common::MissionState::kGpsApproach, low, 1000, false)
            .should_abort);
    EXPECT_FALSE(
        guard.Update(common::MissionState::kGpsApproach, low, 2000, false)
            .should_abort);

    // 正常控制模式下防抖 500ms 后触发一次，随后锁存不重复触发
    EXPECT_FALSE(
        guard.Update(common::MissionState::kGpsApproach, low, 3000, true)
            .should_abort);
    EXPECT_FALSE(
        guard.Update(common::MissionState::kGpsApproach, low, 3400, true)
            .should_abort);
    const auto d1 =
        guard.Update(common::MissionState::kGpsApproach, low, 3500, true);
    EXPECT_TRUE(d1.should_abort);
    EXPECT_EQ(d1.reason, common::MissionAssignmentReason::kBatteryLow);
    EXPECT_TRUE(guard.AbortLatched());

    // 再次评估不得重复触发中止
    const auto d2 =
        guard.Update(common::MissionState::kGpsApproach, low, 4500, true);
    EXPECT_FALSE(d2.should_abort);

    // Reset 后恢复干净态
    guard.Reset();
    EXPECT_FALSE(guard.AbortLatched());
}

// =============================================================================
// 3. Stateful PBT：PreflightGate & BatteryGuard 随机事件安全不变量
// =============================================================================

struct PreflightAction {
    bool do_reset = false;
    bool on_ground = true;
    bool sensors_valid = true;
    uint32_t unhealthy_bits = 0;
    bool vib_valid = true;
    float vib_z = 0.0f;
    bool radar_alive = true;
    uint64_t dt_ms = 100;
};

TEST(PreflightGatePbt, WarningBitsAndAssignmentBlockStayConsistent) {
    ScopedLogMute mute;
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 30;
    cfg.max_steps = 100;
    cfg.base_seed = 0x98E00001ULL;

    auto gen = [](std::mt19937_64& rng) -> PreflightAction {
        std::bernoulli_distribution reset_d(0.05);
        std::bernoulli_distribution gnd_d(0.85);
        std::bernoulli_distribution valid_d(0.85);
        std::uniform_int_distribution<int> bit_d(0, 4);
        std::uniform_real_distribution<float> vib_d(0.0f, 45.0f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 700);
        PreflightAction a;
        a.do_reset = reset_d(rng);
        a.on_ground = gnd_d(rng);
        a.sensors_valid = valid_d(rng);
        const int b = bit_d(rng);
        a.unhealthy_bits = (b == 0) ? 0U : (1U << (b == 4 ? 21 : (b - 1)));
        a.vib_valid = valid_d(rng);
        a.vib_z = vib_d(rng);
        a.radar_alive = valid_d(rng);
        a.dt_ms = dt_d(rng);
        return a;
    };

    auto run = [](const std::vector<PreflightAction>& actions)
        -> std::optional<std::string> {
        config::PreflightGateConfig pcfg;
        pcfg.require_sensor_health = true;
        pcfg.sensor_health_hold = std::chrono::milliseconds(500);
        pcfg.vibration_warn_mps2 = 20.0;
        pcfg.vibration_block_mps2 = 30.0;
        pcfg.vibration_hold = std::chrono::milliseconds(400);
        config::RadarConfig rcfg;
        rcfg.preflight_required = true;
        rcfg.stale = std::chrono::milliseconds(200);

        PreflightGate gate(pcfg, rcfg);
        uint64_t now_ms = 5000;

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;
            if (a.do_reset) {
                gate.Reset();
                if (gate.SensorBlocked() || gate.VibrationBlocked() ||
                    gate.RadarBlocked() || gate.BlocksAvailability()) {
                    return "步骤 " + std::to_string(i) + ": Reset 后存在残留阻断";
                }
                continue;
            }
            auto f = MakeHealthyGroundFlight(now_ms);
            f.sensors_status_valid = a.sensors_valid;
            f.sensors_health = kPreflightCriticalSensorMask & ~a.unhealthy_bits;
            f.vibration_valid = a.vib_valid;
            f.vibration_z = a.vib_z;
            f.distance_time_ms = a.radar_alive ? now_ms : (now_ms - 500);

            const uint32_t w = gate.Update(f, now_ms, a.on_ground);
            if (!a.on_ground && w != 0U) {
                return "步骤 " + std::to_string(i) + ": 非地面态返回了非零告警位";
            }
            if (a.on_ground) {
                // 不变量：传感器/雷达告警位与阻断锁存严格一致
                const bool bit11 = (w & kWarningPreflightSensorUnhealthy) != 0U;
                const bool bit13 = (w & kWarningRadarUnavailable) != 0U;
                if (bit11 != gate.SensorBlocked()) {
                    return "步骤 " + std::to_string(i) +
                           ": bit11 与 SensorBlocked 不一致";
                }
                if (bit13 != gate.RadarBlocked()) {
                    return "步骤 " + std::to_string(i) +
                           ": bit13 与 RadarBlocked 不一致";
                }
                // 不变量：无 SYS_STATUS 时绝不因传感器位阻断分配
                if (!f.sensors_status_valid && gate.SensorBlocked()) {
                    return "步骤 " + std::to_string(i) +
                           ": sensors_status_valid=false 时仍保持 SensorBlocked";
                }
                const auto reason = gate.CheckAssignment(f);
                if (f.sensors_status_valid && gate.SensorBlocked() &&
                    reason != common::MissionAssignmentReason::kSensorUnhealthy) {
                    return "步骤 " + std::to_string(i) +
                           ": 传感器已阻断但 CheckAssignment 未返回 kSensorUnhealthy";
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const PreflightAction& a) {
        std::ostringstream oss;
        oss << (a.do_reset ? "Reset" : "Update") << "(gnd=" << a.on_ground
            << ", svalid=" << a.sensors_valid << ", bad=0x" << std::hex
            << a.unhealthy_bits << std::dec << ", vib=" << a.vib_z
            << ", radar=" << a.radar_alive << ", dt=" << a.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("PreflightGate 告警位与阻断一致性不变量",
                          cfg, gen, run, fmt);
}

struct BatteryAction {
    bool do_reset = false;
    bool has_sender = true;
    bool has_flight = true;
    bool active_state = true;
    bool tel_valid = true;
    bool param_valid = true;
    float pct = 80.f;
    uint64_t dt_ms = 100;
};

TEST(BatteryGuardPbt, SingleAbortPerSortieAndShadowNeverAborts) {
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 30;
    cfg.max_steps = 100;
    cfg.base_seed = 0xBA770002ULL;

    auto gen = [](std::mt19937_64& rng) -> BatteryAction {
        std::bernoulli_distribution reset_d(0.08);
        std::bernoulli_distribution sender_d(0.8);
        std::bernoulli_distribution flight_d(0.92);
        std::bernoulli_distribution active_d(0.75);
        std::bernoulli_distribution valid_d(0.85);
        std::uniform_real_distribution<float> pct_d(5.f, 95.f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 600);
        BatteryAction a;
        a.do_reset = reset_d(rng);
        a.has_sender = sender_d(rng);
        a.has_flight = flight_d(rng);
        a.active_state = active_d(rng);
        a.tel_valid = valid_d(rng);
        a.param_valid = valid_d(rng);
        a.pct = pct_d(rng);
        a.dt_ms = dt_d(rng);
        return a;
    };

    auto run = [](const std::vector<BatteryAction>& actions)
        -> std::optional<std::string> {
        BatteryGuard guard(std::chrono::milliseconds(500));
        uint64_t now_ms = 1000;
        int aborts_since_reset = 0;

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;
            if (a.do_reset) {
                guard.Reset();
                aborts_since_reset = 0;
                if (guard.AbortLatched()) {
                    return "步骤 " + std::to_string(i) + ": Reset 后仍锁存";
                }
                continue;
            }
            const auto state = a.active_state
                                   ? common::MissionState::kGpsApproach
                                   : common::MissionState::kReturnHome;
            std::optional<common::FlightStateSnapshot> snap;
            if (a.has_flight) {
                auto f = MakeHealthyGroundFlight(now_ms);
                f.battery_valid = a.tel_valid;
                f.battery_remaining_valid = a.tel_valid;
                f.battery_remaining_pct = a.pct;
                f.battery_low_threshold_valid = a.param_valid;
                snap = f;
            }
            const auto dec = guard.Update(state, snap, now_ms, a.has_sender);
            if (dec.should_abort) {
                ++aborts_since_reset;
                if (!a.has_sender) {
                    return "步骤 " + std::to_string(i) +
                           ": 影子模式（无命令接口）误触发电池中止";
                }
                if (!a.active_state) {
                    return "步骤 " + std::to_string(i) +
                           ": 非活动任务态误触发电池中止";
                }
                if (aborts_since_reset > 1) {
                    return "步骤 " + std::to_string(i) +
                           ": 同架次触发电池中止超过 1 次";
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const BatteryAction& a) {
        std::ostringstream oss;
        oss << (a.do_reset ? "Reset" : "Update") << "(sender=" << a.has_sender
            << ", active=" << a.active_state << ", flight=" << a.has_flight
            << ", tel=" << a.tel_valid << ", pct=" << a.pct
            << ", dt=" << a.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("BatteryGuard 单次中止与影子隔离不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
