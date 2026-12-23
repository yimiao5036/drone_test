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

#include "state_machine/fence_guard.h"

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

constexpr int32_t kRefLat1e7 = 473977420;
constexpr int32_t kRefLon1e7 = 85455940;
constexpr int32_t kRefAltMm = 488000;

common::FlightStateSnapshot MakeFlight(float x_m, float y_m, float z_m) {
    common::FlightStateSnapshot f;
    f.connected = true;
    f.local_position_valid = true;
    f.local_x_m = x_m;
    f.local_y_m = y_m;
    f.local_z_m = z_m;
    f.ned_ref_valid = true;
    f.ned_ref_lat_1e7 = kRefLat1e7;
    f.ned_ref_lon_1e7 = kRefLon1e7;
    f.ned_ref_alt_mm = kRefAltMm;
    f.home_valid = true;
    f.home_lat_1e7 = kRefLat1e7;
    f.home_lon_1e7 = kRefLon1e7;
    f.home_local_z_valid = true;
    f.home_local_z_m = 0.0f;
    return f;
}

common::FenceZone MakeSquareZone(uint32_t id, uint32_t version,
                                 double half_side_m,
                                 common::FenceAction action,
                                 double alt_max_m = 50.0) {
    const double lat0 = static_cast<double>(kRefLat1e7) * 1e-7;
    const double lon0 = static_cast<double>(kRefLon1e7) * 1e-7;
    const double dlat = half_side_m / 111320.0;
    const double dlon =
        half_side_m / (111320.0 * std::cos(lat0 * 0.017453292519943295));
    common::FenceZone z;
    z.protocol_version = 1;
    z.zone_id = id;
    z.version = version;
    z.type = common::FenceZoneType::kPolygon;
    z.action = action;
    z.altitude_reference = 1;
    z.alt_min_m = 0.0;
    z.alt_max_m = alt_max_m;
    z.vertices = {{lat0 - dlat, lon0 - dlon},
                  {lat0 - dlat, lon0 + dlon},
                  {lat0 + dlat, lon0 + dlon},
                  {lat0 + dlat, lon0 - dlon}};
    return z;
}

config::FenceConfig MakeFenceConfig(bool enabled = true) {
    config::FenceConfig c;
    c.enabled = enabled;
    c.zone_cache_path.clear();  // 单元测试不写盘
    c.boundary_warn_m = 10.0;
    c.violation_depth_m = 3.0;
    c.violation_hysteresis_m = 1.0;
    c.violation_debounce = std::chrono::milliseconds(500);
    c.follow_zone_action = true;
    c.default_half_side_m = 100.0;
    c.target_outside_release_m = 15.0;
    c.target_outside_release_hold = std::chrono::milliseconds(1000);
    return c;
}

TEST(FenceGuardTest, DepthToleranceHysteresisAndDebounceBeforeAbort) {
    ScopedLogMute mute;
    FenceGuard guard(MakeFenceConfig(true));
    ASSERT_FALSE(
        guard.ApplyZone(MakeSquareZone(1, 1, 50.0, common::FenceAction::kReturn))
            .has_value());

    // 越出 2m（小于深度容差 3m）：不算越界
    auto d1 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(52.0f, 0.0f, -10.0f), std::nullopt, 1000);
    EXPECT_EQ(guard.State(), common::FenceState::kNearBoundary);
    EXPECT_FALSE(d1.should_abort);

    // 越出 4m（超深度容差 3m）：进入越界，但防抖未满 500ms 不中止
    auto d2 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(54.0f, 0.0f, -10.0f), std::nullopt, 1100);
    EXPECT_EQ(guard.State(), common::FenceState::kViolated);
    EXPECT_FALSE(d2.should_abort);

    // 回退到 52.5m（distance=-2.5m，仍在滞回阈值 -2.0m 外）：保持越界并满防抖触发中止
    auto d3 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(52.5f, 0.0f, -10.0f), std::nullopt, 1700);
    EXPECT_TRUE(d3.should_abort);
    EXPECT_EQ(d3.abort_action, common::FenceAction::kReturn);
    guard.MarkAbortLatched();

    // 锁存后同架次不再重复触发中止
    auto d4 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(60.0f, 0.0f, -10.0f), std::nullopt, 2500);
    EXPECT_FALSE(d4.should_abort);
}

TEST(FenceGuardTest, InvalidZoneRejectedAndPreviousValidZonePreserved) {
    ScopedLogMute mute;
    FenceGuard guard(MakeFenceConfig(true));
    ASSERT_FALSE(
        guard.ApplyZone(MakeSquareZone(1, 2, 50.0, common::FenceAction::kReturn))
            .has_value());

    // 注入退化 2 顶点非法区域：必须忽略且保留旧区域 1/2
    common::FenceZone bad = MakeSquareZone(9, 1, 50.0, common::FenceAction::kLand);
    bad.vertices.resize(2);
    guard.ApplyZone(bad);
    ASSERT_TRUE(guard.CurrentZone().has_value());
    EXPECT_EQ(guard.CurrentZone()->zone_id, 1U);
    EXPECT_EQ(guard.CurrentZone()->version, 2U);
    EXPECT_TRUE(guard.MatchesAssignmentZone(1U, 2U));
    EXPECT_FALSE(guard.MatchesAssignmentZone(9U, 1U));
}

TEST(FenceGuardTest, TargetOutsideHoldSuppressesAbortAndReleasesAfterHold) {
    ScopedLogMute mute;
    FenceGuard guard(MakeFenceConfig(true));
    guard.ApplyZone(MakeSquareZone(1, 1, 50.0, common::FenceAction::kReturn));

    common::TargetState out_target;
    out_target.valid = true;
    out_target.header.frame_id = 3;
    out_target.pos_x_m = 70.0f;  // 围栏外
    out_target.pos_y_m = 0.0f;

    // 飞机在区内(10,0)，目标在区外(70,0) → 进入目标出区保持并冻结保持点
    auto d1 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(10.0f, 0.0f, -10.0f), out_target, 1000);
    EXPECT_TRUE(d1.target_outside_hold_active);
    EXPECT_FALSE(d1.should_abort);
    EXPECT_NEAR(guard.TargetOutsideHoldPoint().north_m, 10.0, 1e-3);

    // 保持期间即便飞机短暂越界满防抖，也被目标出区保持接管、不触发 return
    auto d2 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(60.0f, 0.0f, -10.0f), out_target, 2000);
    EXPECT_TRUE(d2.target_outside_hold_active);
    EXPECT_FALSE(d2.should_abort);

    // 目标回到区内深处(20,0，距边界 30m >= 15m) 且飞机回区内(10,0)，持续满 1000ms 解除
    common::TargetState in_target = out_target;
    in_target.pos_x_m = 20.0f;
    auto d3 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(10.0f, 0.0f, -10.0f), in_target, 2100);
    EXPECT_TRUE(d3.target_outside_hold_active);
    auto d4 = guard.Update(common::MissionState::kGpsApproach,
                           MakeFlight(10.0f, 0.0f, -10.0f), in_target, 3200);
    EXPECT_FALSE(d4.target_outside_hold_active);
}

struct FenceStep {
    bool reset_sortie = false;
    bool apply_bad_zone = false;
    common::MissionState state = common::MissionState::kGpsApproach;
    float own_x = 0.0f;
    float own_y = 0.0f;
    float own_z = -10.0f;
    bool has_target = true;
    float tgt_x = 0.0f;
    float tgt_y = 0.0f;
    uint64_t dt_ms = 200;
};

TEST(FenceGuardPbt, DisabledNeverAbortsAndStateActionInvariantsHold) {
    ScopedLogMute mute;
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 30;
    cfg.max_steps = 100;
    cfg.base_seed = 0xFE4C0001ULL;

    auto gen = [](std::mt19937_64& rng) -> FenceStep {
        std::bernoulli_distribution small_d(0.06);
        std::uniform_int_distribution<int> st_d(0, 5);
        std::uniform_real_distribution<float> xy_d(-90.0f, 90.0f);
        std::uniform_real_distribution<float> z_d(-75.0f, -2.0f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 700);
        constexpr common::MissionState kStates[] = {
            common::MissionState::kReady,
            common::MissionState::kArming,
            common::MissionState::kGpsApproach,
            common::MissionState::kVisualTracking,
            common::MissionState::kReturnHome,
            common::MissionState::kLanding,
        };
        FenceStep s;
        s.reset_sortie = small_d(rng);
        s.apply_bad_zone = small_d(rng);
        s.state = kStates[st_d(rng)];
        s.own_x = xy_d(rng);
        s.own_y = xy_d(rng);
        s.own_z = z_d(rng);
        s.has_target = !small_d(rng);
        s.tgt_x = xy_d(rng);
        s.tgt_y = xy_d(rng);
        s.dt_ms = dt_d(rng);
        return s;
    };

    auto run = [](const std::vector<FenceStep>& steps)
        -> std::optional<std::string> {
        FenceGuard guard(MakeFenceConfig(true));
        FenceGuard disabled_guard(MakeFenceConfig(false));
        const auto valid_zone =
            MakeSquareZone(1, 1, 50.0, common::FenceAction::kReturn, 50.0);
        guard.ApplyZone(valid_zone);
        disabled_guard.ApplyZone(valid_zone);

        uint64_t now_ms = 5000;
        int aborts_since_reset = 0;

        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& s = steps[i];
            now_ms += s.dt_ms;

            if (s.reset_sortie) {
                guard.ResetSortie();
                aborts_since_reset = 0;
                continue;
            }
            if (s.apply_bad_zone) {
                common::FenceZone bad = valid_zone;
                bad.vertices.resize(2);
                guard.ApplyZone(bad);
                if (!guard.CurrentZone().has_value() ||
                    guard.CurrentZone()->zone_id != 1U) {
                    return "步骤 " + std::to_string(i) +
                           ": 非法区域覆盖了已有有效区域";
                }
            }

            const auto flight = MakeFlight(s.own_x, s.own_y, s.own_z);
            std::optional<common::TargetState> tgt;
            if (s.has_target) {
                common::TargetState t;
                t.valid = true;
                t.header.frame_id = 3;
                t.pos_x_m = s.tgt_x;
                t.pos_y_m = s.tgt_y;
                tgt = t;
            }

            // 不变量 1：enabled=false 绝不触发中止或原地保持
            const auto d_off = disabled_guard.Update(s.state, flight, tgt, now_ms);
            if (d_off.should_abort || d_off.hold_active) {
                return "步骤 " + std::to_string(i) +
                       ": fence.enabled=false 却触发了越界动作";
            }

            const auto d = guard.Update(s.state, flight, tgt, now_ms);
            if (d.should_abort) {
                // 模拟状态机锁存
                if (s.state != common::MissionState::kArming &&
                    s.state != common::MissionState::kTakeoff) {
                    guard.MarkAbortLatched();
                    ++aborts_since_reset;
                }
                // 不变量 2：非动作态（如 READY/RETURN_HOME/LANDING）绝不触发越界中止
                if (!FenceGuard::IsActionActiveState(s.state)) {
                    return "步骤 " + std::to_string(i) +
                           ": 非围栏动作态触发了越界中止";
                }
                // 不变量 3：目标出区保持激活时绝不同时触发 return/land 中止
                if (d.target_outside_hold_active) {
                    return "步骤 " + std::to_string(i) +
                           ": 目标出区保持激活时仍触发了越界中止";
                }
                // 不变量 4：单架次最多触发 1 次非起飞段中止
                if (aborts_since_reset > 1) {
                    return "步骤 " + std::to_string(i) +
                           ": 同架次重复触发越界中止";
                }
            }
            // 不变量 5：目标出区保持仅在 S5/S6/S7 激活
            if (d.target_outside_hold_active &&
                !FenceGuard::IsTargetOutsideHoldState(s.state)) {
                return "步骤 " + std::to_string(i) +
                       ": 非 S5/S6/S7 状态激活了目标出区保持";
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const FenceStep& s) {
        std::ostringstream oss;
        oss << "Step(state=" << static_cast<int>(s.state) << ", own=(" << s.own_x
            << "," << s.own_y << "," << s.own_z << "), tgt=(" << s.tgt_x << ","
            << s.tgt_y << "), dt=" << s.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("FenceGuard 围栏动作与目标出区保持安全不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
