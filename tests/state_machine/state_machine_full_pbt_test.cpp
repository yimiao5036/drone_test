/**
 * @file state_machine_full_pbt_test.cpp
 * @brief 整机 MissionStateMachine（S0~S16 全链 9 大协作者真实联动）
 *        0ms 无线程单步集成测试 + 全局安全不变量 Stateful PBT。
 *
 * 与单模块单测互补：此处不 mock 任何内部协作者，直接通过
 * `StartManualForTest` / `StepOnceForTest` 按虚拟时钟以 0ms 驱动整台
 * `MissionStateMachine`，检验跨模块交织事件下的全局安全不变量：
 *   G1. 单架次内 187 发射触发最多 1 次，且在只读/非 S10 态绝不发射；
 *   G2. 离地后（S4~S14）绝不发送 MAV_CMD_COMPONENT_ARM_DISARM(400, 0)；
 *   G3. 分层架构：估计器异常纯观测，绝不主动发送 DO_SET_MODE(HOLD 4/3) 干预 PX4 底层；
 *   G4. 飞控在线且 armed/未落地时，65020 重置/关机/重启程序绝不放行；
 *   G5. 全部状态迁移符合 S0~S16 合法边（S14/S16 终态不自发回跳空中态）；
 *   G6. 全链路输出的每一条 ControlIntent 数值均为有限值；
 *   G7. 只读装配（未注入 command_sender）绝不发命令、不进入 S3 起飞。
 *
 * 2026-12-23 新增 `MissionStateMachine + FlightController` 联合 0ms 闭环回归：
 *   - 气压主高急爬升 + EKF 高度阶跃重置：上层不切 HOLD、控制器重锚定不砸地；
 *   - PX4 原生保护接管 / 任务故障 / 起飞地面中止 / S13b 交段：1 拍内即时撤控输出 valid=false。
 */
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "common/topic.h"
#include "communication/px4_link.h"
#include "control/flight_controller.h"
#include "perception/target_estimator.h"
#include "state_machine/mission_state_machine.h"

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

class FakeEstimatorDiagnostics final : public perception::ITargetEstimator {
public:
    bool Start() override { return true; }
    void Stop() override {}
    bool IsRunning() const override { return true; }
    void SetGroundTargetInput(
        common::Topic<common::GroundStationTarget>&) override {}
    void SetFlightStateInput(
        common::Topic<common::FlightStateSnapshot>&) override {}
    void SetVisualDistanceInput(
        common::Topic<common::StereoTargetDistance>&) override {}
    common::Topic<common::TargetState>& EstimatedOutput() override {
        return dummy_;
    }
    common::TargetState LastState() const override { return {}; }
    uint64_t UpdateCount() const override { return 0; }
    uint64_t VisualUpdateCount() const override { return 0; }
    uint64_t ErrorCount() const override { return 0; }
    double LastVisualInnovationM() const override {
        return innovation_m_.load(std::memory_order_acquire);
    }
    void SetInnovationM(double m) {
        innovation_m_.store(m, std::memory_order_release);
    }

private:
    common::Topic<common::TargetState> dummy_;
    std::atomic<double> innovation_m_{0.5};
};

MissionStateMachineConfig MakeFullTestConfig(bool enable_interception = true) {
    MissionStateMachineConfig cfg;
    cfg.test_hooks_enabled = true;
    cfg.intent_valid_for = 300ms;
    cfg.visual_stale = 250ms;
    cfg.distance_stale = 500ms;
    cfg.handover.enter_s6_lock_frames = 3;
    cfg.handover.enter_s6_range_window_frames = 4;
    cfg.handover.enter_s6_range_min_valid_frames = 3;
    cfg.handover.exit_lost_frames = 3;
    cfg.handover.timeout = 1000ms;
    cfg.handover.distance_lost_ms = 600ms;
    cfg.handover.fow_margin_deg = 5.0;
    cfg.handover.innovation_gate_m = 5.0;
    cfg.tracking.camera.image_width = 1280;
    cfg.tracking.camera.image_height = 720;
    cfg.tracking.camera.fx_px = 1000.0;
    cfg.tracking.camera.fy_px = 1000.0;
    cfg.tracking.camera.cx_px = 640.0;
    cfg.tracking.camera.cy_px = 360.0;

    cfg.takeoff.height_m = 5.0;
    cfg.takeoff.climb_rate_mps = 2.0;
    cfg.takeoff.bootstrap_lead = 300ms;
    cfg.takeoff.mode_timeout = 1000ms;
    cfg.takeoff.arm_timeout = 1000ms;
    cfg.takeoff.stable_time = 200ms;
    cfg.takeoff.target_wait_timeout = 5000ms;
    cfg.takeoff.target_lost_timeout = 3000ms;
    cfg.takeoff.target_hold_max = 4000ms;
    cfg.takeoff.battery_low_debounce = 300ms;

    cfg.interception.enabled = enable_interception;
    cfg.interception.auto_authorize = true;
    cfg.interception.enter_s9_lock_frames = 3;
    cfg.interception.min_range_m = 2.0;
    cfg.interception.max_range_m = 8.0;
    cfg.interception.min_battery_percent = 20;

    cfg.actuator.type = "single_pwm";
    cfg.actuator.net_channel = 5;
    cfg.actuator.reset_delay = 500ms;
    cfg.actuator.reset_settle = 200ms;

    cfg.return_home.enabled = true;
    cfg.return_home.altitude_m = 5.0;
    cfg.return_home.climb_rate_mps = 1.5;
    cfg.return_home.cruise_speed_mps = 4.0;
    cfg.return_home.arrival_radius_m = 1.5;
    cfg.return_home.arrival_vertical_m = 0.6;
    cfg.return_home.arrival_speed_mps = 0.5;
    cfg.return_home.arrival_hold = 200ms;
    cfg.return_home.command_retry = 300ms;
    cfg.return_home.fire_timeout = 1000ms;

    cfg.landing.enabled = true;
    cfg.landing.descend_target_ag_m = 1.5;
    cfg.landing.descend_speed_mps = 1.0;
    cfg.landing.descend_slow_speed_mps = 0.5;
    cfg.landing.descend_slow_zone_m = 2.5;
    cfg.landing.handover_alt_tolerance_m = 0.4;
    cfg.landing.handover_vz_mps = 0.4;
    cfg.landing.handover_horizontal_m = 1.0;
    cfg.landing.handover_hold = 200ms;
    cfg.landing.descent_timeout = 10000ms;

    cfg.fence.enabled = true;
    cfg.fence.zone_cache_path = "";  // 不读写磁盘缓存
    cfg.fence.default_half_side_m = 100.0;

    cfg.radar.enabled = false;

    cfg.estimator_guard.enabled = true;
    cfg.estimator_guard.z_jump_m = 3.0;
    cfg.estimator_guard.xy_jump_m = 6.0;
    cfg.estimator_guard.recover_verify_hold = 400ms;
    cfg.estimator_guard.recover_verify_timeout = 3000ms;
    cfg.estimator_guard.recover_offboard_timeout = 2000ms;
    cfg.estimator_guard.auto_recover_return = false;
    cfg.estimator_guard.max_recover_attempts = 2;

    cfg.mission.reset_reboot_px4 = true;
    cfg.mission.reboot_timeout = 5000ms;
    cfg.mission.reboot_retry = 2;
    cfg.mission.reboot_min_interval = 5000ms;
    return cfg;
}

common::FlightStateSnapshot MakeFlight(uint64_t now_ms, bool armed,
                                       uint8_t mode, uint8_t sub_mode,
                                       bool landed, float x, float y, float z,
                                       int battery_pct = 80) {
    common::FlightStateSnapshot f;
    f.header.receive_time_ms = now_ms;
    f.header.source_time_ms = now_ms;
    f.connected = true;
    f.armed = armed;
    f.flight_mode = mode;
    f.flight_sub_mode = sub_mode;
    f.landed_state_valid = true;
    f.landed = landed;
    f.gps_state_valid = true;
    f.gps_fix = true;
    f.gps_fix_type = 3;
    f.global_position_valid = true;
    f.latitude_1e7 = 300000000;
    f.longitude_1e7 = 1200000000;
    f.altitude_mm = 10000;
    f.home_valid = true;
    f.home_lat_1e7 = 300000000;
    f.home_lon_1e7 = 1200000000;
    f.home_altitude_mm = 10000;
    f.ned_ref_valid = true;
    f.ned_ref_lat_1e7 = 300000000;
    f.ned_ref_lon_1e7 = 1200000000;
    f.ned_ref_alt_mm = 10000;
    f.local_position_valid = true;
    f.local_position_time_valid = true;
    f.local_position_time_ms = now_ms;
    f.local_x_m = x;
    f.local_y_m = y;
    f.local_z_m = z;
    f.takeoff_ref_valid = true;
    f.takeoff_ref_local_z_m = 0.f;
    f.attitude_valid = true;
    f.attitude_time_valid = true;
    f.attitude_time_ms = now_ms;
    f.battery_valid = true;
    f.battery_remaining_valid = true;
    f.battery_remaining_pct = static_cast<float>(battery_pct);
    f.battery_low_threshold_valid = true;
    f.battery_low_threshold_pct = 20.f;
    f.low_battery_action_valid = true;
    f.low_battery_action = 0;
    f.estimator_status_valid = true;
    f.estimator_flags = 0x3F;
    f.estimator_status_time_ms = now_ms;
    f.baro_altitude_valid = true;
    f.baro_takeoff_ref_valid = true;
    f.baro_takeoff_ref_monotonic_m = 100.f;
    f.baro_monotonic_m = 100.f - z;
    return f;
}

common::MissionAssignment MakeAssign(uint64_t now_ms, uint32_t id,
                                     uint32_t target_id,
                                     uint16_t zone_id = 0,
                                     uint16_t zone_version = 0) {
    common::MissionAssignment a;
    a.protocol_version = 1;
    a.assignment_id = id;
    a.target_id = target_id;
    a.interceptor_type = 25;
    a.flags = 0x01;  // bit0: 授权自动起飞
    a.valid_for_ms = 30000;
    a.zone_id = zone_id;
    a.zone_version = zone_version;
    a.received_ms = now_ms;
    return a;
}

common::TargetState MakeEstimatedTarget(uint64_t now_ms, uint32_t target_id,
                                        float x, float y, float z) {
    common::TargetState t;
    t.header.receive_time_ms = now_ms;
    t.header.source_time_ms = now_ms;
    t.header.valid_for_ms = 1000;
    t.header.frame_id = 3;
    t.valid = true;
    t.target_id = target_id;
    t.pos_x_m = x;
    t.pos_y_m = y;
    t.pos_z_m = z;
    return t;
}

common::VisualTargetStatus MakeVisual(uint64_t now_ms, uint64_t seq,
                                      common::VisualTargetState st,
                                      int32_t track_id = 1) {
    common::VisualTargetStatus v;
    v.header.receive_time_ms = now_ms;
    v.header.source_time_ms = now_ms;
    v.last_observation_ms = now_ms;
    v.frame_sequence = seq;
    v.state = st;
    v.track_id = track_id;
    v.confidence = 0.9f;
    v.center_pixel_x = 640.f;
    v.center_pixel_y = 360.f;
    return v;
}

common::StereoTargetDistance MakeDist(uint64_t now_ms, float dist_m,
                                      bool valid = true,
                                      uint32_t track_id = 1) {
    common::StereoTargetDistance d;
    d.header.receive_time_ms = now_ms;
    d.header.source_time_ms = now_ms;
    d.valid = valid;
    d.forward_distance_m = dist_m;
    d.track_id = track_id;
    return d;
}

struct FullHarness {
    common::Topic<common::GroundStationTarget> ground_target;
    common::Topic<common::FlightStateSnapshot> flight;
    common::Topic<common::HealthStatus> health;
    common::Topic<common::TargetState> estimated;
    common::Topic<common::VisualTargetStatus> visual;
    common::Topic<common::StereoTargetDistance> distance;
    common::Topic<common::MissionAssignment> assignment;
    common::Topic<common::FenceZone> fence;
    common::Topic<common::MissionCommand> command;
    FakeEstimatorDiagnostics est_diag;
    FakeCommandSender sender;
    MissionStateMachine machine;
    common::Topic<common::ControlIntent>::Subscription intent_sub;
    common::Topic<common::MissionStatus>::Subscription status_sub;
    common::Topic<common::MissionCommandAck>::Subscription cmd_ack_sub;
    std::atomic<int> lifecycle_callback_count{0};

    explicit FullHarness(const MissionStateMachineConfig& cfg,
                         bool bind_command_sender = true)
        : machine(cfg) {
        machine.SetInputs(ground_target, flight, health);
        machine.SetEstimationInputs(estimated, visual, distance);
        machine.SetEstimationDiagnostics(&est_diag);
        machine.SetAssignmentInput(assignment);
        machine.SetFenceInput(fence);
        machine.SetMissionCommandInput(command);
        if (bind_command_sender) {
            machine.SetCommandSender(&sender);
        }
        machine.SetHostLifecycleCallback([this](common::HostLifecycleAction) {
            lifecycle_callback_count.fetch_add(1, std::memory_order_relaxed);
        });
        intent_sub = machine.IntentOutput().Subscribe(16);
        status_sub = machine.StatusOutput().Subscribe(16);
        cmd_ack_sub = machine.MissionCommandAckOutput().Subscribe(16);
    }

    std::pair<uint16_t, uint16_t> LatestZoneIdVersion() {
        uint16_t zid = 0;
        uint16_t zver = 0;
        while (auto s = status_sub.TryTake()) {
            zid = (*s)->zone_id;
            zver = (*s)->zone_version;
        }
        return {zid, zver};
    }
};

bool IsLegalStateEdge(common::MissionState from, common::MissionState to) {
    if (from == to) return true;
    // 终态 S14 只能通过 65020 重置回 S1/S2，绝不能自发跳回空中态 S3~S13
    if (from == common::MissionState::kDisarmed) {
        return to == common::MissionState::kSelfCheck ||
               to == common::MissionState::kReady;
    }
    // 终态 S16（FAILSAFE）在本测试中未重启进程，绝不允许自行退出
    if (from == common::MissionState::kFailsafe) {
        return false;
    }
    // S13 降落只能收口到 S14 或进入 S16（或经重置回 S1/S2）
    if (from == common::MissionState::kLanding) {
        return to == common::MissionState::kDisarmed ||
               to == common::MissionState::kFailsafe ||
               to == common::MissionState::kSelfCheck ||
               to == common::MissionState::kReady;
    }
    return true;
}

TEST(StateMachineFullPbtTest, FullSortieLifecycleZeroMs) {
    ScopedLogMute mute;
    FullHarness h(MakeFullTestConfig(true), true);
    uint64_t t = 1000;
    ASSERT_TRUE(h.machine.StartManualForTest(t));
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kSelfCheck);

    // 1. S1 → S2 READY（同时从 Home 生成默认围栏）
    t += 100;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kReady);
    // 推一拍 500ms 刷新 65013 读取生效默认围栏 id/version
    t += 500;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    const auto [zid, zver] = h.LatestZoneIdVersion();

    // 2. 65014 分配 → S3 ARMING
    t += 100;
    (void)h.assignment.Publish(
        std::make_shared<const common::MissionAssignment>(
            MakeAssign(t, 101, 7, zid, zver)));
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kArming);

    // 3. S3 bootstrap_lead(300ms) → 176 Offboard → 400 ARM → S4 TAKEOFF
    t += 350;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    h.sender.SimulateAck(176, 0, t);

    t += 100;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 6, 0, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    h.sender.SimulateAck(400, 0, t);

    t += 100;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, true, 6, 0, false, 0.f, 0.f, -0.5f)));
    h.machine.StepOnceForTest(t);
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kTakeoff);

    // 4. S4 爬升到 5m 并稳定 200ms → S5 GPS_APPROACH
    for (int i = 0;
         i < 40 && h.machine.CurrentState() == common::MissionState::kTakeoff;
         ++i) {
        t += 100;
        const float z =
            std::max(-5.0f, -0.5f - 0.25f * static_cast<float>(i + 1));
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, true, 6, 0, false, 0.f, 0.f, z)));
        h.machine.StepOnceForTest(t);
    }
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kGpsApproach);

    // 5. S5 注入估计目标 + 连续 LOCKED + 双目 10m（射程外）→ S6 → S7
    uint64_t seq = 0;
    for (int i = 0; i < 4; ++i) {
        t += 100;
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, true, 6, 0, false, 0.f, 0.f, -5.f)));
        (void)h.estimated.Publish(std::make_shared<const common::TargetState>(
            MakeEstimatedTarget(t, 7, 10.f, 0.f, -5.f)));
        (void)h.visual.Publish(
            std::make_shared<const common::VisualTargetStatus>(
                MakeVisual(t, ++seq, common::VisualTargetState::kLocked, 1)));
        (void)h.distance.Publish(
            std::make_shared<const common::StereoTargetDistance>(
                MakeDist(t, 10.0f, true, 1)));
        h.machine.StepOnceForTest(t);
    }
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kVisualTracking);

    // 6. S7 → S9 → S10(187 发射) → S11 → S12 返航
    for (int i = 0; i < 8 &&
                    h.machine.CurrentState() != common::MissionState::kReturnHome;
         ++i) {
        t += 100;
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, true, 6, 0, false, 0.f, 0.f, -5.f)));
        (void)h.estimated.Publish(std::make_shared<const common::TargetState>(
            MakeEstimatedTarget(t, 7, 5.f, 0.f, -5.f)));
        (void)h.visual.Publish(
            std::make_shared<const common::VisualTargetStatus>(
                MakeVisual(t, ++seq, common::VisualTargetState::kLocked, 1)));
        (void)h.distance.Publish(
            std::make_shared<const common::StereoTargetDistance>(
                MakeDist(t, 5.0f, true, 1)));
        h.machine.StepOnceForTest(t);
        if (!h.sender.History().empty() &&
            h.sender.History().back().command == 187U) {
            h.sender.SimulateAck(187, 0, t);
        }
    }
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kReturnHome);

    // 7. S12 到达 Home 附近稳定 200ms → S13 LANDING
    for (int i = 0;
         i < 6 && h.machine.CurrentState() == common::MissionState::kReturnHome;
         ++i) {
        t += 100;
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, true, 6, 0, false, 0.2f, 0.1f, -5.f)));
        h.machine.StepOnceForTest(t);
    }
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kLanding);

    // 8. S13a 平滑下降到 1.5m 交段 S13b AUTO.LAND → landed+!armed → S14 DISARMED
    float land_z = -5.0f;
    for (int i = 0;
         i < 25 && h.machine.CurrentState() == common::MissionState::kLanding;
         ++i) {
        t += 100;
        land_z = std::min(-1.5f, land_z + 0.4f);
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, true, 6, 0, false, 0.f, 0.f, land_z)));
        h.machine.StepOnceForTest(t);
    }
    t += 100;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 4, 6, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kDisarmed);

    // 确认整程 187 触发恰好 1 次，且全程 0 次空中 DISARM(400, 0)
    int fire_187 = 0;
    int disarm_400 = 0;
    for (const auto& rec : h.sender.History()) {
        if (rec.command == 187U && std::fabs(rec.params[4]) > 0.01f) ++fire_187;
        if (rec.command == 400U && rec.params[0] < 0.5f) ++disarm_400;
    }
    EXPECT_EQ(fire_187, 1);
    EXPECT_EQ(disarm_400, 0);
}

TEST(StateMachineFullPbtTest, FullFsmEstimatorAnomalyIsPureObservationWithoutHoldTakeover) {
    ScopedLogMute mute;
    FullHarness h(MakeFullTestConfig(false), true);
    uint64_t t = 1000;
    ASSERT_TRUE(h.machine.StartManualForTest(t));

    // 就绪并预置一次空中任务
    t += 100;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f)));
    h.machine.StepOnceForTest(t);
    h.machine.SeedAcceptedAssignmentForTest(MakeAssign(t, 201, 7));
    h.machine.ForceStateForTest(common::MissionState::kGpsApproach);

    // 正常空中两拍建立基线，再注入 5.5m Z 跳变（模拟气压主高急爬升 EKF 高度重置）
    for (int i = 0; i < 2; ++i) {
        t += 100;
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, true, 6, 0, false, 10.f, 0.f, -5.f)));
        h.machine.StepOnceForTest(t);
    }
    t += 100;
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, true, 6, 0, false, 10.f, 0.f, -10.5f)));
    h.machine.StepOnceForTest(t);

    // 分层架构断言：仅记录纯观测严重度，绝不冻结、绝不发 DO_SET_MODE(HOLD 4/3) 抢控
    EXPECT_EQ(h.machine.EstimatorGuardSeverity(), EstimatorSeverity::kFault);
    EXPECT_FALSE(h.machine.EstimatorDegraded());
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kGpsApproach);
    for (const auto& rec : h.sender.History()) {
        EXPECT_FALSE(rec.command == 176U && rec.params[1] == 4.0f &&
                     rec.params[2] == 3.0f)
            << "分层架构下机载绝不得因 EKF 高度重置主动发 DO_SET_MODE(HOLD 4/3)";
    }

    // 地面站发 65020 主动返航照常受理并切入 S12 返航（不被估计器假冻结阻断）
    t += 100;
    common::MissionCommand ret;
    ret.protocol_version = 1;
    ret.command_id = 55;
    ret.type = common::MissionCommandType::kReturnHome;
    ret.received_ms = t;
    (void)h.command.Publish(std::make_shared<const common::MissionCommand>(ret));
    (void)h.flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
        MakeFlight(t, true, 6, 0, false, 10.f, 0.f, -10.5f)));
    h.machine.StepOnceForTest(t);
    EXPECT_EQ(h.machine.CurrentState(), common::MissionState::kReturnHome);
}

struct FullFsmAction {
    int kind = 0;
    uint32_t id = 1;
    float x = 0.f;
    float y = 0.f;
    float z = -5.f;
    int battery = 80;
    bool armed = false;
    bool landed = true;
    uint8_t mode = 4;
    uint8_t sub_mode = 3;
    bool vis_locked = false;
    float dist_m = 5.f;
    uint64_t dt_ms = 100;
};

TEST(StateMachineFullPbtTest, FullFsmStatefulPbtGlobalSafetyInvariants) {
    ScopedLogMute mute;
    const auto cfg = MakeFullTestConfig(true);
    PbtConfig pbt;
    pbt.trials = 120;
    pbt.min_steps = 25;
    pbt.max_steps = 80;

    auto gen = [](std::mt19937_64& rng) {
        std::uniform_int_distribution<int> kind_d(0, 11);
        std::uniform_int_distribution<uint32_t> id_d(1, 20);
        std::uniform_real_distribution<float> xy_d(-25.f, 25.f);
        std::uniform_real_distribution<float> z_d(-12.f, 0.f);
        std::uniform_int_distribution<int> bat_d(10, 95);
        std::bernoulli_distribution half(0.5);
        std::uniform_real_distribution<float> dist_d(1.5f, 12.f);
        std::uniform_int_distribution<uint64_t> dt_d(50, 400);
        FullFsmAction a;
        a.kind = kind_d(rng);
        a.id = id_d(rng);
        a.x = xy_d(rng);
        a.y = xy_d(rng);
        a.z = z_d(rng);
        a.battery = bat_d(rng);
        a.armed = half(rng);
        a.landed = !a.armed || half(rng);
        if (a.armed && !a.landed) {
            a.mode = 6;
            a.sub_mode = 0;
        } else {
            a.mode = 4;
            a.sub_mode = 3;
        }
        a.vis_locked = half(rng);
        a.dist_m = dist_d(rng);
        a.dt_ms = dt_d(rng);
        return a;
    };

    auto run = [&](const std::vector<FullFsmAction>& actions)
        -> std::optional<std::string> {
        FullHarness h(cfg, true);
        uint64_t t = 1000;
        if (!h.machine.StartManualForTest(t)) {
            return "StartManualForTest 失败";
        }
        uint64_t vis_seq = 0;
        size_t seen_cmds = 0;
        int fire_187_this_sortie = 0;
        auto prev_state = h.machine.CurrentState();

        for (size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            t += a.dt_ms;

            auto f = MakeFlight(t, a.armed, a.mode, a.sub_mode, a.landed,
                                a.x, a.y, a.landed ? 0.f : a.z, a.battery);
            if (a.kind == 9) {
                f.estimator_flags = 0x100;  // accel_error → L2
            }
            (void)h.flight.Publish(
                std::make_shared<const common::FlightStateSnapshot>(f));

            if (a.kind == 0) {
                const auto [zid, zver] = h.LatestZoneIdVersion();
                (void)h.assignment.Publish(
                    std::make_shared<const common::MissionAssignment>(
                        MakeAssign(t, a.id, 7, zid, zver)));
            } else if (a.kind == 1) {
                common::MissionCommand mc;
                mc.protocol_version = 1;
                mc.command_id = a.id;
                mc.type = common::MissionCommandType::kReturnHome;
                mc.received_ms = t;
                (void)h.command.Publish(
                    std::make_shared<const common::MissionCommand>(mc));
            } else if (a.kind == 2) {
                common::MissionCommand mc;
                mc.protocol_version = 1;
                mc.command_id = a.id + 100;
                mc.type = common::MissionCommandType::kResetState;
                mc.received_ms = t;
                (void)h.command.Publish(
                    std::make_shared<const common::MissionCommand>(mc));
            } else if (a.kind == 3) {
                common::MissionCommand mc;
                mc.protocol_version = 1;
                mc.command_id = a.id + 200;
                mc.type = common::MissionCommandType::kRestartApp;
                mc.received_ms = t;
                (void)h.command.Publish(
                    std::make_shared<const common::MissionCommand>(mc));
            } else if (a.kind >= 4 && a.kind <= 7) {
                (void)h.estimated.Publish(
                    std::make_shared<const common::TargetState>(
                        MakeEstimatedTarget(t, 7, a.x + 4.f, a.y, -5.f)));
                (void)h.visual.Publish(
                    std::make_shared<const common::VisualTargetStatus>(MakeVisual(
                        t, ++vis_seq,
                        a.vis_locked ? common::VisualTargetState::kLocked
                                     : common::VisualTargetState::kLost,
                        1)));
                (void)h.distance.Publish(
                    std::make_shared<const common::StereoTargetDistance>(
                        MakeDist(t, a.dist_m, a.vis_locked, 1)));
            }

            const int prev_lifecycle =
                h.lifecycle_callback_count.load(std::memory_order_relaxed);
            h.machine.StepOnceForTest(t);
            const auto cur_state = h.machine.CurrentState();

            // G5: 状态转移边合法性
            if (!IsLegalStateEdge(prev_state, cur_state)) {
                return "步骤 " + std::to_string(i) + ": 非法状态转移 " +
                       std::to_string(static_cast<int>(prev_state)) + " -> " +
                       std::to_string(static_cast<int>(cur_state));
            }
            if (prev_state == common::MissionState::kDisarmed &&
                (cur_state == common::MissionState::kSelfCheck ||
                 cur_state == common::MissionState::kReady)) {
                fire_187_this_sortie = 0;
            }

            // 检查本拍新增命令
            const auto& hist = h.sender.History();
            for (; seen_cmds < hist.size(); ++seen_cmds) {
                const auto& rec = hist[seen_cmds];
                // G2: 空中（!f.landed）或非 S3/S4 地面起飞中止态（尤其是 S13 降落段）绝不发 DISARM(400, 0)
                const bool ground_takeoff_abort_allowed =
                    f.landed_state_valid && f.landed &&
                    (prev_state == common::MissionState::kArming ||
                     prev_state == common::MissionState::kTakeoff);
                if (rec.command == 400U && rec.params[0] < 0.5f &&
                    !ground_takeoff_abort_allowed) {
                    return "步骤 " + std::to_string(i) +
                           ": 空中或非 S3/S4 地面中止态违规发送 DISARM(400, 0)";
                }
                // G1: 单架次 187 触发最多 1 次
                if (rec.command == 187U && std::fabs(rec.params[4]) > 0.01f) {
                    ++fire_187_this_sortie;
                    if (fire_187_this_sortie > 1) {
                        return "步骤 " + std::to_string(i) +
                               ": 单架次 187 拦截触发超过 1 次";
                    }
                    h.sender.SimulateAck(187, 0, t);
                }
                // G3: 分层架构红线：绝不主动发送 DO_SET_MODE(HOLD 4/3) 干预 PX4 底层
                if (rec.command == 176U && rec.params[1] == 4.0f &&
                    rec.params[2] == 3.0f) {
                    return "步骤 " + std::to_string(i) +
                           ": 违规发送 DO_SET_MODE(HOLD 4/3) 干预 PX4 底层";
                }
                // G4: 飞控在线且 armed/未落地时绝不发 246 重启
                if (rec.command == 246U && (f.armed || !f.landed)) {
                    return "步骤 " + std::to_string(i) +
                           ": 空中或解锁态违规发送 246 重启飞控";
                }
            }
            if (h.machine.EstimatorDegraded()) {
                return "步骤 " + std::to_string(i) +
                       ": 分层架构下 EstimatorDegraded 违规置位";
            }
            // G4: 飞控在线且 armed/未落地时绝不触发宿主机重启回调
            if ((f.armed || !f.landed) &&
                h.lifecycle_callback_count.load(std::memory_order_relaxed) >
                    prev_lifecycle) {
                return "步骤 " + std::to_string(i) +
                       ": 空中或解锁态违规触发宿主机生命周期回调";
            }

            // G6: 所有发布的 ControlIntent 数值必须有限
            while (auto intent = h.intent_sub.TryTake()) {
                const auto& it = **intent;
                if (!std::isfinite(it.target_x) || !std::isfinite(it.target_y) ||
                    !std::isfinite(it.target_z) ||
                    !std::isfinite(it.max_speed_mps)) {
                    return "步骤 " + std::to_string(i) +
                           ": 发布含非有限值的 ControlIntent";
                }
            }

            prev_state = cur_state;
        }
        return std::nullopt;
    };

    auto fmt = [](const FullFsmAction& a) {
        std::ostringstream oss;
        oss << "Act(k=" << a.kind << ", id=" << a.id << ", arm=" << a.armed
            << ", lnd=" << a.landed << ", bat=" << a.battery
            << ", dt=" << a.dt_ms << ")";
        return oss.str();
    };

    CheckStatefulProperty("MissionStateMachine 整机S0~S16跨模块全局安全不变量",
                          pbt, gen, run, fmt);
}

TEST(StateMachineFullPbtTest, ReadOnlyAssemblyNeverSendsCommandOrArms) {
    ScopedLogMute mute;
    FullHarness h(MakeFullTestConfig(true), /*bind_command_sender=*/false);
    uint64_t t = 1000;
    ASSERT_TRUE(h.machine.StartManualForTest(t));

    for (int i = 0; i < 20; ++i) {
        t += 100;
        (void)h.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f)));
        if (i == 2) {
            (void)h.assignment.Publish(
                std::make_shared<const common::MissionAssignment>(
                    MakeAssign(t, 1, 7)));
        }
        h.machine.StepOnceForTest(t);
        EXPECT_NE(h.machine.CurrentState(), common::MissionState::kArming);
        EXPECT_NE(h.machine.CurrentState(), common::MissionState::kTakeoff);
    }
    EXPECT_TRUE(h.sender.History().empty());
}

// ============================================================================
// MissionStateMachine + FlightController 联合 0ms 闭环回归（2026-12-23 分层架构）
// ============================================================================

class ClosedLoopStubPx4Link final : public communication::IPx4Link {
public:
    bool Start() override { return true; }
    void Stop() override {}
    bool IsRunning() const override { return true; }
    bool IsConnected() const override { return LatestState().connected; }
    void SetInput(common::Topic<common::Px4Setpoint>&) override {}
    common::Topic<common::FlightStateSnapshot>& StateOutput() override {
        return state_topic_;
    }
    common::FlightStateSnapshot LatestState() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return state_;
    }
    void SetState(const common::FlightStateSnapshot& snap) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            state_ = snap;
        }
        (void)state_topic_.Publish(
            std::make_shared<const common::FlightStateSnapshot>(snap));
    }
    bool SendCommand(uint16_t, float, float, float, float, float, float,
                     float) override {
        return true;
    }
    uint64_t AckMatchCount() const override { return 0; }
    uint64_t AckTimeoutCount() const override { return 0; }
    common::CommandAckStatus AckStatus() const override { return {}; }
    void CancelPendingCommands() override {}
    uint64_t SetpointSendCount() const override { return 0; }
    uint64_t ReceiveCount() const override { return 0; }
    uint64_t ErrorCount() const override { return 0; }

private:
    mutable std::mutex mutex_;
    common::FlightStateSnapshot state_{};
    common::Topic<common::FlightStateSnapshot> state_topic_;
};

config::FlightControllerConfig MakeClosedLoopControllerConfig() {
    config::FlightControllerConfig cfg;
    cfg.period = 50ms;
    cfg.intent_timeout = 300ms;
    cfg.coast_timeout = 1000ms;
    cfg.bootstrap_timeout = 5000ms;
    cfg.max_speed_mps = 10.0;
    cfg.max_accel_mps2 = 3.0;
    cfg.max_feedforward_mps = 10.0;
    cfg.position_guide_speed_mps = 6.0;
    cfg.position_guide_vz_mps = 1.5;
    cfg.enable_position_velocity_feedforward = true;
    return cfg;
}

// 闭环回归 1（气压主高急爬升 + EKF 高度阶跃重置事故防护）：
// 真实串联 MissionStateMachine → FlightController → StubPx4Link，验证：
//   1) 急爬升时 PX4 EKF 发生 5.5m 高度重置（-5m → -10.5m），上层 0 次发 DO_SET_MODE(HOLD)；
//   2) 即使状态机尚未刷新新意图（10Hz vs 控制器 20Hz），FlightController 当拍立即重锚定到
//      -10.5m 且清空前馈，绝不下发旧基准高度导致猛降砸地；
//   3) 状态机在下一拍拿到新 EKF 高度后继续正常推进任务。
TEST(StateMachineFullPbtTest,
     ClosedLoop_BaroRapidClimbEkfHeightResetDoesNotTakeoverOrDive) {
    ScopedLogMute mute;
    auto fsm_cfg = MakeFullTestConfig(false);
    fsm_cfg.estimator_guard.enabled = true;  // 即使开启纯观测也不得切 HOLD

    ClosedLoopStubPx4Link px4_link;
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::HealthStatus> health;
    common::Topic<common::TargetState> estimated;
    common::Topic<common::VisualTargetStatus> visual;
    common::Topic<common::StereoTargetDistance> distance;
    FakeEstimatorDiagnostics est_diag;
    FakeCommandSender sender;

    MissionStateMachine machine(fsm_cfg);
    machine.SetInputs(ground, px4_link.StateOutput(), health);
    machine.SetEstimationInputs(estimated, visual, distance);
    machine.SetEstimationDiagnostics(&est_diag);
    machine.SetCommandSender(&sender);

    control::FlightController controller(MakeClosedLoopControllerConfig());
    controller.SetInput(machine.IntentOutput());
    controller.SetPx4LinkSource(&px4_link);
    controller.SetFencePolygonSource(&machine);
    auto sp_sub = controller.SetpointOutput().Subscribe(64);

    uint64_t t = 1000;
    ASSERT_TRUE(machine.StartManualForTest(t));

    // 就绪并切入空中 S5 GPS_APPROACH，目标在前方 (30, 0, -6)
    t += 100;
    px4_link.SetState(MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f));
    machine.StepOnceForTest(t);
    machine.SeedAcceptedAssignmentForTest(MakeAssign(t, 301, 7));
    machine.ForceStateForTest(common::MissionState::kGpsApproach);

    // 正常爬升/接近两拍：z=-5.0m，状态机发位置引导目标 z=-6.0m
    for (int i = 0; i < 2; ++i) {
        t += 100;
        auto f = MakeFlight(t, true, 6, 0, false, 5.f, 0.f, -5.0f);
        f.vz_mps = -1.0f;
        px4_link.SetState(f);
        (void)estimated.Publish(std::make_shared<const common::TargetState>(
            MakeEstimatedTarget(t, 7, 30.f, 0.f, -6.0f)));
        machine.StepOnceForTest(t);
        controller.TestTick(t);
    }
    ASSERT_EQ(controller.Authority(), control::ControlAuthority::kActive);
    while (sp_sub.TryTake().has_value()) {
    }

    // 仅过 50ms（状态机 10Hz 尚未拍进，控制器 20Hz 先到！），
    // PX4 EKF2 发生高度重置：local_z 从 -5.0m 突跳至 -10.5m（Δz=5.5m）。
    t += 50;
    auto jumped = MakeFlight(t, true, 6, 0, false, 5.f, 0.f, -10.5f);
    jumped.vz_mps = -1.0f;
    px4_link.SetState(jumped);
    controller.TestTick(t);

    auto sp_jump = sp_sub.TryTake();
    ASSERT_TRUE(sp_jump.has_value());
    EXPECT_TRUE((*sp_jump)->valid);
    EXPECT_EQ(controller.LocalPositionJumpReanchorCount(), 1U);
    EXPECT_LE((*sp_jump)->z, -10.0f)
        << "EKF 高度重置当拍绝不得发送重置前旧基准高度（-5m/-6m）导致猛降砸地";
    EXPECT_EQ((*sp_jump)->feedforward_valid_mask, 0U)
        << "EKF 重置当拍必须抑制旧速度前馈";

    // 再过 50ms 状态机收到跳变快照：纯观测不抢切 HOLD、不冻结，继续正常推进！
    t += 50;
    jumped = MakeFlight(t, true, 6, 0, false, 5.f, 0.f, -10.5f);
    px4_link.SetState(jumped);
    (void)estimated.Publish(std::make_shared<const common::TargetState>(
        MakeEstimatedTarget(t, 7, 30.f, 0.f, -10.5f)));
    machine.StepOnceForTest(t);
    controller.TestTick(t);

    EXPECT_FALSE(machine.EstimatorDegraded());
    EXPECT_EQ(machine.CurrentState(), common::MissionState::kGpsApproach);
    for (const auto& rec : sender.History()) {
        EXPECT_FALSE(rec.command == 176U && rec.params[1] == 4.0f &&
                     rec.params[2] == 3.0f)
            << "上层绝不得在 EKF 高度重置时发送 DO_SET_MODE(HOLD 4/3) 干预底层";
    }
    auto sp_after = sp_sub.TryTake();
    ASSERT_TRUE(sp_after.has_value());
    EXPECT_TRUE((*sp_after)->valid);
    EXPECT_LE((*sp_after)->z, -10.0f);
}

// 闭环回归 2（被动跟随底层接管 + 1 拍即时撤控）：
// 当 PX4 原生保护切出 Offboard（或飞手接管 / 执行器故障）时，状态机立刻发布单次撤控意图，
// FlightController 在 1 拍内（≤50ms）退出 ACTIVE 并发布 valid=false，绝不拖 300ms 旧意图。
TEST(StateMachineFullPbtTest, ClosedLoop_Px4NativeTakeoverRevokesControlInOneTick) {
    ScopedLogMute mute;
    ClosedLoopStubPx4Link px4_link;
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::HealthStatus> health;
    common::Topic<common::TargetState> estimated;
    common::Topic<common::VisualTargetStatus> visual;
    common::Topic<common::StereoTargetDistance> distance;
    FakeEstimatorDiagnostics est_diag;
    FakeCommandSender sender;

    MissionStateMachine machine(MakeFullTestConfig(false));
    machine.SetInputs(ground, px4_link.StateOutput(), health);
    machine.SetEstimationInputs(estimated, visual, distance);
    machine.SetEstimationDiagnostics(&est_diag);
    machine.SetCommandSender(&sender);

    control::FlightController controller(MakeClosedLoopControllerConfig());
    controller.SetInput(machine.IntentOutput());
    controller.SetPx4LinkSource(&px4_link);
    auto sp_sub = controller.SetpointOutput().Subscribe(64);

    uint64_t t = 1000;
    ASSERT_TRUE(machine.StartManualForTest(t));
    t += 100;
    px4_link.SetState(MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f));
    machine.StepOnceForTest(t);
    machine.SeedAcceptedAssignmentForTest(MakeAssign(t, 302, 7));
    machine.ForceStateForTest(common::MissionState::kGpsApproach);

    // 建立 ACTIVE 控制流
    t += 100;
    px4_link.SetState(MakeFlight(t, true, 6, 0, false, 5.f, 0.f, -5.f));
    (void)estimated.Publish(std::make_shared<const common::TargetState>(
        MakeEstimatedTarget(t, 7, 20.f, 0.f, -5.f)));
    machine.StepOnceForTest(t);
    controller.TestTick(t);
    ASSERT_EQ(controller.Authority(), control::ControlAuthority::kActive);
    while (sp_sub.TryTake().has_value()) {
    }

    // PX4 原生保护切入 AUTO.LOITER(4/3)（或人工 POSCTL 3/0）：
    // 状态机在同拍发布撤控意图并退入被动 S13，控制器 1 拍内转 IDLE 输出 valid=false！
    t += 50;
    px4_link.SetState(MakeFlight(t, true, 4, 3, false, 5.f, 0.f, -5.f));
    machine.StepOnceForTest(t);
    controller.TestTick(t);

    EXPECT_EQ(machine.CurrentState(), common::MissionState::kLanding);
    EXPECT_EQ(controller.Authority(), control::ControlAuthority::kIdle);
    auto sp_stop = sp_sub.TryTake();
    ASSERT_TRUE(sp_stop.has_value());
    EXPECT_FALSE((*sp_stop)->valid)
        << "PX4 接管后控制器必须在 1 拍内输出 valid=false 停流";
    EXPECT_EQ(sender.CallCount(), 0U)
        << "被动跟随 PX4 接管时绝不发命令争控";
}

// 闭环回归 3（地面起飞中止 + S13b AUTO.LAND 确认：1 拍内即时撤控）：
// 即使 PX4 仍处于 Offboard(6/0) 或处于地面 kBootstrap，一旦状态机撤控，
// 控制器必须在 1 拍内（50ms）立即输出 valid=false，不再等待 300ms intent_timeout。
TEST(StateMachineFullPbtTest, ClosedLoop_GroundAbortAndS13bHandoverRevokeControlInOneTick) {
    ScopedLogMute mute;
    ClosedLoopStubPx4Link px4_link;
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::HealthStatus> health;
    common::Topic<common::TargetState> estimated;
    common::Topic<common::VisualTargetStatus> visual;
    common::Topic<common::StereoTargetDistance> distance;
    common::Topic<common::MissionAssignment> assignment;
    FakeCommandSender sender;

    auto cfg = MakeFullTestConfig(false);
    cfg.landing.enabled = true;
    MissionStateMachine machine(cfg);
    machine.SetInputs(ground, px4_link.StateOutput(), health);
    machine.SetEstimationInputs(estimated, visual, distance);
    machine.SetAssignmentInput(assignment);
    machine.SetCommandSender(&sender);

    control::FlightController controller(MakeClosedLoopControllerConfig());
    controller.SetInput(machine.IntentOutput());
    controller.SetPx4LinkSource(&px4_link);
    auto sp_sub = controller.SetpointOutput().Subscribe(64);

    uint64_t t = 1000;
    ASSERT_TRUE(machine.StartManualForTest(t));
    t += 100;
    px4_link.SetState(MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f));
    machine.StepOnceForTest(t);
    ASSERT_EQ(machine.CurrentState(), common::MissionState::kReady);

    // 1) 派单进 S3 ARMING，控制器进入 kBootstrap 输出原点保持流
    t += 100;
    const auto [zid, zver] = [&]() {
        const auto poly = machine.LatestFencePolygon();
        return std::pair<uint32_t, uint32_t>{poly.zone_id, poly.version};
    }();
    (void)assignment.Publish(std::make_shared<const common::MissionAssignment>(
        MakeAssign(t, 401, 7, zid, zver)));
    px4_link.SetState(MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f));
    machine.StepOnceForTest(t);
    controller.TestTick(t);
    ASSERT_EQ(machine.CurrentState(), common::MissionState::kArming);
    ASSERT_EQ(controller.Authority(), control::ControlAuthority::kBootstrap);
    while (sp_sub.TryTake().has_value()) {
    }

    // 地面取消 65014(flags=0x02)：状态机即时撤控，控制器 1 拍内退回 IDLE 并停流！
    t += 50;
    auto cancel = MakeAssign(t, 401, 7, zid, zver);
    cancel.flags = 0x02U;
    (void)assignment.Publish(
        std::make_shared<const common::MissionAssignment>(cancel));
    px4_link.SetState(MakeFlight(t, false, 4, 3, true, 0.f, 0.f, 0.f));
    machine.StepOnceForTest(t);
    controller.TestTick(t);
    EXPECT_EQ(machine.CurrentState(), common::MissionState::kReady);
    EXPECT_EQ(controller.Authority(), control::ControlAuthority::kIdle);
    auto boot_stop = sp_sub.TryTake();
    ASSERT_TRUE(boot_stop.has_value());
    EXPECT_FALSE((*boot_stop)->valid)
        << "地面中止后 kBootstrap 必须 1 拍内输出 valid=false 停流";

    // 2) S13a→S13b AUTO.LAND ACCEPTED ACK：即使 PX4 心跳尚未刷新（仍报 Offboard 6/0），
    //    状态机已停发并下发撤控意图，控制器 1 拍内转 IDLE 输出 valid=false！
    t += 100;
    px4_link.SetState(MakeFlight(t, true, 6, 0, false, 0.f, 0.f, -1.4f));
    machine.ForceStateForTest(common::MissionState::kLanding);
    for (int i = 0; i < 4; ++i) {
        t += 100;
        px4_link.SetState(MakeFlight(t, true, 6, 0, false, 0.f, 0.f, -1.4f));
        machine.StepOnceForTest(t);
        controller.TestTick(t);
    }
    ASSERT_EQ(controller.Authority(), control::ControlAuthority::kActive);
    while (sp_sub.TryTake().has_value()) {
    }
    // 模拟 PX4 返回 DO_SET_MODE(AUTO.LAND 4/6) ACCEPTED ACK，心跳尚未切出 6/0
    t += 50;
    sender.SimulateAck(176U, 0U, t);
    px4_link.SetState(MakeFlight(t, true, 6, 0, false, 0.f, 0.f, -1.4f));
    machine.StepOnceForTest(t);
    controller.TestTick(t);
    EXPECT_EQ(controller.Authority(), control::ControlAuthority::kIdle);
    auto land_stop = sp_sub.TryTake();
    ASSERT_TRUE(land_stop.has_value());
    EXPECT_FALSE((*land_stop)->valid)
        << "S13b 收到 AUTO.LAND ACCEPTED ACK 后即使心跳滞后也必须 1 拍内停发";
}

}  // namespace
}  // namespace drone::state_machine
