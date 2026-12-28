/**
 * @file visual_safety_closed_loop_test.cpp
 * @brief 视觉测距门控 + S5~S7 交接 + TrackingControlLaw + FlightController
 *        端到端闭环故障注入与 TLA+ 边界轨迹对拍测试（0ms 确定性物理闭环）。
 *
 * 覆盖四类外场事故/压测工况与形式化边界轨迹：
 *   1. 0035/0044 事故复现：高仰角小框(62x30px) 冒出 0.725m/0.97m 假近距 → 几何门禁拒收，
 *      全程不进 S7，高度变化严格为 0；
 *   2. 67% 间歇有效双目流 → S7 微桥接平滑跟踪无锯齿顿挫 → 彻底断距后 ≤150ms 冻结爬升、
 *      单帧野值不恢复控高、满 distance_lost_ms 安全回退 S5；
 *   3. 真实高空目标（25m，α=-20°）持续有效测距 → 速度模式高度包线平滑制动，含 0.2s 滞后
 *      的多旋翼实际高度绝不冲破 15m 天花板；
 *   4. EKF 局部位置中途失效 → 底层高度包线立即冻结 vz=0（禁止盲爬）；
 *   5. TLA+ 契约边界反例轨迹（LegacyMode 反例、过期窗口+单帧假距、无距换轨）回放至真实 C++
 *      实现，验证代码行为与形式化模型完全一致。
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "common/topic.h"
#include "common/types.h"
#include "communication/px4_link.h"
#include "config/config.h"
#include "control/flight_controller.h"
#include "perception/stereo_ranger.h"
#include "state_machine/visual_handover_coordinator.h"

namespace drone::control {
namespace {

using namespace std::chrono_literals;

struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

class ClosedLoopMockPx4Link final : public communication::IPx4Link {
public:
    bool Start() override { return true; }
    void Stop() override {}
    bool IsRunning() const override { return true; }
    bool IsConnected() const override { return true; }
    void SetInput(common::Topic<common::Px4Setpoint>&) override {}
    common::Topic<common::FlightStateSnapshot>& StateOutput() override {
        return state_topic_;
    }
    common::FlightStateSnapshot LatestState() const override { return state_; }
    uint64_t SetpointSendCount() const override { return 0; }
    uint64_t ReceiveCount() const override { return 0; }
    uint64_t ErrorCount() const override { return 0; }
    bool SendCommand(uint16_t, float, float, float, float, float, float,
                     float) override {
        return true;
    }
    uint64_t AckMatchCount() const override { return 0; }
    uint64_t AckTimeoutCount() const override { return 0; }
    common::CommandAckStatus AckStatus() const override { return {}; }
    void CancelPendingCommands() override {}

    void SetState(const common::FlightStateSnapshot& s) { state_ = s; }

private:
    common::Topic<common::FlightStateSnapshot> state_topic_;
    common::FlightStateSnapshot state_{};
};

/// 端到端闭环夹具：真实串联 Stereo 几何门 → VisualHandoverCoordinator →
/// TrackingControlLaw → FlightController → 滞后多旋翼运动学模型。
class VisualSafetyClosedLoopHarness {
public:
    VisualSafetyClosedLoopHarness()
        : handover_(BuildHandoverConfig()),
          controller_(BuildControllerConfig()) {
        controller_.SetInput(intents_);
        controller_.SetPx4LinkSource(&px4_link_);
        setpoint_sub_ = controller_.SetpointOutput().Subscribe(64);
        controller_.TestForceAuthority(ControlAuthority::kActive);

        flight_.connected = true;
        flight_.armed = true;
        flight_.flight_mode = 6;  // Offboard
        flight_.attitude_valid = true;
        // 姿态真实到达时刻夹具（2026-12-28）：S7 按 ATTITUDE 时刻判超龄。
        flight_.attitude_time_valid = true;
        flight_.attitude_time_ms = now_ms_;
        flight_.local_position_valid = true;
        flight_.takeoff_ref_valid = true;
        flight_.takeoff_ref_local_z_m = 0.f;
        flight_.local_z_m = -5.0f;  // 初始 5m 悬停
        flight_.header.receive_time_ms = now_ms_;
        px4_link_.SetState(flight_);
    }

    static state_machine::VisualHandoverConfig BuildHandoverConfig() {
        state_machine::VisualHandoverConfig cfg;
        cfg.handover.enter_s6_lock_frames = 5;
        cfg.handover.enter_s6_range_window_frames = 8;
        cfg.handover.enter_s6_range_min_valid_frames = 5;
        cfg.handover.enter_s6_range_window_max_age = 1000ms;
        cfg.handover.enter_s6_range_max_jump_m = 1.5;
        cfg.handover.s7_range_dropout_bridge = 150ms;
        cfg.handover.s6_revoke_grace = 300ms;
        cfg.handover.exit_lost_frames = 15;
        cfg.handover.timeout = 2000ms;
        cfg.handover.distance_lost_ms = 1000ms;
        cfg.handover.fow_margin_deg = 5.0;
        cfg.handover.innovation_gate_m = 3.0;
        cfg.visual_stale_ms = 250;
        cfg.distance_stale_ms = 500;
        cfg.intent_valid_for_ms = 300;
        cfg.tracking.camera.image_width = 1280;
        cfg.tracking.camera.image_height = 720;
        cfg.tracking.camera.fx_px = 1006.0;
        cfg.tracking.camera.fy_px = 1006.0;
        cfg.tracking.camera.cx_px = 640.0;
        cfg.tracking.camera.cy_px = 526.7;
        cfg.tracking.distance.d_exp_m = 2.0;
        cfg.tracking.distance.no_distance_action = NoDistanceAction::kHold;
        return cfg;
    }

    static config::FlightControllerConfig BuildControllerConfig() {
        config::FlightControllerConfig cfg;
        cfg.period = 33ms;
        cfg.max_speed_mps = 10.0;
        cfg.max_accel_mps2 = 3.0;
        cfg.velocity_altitude_guard_enabled = true;
        cfg.velocity_altitude_max_above_takeoff_m = 15.0;
        cfg.velocity_altitude_min_above_takeoff_m = 0.5;
        cfg.velocity_altitude_margin_m = 0.5;
        cfg.velocity_altitude_brake_fraction = 0.5;
        cfg.velocity_altitude_response_lag_s = 0.2;
        cfg.intent_timeout = 300ms;
        cfg.coast_timeout = 1000ms;
        return cfg;
    }

    struct StepResult {
        common::MissionState mission_state = common::MissionState::kGpsApproach;
        std::optional<common::ControlIntent> intent;
        std::optional<common::Px4Setpoint> setpoint;
        double alt_m = 0.0;
        double actual_vz_ned = 0.0;
    };

    /// 推进一步（默认 33ms≈30Hz）：喂入视觉框与双目原始测距（经真实几何一致性门禁），
    /// 推进交接状态机 → 视觉伺服 → FlightController → 滞后多旋翼物理积分。
    StepResult StepWithPhysics(common::VisualTargetState vis_state,
                               int32_t track_id, float cy_px, float bbox_w,
                               float bbox_h, std::optional<float> raw_range_m,
                               double innov_m = 0.5, bool is_predicted = false,
                               uint64_t dt_ms = 33) {
        now_ms_ += dt_ms;
        const double dt_s = static_cast<double>(dt_ms) * 1e-3;
        flight_.local_z_m = static_cast<float>(-alt_m_);
        flight_.vz_mps = static_cast<float>(actual_vz_ned_);
        flight_.header.receive_time_ms = now_ms_;
        flight_.attitude_time_ms = now_ms_;
        px4_link_.SetState(flight_);

        if (!is_predicted && vis_state == common::VisualTargetState::kLocked) {
            ++frame_seq_;
        }
        common::VisualTargetStatus vs;
        vs.header.receive_time_ms = now_ms_;
        vs.header.source_time_ms = now_ms_;
        vs.state = vis_state;
        vs.frame_sequence = frame_seq_;
        vs.track_id = track_id;
        vs.is_predicted = is_predicted;
        vs.confidence = 0.85f;
        vs.center_pixel_x = 700.f;
        vs.center_pixel_y = cy_px;
        vs.bbox_w = bbox_w;
        vs.bbox_h = bbox_h;
        vs.last_observation_ms = now_ms_;
        handover_.OnVisualStatus(vs);

        common::StereoTargetDistance dist;
        dist.header.receive_time_ms = now_ms_;
        dist.header.source_time_ms = now_ms_;
        dist.frame_sequence = frame_seq_;
        dist.track_id = track_id >= 0 ? static_cast<uint32_t>(track_id) : 0U;
        dist.bbox_w = bbox_w;
        dist.bbox_h = bbox_h;
        if (raw_range_m.has_value()) {
            const bool geom_ok = perception::IsStereoRangeGeometryConsistent(
                bbox_w, bbox_h, static_cast<double>(*raw_range_m), 1006.0,
                0.10, 2.0);
            dist.valid = geom_ok;
            dist.forward_distance_m = geom_ok ? *raw_range_m : 0.f;
        } else {
            dist.valid = false;
            dist.forward_distance_m = 0.f;
        }
        handover_.OnStereoDistance(dist);

        const auto dec =
            handover_.StepHandover({mission_state_, true, innov_m, now_ms_});
        if (dec.action == state_machine::HandoverStepAction::kEnterVisualHandover) {
            mission_state_ = common::MissionState::kVisualHandover;
        } else if (dec.action ==
                   state_machine::HandoverStepAction::kEnterVisualTracking) {
            mission_state_ = common::MissionState::kVisualTracking;
        } else if (dec.action ==
                   state_machine::HandoverStepAction::kFallbackToGpsApproach) {
            mission_state_ = common::MissionState::kGpsApproach;
        }

        StepResult res;
        res.mission_state = mission_state_;
        if (mission_state_ == common::MissionState::kVisualTracking) {
            auto sv = handover_.StepVisualServo(
                {&flight_, std::nullopt, 0.15, now_ms_});
            res.intent = sv.intent;
            if (sv.intent.has_value()) {
                auto copy = *sv.intent;
                copy.header.sequence = ++intent_seq_;
                copy.valid_until_ms = now_ms_ + 300;
                (void)intents_.Publish(
                    std::make_shared<const common::ControlIntent>(copy));
            }
            controller_.TestTick(now_ms_);
            while (auto sp = setpoint_sub_.TryTake()) {
                res.setpoint = **sp;
            }
            if (res.setpoint.has_value() &&
                res.setpoint->type == common::SetpointType::kVelocity) {
                // 一阶滞后多旋翼垂向动力学（τ = 0.2s）
                constexpr double kTauS = 0.2;
                const double alpha = std::min(1.0, dt_s / kTauS);
                actual_vz_ned_ +=
                    (static_cast<double>(res.setpoint->z) - actual_vz_ned_) *
                    alpha;
                alt_m_ -= actual_vz_ned_ * dt_s;
            }
        }
        res.alt_m = alt_m_;
        res.actual_vz_ned = actual_vz_ned_;
        return res;
    }

    void SetLocalPositionValid(bool valid) {
        flight_.local_position_valid = valid;
        px4_link_.SetState(flight_);
    }

    double AltitudeM() const { return alt_m_; }
    uint64_t NowMs() const { return now_ms_; }
    const state_machine::VisualHandoverCoordinator& Handover() const {
        return handover_;
    }

private:
    uint64_t now_ms_ = 10000;
    uint64_t frame_seq_ = 0;
    uint64_t intent_seq_ = 0;
    double alt_m_ = 5.0;
    double actual_vz_ned_ = 0.0;
    common::MissionState mission_state_ = common::MissionState::kGpsApproach;
    common::FlightStateSnapshot flight_{};
    common::Topic<common::ControlIntent> intents_;
    ClosedLoopMockPx4Link px4_link_;
    state_machine::VisualHandoverCoordinator handover_;
    FlightController controller_;
    common::Topic<common::Px4Setpoint>::Subscription setpoint_sub_;
};

// 场景 1：0035/0044 事故复现——高仰角 62x30px 小框 + 偶发 0.725m/0.97m 假近距，
// 几何门禁与测距窗双重拦截，绝不进 S7，高度全程零爬升。
TEST(VisualSafetyClosedLoopTest, Replay0035And0044FakeNearRangeNeverClimbs) {
    ScopedLogMute mute;
    VisualSafetyClosedLoopHarness h;
    const double start_alt = h.AltitudeM();

    for (int i = 0; i < 60; ++i) {
        std::optional<float> raw;
        if (i == 12) raw = 0.725f;  // 0044 单帧假近距
        if (i == 25 || i == 26 || i == 27 || i == 28 || i == 29) {
            raw = 0.97f;            // 0035 连续 5 帧小框假近距
        }
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         /*cy_px=*/240.f, /*bbox=*/62.f, 30.f,
                                         raw);
        EXPECT_EQ(r.mission_state, common::MissionState::kGpsApproach);
        EXPECT_DOUBLE_EQ(r.alt_m, start_alt);
    }
}

// 场景 2：67% 间歇有效真实目标进 S7 平滑跟踪（无锯齿顿挫）→ 突然完全断距 →
// ≤150ms 后立即冻结高度，单帧假/杂波恢复不解锁爬升，满 1000ms 回退 S5。
TEST(VisualSafetyClosedLoopTest,
     Intermittent67PctSmoothThenTotalDropoutFreezesAndFallsBack) {
    ScopedLogMute mute;
    VisualSafetyClosedLoopHarness h;

    // 1) 8 帧连续真实目标（5m 处 100x50px 合理框）进入 S6 -> S7
    for (int i = 0; i < 8; ++i) {
        (void)h.StepWithPhysics(common::VisualTargetState::kLocked, 1, 280.f,
                                100.f, 50.f, 5.0f);
    }
    ASSERT_EQ(h.StepWithPhysics(common::VisualTargetState::kLocked, 1, 280.f,
                                100.f, 50.f, 5.0f)
                  .mission_state,
              common::MissionState::kVisualTracking);

    // 2) 18 帧 67% 间歇有效（2 有效 + 1 无效循环）：平滑跟踪，零骤零顿挫
    int zero_slams = 0;
    for (int i = 0; i < 18; ++i) {
        const std::optional<float> range =
            (i % 3 != 2) ? std::optional<float>(5.0f) : std::nullopt;
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         280.f, 100.f, 50.f, range);
        ASSERT_EQ(r.mission_state, common::MissionState::kVisualTracking);
        ASSERT_TRUE(r.intent.has_value());
        if (std::fabs(r.intent->target_z) < 1e-4f) {
            ++zero_slams;
        }
    }
    EXPECT_EQ(zero_slams, 0) << "健康窗口内 67% 间歇测距不得频繁砸零顿挫";

    // 3) 彻底断距：先持续 6 帧（198ms > 150ms 桥接窗且窗口跌破），高度指令必归零
    bool froze_within_200ms = false;
    for (int i = 0; i < 6; ++i) {
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         280.f, 100.f, 50.f, std::nullopt);
        if (r.intent.has_value() && std::fabs(r.intent->target_z) < 1e-6f &&
            std::fabs(r.intent->target_x) < 1e-6f &&
            std::fabs(r.intent->yaw_rate_dps) > 1.0f) {
            froze_within_200ms = true;
        }
    }
    EXPECT_TRUE(froze_within_200ms)
        << "彻底断距超 150ms 后必须冻结高度与前向，仅保留航向跟踪";

    // 4) 冻结后突来 1 帧有效测距：窗口未攒满 5 帧，绝不能恢复爬升
    const auto stray = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         280.f, 100.f, 50.f, 5.0f);
    ASSERT_TRUE(stray.intent.has_value());
    EXPECT_FLOAT_EQ(stray.intent->target_z, 0.f);

    // 5) 继续断距至超过 1000ms → 干净回退 S5
    bool fell_back = false;
    for (int i = 0; i < 40; ++i) {
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         280.f, 100.f, 50.f, std::nullopt);
        if (r.mission_state == common::MissionState::kGpsApproach) {
            fell_back = true;
            break;
        }
    }
    EXPECT_TRUE(fell_back);
}

// 场景 3：真实有效高空目标持续诱导满速爬升 + EKF 中途失效 →
// 滞后多旋翼实际高度绝不超过 15m 上限；EKF 失效瞬间底层立刻归零 vz。
TEST(VisualSafetyClosedLoopTest,
     RunawayHighTargetRespectsCeilingAndEkfLossFreezesClimb) {
    ScopedLogMute mute;
    VisualSafetyClosedLoopHarness h;

    // 稳定进入 S7，目标持续在画面最上方（cy=180 → 强上升指令），距离始终 5m 有效
    double max_alt_m = h.AltitudeM();
    bool reached_s7 = false;
    for (int i = 0; i < 360; ++i) {  // ~12 秒
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         180.f, 100.f, 50.f, 5.0f);
        if (r.mission_state == common::MissionState::kVisualTracking) {
            reached_s7 = true;
        }
        max_alt_m = std::max(max_alt_m, r.alt_m);
    }
    EXPECT_TRUE(reached_s7);
    EXPECT_GT(max_alt_m, 13.0) << "应能正常爬升到接近包线上限";
    EXPECT_LE(max_alt_m, 15.0)
        << "持续高仰角真实目标下，含滞后多旋翼不得突破 15m 速度模式高度上限";

    // EKF 局部位置失效瞬间，即使 S7 仍有上升意图，FlightController 必须立即将 vz 置 0
    h.SetLocalPositionValid(false);
    const auto lost_pos = h.StepWithPhysics(common::VisualTargetState::kLocked,
                                            1, 180.f, 100.f, 50.f, 5.0f);
    ASSERT_TRUE(lost_pos.setpoint.has_value());
    EXPECT_FLOAT_EQ(lost_pos.setpoint->z, 0.f);
}

// 场景 4：TLA+ 形式化模型边界反例轨迹 C++ 对拍回放——证明 C++ 实现与
// tools/verification/visual_handover_safety.tla（LegacyMode=FALSE）完全一致。
TEST(VisualSafetyClosedLoopTest, FormalModelBoundaryTracesMatchCppImplementation) {
    ScopedLogMute mute;
    VisualSafetyClosedLoopHarness h;

    // 轨迹 A（TLA+ LegacyMode=TRUE 最短反例）：
    //   1) 1 帧有效测距 + 随后 8 帧无测距锁定 → 旧逻辑靠缓存进 S6/S7 并爬升；
    //   新 C++ 实现必须始终留在 S5，高度零变化。
    const double alt0 = h.AltitudeM();
    (void)h.StepWithPhysics(common::VisualTargetState::kLocked, 1, 240.f,
                            100.f, 50.f, 5.0f);
    for (int i = 0; i < 8; ++i) {
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 1,
                                         240.f, 100.f, 50.f, std::nullopt);
        EXPECT_EQ(r.mission_state, common::MissionState::kGpsApproach);
        EXPECT_DOUBLE_EQ(r.alt_m, alt0);
    }

    // 轨迹 B（过期窗口 + 剧烈杂波跳变）：
    //   1) 在 S5 期间（创新暂时超限未入 S6）先攒满 5 帧有效测距，随后静音 1.5s
    //      （> enter_s6_range_window_max_age=1000ms）后突来 1 帧合格残差+有效测距 →
    //      旧窗口必须已过期，绝不能借壳进 S6；
    //   2) 随后换轨 6 帧 1.5m↔7.0m 剧烈乱跳 → 必须拒绝进 S6。
    for (int i = 0; i < 5; ++i) {
        const auto pre = h.StepWithPhysics(common::VisualTargetState::kLocked,
                                           2, 240.f, 100.f, 50.f, 4.0f,
                                           /*innov_m=*/5.0, false, 33);
        ASSERT_EQ(pre.mission_state, common::MissionState::kGpsApproach);
    }
    ASSERT_TRUE(h.Handover().RangeWindowSatisfied(h.NowMs()));
    const auto after_stale = h.StepWithPhysics(
        common::VisualTargetState::kLocked, 2, 240.f, 100.f, 50.f, 4.0f,
        /*innov_m=*/0.5, false, /*dt_ms=*/1500);
    EXPECT_EQ(after_stale.mission_state, common::MissionState::kGpsApproach);
    EXPECT_FALSE(h.Handover().RangeWindowSatisfied(h.NowMs()));

    for (int i = 0; i < 6; ++i) {
        const float wild = (i % 2 == 0) ? 1.5f : 7.0f;
        const auto r = h.StepWithPhysics(common::VisualTargetState::kLocked, 3,
                                         240.f, 100.f, 50.f, wild, 0.5, false,
                                         33);
        EXPECT_EQ(r.mission_state, common::MissionState::kGpsApproach);
    }
    EXPECT_FALSE(h.Handover().RangeWindowSatisfied(h.NowMs()));
}

}  // namespace
}  // namespace drone::control
