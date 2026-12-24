#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include "common/types.h"
#include "config/config.h"
#include "state_machine/estimator_guard.h"
#include "state_machine/handover_wait.h"
#include "state_machine/interception_device.h"
#include "state_machine/mission_assignment.h"

#include "../common/property_test.h"
#include "../communication/fake_command_sender.h"

namespace {

using namespace drone;
using namespace drone::state_machine;
using drone::test::CheckStatefulProperty;
using drone::test::FakeCommandSender;
using drone::test::PbtConfig;

// =============================================================================
// 1. EstimatorGuard 随机事件交错 + 全局安全不变量测试
// =============================================================================

struct GuardAction {
    enum class Kind {
        kNormalAirborne,           // 正常空中推进
        kGroundDisarmed,           // 未解锁状态
        kGroundLandedArmed,        // 已触地但尚未上锁窗口（armed=true, landed=true）
        kGpsGlitchOnly,            // L0 观测：仅 GPS_GLITCH 置位
        kWarnStatustextEkf,        // L1：自由文本含 EKF
        kHeightDivergence,         // L1：雷达/真气压高度分歧
        kAccelErrorFlag,           // L2：ACCEL_ERROR 故障位
        kCoreSolutionLost,         // L2：核心可用位掉位
        kLocalPositionStale,       // L2：局部位置遥测超时
        kVerticalJump,             // L2：垂直单拍跳变
        kHorizontalJump,           // L2：水平单拍跳变
        kSameTickStatustextAndL2,  // 并发边界：同一拍既有 L1 文本又有 L2 ACCEL_ERROR
        kRearmAfterRecovery,       // 自愈重武装（保留告警文本水位）
        kReset,                    // 新架次复位
    };
    Kind kind = Kind::kNormalAirborne;
    uint64_t dt_ms = 50;
    double delta_m = 0.0;
    bool use_radar_compare = true;
};

const char* GuardActionName(GuardAction::Kind kind) {
    switch (kind) {
        case GuardAction::Kind::kNormalAirborne:
            return "NormalAirborne";
        case GuardAction::Kind::kGroundDisarmed:
            return "GroundDisarmed";
        case GuardAction::Kind::kGroundLandedArmed:
            return "GroundLandedArmed";
        case GuardAction::Kind::kGpsGlitchOnly:
            return "GpsGlitchOnly(L0)";
        case GuardAction::Kind::kWarnStatustextEkf:
            return "WarnStatustextEkf(L1)";
        case GuardAction::Kind::kHeightDivergence:
            return "HeightDivergence(L1)";
        case GuardAction::Kind::kAccelErrorFlag:
            return "AccelErrorFlag(L2)";
        case GuardAction::Kind::kCoreSolutionLost:
            return "CoreSolutionLost(L2)";
        case GuardAction::Kind::kLocalPositionStale:
            return "LocalPositionStale(L2)";
        case GuardAction::Kind::kVerticalJump:
            return "VerticalJump(L2)";
        case GuardAction::Kind::kHorizontalJump:
            return "HorizontalJump(L2)";
        case GuardAction::Kind::kSameTickStatustextAndL2:
            return "SameTickStatustextAndL2(L1+L2)";
        case GuardAction::Kind::kRearmAfterRecovery:
            return "RearmAfterRecovery";
        case GuardAction::Kind::kReset:
            return "Reset";
    }
    return "Unknown";
}

common::FlightStateSnapshot MakeHealthyAirborneState(uint64_t now_ms,
                                                     float x, float y,
                                                     float z) {
    common::FlightStateSnapshot s;
    s.connected = true;
    s.armed = true;
    s.landed_state_valid = true;
    s.landed = false;
    s.local_position_valid = true;
    s.local_position_time_valid = true;
    s.local_position_time_ms = now_ms;
    s.local_x_m = x;
    s.local_y_m = y;
    s.local_z_m = z;
    s.vx_mps = 0.0f;
    s.vy_mps = 0.0f;
    s.vz_mps = 0.0f;
    s.takeoff_ref_valid = true;
    s.takeoff_ref_local_z_m = 0.0f;
    s.estimator_status_valid = true;
    s.estimator_flags = kEstimatorFlagRequiredCore;
    s.baro_altitude_valid = true;
    s.baro_monotonic_m = 100.0f - z;
    s.baro_takeoff_ref_valid = true;
    s.baro_takeoff_ref_monotonic_m = 100.0f;
    s.distance_valid = true;
    s.distance_time_valid = true;
    s.distance_time_ms = now_ms;
    s.distance_orientation = common::kDistanceOrientationDownward;
    s.distance_m = std::max(0.2f, -z);
    s.distance_min_m = 0.1f;
    s.distance_max_m = 8.0f;
    s.distance_signal_quality = 80;
    return s;
}

TEST(EstimatorGuardPbt, SafetyInvariantsUnderRandomEventInterleaving) {
    PbtConfig cfg;
    cfg.trials = 180;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0xE5710001ULL;

    auto gen = [](std::mt19937_64& rng) -> GuardAction {
        std::uniform_int_distribution<int> kind_dist(0, 13);
        std::uniform_int_distribution<uint64_t> dt_dist(20, 400);
        std::uniform_real_distribution<double> jump_dist(2.5, 10.0);
        std::bernoulli_distribution radar_dist(0.5);

        GuardAction a;
        a.kind = static_cast<GuardAction::Kind>(kind_dist(rng));
        a.dt_ms = dt_dist(rng);
        a.delta_m = jump_dist(rng);
        a.use_radar_compare = radar_dist(rng);
        return a;
    };

    auto run = [](const std::vector<GuardAction>& actions)
        -> std::optional<std::string> {
        EstimatorGuardThresholds thresholds;
        thresholds.height_mismatch_m = 2.5;
        thresholds.radar_height_mismatch_m = 2.0;
        thresholds.height_mismatch_hold_ms = 600;
        thresholds.local_position_stale_ms = 1000;
        EstimatorGuard guard(thresholds);

        common::RadarGateParams radar_gate;
        radar_gate.enabled = true;
        radar_gate.stale_ms = 200;
        radar_gate.min_signal_quality = 30;

        uint64_t now_ms = 10000;
        float x = 0.0f;
        float y = 0.0f;
        float z = -3.0f;
        uint64_t last_warn_ts = 0;
        bool seen_core_healthy = false;
        EstimatorGuardResult prev = guard.result();

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;

            if (a.kind == GuardAction::Kind::kReset) {
                guard.Reset();
                seen_core_healthy = false;
                // 真实新架次 Reset 对应重启 PX4/新会话，Px4Link 旧文本缓冲已清空；
                // 不清缓冲的保留水位场景由 kRearmAfterRecovery 专项覆盖。
                last_warn_ts = 0;
                prev = guard.result();
                if (prev.degraded || prev.severity != EstimatorSeverity::kOk ||
                    prev.issue != EstimatorIssue::kNone) {
                    return "Reset 后状态未清零";
                }
                continue;
            }

            auto s = MakeHealthyAirborneState(now_ms, x, y, z);
            if (last_warn_ts > 0) {
                // 模拟 Px4Link 独立缓冲里一直保留最后一条旧告警文本
                s.warn_statustext_valid = true;
                s.warn_statustext_time_ms = last_warn_ts;
                s.warn_statustext_severity = 4;
                s.warn_statustext_text = "EKF2 old warning";
            }

            if (a.kind == GuardAction::Kind::kRearmAfterRecovery) {
                guard.RearmAfterRecovery(s);
                seen_core_healthy = true;
                prev = guard.result();
                if (prev.degraded || prev.severity != EstimatorSeverity::kOk) {
                    return "RearmAfterRecovery 后未清除旧锁存";
                }
                // 紧接一拍相同旧文本到达不得重复误报 L1
                const auto check =
                    guard.Update(s, now_ms + 20, true, radar_gate, true);
                now_ms += 20;
                if (check.severity != EstimatorSeverity::kOk) {
                    return "RearmAfterRecovery 后旧 warn_statustext 重复触发 L1";
                }
                prev = check;
                continue;
            }

            bool armed = true;
            bool expect_l2_now = false;
            bool expect_no_upgrade = false;

            switch (a.kind) {
                case GuardAction::Kind::kNormalAirborne:
                    x += 0.05f;
                    y -= 0.05f;
                    s.local_x_m = x;
                    s.local_y_m = y;
                    break;
                case GuardAction::Kind::kGroundDisarmed:
                    armed = false;
                    s.armed = false;
                    // 地面即便注入跳变/故障位也不得升级
                    s.estimator_flags = kEstimatorFlagAccelError;
                    expect_no_upgrade = true;
                    break;
                case GuardAction::Kind::kGroundLandedArmed:
                    armed = true;
                    s.landed_state_valid = true;
                    s.landed = true;
                    s.estimator_flags = kEstimatorFlagAccelError;
                    expect_no_upgrade = true;
                    break;
                case GuardAction::Kind::kGpsGlitchOnly:
                    s.estimator_flags =
                        kEstimatorFlagRequiredCore | kEstimatorFlagGpsGlitch;
                    expect_no_upgrade = true;
                    break;
                case GuardAction::Kind::kWarnStatustextEkf:
                    last_warn_ts = now_ms;
                    s.warn_statustext_valid = true;
                    s.warn_statustext_time_ms = last_warn_ts;
                    s.warn_statustext_severity = 4;
                    s.warn_statustext_text = "EKF primary changed";
                    break;
                case GuardAction::Kind::kHeightDivergence:
                    s.distance_m = 7.0f;
                    s.baro_monotonic_m = 108.0f;
                    break;
                case GuardAction::Kind::kAccelErrorFlag:
                    s.estimator_flags =
                        kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
                    expect_l2_now = true;
                    break;
                case GuardAction::Kind::kCoreSolutionLost:
                    s.estimator_flags = 0;
                    if (seen_core_healthy) {
                        expect_l2_now = true;
                    }
                    break;
                case GuardAction::Kind::kLocalPositionStale:
                    s.local_position_time_ms = now_ms - 1500;
                    expect_l2_now = true;
                    break;
                case GuardAction::Kind::kVerticalJump:
                    z -= static_cast<float>(a.delta_m);
                    s.local_z_m = z;
                    s.baro_monotonic_m = 100.0f - z;
                    s.distance_m = std::min(7.5f, -z);
                    break;
                case GuardAction::Kind::kHorizontalJump:
                    x += static_cast<float>(a.delta_m);
                    s.local_x_m = x;
                    break;
                case GuardAction::Kind::kSameTickStatustextAndL2:
                    last_warn_ts = now_ms;
                    s.warn_statustext_valid = true;
                    s.warn_statustext_time_ms = last_warn_ts;
                    s.warn_statustext_severity = 4;
                    s.warn_statustext_text = "estimator reset";
                    s.estimator_flags =
                        kEstimatorFlagRequiredCore | kEstimatorFlagAccelError;
                    expect_l2_now = true;
                    break;
                case GuardAction::Kind::kRearmAfterRecovery:
                case GuardAction::Kind::kReset:
                    break;
            }

            if ((s.estimator_flags & kEstimatorFlagRequiredCore) ==
                    kEstimatorFlagRequiredCore &&
                a.kind != GuardAction::Kind::kLocalPositionStale) {
                seen_core_healthy = true;
            }

            const EstimatorGuardResult cur =
                guard.Update(s, now_ms, armed, radar_gate, a.use_radar_compare);

            // 不变量 1：degraded 语义一致
            if (cur.degraded != (cur.severity != EstimatorSeverity::kOk)) {
                return "步骤 " + std::to_string(i) +
                       ": degraded 与 severity 不一致";
            }
            // 不变量 2：严重度单调不降级
            if (static_cast<uint8_t>(cur.severity) <
                static_cast<uint8_t>(prev.severity)) {
                return "步骤 " + std::to_string(i) +
                       ": 严重度未 Reset/Rearm 却发生降级";
            }
            // 不变量 3：L2 锁存不可变
            if (prev.severity == EstimatorSeverity::kFault) {
                if (cur.severity != EstimatorSeverity::kFault ||
                    cur.issue != prev.issue ||
                    cur.since_ms != prev.since_ms) {
                    return "步骤 " + std::to_string(i) +
                           ": L2 锁存后结果被篡改";
                }
            }
            // 不变量 4：地面/L0 信号不得触发升级
            if (expect_no_upgrade && cur.severity != prev.severity) {
                return "步骤 " + std::to_string(i) + ": " +
                       GuardActionName(a.kind) + " 不应升级严重度，却变为 " +
                       EstimatorSeverityLabel(cur.severity);
            }
            // 不变量 5：L2 硬故障在空中解锁态必须当拍即刻命中（不得被 L1 遮蔽）
            if (expect_l2_now && prev.severity != EstimatorSeverity::kFault &&
                cur.severity != EstimatorSeverity::kFault) {
                return "步骤 " + std::to_string(i) + ": " +
                       GuardActionName(a.kind) +
                       " 满足 L2 硬故障条件但当拍未升至 kFault（实际=" +
                       EstimatorSeverityLabel(cur.severity) + "/" +
                       EstimatorIssueLabel(cur.issue) + "）";
            }

            prev = cur;
        }
        return std::nullopt;
    };

    auto fmt = [](const GuardAction& a) {
        std::ostringstream oss;
        oss << GuardActionName(a.kind) << " dt=" << a.dt_ms << "ms";
        if (a.kind == GuardAction::Kind::kVerticalJump ||
            a.kind == GuardAction::Kind::kHorizontalJump) {
            oss << " delta=" << a.delta_m << "m";
        }
        return oss.str();
    };

    CheckStatefulProperty("EstimatorGuard 安全不变量", cfg, gen, run, fmt);
}

// =============================================================================
// 2. SinglePwmInterceptionDevice 单发安全与看门狗不变量测试
// =============================================================================

struct DeviceAction {
    enum class Kind {
        kExecute,
        kStop,
        kTickConnected,
        kTickDisconnected,
        kAck187Accepted,
        kAck187InProgress,
        kAck187Denied,
        kTimeout187,
        kUnrelatedAck176,
        kUnrelatedTimeout400,
        kQueueFullNextCall,
    };
    Kind kind = Kind::kTickConnected;
    uint64_t dt_ms = 50;
};

const char* DeviceActionName(DeviceAction::Kind kind) {
    switch (kind) {
        case DeviceAction::Kind::kExecute:
            return "Execute";
        case DeviceAction::Kind::kStop:
            return "Stop";
        case DeviceAction::Kind::kTickConnected:
            return "TickConnected";
        case DeviceAction::Kind::kTickDisconnected:
            return "TickDisconnected";
        case DeviceAction::Kind::kAck187Accepted:
            return "Ack187Accepted";
        case DeviceAction::Kind::kAck187InProgress:
            return "Ack187InProgress";
        case DeviceAction::Kind::kAck187Denied:
            return "Ack187Denied";
        case DeviceAction::Kind::kTimeout187:
            return "Timeout187";
        case DeviceAction::Kind::kUnrelatedAck176:
            return "UnrelatedAck176";
        case DeviceAction::Kind::kUnrelatedTimeout400:
            return "UnrelatedTimeout400";
        case DeviceAction::Kind::kQueueFullNextCall:
            return "QueueFullNextCall";
    }
    return "Unknown";
}

TEST(InterceptionDevicePbt, SingleShotSafetyAndWatchdogInvariants) {
    // 随机状态测试会在 180 轮内高频触发故障/重试分支，临时关闭 spdlog 防测试输出刷屏。
    struct ScopedLogMute {
        spdlog::level::level_enum prev = spdlog::get_level();
        ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
        ~ScopedLogMute() { spdlog::set_level(prev); }
    } mute_logs;

    PbtConfig cfg;
    cfg.trials = 180;
    cfg.min_steps = 25;
    cfg.max_steps = 100;
    cfg.base_seed = 0x18700002ULL;

    auto gen = [](std::mt19937_64& rng) -> DeviceAction {
        std::uniform_int_distribution<int> kind_dist(0, 10);
        std::uniform_int_distribution<uint64_t> dt_dist(20, 900);
        DeviceAction a;
        a.kind = static_cast<DeviceAction::Kind>(kind_dist(rng));
        a.dt_ms = dt_dist(rng);
        return a;
    };

    auto run = [](const std::vector<DeviceAction>& actions)
        -> std::optional<std::string> {
        config::ActuatorConfig acfg;
        acfg.type = "single_pwm";
        acfg.net_channel = 1;
        acfg.net_fire_norm = -0.7;
        acfg.net_idle_norm = 0.0;
        acfg.reset_delay = std::chrono::milliseconds(1500);
        acfg.reset_settle = std::chrono::milliseconds(300);

        FakeCommandSender sender;
        auto dev = CreateInterceptionDevice(acfg, &sender);
        uint64_t now_ms = 1000;
        bool ever_triggered = false;
        bool ever_faulted = false;
        int execute_succeeded_count = 0;

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;

            switch (a.kind) {
                case DeviceAction::Kind::kExecute: {
                    const bool ok = dev->Execute();
                    if (ok) {
                        ++execute_succeeded_count;
                    }
                    if (ever_faulted && ok) {
                        return "步骤 " + std::to_string(i) +
                               ": Faulted 后 Execute 仍返回 true";
                    }
                    break;
                }
                case DeviceAction::Kind::kStop: {
                    const bool ok = dev->Stop();
                    if (ever_faulted && ok) {
                        return "步骤 " + std::to_string(i) +
                               ": Faulted 后 Stop 仍返回 true";
                    }
                    break;
                }
                case DeviceAction::Kind::kTickConnected: {
                    InterceptFeedback fb;
                    fb.px4_connected = true;
                    fb.ack = sender.AckStatus();
                    fb.now_ms = now_ms;
                    dev->Update(fb);
                    break;
                }
                case DeviceAction::Kind::kTickDisconnected: {
                    InterceptFeedback fb;
                    fb.px4_connected = false;
                    fb.ack = sender.AckStatus();
                    fb.now_ms = now_ms;
                    dev->Update(fb);
                    break;
                }
                case DeviceAction::Kind::kAck187Accepted:
                    sender.SimulateAck(187, 0, now_ms);
                    break;
                case DeviceAction::Kind::kAck187InProgress:
                    sender.SimulateAck(187, 5, now_ms);
                    break;
                case DeviceAction::Kind::kAck187Denied:
                    sender.SimulateAck(187, 2, now_ms);
                    break;
                case DeviceAction::Kind::kTimeout187:
                    sender.SimulateTimeout(187);
                    break;
                case DeviceAction::Kind::kUnrelatedAck176:
                    sender.SimulateAck(176, 2, now_ms);
                    break;
                case DeviceAction::Kind::kUnrelatedTimeout400:
                    sender.SimulateTimeout(400);
                    break;
                case DeviceAction::Kind::kQueueFullNextCall:
                    sender.FailNextCalls(1);
                    break;
            }

            // 不变量 1：单发设备最多成功触发一次，发送给 PX4 的触发行程命令最多 1 条
            if (execute_succeeded_count > 1) {
                return "步骤 " + std::to_string(i) +
                       ": 单发设备 Execute 成功超过 1 次";
            }
            int fire_cmd_count = 0;
            for (const auto& rec : sender.History()) {
                if (rec.queued && rec.command == 187 &&
                    std::fabs(rec.params[0] - (-0.7f)) < 1e-3f) {
                    ++fire_cmd_count;
                }
            }
            if (fire_cmd_count > 1) {
                return "步骤 " + std::to_string(i) +
                       ": 向 PX4 入队超过 1 次触发行程命令";
            }

            // 不变量 2：Triggered 不可逆且发数永不恢复
            if (dev->Triggered()) {
                ever_triggered = true;
            }
            if (ever_triggered) {
                if (!dev->Triggered() || dev->RemainingUses() != 0) {
                    return "步骤 " + std::to_string(i) +
                           ": 触发后 Triggered/RemainingUses 被异常恢复";
                }
            }

            // 不变量 3：Faulted 终态不可逆且原因非空、Ready 恒为 false
            if (dev->Faulted()) {
                ever_faulted = true;
            }
            if (ever_faulted) {
                if (!dev->Faulted() || dev->Ready() ||
                    std::string(dev->FaultReason()).empty()) {
                    return "步骤 " + std::to_string(i) +
                           ": Faulted 终态不变量被破坏";
                }
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const DeviceAction& a) {
        return std::string(DeviceActionName(a.kind)) + " dt=" +
               std::to_string(a.dt_ms) + "ms";
    };

    CheckStatefulProperty("SinglePwmInterceptionDevice 单发与终态安全不变量",
                          cfg, gen, run, fmt);
}

// =============================================================================
// 3. MissionAssignmentTracker 一次上电与阶段单调不变量测试
// =============================================================================

struct AssignmentAction {
    enum class Kind {
        kAccept,
        kBeginTakeoff,
        kMarkAirborne,
        kTakeoffComplete,
        kBeginEngage,
        kBeginReturn,
        kAbortOnGround,
        kAbortAirborne,
        kTerminal,
        kRememberResult,
    };
    Kind kind = Kind::kAccept;
    uint32_t assignment_id = 1;
    uint32_t target_id = 1;
    uint8_t reason = 0;
};

const char* AssignmentActionName(AssignmentAction::Kind k) {
    switch (k) {
        case AssignmentAction::Kind::kAccept:
            return "Accept";
        case AssignmentAction::Kind::kBeginTakeoff:
            return "BeginTakeoff";
        case AssignmentAction::Kind::kMarkAirborne:
            return "MarkAirborne";
        case AssignmentAction::Kind::kTakeoffComplete:
            return "TakeoffComplete";
        case AssignmentAction::Kind::kBeginEngage:
            return "BeginEngage";
        case AssignmentAction::Kind::kBeginReturn:
            return "BeginReturn";
        case AssignmentAction::Kind::kAbortOnGround:
            return "AbortOnGround";
        case AssignmentAction::Kind::kAbortAirborne:
            return "AbortAirborne";
        case AssignmentAction::Kind::kTerminal:
            return "Terminal";
        case AssignmentAction::Kind::kRememberResult:
            return "RememberResult";
    }
    return "Unknown";
}

TEST(MissionAssignmentPbt, OncePerBootAndPhaseMonotonicity) {
    PbtConfig cfg;
    cfg.trials = 200;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0x65014003ULL;

    auto gen = [](std::mt19937_64& rng) -> AssignmentAction {
        std::uniform_int_distribution<int> kind_dist(0, 9);
        std::uniform_int_distribution<uint32_t> id_dist(1, 20);
        std::uniform_int_distribution<uint32_t> target_dist(0, 5);
        AssignmentAction a;
        a.kind = static_cast<AssignmentAction::Kind>(kind_dist(rng));
        a.assignment_id = id_dist(rng);
        a.target_id = target_dist(rng);
        a.reason = static_cast<uint8_t>(id_dist(rng) % 4);
        return a;
    };

    auto run = [](const std::vector<AssignmentAction>& actions)
        -> std::optional<std::string> {
        MissionAssignmentTracker tracker;
        bool ever_consumed = false;
        bool ever_terminal = false;
        uint64_t now_ms = 1000;

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += 50;

            switch (a.kind) {
                case AssignmentAction::Kind::kAccept: {
                    common::MissionAssignment ma;
                    ma.assignment_id = a.assignment_id;
                    ma.target_id = a.target_id;
                    ma.interceptor_type = 25;
                    const bool ok = tracker.Accept(ma, now_ms);
                    if (ok && (ever_consumed || ever_terminal ||
                               a.target_id == 0)) {
                        return "步骤 " + std::to_string(i) +
                               ": 非法条件下 Accept 返回了 true";
                    }
                    break;
                }
                case AssignmentAction::Kind::kBeginTakeoff:
                    tracker.BeginTakeoff(1.f, 2.f, -0.5f, now_ms);
                    break;
                case AssignmentAction::Kind::kMarkAirborne:
                    tracker.MarkAirborne(now_ms);
                    break;
                case AssignmentAction::Kind::kTakeoffComplete:
                    tracker.TakeoffComplete();
                    break;
                case AssignmentAction::Kind::kBeginEngage:
                    tracker.BeginEngage();
                    break;
                case AssignmentAction::Kind::kBeginReturn:
                    tracker.BeginReturn();
                    break;
                case AssignmentAction::Kind::kAbortOnGround:
                    tracker.AbortOnGround();
                    if (ever_consumed &&
                        tracker.Phase() == AssignmentPhase::kIdle) {
                        return "步骤 " + std::to_string(i) +
                               ": 已离地消耗任务机会后 AbortOnGround 回到了 kIdle";
                    }
                    break;
                case AssignmentAction::Kind::kAbortAirborne:
                    tracker.AbortAirborne();
                    break;
                case AssignmentAction::Kind::kTerminal:
                    tracker.Terminal();
                    break;
                case AssignmentAction::Kind::kRememberResult: {
                    const auto res = common::MissionAssignmentResult::kRejected;
                    const auto reason =
                        static_cast<common::MissionAssignmentReason>(a.reason);
                    tracker.RememberResult(a.assignment_id, res, reason);
                    common::MissionAssignmentResult got_res{};
                    common::MissionAssignmentReason got_reason{};
                    if (!tracker.WasHandled(a.assignment_id, &got_res,
                                            &got_reason) ||
                        got_res != res || got_reason != reason) {
                        return "步骤 " + std::to_string(i) +
                               ": RememberResult 后立即可查回失败";
                    }
                    break;
                }
            }

            if (tracker.ConsumedAirborneMission()) {
                ever_consumed = true;
            }
            if (ever_consumed && !tracker.ConsumedAirborneMission()) {
                return "步骤 " + std::to_string(i) + ": consumed_ 被非法清零";
            }

            if (tracker.Phase() == AssignmentPhase::kTerminal) {
                ever_terminal = true;
            }
            if (ever_terminal &&
                tracker.Phase() != AssignmentPhase::kTerminal) {
                return "步骤 " + std::to_string(i) +
                       ": 离开吸收态 kTerminal";
            }

            if (tracker.AllowsTarget(0)) {
                return "步骤 " + std::to_string(i) + ": AllowsTarget(0) 为 true";
            }
            if (!tracker.HasActiveAssignment() &&
                tracker.AllowsTarget(a.target_id)) {
                return "步骤 " + std::to_string(i) +
                       ": 非活动阶段 AllowsTarget 返回 true";
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const AssignmentAction& a) {
        return std::string(AssignmentActionName(a.kind)) + "(id=" +
               std::to_string(a.assignment_id) +
               ", target=" + std::to_string(a.target_id) + ")";
    };

    CheckStatefulProperty("MissionAssignmentTracker 一次上电与阶段不变量",
                          cfg, gen, run, fmt);
}

// =============================================================================
// 4. HandoverWaitTracker 到点迟滞与等待计时不变量测试
// =============================================================================

struct WaitAction {
    bool do_reset = false;
    double horiz_m = 0.0;
    double vert_m = 0.0;
    double speed_mps = 0.0;
    bool visual_locked = false;
    uint64_t dt_ms = 100;
};

TEST(HandoverWaitPbt, ArrivalHysteresisAndWaitTimerInvariants) {
    PbtConfig cfg;
    cfg.trials = 160;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0x55060004ULL;

    auto gen = [](std::mt19937_64& rng) -> WaitAction {
        std::bernoulli_distribution reset_dist(0.05);
        std::uniform_real_distribution<double> h_dist(0.0, 6.0);
        std::uniform_real_distribution<double> v_dist(0.0, 4.0);
        std::uniform_real_distribution<double> s_dist(0.0, 1.2);
        std::bernoulli_distribution lock_dist(0.25);
        std::uniform_int_distribution<uint64_t> dt_dist(50, 1500);

        WaitAction a;
        a.do_reset = reset_dist(rng);
        a.horiz_m = h_dist(rng);
        a.vert_m = v_dist(rng);
        a.speed_mps = s_dist(rng);
        a.visual_locked = lock_dist(rng);
        a.dt_ms = dt_dist(rng);
        return a;
    };

    auto run = [](const std::vector<WaitAction>& actions)
        -> std::optional<std::string> {
        HandoverWaitParams params;
        params.arrival_radius_m = 3.0;
        params.arrival_vertical_m = 2.0;
        params.arrival_speed_mps = 0.5;
        params.arrival_hold = std::chrono::milliseconds(1000);
        params.visual_warn = std::chrono::milliseconds(5000);
        params.visual_abort = std::chrono::milliseconds(0);

        HandoverWaitTracker tracker;
        uint64_t now_ms = 1000;

        for (std::size_t i = 0; i < actions.size(); ++i) {
            const auto& a = actions[i];
            now_ms += a.dt_ms;

            if (a.do_reset) {
                tracker.Reset();
                if (tracker.arrived() || tracker.arrived_at_ms() != 0) {
                    return "步骤 " + std::to_string(i) + ": Reset 未清零到点态";
                }
                continue;
            }

            HandoverWaitSample sample;
            sample.horizontal_m = a.horiz_m;
            sample.vertical_m = a.vert_m;
            sample.ground_speed_mps = a.speed_mps;
            sample.visual_locked = a.visual_locked;

            const auto st = tracker.Update(sample, now_ms, params);

            // 不变量 1：visual_abort==0 永不触发 abort
            if (st.abort) {
                return "步骤 " + std::to_string(i) +
                       ": visual_abort=0 时误触发 abort";
            }
            // 不变量 2：未判到点时绝不累计等待计时或误告警（防 2026-12-03 迟滞带回归）
            if (!tracker.arrived()) {
                if (st.phase == HandoverWaitPhase::kArrived ||
                    st.phase == HandoverWaitPhase::kNoVisual ||
                    st.waited_ms != 0 || st.warn) {
                    return "步骤 " + std::to_string(i) +
                           ": 未判到点却进入已到点相/累计等待/误告警";
                }
            }
            // 不变量 3：视觉锁定时 waited_ms 必清零、warn 必为 false
            if (a.visual_locked && (st.waited_ms != 0 || st.warn)) {
                return "步骤 " + std::to_string(i) +
                       ": 视觉已锁定但 waited_ms 未清零或 warn 仍为 true";
            }
            // 不变量 4：warn 与 waited_ms 阈值严格一致
            const bool expect_warn =
                st.waited_ms >=
                static_cast<uint64_t>(params.visual_warn.count());
            if (st.warn != expect_warn) {
                return "步骤 " + std::to_string(i) +
                       ": warn 标志与 waited_ms 阈值不一致";
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const WaitAction& a) {
        std::ostringstream oss;
        if (a.do_reset) {
            oss << "Reset";
        } else {
            oss << "Sample(h=" << a.horiz_m << ", v=" << a.vert_m
                << ", spd=" << a.speed_mps << ", lock=" << a.visual_locked
                << ", dt=" << a.dt_ms << "ms)";
        }
        return oss.str();
    };

    CheckStatefulProperty("HandoverWaitTracker 到点与等待计时不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
