// =============================================================================
// visual_tracking_shadow.cpp —— 视觉跟踪控制律影子适配层实现
//
// 说明（阶段四 Task 9 起）：控制律的正规调用点已迁入 MissionStateMachine
// 的 S7 视觉伺服（复用同一 TrackingControlLaw，输出接 FlightController）；
// 本影子的 kControlIntent 输出无消费者（与状态机意图是两个独立 Topic），
// 保留供观察，不参与控制链路，见头文件「与状态机并存」注释。
//
// 节拍循环（固定周期，§7.1）：
//   ① 排空两个输入订阅队列取最新（容量 1 + 丢最旧，只需最新状态）；
//   ② 组装 ControlSnapshot：kLocked → tracked=true 并取平滑中心；
//      姿态缺失/超龄时按配置以零姿态兜底（虚拟姿态影子，日志标注）；
//   ③ TrackingControlLaw::Update；
//   ④ ControlOutput → ControlIntent 映射发布（见头文件 reason_code/模式约定）；
//   ⑤ 节流摘要日志（默认 10s）：离散状态变化立即打印一次，窗口到期时内容与
//      上次完全相同则不打印（静默期不刷屏，故障排查手册 §19）。
//
// 日志纪律：启动/停止/虚拟姿态启用为生命周期 INFO；摘要节流；热路径零日志。
// =============================================================================

#include "control/visual_tracking_shadow.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>

#include <spdlog/spdlog.h>

#include "common/logger.h"
#include "control/staleness_checker.h"

namespace drone::control {
namespace {

std::int64_t SteadyNowMs() {
    return static_cast<std::int64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

// reason_code 影子段（避开骨架期 0-7，见 数据接口文档.md §3.5）
constexpr std::uint32_t kReasonTracking = 100;      // 正常跟踪
constexpr std::uint32_t kReasonCoast = 101;         // Coast 预测跟踪
constexpr std::uint32_t kReasonBrakeHover = 102;    // 判丢刹车
constexpr std::uint32_t kReasonAttitudeStale = 103; // 姿态超龄降级
constexpr std::uint32_t kReasonVisionStale = 104;   // 视觉超龄降级
constexpr std::uint32_t kReasonRelativeEstimateInvalid = 105;  // 相对估计器 Invalid

const char* ModeName(ControlMode mode) {
    switch (mode) {
        case ControlMode::kVelocityHeading: return "速度航向";
        case ControlMode::kBrakeHover:      return "零速刹车";
        case ControlMode::kDegradedHold:    return "降级保持";
    }
    return "未知";
}

const char* ModeCode(ControlMode mode) {
    switch (mode) {
        case ControlMode::kVelocityHeading: return "velocity_heading";
        case ControlMode::kBrakeHover:      return "brake_hover";
        case ControlMode::kDegradedHold:    return "degraded_hold";
    }
    return "unknown";
}

const char* DegradedCode(DegradedReason reason) {
    switch (reason) {
        case DegradedReason::kNone:           return "none";
        case DegradedReason::kAttitudeStale:  return "attitude_stale";
        case DegradedReason::kVisionStale:    return "vision_stale";
        case DegradedReason::kRelativeEstimateInvalid:
            return "relative_estimate_invalid";
    }
    return "unknown";
}

const char* VisualStateCode(common::VisualTargetState s) {
    switch (s) {
        case common::VisualTargetState::kSearching: return "SEARCHING";
        case common::VisualTargetState::kAcquiring: return "ACQUIRING";
        case common::VisualTargetState::kLocked:    return "LOCKED";
        case common::VisualTargetState::kLost:      return "LOST";
    }
    return "UNKNOWN";
}

}  // namespace

void VisualTrackingShadowConfig::Validate() const {
    if (!(frequency_hz > 0.0)) {
        throw std::invalid_argument("visual_tracking.shadow.frequency_hz 必须为正");
    }
    if (summary_log_interval.count() <= 0) {
        throw std::invalid_argument("视觉跟踪影子摘要日志间隔必须为正数");
    }
}

struct VisualTrackingShadow::Impl {
    Impl(TrackingConfig tracking, VisualTrackingShadowConfig shadow)
        : tracking_config(std::move(tracking)),
          shadow_config(shadow),
          law(tracking_config),
          estimator(tracking_config.camera,
                    tracking_config.relative_estimator) {}

    TrackingConfig tracking_config;
    VisualTrackingShadowConfig shadow_config;
    TrackingControlLaw law;
    RelativeTargetEstimator estimator;

    common::Topic<common::VisualTargetStatus>* visual_topic = nullptr;
    common::Topic<common::VisualTargetStatus>::Subscription visual_sub;
    common::Topic<common::FlightStateSnapshot>* flight_topic = nullptr;
    common::Topic<common::FlightStateSnapshot>::Subscription flight_sub;
    common::Topic<common::StereoTargetDistance>* distance_topic = nullptr;
    common::Topic<common::StereoTargetDistance>::Subscription distance_sub;
    common::Topic<common::ControlIntent> intent_output;

    std::atomic<bool> running{false};
    std::thread thread;

    std::atomic<std::uint64_t> intent_count{0};
    std::atomic<std::uint64_t> tick_count{0};
    std::atomic<bool> last_virtual_attitude{false};

    // 最新输入快照（节拍线程独占）
    common::VisualTargetStatus last_status;
    bool has_status = false;
    common::FlightStateSnapshot last_flight;
    bool has_flight = false;
    common::StereoTargetDistance last_distance;
    bool has_distance = false;
    bool virtual_attitude_logged = false;  // 虚拟姿态启用只提示一次
    std::shared_ptr<spdlog::logger> csv_logger;

    /// 排空订阅队列取最新消息（容量 1 + 丢最旧，语义上只需最新）。
    template <typename T>
    void DrainLatest(typename common::Topic<T>::Subscription& sub, T& out,
                     bool& has_flag) {
        while (auto msg = sub.TryTake()) {
            out = **msg;
            has_flag = true;
        }
    }

    ControlSnapshot BuildSnapshot(std::int64_t now_ms) {
        ControlSnapshot snapshot;
        common::FlightStateSnapshot virtual_flight;
        const common::FlightStateSnapshot* flight_ptr = nullptr;
        const bool attitude_fresh =
            has_flight && last_flight.attitude_valid &&
            last_flight.attitude_time_valid &&
            last_flight.attitude_time_ms > 0 &&
            (now_ms - static_cast<std::int64_t>(last_flight.attitude_time_ms)) <=
                tracking_config.control.attitude_stale_ms;
        if (has_flight) {
            flight_ptr = &last_flight;
        }
        if (attitude_fresh) {
            snapshot.attitude_present = true;
            snapshot.attitude_time_ms =
                static_cast<std::int64_t>(last_flight.attitude_time_ms);
            snapshot.roll_rad = last_flight.roll_rad;
            snapshot.pitch_rad = last_flight.pitch_rad;
            snapshot.yaw_rad = last_flight.yaw_rad;
            if (last_flight.local_position_valid) {
                snapshot.velocity_x_mps = last_flight.vx_mps;
                snapshot.velocity_y_mps = last_flight.vy_mps;
                snapshot.velocity_z_mps = last_flight.vz_mps;
            }
            last_virtual_attitude.store(false);
        } else if (shadow_config.virtual_attitude_when_absent) {
            // 虚拟姿态仅用于影子观察：估计器同样按零姿态/零速度的当前样本运行。
            virtual_flight = has_flight ? last_flight : common::FlightStateSnapshot{};
            virtual_flight.attitude_valid = true;
            virtual_flight.attitude_time_valid = true;
            virtual_flight.attitude_time_ms = static_cast<uint64_t>(now_ms);
            virtual_flight.roll_rad = 0.0f;
            virtual_flight.pitch_rad = 0.0f;
            virtual_flight.yaw_rad = 0.0f;
            virtual_flight.local_position_valid = true;
            virtual_flight.vx_mps = 0.0f;
            virtual_flight.vy_mps = 0.0f;
            virtual_flight.vz_mps = 0.0f;
            flight_ptr = &virtual_flight;
            snapshot.attitude_present = true;
            snapshot.attitude_time_ms = now_ms;
            snapshot.roll_rad = 0.0;
            snapshot.pitch_rad = 0.0;
            snapshot.yaw_rad = 0.0;
            last_virtual_attitude.store(true);
            if (!virtual_attitude_logged) {
                virtual_attitude_logged = true;
                SPDLOG_INFO("视觉跟踪影子：姿态缺失/超龄，启用虚拟零姿态"
                            "（仅供观察控制律行为，不产生真实控制输出）");
            }
        } else {
            last_virtual_attitude.store(false);
        }
        // 视觉锁定状态：kLocked 才有效；预测与观测流超龄口径与影子旧实现一致。
        if (has_status) {
            snapshot.visual_locked =
                last_status.state == common::VisualTargetState::kLocked;
            snapshot.visual_predicted = last_status.is_predicted;
            const bool predicted_coast =
                snapshot.visual_locked && last_status.is_predicted &&
                last_status.last_observation_ms > 0;
            const int64_t visual_stale = tracking_config.control.visual_stale_ms;
            if (predicted_coast) {
                const int64_t coast_max = std::max<int64_t>(
                    visual_stale, kVisualCoastMaxFloorMs);
                snapshot.visual_stream_stale =
                    control::StalenessChecker::IsStale(
                        static_cast<int64_t>(last_status.last_observation_ms),
                        now_ms, visual_stale) ||
                    control::StalenessChecker::IsStale(
                        static_cast<int64_t>(last_status.header.receive_time_ms),
                        now_ms, coast_max);
            } else {
                snapshot.visual_stream_stale =
                    last_status.header.receive_time_ms == 0 ||
                    control::StalenessChecker::IsStale(
                        static_cast<int64_t>(last_status.header.receive_time_ms),
                        now_ms, visual_stale);
            }
        } else {
            snapshot.visual_stream_stale = true;
        }
        const common::VisualTargetStatus* visual_ptr =
            has_status ? &last_status : nullptr;
        const common::StereoTargetDistance* distance_ptr =
            has_distance ? &last_distance : nullptr;
        snapshot.target =
            estimator.Update(flight_ptr, visual_ptr, distance_ptr,
                             static_cast<uint64_t>(now_ms));
        return snapshot;
    }

    /// ControlOutput → ControlIntent 映射（约定见头文件注释）。
    common::ControlIntent MapIntent(const ControlOutput& out, std::int64_t now_ms,
                                    std::uint64_t sequence) {
        common::ControlIntent intent;
        intent.header.sequence = sequence;
        intent.header.source_time_ms = static_cast<std::uint64_t>(now_ms);
        intent.header.receive_time_ms = static_cast<std::uint64_t>(now_ms);
        intent.header.valid_for_ms = static_cast<std::uint64_t>(
            2000.0 / shadow_config.frequency_hz);  // 两个影子控制周期
        intent.header.source_id = 0;
        intent.header.health = 1;
        intent.header.frame_id = 0;
        intent.control_source = 1;  // 1=视觉
        intent.priority = 0;

        switch (out.mode) {
            case ControlMode::kVelocityHeading:
                intent.type = common::ControlIntentType::kVelocityHeading;
                intent.target_x = static_cast<float>(out.vx_mps);
                intent.target_y = static_cast<float>(out.vy_mps);
                intent.target_z = static_cast<float>(out.vz_mps);
                intent.yaw_deg = static_cast<float>(out.yaw_deg);
                intent.yaw_rate_dps = static_cast<float>(out.yaw_rate_dps);
                intent.reason_code =
                    out.coast_active ? kReasonCoast : kReasonTracking;
                break;
            case ControlMode::kBrakeHover:
                intent.type = common::ControlIntentType::kBrakeHover;
                intent.reason_code = kReasonBrakeHover;
                break;
            case ControlMode::kDegradedHold:
                intent.type = common::ControlIntentType::kNone;
                switch (out.degraded_reason) {
                    case DegradedReason::kAttitudeStale:
                        intent.reason_code = kReasonAttitudeStale;
                        break;
                    case DegradedReason::kVisionStale:
                        intent.reason_code = kReasonVisionStale;
                        break;
                    case DegradedReason::kRelativeEstimateInvalid:
                        intent.reason_code = kReasonRelativeEstimateInvalid;
                        break;
                    default:
                        intent.reason_code = 0;
                        break;
                }
                break;
        }
        return intent;
    }

    /// 摘要抑制指纹（故障排查手册 §19）：离散状态（模式/有效/coast/虚拟姿态/
    /// 距离有效性）任一变化 ⇒ 立即打印一次；窗口到期时与上次打印指纹完全相同
    /// （含速度/距离数值）⇒ 视为静默重复，跳过不打印。
    struct SummaryFingerprint {
        ControlMode mode = ControlMode::kBrakeHover;
        bool valid = false;
        bool coast = false;
        bool virtual_attitude = false;
        bool distance_valid = false;
        double vx_mps = 0.0;
        double vy_mps = 0.0;
        double vz_mps = 0.0;
        double yaw_rate_dps = 0.0;
        double distance_m = 0.0;

        bool operator==(const SummaryFingerprint& other) const {
            return mode == other.mode && valid == other.valid &&
                   coast == other.coast &&
                   virtual_attitude == other.virtual_attitude &&
                   distance_valid == other.distance_valid &&
                   vx_mps == other.vx_mps && vy_mps == other.vy_mps &&
                   vz_mps == other.vz_mps &&
                   yaw_rate_dps == other.yaw_rate_dps &&
                   distance_m == other.distance_m;
        }
        bool operator!=(const SummaryFingerprint& other) const {
            return !(*this == other);
        }

        /// 离散状态子集（连续量不参与）：变化立即触发打印。
        /// 2026-12-04：coast 高频闪烁（false↔true）改由异步 CSV 逐拍记录，不再
        /// 触发主日志即时打印，避免间歇漏检期每秒刷屏十余行。
        bool DiscreteChangedFrom(const SummaryFingerprint& last) const {
            return mode != last.mode || valid != last.valid ||
                   virtual_attitude != last.virtual_attitude ||
                   distance_valid != last.distance_valid;
        }
    };

    void Run() {
        const auto period = std::chrono::duration<double>(
            1.0 / shadow_config.frequency_hz);
        auto next_tick = std::chrono::steady_clock::now();
        std::int64_t last_summary_ms = 0;
        ControlOutput last_out;
        // 摘要抑制状态：首拍必打印一次（确认组件活着，§19）
        SummaryFingerprint last_summary;
        bool has_summary = false;

        while (running.load()) {
            next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                period);
            const std::int64_t now_ms = SteadyNowMs();

            DrainLatest(visual_sub, last_status, has_status);
            DrainLatest(flight_sub, last_flight, has_flight);
            // 未接线时 distance_sub 为空 Subscription，TryTake 恒 nullopt，安全；
            // 仅用有效测距更新缓存，避免偶发单帧 valid=false（如帧未配）把上一拍有效
            // 有效距离立即覆盖成无效；持续无有效测距由 distance_stale_ms 统一收口。
            while (auto msg = distance_sub.TryTake()) {
                if ((*msg)->valid && (*msg)->header.receive_time_ms > 0) {
                    last_distance = **msg;
                    has_distance = true;
                }
            }

            const ControlSnapshot snapshot = BuildSnapshot(now_ms);
            last_out = law.Update(snapshot, now_ms);
            tick_count.fetch_add(1);

            auto intent = std::make_shared<common::ControlIntent>(
                MapIntent(last_out, now_ms, intent_count.load() + 1));
            (void)intent_output.Publish(std::move(intent));
            intent_count.fetch_add(1);

            const bool distance_present = snapshot.target.range_valid;
            if (csv_logger && has_status &&
                (last_status.state == common::VisualTargetState::kLocked ||
                 last_out.mode != ControlMode::kBrakeHover || distance_present)) {
                const std::int64_t age_ms =
                    (last_status.header.receive_time_ms > 0 &&
                     now_ms >= static_cast<std::int64_t>(
                                   last_status.header.receive_time_ms))
                        ? (now_ms - static_cast<std::int64_t>(
                                        last_status.header.receive_time_ms))
                        : 0;
                constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
                csv_logger->info(
                    "{},shadow,{},{},{},{},{:.3f},{:.1f},{:.1f},{:.2f},{:.2f},"
                    "{:.1f},{:.1f},{},{},{},{},{:.3f},{},{},{:.3f},{:.3f},{:.3f},{:.2f}"
                    ",,,,,{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f}"
                    ",{},{},{},{:.3f},{:.2f},{:.2f},{:.2f}",
                    now_ms, last_status.frame_sequence,
                    VisualStateCode(last_status.state), last_status.track_id,
                    last_out.coast_active ? 1 : 0, last_status.confidence,
                    last_status.center_pixel_x, last_status.center_pixel_y,
                    last_status.velocity_pixel_x, last_status.velocity_pixel_y,
                    last_status.bbox_w, last_status.bbox_h,
                    last_status.consecutive_detected_frames,
                    last_status.consecutive_missed_frames, age_ms,
                    distance_present ? 1 : 0,
                    distance_present ? snapshot.target.forward_range_m : 0.0,
                    ModeCode(last_out.mode),
                    DegradedCode(last_out.degraded_reason), last_out.vx_mps,
                    last_out.vy_mps, last_out.vz_mps, last_out.yaw_rate_dps,
                    last_out.beta_rel_deg, last_out.alpha_deg,
                    snapshot.roll_rad * kRadToDeg,
                    snapshot.pitch_rad * kRadToDeg,
                    snapshot.yaw_rad * kRadToDeg,
                    has_flight ? static_cast<double>(last_flight.vx_mps) : 0.0,
                    has_flight ? static_cast<double>(last_flight.vy_mps) : 0.0,
                    has_flight ? static_cast<double>(last_flight.vz_mps) : 0.0,
                    last_out.estimate_position_valid ? 1 : 0,
                    last_out.measurement_age_ms, last_out.range_age_ms,
                    last_out.forward_range_m,
                    last_out.heading_feedforward_dps,
                    last_out.vertical_feedforward_mps,
                    last_out.range_feedforward_mps);
            }
            SummaryFingerprint summary_now;
            summary_now.mode = last_out.mode;
            summary_now.valid = last_out.valid;
            summary_now.coast = last_out.coast_active;
            summary_now.virtual_attitude = last_virtual_attitude.load();
            summary_now.distance_valid = distance_present;
            summary_now.vx_mps = last_out.vx_mps;
            summary_now.vy_mps = last_out.vy_mps;
            summary_now.vz_mps = last_out.vz_mps;
            summary_now.yaw_rate_dps = last_out.yaw_rate_dps;
            summary_now.distance_m =
                distance_present ? snapshot.target.forward_range_m : 0.0;

            const bool summary_due =
                now_ms - last_summary_ms >=
                shadow_config.summary_log_interval.count();
            const bool discrete_changed =
                !has_summary || summary_now.DiscreteChangedFrom(last_summary);
            if (discrete_changed || summary_due) {
                // 离散状态变化立即打印；窗口到期时内容与上次完全相同则跳过
                //（静默期不再重复刷屏，故障排查手册 §19）。
                if (discrete_changed || summary_now != last_summary) {
                    char distance_buf[32];
                    if (distance_present) {
                        std::snprintf(distance_buf, sizeof(distance_buf),
                                      "%.2fm(有效=1)",
                                      snapshot.target.forward_range_m);
                    } else {
                        std::snprintf(distance_buf, sizeof(distance_buf),
                                      "--(有效=0)");
                    }
                    SPDLOG_INFO(
                        "视觉跟踪影子摘要: 模式={} 有效={} vx={:.2f} vy={:.2f} "
                        "vz={:.2f} yaw_rate={:.1f}dps coast={} 虚拟姿态={} 距离={}",
                        ModeName(last_out.mode), last_out.valid, last_out.vx_mps,
                        last_out.vy_mps, last_out.vz_mps, last_out.yaw_rate_dps,
                        last_out.coast_active, last_virtual_attitude.load(),
                        distance_buf);
                }
                last_summary = summary_now;
                has_summary = true;
                last_summary_ms = now_ms;
            }

            std::this_thread::sleep_until(next_tick);
            // 严重滞后（睡眠错过多个周期）时重置节拍基准，避免追帧空转
            if (std::chrono::steady_clock::now() - next_tick >
                std::chrono::milliseconds(500)) {
                next_tick = std::chrono::steady_clock::now();
            }
        }
    }
};

VisualTrackingShadow::VisualTrackingShadow(TrackingConfig tracking_config,
                                           VisualTrackingShadowConfig shadow_config)
    : impl_(std::make_unique<Impl>(std::move(tracking_config), shadow_config)) {
    // 构造期校验（初始化抛异常规范）；Impl 构造完成后这里复核一份副本语义
    impl_->tracking_config.Validate();
    impl_->shadow_config.Validate();
}

VisualTrackingShadow::~VisualTrackingShadow() { Stop(); }

bool VisualTrackingShadow::Start() {
    if (impl_->running.load()) {
        return true;  // 幂等
    }
    if (impl_->visual_topic == nullptr) {
        SPDLOG_ERROR("视觉跟踪影子启动失败：视觉状态输入未接线");
        return false;
    }
    // 容量 1 + 丢最旧：节拍循环只消费最新状态
    impl_->visual_sub = impl_->visual_topic->Subscribe(
        1, common::Topic<common::VisualTargetStatus>::OverflowPolicy::kDropOldest);
    if (impl_->flight_topic != nullptr) {
        impl_->flight_sub = impl_->flight_topic->Subscribe(
            1, common::Topic<common::FlightStateSnapshot>::OverflowPolicy::kDropOldest);
    }
    if (impl_->distance_topic != nullptr) {
        // 容量 8 + 丢最旧：同一节拍内可能连续发布多框/多帧（有效与无效交替），
        // 避免单槽队列让紧随其后的 valid=false 在消费前顶掉 valid=true。
        impl_->distance_sub = impl_->distance_topic->Subscribe(
            8, common::Topic<common::StereoTargetDistance>::OverflowPolicy::kDropOldest);
    }
    impl_->running.store(true);
    impl_->csv_logger = spdlog::get(common::kVisualTelemetryCsvLoggerName);
    impl_->thread = std::thread([this] { impl_->Run(); });
    SPDLOG_INFO("视觉跟踪影子启动: 频率={}Hz 虚拟姿态={} 姿态输入={} 距离输入={}",
                impl_->shadow_config.frequency_hz,
                impl_->shadow_config.virtual_attitude_when_absent,
                impl_->flight_topic != nullptr,
                impl_->distance_topic != nullptr);
    return true;
}

void VisualTrackingShadow::Stop() {
    if (!impl_->running.exchange(false)) {
        return;  // 幂等
    }
    if (impl_->thread.joinable()) {
        impl_->thread.join();
    }
    impl_->law.Reset();
    SPDLOG_INFO("视觉跟踪影子停止: 节拍={} 意图={}", impl_->tick_count.load(),
                impl_->intent_count.load());
}

bool VisualTrackingShadow::IsRunning() const { return impl_->running.load(); }

void VisualTrackingShadow::SetVisualInput(
    common::Topic<common::VisualTargetStatus>& input) {
    impl_->visual_topic = &input;
}

void VisualTrackingShadow::SetFlightInput(
    common::Topic<common::FlightStateSnapshot>& input) {
    impl_->flight_topic = &input;
}

void VisualTrackingShadow::SetDistanceInput(
    common::Topic<common::StereoTargetDistance>& input) {
    impl_->distance_topic = &input;
}

common::Topic<common::ControlIntent>& VisualTrackingShadow::IntentOutput() {
    return impl_->intent_output;
}

std::uint64_t VisualTrackingShadow::IntentCount() const {
    return impl_->intent_count.load();
}

std::uint64_t VisualTrackingShadow::TickCount() const {
    return impl_->tick_count.load();
}

bool VisualTrackingShadow::LastUsedVirtualAttitude() const {
    return impl_->last_virtual_attitude.load();
}

}  // namespace drone::control
