// =============================================================================
// visual_target_monitor.cpp —— 基于 OC-SORT 的视觉目标追踪与稳定性判定实现
//
// 内部数据流：
//   VisualTargetObservation
//     ─► OcSortSession（AdaptYoloObservation → OcSort → LockStateMachine）
//     ─► 映射为 VisualTargetStatus（SEARCHING / ACQUIRING / LOCKED / LOST）
//
// 状态映射约定（保证下游 PrimaryTargetRangeBinder / VisualHandoverCoordinator /
// VisualTrackingShadow / FrameCompositor 契约完全兼容）：
//   - LockState::kLocked   → VisualTargetState::kLocked，is_predicted=false，
//                            raw_match_valid=true（last_box 供双目同框绑定），
//                            center/bbox 取 7 维卡尔曼 state_box，velocity 取 kf_velocity；
//   - LockState::kCoasting → VisualTargetState::kLocked，is_predicted=true，
//                            raw_match_valid=false（禁止用外推框绑定测距），
//                            frame_sequence 与 last_seen_ms 保持上次实测值不伪造新鲜度；
//   - LockStateMachine 超时重置或观测流超时 → VisualTargetState::kLost（不重置 OcSort，
//                            保留 max_age=45 帧 ORU 跨遮挡找回同一 ID 能力）；
//   - LockState::kSearching 且存在本帧命中的未成熟候选轨迹 → VisualTargetState::kAcquiring；
//   - 其余情况 → 保持 SEARCHING（或维持既有 LOST，避免静默期来回翻动）。
// =============================================================================

#include "perception/visual_target_monitor.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

#include <spdlog/spdlog.h>

#include "common/logger.h"

namespace drone::perception {
namespace {

uint64_t SteadyNowMs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

uint64_t SaturatingAddMs(uint64_t base_ms, uint64_t delta_ms) {
    const uint64_t maximum = std::numeric_limits<uint64_t>::max();
    return delta_ms > maximum - base_ms ? maximum : base_ms + delta_ms;
}

/// 异常日志节流：第 1 次与每满 100 次才打印，避免高频异常刷屏。
bool ShouldLogThrottled(uint64_t count) {
    return count == 1 || count % 100 == 0;
}

/// 状态名，用于日志与遥测 CSV。
const char* StateName(common::VisualTargetState state) {
    switch (state) {
        case common::VisualTargetState::kSearching:
            return "SEARCHING";
        case common::VisualTargetState::kAcquiring:
            return "ACQUIRING";
        case common::VisualTargetState::kLocked:
            return "LOCKED";
        case common::VisualTargetState::kLost:
            return "LOST";
    }
    return "UNKNOWN";
}

OcSortSessionConfig MakeSessionConfig(const VisualTargetMonitorConfig& cfg) {
    OcSortSessionConfig session_cfg;
    session_cfg.ocsort = cfg.ocsort;
    session_cfg.lock = cfg.lock;
    session_cfg.adapter = cfg.adapter;
    return session_cfg;
}

const TrackSnapshot* FindSnapshotById(
    const std::vector<TrackSnapshot>& snapshots, int id) {
    for (const TrackSnapshot& snapshot : snapshots) {
        if (snapshot.id == id) {
            return &snapshot;
        }
    }
    return nullptr;
}

/// 在 SEARCHING 阶段挑选最有希望进入锁定的本帧命中候选轨迹（用于 ACQUIRING 展示）。
const TrackSnapshot* PickAcquiringSnapshot(
    const std::vector<TrackSnapshot>& snapshots, int image_width,
    int image_height, LockSelection selection) {
    const double center_x = static_cast<double>(image_width) / 2.0;
    const double center_y = static_cast<double>(image_height) / 2.0;
    const double width_scale =
        static_cast<double>(std::max(image_width, 1));
    const double height_scale =
        static_cast<double>(std::max(image_height, 1));

    const TrackSnapshot* best = nullptr;
    std::tuple<int, double, double, double, int> best_key;
    for (const TrackSnapshot& snapshot : snapshots) {
        if (snapshot.time_since_update != 0) {
            continue;
        }
        const double area = std::max(0.0, snapshot.box.width()) *
                            std::max(0.0, snapshot.box.height());
        const double dx =
            (snapshot.box.center_x() - center_x) / width_scale;
        const double dy =
            (snapshot.box.center_y() - center_y) / height_scale;
        const double distance = dx * dx + dy * dy;
        const std::tuple<int, double, double, double, int> key =
            (selection == LockSelection::kArea)
                ? std::make_tuple(-snapshot.hit_streak, -area, distance,
                                  -snapshot.raw_confidence, snapshot.id)
                : std::make_tuple(-snapshot.hit_streak, distance, -area,
                                  -snapshot.raw_confidence, snapshot.id);
        if (best == nullptr || key < best_key) {
            best = &snapshot;
            best_key = key;
        }
    }
    return best;
}

}  // namespace

void VisualTargetMonitorConfig::Validate() const {
    if (input_queue_capacity == 0) {
        throw std::invalid_argument("视觉稳定性判定订阅队列容量必须为正数");
    }
    if (publish_interval.count() <= 0) {
        throw std::invalid_argument("视觉稳定性判定发布周期必须为正数");
    }
    if (observation_timeout.count() <= 0) {
        throw std::invalid_argument("视觉稳定性判定观测超时必须为正数");
    }
    ocsort.Validate();
    lock.Validate();
    adapter.Validate();
    if (transition_log_interval.count() <= 0) {
        throw std::invalid_argument("视觉稳定性判定状态日志间隔必须为正数");
    }
    if (status_log_interval.count() <= 0) {
        throw std::invalid_argument("视觉稳定性判定摘要日志间隔必须为正数");
    }
}

struct VisualTargetMonitor::Impl {
    explicit Impl(VisualTargetMonitorConfig value)
        : config(std::move(value)),
          session(MakeSessionConfig(config)) {}

    VisualTargetMonitorConfig config;
    OcSortSession session;
    common::Topic<common::VisualTargetObservation>* input_topic = nullptr;
    common::Topic<common::VisualTargetObservation>::Subscription input_sub;
    common::Topic<common::VisualTargetStatus> status_output;

    std::atomic<bool> running{false};
    std::thread thread;

    std::atomic<uint64_t> observation_count{0};
    std::atomic<uint64_t> detected_observation_count{0};
    std::atomic<uint64_t> error_count{0};
    std::atomic<uint64_t> state_transition_count{0};
    uint64_t status_sequence = 0;
    std::shared_ptr<spdlog::logger> csv_logger;

    void WriteCsvRow(uint64_t now_ms,
                     const common::VisualTargetObservation& obs) const {
        if (!csv_logger) {
            return;
        }
        const uint64_t age_ms =
            (last_seen_ms > 0 && now_ms >= last_seen_ms) ? (now_ms - last_seen_ms) : 0;
        csv_logger->info(
            "{},monitor,{},{},{},{},{:.3f},{:.1f},{:.1f},{:.2f},{:.2f},{:.1f},{:.1f},"
            "{},{},{},,,,,,,,,{},{:.1f},{:.1f},{:.1f},,,,,,,,,,,,,,,",
            now_ms, obs.frame_sequence, StateName(state), track_id,
            is_predicted ? 1 : 0, smoothed_confidence, smoothed_cx, smoothed_cy,
            velocity_x, velocity_y, last_bbox_w, last_bbox_h,
            consecutive_detected, consecutive_missed, age_ms,
            obs.candidate_count, obs.luma_mean, obs.overexposed_pct,
            obs.e2e_latency_ms);
    }

    // 以下状态为消费线程独占，无需加锁。
    common::VisualTargetState state = common::VisualTargetState::kSearching;
    int consecutive_detected = 0;
    int consecutive_missed = 0;
    double smoothed_cx = 0.0;
    double smoothed_cy = 0.0;
    double smoothed_confidence = 0.0;
    bool is_predicted = false;
    int32_t track_id = -1;
    uint32_t class_id = 0;
    // 主目标本帧实测匹配到的原始框（非预测）；供下游把测距绑定到同一目标。
    bool raw_match_valid = false;
    float raw_bbox_x = 0.f;
    float raw_bbox_y = 0.f;
    float raw_bbox_w = 0.f;
    float raw_bbox_h = 0.f;
    double velocity_x = 0.0;
    double velocity_y = 0.0;
    uint64_t last_seen_ms = 0;
    uint64_t last_observation_ms = 0;
    uint64_t last_capture_time_ms = 0;
    float last_e2e_latency_ms = 0.f;
    uint64_t frame_sequence = 0;
    uint64_t observation_frame_sequence = 0;
    double inference_frame_stride = 1.0;
    uint32_t frame_width = 0;
    uint32_t frame_height = 0;
    double last_bbox_w = 0.0;
    double last_bbox_h = 0.0;
    int last_timeout_reset_count = 0;

    bool has_last_raw_center = false;
    double last_raw_cx = 0.0;
    double last_raw_cy = 0.0;
    double window_speed_sum = 0.0;
    double window_speed_max = 0.0;
    uint64_t window_speed_samples = 0;

    common::VisualTargetState last_logged_state =
        common::VisualTargetState::kSearching;
    bool state_log_pending = false;
    uint64_t last_transition_log_ms = 0;
    uint64_t last_status_log_ms = 0;
    uint64_t transitions_at_last_log = 0;
    uint64_t window_observation_count = 0;
    uint64_t window_detected_count = 0;
    uint64_t transitions_at_last_summary = 0;
    uint64_t errors_at_last_summary = 0;
    bool first_summary_done = false;

    mutable std::mutex last_status_mutex;
    common::VisualTargetStatus last_status;

    void ClearActiveTrackFields() {
        is_predicted = false;
        track_id = -1;
        class_id = 0;
        raw_match_valid = false;
        raw_bbox_x = 0.f;
        raw_bbox_y = 0.f;
        raw_bbox_w = 0.f;
        raw_bbox_h = 0.f;
        velocity_x = 0.0;
        velocity_y = 0.0;
    }

    /// 统一入口的状态赋值，负责变化检测与日志 pending 标记。
    /// 注：进入 LOST/SEARCHING 时不重置 OcSort，以保留 max_age 窗口内 ORU 跨遮挡保 ID 能力。
    void SetState(common::VisualTargetState next) {
        if (next == state) {
            return;
        }
        state = next;
        if (next == common::VisualTargetState::kLost ||
            next == common::VisualTargetState::kSearching) {
            ClearActiveTrackFields();
        }
        state_log_pending = true;
        ++state_transition_count;
    }

    void ResetState() {
        state = common::VisualTargetState::kSearching;
        last_logged_state = common::VisualTargetState::kSearching;
        state_log_pending = false;
        last_transition_log_ms = 0;
        last_status_log_ms = 0;
        transitions_at_last_log = state_transition_count.load();
        window_observation_count = 0;
        window_detected_count = 0;
        transitions_at_last_summary = state_transition_count.load();
        errors_at_last_summary = error_count.load();
        first_summary_done = false;
        consecutive_detected = 0;
        consecutive_missed = 0;
        smoothed_cx = 0.0;
        smoothed_cy = 0.0;
        smoothed_confidence = 0.0;
        session.Reset();
        last_timeout_reset_count = 0;
        ClearActiveTrackFields();
        last_seen_ms = 0;
        last_observation_ms = 0;
        last_capture_time_ms = 0;
        last_e2e_latency_ms = 0.f;
        frame_sequence = 0;
        observation_frame_sequence = 0;
        inference_frame_stride = 1.0;
        frame_width = 0;
        frame_height = 0;
        last_bbox_w = 0.0;
        last_bbox_h = 0.0;
        has_last_raw_center = false;
        last_raw_cx = 0.0;
        last_raw_cy = 0.0;
        window_speed_sum = 0.0;
        window_speed_max = 0.0;
        window_speed_samples = 0;
    }

    void RecordRawSpeedSample(double raw_cx, double raw_cy) {
        if (has_last_raw_center && consecutive_detected >= 2) {
            const double dx = raw_cx - last_raw_cx;
            const double dy = raw_cy - last_raw_cy;
            const double speed = std::hypot(dx, dy);
            window_speed_sum += speed;
            window_speed_max = std::max(window_speed_max, speed);
            ++window_speed_samples;
        }
        last_raw_cx = raw_cx;
        last_raw_cy = raw_cy;
        has_last_raw_center = true;
    }

    void HandleObservation(const common::VisualTargetObservation& observation) {
        const uint64_t now_ms = SteadyNowMs();
        ++observation_count;
        last_observation_ms = now_ms;
        // 每帧无条件覆盖采集时刻/端到端延迟：当前帧缺失或非法时必须写 0，
        // 不得沿用上一帧旧值，否则下游会把旧时间戳当成本帧观测年龄。
        last_capture_time_ms = observation.header.source_time_ms;
        last_e2e_latency_ms =
            (std::isfinite(observation.e2e_latency_ms) &&
             observation.e2e_latency_ms >= 0.f)
                ? observation.e2e_latency_ms
                : 0.f;
        if (observation_frame_sequence > 0 &&
            observation.frame_sequence > observation_frame_sequence) {
            const double raw_stride = std::clamp(
                static_cast<double>(observation.frame_sequence -
                                    observation_frame_sequence),
                1.0, 10.0);
            inference_frame_stride =
                inference_frame_stride * 0.7 + raw_stride * 0.3;
        }
        observation_frame_sequence = observation.frame_sequence;
        frame_width = observation.frame_width;
        frame_height = observation.frame_height;

        // 多候选诊断计数：多目标由 OC-SORT 做 ID 关联与主目标锁定。
        if (observation.candidate_count > 1) {
            const uint64_t count = ++error_count;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "视觉稳定性判定收到多目标候选，由 OC-SORT 维持主目标锁定: candidates={} count={}",
                    observation.candidate_count, count);
            }
        }

        const OcSortFrameResult tr = session.Process(observation);
        ++window_observation_count;

        // 1) OC-SORT 锁定态且本帧实测命中（含 BYTE 低分续命命中）
        if (tr.state == LockState::kLocked && tr.locked_id.has_value()) {
            const TrackSnapshot* snap =
                FindSnapshotById(tr.snapshots, *tr.locked_id);
            if (snap != nullptr) {
                frame_sequence = observation.frame_sequence;
                ++detected_observation_count;
                ++window_detected_count;
                consecutive_detected += 1;
                consecutive_missed = 0;

                // 平滑中心与框尺寸取 7 维卡尔曼 state_box，原始匹配框取 last_box 供双目同框绑定。
                smoothed_cx = snap->state_box.center_x();
                smoothed_cy = snap->state_box.center_y();
                last_bbox_w = snap->state_box.width();
                last_bbox_h = snap->state_box.height();
                smoothed_confidence = snap->raw_confidence;
                is_predicted = false;
                track_id = snap->id;
                class_id = static_cast<uint32_t>(std::max(0, snap->cls_id));
                velocity_x = snap->kf_velocity[0];
                velocity_y = snap->kf_velocity[1];

                if (snap->has_last_observation && snap->last_box.valid()) {
                    raw_match_valid = true;
                    raw_bbox_x = static_cast<float>(snap->last_box.x1);
                    raw_bbox_y = static_cast<float>(snap->last_box.y1);
                    raw_bbox_w = static_cast<float>(snap->last_box.width());
                    raw_bbox_h = static_cast<float>(snap->last_box.height());
                    RecordRawSpeedSample(snap->last_box.center_x(),
                                         snap->last_box.center_y());
                } else {
                    raw_match_valid = false;
                    raw_bbox_x = 0.f;
                    raw_bbox_y = 0.f;
                    raw_bbox_w = 0.f;
                    raw_bbox_h = 0.f;
                    RecordRawSpeedSample(smoothed_cx, smoothed_cy);
                }
                last_seen_ms = now_ms;
                SetState(common::VisualTargetState::kLocked);
                WriteCsvRow(now_ms, observation);
                return;
            }
        }

        // 2) OC-SORT COASTING 态（锁定宽限期内）：映射为 LOCKED + is_predicted=true，
        //    保持 frame_sequence / last_seen_ms 不推进，raw_match_valid=false。
        if (tr.state == LockState::kCoasting && tr.locked_id.has_value()) {
            has_last_raw_center = false;
            consecutive_detected = 0;
            consecutive_missed = tr.lost_frames;
            raw_match_valid = false;
            raw_bbox_x = 0.f;
            raw_bbox_y = 0.f;
            raw_bbox_w = 0.f;
            raw_bbox_h = 0.f;
            is_predicted = true;
            track_id = *tr.locked_id;

            const TrackSnapshot* snap =
                FindSnapshotById(tr.snapshots, *tr.locked_id);
            if (snap != nullptr) {
                smoothed_cx = snap->state_box.center_x();
                smoothed_cy = snap->state_box.center_y();
                last_bbox_w = snap->state_box.width();
                last_bbox_h = snap->state_box.height();
                smoothed_confidence = snap->raw_confidence;
                class_id = static_cast<uint32_t>(std::max(0, snap->cls_id));
                velocity_x = snap->kf_velocity[0];
                velocity_y = snap->kf_velocity[1];
            } else if (tr.coast_box.has_value()) {
                smoothed_cx = tr.coast_box->center_x();
                smoothed_cy = tr.coast_box->center_y();
                last_bbox_w = tr.coast_box->width();
                last_bbox_h = tr.coast_box->height();
            }
            SetState(common::VisualTargetState::kLocked);
            WriteCsvRow(now_ms, observation);
            return;
        }

        // 3) LockStateMachine 超过 max_lost_frames 触发超时重置 → 进入 LOST。
        const int timeout_resets = session.Lock().TimeoutResetCount();
        if (timeout_resets > last_timeout_reset_count) {
            last_timeout_reset_count = timeout_resets;
            has_last_raw_center = false;
            consecutive_detected = 0;
            consecutive_missed += 1;
            ClearActiveTrackFields();
            SetState(common::VisualTargetState::kLost);
            WriteCsvRow(now_ms, observation);
            return;
        }

        // 4) SEARCHING：若本帧存在正在起批/成熟中的活跃轨迹，映射为 ACQUIRING。
        const TrackSnapshot* acquiring = PickAcquiringSnapshot(
            tr.snapshots, static_cast<int>(observation.frame_width),
            static_cast<int>(observation.frame_height), config.lock.selection);
        if (acquiring != nullptr) {
            frame_sequence = observation.frame_sequence;
            ++detected_observation_count;
            ++window_detected_count;
            consecutive_detected = std::max(1, acquiring->hit_streak);
            consecutive_missed = 0;
            smoothed_cx = acquiring->state_box.center_x();
            smoothed_cy = acquiring->state_box.center_y();
            last_bbox_w = acquiring->state_box.width();
            last_bbox_h = acquiring->state_box.height();
            smoothed_confidence = acquiring->raw_confidence;
            is_predicted = false;
            track_id = acquiring->id;
            class_id = static_cast<uint32_t>(std::max(0, acquiring->cls_id));
            velocity_x = acquiring->kf_velocity[0];
            velocity_y = acquiring->kf_velocity[1];
            raw_match_valid = false;
            raw_bbox_x = 0.f;
            raw_bbox_y = 0.f;
            raw_bbox_w = 0.f;
            raw_bbox_h = 0.f;
            RecordRawSpeedSample(acquiring->box.center_x(),
                                 acquiring->box.center_y());
            last_seen_ms = now_ms;
            SetState(common::VisualTargetState::kAcquiring);
            WriteCsvRow(now_ms, observation);
            return;
        }

        // 5) 无任何活跃命中轨迹：若原在 ACQUIRING 则回退 SEARCHING，已在 LOST 则保持 LOST。
        has_last_raw_center = false;
        consecutive_detected = 0;
        consecutive_missed += 1;
        ClearActiveTrackFields();
        if (state != common::VisualTargetState::kLost) {
            SetState(common::VisualTargetState::kSearching);
        }
        WriteCsvRow(now_ms, observation);
    }

    /// 观测超时检查：YOLO 线程停止或卡死时消息流整体中断。
    void CheckObservationTimeout(uint64_t now_ms) {
        if (last_observation_ms == 0) {
            return;
        }
        if (now_ms - last_observation_ms <
            static_cast<uint64_t>(config.observation_timeout.count())) {
            return;
        }
        // 观测流已超时：采集时刻/延迟不再对应当前目标，清 0 避免陈旧时间戳
        // 在状态输出里被消费（预测年龄/延迟诊断）。
        last_capture_time_ms = 0;
        last_e2e_latency_ms = 0.f;
        if (state != common::VisualTargetState::kLost) {
            // 观测流断流后清空跟踪器，防止恢复后旧帧残影误关联。
            session.Reset();
            last_timeout_reset_count = 0;
            SetState(common::VisualTargetState::kLost);
            consecutive_detected = 0;
            const uint64_t count = ++error_count;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "视觉观测超时，判定目标丢失: last_age_ms={} count={}",
                    now_ms - last_observation_ms, count);
            }
        }
    }

    common::VisualTargetStatus BuildStatus(uint64_t /*now_ms*/) const {
        common::VisualTargetStatus status;
        status.header.sequence = status_sequence + 1;
        // LOCKED 态填最近一次实测时刻 last_seen_ms（防 Coasting 宽限期伪造新鲜度架空
        // visual_stale_ms）；其他态填最近一次观测到达时刻 last_observation_ms。
        const uint64_t freshness_ms =
            (state == common::VisualTargetState::kLocked && last_seen_ms > 0)
                ? last_seen_ms
                : last_observation_ms;
        status.header.source_time_ms = freshness_ms;
        status.header.receive_time_ms = freshness_ms;
        status.header.source_id = 0;
        status.header.health = 1;
        status.header.frame_id = 0;
        status.state = state;
        status.frame_sequence = frame_sequence;
        status.last_seen_ms = last_seen_ms;
        status.capture_time_ms = last_capture_time_ms;
        status.e2e_latency_ms = last_e2e_latency_ms;
        status.consecutive_detected_frames = consecutive_detected;
        status.consecutive_missed_frames = consecutive_missed;
        status.confidence = static_cast<float>(smoothed_confidence);
        status.center_pixel_x = static_cast<float>(smoothed_cx);
        status.center_pixel_y = static_cast<float>(smoothed_cy);
        status.frame_width = frame_width;
        status.frame_height = frame_height;
        status.valid = state == common::VisualTargetState::kLocked;
        status.is_predicted = is_predicted;
        status.track_id = track_id;
        status.velocity_pixel_x = static_cast<float>(velocity_x);
        status.velocity_pixel_y = static_cast<float>(velocity_y);
        status.bbox_w = static_cast<float>(last_bbox_w);
        status.bbox_h = static_cast<float>(last_bbox_h);
        status.raw_match_valid = raw_match_valid;
        status.raw_bbox_x = raw_bbox_x;
        status.raw_bbox_y = raw_bbox_y;
        status.raw_bbox_w = raw_bbox_w;
        status.raw_bbox_h = raw_bbox_h;
        status.observation_frame_sequence = observation_frame_sequence;
        status.last_observation_ms = last_observation_ms;
        status.class_id = class_id;
        status.inference_frame_stride =
            static_cast<float>(inference_frame_stride);
        return status;
    }

    /// 状态变化日志与周期摘要（低频日志，不进入逐帧热路径）。
    void MaybeLog(uint64_t now_ms) {
        if (state_log_pending &&
            now_ms - last_transition_log_ms >=
                static_cast<uint64_t>(config.transition_log_interval.count())) {
            const uint64_t transitions = state_transition_count.load();
            const bool redundant_unlocked_chatter =
                (last_logged_state == state) &&
                (state == common::VisualTargetState::kSearching ||
                 state == common::VisualTargetState::kLost);
            if (!redundant_unlocked_chatter) {
                SPDLOG_INFO(
                    "视觉稳定性状态变化: {} -> {} track_id={} 连续检测={} 连续丢失={} 置信度={:.2f} 新增转换={} 累计转换={} 累计观测={}",
                    StateName(last_logged_state), StateName(state), track_id,
                    consecutive_detected, consecutive_missed,
                    smoothed_confidence, transitions - transitions_at_last_log,
                    transitions, observation_count.load());
            }
            last_logged_state = state;
            state_log_pending = false;
            last_transition_log_ms = now_ms;
            transitions_at_last_log = transitions;
        }

        if (now_ms - last_status_log_ms >=
            static_cast<uint64_t>(config.status_log_interval.count())) {
            const uint64_t transitions = state_transition_count.load();
            const uint64_t errors = error_count.load();
            const bool quiet_window =
                (state == common::VisualTargetState::kSearching ||
                 state == common::VisualTargetState::kLost) &&
                window_detected_count == 0 &&
                transitions == transitions_at_last_summary &&
                errors == errors_at_last_summary;
            if (!first_summary_done || !quiet_window) {
                const uint64_t observations = observation_count.load();
                const uint64_t detected = detected_observation_count.load();
                const double cumulative_rate =
                    observations == 0
                        ? 0.0
                        : 100.0 * static_cast<double>(detected) /
                              static_cast<double>(observations);
                const double window_rate =
                    window_observation_count == 0
                        ? 0.0
                        : 100.0 * static_cast<double>(window_detected_count) /
                              static_cast<double>(window_observation_count);
                const double speed_mean =
                    window_speed_samples == 0
                        ? 0.0
                        : window_speed_sum /
                              static_cast<double>(window_speed_samples);
                SPDLOG_INFO(
                    "视觉稳定性摘要: state={} valid={} track_id={} pred={} 连续检测={} 连续丢失={} 置信度={:.2f} 中心=({:.0f},{:.0f}) 框={:.0f}x{:.0f}px 画面速度=均{:.1f}/峰{:.1f}(n={}) {} 近期检测率={:.1f}%({}/{}) 累计检测率={:.1f}% 累计观测={} 累计转换={}",
                    StateName(state),
                    state == common::VisualTargetState::kLocked, track_id,
                    is_predicted, consecutive_detected, consecutive_missed,
                    smoothed_confidence, smoothed_cx, smoothed_cy, last_bbox_w,
                    last_bbox_h, speed_mean, window_speed_max,
                    window_speed_samples,
                    last_seen_ms == 0
                        ? "从未检测"
                        : "上次检测=" + std::to_string(now_ms - last_seen_ms) +
                              "ms前",
                    window_rate, window_detected_count,
                    window_observation_count, cumulative_rate, observations,
                    transitions);
                first_summary_done = true;
            }
            transitions_at_last_summary = transitions;
            errors_at_last_summary = errors;
            last_status_log_ms = now_ms;
            window_observation_count = 0;
            window_detected_count = 0;
            window_speed_sum = 0.0;
            window_speed_max = 0.0;
            window_speed_samples = 0;
        }
    }

    void PublishStatus(uint64_t now_ms) {
        common::VisualTargetStatus status = BuildStatus(now_ms);
        ++status_sequence;
        {
            std::lock_guard<std::mutex> lock(last_status_mutex);
            last_status = status;
        }
        (void)status_output.Publish(
            std::make_shared<const common::VisualTargetStatus>(
                std::move(status)));
    }

    void Run() {
        const auto wait_span = std::min(
            config.publish_interval, std::chrono::milliseconds(20));
        uint64_t next_publish_ms = SteadyNowMs();
        while (running.load()) {
            const auto message = input_sub.WaitTakeFor(wait_span);
            bool received_observation = false;
            if (message) {
                HandleObservation(**message);
                received_observation = true;
            }
            const uint64_t now_ms = SteadyNowMs();
            CheckObservationTimeout(now_ms);
            MaybeLog(now_ms);
            if (received_observation || now_ms >= next_publish_ms) {
                PublishStatus(now_ms);
                next_publish_ms = SaturatingAddMs(
                    now_ms,
                    static_cast<uint64_t>(config.publish_interval.count()));
            }
        }
    }

    void Stop() {
        if (!running.exchange(false)) {
            return;
        }
        input_sub.Reset();
        if (thread.joinable()) {
            thread.join();
        }
    }
};

VisualTargetMonitor::VisualTargetMonitor(VisualTargetMonitorConfig config) {
    config.Validate();
    impl_ = std::make_unique<Impl>(std::move(config));
    SPDLOG_INFO(
        "视觉稳定性判定创建(OC-SORT): det_thresh={:.2f} low_det_thresh={:.2f} "
        "use_byte={} min_hits={} max_age={} max_lost_frames={} selection={}",
        impl_->config.ocsort.det_thresh, impl_->config.ocsort.low_det_thresh,
        impl_->config.ocsort.use_byte, impl_->config.ocsort.min_hits,
        impl_->config.ocsort.max_age, impl_->config.lock.max_lost_frames,
        LockSelectionToString(impl_->config.lock.selection));
}

VisualTargetMonitor::~VisualTargetMonitor() {
    impl_->Stop();
    SPDLOG_INFO("视觉稳定性判定销毁");
}

bool VisualTargetMonitor::Start() {
    if (impl_->running.load()) {
        return true;
    }
    if (impl_->input_topic == nullptr) {
        ++impl_->error_count;
        SPDLOG_ERROR("视觉稳定性判定启动失败: 观测输入未绑定");
        return false;
    }
    if (!impl_->input_sub.IsOpen()) {
        impl_->input_sub = impl_->input_topic->Subscribe(
            impl_->config.input_queue_capacity);
    }
    impl_->ResetState();
    impl_->csv_logger = spdlog::get(common::kVisualTelemetryCsvLoggerName);
    {
        std::lock_guard<std::mutex> lock(impl_->last_status_mutex);
        impl_->last_status = common::VisualTargetStatus{};
    }
    impl_->running = true;
    impl_->thread = std::thread(&Impl::Run, impl_.get());
    SPDLOG_INFO("视觉稳定性判定启动(OC-SORT)");
    return true;
}

void VisualTargetMonitor::Stop() {
    const bool was_running = impl_->running.load();
    impl_->Stop();
    if (was_running) {
        SPDLOG_INFO("视觉稳定性判定停止");
    }
}

bool VisualTargetMonitor::IsRunning() const {
    return impl_->running.load();
}

void VisualTargetMonitor::SetInput(
    common::Topic<common::VisualTargetObservation>& input) {
    impl_->input_topic = &input;
    impl_->input_sub = input.Subscribe(impl_->config.input_queue_capacity);
}

common::Topic<common::VisualTargetStatus>& VisualTargetMonitor::StatusOutput() {
    return impl_->status_output;
}

common::VisualTargetStatus VisualTargetMonitor::LastStatus() const {
    std::lock_guard<std::mutex> lock(impl_->last_status_mutex);
    return impl_->last_status;
}

uint64_t VisualTargetMonitor::ObservationCount() const {
    return impl_->observation_count.load();
}

uint64_t VisualTargetMonitor::StateTransitionCount() const {
    return impl_->state_transition_count.load();
}

uint64_t VisualTargetMonitor::ErrorCount() const {
    return impl_->error_count.load();
}

}  // namespace drone::perception
