// =============================================================================
// visual_target_monitor.cpp —— 单目标视觉稳定性判定实现
//
// 状态机（每收到一条观测推进一次，另按周期检查观测超时）：
//
//   收到 detected=true 观测：
//     consecutive_detected++ , consecutive_missed=0
//     consecutive_detected >= acquire_lock_frames  → LOCKED
//     否则                                  → ACQUIRING
//
//   收到 detected=false 观测：
//     consecutive_detected=0 , consecutive_missed++
//     consecutive_missed >= lost_frames     → LOST
//     否则若当前不是 LOCKED                  → SEARCHING
//     否则（LOCKED 且未超丢失门限）           → 保持 LOCKED（容忍短暂漏检）
//
//   超过 observation_timeout 未收到任何观测：
//     → LOST（数据中断，区别于“本帧无目标”）
//
// 该状态机只描述“视觉是否稳定看到目标”，不代表目标已被击落或离开。
// =============================================================================

#include "perception/visual_target_monitor.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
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

/// 状态名，用于日志与排查时对应文档中的状态机。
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
    if (acquire_lock_frames <= 0) {
        throw std::invalid_argument("视觉稳定性判定锁定帧数必须为正数");
    }
    if (lost_frames <= 0) {
        throw std::invalid_argument("视觉稳定性判定丢失帧数必须为正数");
    }
    if (!(smoothing_alpha > 0.0) || smoothing_alpha > 1.0) {
        throw std::invalid_argument("视觉稳定性判定平滑系数必须在(0,1]");
    }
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
          tracker(MakeTrackerConfig(config)) {}

    static TargetTracker::Config MakeTrackerConfig(
        const VisualTargetMonitorConfig& cfg) {
        TargetTracker::Config tc = cfg.tracker;
        tc.max_lost_frames = std::max(tc.max_lost_frames, cfg.lost_frames);
        return tc;
    }

    VisualTargetMonitorConfig config;
    TargetTracker tracker;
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
            "{},{},{},,,,,,,,,{},{:.1f},{:.1f},{:.1f},,,,,,,,",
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
    bool smoothing_initialized = false;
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
    uint64_t last_seen_ms = 0;             // 最近一次 detected=true 的时刻
    uint64_t last_observation_ms = 0;      // 最近一次任意观测到达时刻
    uint64_t frame_sequence = 0;
    uint64_t observation_frame_sequence = 0;  // 最近一次任意观测的帧序号（含 Coast）
    double inference_frame_stride = 1.0;      // 推理跨越的解码帧步长 EMA（[1, 10]）
    uint32_t frame_width = 0;
    uint32_t frame_height = 0;
    // 最近一次有效检测的框尺寸：判断“目标是否太小”的直接依据。
    double last_bbox_w = 0.0;
    double last_bbox_h = 0.0;
    // 目标在画面中的移动速度（像素/帧，相邻检测帧之间的中心位移）。
    // 运动模糊是漏检的主要外部原因，这个值把“晃得厉不厉害”量化。
    // 注意局限：只在相邻两帧都检出时才能计算，运动最剧烈、最模糊的那几帧往往
    // 本身就漏检，因此该值系统性偏低；同时输出窗口均值、峰值和样本数，
    // 样本数过少说明当前窗口几乎没有可用的速度样本。
    bool has_last_raw_center = false;
    double last_raw_cx = 0.0;
    double last_raw_cy = 0.0;
    double window_speed_sum = 0.0;
    double window_speed_max = 0.0;
    uint64_t window_speed_samples = 0;

    // 状态变化与摘要日志：状态可能因检测间歇而高频翻转，因此按时间节流；
    // 被压制的变化保持 pending，等到间隔满足后仍会被记录，避免丢掉最终状态。
    common::VisualTargetState last_logged_state =
        common::VisualTargetState::kSearching;
    bool state_log_pending = false;
    uint64_t last_transition_log_ms = 0;
    uint64_t last_status_log_ms = 0;
    uint64_t transitions_at_last_log = 0;
    // 近期窗口计数：每次摘要后清零，用于反映“当前”检测质量。
    // 累计检测率会被启动初期无目标时段拉低，不适合判断当前是否可靠。
    uint64_t window_observation_count = 0;
    uint64_t window_detected_count = 0;
    // 摘要静默抑制（故障排查手册 §19）：窗口内无有效检测、状态停在
    // SEARCHING/LOST、无状态转换、无新增错误 ⇒ 摘要跳过不打印；启动后首个
    // 窗口仍打印一次（确认组件活着）。
    uint64_t transitions_at_last_summary = 0;
    uint64_t errors_at_last_summary = 0;
    bool first_summary_done = false;

    mutable std::mutex last_status_mutex;
    common::VisualTargetStatus last_status;

    /// 统一入口的状态赋值，负责变化检测与日志 pending 标记。
    void SetState(common::VisualTargetState next) {
        if (next == state) {
            return;
        }
        state = next;
        // 2026-12-03 P1-01 / 2026-12-04 TargetTracker：掉出锁定或退回搜索时复位追踪器，
        // 防止下次捕获新目标首帧混入旧目标轨道与像素坐标残影。
        if (next == common::VisualTargetState::kLost ||
            next == common::VisualTargetState::kSearching) {
            smoothing_initialized = false;
            tracker.Reset();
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
        smoothing_initialized = false;
        smoothed_cx = 0.0;
        smoothed_cy = 0.0;
        smoothed_confidence = 0.0;
        tracker.Reset();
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
        last_seen_ms = 0;
        last_observation_ms = 0;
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

    void HandleObservation(const common::VisualTargetObservation& observation) {
        const uint64_t now_ms = SteadyNowMs();
        ++observation_count;
        last_observation_ms = now_ms;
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

        // 多候选诊断计数：多目标由内部 TargetTracker 做 ID 关联与主目标锁定，
        // 保留计数用于现场观测多目标出现频率。
        if (observation.candidate_count > 1) {
            const uint64_t count = ++error_count;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "视觉稳定性判定收到多目标候选，由追踪器维持主目标锁定: candidates={} count={}",
                    observation.candidate_count, count);
            }
        }

        // 构造本帧全量检测列表送入 TargetTracker：
        // - 优先使用帧级观测携带的全部检测框 observation.detections；
        // - 若上游（如既有单测）仅填了单目标字段，则兼容合成为单框；
        // - 空帧传入空列表，由 TargetTracker 推进 Coast 预测。
        std::vector<Detection> dets;
        if (!observation.detections.empty()) {
            dets.reserve(observation.detections.size());
            for (const auto& b : observation.detections) {
                dets.push_back(Detection{b.x1, b.y1, b.x2, b.y2, b.confidence,
                                         static_cast<int>(b.class_id)});
            }
        } else if (observation.detected) {
            double x1 = observation.bbox_x;
            double y1 = observation.bbox_y;
            double x2 = observation.bbox_x + observation.bbox_w;
            double y2 = observation.bbox_y + observation.bbox_h;
            if (!(observation.bbox_w > 0.f && observation.bbox_h > 0.f)) {
                x1 = observation.center_pixel_x - 10.0;
                y1 = observation.center_pixel_y - 10.0;
                x2 = observation.center_pixel_x + 10.0;
                y2 = observation.center_pixel_y + 10.0;
            }
            dets.push_back(Detection{x1, y1, x2, y2, observation.confidence,
                                     static_cast<int>(observation.class_id)});
        }

        std::optional<FrameShape> shape;
        if (observation.frame_width > 0 && observation.frame_height > 0) {
            shape = FrameShape{static_cast<int>(observation.frame_height),
                               static_cast<int>(observation.frame_width)};
        }
        const TrackResult tr = tracker.Update(dets, shape);

        ++window_observation_count;
        // 仅当主目标本帧有真实检测匹配（!is_predicted）才计入有效检出并推进 frame_sequence。
        const bool primary_measured = tr.tracked && !tr.is_predicted;
        if (primary_measured) {
            frame_sequence = observation.frame_sequence;
            ++detected_observation_count;
            ++window_detected_count;
            consecutive_detected += 1;
            consecutive_missed = 0;
            smoothed_cx = tr.center.first;
            smoothed_cy = tr.center.second;
            smoothed_confidence = tr.confidence;
            smoothing_initialized = true;
            is_predicted = false;
            track_id = tr.primary_id.value_or(-1);
            class_id = static_cast<uint32_t>(std::max(0, tr.class_id));
            if (tr.raw.has_value()) {
                raw_match_valid = true;
                raw_bbox_x = static_cast<float>(tr.raw->x1);
                raw_bbox_y = static_cast<float>(tr.raw->y1);
                raw_bbox_w = static_cast<float>(tr.raw->x2 - tr.raw->x1);
                raw_bbox_h = static_cast<float>(tr.raw->y2 - tr.raw->y1);
            } else {
                raw_match_valid = false;
                raw_bbox_x = 0.f;
                raw_bbox_y = 0.f;
                raw_bbox_w = 0.f;
                raw_bbox_h = 0.f;
            }
            velocity_x = tr.velocity.first;
            velocity_y = tr.velocity.second;
            if (tr.box.has_value()) {
                last_bbox_w = tr.box->x2 - tr.box->x1;
                last_bbox_h = tr.box->y2 - tr.box->y1;
            } else {
                last_bbox_w = observation.bbox_w;
                last_bbox_h = observation.bbox_h;
            }
            const double raw_cx = tr.raw.has_value()
                                      ? (tr.raw->x1 + tr.raw->x2) * 0.5
                                      : tr.center.first;
            const double raw_cy = tr.raw.has_value()
                                      ? (tr.raw->y1 + tr.raw->y2) * 0.5
                                      : tr.center.second;
            // 只在相邻检测帧之间计算位移；丢失后重新出现不纳入，避免跳变污染。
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
            last_seen_ms = now_ms;
            // 已锁定后只要再次看到目标就维持锁定，不因中间单帧漏检把
            // consecutive_detected 清零后重新计门限，否则“锁定”会在偶发漏检时频繁抖动。
            // 掉出锁定只能靠连续丢失达到 lost_frames。
            if (state == common::VisualTargetState::kLocked) {
                WriteCsvRow(now_ms, observation);
                return;
            }
            SetState(consecutive_detected >= config.acquire_lock_frames
                         ? common::VisualTargetState::kLocked
                         : common::VisualTargetState::kAcquiring);
            WriteCsvRow(now_ms, observation);
            return;
        }

        // 本帧推理完成但主目标未实测匹配（空帧或主目标被遮挡进入 Coast）：
        has_last_raw_center = false;  // 跨丢失不做位移计算
        consecutive_detected = 0;
        consecutive_missed += 1;
        // 预测期间没有本帧实测原始框；不得把平滑/外推框当原始框交给测距绑定。
        raw_match_valid = false;
        raw_bbox_x = 0.f;
        raw_bbox_y = 0.f;
        raw_bbox_w = 0.f;
        raw_bbox_h = 0.f;
        if (tr.tracked && tr.is_predicted &&
            state == common::VisualTargetState::kLocked) {
            // 锁定宽限期内采用卡尔曼 Coast 外推位置与速度，不推进 frame_sequence/last_seen_ms。
            smoothed_cx = tr.center.first;
            smoothed_cy = tr.center.second;
            smoothed_confidence = tr.confidence;
            is_predicted = true;
            track_id = tr.primary_id.value_or(-1);
            class_id = static_cast<uint32_t>(std::max(0, tr.class_id));
            velocity_x = tr.velocity.first;
            velocity_y = tr.velocity.second;
        }
        if (consecutive_missed >= config.lost_frames) {
            SetState(common::VisualTargetState::kLost);
        } else if (state != common::VisualTargetState::kLocked) {
            // 未锁定时的漏检直接退回搜索；已锁定则容忍到丢失门限。
            SetState(common::VisualTargetState::kSearching);
        }
        WriteCsvRow(now_ms, observation);
    }

    /// 观测超时检查：YOLO线程停止或卡死时，本消息流会整体中断。
    void CheckObservationTimeout(uint64_t now_ms) {
        if (last_observation_ms == 0) {
            return;  // 尚未收到任何观测，保持初始 SEARCHING
        }
        if (now_ms - last_observation_ms <
            static_cast<uint64_t>(config.observation_timeout.count())) {
            return;
        }
        if (state != common::VisualTargetState::kLost) {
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
        // 2026-12-03 P1-01：不用定时发布时刻 now_ms 伪造新鲜度，否则会架空下游
        // visual_stale_ms=200ms 判据：
        // - LOCKED 态填最近一次真实检出时刻 last_seen_ms（防漏检宽限期冻结坐标假新鲜）；
        // - 其他态填最近一次观测到达时刻 last_observation_ms（断流时停止推进）。
        const uint64_t freshness_ms =
            (state == common::VisualTargetState::kLocked && last_seen_ms > 0)
                ? last_seen_ms
                : last_observation_ms;
        status.header.source_time_ms = freshness_ms;
        status.header.receive_time_ms = freshness_ms;
        status.header.source_id = 0;
        status.header.health = 1;
        status.header.frame_id = 0;  // 像素坐标，不属于WGS84/NED等空间坐标系
        status.state = state;
        status.frame_sequence = frame_sequence;
        status.last_seen_ms = last_seen_ms;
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
        status.inference_frame_stride = static_cast<float>(inference_frame_stride);
        return status;
    }

    /// 状态变化日志与周期摘要。两者都是低频日志，不进入逐帧热路径。
    void MaybeLog(uint64_t now_ms) {
        if (state_log_pending &&
            now_ms - last_transition_log_ms >=
                static_cast<uint64_t>(config.transition_log_interval.count())) {
            const uint64_t transitions = state_transition_count.load();
            // 2026-12-04 日志降噪：目标置信度贴近阈值边缘时，未锁定态会在 1 秒内反复
            // ACQUIRING↔SEARCHING/LOST 后回到同一非锁定态（SEARCHING->SEARCHING /
            // LOST->LOST），高频细节已落入视觉遥测 CSV，主日志跳过同名非锁定抖动。
            const bool redundant_unlocked_chatter =
                (last_logged_state == state) &&
                (state == common::VisualTargetState::kSearching ||
                 state == common::VisualTargetState::kLost);
            if (!redundant_unlocked_chatter) {
                SPDLOG_INFO(
                    "视觉稳定性状态变化: {} -> {} 连续检测={} 连续丢失={} 置信度={:.2f} 新增转换={} 累计转换={} 累计观测={}",
                    StateName(last_logged_state), StateName(state),
                    consecutive_detected, consecutive_missed, smoothed_confidence,
                    transitions - transitions_at_last_log, transitions,
                    observation_count.load());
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
            // 静默窗口判定（故障排查手册 §19）：窗口内无有效检测、状态停在
            // SEARCHING/LOST、无状态转换、无新增错误 ⇒ 摘要内容只是重复
            // “仍然没有目标”，跳过不打印（状态转换另有独立的状态变化日志）。
            // LOCKED 期间即使本窗口无检测也照常打印：连续丢失增长是掉锁前兆，
            // 必须可观测；窗口内出现有效检测一律打印。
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
                // 近期检测率是判断当前目标是否可跟踪的主指标；
                // 累计检测率含启动初期无目标时段，只能作为整体参考。
                SPDLOG_INFO(
                    "视觉稳定性摘要: state={} valid={} 连续检测={} 连续丢失={} 置信度={:.2f} 中心=({:.0f},{:.0f}) 框={:.0f}x{:.0f}px 画面速度=均{:.1f}/峰{:.1f}(n={}) {} 近期检测率={:.1f}%({}/{}) 累计检测率={:.1f}% 累计观测={} 累计转换={}",
                    StateName(state),
                    state == common::VisualTargetState::kLocked,
                    consecutive_detected, consecutive_missed,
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
            // 窗口基准无条件推进：跳过打印的窗口也要清零窗口计数，
            // 保持“近期检测率”的窗口语义。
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
            std::make_shared<const common::VisualTargetStatus>(std::move(status)));
    }

    void Run() {
        // 周期取值同时作为订阅等待上限：既保证发布节奏，也保证停止标志能被及时检查。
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
            // 收到新观测时立即发布状态（消除 100ms 发布延迟对控制律新鲜度与 30fps
            // 图传稳框造成的跳步/误超龄）；无观测时保留 publish_interval 周期心跳。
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
    SPDLOG_INFO("视觉稳定性判定创建: shadow=true control_output=false acquire_lock_frames={} lost_frames={}",
                impl_->config.acquire_lock_frames, impl_->config.lost_frames);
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
    SPDLOG_INFO("视觉稳定性判定启动: shadow=true");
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
