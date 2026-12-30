// =============================================================================
// primary_target_range_binder.cpp —— 主目标视觉轨迹与双目测距同帧同框绑定实现
// =============================================================================

#include "perception/primary_target_range_binder.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>

#include "common/logger.h"

namespace drone::perception {
namespace {

std::int64_t SteadyNowMs() {
    return static_cast<std::int64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

const char* VisualStateName(common::VisualTargetState state) {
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

bool IsUsableRange(const common::StereoTargetDistance& sample) {
    return sample.valid && std::isfinite(sample.forward_distance_m) &&
           sample.forward_distance_m > 0.0f;
}

struct VisualKey {
    common::VisualTargetState state = common::VisualTargetState::kSearching;
    int32_t track_id = -1;
    uint64_t frame_sequence = 0;
    uint64_t observation_frame_sequence = 0;
    bool is_predicted = false;
    bool raw_match_valid = false;

    bool operator==(const VisualKey& other) const {
        return state == other.state && track_id == other.track_id &&
               frame_sequence == other.frame_sequence &&
               observation_frame_sequence == other.observation_frame_sequence &&
               is_predicted == other.is_predicted &&
               raw_match_valid == other.raw_match_valid;
    }
    bool operator!=(const VisualKey& other) const { return !(*this == other); }
};

VisualKey MakeVisualKey(const common::VisualTargetStatus& status) {
    VisualKey key;
    key.state = status.state;
    key.track_id = status.track_id;
    key.frame_sequence = status.frame_sequence;
    key.observation_frame_sequence = status.observation_frame_sequence;
    key.is_predicted = status.is_predicted;
    key.raw_match_valid = status.raw_match_valid;
    return key;
}

double BoxMatchScore(const common::VisualTargetStatus& visual,
                     const common::StereoTargetDistance& range) {
    if (!visual.raw_match_valid || !std::isfinite(range.bbox_x) ||
        !std::isfinite(range.bbox_y) || !std::isfinite(range.bbox_w) ||
        !std::isfinite(range.bbox_h)) {
        return std::numeric_limits<double>::infinity();
    }
    const double primary_cx = visual.raw_bbox_x + visual.raw_bbox_w * 0.5;
    const double primary_cy = visual.raw_bbox_y + visual.raw_bbox_h * 0.5;
    const double range_cx = range.bbox_x + range.bbox_w * 0.5;
    const double range_cy = range.bbox_y + range.bbox_h * 0.5;
    const double center_error =
        std::hypot(primary_cx - range_cx, primary_cy - range_cy);
    const double width_error = std::fabs(visual.raw_bbox_w - range.bbox_w);
    const double height_error = std::fabs(visual.raw_bbox_h - range.bbox_h);
    return center_error + width_error + height_error;
}

std::string JoinCsv(std::initializer_list<std::string> fields) {
    std::string line;
    bool first = true;
    for (const auto& field : fields) {
        if (!first) {
            line.push_back(',');
        }
        first = false;
        line += field;
    }
    return line;
}

const char* RangeReasonName(uint8_t reason) {
    switch (reason) {
        case 0: return "none";
        case 1: return "box_invalid";
        case 2: return "box_too_small";
        case 3: return "insufficient_points";
        case 4: return "invalid_disparity";
        case 5: return "size_distance_inconsistent";
        // 6 为旧版 StereoRangerCore 时序未确认原因（已随核心时序滤波移除，
        // 不再产生）；保留映射仅用于兼容历史日志/诊断数据。
        case 6: return "temporal_unconfirmed";
        default: return "unknown";
    }
}

}  // namespace

void PrimaryTargetRangeBinderConfig::Validate() const {
    if (control_period.count() <= 0) {
        throw std::invalid_argument(
            "primary_range_binder.control_period 必须为正");
    }
    if (distance_wait.count() < 0) {
        throw std::invalid_argument(
            "primary_range_binder.distance_wait 不得为负");
    }
    if (reuse_stale.count() <= 0) {
        throw std::invalid_argument(
            "primary_range_binder.reuse_stale 必须为正");
    }
    if (retention.count() < reuse_stale.count()) {
        throw std::invalid_argument(
            "primary_range_binder.retention 不得小于 reuse_stale");
    }
}

bool RangeMatchesPrimaryRawBox(const common::VisualTargetStatus& visual,
                               const common::StereoTargetDistance& range) {
    if (visual.state != common::VisualTargetState::kLocked ||
        visual.is_predicted || !visual.raw_match_valid ||
        visual.frame_sequence == 0 || range.frame_sequence == 0 ||
        visual.frame_sequence != range.frame_sequence ||
        visual.class_id != range.class_id ||
        !std::isfinite(visual.raw_bbox_x) ||
        !std::isfinite(visual.raw_bbox_y) ||
        !std::isfinite(visual.raw_bbox_w) ||
        !std::isfinite(visual.raw_bbox_h) || visual.raw_bbox_w <= 0.f ||
        visual.raw_bbox_h <= 0.f) {
        return false;
    }
    if (!std::isfinite(range.bbox_x) || !std::isfinite(range.bbox_y) ||
        !std::isfinite(range.bbox_w) || !std::isfinite(range.bbox_h) ||
        range.bbox_w <= 0.f || range.bbox_h <= 0.f) {
        return false;
    }
    const double primary_cx = visual.raw_bbox_x + visual.raw_bbox_w * 0.5;
    const double primary_cy = visual.raw_bbox_y + visual.raw_bbox_h * 0.5;
    const double range_cx = range.bbox_x + range.bbox_w * 0.5;
    const double range_cy = range.bbox_y + range.bbox_h * 0.5;
    return std::hypot(primary_cx - range_cx, primary_cy - range_cy) <=
               kPrimaryRangeBoxTolerancePx &&
           std::fabs(visual.raw_bbox_w - range.bbox_w) <=
               kPrimaryRangeBoxTolerancePx &&
           std::fabs(visual.raw_bbox_h - range.bbox_h) <=
               kPrimaryRangeBoxTolerancePx;
}

struct PrimaryTargetRangeBinder::Impl {
    explicit Impl(PrimaryTargetRangeBinderConfig value) : config(value) {
        config.Validate();
    }

    PrimaryTargetRangeBinderConfig config;
    common::Topic<common::VisualTargetStatus>* visual_topic = nullptr;
    common::Topic<common::StereoTargetDistance>* distance_topic = nullptr;
    common::Topic<common::VisualTargetStatus>::Subscription visual_sub;
    common::Topic<common::StereoTargetDistance>::Subscription distance_sub;
    common::Topic<common::StereoTargetDistance> bound_output;

    std::atomic<bool> running{false};
    std::thread thread;
    std::atomic<std::uint64_t> raw_sample_count{0};
    std::atomic<std::uint64_t> bound_valid_count{0};
    std::atomic<std::uint64_t> bound_invalid_count{0};
    std::uint64_t publish_sequence = 0;
    std::shared_ptr<spdlog::logger> debug_csv;

    // ---- 以下状态仅绑定线程访问 ----
    std::deque<common::StereoTargetDistance> samples;
    struct PendingRequest {
        common::VisualTargetStatus visual;
        std::int64_t deadline_ms = 0;
    };
    // 逐帧等待队列：同一帧的测距可能晚于下一帧视觉状态到达；不能只保留最新
    // 状态，否则等待中的旧帧会被覆盖而永久失配。队列有界，避免静止异常时增长。
    std::deque<PendingRequest> pending;
    bool has_last_enqueued = false;
    VisualKey last_enqueued_key;
    std::optional<common::StereoTargetDistance> last_bound_valid;
    int32_t last_bound_track = -1;

    void ResetRuntimeState() {
        samples.clear();
        pending.clear();
        has_last_enqueued = false;
        last_enqueued_key = VisualKey{};
        last_bound_valid.reset();
        last_bound_track = -1;
    }

    void PruneSamples(std::int64_t now_ms) {
        while (!samples.empty()) {
            const auto& front = samples.front();
            const std::int64_t age =
                now_ms - static_cast<std::int64_t>(front.header.receive_time_ms);
            if (age <= config.retention.count() && samples.size() <= 256) {
                break;
            }
            samples.pop_front();
        }
    }

    void LogRawRange(const common::StereoTargetDistance& sample,
                     std::int64_t now_ms) {
        if (!debug_csv) {
            return;
        }
        const std::string dist_text =
            std::isfinite(sample.forward_distance_m)
                ? fmt::format("{:.3f}",
                              static_cast<double>(sample.forward_distance_m))
                : "";
        const std::int64_t stamp =
            sample.header.receive_time_ms > 0
                ? static_cast<std::int64_t>(sample.header.receive_time_ms)
                : now_ms;
        const std::int64_t age_ms = std::max<std::int64_t>(0, now_ms - stamp);
        const bool raw_z_finite = std::isfinite(sample.raw_z_m);
        const std::string raw_z_text =
            raw_z_finite ? fmt::format("{:.3f}", static_cast<double>(sample.raw_z_m))
                         : "";
        const std::string disp_text =
            std::isfinite(sample.disparity_px)
                ? fmt::format("{:.2f}",
                              static_cast<double>(sample.disparity_px))
                : "";
        const std::string iqr_text =
            std::isfinite(sample.disparity_iqr_px)
                ? fmt::format("{:.2f}",
                              static_cast<double>(sample.disparity_iqr_px))
                : "";
        const std::string geom_ok =
            sample.stereo_reject_reason == 5
                ? "0"
                : (raw_z_finite ? "1" : "");
        debug_csv->info(
            "{}",
            JoinCsv(
                {fmt::format("{}", stamp), "raw_range",
                 fmt::format("{}", sample.frame_sequence), "",
                 "",
                 fmt::format("{}", sample.track_id), "0",
                 fmt::format("{:.3f}", static_cast<double>(sample.confidence)),
                 fmt::format("{:.2f}", static_cast<double>(sample.bbox_x)),
                 fmt::format("{:.2f}", static_cast<double>(sample.bbox_y)),
                 fmt::format("{:.2f}", static_cast<double>(sample.bbox_w)),
                 fmt::format("{:.2f}", static_cast<double>(sample.bbox_h)), "",
                 fmt::format("{}", sample.frame_sequence),
                 sample.valid ? "1" : "0", dist_text,
                 fmt::format("{}", age_ms), "raw_stereo",
                 RangeReasonName(sample.stereo_reject_reason), raw_z_text,
                 disp_text, iqr_text,
                 fmt::format("{}", sample.cluster_points),
                 fmt::format("{}", sample.roi_width_px),
                 fmt::format("{}", sample.roi_height_px),
                 fmt::format("{}", sample.keypoints_in_roi),
                 fmt::format("{}", sample.valid_points_in_roi), geom_ok}));
    }

    void LogPrimaryStatus(const common::VisualTargetStatus& visual,
                          std::int64_t now_ms) {
        if (!debug_csv) {
            return;
        }
        const std::int64_t stamp =
            visual.header.receive_time_ms > 0
                ? static_cast<std::int64_t>(visual.header.receive_time_ms)
                : now_ms;
        const bool raw = visual.raw_match_valid;
        const double bx = raw ? visual.raw_bbox_x
                              : visual.center_pixel_x - visual.bbox_w * 0.5;
        const double by = raw ? visual.raw_bbox_y
                              : visual.center_pixel_y - visual.bbox_h * 0.5;
        const double bw = raw ? visual.raw_bbox_w : visual.bbox_w;
        const double bh = raw ? visual.raw_bbox_h : visual.bbox_h;
        const char* match =
            raw ? "primary_raw"
                : (visual.is_predicted
                       ? "predicted_smooth"
                       : (visual.state == common::VisualTargetState::kLocked
                              ? "measured_no_raw"
                              : "no_primary"));
        debug_csv->info(
            "{}",
            JoinCsv({fmt::format("{}", stamp), "primary_status",
                     fmt::format("{}", visual.frame_sequence),
                     fmt::format("{}", visual.observation_frame_sequence),
                     VisualStateName(visual.state),
                     fmt::format("{}", visual.track_id),
                     visual.is_predicted ? "1" : "0",
                     fmt::format("{:.3f}",
                                 static_cast<double>(visual.confidence)),
                     fmt::format("{:.2f}", bx), fmt::format("{:.2f}", by),
                     fmt::format("{:.2f}", bw),
                     fmt::format("{:.2f}", bh),
                     raw ? "1" : "0", "", "", "", "", match,
                     "", "", "", "", "", "", "", "", "", ""}));
    }

    void LogBound(const common::StereoTargetDistance& out,
                  const common::VisualTargetStatus& visual,
                  const std::optional<common::StereoTargetDistance>& source,
                  std::int64_t now_ms, const char* match) {
        if (!debug_csv) {
            return;
        }
        const double age =
            source.has_value()
                ? static_cast<double>(
                      now_ms -
                      static_cast<std::int64_t>(
                          source->header.receive_time_ms))
                : 0.0;
        const std::string dist_text =
            (out.valid && std::isfinite(out.forward_distance_m))
                ? fmt::format("{:.3f}",
                              static_cast<double>(out.forward_distance_m))
                : "";
        const uint64_t dist_frame =
            source.has_value() ? source->frame_sequence : 0;
        debug_csv->info(
            "{}",
            JoinCsv({fmt::format("{}", now_ms), "bound_select",
                     fmt::format("{}", visual.frame_sequence),
                     fmt::format("{}", visual.observation_frame_sequence),
                     VisualStateName(visual.state),
                     fmt::format("{}", visual.track_id),
                     visual.is_predicted ? "1" : "0",
                     fmt::format("{:.3f}",
                                 static_cast<double>(visual.confidence)),
                     fmt::format("{:.2f}", static_cast<double>(out.bbox_x)),
                     fmt::format("{:.2f}", static_cast<double>(out.bbox_y)),
                     fmt::format("{:.2f}", static_cast<double>(out.bbox_w)),
                     fmt::format("{:.2f}", static_cast<double>(out.bbox_h)),
                     visual.raw_match_valid ? "1" : "0",
                     fmt::format("{}", dist_frame),
                     out.valid ? "1" : "0", dist_text,
                     fmt::format("{:.0f}", age), match,
                     "", "", "", "", "", "", "", "", "", ""}));
    }

    void DrainVisual(std::int64_t now_ms) {
        while (auto msg = visual_sub.TryTake()) {
            const common::VisualTargetStatus& status = **msg;
            LogPrimaryStatus(status, now_ms);
            const VisualKey key = MakeVisualKey(status);
            if (has_last_enqueued && key == last_enqueued_key) {
                continue;
            }
            last_enqueued_key = key;
            has_last_enqueued = true;
            PendingRequest request;
            request.visual = status;
            request.deadline_ms = now_ms + config.distance_wait.count();
            pending.push_back(std::move(request));
            // 状态 30Hz、等待 100ms 时最多约 4 帧在途；上限 32 留足调度余量。
            while (pending.size() > 32) {
                pending.pop_front();
            }
        }
    }

    void DrainDistance(std::int64_t now_ms) {
        while (auto msg = distance_sub.TryTake()) {
            common::StereoTargetDistance sample = **msg;
            if (sample.header.receive_time_ms == 0) {
                sample.header.receive_time_ms =
                    static_cast<std::uint64_t>(now_ms);
            }
            ++raw_sample_count;
            LogRawRange(sample, now_ms);
            samples.push_back(sample);
        }
        PruneSamples(now_ms);
    }

    const common::StereoTargetDistance* FindMatchingRange(
        const common::VisualTargetStatus& visual) const {
        const common::StereoTargetDistance* best = nullptr;
        double best_score = std::numeric_limits<double>::infinity();
        for (const auto& sample : samples) {
            if (!RangeMatchesPrimaryRawBox(visual, sample)) {
                continue;
            }
            const double score = BoxMatchScore(visual, sample);
            if (score < best_score) {
                best_score = score;
                best = &sample;
            }
        }
        return best;
    }

    void PublishValid(const common::StereoTargetDistance& base,
                      const common::VisualTargetStatus& visual,
                      std::int64_t now_ms, const char* match,
                      bool is_predicted_reuse = false) {
        common::StereoTargetDistance out = base;
        out.header.sequence = ++publish_sequence;
        out.track_id = static_cast<std::uint32_t>(visual.track_id);
        out.valid = true;
        out.is_predicted_reuse = is_predicted_reuse;
        // receive_time_ms 保留原始测距样本的接收时刻：预测复用不得伪造新鲜度。
        // 先记账再发布：消费者收到消息后读取计数必须已经可见（避免测试/诊断
        // 在线程调度边界看到“消息已到、计数未增”的假失败）。
        ++bound_valid_count;
        (void)bound_output.Publish(
            std::make_shared<const common::StereoTargetDistance>(out));
        LogBound(out, visual, base, now_ms, match);
    }

    void PublishInvalid(const common::VisualTargetStatus& visual,
                        std::int64_t now_ms, const char* match) {
        common::StereoTargetDistance out;
        out.header.sequence = ++publish_sequence;
        out.header.source_time_ms = static_cast<std::uint64_t>(now_ms);
        out.header.receive_time_ms = static_cast<std::uint64_t>(now_ms);
        out.header.valid_for_ms = 0;
        out.header.source_id = 0;
        out.header.health = 1;
        out.frame_sequence =
            visual.frame_sequence > 0 ? visual.frame_sequence
                                      : visual.observation_frame_sequence;
        out.class_id = visual.class_id;
        out.track_id = visual.track_id >= 0
                           ? static_cast<std::uint32_t>(visual.track_id)
                           : 0u;
        out.confidence = visual.confidence;
        if (visual.raw_match_valid) {
            out.bbox_x = visual.raw_bbox_x;
            out.bbox_y = visual.raw_bbox_y;
            out.bbox_w = visual.raw_bbox_w;
            out.bbox_h = visual.raw_bbox_h;
            out.center_pixel_x_mid =
                visual.raw_bbox_x + visual.raw_bbox_w * 0.5f;
        }
        out.valid = false;
        // 先记账再发布，保证消费者收到无效占位后 BoundInvalidCount 已单调可见。
        ++bound_invalid_count;
        (void)bound_output.Publish(
            std::make_shared<const common::StereoTargetDistance>(out));
        LogBound(out, visual, std::nullopt, now_ms, match);
    }

    void Process(std::int64_t now_ms) {
        while (!pending.empty()) {
            const PendingRequest& request = pending.front();
            const auto& visual = request.visual;
            if (visual.state == common::VisualTargetState::kLocked &&
                !visual.is_predicted && visual.raw_match_valid) {
                const auto* match = FindMatchingRange(visual);
                if (match != nullptr) {
                    if (IsUsableRange(*match)) {
                        last_bound_valid = *match;
                        last_bound_track = visual.track_id;
                        PublishValid(*match, visual, now_ms, "matched_valid");
                    } else {
                        last_bound_valid.reset();
                        last_bound_track = -1;
                        PublishInvalid(visual, now_ms, "matched_invalid");
                    }
                    pending.pop_front();
                    continue;
                }
                if (now_ms >= request.deadline_ms) {
                    last_bound_valid.reset();
                    last_bound_track = -1;
                    PublishInvalid(visual, now_ms, "wait_timeout");
                    pending.pop_front();
                    continue;
                }
                break;  // 队首仍在等同帧测距；后续帧排队，不得覆盖它
            }
            if (visual.state == common::VisualTargetState::kLocked &&
                visual.is_predicted) {
                const bool can_reuse =
                    last_bound_valid.has_value() &&
                    IsUsableRange(*last_bound_valid) &&
                    last_bound_track == visual.track_id &&
                    last_bound_valid->frame_sequence == visual.frame_sequence &&
                    now_ms - static_cast<std::int64_t>(
                                  last_bound_valid->header.receive_time_ms) <=
                        config.reuse_stale.count();
                if (can_reuse) {
                    PublishValid(*last_bound_valid, visual, now_ms,
                                 "predicted_reuse", true);
                } else {
                    last_bound_valid.reset();
                    last_bound_track = -1;
                    PublishInvalid(visual, now_ms, "predicted_expired");
                }
                pending.pop_front();
                continue;
            }
            last_bound_valid.reset();
            last_bound_track = -1;
            PublishInvalid(visual, now_ms, "no_primary");
            pending.pop_front();
        }
    }

    void Run() {
        auto next_tick = std::chrono::steady_clock::now();
        while (running.load(std::memory_order_acquire)) {
            const std::int64_t now_ms = SteadyNowMs();
            DrainVisual(now_ms);
            DrainDistance(now_ms);
            Process(now_ms);
            next_tick += config.control_period;
            std::this_thread::sleep_until(next_tick);
        }
    }
};

PrimaryTargetRangeBinder::PrimaryTargetRangeBinder(
    PrimaryTargetRangeBinderConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

PrimaryTargetRangeBinder::~PrimaryTargetRangeBinder() { Stop(); }

void PrimaryTargetRangeBinder::SetVisualInput(
    common::Topic<common::VisualTargetStatus>& visual) {
    impl_->visual_topic = &visual;
    impl_->visual_sub = visual.Subscribe(64);
}

void PrimaryTargetRangeBinder::SetDistanceInput(
    common::Topic<common::StereoTargetDistance>& distance) {
    impl_->distance_topic = &distance;
    impl_->distance_sub = distance.Subscribe(128);
}

common::Topic<common::StereoTargetDistance>&
PrimaryTargetRangeBinder::BoundDistanceOutput() {
    return impl_->bound_output;
}

bool PrimaryTargetRangeBinder::Start() {
    if (impl_->thread.joinable()) {
        return true;
    }
    if (impl_->visual_topic == nullptr || impl_->distance_topic == nullptr) {
        return false;
    }
    if (!impl_->visual_sub.IsOpen() && impl_->visual_topic != nullptr) {
        impl_->visual_sub = impl_->visual_topic->Subscribe(64);
    }
    if (!impl_->distance_sub.IsOpen() && impl_->distance_topic != nullptr) {
        impl_->distance_sub = impl_->distance_topic->Subscribe(128);
    }
    impl_->debug_csv = spdlog::get(common::kVisualDebugCsvLoggerName);
    impl_->ResetRuntimeState();
    impl_->running.store(true, std::memory_order_release);
    impl_->thread = std::thread(&Impl::Run, impl_.get());
    return true;
}

void PrimaryTargetRangeBinder::Stop() {
    if (!impl_->thread.joinable()) {
        return;
    }
    impl_->running.store(false, std::memory_order_release);
    impl_->visual_sub.Reset();
    impl_->distance_sub.Reset();
    impl_->thread.join();
    impl_->ResetRuntimeState();
}

bool PrimaryTargetRangeBinder::IsRunning() const {
    return impl_->thread.joinable();
}

std::uint64_t PrimaryTargetRangeBinder::RawSampleCount() const {
    return impl_->raw_sample_count.load();
}

std::uint64_t PrimaryTargetRangeBinder::BoundValidCount() const {
    return impl_->bound_valid_count.load();
}

std::uint64_t PrimaryTargetRangeBinder::BoundInvalidCount() const {
    return impl_->bound_invalid_count.load();
}

}  // namespace drone::perception
