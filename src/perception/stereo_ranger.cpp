// =============================================================================
// stereo_ranger.cpp —— 双目测距组件实现（v2：稀疏 Census 路线）
//
// 帧/批次配对：
//   - 左右帧进环形缓冲（深度 frame_buffer_depth，持有 Topic 消息指针以占用
//     拆分器内存池槽位，队满挤掉最旧），按 |Δt|≤pair_window 时间邻接配对；
//   - 检测按 frame_sequence 成批：新序号首条到达或 settle 超时即闭合；
//   - 闭合批次按 FIFO 处理，等帧上限 kBatchGiveUpMs；帧缺失/被挤出时该批次
//     每个框仍发布一条 valid=false 消息（保证下游每目标有节拍）。
//
// 摘要（summary_log_interval 节流）：帧数/匹配帧/有效占比/丢帧/截断/耗时。
// 静默窗口（帧/发布/截断/帧未配四项均无增量）整段摘要跳过不打印；启动后首个
// 窗口仍打印一次以确认组件活着（故障排查手册 §19）。
// 事件日志节流：第 1 次与每满 100 次（丢帧 WARN、截断 WARN）。
//
// 线程模型：独立消费线程以 10ms 节拍阻塞等待左目检测驱动 Pump；Stop()
// 置停止标志 → Reset 三路订阅唤醒阻塞等待 → join → core.Reset()。
// 热路径零日志；INFO=生命周期，WARN=降级，ERROR=逻辑缺陷（未接线启动）。
// =============================================================================

#include "perception/stereo_ranger.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <deque>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

namespace drone::perception {
namespace {

std::int64_t SteadyNowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

/// 批次等待配对帧的放弃时限：超过即按无效发布，避免队首长期阻塞。
constexpr std::int64_t kBatchGiveUpMs = 200;

/// 主目标过滤模式：闭合批次等待同帧 VisualTargetStatus 的最长时间（ms）。
/// Monitor 状态按 publish_interval（20ms）发布，批次 settle 后通常已到达；
/// 额外等待只覆盖线程调度抖动，且必须明显小于绑定器 distance_wait(100ms)。
constexpr std::int64_t kPrimaryStatusWaitMs = 30;
/// 主目标原始框缓存保留时长（ms，与绑定器 retention=1000ms 对齐）。
constexpr std::int64_t kPrimaryStatusRetentionMs = 1000;
/// 与 PrimaryTargetRangeBinder::kPrimaryRangeBoxTolerancePx 一致的像素匹配容差。
constexpr double kPrimaryBoxTolerancePx = 2.0;

/// 事件日志节流：第 1 次与每满 100 次。
bool ShouldLogThrottled(std::uint64_t count) {
    return count == 1 || count % 100 == 0;
}

}  // namespace

struct StereoRanger::Impl {
    Impl(StereoRangerConfig value, StereoRectifyMatrices value_matrices)
        : config(std::move(value)),
          matrices(value_matrices),
          core(MakeCoreConfig(config), matrices) {}

    /// 相机预热帧数由组件层按接收到的相机帧数判定（2026-12-03 P0-9 修复）：
    /// 若交给 StereoRangerCore 按检测到目标的批次数计数，巡航期间 processed_frames 恒为 0，
    /// 飞行中首次发现目标的前 15 帧测距会全部被丢弃。core 内部置 0，保留独立核心单测语义。
    static StereoRangerConfig MakeCoreConfig(StereoRangerConfig cfg) {
        cfg.warmup_frames = 0;
        return cfg;
    }

    StereoRangerConfig config;
    StereoRectifyMatrices matrices;
    StereoRangerCore core;

    common::Topic<common::DetectionResult>* detection_topic = nullptr;
    common::Topic<common::VisualTargetStatus>* primary_status_topic = nullptr;
    common::Topic<video::FrameHandle>* left_topic = nullptr;
    common::Topic<video::FrameHandle>* right_topic = nullptr;
    common::Topic<common::DetectionResult>::Subscription detection_sub;
    common::Topic<common::VisualTargetStatus>::Subscription primary_status_sub;
    common::Topic<video::FrameHandle>::Subscription left_sub;
    common::Topic<video::FrameHandle>::Subscription right_sub;
    common::Topic<common::StereoTargetDistance> distance_output;

    /// 帧条目：持有 Topic 消息指针（shared_ptr<const FrameHandle>），
    /// 从而在缓冲期内占用拆分器内存池槽位；条目移除即归还槽位。
    using FrameMessage = common::Topic<video::FrameHandle>::MessagePtr;
    struct FrameEntry {
        FrameMessage message;
        std::uint64_t sequence = 0;
        std::int64_t timestamp_ms = 0;
        /// 源 SBS 帧进入机载进程的时刻（2026-12-03 P2-3）。左右目由**同一个源帧**
        /// 拆出来，共享该值，因此它是"同一源帧"的稳定身份。只用 `timestamp_ms`
        /// 做时间邻接配对时，丢帧或乱序会把左目与**另一源帧**的右目配上——Census
        /// 匹配照样能出数，但深度是错的，而且没有任何告警。
        std::int64_t ingress_ms = 0;
    };
    /// 检测批次：同一 frame_sequence 的全部左目检测。
    struct Batch {
        std::uint64_t sequence = 0;
        std::int64_t deadline_ms = 0;  ///< 超时闭合时刻（steady ms）
        /// 主目标过滤模式：等待同帧锁定主目标状态的截止时刻。
        std::int64_t primary_wait_deadline_ms = 0;
        /// 是否已完成主目标过滤（过滤后 boxes 至多 1 个；空表示不存在锁定主目标框）。
        bool primary_filtered = false;
        std::vector<common::DetectionResult> boxes;
    };
    /// 同帧锁定主目标的原始 YOLO 框（来自 VisualTargetStatus，像素坐标与检测框一致）。
    struct PrimaryBox {
        std::uint64_t frame_sequence = 0;
        std::uint32_t class_id = 0;
        /// OC-SORT 主目标轨道 ID（status.track_id<0 时归 0=未跟踪）；
        /// 主目标过滤后写入检测框，供核心按 track_id 隔离时序状态。
        std::uint32_t track_id = 0;
        float x = 0.f;
        float y = 0.f;
        float w = 0.f;
        float h = 0.f;
        std::int64_t seen_ms = 0;
    };

    std::atomic<bool> running{false};
    std::thread thread;

    std::atomic<std::uint64_t> batch_count{0};
    std::atomic<std::uint64_t> published_count{0};
    std::atomic<std::uint64_t> valid_published_count{0};
    std::atomic<std::uint64_t> frame_miss_count{0};
    std::atomic<std::uint64_t> primary_skipped_batches{0};
    std::atomic<std::uint64_t> error_count{0};

    // 以下状态为消费线程独占，无需加锁。
    std::deque<FrameEntry> left_frames;
    std::deque<FrameEntry> right_frames;
    std::uint64_t received_left_frames = 0;
    std::uint64_t warmup_skipped_batches = 0;
    std::optional<Batch> open_batch;
    std::deque<Batch> ready_batches;
    std::deque<PrimaryBox> primary_boxes;
    std::uint64_t publish_sequence = 0;
    double match_time_total_ms = 0.0;
    double match_time_max_ms = 0.0;
    std::uint64_t match_call_count = 0;
    std::int64_t last_summary_ms = 0;
    std::uint64_t clipped_log_count = 0;
    // 摘要静默抑制（故障排查手册 §19）：以上次摘要时刻的累计计数为基准，
    // 窗口内四项（帧/发布/截断/帧未配）均无增量 ⇒ 静默窗口，跳过打印。
    std::uint64_t summary_base_frames = 0;
    std::uint64_t summary_base_published = 0;
    std::uint64_t summary_base_clipped = 0;
    std::uint64_t summary_base_misses = 0;
    std::uint64_t summary_base_primary_skipped = 0;
    bool first_summary_pending = true;  ///< 启动后首个窗口必打印一次（确认组件活着）
    // 摘要窗口内的有效距离统计（板上卷尺验收判读依据）
    double distance_sum_m = 0.0;
    double distance_min_m = 0.0;
    double distance_max_m = 0.0;
    std::uint64_t distance_sample_count = 0;
        // 摘要窗口内的测距无效原因分类计数（便于区分框过小/特征不足/越界/视差非法/几何矛盾）
        std::uint64_t reject_box_too_small_window = 0;
        std::uint64_t reject_insufficient_points_window = 0;
        std::uint64_t reject_box_invalid_window = 0;
        std::uint64_t reject_invalid_disparity_window = 0;
        std::uint64_t reject_size_inconsistent_window = 0;
        std::uint64_t reject_temporal_unconfirmed_window = 0;
        std::uint64_t fallback_used_window = 0;
        std::uint64_t cluster_fallback_used_window = 0;

    // ---- 帧缓冲 -------------------------------------------------------------

    void PushFrame(std::deque<FrameEntry>& buffer, FrameMessage message) {
        const video::VideoFrameInfo& info = message->Info();
        FrameEntry entry;
        entry.sequence = info.sequence;
        entry.timestamp_ms = info.timestamp_ms;
        entry.ingress_ms = info.pipeline_ingress_time_ms;
        entry.message = std::move(message);
        buffer.push_back(std::move(entry));
        while (buffer.size() > config.frame_buffer_depth) {
            buffer.pop_front();  // 挤掉最旧：释放其内存池槽位
        }
    }

    void DrainFrames() {
        while (auto msg = left_sub.TryTake()) {
            ++received_left_frames;
            PushFrame(left_frames, std::move(*msg));
        }
        while (auto msg = right_sub.TryTake()) {
            PushFrame(right_frames, std::move(*msg));
        }
    }

    using FrameIt = std::deque<FrameEntry>::iterator;

    FrameIt FindLeftFrame(std::uint64_t sequence) {
        for (auto it = left_frames.begin(); it != left_frames.end(); ++it) {
            if (it->sequence == sequence) {
                return it;
            }
        }
        return left_frames.end();
    }

    /// 给左帧找配对右帧（2026-12-03 P2-3）。
    /// 顺序：① 共享 `pipeline_ingress_time_ms` 精确匹配（同一源 SBS 帧）；
    ///       ② 右缓冲里没有任何 ingress 元数据（旧链路/两侧都是 0）时退回
    ///          |Δt|≤pair_window 的时间邻接，保持向后兼容。
    /// 右缓冲里已有 ingress 元数据但没有同源帧时返回 end()，交给调用方判"不会再来"，
    /// 宁可报一帧无效也不拿错源帧去算深度。
    FrameIt FindRightFrame(const FrameEntry& left) {
        if (left.ingress_ms > 0) {
            for (auto it = right_frames.begin(); it != right_frames.end(); ++it) {
                if (it->ingress_ms == left.ingress_ms) {
                    return it;
                }
            }
            const bool any_ingress_known =
                std::any_of(right_frames.begin(), right_frames.end(),
                            [](const FrameEntry& entry) {
                                return entry.ingress_ms > 0;
                            });
            if (any_ingress_known) {
                return right_frames.end();
            }
        }
        return FindRightFrameByTimestamp(left.timestamp_ms);
    }

    /// 时间邻接配对（兼容路径）：右帧中找 |Δt|≤pair_window 的最近帧。
    FrameIt FindRightFrameByTimestamp(std::int64_t left_timestamp_ms) {
        const std::int64_t window = config.pair_window.count();
        auto best = right_frames.end();
        std::int64_t best_dt = window + 1;
        for (auto it = right_frames.begin(); it != right_frames.end(); ++it) {
            const std::int64_t dt = it->timestamp_ms - left_timestamp_ms;
            const std::int64_t abs_dt = dt < 0 ? -dt : dt;
            if (abs_dt <= window && abs_dt < best_dt) {
                best_dt = abs_dt;
                best = it;
            }
        }
        return best;
    }

    /// 右帧"不会再来"判定：精确匹配时只要右缓冲里已有**更晚**的同源帧，就说明
    /// 该源帧的右目已经错过；兼容路径仍按配对窗判断。
    bool RightFrameWillNeverCome(const FrameEntry& left) {
        if (left.ingress_ms > 0) {
            for (const auto& entry : right_frames) {
                if (entry.ingress_ms > left.ingress_ms) {
                    return true;
                }
            }
        }
        return !right_frames.empty() &&
               right_frames.back().timestamp_ms >
                   left.timestamp_ms + config.pair_window.count();
    }

    // ---- 检测批次 -----------------------------------------------------------

    /// 缓存同帧锁定主目标的未平滑原始框。预测帧/未锁定/无实测原始框的状态不进入缓存；
    /// 同一 frame_sequence 的周期重发只更新不重复占位。
    void UpdatePrimaryBox(const common::VisualTargetStatus& status) {
        if (status.state != common::VisualTargetState::kLocked ||
            status.is_predicted || !status.raw_match_valid ||
            status.frame_sequence == 0) {
            return;
        }
        if (!std::isfinite(status.raw_bbox_x) ||
            !std::isfinite(status.raw_bbox_y) ||
            !std::isfinite(status.raw_bbox_w) ||
            !std::isfinite(status.raw_bbox_h) ||
            status.raw_bbox_w <= 0.f || status.raw_bbox_h <= 0.f) {
            return;
        }
        const std::int64_t now = SteadyNowMs();
        for (PrimaryBox& box : primary_boxes) {
            if (box.frame_sequence == status.frame_sequence) {
                box.class_id = status.class_id;
                box.track_id = status.track_id >= 0
                                   ? static_cast<std::uint32_t>(status.track_id)
                                   : 0u;
                box.x = status.raw_bbox_x;
                box.y = status.raw_bbox_y;
                box.w = status.raw_bbox_w;
                box.h = status.raw_bbox_h;
                box.seen_ms = now;
                return;
            }
        }
        PrimaryBox box;
        box.frame_sequence = status.frame_sequence;
        box.class_id = status.class_id;
        box.track_id = status.track_id >= 0
                           ? static_cast<std::uint32_t>(status.track_id)
                           : 0u;
        box.x = status.raw_bbox_x;
        box.y = status.raw_bbox_y;
        box.w = status.raw_bbox_w;
        box.h = status.raw_bbox_h;
        box.seen_ms = now;
        primary_boxes.push_back(box);
        while (!primary_boxes.empty() &&
               (primary_boxes.size() > 16 ||
                now - primary_boxes.front().seen_ms >
                    kPrimaryStatusRetentionMs)) {
            primary_boxes.pop_front();
        }
    }

    void DrainPrimaryStatuses() {
        if (primary_status_topic == nullptr) {
            return;
        }
        while (auto msg = primary_status_sub.TryTake()) {
            if (msg.has_value()) {
                UpdatePrimaryBox(**msg);
            }
        }
    }

    const PrimaryBox* FindPrimaryBox(std::uint64_t sequence) const {
        for (const PrimaryBox& box : primary_boxes) {
            if (box.frame_sequence == sequence) {
                return &box;
            }
        }
        return nullptr;
    }

    /// 只保留与锁定主目标原始检测框同类别、同中心、同宽高（±2px）的那一只检测。
    /// 匹配不到时清空 boxes，由调用方跳过该批（绝不把其他候选的测距当主目标输出）。
    void FilterBatchToPrimary(Batch& batch, const PrimaryBox& primary) const {
        std::size_t best_index = batch.boxes.size();
        double best_score = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < batch.boxes.size(); ++i) {
            const common::DetectionResult& box = batch.boxes[i];
            if (box.class_id != primary.class_id ||
                !std::isfinite(box.bbox_x) || !std::isfinite(box.bbox_y) ||
                !std::isfinite(box.bbox_w) || !std::isfinite(box.bbox_h) ||
                box.bbox_w <= 0.f || box.bbox_h <= 0.f) {
                continue;
            }
            const double center_error = std::hypot(
                (box.bbox_x + box.bbox_w * 0.5f) -
                    (primary.x + primary.w * 0.5f),
                (box.bbox_y + box.bbox_h * 0.5f) -
                    (primary.y + primary.h * 0.5f));
            const double width_error =
                std::fabs(static_cast<double>(box.bbox_w) - primary.w);
            const double height_error =
                std::fabs(static_cast<double>(box.bbox_h) - primary.h);
            if (center_error > kPrimaryBoxTolerancePx ||
                width_error > kPrimaryBoxTolerancePx ||
                height_error > kPrimaryBoxTolerancePx) {
                continue;
            }
            const double score = center_error + width_error + height_error;
            if (score < best_score) {
                best_score = score;
                best_index = i;
            }
        }
        if (best_index >= batch.boxes.size()) {
            batch.boxes.clear();
            return;
        }
        const common::DetectionResult chosen = batch.boxes[best_index];
        batch.boxes.clear();
        // YOLO 检测框自身没有 OC-SORT 编号；主目标身份只存在于 VisualTargetStatus，
        // 因此这里把主目标 track_id 绑定到唯一保留的检测框（不改原始检测消息）。
        common::DetectionResult stamped = chosen;
        stamped.track_id = primary.track_id;
        batch.boxes.push_back(stamped);
    }

    /// 闭合批次入队前按置信度降序裁剪为 Top-K（max_boxes_per_frame > 0 时生效），
    /// 仅在未接线主目标状态（旧探针/旧单测兼容）时使用；生产主目标过滤模式改为
    /// 等待同帧 LOCKED 非预测主目标原始框并只测该框。
    void EnqueueClosedBatch(Batch&& batch) {
        if (primary_status_topic != nullptr) {
            batch.primary_filtered = false;
            batch.primary_wait_deadline_ms =
                SteadyNowMs() + kPrimaryStatusWaitMs;
        } else if (config.max_boxes_per_frame > 0 &&
            batch.boxes.size() > config.max_boxes_per_frame) {
            std::stable_sort(
                batch.boxes.begin(), batch.boxes.end(),
                [](const common::DetectionResult& lhs,
                   const common::DetectionResult& rhs) {
                    const float lc = std::isfinite(lhs.confidence)
                                         ? lhs.confidence
                                         : -std::numeric_limits<float>::infinity();
                    const float rc = std::isfinite(rhs.confidence)
                                         ? rhs.confidence
                                         : -std::numeric_limits<float>::infinity();
                    return lc > rc;
                });
            batch.boxes.resize(config.max_boxes_per_frame);
        }
        ready_batches.push_back(std::move(batch));
    }

    void AddDetection(const common::DetectionResult& detection) {
        const std::int64_t now = SteadyNowMs();
        if (!open_batch || open_batch->sequence != detection.frame_sequence) {
            if (open_batch) {
                EnqueueClosedBatch(std::move(*open_batch));  // 新序号 ⇒ 上批闭合
                open_batch.reset();
            }
            open_batch = Batch{};
            open_batch->sequence = detection.frame_sequence;
        }
        open_batch->deadline_ms = now + config.settle.count();
        open_batch->boxes.push_back(detection);
    }

    /// 批次闭合（新序号已在 AddDetection 处理；此处只处理超时）。
    void CloseTimedOutBatch(std::int64_t now) {
        if (open_batch && now >= open_batch->deadline_ms) {
            EnqueueClosedBatch(std::move(*open_batch));
            open_batch.reset();
        }
    }

    // ---- 发布 ---------------------------------------------------------------

    void PublishMessages(const Batch& batch,
                         const std::vector<StereoRangeResult>& results,
                         std::int64_t source_time_ms) {
        const std::uint64_t now =
            static_cast<std::uint64_t>(SteadyNowMs());
        for (std::size_t i = 0; i < batch.boxes.size(); ++i) {
            const common::DetectionResult& box = batch.boxes[i];
            const StereoRangeResult& range = results[i];
            common::StereoTargetDistance msg;
            msg.header.sequence = ++publish_sequence;
            msg.header.source_time_ms = static_cast<std::uint64_t>(source_time_ms);
            msg.header.receive_time_ms = now;
            msg.frame_sequence = batch.sequence;
            msg.class_id = box.class_id;
            // 主目标模式为 VisualTargetStatus 透传的 OC-SORT track_id；
            // 未接线 Top-K 兼容模式沿用检测框自带编号（默认 0=未跟踪）。
            msg.track_id = box.track_id;
            msg.confidence = box.confidence;
            msg.bbox_x = box.bbox_x;
            msg.bbox_y = box.bbox_y;
            msg.bbox_w = box.bbox_w;
            msg.bbox_h = box.bbox_h;
            msg.center_pixel_x_mid = box.bbox_x + 0.5f * box.bbox_w;
            const bool geometry_consistent =
                !range.available || !config.size_geometry_gate_enabled ||
                IsStereoRangeGeometryConsistent(
                    box.bbox_w, box.bbox_h, range.z_m, matrices.fx_rect_px,
                    config.size_gate_min_target_extent_m,
                    config.size_gate_max_target_extent_m);
            // 逐帧诊断字段（valid=false 也填充，仅供 CSV/排障，不参与控制）。
            msg.roi_width_px = static_cast<uint16_t>(
                std::max(0, range.roi_width_px));
            msg.roi_height_px = static_cast<uint16_t>(
                std::max(0, range.roi_height_px));
            msg.keypoints_in_roi = range.keypoints_in_roi;
            msg.valid_points_in_roi = range.valid_points_in_roi;
            msg.raw_z_m = static_cast<float>(range.raw_z_m);
            msg.disparity_px = static_cast<float>(range.disparity_px);
            msg.disparity_iqr_px = static_cast<float>(range.iqr_px);
            msg.cluster_points = range.cluster_points;
            msg.clipped = range.clipped;
            uint8_t reject_code = static_cast<uint8_t>(range.reject_reason);
            if (range.available && !geometry_consistent) {
                reject_code =
                    static_cast<uint8_t>(
                        StereoRejectReason::kSizeDistanceInconsistent);
            }
            msg.stereo_reject_reason = reject_code;
            if (range.available && geometry_consistent) {
                msg.forward_distance_m = static_cast<float>(range.z_m);
                msg.slant_range_m = static_cast<float>(range.euclid_m);
                msg.disparity_px = static_cast<float>(range.disparity_px);
                msg.center_pixel_x_mid = static_cast<float>(range.center_x_rect);
                msg.camera_x_m = static_cast<float>(range.x_m);
                msg.camera_y_m = static_cast<float>(range.y_m);
                msg.disparity_iqr_px = static_cast<float>(range.iqr_px);
                msg.cluster_points = range.cluster_points;
                msg.clipped = range.clipped;
                if (range.used_fallback) {
                    ++fallback_used_window;
                }
                if (range.used_cluster_fallback) {
                    ++cluster_fallback_used_window;
                }
                msg.valid = true;
                ++valid_published_count;
                if (distance_sample_count == 0) {
                    distance_min_m = range.z_m;
                    distance_max_m = range.z_m;
                } else {
                    distance_min_m = std::min(distance_min_m, range.z_m);
                    distance_max_m = std::max(distance_max_m, range.z_m);
                }
                distance_sum_m += range.z_m;
                ++distance_sample_count;
                if (range.clipped) {
                    ++clipped_log_count;
                    if (ShouldLogThrottled(clipped_log_count)) {
                        SPDLOG_WARN(
                            "双目测距视差顶到搜索上限(截断): d={:.1f}px "
                            "上限={:.0f}px，距离可能更近（累计 {}）",
                            range.disparity_px, config.disp_max_px,
                            clipped_log_count);
                    }
                }
            } else {
                if (range.available) {
                    // 算法给出数值但框尺寸与距离物理矛盾：按无效发布，避免下游
                    // 把天空/背景杂波当成近距目标触发后退或解锁视觉控高。
                    ++reject_size_inconsistent_window;
                } else {
                switch (range.reject_reason) {
                    case StereoRejectReason::kBoxInvalid:
                        ++reject_box_invalid_window;
                        break;
                    case StereoRejectReason::kBoxTooSmall:
                        ++reject_box_too_small_window;
                        break;
                    case StereoRejectReason::kInsufficientPoints:
                        ++reject_insufficient_points_window;
                        break;
                    case StereoRejectReason::kInvalidDisparity:
                        ++reject_invalid_disparity_window;
                        break;
                    case StereoRejectReason::kSizeDistanceInconsistent:
                        ++reject_size_inconsistent_window;
                        break;
                    case StereoRejectReason::kTemporalUnconfirmed:
                        ++reject_temporal_unconfirmed_window;
                        break;
                    case StereoRejectReason::kNone:
                        break;
                }
                }
            }
            (void)distance_output.Emplace(std::move(msg));
            ++published_count;
        }
    }

    /// 帧缺失批次：每个框发布一条 valid=false（NaN 距离），保持节拍。
    void PublishUnavailable(const Batch& batch, const char* reason) {
        const std::vector<StereoRangeResult> empty(batch.boxes.size());
        PublishMessages(batch, empty, 0);
        const std::uint64_t count = frame_miss_count.fetch_add(1) + 1;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("双目测距批次未配对到帧({}): seq={} 框数={}（累计 {}）",
                        reason, batch.sequence, batch.boxes.size(), count);
        }
    }

    // ---- 主流程 -------------------------------------------------------------

    void ProcessBatch(const Batch& batch, const FrameEntry& left,
                      const FrameEntry& right) {
        const video::VideoFrameInfo& left_info = left.message->Info();
        const video::VideoFrameInfo& right_info = right.message->Info();
        if (config.warmup_frames > 0 &&
            received_left_frames <= static_cast<std::uint64_t>(config.warmup_frames)) {
            ++warmup_skipped_batches;
            const std::vector<StereoRangeResult> empty(batch.boxes.size());
            PublishMessages(batch, empty,
                            static_cast<std::int64_t>(left_info.timestamp_ms));
            batch_count.fetch_add(1);
            return;
        }
        const GrayImageView ref{
            reinterpret_cast<const std::uint8_t*>(left.message->Data()),
            static_cast<int>(left_info.width), static_cast<int>(left_info.height),
            static_cast<int>(left_info.hor_stride)};
        const GrayImageView aux{
            reinterpret_cast<const std::uint8_t*>(right.message->Data()),
            static_cast<int>(right_info.width), static_cast<int>(right_info.height),
            static_cast<int>(right_info.hor_stride)};

        const auto start = std::chrono::steady_clock::now();
        const std::vector<StereoRangeResult> results =
            core.Process(ref, aux, batch.boxes);
        const double elapsed_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start)
                .count();
        match_time_total_ms += elapsed_ms;
        match_time_max_ms = std::max(match_time_max_ms, elapsed_ms);
        ++match_call_count;

        PublishMessages(batch, results,
                        static_cast<std::int64_t>(left_info.timestamp_ms));
        batch_count.fetch_add(1);
    }

    void Pump() {
        DrainFrames();
        DrainPrimaryStatuses();
        const std::int64_t now = SteadyNowMs();
        CloseTimedOutBatch(now);

        while (!ready_batches.empty()) {
            Batch& batch = ready_batches.front();
            // 生产模式（已接线 VisualTargetStatus）：仅当本帧存在 LOCKED 且非预测的
            // 主目标原始框时，才保留与原始框一致的唯一检测框参与测距；其余候选/
            // 非锁定帧不浪费双目算力，也不会让高分背景框把低分锁定主目标挤掉。
            if (primary_status_topic != nullptr && !batch.primary_filtered) {
                if (const PrimaryBox* primary =
                        FindPrimaryBox(batch.sequence)) {
                    FilterBatchToPrimary(batch, *primary);
                    batch.primary_filtered = true;
                    if (batch.boxes.empty()) {
                        primary_skipped_batches.fetch_add(1);
                        ready_batches.pop_front();
                        continue;
                    }
                } else if (SteadyNowMs() <
                           batch.primary_wait_deadline_ms) {
                    break;  // 等同帧主目标状态到达（最多 kPrimaryStatusWaitMs）
                } else {
                    // 本帧不是锁定主目标（SEARCHING/ACQUIRING/LOST/预测）：
                    // 不发布任何测距，避免无锁定候选占用算力与制造无效节拍。
                    primary_skipped_batches.fetch_add(1);
                    ready_batches.pop_front();
                    continue;
                }
            }
            const FrameIt left = FindLeftFrame(batch.sequence);
            if (left == left_frames.end()) {
                // 左帧被挤出（缓冲最旧序号已超过）或等待超时 ⇒ 放弃该批次
                const bool evicted =
                    !left_frames.empty() && left_frames.front().sequence > batch.sequence;
                if (evicted || now - batch.deadline_ms > kBatchGiveUpMs) {
                    PublishUnavailable(batch, "左帧缺失/被挤出");
                    ready_batches.pop_front();
                    continue;
                }
                break;  // 等左帧
            }
            const FrameIt right = FindRightFrame(*left);
            if (right == right_frames.end()) {
                // 右帧不会再来：右缓冲最新帧已超过左帧（同源帧/时间窗两者任一）
                const bool missing = RightFrameWillNeverCome(*left);
                if (missing || now - batch.deadline_ms > kBatchGiveUpMs) {
                    PublishUnavailable(batch, "右帧缺失/被挤出");
                    left_frames.erase(left);
                    ready_batches.pop_front();
                    continue;
                }
                break;  // 等右帧
            }
            ProcessBatch(batch, *left, *right);
            left_frames.erase(left);
            right_frames.erase(right);
            ready_batches.pop_front();
        }
    }

    void MaybeLogSummary(std::int64_t now_ms) {
        if (now_ms - last_summary_ms < config.summary_log_interval.count()) {
            return;
        }
        last_summary_ms = now_ms;
        const std::uint64_t frames = core.ProcessedFrameCount();
        const std::uint64_t matched = core.MatchedFrameCount();
        const std::uint64_t available = valid_published_count.load();
        const std::uint64_t published = published_count.load();
        const std::uint64_t skipped = core.SkippedFrameCount();
        const std::uint64_t clipped = core.ClippedCount();
        const std::uint64_t misses = frame_miss_count.load();
        const std::uint64_t primary_skipped =
            primary_skipped_batches.load();
        const std::uint64_t primary_skipped_window =
            primary_skipped >= summary_base_primary_skipped
                ? primary_skipped - summary_base_primary_skipped
                : primary_skipped;

        // 静默窗口抑制（故障排查手册 §19）：窗口内无帧、无发布、无截断、无未配对
        // ⇒ 摘要内容只是上一窗口的重复（无目标时全 0），跳过不打印；一旦有帧/发布/
        // 截断/未配对，摘要照常出现。启动后首个窗口仍打印一次，确认组件活着。
        const bool active = frames != summary_base_frames ||
                            published != summary_base_published ||
                            clipped != summary_base_clipped ||
                            misses != summary_base_misses ||
                            primary_skipped_window > 0;
        summary_base_frames = frames;
        summary_base_published = published;
        summary_base_clipped = clipped;
        summary_base_misses = misses;
        summary_base_primary_skipped = primary_skipped;
        if (!active && !first_summary_pending) {
            return;
        }
        first_summary_pending = false;

        const double valid_rate = published > 0
                                      ? 100.0 * static_cast<double>(available) /
                                            static_cast<double>(published)
                                      : 0.0;
        const double avg_ms =
            match_call_count > 0 ? match_time_total_ms / match_call_count : 0.0;
        const bool has_rejects = reject_box_too_small_window > 0 ||
                                 reject_insufficient_points_window > 0 ||
                                 reject_box_invalid_window > 0 ||
                                 reject_invalid_disparity_window > 0 ||
                                 reject_size_inconsistent_window > 0 ||
                                 reject_temporal_unconfirmed_window > 0;
        std::string reject_note;
        if (has_rejects) {
            char buf[128];
            std::snprintf(
                buf, sizeof(buf),
                " 无效原因(框过小=%llu 点不足=%llu 框越界=%llu 视差非法=%llu 几何矛盾=%llu 时序未确认=%llu)",
                static_cast<unsigned long long>(reject_box_too_small_window),
                static_cast<unsigned long long>(reject_insufficient_points_window),
                static_cast<unsigned long long>(reject_box_invalid_window),
                static_cast<unsigned long long>(reject_invalid_disparity_window),
                static_cast<unsigned long long>(reject_size_inconsistent_window),
                static_cast<unsigned long long>(reject_temporal_unconfirmed_window));
            reject_note = buf;
        }
        if (fallback_used_window > 0) {
            char buf[64];
            std::snprintf(
                buf, sizeof(buf), " 回退恢复=%llu",
                static_cast<unsigned long long>(fallback_used_window));
            reject_note += buf;
        }
        if (cluster_fallback_used_window > 0) {
            char buf[64];
            std::snprintf(
                buf, sizeof(buf), " 整框回退=%llu",
                static_cast<unsigned long long>(cluster_fallback_used_window));
            reject_note += buf;
        }
        if (primary_skipped_window > 0) {
            char buf[64];
            std::snprintf(
                buf, sizeof(buf), " 主目标过滤跳过=%llu",
                static_cast<unsigned long long>(primary_skipped_window));
            reject_note += buf;
        }
        if (distance_sample_count > 0) {
            SPDLOG_INFO("双目测距摘要: 帧={} 匹配帧={} 批次={} 发布={} 有效测距={} "
                        "有效占比={:.1f}% 距离 min/avg/max={:.3f}/{:.3f}/{:.3f}m "
                        "跳过={} 帧未配={} 截断={} 处理avg={:.2f}ms max={:.2f}ms{}",
                        frames, matched, batch_count.load(), published, available,
                        valid_rate, distance_min_m,
                        distance_sum_m / static_cast<double>(distance_sample_count),
                        distance_max_m, skipped, misses, clipped, avg_ms,
                        match_time_max_ms, reject_note);
        } else {
            SPDLOG_INFO("双目测距摘要: 帧={} 匹配帧={} 批次={} 发布={} 有效测距={} "
                        "有效占比={:.1f}% 跳过={} 帧未配={} 截断={} "
                        "处理avg={:.2f}ms max={:.2f}ms{}",
                        frames, matched, batch_count.load(), published, available,
                        valid_rate, skipped, misses, clipped, avg_ms,
                        match_time_max_ms, reject_note);
        }
        reject_box_too_small_window = 0;
        reject_insufficient_points_window = 0;
        reject_box_invalid_window = 0;
        reject_invalid_disparity_window = 0;
        reject_size_inconsistent_window = 0;
        reject_temporal_unconfirmed_window = 0;
        fallback_used_window = 0;
        cluster_fallback_used_window = 0;
        // 阶段耗时细分（滚动窗口 avg/p95，开发机基准与板上定位热点用）
        const StereoStageLatency stage = core.StageLatency();
        if (stage.remap.window_count > 0) {
            SPDLOG_INFO(
                "双目测距阶段耗时 avg/p95(ms,n={}): remap={:.1f}/{:.1f} "
                "census={:.1f}/{:.1f} 提点={:.1f}/{:.1f} 匹配={:.1f}/{:.1f} "
                "聚合={:.1f}/{:.1f}",
                stage.remap.window_count, stage.remap.average_ms,
                stage.remap.p95_ms, stage.census.average_ms, stage.census.p95_ms,
                stage.keypoints.average_ms, stage.keypoints.p95_ms,
                stage.match.average_ms, stage.match.p95_ms,
                stage.aggregate.average_ms, stage.aggregate.p95_ms);
        }
        match_time_total_ms = 0.0;
        match_time_max_ms = 0.0;
        match_call_count = 0;
        distance_sum_m = 0.0;
        distance_sample_count = 0;
    }

    void Run() {
        while (running.load()) {
            // 10ms 节拍：阻塞等待左目检测驱动；同时保证帧排空/批次超时闭合及时。
            if (auto msg = detection_sub.WaitTakeFor(std::chrono::milliseconds(10))) {
                AddDetection(**msg);
            }
            Pump();
            MaybeLogSummary(SteadyNowMs());
        }
    }

    void Stop() {
        if (!running.exchange(false)) {
            return;
        }
        detection_sub.Reset();
        primary_status_sub.Reset();
        left_sub.Reset();
        right_sub.Reset();
        if (thread.joinable()) {
            thread.join();
        }
    }
};

bool IsStereoRangeGeometryConsistent(float bbox_w_px,
                                     float bbox_h_px,
                                     double forward_distance_m,
                                     double fx_rect_px,
                                     double min_extent_m,
                                     double max_extent_m) {
    if (!std::isfinite(bbox_w_px) || !std::isfinite(bbox_h_px) ||
        !std::isfinite(forward_distance_m) || !std::isfinite(fx_rect_px) ||
        !std::isfinite(min_extent_m) || !std::isfinite(max_extent_m) ||
        bbox_w_px <= 0.0f || bbox_h_px <= 0.0f || forward_distance_m <= 0.0 ||
        fx_rect_px <= 0.0 || min_extent_m <= 0.0 ||
        max_extent_m < min_extent_m) {
        return false;
    }
    const double pixel_extent = std::max(static_cast<double>(bbox_w_px),
                                         static_cast<double>(bbox_h_px));
    if (!(pixel_extent > 0.0)) {
        return false;
    }
    // 只做数量级级别的宽松物理一致性校验：Z 必须位于目标可能投影尺寸
    // 对应的距离区间内，避免把明显过小的框误当成贴脸目标。
    const double z_lower = fx_rect_px * min_extent_m / pixel_extent;
    const double z_upper = fx_rect_px * max_extent_m / pixel_extent;
    return forward_distance_m >= z_lower && forward_distance_m <= z_upper;
}

StereoRanger::StereoRanger(StereoRangerConfig config,
                           StereoRectifyMatrices matrices)
    : impl_(std::make_unique<Impl>(std::move(config), matrices)) {
    SPDLOG_INFO("双目测距v2创建: shadow=true 基准图=SBS右半(物理左目) "
                "fx_rect={:.2f}px 基线={:.3f}mm fxB={:.2f}m·px 视差=[{:.0f},{:.0f}]px "
                "ROI=[min:{},max:{}x{}]px",
                impl_->matrices.fx_rect_px, impl_->matrices.baseline_m * 1000.0,
                impl_->matrices.fxb_m_px, impl_->config.disp_min_px,
                impl_->config.disp_max_px, impl_->config.min_roi_size,
                impl_->config.max_roi_width, impl_->config.max_roi_height);
}

StereoRanger::~StereoRanger() { Stop(); }

bool StereoRanger::Start() {
    if (impl_->running.load()) {
        return false;  // 幂等：状态不变，按接口约定返回 false
    }
    if (impl_->detection_topic == nullptr || impl_->left_topic == nullptr ||
        impl_->right_topic == nullptr) {
        impl_->error_count.fetch_add(1);
        SPDLOG_ERROR("双目测距启动失败: 输入未接线 detection={} left={} right={}",
                     impl_->detection_topic != nullptr,
                     impl_->left_topic != nullptr,
                     impl_->right_topic != nullptr);
        return false;
    }
    impl_->detection_sub = impl_->detection_topic->Subscribe(
        impl_->config.detection_queue_capacity,
        common::Topic<common::DetectionResult>::OverflowPolicy::kDropOldest);
    if (impl_->primary_status_topic != nullptr) {
        impl_->primary_status_sub =
            impl_->primary_status_topic->Subscribe(
                impl_->config.detection_queue_capacity,
                common::Topic<common::VisualTargetStatus>::OverflowPolicy::
                    kDropOldest);
    }
    impl_->left_sub = impl_->left_topic->Subscribe(
        impl_->config.input_queue_capacity,
        common::Topic<video::FrameHandle>::OverflowPolicy::kDropOldest);
    impl_->right_sub = impl_->right_topic->Subscribe(
        impl_->config.input_queue_capacity,
        common::Topic<video::FrameHandle>::OverflowPolicy::kDropOldest);
    impl_->left_frames.clear();
    impl_->right_frames.clear();
    impl_->received_left_frames = 0;
    impl_->warmup_skipped_batches = 0;
    impl_->open_batch.reset();
    impl_->ready_batches.clear();
    impl_->primary_boxes.clear();
    impl_->primary_skipped_batches.store(0);
    impl_->match_time_total_ms = 0.0;
    impl_->match_time_max_ms = 0.0;
    impl_->match_call_count = 0;
    impl_->clipped_log_count = 0;
    impl_->distance_sum_m = 0.0;
    impl_->distance_sample_count = 0;
    impl_->reject_box_too_small_window = 0;
    impl_->reject_insufficient_points_window = 0;
        impl_->reject_box_invalid_window = 0;
        impl_->reject_invalid_disparity_window = 0;
        impl_->reject_size_inconsistent_window = 0;
        impl_->reject_temporal_unconfirmed_window = 0;
        impl_->fallback_used_window = 0;
        impl_->cluster_fallback_used_window = 0;
    impl_->last_summary_ms = SteadyNowMs();
    // 摘要静默抑制基准：以当前累计计数为起点，首个窗口必打印（§19）
    impl_->summary_base_frames = impl_->core.ProcessedFrameCount();
    impl_->summary_base_published = impl_->published_count.load();
    impl_->summary_base_clipped = impl_->core.ClippedCount();
    impl_->summary_base_misses = impl_->frame_miss_count.load();
    impl_->summary_base_primary_skipped =
        impl_->primary_skipped_batches.load();
    impl_->first_summary_pending = true;
    impl_->running = true;
    impl_->thread = std::thread(&Impl::Run, impl_.get());
    SPDLOG_INFO("双目测距启动: shadow=true 配对窗={}ms 批次闭合={}ms 帧缓冲={} "
                "队列容量={}",
                impl_->config.pair_window.count(), impl_->config.settle.count(),
                impl_->config.frame_buffer_depth,
                impl_->config.input_queue_capacity);
    return true;
}

void StereoRanger::Stop() {
    const bool was_running = impl_->running.load();
    impl_->Stop();
    if (was_running) {
        impl_->core.Reset();
        SPDLOG_INFO("双目测距停止: 批次={} 发布={} 有效={} 帧未配={} 截断={}",
                    impl_->batch_count.load(), impl_->published_count.load(),
                    impl_->core.AvailableCount(), impl_->frame_miss_count.load(),
                    impl_->core.ClippedCount());
    }
}

bool StereoRanger::IsRunning() const { return impl_->running.load(); }

void StereoRanger::SetDetectionInput(
    common::Topic<common::DetectionResult>& input) {
    impl_->detection_topic = &input;
}

void StereoRanger::SetLeftFrameInput(common::Topic<video::FrameHandle>& input) {
    impl_->left_topic = &input;
}

void StereoRanger::SetRightFrameInput(common::Topic<video::FrameHandle>& input) {
    impl_->right_topic = &input;
}

void StereoRanger::SetPrimaryTargetInput(
    common::Topic<common::VisualTargetStatus>& input) {
    impl_->primary_status_topic = &input;
}

common::Topic<common::StereoTargetDistance>& StereoRanger::DistanceOutput() {
    return impl_->distance_output;
}

std::uint64_t StereoRanger::ProcessedFrameCount() const {
    return impl_->core.ProcessedFrameCount();
}
std::uint64_t StereoRanger::MatchedFrameCount() const {
    return impl_->core.MatchedFrameCount();
}
std::uint64_t StereoRanger::AvailableCount() const {
    return impl_->core.AvailableCount();
}
std::uint64_t StereoRanger::ClippedCount() const {
    return impl_->core.ClippedCount();
}
std::uint64_t StereoRanger::SkippedFrameCount() const {
    return impl_->core.SkippedFrameCount();
}
std::uint64_t StereoRanger::BatchCount() const {
    return impl_->batch_count.load();
}
std::uint64_t StereoRanger::FrameMissCount() const {
    return impl_->frame_miss_count.load();
}
std::uint64_t StereoRanger::PrimarySkippedBatchCount() const {
    return impl_->primary_skipped_batches.load();
}
std::uint64_t StereoRanger::ErrorCount() const {
    return impl_->error_count.load();
}
double StereoRanger::LastMatchMs() const { return impl_->core.LastMatchMs(); }

}  // namespace drone::perception
