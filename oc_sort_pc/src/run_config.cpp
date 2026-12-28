#include "ocsort_pc/run_config.h"

#include <stdexcept>

namespace ocsort_pc {

TrackingSessionConfig MakeSessionConfig(const PcTestConfig& config) {
    TrackingSessionConfig session;
    session.ocsort = config.ocsort;
    session.lock = config.lock;
    session.adapter.target_class_id = config.target_class_id;
    session.adapter.conf_threshold = config.yolo_conf_threshold;
    return session;
}

void ValidatePcTestConfig(const PcTestConfig& config) {
    if (config.video_path.empty()) {
        throw std::invalid_argument("video_path 不能为空");
    }
    if (config.detection_csv_path.empty()) {
        throw std::invalid_argument("detection_csv_path 不能为空");
    }
    if (config.save_video && config.output_video_path.empty()) {
        throw std::invalid_argument("save_video=true 时 output_video_path 不能为空");
    }
    if (config.save_summary_json && config.summary_json_path.empty()) {
        throw std::invalid_argument(
            "save_summary_json=true 时 summary_json_path 不能为空");
    }
    if (!(config.yolo_conf_threshold >= 0.0 &&
          config.yolo_conf_threshold <= 1.0)) {
        throw std::invalid_argument("yolo_conf_threshold 必须在 [0, 1] 内");
    }
    if (config.target_class_id < -1) {
        throw std::invalid_argument("target_class_id 必须 >= -1（-1 表示全部类别）");
    }
    if (!(config.ocsort.det_thresh >= 0.0 &&
          config.ocsort.det_thresh <= 1.0)) {
        throw std::invalid_argument("det_thresh 必须在 [0, 1] 内");
    }
    if (!(config.ocsort.iou_threshold >= 0.0 &&
          config.ocsort.iou_threshold <= 1.0)) {
        throw std::invalid_argument("iou_threshold 必须在 [0, 1] 内");
    }
    if (config.ocsort.max_age < 0) {
        throw std::invalid_argument("max_age 不能为负");
    }
    if (config.ocsort.min_hits < 0) {
        throw std::invalid_argument("min_hits 不能为负");
    }
    if (config.ocsort.delta_t < 1) {
        throw std::invalid_argument("delta_t 必须 >= 1");
    }
    if (config.ocsort.inertia < 0.0) {
        throw std::invalid_argument("inertia 不能为负");
    }
    if (!(config.ocsort.low_det_thresh >= 0.0 &&
          config.ocsort.low_det_thresh <= 1.0)) {
        throw std::invalid_argument("low_det_thresh 必须在 [0, 1] 内");
    }
    if (config.ocsort.use_byte &&
        !(config.ocsort.low_det_thresh < config.ocsort.det_thresh)) {
        throw std::invalid_argument(
            "use_byte=true 时要求 low_det_thresh < det_thresh");
    }
    if (config.lock.max_lost_frames < 0) {
        throw std::invalid_argument("max_lost_frames 不能为负");
    }
    if (config.lock.trail_length < 1) {
        throw std::invalid_argument("trail_length 必须 >= 1");
    }
    if (config.show_window && config.window_name.empty()) {
        throw std::invalid_argument("show_window=true 时 window_name 不能为空");
    }
    if (config.max_frames < 0) {
        throw std::invalid_argument("max_frames 不能为负");
    }
    if (config.progress_every < 0) {
        throw std::invalid_argument("progress_every 不能为负");
    }
    if (config.display_wait_ms < 0) {
        throw std::invalid_argument("display_wait_ms 不能为负");
    }
    if (config.save_video && config.video_codec.size() != 4) {
        throw std::invalid_argument(
            "video_codec 必须是 4 个字符，例如 mp4v");
    }
}

}  // namespace ocsort_pc
