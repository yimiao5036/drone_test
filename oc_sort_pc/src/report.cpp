#include "ocsort_pc/report.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace ocsort_pc {
namespace {

std::string EscapeJson(const std::string& text) {
    std::ostringstream escaped;
    for (const char character : text) {
        switch (character) {
            case '"':
                escaped << "\\\"";
                break;
            case '\\':
                escaped << "\\\\";
                break;
            case '\b':
                escaped << "\\b";
                break;
            case '\f':
                escaped << "\\f";
                break;
            case '\n':
                escaped << "\\n";
                break;
            case '\r':
                escaped << "\\r";
                break;
            case '\t':
                escaped << "\\t";
                break;
            default:
                if (static_cast<unsigned char>(character) < 0x20) {
                    escaped << "\\u" << std::hex << std::setw(4)
                            << std::setfill('0')
                            << static_cast<int>(
                                   static_cast<unsigned char>(character));
                } else {
                    escaped << character;
                }
                break;
        }
    }
    return escaped.str();
}

std::string JsonString(const std::string& text) {
    return "\"" + EscapeJson(text) + "\"";
}

std::string JsonOptionalPath(bool enabled, const std::string& path) {
    return enabled ? JsonString(path) : "null";
}

std::string BoolString(bool value) {
    return value ? "true" : "false";
}

std::string FormatDuration(double seconds) {
    const double safe_seconds = seconds > 0.0 ? seconds : 0.0;
    const int total_seconds = static_cast<int>(safe_seconds);
    const int hours = total_seconds / 3600;
    const int minutes = (total_seconds % 3600) / 60;
    const double remaining =
        safe_seconds - static_cast<double>(hours * 3600 + minutes * 60);
    std::ostringstream out;
    if (hours > 0) {
        out << hours << "h" << minutes << "m" << std::fixed
            << std::setprecision(1) << remaining << "s";
    } else if (minutes > 0) {
        out << minutes << "m" << std::fixed << std::setprecision(1)
            << remaining << "s";
    } else {
        out << std::fixed << std::setprecision(2) << remaining << "s";
    }
    return out.str();
}

}  // namespace

std::string BuildSummaryJson(const PcTestConfig& config,
                             const RunMetrics& metrics,
                             const LockStateMachine& lock,
                             const VideoReport& video) {
    const int total = metrics.processed_frames;
    const auto& state_frames = lock.StateFrames();
    const size_t searching_index =
        static_cast<size_t>(LockState::kSearching);
    const size_t locked_index = static_cast<size_t>(LockState::kLocked);
    const size_t coasting_index =
        static_cast<size_t>(LockState::kCoasting);
    const double locked_ratio =
        total > 0
            ? static_cast<double>(state_frames[locked_index]) / total
            : 0.0;

    std::ostringstream out;
    out << std::setprecision(12);
    out << "{\n";
    out << "  \"config\": {\n";
    out << "    \"mode\": \"detection_csv_replay\",\n";
    out << "    \"video_path\": " << JsonString(config.video_path) << ",\n";
    out << "    \"detection_csv_path\": "
        << JsonString(config.detection_csv_path) << ",\n";
    out << "    \"output_video_path\": "
        << JsonOptionalPath(config.save_video, config.output_video_path)
        << ",\n";
    out << "    \"summary_json_path\": "
        << JsonString(config.summary_json_path) << ",\n";
    out << "    \"yolo\": {\n";
    out << "      \"inference\": "
           "\"external (main project YoloDetector / offline CSV)\",\n";
    out << "      \"downstream_conf_threshold\": "
        << config.yolo_conf_threshold << ",\n";
    out << "      \"target_class_id\": " << config.target_class_id << ",\n";
    out << "      \"upstream_conf_threshold\": "
        << kUpstreamYoloConfThreshold << ",\n";
    out << "      \"upstream_nms_iou_threshold\": "
        << kUpstreamYoloNmsIouThreshold << "\n";
    out << "    },\n";
    out << "    \"ocsort\": {\n";
    out << "      \"det_thresh\": " << config.ocsort.det_thresh << ",\n";
    out << "      \"iou_threshold\": " << config.ocsort.iou_threshold
        << ",\n";
    out << "      \"max_age\": " << config.ocsort.max_age << ",\n";
    out << "      \"min_hits\": " << config.ocsort.min_hits << ",\n";
    out << "      \"delta_t\": " << config.ocsort.delta_t << ",\n";
    out << "      \"inertia\": " << config.ocsort.inertia << ",\n";
    out << "      \"use_byte\": " << BoolString(config.ocsort.use_byte)
        << ",\n";
    out << "      \"low_det_thresh\": " << config.ocsort.low_det_thresh
        << ",\n";
    out << "      \"asso_func\": "
        << JsonString(
               AssociationMetricToString(config.ocsort.asso_metric))
        << "\n";
    out << "    },\n";
    out << "    \"lock\": {\n";
    out << "      \"max_lost_frames\": " << config.lock.max_lost_frames
        << ",\n";
    out << "      \"trail_length\": " << config.lock.trail_length << ",\n";
    out << "      \"selection\": "
        << JsonString(LockSelectionToString(config.lock.selection)) << "\n";
    out << "    },\n";
    out << "    \"visualization\": {\n";
    out << "      \"show_window\": " << BoolString(config.show_window)
        << ",\n";
    out << "      \"save_video\": " << BoolString(config.save_video)
        << ",\n";
    out << "      \"window_name\": " << JsonString(config.window_name)
        << ",\n";
    out << "      \"video_codec\": " << JsonString(config.video_codec)
        << ",\n";
    out << "      \"show_unlocked_tracks\": "
        << BoolString(config.show_unlocked_tracks) << ",\n";
    out << "      \"draw_raw_detections\": "
        << BoolString(config.draw_raw_detections) << "\n";
    out << "    }\n";
    out << "  },\n";

    out << "  \"video\": {\n";
    out << "    \"declared_frames\": " << video.declared_frames << ",\n";
    out << "    \"processed_frames\": " << total << ",\n";
    out << "    \"fps\": " << video.fps << ",\n";
    out << "    \"video_completed\": " << BoolString(video.video_completed)
        << ",\n";
    out << "    \"aborted_by_user\": " << BoolString(video.aborted_by_user)
        << ",\n";
    out << "    \"stopped_by_max_frames\": "
        << BoolString(video.stopped_by_max_frames) << "\n";
    out << "  },\n";

    out << "  \"metrics\": {\n";
    out << "    \"frames_with_detections\": "
        << metrics.frames_with_detections << ",\n";
    out << "    \"detections_total\": " << metrics.detections_total << ",\n";
    out << "    \"state_frames\": {\n";
    out << "      \"LOCKED\": " << state_frames[locked_index] << ",\n";
    out << "      \"COASTING\": " << state_frames[coasting_index] << ",\n";
    out << "      \"SEARCHING\": " << state_frames[searching_index] << "\n";
    out << "    },\n";
    out << "    \"locked_ratio\": " << locked_ratio << ",\n";
    out << "    \"reconnect_count\": " << lock.ReconnectCount() << ",\n";
    out << "    \"timeout_reset_count\": " << lock.TimeoutResetCount()
        << ",\n";
    out << "    \"post_reset_lock_count\": " << lock.PostResetLockCount()
        << ",\n";
    out << "    \"lock_id_switch_count\": " << lock.IdSwitchCount() << ",\n";
    out << "    \"oc_sort_ms\": {\n";
    out << "      \"mean\": " << metrics.OcSortMeanMs() << ",\n";
    out << "      \"max\": " << metrics.oc_sort_max_ms << "\n";
    out << "    },\n";
    out << "    \"yolo_ms\": {\n";
    out << "      \"available_frames\": " << metrics.yolo_timed_frames
        << ",\n";
    out << "      \"mean\": " << metrics.YoloMeanMs() << ",\n";
    out << "      \"max\": " << metrics.yolo_max_ms << "\n";
    out << "    },\n";
    out << "    \"elapsed_seconds\": " << metrics.elapsed_seconds << "\n";
    out << "  }\n";
    out << "}\n";
    return out.str();
}

void WriteSummaryJson(const std::string& path, const PcTestConfig& config,
                      const RunMetrics& metrics, const LockStateMachine& lock,
                      const VideoReport& video) {
    const std::filesystem::path summary_path(path);
    if (summary_path.has_parent_path()) {
        std::error_code error;
        std::filesystem::create_directories(summary_path.parent_path(),
                                            error);
        if (error) {
            throw std::runtime_error("无法创建汇总目录: " +
                                     summary_path.parent_path().string() +
                                     ": " + error.message());
        }
    }
    std::ofstream output(summary_path, std::ios::binary);
    if (!output) {
        throw std::runtime_error("无法写入汇总 JSON: " + path);
    }
    output << BuildSummaryJson(config, metrics, lock, video);
    if (!output) {
        throw std::runtime_error("写入汇总 JSON 失败: " + path);
    }
}

void PrintReport(const PcTestConfig& config, const RunMetrics& metrics,
                 const LockStateMachine& lock, const VideoReport& video,
                 std::ostream& out) {
    const int total = metrics.processed_frames;
    const auto& state_frames = lock.StateFrames();
    const int locked =
        state_frames[static_cast<size_t>(LockState::kLocked)];
    const int coasting =
        state_frames[static_cast<size_t>(LockState::kCoasting)];
    const int searching =
        state_frames[static_cast<size_t>(LockState::kSearching)];
    const double locked_pct =
        total > 0 ? 100.0 * locked / total : 0.0;
    const double det_frames_pct =
        total > 0 ? 100.0 * metrics.frames_with_detections / total : 0.0;

    out << "\n"
        << std::string(72, '=') << "\n"
        << "OC-SORT PC 端追踪测试汇总\n"
        << std::string(72, '-') << "\n";
    out << "处理帧数: " << total << "\n";
    if (video.declared_frames > 0) {
        out << "视频声明帧数: " << video.declared_frames << "\n";
    }
    if (video.aborted_by_user) {
        out << "结束原因: 用户提前退出\n";
    } else if (video.stopped_by_max_frames) {
        out << "结束原因: 达到 max_frames 限制\n";
    } else if (video.video_completed) {
        out << "结束原因: 视频播放完毕\n";
    } else {
        out << "结束原因: 未正常到达视频末尾\n";
    }
    out << std::fixed << std::setprecision(2);
    out << "YOLO 有检出帧数: " << metrics.frames_with_detections << " / "
        << total << " (" << det_frames_pct << "%)\n";
    out << "目标类检测框总数: " << metrics.detections_total << "\n\n";
    out << "锁定状态占比（LOCKED 帧数 / 总帧数）: " << locked << " / "
        << total << " (" << locked_pct << "%)\n";
    out << "状态帧数分布: LOCKED=" << locked << " ("
        << (total > 0 ? 100.0 * locked / total : 0.0)
        << "%), COASTING=" << coasting << " ("
        << (total > 0 ? 100.0 * coasting / total : 0.0)
        << "%), SEARCHING=" << searching << " ("
        << (total > 0 ? 100.0 * searching / total : 0.0) << "%)\n";
    out << "丢失重连次数（COASTING 后重新找回原 locked_id）: "
        << lock.ReconnectCount() << "\n";
    out << "超时丢锁重置次数: " << lock.TimeoutResetCount() << "\n";
    out << "锁定重置/跳 ID 次数（因超时丢锁后重新锁定新 ID）: "
        << lock.IdSwitchCount() << "（重置后重新锁定共 "
        << lock.PostResetLockCount() << " 次）\n\n";
    out << std::fixed << std::setprecision(4);
    out << "OC-SORT 纯跟踪耗时: 平均 " << metrics.OcSortMeanMs()
        << " ms / 最大 " << metrics.oc_sort_max_ms
        << " ms（仅 tracker.Update）\n";
    if (metrics.HasYoloTiming()) {
        out << std::fixed << std::setprecision(2);
        out << "YOLO 单帧耗时: 平均 " << metrics.YoloMeanMs() << " ms / 最大 "
            << metrics.yolo_max_ms << " ms（"
            << metrics.yolo_timed_frames << " 帧有耗时）\n";
    } else {
        out << "YOLO 单帧耗时: 不可用（离线 CSV 回放不含推理耗时）\n";
    }
    out << "本次总耗时: " << FormatDuration(metrics.elapsed_seconds)
        << "（含预览/暂停等待）\n\n";

    out << std::defaultfloat << std::setprecision(6);
    out << "OC-SORT 配置: det_thresh=" << config.ocsort.det_thresh
        << ", iou_threshold=" << config.ocsort.iou_threshold
        << ", max_age=" << config.ocsort.max_age
        << ", min_hits=" << config.ocsort.min_hits
        << ", delta_t=" << config.ocsort.delta_t
        << ", inertia=" << config.ocsort.inertia
        << ", use_byte=" << BoolString(config.ocsort.use_byte)
        << ", low_conf_threshold=" << config.ocsort.low_det_thresh
        << ", asso_func="
        << AssociationMetricToString(config.ocsort.asso_metric) << "\n";
    out << "YOLO 输入: 本工具不执行推理；上游 conf="
        << kUpstreamYoloConfThreshold
        << "，NMS iou=" << kUpstreamYoloNmsIouThreshold
        << "；本工具过滤 conf>=" << config.yolo_conf_threshold
        << "，target_class_id=" << config.target_class_id << "\n";
    out << "锁定状态机: 最大丢失等待=" << config.lock.max_lost_frames
        << " 帧，trail_length=" << config.lock.trail_length
        << "，lock_selection="
        << LockSelectionToString(config.lock.selection) << "\n";
    out << std::string(72, '-') << "\n";
    if (config.save_video) {
        out << "输出视频: " << config.output_video_path << "\n";
    } else {
        out << "输出视频: 未保存（save_video=False）\n";
    }
    if (config.save_summary_json) {
        out << "汇总 JSON: " << config.summary_json_path << "\n";
    } else {
        out << "汇总 JSON: 未保存（save_summary_json=False）\n";
    }
    out << std::string(72, '=') << "\n";
}

}  // namespace ocsort_pc
