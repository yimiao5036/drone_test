#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "ocsort_pc/detection_csv.h"
#include "ocsort_pc/report.h"
#include "ocsort_pc/run_config.h"
#include "ocsort_pc/run_metrics.h"
#include "ocsort_pc/tracking_session.h"
#include "ocsort_pc/visualizer.h"

namespace {

using ocsort_pc::PcTestConfig;

void PrintUsage(std::ostream& out) {
    out << "用法: ocsort_pc [选项]\n\n"
        << "本程序不执行 YOLO 推理：从检测 CSV 回放主工程 YoloDetector 的\n"
        << "VisualTargetObservation 格式数据，运行 OC-SORT 与单目标锁定状态机。\n"
        << "相对路径以仓库根目录为基准（自动向上查找 include/common/types.h）。\n\n"
        << "输入/输出:\n"
        << "  --video PATH             输入视频（默认 asset/2.mp4）\n"
        << "  --detections PATH        检测 CSV，列: frame,x1,y1,x2,y2,conf,cls_id\n"
        << "  --output PATH            输出视频（默认 oc_sort_pc/out/ocsort_result.mp4）\n"
        << "  --summary PATH           汇总 JSON（默认 oc_sort_pc/out/summary.json）\n"
        << "  --no-video               不保存输出视频\n"
        << "  --no-summary             不保存汇总 JSON\n"
        << "  --no-save                不保存视频和汇总 JSON\n\n"
        << "OC-SORT 参数:\n"
        << "  --det-thresh F           高分门限，默认 0.45\n"
        << "  --iou-threshold F        关联阈值，默认 0.20\n"
        << "  --max-age N              最大失联保留帧数，默认 45\n"
        << "  --min-hits N             成熟轨迹最小命中数，默认 3\n"
        << "  --delta-t N              OCM 回溯帧数，默认 3\n"
        << "  --inertia F              OCM 方向权重，默认 0.15\n"
        << "  --asso METRIC            iou/giou/diou/ciou/ct_dist，默认 iou\n"
        << "  --low-conf F             BYTE 低分下限，默认 0.10\n"
        << "  --no-byte                关闭 BYTE 双阈值\n\n"
        << "锁定状态机:\n"
        << "  --max-lost N             COASTING 最大等待帧数，默认 15\n"
        << "  --trail-length N         轨迹尾迹长度，默认 30\n"
        << "  --lock-selection MODE    center 或 area，默认 center\n\n"
        << "输入适配与可视化:\n"
        << "  --conf-threshold F       本工具接收检测的最低分，默认 0.10\n"
        << "  --target-class N         目标类别，-1 表示全部，默认 0\n"
        << "  --no-preview             关闭预览窗口（WSL 无显示环境自动关闭）\n"
        << "  --hide-detections        不绘制原始检测框\n"
        << "  --hide-unlocked          不绘制未锁定的其他轨迹\n"
        << "  --max-frames N           最多处理 N 帧，0 表示全部，默认 0\n"
        << "  --progress-every N       每 N 帧打印进度，0 表示关闭，默认 100\n"
        << "  --display-wait-ms N      预览播放时每帧等待毫秒数，默认 1\n"
        << "  --window-name NAME       预览窗口标题\n"
        << "  --codec FOURCC           输出视频编码，默认 mp4v\n"
        << "  --help                   显示本帮助\n\n"
        << "YOLO 上游配置要求（本工具无法替代）:\n"
        << "  主工程 YoloDetectorConfig.conf_threshold 必须为 "
        << ocsort_pc::kUpstreamYoloConfThreshold
        << "，\n"
        << "  nms_threshold 必须为 "
        << ocsort_pc::kUpstreamYoloNmsIouThreshold
        << "；离线 CSV 必须由相同配置的 YOLO 生成。\n"
        << "预览按键: Space=暂停/暂停时单帧步进, P=继续播放, Q/Esc=退出。\n";
}

std::string RequireValue(int& index, int argc, char** argv,
                         const std::string& option) {
    if (index + 1 >= argc) {
        throw std::invalid_argument(option + " 缺少参数");
    }
    ++index;
    return argv[index];
}

double ParseDoubleArgument(const std::string& text,
                           const std::string& option) {
    try {
        size_t consumed = 0;
        const double value = std::stod(text, &consumed);
        if (consumed != text.size() || !std::isfinite(value)) {
            throw std::invalid_argument(option + " 需要有限数值: " + text);
        }
        return value;
    } catch (const std::invalid_argument&) {
        throw std::invalid_argument(option + " 需要有限数值: " + text);
    } catch (const std::out_of_range&) {
        throw std::invalid_argument(option + " 数值越界: " + text);
    }
}

int ParseIntArgument(const std::string& text, const std::string& option) {
    try {
        size_t consumed = 0;
        const int value = std::stoi(text, &consumed);
        if (consumed != text.size()) {
            throw std::invalid_argument(option + " 需要整数: " + text);
        }
        return value;
    } catch (const std::invalid_argument&) {
        throw std::invalid_argument(option + " 需要整数: " + text);
    } catch (const std::out_of_range&) {
        throw std::invalid_argument(option + " 整数越界: " + text);
    }
}

struct ParsedCommandLine {
    PcTestConfig config;
    bool show_help = false;
};

ParsedCommandLine ParseCommandLine(int argc, char** argv) {
    ParsedCommandLine parsed;
    PcTestConfig& config = parsed.config;
    for (int i = 1; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "--help" || option == "-h") {
            parsed.show_help = true;
            return parsed;
        } else if (option == "--video") {
            config.video_path =
                RequireValue(i, argc, argv, option);
        } else if (option == "--detections") {
            config.detection_csv_path =
                RequireValue(i, argc, argv, option);
        } else if (option == "--output") {
            config.output_video_path =
                RequireValue(i, argc, argv, option);
        } else if (option == "--summary") {
            config.summary_json_path =
                RequireValue(i, argc, argv, option);
        } else if (option == "--no-video") {
            config.save_video = false;
        } else if (option == "--no-summary") {
            config.save_summary_json = false;
        } else if (option == "--no-save") {
            config.save_video = false;
            config.save_summary_json = false;
        } else if (option == "--det-thresh") {
            config.ocsort.det_thresh = ParseDoubleArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--iou-threshold") {
            config.ocsort.iou_threshold = ParseDoubleArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--max-age") {
            config.ocsort.max_age = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--min-hits") {
            config.ocsort.min_hits = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--delta-t") {
            config.ocsort.delta_t = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--inertia") {
            config.ocsort.inertia = ParseDoubleArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--asso") {
            config.ocsort.asso_metric = ocsort_pc::ParseAssociationMetric(
                RequireValue(i, argc, argv, option));
        } else if (option == "--low-conf") {
            config.ocsort.low_det_thresh = ParseDoubleArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--no-byte") {
            config.ocsort.use_byte = false;
        } else if (option == "--max-lost") {
            config.lock.max_lost_frames = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--trail-length") {
            config.lock.trail_length = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--lock-selection") {
            config.lock.selection = ocsort_pc::ParseLockSelection(
                RequireValue(i, argc, argv, option));
        } else if (option == "--conf-threshold") {
            config.yolo_conf_threshold = ParseDoubleArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--target-class") {
            config.target_class_id = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--no-preview") {
            config.show_window = false;
        } else if (option == "--hide-detections") {
            config.draw_raw_detections = false;
        } else if (option == "--hide-unlocked") {
            config.show_unlocked_tracks = false;
        } else if (option == "--max-frames") {
            config.max_frames = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--progress-every") {
            config.progress_every = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--display-wait-ms") {
            config.display_wait_ms = ParseIntArgument(
                RequireValue(i, argc, argv, option), option);
        } else if (option == "--window-name") {
            config.window_name =
                RequireValue(i, argc, argv, option);
        } else if (option == "--codec") {
            config.video_codec =
                RequireValue(i, argc, argv, option);
        } else {
            throw std::invalid_argument(
                "未知参数: " + option + "（使用 --help 查看用法）");
        }
    }
    return parsed;
}

std::filesystem::path FindRepoRoot(const char* argv0) {
    std::vector<std::filesystem::path> starts;
    std::error_code error;
    const std::filesystem::path current =
        std::filesystem::current_path(error);
    if (!error) {
        starts.push_back(current);
    }
    if (argv0 != nullptr) {
        error.clear();
        std::filesystem::path executable(argv0);
        executable = std::filesystem::absolute(executable, error);
        if (!error) {
            executable =
                std::filesystem::weakly_canonical(executable, error);
            if (!error) {
                starts.push_back(executable.parent_path());
            }
        }
    }
    for (const auto& start : starts) {
        std::filesystem::path candidate = start;
        while (true) {
            error.clear();
            const bool has_types = std::filesystem::is_regular_file(
                candidate / "include" / "common" / "types.h", error);
            error.clear();
            const bool has_probe = std::filesystem::is_directory(
                candidate / "oc_sort_probe", error);
            if (has_types && has_probe) {
                return candidate;
            }
            const std::filesystem::path parent = candidate.parent_path();
            if (parent.empty() || parent == candidate) {
                break;
            }
            candidate = parent;
        }
    }
    return current;
}

std::string ResolvePath(const std::string& value,
                        const std::filesystem::path& repo_root) {
    std::filesystem::path path(value);
    if (!path.is_absolute()) {
        path = repo_root / path;
    }
    return path.lexically_normal().string();
}

void ResolveConfigPaths(PcTestConfig& config,
                        const std::filesystem::path& repo_root) {
    config.video_path = ResolvePath(config.video_path, repo_root);
    config.detection_csv_path =
        ResolvePath(config.detection_csv_path, repo_root);
    config.output_video_path =
        ResolvePath(config.output_video_path, repo_root);
    config.summary_json_path =
        ResolvePath(config.summary_json_path, repo_root);
}

bool IsSamePath(const std::string& first, const std::string& second) {
    std::error_code first_error;
    std::error_code second_error;
    const std::filesystem::path first_path =
        std::filesystem::weakly_canonical(
            std::filesystem::path(first), first_error);
    const std::filesystem::path second_path =
        std::filesystem::weakly_canonical(
            std::filesystem::path(second), second_error);
    if (first_error || second_error) {
        return std::filesystem::path(first).lexically_normal() ==
               std::filesystem::path(second).lexically_normal();
    }
    return first_path == second_path;
}

void ValidateInputFiles(const PcTestConfig& config) {
    if (!std::filesystem::is_regular_file(config.video_path)) {
        throw std::runtime_error("找不到输入视频: " + config.video_path);
    }
    if (!std::filesystem::is_regular_file(config.detection_csv_path)) {
        throw std::runtime_error("找不到检测 CSV: " +
                                 config.detection_csv_path);
    }
    if (config.save_video) {
        if (IsSamePath(config.output_video_path, config.video_path)) {
            throw std::invalid_argument(
                "output_video_path 不能与输入视频相同，避免覆盖源视频");
        }
        if (IsSamePath(config.output_video_path,
                       config.detection_csv_path)) {
            throw std::invalid_argument(
                "output_video_path 不能与检测 CSV 相同");
        }
    }
    if (config.save_summary_json &&
        IsSamePath(config.summary_json_path, config.video_path)) {
        throw std::invalid_argument(
            "summary_json_path 不能与输入视频相同");
    }
    if (config.save_summary_json &&
        IsSamePath(config.summary_json_path, config.detection_csv_path)) {
        throw std::invalid_argument(
            "summary_json_path 不能与检测 CSV 相同");
    }
    if (config.save_video && config.save_summary_json &&
        IsSamePath(config.output_video_path, config.summary_json_path)) {
        throw std::invalid_argument(
            "output_video_path 不能与 summary_json_path 相同");
    }
}

bool HasDisplay() {
#if defined(_WIN32) || defined(__APPLE__)
    return true;
#else
    const char* display = std::getenv("DISPLAY");
    const char* wayland_display = std::getenv("WAYLAND_DISPLAY");
    return (display != nullptr && display[0] != '\0') ||
           (wayland_display != nullptr && wayland_display[0] != '\0');
#endif
}

int QueryWindowVisibility(const std::string& window_name) {
    try {
        return cv::getWindowProperty(window_name, cv::WND_PROP_VISIBLE);
    } catch (const cv::Exception&) {
        return -1;
    }
}

// WSLg/GTK 等后端在窗口刚创建时可能返回 -1（未知）或短暂的 0；
// 只有窗口至少可见过一次后，才把 0 当作“用户关闭窗口”。
class WindowLifecycle {
public:
    bool Lost(const std::string& window_name) {
        const int visible = QueryWindowVisibility(window_name);
        if (visible > 0) {
            seen_visible_ = true;
        }
        return seen_visible_ && visible == 0;
    }

private:
    bool seen_visible_ = false;
};

class PreviewGuard {
public:
    explicit PreviewGuard(bool enabled) : enabled_(enabled) {}
    ~PreviewGuard() {
        if (enabled_) {
            try {
                cv::destroyAllWindows();
                cv::waitKey(1);
            } catch (const cv::Exception&) {
                // 窗口后端已退出时忽略清理异常。
            }
        }
    }
    PreviewGuard(const PreviewGuard&) = delete;
    PreviewGuard& operator=(const PreviewGuard&) = delete;

private:
    bool enabled_;
};

void PrintStartupInfo(const PcTestConfig& config, int declared_frames,
                      int declared_max_csv_frame) {
    std::cout << std::string(72, '=') << "\n"
              << "OC-SORT PC 端追踪测试（不执行 YOLO 推理）\n"
              << std::string(72, '-') << "\n";
    std::cout << "视频: " << config.video_path << "\n";
    std::cout << "检测 CSV: " << config.detection_csv_path
              << "（最大帧号: " << declared_max_csv_frame << "）\n";
    if (declared_frames > 0) {
        std::cout << "视频声明帧数: " << declared_frames << "\n";
    }
    std::cout << "目标类别: id=" << config.target_class_id
              << "，YOLO 输入下限 conf>=" << config.yolo_conf_threshold
              << "\n";
    std::cout << "OC-SORT: det_thresh=" << config.ocsort.det_thresh
              << ", iou_threshold=" << config.ocsort.iou_threshold
              << ", max_age=" << config.ocsort.max_age
              << ", min_hits=" << config.ocsort.min_hits
              << ", delta_t=" << config.ocsort.delta_t
              << ", inertia=" << config.ocsort.inertia
              << ", use_byte="
              << (config.ocsort.use_byte ? "true" : "false")
              << ", low_conf_threshold=" << config.ocsort.low_det_thresh
              << ", asso_func="
              << ocsort_pc::AssociationMetricToString(
                     config.ocsort.asso_metric)
              << "\n";
    std::cout << "锁定状态机: max_lost_frames=" << config.lock.max_lost_frames
              << ", trail_length=" << config.lock.trail_length
              << ", lock_selection="
              << ocsort_pc::LockSelectionToString(config.lock.selection)
              << "\n";
    std::cout << "YOLO 上游要求: conf="
              << ocsort_pc::kUpstreamYoloConfThreshold
              << ", NMS iou="
              << ocsort_pc::kUpstreamYoloNmsIouThreshold
              << "（主工程 YoloDetector 配置；本工具只接收输出）\n";
    if (!config.ocsort.use_byte) {
        std::cout << "警告: use_byte=false，低分框不会参与二次关联。\n";
    }
    if (config.ocsort.low_det_thresh > config.yolo_conf_threshold) {
        std::cout << "提示: low_conf_threshold 大于 YOLO 输入下限，"
                  << "[conf_threshold, low_conf_threshold) 的框会被 OC-SORT 忽略。\n";
    } else if (config.ocsort.low_det_thresh <
               config.yolo_conf_threshold) {
        std::cout << "提示: low_conf_threshold 小于 YOLO 输入下限，"
                  << "实际最低分检测从 conf_threshold 开始。\n";
    }
    if (config.ocsort.det_thresh <= config.yolo_conf_threshold) {
        std::cout << "提示: det_thresh 不大于 YOLO 输入下限，"
                  << "低分 BYTE 区间将为空。\n";
    }
    if (config.lock.max_lost_frames > config.ocsort.max_age) {
        std::cout << "提示: max_lost_frames 大于 OC-SORT max_age，"
                  << "锁定状态仍在等待时轨迹可能已被 OC-SORT 删除，"
                  << "无法继续画预测框。\n";
    }
    if (declared_frames > 0 &&
        declared_max_csv_frame >= declared_frames) {
        std::cout << "警告: CSV 最大帧号 " << declared_max_csv_frame
                  << " 超出视频声明帧数 " << declared_frames
                  << "，超出部分不会处理。\n";
    }
    if (config.show_window) {
        std::cout << "预览按键: Space=暂停/暂停时单帧步进, P=继续播放, "
                     "Q/Esc=退出\n";
    } else {
        std::cout << "预览窗口: 关闭\n";
    }
    std::cout << std::string(72, '=') << "\n" << std::flush;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        ParsedCommandLine parsed = ParseCommandLine(argc, argv);
        if (parsed.show_help) {
            PrintUsage(std::cout);
            return 0;
        }
        PcTestConfig config = parsed.config;

        const std::filesystem::path repo_root = FindRepoRoot(
            argc > 0 ? argv[0] : nullptr);
        ocsort_pc::ValidatePcTestConfig(config);
        ResolveConfigPaths(config, repo_root);
        ValidateInputFiles(config);

        if (config.show_window && !HasDisplay()) {
            std::cout << "未检测到 DISPLAY/WAYLAND_DISPLAY，自动关闭预览窗口。\n";
            config.show_window = false;
        }

        ocsort_pc::DetectionCsvSource csv_source(config.detection_csv_path);
        ocsort_pc::OcSortSession session(
            ocsort_pc::MakeSessionConfig(config));

        cv::VideoCapture capture(config.video_path);
        if (!capture.isOpened()) {
            throw std::runtime_error("无法打开视频: " + config.video_path);
        }
        double fps = capture.get(cv::CAP_PROP_FPS);
        if (!std::isfinite(fps) || fps <= 0.0) {
            fps = 30.0;
        }
        double declared_frames_value =
            capture.get(cv::CAP_PROP_FRAME_COUNT);
        int declared_frames = 0;
        if (std::isfinite(declared_frames_value) &&
            declared_frames_value > 0.0) {
            declared_frames =
                static_cast<int>(declared_frames_value);
        }

        PrintStartupInfo(config, declared_frames,
                         csv_source.MaxFrameIndex());

        ocsort_pc::OverlayConfig overlay_config;
        overlay_config.det_thresh = config.ocsort.det_thresh;
        overlay_config.low_det_thresh = config.ocsort.low_det_thresh;
        overlay_config.draw_raw_detections = config.draw_raw_detections;
        overlay_config.show_unlocked_tracks =
            config.show_unlocked_tracks;

        ocsort_pc::RunMetrics metrics;
        ocsort_pc::VideoReport video;
        video.declared_frames = declared_frames;
        video.fps = fps;

        cv::VideoWriter writer;
        int frame_index = 0;
        bool paused = false;
        bool step_once = false;
        bool pause_banner_shown = false;
        cv::Mat last_display;
        PreviewGuard preview_guard(config.show_window);
        WindowLifecycle window_lifecycle;
        const auto loop_start = std::chrono::steady_clock::now();

        while (true) {
            if (config.show_window && paused && !step_once) {
                if (!pause_banner_shown && !last_display.empty()) {
                    cv::imshow(config.window_name,
                               ocsort_pc::DrawPauseBanner(last_display));
                    pause_banner_shown = true;
                }
                const int key = cv::waitKey(30) & 0xFF;
                if (window_lifecycle.Lost(config.window_name)) {
                    video.aborted_by_user = true;
                    break;
                }
                if (key == 'q' || key == 'Q' || key == 27) {
                    video.aborted_by_user = true;
                    break;
                }
                if (key == 32 || key == 'n' || key == 'N') {
                    step_once = true;
                    pause_banner_shown = false;
                } else if (key == 'p' || key == 'P') {
                    paused = false;
                    pause_banner_shown = false;
                }
                continue;
            }
            step_once = false;

            cv::Mat frame;
            if (!capture.read(frame) || frame.empty()) {
                video.video_completed = true;
                break;
            }

            const auto observation = csv_source.ObservationForFrame(
                frame_index, frame.cols, frame.rows);
            ocsort_pc::FrameResult result = session.Process(observation);
            metrics.AddFrame(result);

            cv::Mat annotated;
            if (config.save_video || config.show_window) {
                annotated = ocsort_pc::DrawOverlay(
                    frame, result, frame_index, overlay_config);
            } else {
                annotated = frame;
            }

            if (config.save_video) {
                if (!writer.isOpened()) {
                    const std::filesystem::path output_path(
                        config.output_video_path);
                    if (output_path.has_parent_path()) {
                        std::error_code directory_error;
                        std::filesystem::create_directories(
                            output_path.parent_path(), directory_error);
                        if (directory_error) {
                            throw std::runtime_error(
                                "无法创建输出视频目录: " +
                                output_path.parent_path().string() + ": " +
                                directory_error.message());
                        }
                    }
                    const std::string& codec = config.video_codec;
                    const int fourcc = cv::VideoWriter::fourcc(
                        codec[0], codec[1], codec[2], codec[3]);
                    writer.open(config.output_video_path, fourcc, fps,
                                annotated.size(), true);
                    if (!writer.isOpened()) {
                        throw std::runtime_error(
                            "无法创建输出视频: " +
                            config.output_video_path +
                            "（codec=" + codec +
                            "）；可尝试 --codec mp4v 或检查路径/编码支持");
                    }
                    std::cout << "开始写入视频: "
                              << config.output_video_path << "（"
                              << std::fixed << std::setprecision(3) << fps
                              << " fps）\n"
                              << std::flush;
                }
                writer.write(annotated);
            }

            ++frame_index;
            if (config.show_window) {
                last_display = annotated;
                const cv::Mat display =
                    paused ? ocsort_pc::DrawPauseBanner(annotated)
                           : annotated;
                cv::imshow(config.window_name, display);
                pause_banner_shown = paused;
                const int key =
                    cv::waitKey(config.display_wait_ms) & 0xFF;
                if (window_lifecycle.Lost(config.window_name)) {
                    video.aborted_by_user = true;
                    break;
                }
                if (key == 'q' || key == 'Q' || key == 27) {
                    video.aborted_by_user = true;
                    break;
                }
                if (key == 32) {
                    paused = true;
                    pause_banner_shown = false;
                } else if (key == 'p' || key == 'P') {
                    paused = false;
                    pause_banner_shown = false;
                }
            }

            if (config.progress_every > 0 &&
                frame_index % config.progress_every == 0) {
                std::cout << "[frame " << frame_index
                          << "] det_frames="
                          << metrics.frames_with_detections
                          << ", state="
                          << ocsort_pc::LockStateToString(result.state)
                          << ", locked_id="
                          << result.locked_id.value_or(-1)
                          << ", ocsort_avg=" << std::fixed
                          << std::setprecision(3)
                          << metrics.OcSortMeanMs() << "ms"
                          << std::endl;
            }

            if (config.max_frames > 0 &&
                frame_index >= config.max_frames) {
                video.stopped_by_max_frames = true;
                break;
            }
        }

        capture.release();
        if (writer.isOpened()) {
            writer.release();
        }

        const auto loop_end = std::chrono::steady_clock::now();
        metrics.elapsed_seconds =
            std::chrono::duration<double>(loop_end - loop_start).count();

        if (frame_index == 0) {
            std::cerr << "未处理任何帧，无法生成统计。\n";
            return 1;
        }

        if (config.save_summary_json) {
            ocsort_pc::WriteSummaryJson(
                config.summary_json_path, config, metrics, session.Lock(),
                video);
        }
        ocsort_pc::PrintReport(config, metrics, session.Lock(), video,
                               std::cout);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "错误: " << error.what() << "\n";
        return 1;
    } catch (...) {
        std::cerr << "错误: 未知识别的异常\n";
        return 1;
    }
}
