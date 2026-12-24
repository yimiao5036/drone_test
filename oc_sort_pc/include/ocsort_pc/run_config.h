#pragma once

// PC 端 OC-SORT 离线测试的集中配置。
//
// 本子工程不执行 YOLO 推理：在线接入时消费主工程 YoloDetector 输出的
// drone::common::VisualTargetObservation；离线测试时用 DetectionCsvSource
// 构造同样类型的 observation。这里的 yolo_conf_threshold 是本工具接收
// 检测时的第二道下限，应与主工程 YOLO 推理的 conf_threshold 保持一致。

#include <string>

#include "ocsort_pc/lock_state_machine.h"
#include "ocsort_pc/ocsort.h"
#include "ocsort_pc/tracking_session.h"

namespace ocsort_pc {

// 上游 YOLO 推理的推荐配置（本工具不执行推理，只用于启动提示/报告留档）。
// 离线 CSV 也必须由相同配置的 YOLO 推理生成，否则低分框/BYTE 行为不可复现。
inline constexpr double kUpstreamYoloConfThreshold = 0.10;
inline constexpr double kUpstreamYoloNmsIouThreshold = 0.45;

/// 所有可调参数集中在这里；相对路径以仓库根目录为基准。
struct PcTestConfig {
    // ---- 路径 ----
    std::string video_path = "asset/2.mp4";
    std::string detection_csv_path =
        "oc_sort_probe/out/real2_conf010_byte/detections.csv";
    std::string output_video_path = "oc_sort_pc/out/ocsort_result.mp4";
    std::string summary_json_path = "oc_sort_pc/out/summary.json";

    // ---- 输入适配（YOLO 推理由主工程负责，这里只做过滤/转换） ----
    int target_class_id = 0;          ///< -1 表示不按类别过滤
    double yolo_conf_threshold = 0.10;  ///< 与主工程 YOLO conf 保持一致

    // ---- OC-SORT（默认按需求给定的初始值） ----
    // 只有 >= det_thresh 的高分框可新建轨迹；BYTE 低分框只给已有轨迹续命。
    OcSortConfig ocsort;

    // ---- 单目标锁定状态机 ----
    LockStateMachineConfig lock;

    // ---- 预览、保存与统计 ----
    bool show_window = true;
    bool save_video = true;
    bool save_summary_json = true;
    std::string window_name = "OC-SORT PC";
    std::string video_codec = "mp4v";
    bool show_unlocked_tracks = true;
    bool draw_raw_detections = true;
    int max_frames = 0;        ///< 0 表示处理全部帧
    int progress_every = 100;  ///< 0 表示不打印进度
    int display_wait_ms = 1;   ///< 预览播放时每帧等待时间
};

/// 由集中配置生成主工程观测 → OC-SORT → 锁定状态机的会话配置。
TrackingSessionConfig MakeSessionConfig(const PcTestConfig& config);

/// 在加载视频/CSV 前检查明显不合法的参数，不检查文件是否存在。
void ValidatePcTestConfig(const PcTestConfig& config);

}  // namespace ocsort_pc
