#pragma once

// 主工程 C++ YOLO → OC-SORT 检测输入适配层。
//
// 本子工程不实现 YOLO 推理，直接消费主工程 YoloDetector 发布的
// drone::common::VisualTargetObservation。适配规则与 Python 端
// extract_detections 对齐：
//   - 仅保留 TARGET_CLASS_ID（-1 表示全部类别）；
//   - 只保留 confidence >= conf_threshold 的检测；
//   - 图像边界 clamp，过滤非有限/退化框；
//   - 按置信度稳定降序排序。
// 若上游只填了单目标字段（detections 为空且 detected=true），沿用主工程
// VisualTargetMonitor 的兼容逻辑合成一个单框。

#include <vector>

#include "common/types.h"
#include "ocsort_pc/ocsort.h"

namespace ocsort_pc {

struct YoloAdapterConfig {
    /// 目标类别；-1 表示不按类别过滤。主工程无人机类别为 0。
    int target_class_id = 0;
    /// 与主工程 YOLO 推理时的 conf_threshold 对齐，默认 0.10。
    double conf_threshold = 0.10;
};

/// 把一帧主工程 VisualTargetObservation 的检测框转为本子工程检测列表。
std::vector<Detection> AdaptYoloObservation(
    const drone::common::VisualTargetObservation& observation,
    const YoloAdapterConfig& config = YoloAdapterConfig{});

/// 直接转换一帧的 VisualDetectionBox 列表（CSV 回放也复用此入口）。
std::vector<Detection> ConvertYoloDetections(
    const std::vector<drone::common::VisualDetectionBox>& boxes,
    int frame_width, int frame_height,
    const YoloAdapterConfig& config = YoloAdapterConfig{});

}  // namespace ocsort_pc
