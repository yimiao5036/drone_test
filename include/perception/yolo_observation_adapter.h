#pragma once

// =============================================================================
// yolo_observation_adapter.h —— 主工程 YOLO 帧级观测 → OC-SORT 检测适配层
//
// 自 oc_sort_pc/include/ocsort_pc/yolo_observation_adapter.h 移植至主工程：
//   - 按 target_class_id（-1 表示全部类别）过滤；
//   - 图像边界 clamp，过滤非有限/退化框；
//   - 按置信度稳定降序排序；
//   - 置信度阈值不在此层重复过滤：YOLO 输出下限与 OC-SORT BYTE 低分带负责分层；
//   - 兼容仅填单目标字段（detections 为空且 detected=true）的历史单测输入。
// =============================================================================

#include <vector>

#include "common/types.h"
#include "perception/ocsort.h"

namespace drone::perception {

struct YoloAdapterConfig {
    /// 目标类别；-1 表示不按类别过滤。主工程无人机类别为 0。
    int target_class_id = 0;

    void Validate() const;
};

/// 把一帧主工程 VisualTargetObservation 转为 OC-SORT 检测列表。
std::vector<OcSortDetection> AdaptYoloObservation(
    const common::VisualTargetObservation& observation,
    const YoloAdapterConfig& config = YoloAdapterConfig{});

/// 直接转换一帧 VisualDetectionBox 列表。
std::vector<OcSortDetection> ConvertYoloDetections(
    const std::vector<common::VisualDetectionBox>& boxes,
    int frame_width, int frame_height,
    const YoloAdapterConfig& config = YoloAdapterConfig{});

}  // namespace drone::perception
