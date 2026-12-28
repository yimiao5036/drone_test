#pragma once

// 离线检测 CSV 回放源。
//
// 文件格式与 oc_sort_probe/scripts/infer_video.py 输出一致：
//   frame,x1,y1,x2,y2,conf,cls_id
// 该文件只存逐帧检测结果，不包含 YOLO 推理耗时；回放时构造与主工程
// YoloDetector 输出同类型的 VisualTargetObservation，再走同一条适配/跟踪路径。

#include <string>
#include <unordered_map>
#include <vector>

#include "common/types.h"

namespace ocsort_pc {

class DetectionCsvSource {
public:
    explicit DetectionCsvSource(const std::string& path);

    /// 为指定视频帧构造 observation；没有检测行的帧返回空检测。
    drone::common::VisualTargetObservation ObservationForFrame(
        int frame_index, int frame_width, int frame_height) const;

    int MaxFrameIndex() const { return max_frame_index_; }
    int RowCount() const { return row_count_; }
    bool HasFrame(int frame_index) const;

private:
    std::unordered_map<int,
                       std::vector<drone::common::VisualDetectionBox>>
        detections_by_frame_;
    int max_frame_index_ = -1;
    int row_count_ = 0;
};

}  // namespace ocsort_pc
