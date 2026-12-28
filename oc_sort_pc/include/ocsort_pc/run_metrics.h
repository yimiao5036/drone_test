#pragma once

// 离线测试的帧级统计累积器（不依赖 OpenCV）。

#include <array>
#include <optional>

#include "ocsort_pc/tracking_session.h"

namespace ocsort_pc {

struct RunMetrics {
    int processed_frames = 0;
    int frames_with_detections = 0;
    long long detections_total = 0;
    /// 下标与 LockState 枚举一致：SEARCHING=0、LOCKED=1、COASTING=2。
    std::array<int, kLockStateCount> state_frames{};
    double oc_sort_sum_ms = 0.0;
    double oc_sort_max_ms = 0.0;
    int yolo_timed_frames = 0;
    double yolo_sum_ms = 0.0;
    double yolo_max_ms = 0.0;
    double elapsed_seconds = 0.0;

    /// 累加一帧处理结果；没有检测的帧也必须调用（与跟踪器更新口径一致）。
    void AddFrame(const FrameResult& result);

    double OcSortMeanMs() const;
    double YoloMeanMs() const;
    bool HasYoloTiming() const { return yolo_timed_frames > 0; }
};

struct VideoReport {
    int declared_frames = 0;
    double fps = 0.0;
    bool video_completed = false;
    bool aborted_by_user = false;
    bool stopped_by_max_frames = false;
};

}  // namespace ocsort_pc
