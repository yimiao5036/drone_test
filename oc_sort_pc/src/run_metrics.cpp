#include "ocsort_pc/run_metrics.h"

#include <algorithm>

namespace ocsort_pc {

void RunMetrics::AddFrame(const FrameResult& result) {
    ++processed_frames;
    if (!result.detections.empty()) {
        ++frames_with_detections;
    }
    detections_total +=
        static_cast<long long>(result.detections.size());

    const int state_index = static_cast<int>(result.state);
    if (state_index >= 0 && state_index < kLockStateCount) {
        ++state_frames[static_cast<size_t>(state_index)];
    }

    oc_sort_sum_ms += result.oc_sort_ms;
    oc_sort_max_ms = std::max(oc_sort_max_ms, result.oc_sort_ms);

    if (result.yolo_ms.has_value()) {
        ++yolo_timed_frames;
        yolo_sum_ms += *result.yolo_ms;
        yolo_max_ms = std::max(yolo_max_ms, *result.yolo_ms);
    }
}

double RunMetrics::OcSortMeanMs() const {
    return processed_frames > 0
               ? oc_sort_sum_ms / static_cast<double>(processed_frames)
               : 0.0;
}

double RunMetrics::YoloMeanMs() const {
    return yolo_timed_frames > 0
               ? yolo_sum_ms / static_cast<double>(yolo_timed_frames)
               : 0.0;
}

}  // namespace ocsort_pc
