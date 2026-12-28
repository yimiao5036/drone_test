#include "perception/yolo_observation_adapter.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace drone::perception {

void YoloAdapterConfig::Validate() const {
    if (target_class_id < -1) {
        throw std::invalid_argument("adapter.target_class_id 必须 >= -1");
    }
    if (!std::isfinite(conf_threshold) || conf_threshold < 0.0 ||
        conf_threshold > 1.0) {
        throw std::invalid_argument("adapter.conf_threshold 必须在 [0, 1]");
    }
}

std::vector<OcSortDetection> ConvertYoloDetections(
    const std::vector<common::VisualDetectionBox>& boxes, int frame_width,
    int frame_height, const YoloAdapterConfig& config) {
    std::vector<OcSortDetection> detections;
    detections.reserve(boxes.size());
    for (const common::VisualDetectionBox& box : boxes) {
        if (config.target_class_id >= 0 &&
            box.class_id !=
                static_cast<uint32_t>(config.target_class_id)) {
            continue;
        }
        const double confidence = static_cast<double>(box.confidence);
        if (!std::isfinite(confidence) ||
            confidence < config.conf_threshold) {
            continue;
        }
        double x1 = static_cast<double>(box.x1);
        double y1 = static_cast<double>(box.y1);
        double x2 = static_cast<double>(box.x2);
        double y2 = static_cast<double>(box.y2);
        if (!std::isfinite(x1) || !std::isfinite(y1) ||
            !std::isfinite(x2) || !std::isfinite(y2)) {
            continue;
        }
        if (frame_width > 0 && frame_height > 0) {
            const double max_x = static_cast<double>(frame_width);
            const double max_y = static_cast<double>(frame_height);
            x1 = std::clamp(x1, 0.0, max_x);
            y1 = std::clamp(y1, 0.0, max_y);
            x2 = std::clamp(x2, 0.0, max_x);
            y2 = std::clamp(y2, 0.0, max_y);
        }
        if (!(x2 > x1) || !(y2 > y1)) {
            continue;
        }
        OcSortDetection detection;
        detection.x1 = x1;
        detection.y1 = y1;
        detection.x2 = x2;
        detection.y2 = y2;
        detection.conf = confidence;
        detection.cls_id = static_cast<int>(box.class_id);
        detections.push_back(detection);
    }

    // 按分数稳定降序排序，确保同分检测保持上游顺序。
    std::stable_sort(
        detections.begin(), detections.end(),
        [](const OcSortDetection& lhs, const OcSortDetection& rhs) {
            return lhs.conf > rhs.conf;
        });
    return detections;
}

std::vector<OcSortDetection> AdaptYoloObservation(
    const common::VisualTargetObservation& observation,
    const YoloAdapterConfig& config) {
    std::vector<common::VisualDetectionBox> boxes = observation.detections;
    if (boxes.empty() && observation.detected) {
        // 兼容只填了单目标字段的上游观测（历史单测等）。
        common::VisualDetectionBox box;
        box.class_id = observation.class_id;
        box.confidence = observation.confidence;
        box.x1 = observation.bbox_x;
        box.y1 = observation.bbox_y;
        box.x2 = observation.bbox_x + observation.bbox_w;
        box.y2 = observation.bbox_y + observation.bbox_h;
        if (!(observation.bbox_w > 0.0f &&
              observation.bbox_h > 0.0f)) {
            box.x1 = observation.center_pixel_x - 10.0f;
            box.y1 = observation.center_pixel_y - 10.0f;
            box.x2 = observation.center_pixel_x + 10.0f;
            box.y2 = observation.center_pixel_y + 10.0f;
        }
        boxes.push_back(box);
    }
    return ConvertYoloDetections(
        boxes, static_cast<int>(observation.frame_width),
        static_cast<int>(observation.frame_height), config);
}

}  // namespace drone::perception
