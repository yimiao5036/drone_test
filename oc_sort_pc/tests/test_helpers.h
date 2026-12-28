#pragma once

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

#include "common/types.h"
#include "ocsort_pc/ocsort.h"

namespace ocsort_pc_test {

inline ocsort_pc::Box MakeBox(double x1, double y1, double x2, double y2) {
    return ocsort_pc::Box{x1, y1, x2, y2};
}

inline ocsort_pc::Detection MakeDetection(double x1, double y1, double x2,
                                          double y2, double confidence = 0.8,
                                          int class_id = 0) {
    ocsort_pc::Detection detection;
    detection.x1 = x1;
    detection.y1 = y1;
    detection.x2 = x2;
    detection.y2 = y2;
    detection.conf = confidence;
    detection.cls_id = class_id;
    return detection;
}

inline drone::common::VisualDetectionBox MakeVisualDetection(
    double x1, double y1, double x2, double y2, double confidence = 0.8,
    int class_id = 0) {
    drone::common::VisualDetectionBox box;
    box.class_id = static_cast<uint32_t>(class_id);
    box.confidence = static_cast<float>(confidence);
    box.x1 = static_cast<float>(x1);
    box.y1 = static_cast<float>(y1);
    box.x2 = static_cast<float>(x2);
    box.y2 = static_cast<float>(y2);
    return box;
}

inline drone::common::VisualTargetObservation MakeObservation(
    int frame_index, int width, int height,
    std::vector<drone::common::VisualDetectionBox> boxes,
    float inference_time_ms = 0.0f) {
    drone::common::VisualTargetObservation observation;
    observation.frame_sequence = static_cast<uint64_t>(frame_index);
    observation.frame_width = static_cast<uint32_t>(width);
    observation.frame_height = static_cast<uint32_t>(height);
    observation.detected = !boxes.empty();
    observation.candidate_count = static_cast<uint32_t>(boxes.size());
    observation.inference_time_ms = inference_time_ms;
    observation.detections = std::move(boxes);
    const drone::common::VisualDetectionBox* primary = nullptr;
    for (const drone::common::VisualDetectionBox& box :
         observation.detections) {
        if (primary == nullptr || box.confidence > primary->confidence) {
            primary = &box;
        }
    }
    if (primary != nullptr) {
        observation.class_id = primary->class_id;
        observation.confidence = primary->confidence;
        observation.bbox_x = primary->x1;
        observation.bbox_y = primary->y1;
        observation.bbox_w = primary->x2 - primary->x1;
        observation.bbox_h = primary->y2 - primary->y1;
        observation.center_pixel_x = 0.5f * (primary->x1 + primary->x2);
        observation.center_pixel_y = 0.5f * (primary->y1 + primary->y2);
    }
    return observation;
}

inline ocsort_pc::TrackOutput MakeTrack(int id, const ocsort_pc::Box& box) {
    return ocsort_pc::TrackOutput{id, box};
}

inline ocsort_pc::TrackSnapshot MakeSnapshot(int id,
                                             const ocsort_pc::Box& box,
                                             const ocsort_pc::Box& state_box,
                                             bool mature = true,
                                             double score = 0.9) {
    ocsort_pc::TrackSnapshot snapshot;
    snapshot.id = id;
    snapshot.box = box;
    snapshot.state_box = state_box;
    snapshot.last_box = box;
    snapshot.score = score;
    snapshot.mature = mature;
    snapshot.predicted = !mature;
    return snapshot;
}

}  // namespace ocsort_pc_test
