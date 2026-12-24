#include "ocsort_pc/tracking_session.h"

#include <chrono>
#include <cmath>

namespace ocsort_pc {

OcSortSession::OcSortSession(TrackingSessionConfig config)
    : config_(config),
      tracker_(config_.ocsort),
      lock_(config_.lock) {}

void OcSortSession::Reset() {
    tracker_.Reset();
    lock_.Reset();
}

FrameResult OcSortSession::Process(
    const drone::common::VisualTargetObservation& observation) {
    const std::vector<Detection> detections =
        AdaptYoloObservation(observation, config_.adapter);

    const auto start = std::chrono::steady_clock::now();
    const std::vector<TrackOutput> tracks = tracker_.Update(detections);
    const auto end = std::chrono::steady_clock::now();

    const std::vector<TrackSnapshot>& snapshots = tracker_.Snapshots();
    const LockState state =
        lock_.Update(tracks, snapshots,
                     static_cast<int>(observation.frame_width),
                     static_cast<int>(observation.frame_height));

    FrameResult result;
    result.detections = detections;
    result.tracks = tracks;
    result.snapshots = snapshots;
    result.state = state;
    result.locked_id = lock_.LockedId();
    result.lost_frames = lock_.LostFrames();
    result.coast_box = lock_.CoastBox();
    result.trail.assign(lock_.Trail().begin(), lock_.Trail().end());
    result.oc_sort_ms =
        std::chrono::duration<double, std::milli>(end - start).count();
    if (std::isfinite(observation.inference_time_ms) &&
        observation.inference_time_ms > 0.0f) {
        result.yolo_ms =
            static_cast<double>(observation.inference_time_ms);
    }
    result.frame_sequence = observation.frame_sequence;
    result.frame_width = static_cast<int>(observation.frame_width);
    result.frame_height = static_cast<int>(observation.frame_height);
    return result;
}

}  // namespace ocsort_pc
