#include <gtest/gtest.h>

#include "ocsort_pc/run_metrics.h"

namespace ocsort_pc {
namespace {

FrameResult MakeResult(LockState state, double oc_sort_ms,
                       int detection_count,
                       std::optional<double> yolo_ms = std::nullopt) {
    FrameResult result;
    result.state = state;
    result.oc_sort_ms = oc_sort_ms;
    result.yolo_ms = yolo_ms;
    result.detections.resize(static_cast<size_t>(detection_count));
    return result;
}

TEST(RunMetricsTest, EmptyMetricsAreZero) {
    RunMetrics metrics;
    EXPECT_EQ(metrics.processed_frames, 0);
    EXPECT_EQ(metrics.frames_with_detections, 0);
    EXPECT_DOUBLE_EQ(metrics.OcSortMeanMs(), 0.0);
    EXPECT_DOUBLE_EQ(metrics.YoloMeanMs(), 0.0);
    EXPECT_FALSE(metrics.HasYoloTiming());
}

TEST(RunMetricsTest, AccumulatesFramesStatesAndTimings) {
    RunMetrics metrics;
    metrics.AddFrame(MakeResult(LockState::kLocked, 1.0, 2));
    metrics.AddFrame(MakeResult(LockState::kCoasting, 3.0, 0, 2.0));
    metrics.AddFrame(MakeResult(LockState::kSearching, 2.0, 1, 4.0));
    metrics.elapsed_seconds = 1.5;

    EXPECT_EQ(metrics.processed_frames, 3);
    EXPECT_EQ(metrics.frames_with_detections, 2);
    EXPECT_EQ(metrics.detections_total, 3);
    EXPECT_EQ(metrics.state_frames[0], 1);
    EXPECT_EQ(metrics.state_frames[1], 1);
    EXPECT_EQ(metrics.state_frames[2], 1);
    EXPECT_DOUBLE_EQ(metrics.OcSortMeanMs(), 2.0);
    EXPECT_DOUBLE_EQ(metrics.oc_sort_max_ms, 3.0);
    EXPECT_EQ(metrics.yolo_timed_frames, 2);
    EXPECT_DOUBLE_EQ(metrics.YoloMeanMs(), 3.0);
    EXPECT_DOUBLE_EQ(metrics.yolo_max_ms, 4.0);
    EXPECT_DOUBLE_EQ(metrics.elapsed_seconds, 1.5);
}

TEST(RunMetricsTest, EmptyDetectionFramesStillCountAsProcessed) {
    RunMetrics metrics;
    metrics.AddFrame(MakeResult(LockState::kSearching, 0.25, 0));
    EXPECT_EQ(metrics.processed_frames, 1);
    EXPECT_EQ(metrics.frames_with_detections, 0);
    EXPECT_EQ(metrics.detections_total, 0);
    EXPECT_DOUBLE_EQ(metrics.OcSortMeanMs(), 0.25);
}

}  // namespace
}  // namespace ocsort_pc
