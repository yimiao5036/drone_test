#include <gtest/gtest.h>

#include <vector>

#include "ocsort_pc/yolo_observation_adapter.h"
#include "test_helpers.h"

namespace ocsort_pc {
namespace {

using ocsort_pc_test::MakeObservation;
using ocsort_pc_test::MakeVisualDetection;

TEST(YoloObservationAdapterTest, FiltersClassConfidenceClampsAndSorts) {
    const std::vector<drone::common::VisualDetectionBox> boxes{
        MakeVisualDetection(10, 10, 30, 30, 0.5, 0),
        MakeVisualDetection(0, 0, 10, 10, 0.8, 1),
        MakeVisualDetection(-10, 10, 150, 90, 0.9, 0),
        MakeVisualDetection(20, 20, 30, 30, 0.05, 0),
        MakeVisualDetection(40, 40, 50, 50, 0.10, 0),
    };
    const auto observation = MakeObservation(0, 100, 80, boxes);
    const auto detections = AdaptYoloObservation(observation);
    ASSERT_EQ(detections.size(), 3u);
    EXPECT_NEAR(detections[0].conf, 0.9, 1e-6);
    EXPECT_NEAR(detections[0].x1, 0.0, 1e-6);
    EXPECT_NEAR(detections[0].y1, 10.0, 1e-6);
    EXPECT_NEAR(detections[0].x2, 100.0, 1e-6);
    EXPECT_NEAR(detections[0].y2, 80.0, 1e-6);
    EXPECT_EQ(detections[0].cls_id, 0);
    EXPECT_NEAR(detections[1].conf, 0.5, 1e-6);
    EXPECT_NEAR(detections[1].x1, 10.0, 1e-6);
    EXPECT_NEAR(detections[2].conf, 0.10, 1e-6);
}

TEST(YoloObservationAdapterTest, TargetClassMinusOneKeepsAllClasses) {
    const std::vector<drone::common::VisualDetectionBox> boxes{
        MakeVisualDetection(10, 10, 30, 30, 0.8, 0),
        MakeVisualDetection(40, 40, 60, 60, 0.7, 1),
    };
    const auto observation = MakeObservation(0, 100, 100, boxes);
    YoloAdapterConfig config;
    config.target_class_id = -1;
    const auto detections = AdaptYoloObservation(observation, config);
    ASSERT_EQ(detections.size(), 2u);
    EXPECT_EQ(detections[0].cls_id, 0);
    EXPECT_EQ(detections[1].cls_id, 1);
}

TEST(YoloObservationAdapterTest, FallsBackToPrimaryFields) {
    drone::common::VisualTargetObservation observation;
    observation.frame_width = 100;
    observation.frame_height = 100;
    observation.detected = true;
    observation.class_id = 0;
    observation.confidence = 0.6f;
    observation.bbox_x = 10.0f;
    observation.bbox_y = 20.0f;
    observation.bbox_w = 30.0f;
    observation.bbox_h = 40.0f;
    observation.center_pixel_x = 25.0f;
    observation.center_pixel_y = 40.0f;

    auto detections = AdaptYoloObservation(observation);
    ASSERT_EQ(detections.size(), 1u);
    EXPECT_NEAR(detections[0].x1, 10.0, 1e-6);
    EXPECT_NEAR(detections[0].y1, 20.0, 1e-6);
    EXPECT_NEAR(detections[0].x2, 40.0, 1e-6);
    EXPECT_NEAR(detections[0].y2, 60.0, 1e-6);
    EXPECT_NEAR(detections[0].conf, 0.6, 1e-6);

    observation.class_id = 1;
    detections = AdaptYoloObservation(observation);
    EXPECT_TRUE(detections.empty());

    observation.class_id = 0;
    observation.bbox_w = 0.0f;
    observation.bbox_h = 0.0f;
    observation.center_pixel_x = 50.0f;
    observation.center_pixel_y = 50.0f;
    detections = AdaptYoloObservation(observation);
    ASSERT_EQ(detections.size(), 1u);
    EXPECT_NEAR(detections[0].x1, 40.0, 1e-6);
    EXPECT_NEAR(detections[0].y1, 40.0, 1e-6);
    EXPECT_NEAR(detections[0].x2, 60.0, 1e-6);
    EXPECT_NEAR(detections[0].y2, 60.0, 1e-6);
}

}  // namespace
}  // namespace ocsort_pc
