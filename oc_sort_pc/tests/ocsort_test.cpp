#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "ocsort_pc/geometry.h"
#include "ocsort_pc/ocsort.h"
#include "test_helpers.h"

namespace ocsort_pc {
namespace {

using ocsort_pc_test::MakeBox;
using ocsort_pc_test::MakeDetection;

OcSortConfig BaseConfig() {
    OcSortConfig config;
    config.det_thresh = 0.45;
    config.max_age = 10;
    config.min_hits = 1;
    config.iou_threshold = 0.20;
    config.delta_t = 3;
    config.inertia = 0.15;
    config.use_byte = true;
    config.low_det_thresh = 0.10;
    config.asso_metric = AssociationMetric::kIou;
    return config;
}

TEST(OcSortTest, EmptyFramesAdvanceAgingAndRemoveAfterMaxAge) {
    OcSortConfig config = BaseConfig();
    config.max_age = 2;
    OcSort tracker(config);

    const auto first =
        tracker.Update({MakeDetection(10, 10, 30, 30, 0.9)});
    ASSERT_EQ(first.size(), 1u);
    EXPECT_EQ(first[0].id, 1);
    EXPECT_EQ(tracker.ActiveCount(), 1);

    for (int missing = 1; missing <= 2; ++missing) {
        tracker.Update({});
        EXPECT_EQ(tracker.ActiveCount(), 1);
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        EXPECT_EQ(tracker.Snapshots()[0].time_since_update, missing);
        EXPECT_TRUE(tracker.Snapshots()[0].predicted);
    }

    tracker.Update({});
    EXPECT_EQ(tracker.ActiveCount(), 0);
    EXPECT_TRUE(tracker.Snapshots().empty());
    EXPECT_EQ(tracker.FrameCount(), 4);
}

TEST(OcSortTest, IdsStartAtOneAndResetRestartsFromOne) {
    OcSort tracker(BaseConfig());
    auto outputs = tracker.Update({MakeDetection(10, 10, 30, 30, 0.9)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    EXPECT_EQ(tracker.FrameCount(), 1);

    tracker.Reset();
    EXPECT_EQ(tracker.FrameCount(), 0);
    EXPECT_EQ(tracker.ActiveCount(), 0);
    outputs = tracker.Update({MakeDetection(50, 50, 70, 70, 0.9)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
}

TEST(OcSortTest, ByteLowScoreCanExtendTrackButCannotCreateOne) {
    OcSortConfig config = BaseConfig();
    OcSort tracker(config);
    tracker.Update({MakeDetection(10, 10, 30, 30, 0.9)});
    auto outputs = tracker.Update(
        {MakeDetection(10, 10, 30, 30, 0.3)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    EXPECT_EQ(tracker.ActiveCount(), 1);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_NEAR(tracker.Snapshots()[0].score, 0.3, 1e-12);

    OcSort fresh_tracker(config);
    outputs = fresh_tracker.Update(
        {MakeDetection(10, 10, 30, 30, 0.3)});
    EXPECT_TRUE(outputs.empty());
    EXPECT_EQ(fresh_tracker.ActiveCount(), 0);

    OcSortConfig no_byte_config = config;
    no_byte_config.use_byte = false;
    OcSort no_byte_tracker2(no_byte_config);
    outputs = no_byte_tracker2.Update(
        {MakeDetection(10, 10, 30, 30, 0.3)});
    EXPECT_TRUE(outputs.empty());
    EXPECT_EQ(no_byte_tracker2.ActiveCount(), 0);
}

TEST(OcSortTest, MinHitsControlsMaturityButEarlyFramesStillOutput) {
    OcSortConfig config = BaseConfig();
    config.min_hits = 3;
    OcSort tracker(config);

    auto outputs = tracker.Update({MakeDetection(20, 20, 60, 60, 0.8)});
    ASSERT_EQ(outputs.size(), 1u);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_FALSE(tracker.Snapshots()[0].mature);
    EXPECT_EQ(tracker.Snapshots()[0].hit_streak, 0);
    EXPECT_NEAR(tracker.Snapshots()[0].score, -1.0, 1e-12);

    for (int frame = 2; frame <= 4; ++frame) {
        outputs = tracker.Update({MakeDetection(20, 20, 60, 60, 0.8)});
        ASSERT_EQ(outputs.size(), 1u);
        ASSERT_EQ(tracker.Snapshots().size(), 1u);
        const TrackSnapshot& snapshot = tracker.Snapshots()[0];
        if (frame < 4) {
            EXPECT_FALSE(snapshot.mature);
            EXPECT_EQ(snapshot.hit_streak, frame - 1);
        } else {
            EXPECT_TRUE(snapshot.mature);
            EXPECT_EQ(snapshot.hit_streak, 3);
            EXPECT_EQ(snapshot.hits, 3);
            EXPECT_NEAR(snapshot.score, 0.8, 1e-12);
        }
    }
}

TEST(OcSortTest, OruKeepsIdAcrossMissingFrames) {
    OcSortConfig config = BaseConfig();
    config.max_age = 10;
    OcSort tracker(config);
    tracker.Update({MakeDetection(100, 100, 140, 140, 0.9)});
    tracker.Update({MakeDetection(100, 100, 140, 140, 0.9)});
    for (int missing = 0; missing < 3; ++missing) {
        tracker.Update({});
    }
    EXPECT_EQ(tracker.ActiveCount(), 1);
    const auto outputs =
        tracker.Update({MakeDetection(100, 100, 140, 140, 0.9)});
    ASSERT_EQ(outputs.size(), 1u);
    EXPECT_EQ(outputs[0].id, 1);
    EXPECT_EQ(tracker.ActiveCount(), 1);
    ASSERT_EQ(tracker.Snapshots().size(), 1u);
    EXPECT_EQ(tracker.Snapshots()[0].hit_streak, 1);
}

TEST(OcSortTest, SimilarityMetricsAndCenterDistanceMatrix) {
    const Box a = MakeBox(0, 0, 10, 10);
    const Box b = MakeBox(20, 0, 30, 10);
    EXPECT_NEAR(Iou(a, a), 1.0, 1e-12);
    EXPECT_NEAR(Giou(a, a), 1.0, 1e-12);
    EXPECT_NEAR(Diou(a, a), 1.0, 1e-12);
    EXPECT_NEAR(Ciou(a, a), 1.0, 1e-12);

    EXPECT_NEAR(Iou(a, b), 0.0, 1e-12);
    EXPECT_NEAR(Giou(a, b), 1.0 / 3.0, 1e-12);
    EXPECT_NEAR(Diou(a, b), 0.3, 1e-12);
    EXPECT_GE(Ciou(a, b), 0.0);
    EXPECT_LE(Ciou(a, b), 1.0);

    const auto matrix = SimilarityMatrix(
        AssociationMetric::kCenterDistance, {a}, {a, b});
    ASSERT_EQ(matrix.size(), 1u);
    ASSERT_EQ(matrix[0].size(), 2u);
    EXPECT_NEAR(matrix[0][0], 1.0, 1e-12);
    EXPECT_NEAR(matrix[0][1], 0.0, 1e-12);

    EXPECT_STREQ(
        AssociationMetricToString(ParseAssociationMetric("diou")), "diou");
    EXPECT_THROW(ParseAssociationMetric("unknown"), std::invalid_argument);
}

}  // namespace
}  // namespace ocsort_pc
