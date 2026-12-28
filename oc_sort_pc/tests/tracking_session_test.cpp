#include <gtest/gtest.h>

#include <vector>

#include "ocsort_pc/tracking_session.h"
#include "test_helpers.h"

namespace ocsort_pc {
namespace {

using ocsort_pc_test::MakeObservation;
using ocsort_pc_test::MakeVisualDetection;

TrackingSessionConfig MakeSessionConfig() {
    TrackingSessionConfig config;
    config.ocsort.det_thresh = 0.45;
    config.ocsort.max_age = 10;
    config.ocsort.min_hits = 1;
    config.ocsort.iou_threshold = 0.20;
    config.ocsort.delta_t = 3;
    config.ocsort.inertia = 0.15;
    config.ocsort.use_byte = true;
    config.ocsort.low_det_thresh = 0.10;
    config.lock.max_lost_frames = 3;
    config.lock.trail_length = 30;
    config.adapter.target_class_id = 0;
    config.adapter.conf_threshold = 0.10;
    return config;
}

TEST(TrackingSessionTest, MainObservationToOcSortToLockStateMachine) {
    OcSortSession session(MakeSessionConfig());

    const auto frame0 = session.Process(MakeObservation(
        0, 100, 100, {MakeVisualDetection(40, 40, 60, 60, 0.8, 0)},
        12.5f));
    EXPECT_EQ(frame0.state, LockState::kSearching);
    EXPECT_FALSE(frame0.locked_id.has_value());
    EXPECT_EQ(frame0.detections.size(), 1u);
    EXPECT_TRUE(frame0.yolo_ms.has_value());
    EXPECT_NEAR(*frame0.yolo_ms, 12.5, 1e-9);

    const auto frame1 = session.Process(MakeObservation(
        1, 100, 100, {MakeVisualDetection(42, 40, 62, 60, 0.8, 0)}));
    EXPECT_EQ(frame1.state, LockState::kLocked);
    ASSERT_TRUE(frame1.locked_id.has_value());
    EXPECT_EQ(*frame1.locked_id, 1);
    EXPECT_FALSE(frame1.yolo_ms.has_value());

    const auto frame2 =
        session.Process(MakeObservation(2, 100, 100, {}));
    EXPECT_EQ(frame2.state, LockState::kCoasting);
    EXPECT_EQ(frame2.lost_frames, 1);
    ASSERT_TRUE(frame2.locked_id.has_value());
    EXPECT_EQ(*frame2.locked_id, 1);
    EXPECT_TRUE(frame2.coast_box.has_value());
    EXPECT_EQ(session.Tracker().FrameCount(), 3);

    const auto frame3 = session.Process(MakeObservation(
        3, 100, 100, {MakeVisualDetection(45, 40, 65, 60, 0.8, 0)}));
    EXPECT_EQ(frame3.state, LockState::kLocked);
    EXPECT_EQ(frame3.lost_frames, 0);
    ASSERT_TRUE(frame3.locked_id.has_value());
    EXPECT_EQ(*frame3.locked_id, 1);
    EXPECT_EQ(session.Lock().ReconnectCount(), 1);

    session.Reset();
    EXPECT_EQ(session.Tracker().FrameCount(), 0);
    EXPECT_EQ(session.Lock().State(), LockState::kSearching);
    EXPECT_FALSE(session.Lock().LockedId().has_value());
}

}  // namespace
}  // namespace ocsort_pc
