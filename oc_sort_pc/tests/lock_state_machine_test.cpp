#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "ocsort_pc/lock_state_machine.h"
#include "test_helpers.h"

namespace ocsort_pc {
namespace {

using ocsort_pc_test::MakeBox;
using ocsort_pc_test::MakeSnapshot;
using ocsort_pc_test::MakeTrack;

TEST(LockStateMachineTest, LocksClosestToCenterWhenSearching) {
    LockStateMachineConfig config;
    LockStateMachine fsm(config);
    EXPECT_EQ(fsm.LockedIdValue(), -1);

    const Box near_box = MakeBox(45, 45, 55, 55);
    const Box far_box = MakeBox(0, 0, 40, 40);
    const std::vector<TrackOutput> tracks{
        MakeTrack(7, near_box), MakeTrack(8, far_box)};
    const std::vector<TrackSnapshot> infos{
        MakeSnapshot(7, near_box, near_box, true, 0.6),
        MakeSnapshot(8, far_box, far_box, true, 0.9),
    };
    EXPECT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 7);
    EXPECT_EQ(fsm.LostFrames(), 0);
}

TEST(LockStateMachineTest, AreaSelectionLocksLargestBox) {
    LockStateMachineConfig config;
    config.selection = LockSelection::kArea;
    LockStateMachine fsm(config);

    const Box small = MakeBox(45, 45, 55, 55);
    const Box large = MakeBox(0, 0, 40, 40);
    const std::vector<TrackOutput> tracks{MakeTrack(7, small),
                                          MakeTrack(8, large)};
    const std::vector<TrackSnapshot> infos{
        MakeSnapshot(7, small, small, true, 0.9),
        MakeSnapshot(8, large, large, true, 0.4),
    };
    EXPECT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 8);
}

TEST(LockStateMachineTest, LockedIgnoresNewIdAndCoastsUntilReconnect) {
    LockStateMachine fsm(LockStateMachineConfig{});
    const Box target = MakeBox(40, 40, 60, 60);
    const Box other = MakeBox(0, 0, 30, 30);
    const std::vector<TrackSnapshot> target_info{
        MakeSnapshot(7, target, target, true, 0.9)};
    ASSERT_EQ(fsm.Update({MakeTrack(7, target)}, target_info, 100, 100),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 7);

    const Box coast_state = MakeBox(42, 40, 62, 60);
    const std::vector<TrackSnapshot> coast_infos{
        MakeSnapshot(7, target, coast_state, false, 0.9),
        MakeSnapshot(8, other, other, true, 0.9),
    };
    EXPECT_EQ(fsm.Update({MakeTrack(8, other)}, coast_infos, 100, 100),
              LockState::kCoasting);
    EXPECT_EQ(fsm.LockedId(), 7);
    EXPECT_EQ(fsm.LostFrames(), 1);
    ASSERT_TRUE(fsm.CoastBox().has_value());
    EXPECT_NEAR(fsm.CoastBox()->x1, coast_state.x1, 1e-12);
    EXPECT_NEAR(fsm.CoastBox()->x2, coast_state.x2, 1e-12);

    const std::vector<TrackSnapshot> reacquired_infos{
        MakeSnapshot(7, target, target, true, 0.9),
        MakeSnapshot(8, other, other, true, 0.9),
    };
    EXPECT_EQ(
        fsm.Update({MakeTrack(7, target), MakeTrack(8, other)},
                   reacquired_infos, 100, 100),
        LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 7);
    EXPECT_EQ(fsm.LostFrames(), 0);
    EXPECT_EQ(fsm.ReconnectCount(), 1);
    EXPECT_EQ(fsm.TimeoutResetCount(), 0);
    EXPECT_EQ(fsm.Trail().size(), 2u);
}

TEST(LockStateMachineTest, TimeoutResetsThenCountsIdSwitch) {
    LockStateMachineConfig config;
    config.max_lost_frames = 2;
    LockStateMachine fsm(config);
    const Box target = MakeBox(40, 40, 60, 60);
    const std::vector<TrackSnapshot> target_info{
        MakeSnapshot(7, target, target, true, 0.9)};
    ASSERT_EQ(fsm.Update({MakeTrack(7, target)}, target_info, 100, 100),
              LockState::kLocked);

    for (int missing = 1; missing <= 2; ++missing) {
        const std::vector<TrackSnapshot> coast_infos{
            MakeSnapshot(7, target, target, false, 0.9)};
        EXPECT_EQ(fsm.Update({}, coast_infos, 100, 100),
                  LockState::kCoasting);
        EXPECT_EQ(fsm.LostFrames(), missing);
    }
    const std::vector<TrackSnapshot> coast_infos{
        MakeSnapshot(7, target, target, false, 0.9)};
    EXPECT_EQ(fsm.Update({}, coast_infos, 100, 100), LockState::kSearching);
    EXPECT_EQ(fsm.TimeoutResetCount(), 1);
    EXPECT_FALSE(fsm.LockedId().has_value());
    EXPECT_EQ(fsm.LockedIdValue(), -1);
    EXPECT_EQ(fsm.LostFrames(), 0);
    EXPECT_TRUE(fsm.Trail().empty());

    const Box next = MakeBox(10, 10, 40, 40);
    const std::vector<TrackSnapshot> next_info{
        MakeSnapshot(8, next, next, true, 0.9)};
    EXPECT_EQ(fsm.Update({MakeTrack(8, next)}, next_info, 100, 100),
              LockState::kLocked);
    EXPECT_EQ(fsm.LockedId(), 8);
    EXPECT_EQ(fsm.PostResetLockCount(), 1);
    EXPECT_EQ(fsm.IdSwitchCount(), 1);
    EXPECT_EQ(fsm.ReconnectCount(), 0);

    const auto& frames = fsm.StateFrames();
    EXPECT_EQ(frames[static_cast<size_t>(LockState::kLocked)], 2);
    EXPECT_EQ(frames[static_cast<size_t>(LockState::kCoasting)], 2);
    EXPECT_EQ(frames[static_cast<size_t>(LockState::kSearching)], 1);
}

TEST(LockStateMachineTest, TrailRespectsConfiguredLength) {
    LockStateMachineConfig config;
    config.trail_length = 2;
    LockStateMachine fsm(config);
    const Box target = MakeBox(40, 40, 60, 60);
    const std::vector<TrackOutput> tracks{MakeTrack(7, target)};
    const std::vector<TrackSnapshot> infos{
        MakeSnapshot(7, target, target, true, 0.9)};
    ASSERT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    ASSERT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    ASSERT_EQ(fsm.Update(tracks, infos, 100, 100), LockState::kLocked);
    EXPECT_EQ(fsm.Trail().size(), 2u);
}

}  // namespace
}  // namespace ocsort_pc
