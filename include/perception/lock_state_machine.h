#pragma once

// =============================================================================
// lock_state_machine.h —— OC-SORT 单目标锁定状态机（SEARCHING/LOCKED/COASTING）
//
// 自 oc_sort_pc/include/ocsort_pc/lock_state_machine.h 移植至主工程：
//   - SEARCHING：从已确认（mature）且本帧命中的轨迹中，按“离画面中心最近”
//     或“框面积最大”选举锁定目标；
//   - LOCKED：只跟随 locked_id，忽略其他新轨迹；
//   - COASTING：当前帧确认输出中无 locked_id 时进入，最多等待 max_lost_frames 帧；
//     超时后重置 locked_id 并回到 SEARCHING。
// =============================================================================

#include <array>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "perception/ocsort.h"

namespace drone::perception {

enum class LockState {
    kSearching = 0,
    kLocked = 1,
    kCoasting = 2,
};

inline constexpr int kLockStateCount = 3;

const char* LockStateToString(LockState state);

enum class LockSelection {
    kCenter,
    kArea,
};

const char* LockSelectionToString(LockSelection selection);
LockSelection ParseLockSelection(const std::string& text);

struct LockStateMachineConfig {
    int max_lost_frames = 15;
    int trail_length = 30;
    LockSelection selection = LockSelection::kCenter;

    void Validate() const;
};

class LockStateMachine {
public:
    explicit LockStateMachine(
        LockStateMachineConfig config = LockStateMachineConfig{});

    /// 用当前帧 OC-SORT 对外输出与内部轨迹快照推进状态机。
    LockState Update(const std::vector<TrackOutput>& tracks,
                     const std::vector<TrackSnapshot>& track_infos,
                     int image_width, int image_height);

    void Reset();

    LockState State() const { return state_; }
    std::optional<int> LockedId() const { return locked_id_; }
    /// -1 表示未锁定。
    int LockedIdValue() const { return locked_id_.value_or(-1); }
    int LostFrames() const { return lost_frames_; }
    const std::deque<std::pair<double, double>>& Trail() const {
        return trail_;
    }
    const std::optional<OcSortBox>& CoastBox() const { return coast_box_; }
    const std::array<int, kLockStateCount>& StateFrames() const {
        return state_frames_;
    }
    int ReconnectCount() const { return reconnect_count_; }
    int TimeoutResetCount() const { return timeout_reset_count_; }
    int PostResetLockCount() const { return post_reset_lock_count_; }
    int IdSwitchCount() const { return id_switch_count_; }
    const LockStateMachineConfig& GetConfig() const { return config_; }

private:
    void AppendTrail(const OcSortBox& box);
    void ResetAfterTimeout();
    std::optional<int> ChooseCandidate(
        const std::vector<TrackOutput>& tracks,
        const std::vector<TrackSnapshot>& track_infos,
        int image_width, int image_height) const;

    LockStateMachineConfig config_;
    LockState state_ = LockState::kSearching;
    std::optional<int> locked_id_;
    int lost_frames_ = 0;
    std::deque<std::pair<double, double>> trail_;
    std::optional<OcSortBox> coast_box_;
    std::array<int, kLockStateCount> state_frames_{};

    int reconnect_count_ = 0;
    int timeout_reset_count_ = 0;
    int post_reset_lock_count_ = 0;
    int id_switch_count_ = 0;
    int reset_from_id_ = -1;
    bool pending_after_reset_ = false;
};

}  // namespace drone::perception
