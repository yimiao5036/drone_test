#pragma once

// 单目标锁定状态机（SEARCHING / LOCKED / COASTING）。
//
// 行为对齐 Python 端 LockStateMachine：
//   - SEARCHING：从已确认（mature）且本帧命中的轨迹中，按“离画面中心最近”
//     或“框面积最大”锁定；
//   - LOCKED：只跟随 locked_id，忽略其他轨迹；
//   - COASTING：当前帧输出中没有 locked_id 时进入，最多等待 max_lost_frames；
//     超过后重置 locked_id 并回到 SEARCHING。COASTING 期间若内部轨迹仍在，
//     用其卡尔曼 state_box 供画面画虚线。

#include <array>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ocsort_pc/ocsort.h"

namespace ocsort_pc {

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
    /// 兼容 Python 端 -1 表示未锁定的口径。
    int LockedIdValue() const { return locked_id_.value_or(-1); }
    int LostFrames() const { return lost_frames_; }
    const std::deque<std::pair<double, double>>& Trail() const {
        return trail_;
    }
    const std::optional<Box>& CoastBox() const { return coast_box_; }
    const std::array<int, kLockStateCount>& StateFrames() const {
        return state_frames_;
    }
    int ReconnectCount() const { return reconnect_count_; }
    int TimeoutResetCount() const { return timeout_reset_count_; }
    int PostResetLockCount() const { return post_reset_lock_count_; }
    int IdSwitchCount() const { return id_switch_count_; }
    const LockStateMachineConfig& GetConfig() const { return config_; }

private:
    void AppendTrail(const Box& box);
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
    std::optional<Box> coast_box_;
    std::array<int, kLockStateCount> state_frames_{};

    int reconnect_count_ = 0;
    int timeout_reset_count_ = 0;
    int post_reset_lock_count_ = 0;
    int id_switch_count_ = 0;
    int reset_from_id_ = -1;
    bool pending_after_reset_ = false;
};

}  // namespace ocsort_pc
