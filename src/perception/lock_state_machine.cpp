#include "perception/lock_state_machine.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace drone::perception {

const char* LockStateToString(LockState state) {
    switch (state) {
        case LockState::kSearching:
            return "SEARCHING";
        case LockState::kLocked:
            return "LOCKED";
        case LockState::kCoasting:
            return "COASTING";
    }
    return "SEARCHING";
}

const char* LockSelectionToString(LockSelection selection) {
    switch (selection) {
        case LockSelection::kCenter:
            return "center";
        case LockSelection::kArea:
            return "area";
    }
    return "center";
}

LockSelection ParseLockSelection(const std::string& text) {
    if (text == "center") {
        return LockSelection::kCenter;
    }
    if (text == "area") {
        return LockSelection::kArea;
    }
    throw std::invalid_argument(
        "不支持的 lock.selection: " + text + "（可选 center/area）");
}

void LockStateMachineConfig::Validate() const {
    if (max_lost_frames < 0) {
        throw std::invalid_argument("lock.max_lost_frames 不能为负");
    }
    if (trail_length < 0) {
        throw std::invalid_argument("lock.trail_length 不能为负");
    }
}

LockStateMachine::LockStateMachine(LockStateMachineConfig config)
    : config_(config) {
    config_.Validate();
}

void LockStateMachine::Reset() {
    state_ = LockState::kSearching;
    locked_id_.reset();
    lost_frames_ = 0;
    trail_.clear();
    coast_box_.reset();
    state_frames_.fill(0);
    reconnect_count_ = 0;
    timeout_reset_count_ = 0;
    post_reset_lock_count_ = 0;
    id_switch_count_ = 0;
    reset_from_id_ = -1;
    pending_after_reset_ = false;
}

void LockStateMachine::AppendTrail(const OcSortBox& box) {
    if (config_.trail_length <= 0) {
        return;
    }
    if (trail_.size() >= static_cast<std::size_t>(config_.trail_length)) {
        trail_.pop_front();
    }
    trail_.emplace_back(box.center_x(), box.center_y());
}

void LockStateMachine::ResetAfterTimeout() {
    ++timeout_reset_count_;
    reset_from_id_ = LockedIdValue();
    pending_after_reset_ = true;
    locked_id_.reset();
    lost_frames_ = 0;
    state_ = LockState::kSearching;
    trail_.clear();
    coast_box_.reset();
}

std::optional<int> LockStateMachine::ChooseCandidate(
    const std::vector<TrackOutput>& tracks,
    const std::vector<TrackSnapshot>& track_infos, int image_width,
    int image_height) const {
    std::unordered_map<int, const TrackSnapshot*> info_by_id;
    info_by_id.reserve(track_infos.size());
    for (const TrackSnapshot& info : track_infos) {
        info_by_id[info.id] = &info;
    }

    const double center_x = static_cast<double>(image_width) / 2.0;
    const double center_y = static_cast<double>(image_height) / 2.0;
    const double width_scale =
        static_cast<double>(std::max(image_width, 1));
    const double height_scale =
        static_cast<double>(std::max(image_height, 1));

    std::optional<int> best_id;
    std::tuple<double, double, double, int> best_key;
    for (const TrackOutput& track : tracks) {
        const auto info_it = info_by_id.find(track.id);
        if (info_it == info_by_id.end() || !info_it->second->mature) {
            continue;
        }
        const TrackSnapshot& info = *info_it->second;
        const double area = std::max(0.0, track.box.width()) *
                            std::max(0.0, track.box.height());
        const double dx =
            (track.box.center_x() - center_x) / width_scale;
        const double dy =
            (track.box.center_y() - center_y) / height_scale;
        const double distance = dx * dx + dy * dy;
        const double score = info.score;
        std::tuple<double, double, double, int> key;
        if (config_.selection == LockSelection::kArea) {
            key = std::make_tuple(-area, distance, -score, track.id);
        } else {
            key = std::make_tuple(distance, -area, -score, track.id);
        }
        if (!best_id.has_value() || key < best_key) {
            best_key = key;
            best_id = track.id;
        }
    }
    return best_id;
}

LockState LockStateMachine::Update(
    const std::vector<TrackOutput>& tracks,
    const std::vector<TrackSnapshot>& track_infos, int image_width,
    int image_height) {
    std::unordered_map<int, const TrackOutput*> by_id;
    by_id.reserve(tracks.size());
    for (const TrackOutput& track : tracks) {
        by_id[track.id] = &track;
    }
    std::unordered_map<int, const TrackSnapshot*> info_by_id;
    info_by_id.reserve(track_infos.size());
    for (const TrackSnapshot& info : track_infos) {
        info_by_id[info.id] = &info;
    }

    coast_box_.reset();
    if (state_ == LockState::kLocked) {
        if (locked_id_.has_value() &&
            by_id.find(*locked_id_) != by_id.end()) {
            AppendTrail(by_id[*locked_id_]->box);
            lost_frames_ = 0;
        } else {
            state_ = LockState::kCoasting;
            lost_frames_ = 1;
            if (lost_frames_ > config_.max_lost_frames) {
                ResetAfterTimeout();
            }
        }
    } else if (state_ == LockState::kCoasting) {
        if (locked_id_.has_value() &&
            by_id.find(*locked_id_) != by_id.end()) {
            ++reconnect_count_;
            state_ = LockState::kLocked;
            lost_frames_ = 0;
            AppendTrail(by_id[*locked_id_]->box);
        } else {
            ++lost_frames_;
            if (lost_frames_ > config_.max_lost_frames) {
                ResetAfterTimeout();
            }
        }
    } else {  // SEARCHING
        const std::optional<int> candidate =
            ChooseCandidate(tracks, track_infos, image_width, image_height);
        if (candidate.has_value()) {
            if (pending_after_reset_) {
                ++post_reset_lock_count_;
                if (*candidate != reset_from_id_) {
                    ++id_switch_count_;
                }
                pending_after_reset_ = false;
            }
            locked_id_ = *candidate;
            state_ = LockState::kLocked;
            lost_frames_ = 0;
            trail_.clear();
            const auto row = by_id.find(*candidate);
            if (row != by_id.end()) {
                AppendTrail(row->second->box);
            }
        }
    }

    if (state_ == LockState::kCoasting && locked_id_.has_value()) {
        const auto info_it = info_by_id.find(*locked_id_);
        if (info_it != info_by_id.end()) {
            coast_box_ = info_it->second->state_box;
        }
    }

    ++state_frames_[static_cast<std::size_t>(state_)];
    return state_;
}

}  // namespace drone::perception
