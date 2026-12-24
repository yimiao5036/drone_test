#include "ocsort_pc/ocsort.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "ocsort_pc/hungarian.h"

namespace ocsort_pc {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = 1.57079632679489661923;

const Box kPlaceholderBox{-1.0, -1.0, -1.0, -1.0};

std::vector<Box> DetectionBoxes(const std::vector<Detection>& detections) {
    std::vector<Box> boxes;
    boxes.reserve(detections.size());
    for (const Detection& detection : detections) {
        boxes.push_back(detection.box());
    }
    return boxes;
}

}  // namespace

OcSort::OcSort(OcSortConfig config) : config_(config) {
    if (config_.use_byte &&
        !(0.0 <= config_.low_det_thresh &&
          config_.low_det_thresh < config_.det_thresh)) {
        throw std::invalid_argument(
            "use_byte=true 时要求 0 <= low_det_thresh < det_thresh");
    }
}

void OcSort::Reset() {
    tracks_.clear();
    snapshots_.clear();
    next_id_ = 1;
    frame_count_ = 0;
}

void OcSort::PredictAll() {
    for (Track& track : tracks_) {
        // 与 Python KalmanBoxTracker.predict 一致：面积速度会把面积推成
        // 非正时先清零，避免下一帧出现负面积。
        if (track.kf.State()[6] + track.kf.State()[2] <= 0.0) {
            track.kf.MutableState()[6] = 0.0;
        }
        track.kf.Predict();
        ++track.age;
        if (track.time_since_update > 0) {
            track.hit_streak = 0;
        }
        ++track.time_since_update;
    }

    // 与 Python 端相同：预测框出现非有限值时删除该轨迹。
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [](const Track& track) {
                           return !IsFinite(StateToBox(track.kf.State()));
                       }),
        tracks_.end());
}

std::array<double, 2> OcSort::SpeedDirection(const Box& previous,
                                             const Box& current) {
    const double dy = current.center_y() - previous.center_y();
    const double dx = current.center_x() - previous.center_x();
    const double norm = std::sqrt(dy * dy + dx * dx) + kEpsilon;
    return {dy / norm, dx / norm};
}

std::optional<Box> OcSort::PreviousObservation(const Track& track) const {
    if (track.observations.empty()) {
        return std::nullopt;
    }
    const int k = std::max(1, config_.delta_t);
    for (int i = 0; i < k; ++i) {
        const int dt = k - i;
        const auto it = track.observations.find(track.age - dt);
        if (it != track.observations.end()) {
            return it->second;
        }
    }
    return track.observations.rbegin()->second;
}

void OcSort::TrackUpdate(Track& track, const Detection& detection) {
    const Box box = detection.box();

    if (track.has_last_observation) {
        std::optional<Box> previous = PreviousObservation(track);
        if (!previous.has_value()) {
            previous = track.last_observation;
        }
        track.velocity = SpeedDirection(*previous, box);
        track.has_velocity = true;
    }

    track.last_observation = box;
    track.has_last_observation = true;
    track.observations[track.age] = box;
    track.time_since_update = 0;
    ++track.hits;
    ++track.hit_streak;
    track.confidence = detection.conf;
    track.cls_id = detection.cls_id;
    track.kf.Update(BoxToZ(box));
}

OcSort::Track OcSort::CreateTrack(const Detection& detection) {
    Track track;
    track.id = next_id_++;
    track.kf.Initiate(detection.box());
    // 与 Python KalmanBoxTracker 构造一致：创建时不写 last_observation，
    // 也不把创建帧检测放入 observations。
    track.confidence = detection.conf;
    track.cls_id = detection.cls_id;
    return track;
}

void OcSort::RemoveAndSort(std::vector<int>& values,
                           const std::vector<int>& removed) {
    for (const int value : removed) {
        values.erase(std::remove(values.begin(), values.end(), value),
                     values.end());
    }
    std::sort(values.begin(), values.end());
}

OcSort::AssociationResult OcSort::Associate(
    const std::vector<Detection>& dets, const std::vector<Box>& track_boxes,
    const std::vector<std::array<double, 2>>& velocities,
    const std::vector<std::optional<Box>>& previous_observations) const {
    AssociationResult result;
    const int num_dets = static_cast<int>(dets.size());
    const int num_trks = static_cast<int>(track_boxes.size());
    if (num_trks == 0) {
        result.unmatched_dets.resize(static_cast<size_t>(num_dets));
        std::iota(result.unmatched_dets.begin(), result.unmatched_dets.end(), 0);
        return result;
    }
    if (num_dets == 0) {
        result.unmatched_trks.resize(static_cast<size_t>(num_trks));
        std::iota(result.unmatched_trks.begin(), result.unmatched_trks.end(), 0);
        return result;
    }

    const std::vector<Box> det_boxes = DetectionBoxes(dets);
    const std::vector<std::vector<double>> similarity =
        SimilarityMatrix(config_.asso_metric, det_boxes, track_boxes);

    // OCM 方向一致性代价：per (det, track)。velocities 为 [dy, dx]。
    std::vector<std::vector<double>> angle_cost(
        static_cast<size_t>(num_dets),
        std::vector<double>(static_cast<size_t>(num_trks), 0.0));
    for (int j = 0; j < num_trks; ++j) {
        if (!previous_observations[static_cast<size_t>(j)].has_value()) {
            continue;
        }
        const Box& previous =
            *previous_observations[static_cast<size_t>(j)];
        const auto& velocity = velocities[static_cast<size_t>(j)];
        for (int i = 0; i < num_dets; ++i) {
            double dx = dets[static_cast<size_t>(i)].box().center_x() -
                        previous.center_x();
            double dy = dets[static_cast<size_t>(i)].box().center_y() -
                        previous.center_y();
            const double norm =
                std::sqrt(dx * dx + dy * dy) + kEpsilon;
            dx /= norm;
            dy /= norm;
            double cos_value =
                velocity[1] * dx + velocity[0] * dy;
            cos_value = std::clamp(cos_value, -1.0, 1.0);
            const double diff_angle =
                (kHalfPi - std::fabs(std::acos(cos_value))) / kPi;
            angle_cost[static_cast<size_t>(i)]
                      [static_cast<size_t>(j)] =
                diff_angle * config_.inertia *
                dets[static_cast<size_t>(i)].conf;
        }
    }

    // 与 Python 端一致的捷径：相似度阈值矩阵每行/列至多 1 个真值时直接采用。
    int max_row_count = 0;
    int max_col_count = 0;
    for (int i = 0; i < num_dets; ++i) {
        int count = 0;
        for (int j = 0; j < num_trks; ++j) {
            if (similarity[static_cast<size_t>(i)]
                          [static_cast<size_t>(j)] > config_.iou_threshold) {
                ++count;
            }
        }
        max_row_count = std::max(max_row_count, count);
    }
    for (int j = 0; j < num_trks; ++j) {
        int count = 0;
        for (int i = 0; i < num_dets; ++i) {
            if (similarity[static_cast<size_t>(i)]
                          [static_cast<size_t>(j)] > config_.iou_threshold) {
                ++count;
            }
        }
        max_col_count = std::max(max_col_count, count);
    }

    // matched_indices 与 scipy.linear_sum_assignment 一样按行递增排列。
    std::vector<std::pair<int, int>> assigned;
    if (max_row_count == 1 && max_col_count == 1) {
        for (int i = 0; i < num_dets; ++i) {
            for (int j = 0; j < num_trks; ++j) {
                if (similarity[static_cast<size_t>(i)]
                              [static_cast<size_t>(j)] >
                    config_.iou_threshold) {
                    assigned.emplace_back(i, j);
                }
            }
        }
    } else {
        std::vector<std::vector<double>> cost(
            static_cast<size_t>(num_dets),
            std::vector<double>(static_cast<size_t>(num_trks), 0.0));
        for (int i = 0; i < num_dets; ++i) {
            for (int j = 0; j < num_trks; ++j) {
                cost[static_cast<size_t>(i)]
                    [static_cast<size_t>(j)] =
                    -(similarity[static_cast<size_t>(i)]
                                [static_cast<size_t>(j)] +
                      angle_cost[static_cast<size_t>(i)]
                                [static_cast<size_t>(j)]);
            }
        }
        const std::vector<int> assignment = LinearAssignment(cost);
        for (int i = 0; i < num_dets; ++i) {
            const int j = assignment[static_cast<size_t>(i)];
            if (j >= 0) {
                assigned.emplace_back(i, j);
            }
        }
    }

    // 复刻 Python _filter_matches：先取 setdiff，再把低于门限的已分配对
    // 按分配顺序追加到 unmatched。
    std::vector<char> det_assigned(static_cast<size_t>(num_dets), 0);
    std::vector<char> trk_assigned(static_cast<size_t>(num_trks), 0);
    for (const auto& pair : assigned) {
        det_assigned[static_cast<size_t>(pair.first)] = 1;
        trk_assigned[static_cast<size_t>(pair.second)] = 1;
    }
    for (int i = 0; i < num_dets; ++i) {
        if (!det_assigned[static_cast<size_t>(i)]) {
            result.unmatched_dets.push_back(i);
        }
    }
    for (int j = 0; j < num_trks; ++j) {
        if (!trk_assigned[static_cast<size_t>(j)]) {
            result.unmatched_trks.push_back(j);
        }
    }
    for (const auto& pair : assigned) {
        if (similarity[static_cast<size_t>(pair.first)]
                      [static_cast<size_t>(pair.second)] <
            config_.iou_threshold) {
            result.unmatched_dets.push_back(pair.first);
            result.unmatched_trks.push_back(pair.second);
        } else {
            result.matches.push_back(pair);
        }
    }
    return result;
}

std::vector<TrackOutput> OcSort::CollectOutputs() const {
    std::vector<TrackOutput> outputs;
    for (auto it = tracks_.rbegin(); it != tracks_.rend(); ++it) {
        if (it->time_since_update != 0) {
            continue;
        }
        if (!(it->hit_streak >= config_.min_hits ||
              frame_count_ <= config_.min_hits)) {
            continue;
        }
        const Box box = it->has_last_observation
                            ? it->last_observation
                            : StateToBox(it->kf.State());
        outputs.push_back(TrackOutput{it->id, box});
    }
    return outputs;
}

void OcSort::RemoveDeadTracks() {
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [this](const Track& track) {
                           return track.time_since_update > config_.max_age;
                       }),
        tracks_.end());
}

void OcSort::BuildSnapshots() {
    snapshots_.clear();
    snapshots_.reserve(tracks_.size());
    for (const Track& track : tracks_) {
        TrackSnapshot snapshot;
        snapshot.id = track.id;
        snapshot.state_box = StateToBox(track.kf.State());
        const bool has_observation = track.has_last_observation;
        snapshot.last_box = has_observation
                                ? track.last_observation
                                : snapshot.state_box;
        snapshot.predicted = track.time_since_update > 0;
        snapshot.box = snapshot.predicted ? snapshot.state_box
                                          : snapshot.last_box;
        snapshot.score = has_observation ? track.confidence : -1.0;
        snapshot.hits = track.hits;
        snapshot.hit_streak = track.hit_streak;
        snapshot.age = track.age;
        snapshot.time_since_update = track.time_since_update;
        snapshot.mature = track.time_since_update == 0 &&
                          track.hit_streak >= config_.min_hits;
        snapshot.cls_id = track.cls_id;
        snapshot.velocity = track.velocity;
        snapshot.has_velocity = track.has_velocity;
        snapshots_.push_back(snapshot);
    }
}

std::vector<TrackOutput> OcSort::Update(
    const std::vector<Detection>& detections) {
    // 过滤非有限/退化检测。与 Python 端一致：不因类别或分数过滤输入，
    // 分数只在下面按 det_thresh/low_det_thresh 划分主关联/BYTE。
    std::vector<Detection> valid_detections;
    valid_detections.reserve(detections.size());
    for (const Detection& detection : detections) {
        if (!IsFinite(detection) || !detection.box().valid()) {
            continue;
        }
        valid_detections.push_back(detection);
    }

    ++frame_count_;
    std::vector<Detection> high;
    std::vector<Detection> low;
    high.reserve(valid_detections.size());
    for (const Detection& detection : valid_detections) {
        if (detection.conf >= config_.det_thresh) {
            high.push_back(detection);
        } else if (config_.use_byte &&
                   detection.conf >= config_.low_det_thresh) {
            low.push_back(detection);
        }
    }

    PredictAll();

    std::vector<Box> predicted_boxes;
    std::vector<std::array<double, 2>> velocities;
    std::vector<std::optional<Box>> previous_observations;
    std::vector<Box> last_boxes;
    predicted_boxes.reserve(tracks_.size());
    velocities.reserve(tracks_.size());
    previous_observations.reserve(tracks_.size());
    last_boxes.reserve(tracks_.size());
    for (const Track& track : tracks_) {
        predicted_boxes.push_back(StateToBox(track.kf.State()));
        velocities.push_back(track.has_velocity
                                 ? track.velocity
                                 : std::array<double, 2>{0.0, 0.0});
        previous_observations.push_back(PreviousObservation(track));
        last_boxes.push_back(track.has_last_observation
                                 ? track.last_observation
                                 : kPlaceholderBox);
    }

    // 第一轮：高分检测主关联。
    AssociationResult association;
    if (high.empty()) {
        association.unmatched_trks.resize(tracks_.size());
        std::iota(association.unmatched_trks.begin(),
                  association.unmatched_trks.end(), 0);
    } else {
        association = Associate(high, predicted_boxes, velocities,
                                previous_observations);
        for (const auto& match : association.matches) {
            TrackUpdate(tracks_[static_cast<size_t>(match.second)],
                        high[static_cast<size_t>(match.first)]);
        }
    }

    // BYTE：低分框只与未匹配的存活轨迹二次关联。
    if (config_.use_byte && !low.empty() &&
        !association.unmatched_trks.empty()) {
        std::vector<Box> unmatched_track_boxes;
        unmatched_track_boxes.reserve(association.unmatched_trks.size());
        for (const int track_index : association.unmatched_trks) {
            unmatched_track_boxes.push_back(
                predicted_boxes[static_cast<size_t>(track_index)]);
        }
        const std::vector<std::vector<double>> similarity =
            SimilarityMatrix(config_.asso_metric, DetectionBoxes(low),
                             unmatched_track_boxes);
        double max_similarity = 0.0;
        for (const auto& row : similarity) {
            for (const double value : row) {
                max_similarity = std::max(max_similarity, value);
            }
        }
        if (!similarity.empty() && max_similarity > config_.iou_threshold) {
            std::vector<std::vector<double>> cost(
                low.size(),
                std::vector<double>(unmatched_track_boxes.size(), 0.0));
            for (size_t i = 0; i < cost.size(); ++i) {
                for (size_t j = 0; j < cost[i].size(); ++j) {
                    cost[i][j] = -similarity[i][j];
                }
            }
            const std::vector<int> assignment = LinearAssignment(cost);
            std::vector<int> matched_tracks;
            for (size_t i = 0; i < assignment.size(); ++i) {
                const int trk_local = assignment[i];
                if (trk_local < 0 ||
                    similarity[i][static_cast<size_t>(trk_local)] <
                        config_.iou_threshold) {
                    continue;
                }
                const int track_index =
                    association.unmatched_trks[static_cast<size_t>(trk_local)];
                TrackUpdate(tracks_[static_cast<size_t>(track_index)],
                            low[i]);
                matched_tracks.push_back(track_index);
            }
            if (!matched_tracks.empty()) {
                RemoveAndSort(association.unmatched_trks, matched_tracks);
            }
        }
    }

    // OCR：未匹配高分检测与未匹配轨迹的最近观测框再关联一次。
    if (!association.unmatched_dets.empty() &&
        !association.unmatched_trks.empty()) {
        std::vector<Box> left_det_boxes;
        std::vector<Box> left_trk_boxes;
        left_det_boxes.reserve(association.unmatched_dets.size());
        left_trk_boxes.reserve(association.unmatched_trks.size());
        for (const int det_index : association.unmatched_dets) {
            left_det_boxes.push_back(
                high[static_cast<size_t>(det_index)].box());
        }
        for (const int track_index : association.unmatched_trks) {
            left_trk_boxes.push_back(
                last_boxes[static_cast<size_t>(track_index)]);
        }
        const std::vector<std::vector<double>> similarity =
            SimilarityMatrix(config_.asso_metric, left_det_boxes,
                             left_trk_boxes);
        double max_similarity = 0.0;
        for (const auto& row : similarity) {
            for (const double value : row) {
                max_similarity = std::max(max_similarity, value);
            }
        }
        if (!similarity.empty() && max_similarity > config_.iou_threshold) {
            std::vector<std::vector<double>> cost(
                left_det_boxes.size(),
                std::vector<double>(left_trk_boxes.size(), 0.0));
            for (size_t i = 0; i < cost.size(); ++i) {
                for (size_t j = 0; j < cost[i].size(); ++j) {
                    cost[i][j] = -similarity[i][j];
                }
            }
            const std::vector<int> assignment = LinearAssignment(cost);
            std::vector<int> matched_dets;
            std::vector<int> matched_tracks;
            for (size_t i = 0; i < assignment.size(); ++i) {
                const int trk_local = assignment[i];
                if (trk_local < 0 ||
                    similarity[i][static_cast<size_t>(trk_local)] <
                        config_.iou_threshold) {
                    continue;
                }
                const int det_index =
                    association.unmatched_dets[i];
                const int track_index =
                    association.unmatched_trks[static_cast<size_t>(trk_local)];
                TrackUpdate(tracks_[static_cast<size_t>(track_index)],
                            high[static_cast<size_t>(det_index)]);
                matched_dets.push_back(det_index);
                matched_tracks.push_back(track_index);
            }
            if (!matched_dets.empty()) {
                RemoveAndSort(association.unmatched_dets, matched_dets);
            }
            if (!matched_tracks.empty()) {
                RemoveAndSort(association.unmatched_trks, matched_tracks);
            }
        }
    }

    // 仍未匹配的轨迹进入 / 继续 coasting；必须在所有关联都结束后只调用一次。
    for (const int track_index : association.unmatched_trks) {
        tracks_[static_cast<size_t>(track_index)].kf.UpdateMissing();
    }

    // 只有高分未匹配检测可以新建轨迹。
    for (const int det_index : association.unmatched_dets) {
        tracks_.push_back(
            CreateTrack(high[static_cast<size_t>(det_index)]));
    }

    const std::vector<TrackOutput> outputs = CollectOutputs();
    RemoveDeadTracks();
    BuildSnapshots();
    return outputs;
}

}  // namespace ocsort_pc
