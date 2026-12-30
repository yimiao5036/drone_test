#include "perception/ocsort.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "perception/hungarian.h"

namespace drone::perception {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = 1.57079632679489661923;

const OcSortBox kPlaceholderBox{-1.0, -1.0, -1.0, -1.0};
/// 被更新前门控拒绝的 (det, track) 对：相似度置负值，使其无法通过关联阈值。
constexpr double kGatedPairSimilarity = -1.0;

std::vector<OcSortBox> DetectionBoxes(
    const std::vector<OcSortDetection>& detections) {
    std::vector<OcSortBox> boxes;
    boxes.reserve(detections.size());
    for (const OcSortDetection& detection : detections) {
        boxes.push_back(detection.box());
    }
    return boxes;
}

}  // namespace

void OcSortConfig::Validate() const {
    if (!std::isfinite(det_thresh) || det_thresh <= 0.0 || det_thresh > 1.0) {
        throw std::invalid_argument("ocsort.det_thresh 必须在 (0, 1]");
    }
    if (max_age < 0) {
        throw std::invalid_argument("ocsort.max_age 不能为负");
    }
    if (min_hits < 1) {
        throw std::invalid_argument("ocsort.min_hits 必须 >= 1");
    }
    if (!std::isfinite(iou_threshold) || iou_threshold < 0.0 ||
        iou_threshold > 1.0) {
        throw std::invalid_argument("ocsort.iou_threshold 必须在 [0, 1]");
    }
    if (delta_t < 1) {
        throw std::invalid_argument("ocsort.delta_t 必须 >= 1");
    }
    if (!std::isfinite(inertia) || inertia < 0.0) {
        throw std::invalid_argument("ocsort.inertia 必须为非负有限值");
    }
    if (use_byte &&
        (!std::isfinite(low_det_thresh) || low_det_thresh < 0.0 ||
         !(low_det_thresh < det_thresh))) {
        throw std::invalid_argument(
            "ocsort.use_byte=true 时要求 0 <= low_det_thresh < det_thresh");
    }
    if (!std::isfinite(gate_max_center_mahalanobis_sq) ||
        gate_max_center_mahalanobis_sq <= 0.0) {
        throw std::invalid_argument(
            "ocsort.gate_max_center_mahalanobis_sq 必须为正有限值");
    }
    if (!std::isfinite(gate_center_noise_ratio) ||
        gate_center_noise_ratio < 0.0) {
        throw std::invalid_argument(
            "ocsort.gate_center_noise_ratio 必须为非负有限值");
    }
    if (!std::isfinite(gate_min_center_noise_px) ||
        gate_min_center_noise_px < 0.0) {
        throw std::invalid_argument(
            "ocsort.gate_min_center_noise_px 必须为非负有限值");
    }
    if (!std::isfinite(gate_min_scale_ratio) ||
        gate_min_scale_ratio <= 0.0 ||
        !std::isfinite(gate_max_scale_ratio) ||
        gate_max_scale_ratio < gate_min_scale_ratio) {
        throw std::invalid_argument(
            "ocsort.gate_min_scale_ratio/gate_max_scale_ratio 必须满足 "
            "0 < min <= max 且有限");
    }
}

OcSort::OcSort(OcSortConfig config) : config_(config) {
    config_.Validate();
}

void OcSort::Reset() {
    tracks_.clear();
    snapshots_.clear();
    frame_count_ = 0;
    // 不复位 next_id_：超时/新架次重置后 track_id 继续单调递增，协调器只比较
    // 数值 track_id 的换轨判断才不会把新轨迹误认为旧轨迹（P1-11）。
}

std::size_t OcSort::MaxObservationCacheSize() const {
    std::size_t max_size = 0;
    for (const Track& track : tracks_) {
        max_size = std::max(max_size, track.observations.size());
    }
    return max_size;
}

void OcSort::PredictAll() {
    for (Track& track : tracks_) {
        // Coasting 预测策略（2026-12-30 P1-9 审计复核）：
        // - time_since_update 为上一帧连续漏检数；漏检后的前 4 次预测（0..3，覆盖
        //   漏检 1~3 帧后的重连帧）保持完整中心速度，按恒速度模型精确外推，避免
        //   高速目标短时遮挡后预测框滞后导致门控/IoU 拒配而换 ID；
        // - 第 5 次及以后（>=4）清零中心/面积速度，预测框冻结在 4×速度的外推位置，
        //   长时 Coast 的总漂移上界仍等于旧 ×0.75 几何衰减的 4×速度上界，不会持续
        //   飞出画面；重连时 KalmanFilter7::Unfreeze() 恢复冻结前状态做 ORU 回放，
        //   恢复后的真实速度估计不受影响。
        if (track.time_since_update >= 4) {
            track.kf.MutableState()[4] = 0.0;
            track.kf.MutableState()[5] = 0.0;
            track.kf.MutableState()[6] = 0.0;
        } else if (track.time_since_update > 0) {
            track.kf.MutableState()[6] = 0.0;
        } else if (track.kf.State()[6] + track.kf.State()[2] <= 0.0) {
            // 面积速度会把面积推成非正时先清零，避免下一帧出现负面积。
            track.kf.MutableState()[6] = 0.0;
        }
        track.kf.Predict();
        ++track.age;
        if (track.time_since_update > 0) {
            track.hit_streak = 0;
        }
        ++track.time_since_update;
    }

    // 预测框出现非有限值时删除该轨迹。
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [](const Track& track) {
                           return !IsFinite(StateToBox(track.kf.State()));
                       }),
        tracks_.end());
}

std::array<double, 2> OcSort::SpeedDirection(const OcSortBox& previous,
                                             const OcSortBox& current) {
    const double dy = current.center_y() - previous.center_y();
    const double dx = current.center_x() - previous.center_x();
    const double norm = std::sqrt(dy * dy + dx * dx) + kOcSortEpsilon;
    return {dy / norm, dx / norm};
}

std::optional<OcSortBox> OcSort::PreviousObservation(
    const Track& track) const {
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

bool OcSort::PassesUpdateGate(const Track& track,
                              const OcSortBox& predicted_box,
                              const OcSortBox& detection_box) const {
    if (!predicted_box.valid() || !detection_box.valid()) {
        return false;
    }
    const double predicted_w = predicted_box.width();
    const double predicted_h = predicted_box.height();
    // PredictAll 已令 time_since_update 自增：1 表示上一帧仍实测命中（活跃轨迹），
    // 大于 1 表示已连续漏检 missed_frames 帧。Coasting 期间框尺寸本身冻结且可能
    // 因遮挡恢复/快速接近出现真实尺度变化，故尺度门控只约束活跃轨迹。
    const int missed_frames = std::max(0, track.time_since_update - 1);
    if (missed_frames == 0) {
        const double width_ratio = detection_box.width() / predicted_w;
        const double height_ratio = detection_box.height() / predicted_h;
        if (width_ratio < config_.gate_min_scale_ratio ||
            width_ratio > config_.gate_max_scale_ratio ||
            height_ratio < config_.gate_min_scale_ratio ||
            height_ratio > config_.gate_max_scale_ratio) {
            return false;
        }
    }
    // 以预测框面积几何均值作为目标尺度，叠加最小中心观测噪声底后再计算马氏距离：
    // 轨迹越成熟/协方差越小，门控越紧；新建轨迹或 Coasting 协方差增大时自然放宽，
    // 真实快速机动/遮挡恢复仍可通过或转为新轨确认。
    const double predicted_scale = std::sqrt(predicted_w * predicted_h);
    const double center_noise =
        std::max(config_.gate_center_noise_ratio * predicted_scale,
                 config_.gate_min_center_noise_px);
    const double extra_center_variance = center_noise * center_noise;
    const double mahalanobis_sq = track.kf.CenterInnovationMahalanobisSquared(
        detection_box, extra_center_variance);
    return std::isfinite(mahalanobis_sq) &&
           mahalanobis_sq <= config_.gate_max_center_mahalanobis_sq;
}

bool OcSort::TrackUpdate(Track& track, const OcSortDetection& detection) {
    const OcSortBox box = detection.box();

    // 先做卡尔曼更新；失败（非有限测量/奇异协方差）时回滚由滤波器保证，本帧按
    // 未匹配进入 Coast，不得污染 last_observation/observations/hits/hit_streak。
    if (!track.kf.Update(BoxToZ(box))) {
        track.kf.UpdateMissing();
        track.hit_streak = 0;
        return false;
    }

    if (track.has_last_observation) {
        std::optional<OcSortBox> previous = PreviousObservation(track);
        if (!previous.has_value()) {
            previous = track.last_observation;
        }
        track.velocity = SpeedDirection(*previous, box);
        track.has_velocity = true;
    }

    track.last_observation = box;
    track.has_last_observation = true;
    track.observations[track.age] = box;
    // 长时飞行内存裁剪：PreviousObservation 只查 [age - delta_t, age - 1]
    // 或兜底取 rbegin()，因此早于 age - delta_t 的旧记录不会再被读取。
    const int min_kept_age = track.age - std::max(1, config_.delta_t);
    while (track.observations.size() > 1 &&
           track.observations.begin()->first < min_kept_age) {
        track.observations.erase(track.observations.begin());
    }

    track.time_since_update = 0;
    ++track.hits;
    ++track.hit_streak;
    if (track.hit_streak >= config_.min_hits) {
        track.confirmed = true;
    }
    track.confidence = detection.conf;
    track.cls_id = detection.cls_id;
    return true;
}

OcSort::Track OcSort::CreateTrack(const OcSortDetection& detection) {
    Track track;
    track.id = next_id_++;
    track.kf.Initiate(detection.box());
    // 创建帧本身就是第 1 次高分命中，min_hits=3 即连续 3 帧高分命中确认（不再多等 1 帧）；
    // 同时写入首帧 last_observation/observations，供第 2 帧起参与 OCM 与 OCR。
    track.hits = 1;
    track.hit_streak = 1;
    track.confirmed = (track.hit_streak >= config_.min_hits);
    track.last_observation = detection.box();
    track.has_last_observation = true;
    track.observations[0] = detection.box();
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
    const std::vector<OcSortDetection>& dets,
    const std::vector<OcSortBox>& track_boxes,
    const std::vector<std::array<double, 2>>& velocities,
    const std::vector<std::optional<OcSortBox>>& previous_observations) const {
    AssociationResult result;
    const int num_dets = static_cast<int>(dets.size());
    const int num_trks = static_cast<int>(track_boxes.size());
    if (num_trks == 0) {
        result.unmatched_dets.resize(static_cast<std::size_t>(num_dets));
        std::iota(result.unmatched_dets.begin(), result.unmatched_dets.end(), 0);
        return result;
    }
    if (num_dets == 0) {
        result.unmatched_trks.resize(static_cast<std::size_t>(num_trks));
        std::iota(result.unmatched_trks.begin(), result.unmatched_trks.end(), 0);
        return result;
    }

    const std::vector<OcSortBox> det_boxes = DetectionBoxes(dets);
    std::vector<std::vector<double>> similarity =
        ComputeOcSortSimilarityMatrix(config_.asso_metric, det_boxes,
                                      track_boxes);

    // OCM 方向一致性代价：per (det, track)。velocities 为 [dy, dx]。
    std::vector<std::vector<double>> angle_cost(
        static_cast<std::size_t>(num_dets),
        std::vector<double>(static_cast<std::size_t>(num_trks), 0.0));
    for (int j = 0; j < num_trks; ++j) {
        if (!previous_observations[static_cast<std::size_t>(j)].has_value()) {
            continue;
        }
        const OcSortBox& previous =
            *previous_observations[static_cast<std::size_t>(j)];
        const auto& velocity = velocities[static_cast<std::size_t>(j)];
        for (int i = 0; i < num_dets; ++i) {
            double dx = dets[static_cast<std::size_t>(i)].box().center_x() -
                        previous.center_x();
            double dy = dets[static_cast<std::size_t>(i)].box().center_y() -
                        previous.center_y();
            const double norm =
                std::sqrt(dx * dx + dy * dy) + kOcSortEpsilon;
            dx /= norm;
            dy /= norm;
            double cos_value = velocity[1] * dx + velocity[0] * dy;
            cos_value = std::clamp(cos_value, -1.0, 1.0);
            const double diff_angle =
                (kHalfPi - std::fabs(std::acos(cos_value))) / kPi;
            angle_cost[static_cast<std::size_t>(i)]
                      [static_cast<std::size_t>(j)] =
                diff_angle * config_.inertia *
                dets[static_cast<std::size_t>(i)].conf;
        }
    }

    // 更新前门控：预测框与检测框中心/尺度不一致的 (det, track) 对不参与关联，
    // 防止单帧野值或误关联进入 KF 更新；该轨迹随后按未匹配进入 Coast。
    for (int i = 0; i < num_dets; ++i) {
        for (int j = 0; j < num_trks; ++j) {
            if (!PassesUpdateGate(
                    tracks_[static_cast<std::size_t>(j)],
                    track_boxes[static_cast<std::size_t>(j)],
                    dets[static_cast<std::size_t>(i)].box())) {
                similarity[static_cast<std::size_t>(i)]
                          [static_cast<std::size_t>(j)] = kGatedPairSimilarity;
                angle_cost[static_cast<std::size_t>(i)]
                          [static_cast<std::size_t>(j)] = 0.0;
            }
        }
    }

    // 捷径：相似度阈值矩阵每行/列至多 1 个真值时直接采用。
    int max_row_count = 0;
    int max_col_count = 0;
    for (int i = 0; i < num_dets; ++i) {
        int count = 0;
        for (int j = 0; j < num_trks; ++j) {
            if (similarity[static_cast<std::size_t>(i)]
                          [static_cast<std::size_t>(j)] >
                config_.iou_threshold) {
                ++count;
            }
        }
        max_row_count = std::max(max_row_count, count);
    }
    for (int j = 0; j < num_trks; ++j) {
        int count = 0;
        for (int i = 0; i < num_dets; ++i) {
            if (similarity[static_cast<std::size_t>(i)]
                          [static_cast<std::size_t>(j)] >
                config_.iou_threshold) {
                ++count;
            }
        }
        max_col_count = std::max(max_col_count, count);
    }

    std::vector<std::pair<int, int>> assigned;
    if (max_row_count == 1 && max_col_count == 1) {
        for (int i = 0; i < num_dets; ++i) {
            for (int j = 0; j < num_trks; ++j) {
                if (similarity[static_cast<std::size_t>(i)]
                              [static_cast<std::size_t>(j)] >
                    config_.iou_threshold) {
                    assigned.emplace_back(i, j);
                }
            }
        }
    } else {
        std::vector<std::vector<double>> cost(
            static_cast<std::size_t>(num_dets),
            std::vector<double>(static_cast<std::size_t>(num_trks), 0.0));
        for (int i = 0; i < num_dets; ++i) {
            for (int j = 0; j < num_trks; ++j) {
                cost[static_cast<std::size_t>(i)]
                    [static_cast<std::size_t>(j)] =
                    -(similarity[static_cast<std::size_t>(i)]
                                [static_cast<std::size_t>(j)] +
                      angle_cost[static_cast<std::size_t>(i)]
                                [static_cast<std::size_t>(j)]);
            }
        }
        const std::vector<int> assignment = LinearAssignment(cost);
        for (int i = 0; i < num_dets; ++i) {
            const int j = assignment[static_cast<std::size_t>(i)];
            if (j >= 0) {
                assigned.emplace_back(i, j);
            }
        }
    }

    std::vector<char> det_assigned(static_cast<std::size_t>(num_dets), 0);
    std::vector<char> trk_assigned(static_cast<std::size_t>(num_trks), 0);
    for (const auto& pair : assigned) {
        det_assigned[static_cast<std::size_t>(pair.first)] = 1;
        trk_assigned[static_cast<std::size_t>(pair.second)] = 1;
    }
    for (int i = 0; i < num_dets; ++i) {
        if (!det_assigned[static_cast<std::size_t>(i)]) {
            result.unmatched_dets.push_back(i);
        }
    }
    for (int j = 0; j < num_trks; ++j) {
        if (!trk_assigned[static_cast<std::size_t>(j)]) {
            result.unmatched_trks.push_back(j);
        }
    }
    for (const auto& pair : assigned) {
        if (similarity[static_cast<std::size_t>(pair.first)]
                      [static_cast<std::size_t>(pair.second)] <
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
        // 只对外输出“已确认且本帧实测命中”的轨迹：
        // - 未确认轨迹不会提前对外输出；
        // - 已确认（含已锁定）轨迹漏检后只要重新命中 1 帧立即输出，无需再重凑 min_hits 帧，
        //   避免已锁定目标短时漏检恢复后被卡死在 COASTING。
        if (it->time_since_update != 0 || !it->confirmed) {
            continue;
        }
        const OcSortBox box = it->has_last_observation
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
        snapshot.has_last_observation = has_observation;
        snapshot.last_box =
            has_observation ? track.last_observation : snapshot.state_box;
        snapshot.predicted = track.time_since_update > 0;
        snapshot.box =
            snapshot.predicted ? snapshot.state_box : snapshot.last_box;
        snapshot.score = has_observation ? track.confidence : -1.0;
        snapshot.raw_confidence = track.confidence;
        snapshot.hits = track.hits;
        snapshot.hit_streak = track.hit_streak;
        snapshot.age = track.age;
        snapshot.time_since_update = track.time_since_update;
        snapshot.confirmed = track.confirmed;
        snapshot.mature = track.time_since_update == 0 && track.confirmed &&
                          track.hit_streak >= config_.min_hits;
        snapshot.cls_id = track.cls_id;
        snapshot.velocity = track.velocity;
        snapshot.has_velocity = track.has_velocity;
        snapshot.kf_velocity = {track.kf.State()[4], track.kf.State()[5]};
        snapshots_.push_back(snapshot);
    }
}

std::vector<TrackOutput> OcSort::Update(
    const std::vector<OcSortDetection>& detections) {
    // 过滤非有限/退化检测；分数只在下面按 det_thresh / low_det_thresh 划分主关联与 BYTE。
    std::vector<OcSortDetection> valid_detections;
    valid_detections.reserve(detections.size());
    for (const OcSortDetection& detection : detections) {
        if (!IsFinite(detection) || !detection.box().valid()) {
            continue;
        }
        valid_detections.push_back(detection);
    }

    ++frame_count_;
    std::vector<OcSortDetection> high;
    std::vector<OcSortDetection> low;
    high.reserve(valid_detections.size());
    for (const OcSortDetection& detection : valid_detections) {
        if (detection.conf >= config_.det_thresh) {
            high.push_back(detection);
        } else if (config_.use_byte &&
                   detection.conf >= config_.low_det_thresh) {
            low.push_back(detection);
        }
    }

    PredictAll();

    std::vector<OcSortBox> predicted_boxes;
    std::vector<std::array<double, 2>> velocities;
    std::vector<std::optional<OcSortBox>> previous_observations;
    std::vector<OcSortBox> last_boxes;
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
            (void)TrackUpdate(
                tracks_[static_cast<std::size_t>(match.second)],
                high[static_cast<std::size_t>(match.first)]);
        }
    }

    // BYTE：低分框仅与“已确认（confirmed）”的未匹配存活轨迹二次关联：
    // 既让已锁定真目标在运动模糊低分时续命不断锁，又杜绝“1 帧背景误检 + 若干低分噪声”
    // 把未确认假目标抬进成熟并锁死背景。
    if (config_.use_byte && !low.empty() &&
        !association.unmatched_trks.empty()) {
        std::vector<int> byte_track_indices;
        std::vector<OcSortBox> unmatched_track_boxes;
        byte_track_indices.reserve(association.unmatched_trks.size());
        unmatched_track_boxes.reserve(association.unmatched_trks.size());
        for (const int track_index : association.unmatched_trks) {
            if (!tracks_[static_cast<std::size_t>(track_index)].confirmed) {
                continue;
            }
            byte_track_indices.push_back(track_index);
            unmatched_track_boxes.push_back(
                predicted_boxes[static_cast<std::size_t>(track_index)]);
        }
        if (!byte_track_indices.empty()) {
            std::vector<std::vector<double>> similarity =
                ComputeOcSortSimilarityMatrix(config_.asso_metric,
                                              DetectionBoxes(low),
                                              unmatched_track_boxes);
            for (std::size_t i = 0; i < similarity.size(); ++i) {
                for (std::size_t j = 0; j < similarity[i].size(); ++j) {
                    const int track_index = byte_track_indices[j];
                    if (!PassesUpdateGate(
                            tracks_[static_cast<std::size_t>(track_index)],
                            unmatched_track_boxes[j], low[i].box())) {
                        similarity[i][j] = kGatedPairSimilarity;
                    }
                }
            }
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
                for (std::size_t i = 0; i < cost.size(); ++i) {
                    for (std::size_t j = 0; j < cost[i].size(); ++j) {
                        cost[i][j] = -similarity[i][j];
                    }
                }
                const std::vector<int> assignment = LinearAssignment(cost);
                std::vector<int> matched_tracks;
                for (std::size_t i = 0; i < assignment.size(); ++i) {
                    const int trk_local = assignment[i];
                    if (trk_local < 0 ||
                        similarity[i][static_cast<std::size_t>(trk_local)] <
                            config_.iou_threshold) {
                        continue;
                    }
                    const int track_index =
                        byte_track_indices[static_cast<std::size_t>(trk_local)];
                    (void)TrackUpdate(
                        tracks_[static_cast<std::size_t>(track_index)], low[i]);
                    matched_tracks.push_back(track_index);
                }
                if (!matched_tracks.empty()) {
                    RemoveAndSort(association.unmatched_trks, matched_tracks);
                }
            }
        }
    }

    // OCR：未匹配高分检测与未匹配轨迹的最近观测框再关联一次。
    if (!association.unmatched_dets.empty() &&
        !association.unmatched_trks.empty()) {
        std::vector<OcSortBox> left_det_boxes;
        std::vector<OcSortBox> left_trk_boxes;
        left_det_boxes.reserve(association.unmatched_dets.size());
        left_trk_boxes.reserve(association.unmatched_trks.size());
        for (const int det_index : association.unmatched_dets) {
            left_det_boxes.push_back(
                high[static_cast<std::size_t>(det_index)].box());
        }
        for (const int track_index : association.unmatched_trks) {
            left_trk_boxes.push_back(
                last_boxes[static_cast<std::size_t>(track_index)]);
        }
        std::vector<std::vector<double>> similarity =
            ComputeOcSortSimilarityMatrix(config_.asso_metric, left_det_boxes,
                                          left_trk_boxes);
        for (std::size_t i = 0; i < similarity.size(); ++i) {
            const int det_index = association.unmatched_dets[i];
            for (std::size_t j = 0; j < similarity[i].size(); ++j) {
                const int track_index = association.unmatched_trks[j];
                if (!PassesUpdateGate(
                        tracks_[static_cast<std::size_t>(track_index)],
                        predicted_boxes[static_cast<std::size_t>(track_index)],
                        high[static_cast<std::size_t>(det_index)].box())) {
                    similarity[i][j] = kGatedPairSimilarity;
                }
            }
        }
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
            for (std::size_t i = 0; i < cost.size(); ++i) {
                for (std::size_t j = 0; j < cost[i].size(); ++j) {
                    cost[i][j] = -similarity[i][j];
                }
            }
            const std::vector<int> assignment = LinearAssignment(cost);
            std::vector<int> matched_dets;
            std::vector<int> matched_tracks;
            for (std::size_t i = 0; i < assignment.size(); ++i) {
                const int trk_local = assignment[i];
                if (trk_local < 0 ||
                    similarity[i][static_cast<std::size_t>(trk_local)] <
                        config_.iou_threshold) {
                    continue;
                }
                const int det_index = association.unmatched_dets[i];
                const int track_index =
                    association.unmatched_trks[static_cast<std::size_t>(trk_local)];
                (void)TrackUpdate(
                    tracks_[static_cast<std::size_t>(track_index)],
                    high[static_cast<std::size_t>(det_index)]);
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

    // 仍未匹配的轨迹进入/继续 coasting；必须在所有关联结束后只调用一次。
    for (const int track_index : association.unmatched_trks) {
        tracks_[static_cast<std::size_t>(track_index)].kf.UpdateMissing();
    }

    // 只有高分未匹配检测可以新建轨迹。
    for (const int det_index : association.unmatched_dets) {
        tracks_.push_back(
            CreateTrack(high[static_cast<std::size_t>(det_index)]));
    }

    const std::vector<TrackOutput> outputs = CollectOutputs();
    RemoveDeadTracks();
    BuildSnapshots();
    return outputs;
}

}  // namespace drone::perception
