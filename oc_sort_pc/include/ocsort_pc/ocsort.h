#pragma once

// OC-SORT 多目标跟踪器（C++17，纯标准库）。
//
// 行为对齐 Python 参考实现 oc_sort_probe/scripts/ocsort.py：
//   - 7 维卡尔曼 + ORU（由 KalmanFilter7 提供）；
//   - 主关联：相似度 + OCM 方向一致性，匈牙利分配；
//   - BYTE 低分框二次关联（低分框只续命、不能新建轨迹）；
//   - OCR：未匹配轨迹用最近观测框再关联一次；
//   - 空检测帧也必须调用 Update({})，推进预测与 coasting；
//   - 对外 ID 从 1 开始，Reset() 后重新从 1 开始。

#include <array>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "ocsort_pc/geometry.h"
#include "ocsort_pc/kalman_filter7.h"

namespace ocsort_pc {

struct OcSortConfig {
    /// 高分检测门限；>= det_thresh 进入主关联。
    double det_thresh = 0.45;
    /// 轨迹连续未匹配多少帧后删除（time_since_update > max_age 删除）。
    int max_age = 45;
    /// 连续命中达到该值才视为已确认轨迹。
    int min_hits = 3;
    /// 关联相似度门限（按 asso_metric 选择的度量解释）。
    double iou_threshold = 0.20;
    /// OCM 方向一致性回溯帧数。
    int delta_t = 3;
    /// 关联相似度度量：iou/giou/diou/ciou/ct_dist。
    AssociationMetric asso_metric = AssociationMetric::kIou;
    /// OCM 方向一致性权重。
    double inertia = 0.15;
    /// 是否启用 BYTE 低分框二次关联。
    bool use_byte = true;
    /// BYTE 低分框下限（闭区间）；需满足 0 <= low_det_thresh < det_thresh。
    double low_det_thresh = 0.10;
};

/// OC-SORT 本帧对外输出（已确认且本帧命中，或开头 min_hits 帧）。
struct TrackOutput {
    int id = 0;
    Box box;
};

/// 单条存活轨迹的内部快照（含 coasting 轨迹），供锁定状态机与调试使用。
struct TrackSnapshot {
    int id = 0;
    Box box;         ///< 本帧最佳框：预测中取 state_box，否则取 last_box
    Box state_box;   ///< 7 维卡尔曼状态框
    Box last_box;    ///< 最近观测框；无观测时等于 state_box
    double score = -1.0;
    int hits = 0;
    int hit_streak = 0;
    int age = 0;
    int time_since_update = 0;
    bool mature = false;    ///< time_since_update==0 && hit_streak>=min_hits
    bool predicted = false; ///< 本帧处于 coasting
    int cls_id = 0;
    std::array<double, 2> velocity{0.0, 0.0};
    bool has_velocity = false;
};

class OcSort {
public:
    explicit OcSort(OcSortConfig config = OcSortConfig{});

    /// 推进一帧。空帧必须调用 Update({})，不能跳过。
    std::vector<TrackOutput> Update(
        const std::vector<Detection>& detections);

    void Reset();

    /// 所有存活轨迹的只读快照（不含刚超过 max_age 的轨迹）。
    const std::vector<TrackSnapshot>& Snapshots() const { return snapshots_; }
    int ActiveCount() const { return static_cast<int>(tracks_.size()); }
    int FrameCount() const { return frame_count_; }
    const OcSortConfig& GetConfig() const { return config_; }

private:
    struct Track {
        KalmanFilter7 kf;
        int id = 0;
        int time_since_update = 0;
        int hits = 0;
        int hit_streak = 0;
        int age = 0;
        double confidence = 0.0;
        int cls_id = 0;
        bool has_last_observation = false;
        Box last_observation;
        std::map<int, Box> observations;
        std::array<double, 2> velocity{0.0, 0.0};
        bool has_velocity = false;
    };

    struct AssociationResult {
        std::vector<std::pair<int, int>> matches;  ///< (det, track)
        std::vector<int> unmatched_dets;
        std::vector<int> unmatched_trks;
    };

    void PredictAll();
    void TrackUpdate(Track& track, const Detection& detection);
    Track CreateTrack(const Detection& detection);
    void RemoveDeadTracks();
    void BuildSnapshots();
    std::vector<TrackOutput> CollectOutputs() const;

    AssociationResult Associate(
        const std::vector<Detection>& dets,
        const std::vector<Box>& track_boxes,
        const std::vector<std::array<double, 2>>& velocities,
        const std::vector<std::optional<Box>>& previous_observations) const;

    std::optional<Box> PreviousObservation(const Track& track) const;
    static std::array<double, 2> SpeedDirection(const Box& previous,
                                                const Box& current);
    static void RemoveAndSort(std::vector<int>& values,
                              const std::vector<int>& removed);

    OcSortConfig config_;
    std::vector<Track> tracks_;
    std::vector<TrackSnapshot> snapshots_;
    int next_id_ = 1;
    int frame_count_ = 0;
};

}  // namespace ocsort_pc
