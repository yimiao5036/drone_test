#pragma once

// =============================================================================
// ocsort.h —— OC-SORT 多目标跟踪器（C++17，纯标准库）
//
// 自 oc_sort_pc/include/ocsort_pc/ocsort.h 移植至主工程并做机载长时加固：
//   - 7 维卡尔曼 + ORU（KalmanFilter7，常量内存）；
//   - 主关联：相似度 + OCM 方向一致性，匈牙利分配；
//   - BYTE 低分框二次关联（低分框仅续命已有轨迹，不新建轨迹）；
//   - OCR：未匹配高分检测与未匹配轨迹最近观测框二次关联；
//   - 更新前野值/误关联门控：预测框中心新息的马氏距离（含尺度相关噪声底）与
//     活跃轨迹尺度一致性检查；不通过观测不进入 KF 更新，原轨迹按未匹配进入 Coast，
//     高分未匹配检测可新建轨迹并在连续命中后确认（真实快速机动可切换为新轨）；
//   - Track::observations 按 delta_t 窗口即时裁剪，长时飞行内存 O(1)；
//   - TrackSnapshot 额外暴露卡尔曼中心像素速度 kf_velocity [vx, vy]（px/帧）
//     及创建/匹配置信度 raw_confidence，供主工程 VisualTargetStatus 与图传稳框使用。
// =============================================================================

#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "perception/kalman_filter7.h"
#include "perception/ocsort_geometry.h"

namespace drone::perception {

/// OC-SORT 更新前野值/误关联门控默认参数（单一事实来源，后续可接入配置）。
/// 位置门控：预测中心 2 维新息马氏距离平方上限，χ²(2, 0.9999) = 18.420680743952367。
inline constexpr double kOcSortGateMaxCenterMahalanobisSq =
    18.420680743952367;
/// 中心观测噪声底比例：sigma_floor = ratio * sqrt(pred_w * pred_h)（默认 5%）。
/// 官方 KF 的 R=1/px²、Q=1 使稳态位置方差仅约 0.65px²，若不叠加尺度相关噪声底，
/// 5~10px 的正常检测抖动也会被当成野值；5% + 3px 下限下 40px 框允许约 14px
/// 中心新息，同时 55px/-35px 跳变对不超过约 300px 的预测框仍会被拒收。
inline constexpr double kOcSortGateCenterNoiseRatio = 0.05;
/// 中心观测噪声底的最小像素标准差（默认 3px）：小目标框（如 40px）按 5% 仅 2px，
/// 需保留对正常检测抖动/轻微机动的容忍（叠加后 40px 框约允许 14px 中心新息）。
inline constexpr double kOcSortGateMinCenterNoisePx = 3.0;
/// 活跃轨迹（上一帧仍实测命中）单帧尺度一致性门控：检测/预测宽、高比上下限。
inline constexpr double kOcSortGateMinScaleRatio = 0.5;
inline constexpr double kOcSortGateMaxScaleRatio = 2.0;

struct OcSortConfig {
    /// 高分检测门限；>= det_thresh 进入主关联并可新建轨迹（默认 0.35）。
    double det_thresh = 0.35;
    /// 轨迹连续未匹配超过该帧数后删除（time_since_update > max_age 删除）。
    int max_age = 45;
    /// 连续命中达到该值才视为已确认（mature）轨迹。
    int min_hits = 3;
    /// 关联相似度门限（按 asso_metric 解释）。
    double iou_threshold = 0.20;
    /// OCM 方向一致性回溯帧数。
    int delta_t = 3;
    /// 关联相似度度量：iou/giou/diou/ciou/ct_dist。
    AssociationMetric asso_metric = AssociationMetric::kIou;
    /// OCM 方向一致性权重。
    double inertia = 0.15;
    /// 是否启用 BYTE 低分框二次关联。
    bool use_byte = true;
    /// BYTE 低分框下限（闭区间）；use_byte=true 时要求 0 <= low_det_thresh < det_thresh。
    double low_det_thresh = 0.10;
    /// 测量更新前位置门控：预测中心马氏距离平方上限（2 自由度卡方分布；默认
    /// χ²(2, 0.9999)=18.4207，必须为正有限值）。
    double gate_max_center_mahalanobis_sq =
        kOcSortGateMaxCenterMahalanobisSq;
    /// 位置门控最小中心观测噪声比例（相对预测框 sqrt(w*h)；>=0，最终噪声底与
    /// gate_min_center_noise_px 取较大者）。
    double gate_center_noise_ratio = kOcSortGateCenterNoiseRatio;
    /// 中心观测噪声底的最小像素标准差（>=0，需与比例噪声底取较大者）。
    double gate_min_center_noise_px = kOcSortGateMinCenterNoisePx;
    /// 活跃轨迹尺度一致性门控（检测/预测宽、高比各自须在 [min,max]；Coasting 跳过）。
    double gate_min_scale_ratio = kOcSortGateMinScaleRatio;
    double gate_max_scale_ratio = kOcSortGateMaxScaleRatio;

    void Validate() const;
};

/// OC-SORT 本帧对外确认输出。
struct TrackOutput {
    int id = 0;
    OcSortBox box;
};

/// 单条存活轨迹的只读快照（含 coasting 轨迹），供锁定状态机与主工程监控使用。
struct TrackSnapshot {
    int id = 0;
    OcSortBox box;         ///< 本帧最佳框：预测中取 state_box，否则取 last_box
    OcSortBox state_box;   ///< 7 维卡尔曼状态框（平滑/外推）
    OcSortBox last_box;    ///< 最近实测观测框；无实测更新时等于 state_box
    double score = -1.0;   ///< 官方口径分数：有实测更新时为置信度，创建首帧为 -1
    double raw_confidence = 0.0;  ///< 轨迹最近一次创建或匹配的检测置信度 [0,1]
    bool has_last_observation = false;  ///< 是否至少完成过一次实测更新
    int hits = 0;
    int hit_streak = 0;
    int age = 0;
    int time_since_update = 0;
    bool confirmed = false;  ///< 是否曾连续命中达到 min_hits（确认后才允许 BYTE 续命与 1 帧重连）
    bool mature = false;     ///< time_since_update==0 && confirmed && hit_streak>=min_hits
    bool predicted = false;  ///< 本帧处于 coasting（time_since_update>0）
    int cls_id = 0;
    std::array<double, 2> velocity{0.0, 0.0};     ///< OCM 归一化方向 [dy, dx]
    bool has_velocity = false;
    std::array<double, 2> kf_velocity{0.0, 0.0};  ///< 卡尔曼中心像素速度 [vx, vy]（px/帧）
};

class OcSort {
public:
    explicit OcSort(OcSortConfig config = OcSortConfig{});

    /// 推进一帧。空帧必须调用 Update({})，不能跳过。
    std::vector<TrackOutput> Update(
        const std::vector<OcSortDetection>& detections);

    /// 清空轨迹并复位帧计数；track_id 保持单调递增、跨 Reset 不复用，
    /// 使协调器按数值 track_id 判换轨在超时/新架次重置后仍可靠。
    void Reset();

    /// 所有存活轨迹的只读快照（不含刚超过 max_age 被回收的轨迹）。
    const std::vector<TrackSnapshot>& Snapshots() const { return snapshots_; }
    int ActiveCount() const { return static_cast<int>(tracks_.size()); }
    int FrameCount() const { return frame_count_; }
    const OcSortConfig& GetConfig() const { return config_; }
    /// 诊断用：当前所有存活轨迹中 observations 缓存的最大条目数（验证长时有界）。
    std::size_t MaxObservationCacheSize() const;

private:
    struct Track {
        KalmanFilter7 kf;
        int id = 0;
        int time_since_update = 0;
        int hits = 0;
        int hit_streak = 0;
        bool confirmed = false;
        int age = 0;
        double confidence = 0.0;
        int cls_id = 0;
        bool has_last_observation = false;
        OcSortBox last_observation;
        std::map<int, OcSortBox> observations;
        std::array<double, 2> velocity{0.0, 0.0};
        bool has_velocity = false;
    };

    struct AssociationResult {
        std::vector<std::pair<int, int>> matches;  ///< (det, track)
        std::vector<int> unmatched_dets;
        std::vector<int> unmatched_trks;
    };

    void PredictAll();
    /// 返回 false 表示卡尔曼测量更新失败（数值奇异/非有限），此时只进入 Coast，
    /// 不提交 last_observation/observations/hits 等实测记账。
    bool TrackUpdate(Track& track, const OcSortDetection& detection);
    Track CreateTrack(const OcSortDetection& detection);
    void RemoveDeadTracks();
    void BuildSnapshots();
    std::vector<TrackOutput> CollectOutputs() const;

    AssociationResult Associate(
        const std::vector<OcSortDetection>& dets,
        const std::vector<OcSortBox>& track_boxes,
        const std::vector<std::array<double, 2>>& velocities,
        const std::vector<std::optional<OcSortBox>>& previous_observations) const;

    std::optional<OcSortBox> PreviousObservation(const Track& track) const;
    /// 更新前门控：预测框中心新息马氏门控 + 活跃轨迹尺度一致性。
    bool PassesUpdateGate(const Track& track, const OcSortBox& predicted_box,
                          const OcSortBox& detection_box) const;
    static std::array<double, 2> SpeedDirection(const OcSortBox& previous,
                                                const OcSortBox& current);
    static void RemoveAndSort(std::vector<int>& values,
                              const std::vector<int>& removed);

    OcSortConfig config_;
    std::vector<Track> tracks_;
    std::vector<TrackSnapshot> snapshots_;
    /// 轨迹 ID 分配器：构造后从 1 开始单调递增，Reset() 不清零（防换轨误判）。
    int next_id_ = 1;
    int frame_count_ = 0;
};

}  // namespace drone::perception
