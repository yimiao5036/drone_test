#pragma once

// 主工程 YOLO 帧级观测 → OC-SORT → 单目标锁定状态机。
//
// 这是与主工程 YoloDetector 的正式接入口：
//   OcSortSession session;
//   const auto result = session.Process(observation);
// 不需要本子工程实现任何 YOLO 推理，也不需要修改主工程 YOLO 输出类型。
//
// 离线 CSV 回放只是用 DetectionCsvSource 构造同样的
// drone::common::VisualTargetObservation 后调用同一 Process()。

#include <optional>
#include <utility>
#include <vector>

#include "common/types.h"
#include "ocsort_pc/lock_state_machine.h"
#include "ocsort_pc/ocsort.h"
#include "ocsort_pc/yolo_observation_adapter.h"

namespace ocsort_pc {

struct TrackingSessionConfig {
    OcSortConfig ocsort;
    LockStateMachineConfig lock;
    YoloAdapterConfig adapter;
};

/// 单帧处理结果，供离线可视化或后续集成直接使用。
struct FrameResult {
    std::vector<Detection> detections;      ///< 经目标类别/阈值/clamp 后的检测
    std::vector<TrackOutput> tracks;        ///< OC-SORT 对外确认输出
    std::vector<TrackSnapshot> snapshots;   ///< 全部存活轨迹（含 coasting）
    LockState state = LockState::kSearching;
    std::optional<int> locked_id;
    int lost_frames = 0;
    std::optional<Box> coast_box;
    std::vector<std::pair<double, double>> trail;
    double oc_sort_ms = 0.0;                ///< 仅 tracker.Update 的纯跟踪耗时
    std::optional<double> yolo_ms;          ///< 主工程 observation 的推理耗时
    uint64_t frame_sequence = 0;
    int frame_width = 0;
    int frame_height = 0;
};

class OcSortSession {
public:
    explicit OcSortSession(
        TrackingSessionConfig config = TrackingSessionConfig{});

    /// 处理一帧主工程 YOLO 观测；无检测的帧也必须调用。
    FrameResult Process(
        const drone::common::VisualTargetObservation& observation);

    void Reset();

    const OcSort& Tracker() const { return tracker_; }
    const LockStateMachine& Lock() const { return lock_; }
    const TrackingSessionConfig& GetConfig() const { return config_; }

private:
    TrackingSessionConfig config_;
    OcSort tracker_;
    LockStateMachine lock_;
};

}  // namespace ocsort_pc
