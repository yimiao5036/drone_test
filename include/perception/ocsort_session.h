#pragma once

// =============================================================================
// ocsort_session.h —— 主工程 YOLO 观测 → OC-SORT → 单目标锁定会话封装
//
// 自 oc_sort_pc/include/ocsort_pc/tracking_session.h 移植至主工程。
// =============================================================================

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "common/types.h"
#include "perception/lock_state_machine.h"
#include "perception/ocsort.h"
#include "perception/yolo_observation_adapter.h"

namespace drone::perception {

struct OcSortSessionConfig {
    OcSortConfig ocsort;
    LockStateMachineConfig lock;
    YoloAdapterConfig adapter;

    void Validate() const;
};

/// 单帧 OC-SORT 会话处理结果。
struct OcSortFrameResult {
    std::vector<OcSortDetection> detections;  ///< 过滤/clamp 后的检测
    std::vector<TrackOutput> tracks;          ///< OC-SORT 对外确认输出
    std::vector<TrackSnapshot> snapshots;     ///< 全部存活轨迹（含 coasting）
    LockState state = LockState::kSearching;
    std::optional<int> locked_id;
    int lost_frames = 0;
    std::optional<OcSortBox> coast_box;
    std::vector<std::pair<double, double>> trail;
    double oc_sort_ms = 0.0;                  ///< tracker.Update 纯跟踪耗时
    std::optional<double> yolo_ms;            ///< 上游 YOLO 推理耗时
    uint64_t frame_sequence = 0;
    int frame_width = 0;
    int frame_height = 0;
};

class OcSortSession {
public:
    explicit OcSortSession(
        OcSortSessionConfig config = OcSortSessionConfig{});

    /// 处理一帧主工程 YOLO 观测；空检测帧也必须调用。
    OcSortFrameResult Process(
        const common::VisualTargetObservation& observation);

    void Reset();

    const OcSort& Tracker() const { return tracker_; }
    const LockStateMachine& Lock() const { return lock_; }
    const OcSortSessionConfig& GetConfig() const { return config_; }

private:
    OcSortSessionConfig config_;
    OcSort tracker_;
    LockStateMachine lock_;
};

}  // namespace drone::perception
