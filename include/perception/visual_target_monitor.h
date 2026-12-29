#pragma once

// =============================================================================
// visual_target_monitor.h —— 视觉目标追踪与稳定性判定（OC-SORT）
//
// 职责：
//   消费 YoloDetector 的帧级观测（VisualTargetObservation），内部驱动 OC-SORT
//   多目标跟踪器（ORU / BYTE / OCR / OCM + 7 维卡尔曼）与单目标锁定状态机
//   （SEARCHING / LOCKED / COASTING），映射并发布主工程标准
//   VisualTargetStatus（SEARCHING / ACQUIRING / LOCKED / LOST；COASTING 对应
//   LOCKED + is_predicted=true）。
//
// 边界：
//   - 不做像素到空间坐标转换，不消费双目、光流或 PX4 姿态；
//   - 不产生 ControlIntent / Px4Setpoint，属于观测与状态输出模块；
//   - 不修改 oc_sort_pc/ 或 target_tracker/ 独立子工程。
//
// 数据流：
//   Topic<VisualTargetObservation> ──► VisualTargetMonitor ──► Topic<VisualTargetStatus>
//
// 线程模型：独立消费线程。Stop() 先置停止标志、再 Reset 订阅唤醒等待、最后 join。
// 仅 last_status_ 由互斥锁保护供跨线程读取，其余状态为线程独占。
// =============================================================================

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "common/topic.h"
#include "common/types.h"
#include "perception/ocsort_session.h"

namespace drone::perception {

/// 视觉目标追踪与稳定性判定配置。
/// OC-SORT / Lock / Adapter 默认参数与 oc_sort_pc 实拍验证配置对齐。
struct VisualTargetMonitorConfig {
    std::size_t input_queue_capacity = 2;              ///< 观测订阅队列容量（丢最旧）
    std::chrono::milliseconds publish_interval{100};   ///< 无新观测时的心跳发布周期
    /// 观测超时：超过该时间未收到任何观测（含无目标观测）判定为数据中断。
    /// 用于区分“本帧无目标”与“YOLO 线程已停止或卡死”。
    std::chrono::milliseconds observation_timeout{500};
    /// OC-SORT 核心配置（默认：det_thresh=0.35, max_age=45, min_hits=3,
    /// iou_threshold=0.20, delta_t=3, inertia=0.15, use_byte=true, low_det_thresh=0.10）。
    OcSortConfig ocsort;
    /// 单目标锁定状态机配置（默认：max_lost_frames=15, trail_length=30, selection=center）。
    LockStateMachineConfig lock;
    /// YOLO 观测适配配置（默认：target_class_id=0；置信度分层由 YOLO/OC-SORT 负责）。
    YoloAdapterConfig adapter;
    /// 状态变化日志的最小间隔（按时间节流，确保最终状态不丢失）。
    std::chrono::milliseconds transition_log_interval{1000};
    /// 周期性状态摘要日志间隔。
    std::chrono::milliseconds status_log_interval{5000};

    void Validate() const;
};

/// 视觉目标追踪与稳定性判定部件（基于 OC-SORT，不直接输出控制）。
class VisualTargetMonitor final {
public:
    explicit VisualTargetMonitor(
        VisualTargetMonitorConfig config = VisualTargetMonitorConfig{});
    ~VisualTargetMonitor();

    VisualTargetMonitor(const VisualTargetMonitor&) = delete;
    VisualTargetMonitor& operator=(const VisualTargetMonitor&) = delete;

    /// 启动消费线程。未绑定输入时返回 false，不静默空转。
    bool Start();
    /// 停止并 join；幂等。
    void Stop();
    bool IsRunning() const;

    /// 绑定帧级观测输入主题（IYoloDetector::ObservationOutput()）。须在 Start 前调用。
    void SetInput(common::Topic<common::VisualTargetObservation>& input);

    /// 稳定性状态输出主题。
    common::Topic<common::VisualTargetStatus>& StatusOutput();
    /// 最近一次发布的稳定性状态（线程安全拷贝）。
    common::VisualTargetStatus LastStatus() const;

    /// 累计消费的观测数（等于 YOLO 成功推理帧数）。
    uint64_t ObservationCount() const;
    /// 累计状态转换次数；远大于预期值时说明检测在间歇抖动。
    uint64_t StateTransitionCount() const;
    /// 累计错误次数（观测超时、多候选等异常）。
    uint64_t ErrorCount() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::perception
