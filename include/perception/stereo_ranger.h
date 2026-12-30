#pragma once

// =============================================================================
// stereo_ranger.h —— 双目测距组件（v2：稀疏 Census 路线）
//
// 对应设计：docs/superpowers/specs/2026-10-10-双目测距v2-稀疏Census-design.md §3
//
// 职责：订阅左目检测框与左右目原始帧（基准图=SBS右半=左目Topic，辅助图=
//   SBS左半），按 frame_sequence 把检测成批、按时间窗把左右帧配对，交
//   StereoRangerCore 测距。生产主程序同时接线 VisualTargetStatus：只对当前
//   LOCKED 且非预测主目标的同帧未平滑原始框测距并发布；未接线该输入时保留
//   旧 Top-K 兼容模式（独立探针/旧单测）。
//
// 数据流：
//   Topic<DetectionResult>(左,kDetection)        ─┐
//   Topic<FrameHandle>(基准,kDecodedFrameLeft)   ─┼─► StereoRanger
//   Topic<FrameHandle>(辅助,kDecodedFrameRight)  ─┤
//   Topic<VisualTargetStatus>(可选主目标过滤)     ─┘
//                                            Topic<StereoTargetDistance>
//                                                        ▼
//                     PrimaryTargetRangeBinder → 主目标绑定距离
//                     （FrameCompositor 显示 / MissionStateMachine 融合）
//
// 帧/批次配对语义：
//   - 帧环形缓冲（深度 frame_buffer_depth，受拆分器内存池容量约束）：左右帧
//     按 |Δt|≤pair_window 时间邻接配对（拆分器左右帧时间差实测 0~1ms）；
//   - 检测按 frame_sequence 成批：新序号的首条检测到达、或 settle 超时后批次
//     闭合；闭合批次按序处理；
//   - 主目标过滤模式：仅保留与同帧锁定主目标原始框一致的那一只检测参与测距，
//     并把 VisualTargetStatus.track_id 写入该检测/输出（供下游相对目标估计按
//     track_id 关联；核心只输出单帧原始深度，不做跨帧时序状态）；
//     未锁定/预测/无匹配批次直接跳过，不发布；闭合批次最多等待主目标状态 30ms。
//   - 未接线主目标状态（兼容模式）：按置信度取 Top-K 后每框发布一条。
//   - 帧缺失/被挤出/预热期：已保留的框仍发布 valid=false 占位，保持测距失效节拍。
//
// 边界（观测链路）：只发布 kStereoTargetDistance；不产生控制输出；不注册健康源。
//
// 线程模型：独立消费线程以 10ms 节拍阻塞等待左目检测驱动 Pump，同时排空帧
//   订阅、闭合超时批次、节流摘要；Stop() 置停止标志 → Reset 三路订阅唤醒 →
//   join → core.Reset()。Start/Stop 幂等。热路径零日志。
// =============================================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>

#include "common/topic.h"
#include "common/types.h"
#include "perception/stereo_ranger_core.h"
#include "video/video_frame.h"

namespace drone::perception {

/// 框像素尺寸—双目前向距离的宽松物理一致性校验（纯函数，供组件与单测共用）。
/// 假设目标投影最长边 s_px≈fx·D/Z；仅当 Z 落在 [fx·D_min/s_px, fx·D_max/s_px]
/// 之外时判为几何不一致野值。bbox 尺寸无效或 s_px<=0 时返回 false（不可信）。
bool IsStereoRangeGeometryConsistent(float bbox_w_px, float bbox_h_px,
                                     double forward_distance_m,
                                     double fx_rect_px, double min_extent_m,
                                     double max_extent_m);

/// 双目测距组件壳（算法在 StereoRangerCore）。
/// 校正矩阵由 config 模块从预置 JSON 加载后传入；构造期构建映射表。
class StereoRanger final {
public:
    StereoRanger(StereoRangerConfig config, StereoRectifyMatrices matrices);
    ~StereoRanger();

    StereoRanger(const StereoRanger&) = delete;
    StereoRanger& operator=(const StereoRanger&) = delete;

    // ---- 生命周期 ----
    bool Start();   ///< 三路输入未接线或已运行返回 false；幂等
    void Stop();    ///< 幂等
    bool IsRunning() const;

    // ---- 输入（Start 前接线）----
    /// 左目检测框（原始左图像素坐标），接 YoloDetector::DetectionOutput()。
    void SetDetectionInput(common::Topic<common::DetectionResult>& input);
    /// 基准帧（SBS 右半=物理左目），接 StereoFrameSplitter::LeftOutput()。
    void SetLeftFrameInput(common::Topic<video::FrameHandle>& input);
    /// 辅助帧（SBS 左半=物理右目），接 StereoFrameSplitter::RightOutput()。
    void SetRightFrameInput(common::Topic<video::FrameHandle>& input);
    /// 可选：OC-SORT 主目标状态输入（Start 前接线）。
    /// 接线后仅对当前 LOCKED、非预测主目标的同帧未平滑原始框测距（不按 raw 分数
    /// 选 Top-K），并把主目标 track_id 透传到测距输出；核心只输出单帧原始测距，
    /// 跨帧野值门控/平滑由下游 RelativeTargetEstimator 统一负责；
    /// 未接线时保持旧 Top-K 兼容行为（独立探针/旧单测），输出 track_id 沿用检测框字段（默认 0）。
    void SetPrimaryTargetInput(
        common::Topic<common::VisualTargetStatus>& input);

    // ---- 输出 ----
    common::Topic<common::StereoTargetDistance>& DistanceOutput();

    // ---- 状态查询（摘要日志/测试）----
    std::uint64_t ProcessedFrameCount() const;  ///< core：已处理帧（含跳过）
    std::uint64_t MatchedFrameCount() const;    ///< core：实际匹配帧数
    std::uint64_t AvailableCount() const;       ///< core：累计可用测距框数
    std::uint64_t ClippedCount() const;         ///< core：累计截断告警框数
    std::uint64_t SkippedFrameCount() const;    ///< core：黑帧/预热跳过
    std::uint64_t BatchCount() const;           ///< 已发布结果的检测批次数
    std::uint64_t FrameMissCount() const;       ///< 批次未能配对到帧的次数
    std::uint64_t PrimarySkippedBatchCount() const;  ///< 主目标过滤跳过（非锁定/无匹配）
    std::uint64_t ErrorCount() const;           ///< 未接线启停等错误
    double LastMatchMs() const;                 ///< core：最近匹配耗时（ms）

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::perception
