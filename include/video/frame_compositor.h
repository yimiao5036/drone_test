/**
 * @file frame_compositor.h
 * @brief 视频帧叠加器（FrameCompositor）
 *
 * 属于 drone/video 模块。职责：订阅解码帧（NV12）与 YOLO 检测结果，
 * 在帧上绘制目标检测框 + 类型/置信度标注，产出自带叠加的标注帧
 * （kAnnotatedFrame）供图传（VideoSender）编码推流。
 *
 * 对应 docs/数据接口文档.md §5 中 kAnnotatedFrame 的生产者"感知线程（叠加后）"：
 *   kDecodedFrame(FrameHandle) + kDetection(DetectionResult)
 *        ─► FrameCompositor ─► kAnnotatedFrame(FrameHandle)
 *
 * 关键实现点：
 * - 输出用**独立的帧内存池**：把解码帧 NV12 像素拷入新句柄再叠加，避免就地
 *   修改 kDecodedFrame 共享缓冲而被 YOLO 等并发消费线程读到脏数据（数据竞态）。
 * - 不引入 OpenCV/FreeType：旁路由式叠加 + 内置 5×7 ASCII 点阵字模渲染
 *   类型/置信度文字，依赖为零，与 RKNN 后端"不引 OpenCV"的一致做法。
 * - 单消费线程串行：取一帧 → 合并最近检测 → 画框文字 → 发布；拥塞只丢图传帧
 *   不反压检测/解码。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "common/latency_statistics.h"
#include "common/topic.h"
#include "common/types.h"
#include "video/video_frame.h"

namespace drone::video {

/// 叠加器配置。
struct CompositorConfig {
    std::size_t pool_capacity = 8;     ///< 输出标注帧内存池容量（槽位数）
    std::uint32_t stride_alignment = 64;  ///< 输出帧水平 stride 像素对齐
    int box_line_thickness = 3;        ///< 检测框线宽（像素）
    bool draw_text = true;             ///< 是否绘制类型 + 置信度文字
    int text_scale = 2;                ///< 文字放大倍数（每字符像素 = 5*scale x 7*scale）
    /// 类别名称表：数组下标即 class_id；越界或空名称显示 OBJ。
    /// 内置点阵支持 ASCII 字母/数字/空格/.-%，小写会自动转大写。
    std::vector<std::string> class_names{"UAV", "OBS"};
    /// 当前解码帧比最近检测帧领先超过该数量时清除旧框；25fps 下默认约 400ms。
    std::uint64_t max_detection_frame_lag = 10;
    /// 绑定主目标距离标签独立时效（毫秒）：超过后即使帧序号仍相同，也按 D-- 展示，
    /// 不让停更的旧有效距离在画面上继续显示成绿色已绑定。默认与 distance_stale=500ms 对齐。
    std::uint64_t bound_distance_stale_ms = 500;
    /// 图传主目标框最低显示置信度（2026-12-28）：低于该值的 LOCKED/ACQUIRING
    /// 状态仍保留给任务观测，但不在画面上画“锁定框”，避免 BYTE 低分续命框
    /// 被操作员误认为稳定跟踪；默认与交接置信度门限（0.40）对齐。
    float visual_overlay_min_confidence = 0.40f;
    /// 图传主目标框最小短边（像素，0=不限）：过滤极小的背景/天空误锁框
    /// （如实飞 14×8px 框）；默认 10px，不改变 10×10px 以上正常显示。
    int visual_overlay_min_bbox_short_side_px = 10;
    bool collect_detailed_latency = true;  ///< 中间阶段延迟统计；false=只留ingress→标注输出链（探针首尾模式）
};

/// 视频帧叠加器。
///
/// 非"13 个部件"之一，无需 I 接口/Stub（它是 kAnnotatedFrame 的产出单元，
/// 依附于感知链）。提供与部件一致的 Start/Stop/SetInputs/输出主题/状态计数，
/// 便于装配与测试。
///
/// 日志约定：创建/销毁、池满丢帧（WARN 节流）、非法输入/错误（ERROR 节流）
/// 为关键路径日志，逐帧热路径不打日志。
class FrameCompositor final {
public:
    explicit FrameCompositor(CompositorConfig config);
    ~FrameCompositor();

    FrameCompositor(const FrameCompositor&) = delete;
    FrameCompositor& operator=(const FrameCompositor&) = delete;

    // ---- 生命周期 ----
    bool Start();
    void Stop();
    bool IsRunning() const;

    // ---- 输入 ----
    /// 绑定解码帧输入主题（IVideoDecoder::FrameOutput()）。
    void SetDecodedInput(common::Topic<FrameHandle>& decoded);
    /// 绑定检测结果输入主题（IYoloDetector::DetectionOutput()）。
    void SetDetectionInput(common::Topic<common::DetectionResult>& detection);
    /// 绑定追踪器状态输入主题（VisualTargetMonitor::StatusOutput()，基于 OC-SORT）。
    /// 一旦绑定，图传画面只叠加 OC-SORT 追踪输出（ACQUIRING/LOCKED/COASTING），
    /// 不再绘制原始 YOLO 候选黄框：
    ///   - 实测且同帧同轨已绑定有效距离：绿色；
    ///   - 实测未绑定距离（含 ACQUIRING）：红色；
    ///   - COASTING 纯预测：洋红；
    ///   - SEARCHING / LOST：不叠加框。
    /// 仅在未绑定追踪状态输入时，回退绘制原始 DetectionResult 框（兼容独立探针）。
    void SetVisualStatusInput(common::Topic<common::VisualTargetStatus>& status);
    /// 绑定主目标距离输入主题（PrimaryTargetRangeBinder::BoundDistanceOutput()，可选）。
    /// 当距离有效、同 track_id、未超 bound_distance_stale_ms 且帧序滞后不超过
    /// max_detection_frame_lag（兼容双目 50~100ms 异步绑定延迟）时，实测主框变绿并显示米数。
    void SetBoundDistanceInput(common::Topic<common::StereoTargetDistance>& distance);

    // ---- 输出 ----
    /// 标注帧输出主题：video::FrameHandle（NV12，叠加检测框/文字后）。
    common::Topic<FrameHandle>& AnnotatedOutput();

    // ---- 状态查询 ----
    /// 累计成功叠加并发布帧数。
    std::uint64_t AnnotatedCount() const;
    /// 累计丢弃帧数（内存池满、输入非法等）。
    std::uint64_t DroppedFrameCount() const;
    /// 累计错误次数。
    std::uint64_t ErrorCount() const;
    common::LatencySummary InputQueueLatency() const;
    common::LatencySummary ComposeLatency() const;
    common::LatencySummary IngressToAnnotatedLatency() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::video
