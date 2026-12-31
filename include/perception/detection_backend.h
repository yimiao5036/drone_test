/**
 * @file detection_backend.h
 * @brief 检测后端抽象接口（IDetectionBackend）
 *
 * 属于 drone/perception 模块。YoloDetector 通过该接口调用具体推理后端，
 * 实现"推理后端可替换"的可替换边界：
 *
 *   YoloDetector（线程/订阅/发布/统计）
 *        │  Detect(FrameHandle)
 *        ▼
 *   IDetectionBackend（抽象）
 *        ├── RknnDetectionBackend（香橙派：RGA 预处理 + NPU 推理，条件编译）
 *        └── 测试 Mock（开发机验证 YoloDetector 线程与发布逻辑）
 *
 * 约定：
 * - Detect 输入为解码帧句柄（NV12），输出为原图坐标系像素检测框。
 * - 后端负责模型加载、图像预处理、推理、后处理与坐标还原的全部细节，
 *   对 YoloDetector 只暴露"给一帧，给结果"。
 * - Detect 由 YoloDetector 的检测线程单线程调用，后端无需自加锁。
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "common/latency_statistics.h"
#include "video/video_frame.h"

namespace drone::perception {

/// 后端检测结果（原图坐标系，像素）。
/// 检测后端各子阶段固定窗口延迟，单位毫秒。
/// 统计约定：仅成功完成预处理、NPU 推理与后处理的帧写入延迟样本；
/// RGA/NPU 失败不污染耗时分布，也不会被误判为“本帧无目标”。
struct DetectionBackendLatencySnapshot {
    common::LatencySummary preprocess_total;
    common::LatencySummary rga_resize_color;
    common::LatencySummary letterbox_copy;
    common::LatencySummary npu_run;
    common::LatencySummary npu_internal_run;
    common::LatencySummary npu_wall_overhead;
    common::LatencySummary npu_perf_query;
    common::LatencySummary output_layout;
    common::LatencySummary postprocess;
};

struct BackendDetection {
    int class_id = 0;    ///< 模型类别 ID
    float confidence = 0.f;
    float x1 = 0.f;      ///< 左上角 x
    float y1 = 0.f;      ///< 左上角 y
    float x2 = 0.f;      ///< 右下角 x
    float y2 = 0.f;      ///< 右下角 y
};

/// 单帧后端检测结果：成功标志与检测列表分离，空列表不再隐式代表失败。
struct DetectionBackendResult {
    bool success = false;  ///< 是否成功完成整条推理流程（无目标也是 success=true）
    std::vector<BackendDetection> detections;  ///< 成功时的检测结果（可为空）
};

/// 检测后端抽象接口。
class IDetectionBackend {
public:
    virtual ~IDetectionBackend() = default;

    /// 加载模型并初始化推理资源；可重复调用（失败后重试）。
    /// @return 是否成功；失败原因记录在日志中。
    virtual bool Load() = 0;

    /// 释放推理资源；幂等。
    virtual void Unload() noexcept = 0;

    /// 模型资源是否已就绪。
    virtual bool IsLoaded() const = 0;

    /// 对一帧执行推理。
    /// @param frame 解码帧（NV12）；后端自行处理分辨率变化与格式校验。
    /// @return 成功标志与原图坐标系检测列表；预处理/NPU 失败返回
    ///         success=false（detections 为空）并由后端计数/记录错误。
    ///         success=true 且列表为空表示“本帧推理成功但没有目标”。
    virtual DetectionBackendResult Detect(const video::FrameHandle& frame) = 0;

    /// 后端内部子阶段统计；不支持细分的Mock/第三方后端返回空快照。
    virtual DetectionBackendLatencySnapshot LatencySnapshot() const { return {}; }
};

/// 创建默认后端。
/// - 编译时启用 RKNN（DRONE_HAVE_RKNN）且模型路径非空：返回 RknnDetectionBackend。
/// - 否则返回 nullptr（调用方需注入自定义后端，或 YoloDetector::Start 失败）。
std::unique_ptr<IDetectionBackend> CreateDefaultDetectionBackend(
    const std::string& model_path, float conf_threshold, float nms_threshold,
    const std::string& npu_core_mode = "auto",
    bool collect_npu_internal_perf = false,
    bool collect_npu_perf_detail = false,
    bool collect_detailed_latency = true);

}  // namespace drone::perception
