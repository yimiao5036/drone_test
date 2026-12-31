/**
 * @file yolo_detector.cpp
 * @brief YOLO 检测器实现（YoloDetector）
 *
 * 订阅解码帧（video::FrameHandle，NV12），经推理后端逐帧检测，
 * 将结果转换为 common::DetectionResult 发布。
 *
 * 设计要点：
 * - PIMPL 隔离推理后端细节，接口头文件不依赖 RKNN/RGA。
 * - 推理后端经 IDetectionBackend 依赖注入：香橙派部署默认使用
 *   RknnDetectionBackend（DRONE_HAVE_RKNN 编译时创建），开发机测试
 *   注入 Mock 后端；两者都不可用时 Start() 返回 false 并打 ERROR 日志，
 *   不静默降级为空转。
 * - 检测线程与 Topic 订阅解耦：SetInput 绑定订阅，Stop 通过 Reset 订阅
 *   唤醒等待并 join，确定性停机。
 * - 推理平均耗时用指数滑动平均（EMA, alpha=0.1），对长时间运行友好；
 *   窗口平均/P50/P95 由 InferenceLatency() 提供。
 * - 耗时口径：inference_time_ms 仅包住成功的 backend->Detect() 调用
 *   （RGA 预处理 + NPU 推理 + 后处理），不含队列等待、统计写入与结果发布；
 *   失败帧只计 ErrorCount()，不写入耗时样本、不发布帧级观测。
 */
#include "perception/yolo_detector.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

#include "perception/detection_backend.h"

#ifdef DRONE_HAVE_RKNN
#include "perception/rknn_detection_backend.h"
#endif

#include <spdlog/spdlog.h>

namespace drone::perception {

namespace {

// 检测数据流：解码帧 Topic → 独立推理线程 → IDetectionBackend → 每目标一条 DetectionResult。
// 后端通过依赖注入隔离 RKNN 与开发机 Mock，检测器本身不绑定具体硬件。

/// 异常日志节流：第 1 次与每满 100 次才打印，避免高频异常刷屏。
bool ShouldLogThrottled(std::uint64_t count) {
    return count == 1 || count % 100 == 0;
}

/// 单调时钟当前毫秒。
std::int64_t SteadyNowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

}  // namespace

// 默认后端工厂（条件编译）：
// - DRONE_HAVE_RKNN 且模型路径非空 → RKNN 后端（香橙派）
// - 否则返回 nullptr，由调用方注入或 Start 失败
// 按编译选项创建默认后端：香橙派启用 RKNN 时创建真实后端，开发机返回空指针，
// 测试或其它平台应通过构造函数注入 IDetectionBackend。
std::unique_ptr<IDetectionBackend> CreateDefaultDetectionBackend(
    const std::string& model_path, float conf_threshold, float nms_threshold,
    const std::string& npu_core_mode, bool collect_npu_internal_perf,
    bool collect_npu_perf_detail, bool collect_detailed_latency) {
#ifdef DRONE_HAVE_RKNN
    if (!model_path.empty()) {
        return std::make_unique<RknnDetectionBackend>(
            model_path, conf_threshold, nms_threshold, npu_core_mode,
            collect_npu_internal_perf, collect_npu_perf_detail,
            collect_detailed_latency);
    }
#else
    (void)model_path;
    (void)conf_threshold;
    (void)nms_threshold;
    (void)npu_core_mode;
    (void)collect_npu_internal_perf;
    (void)collect_npu_perf_detail;
    (void)collect_detailed_latency;
#endif
    return nullptr;
}

/// YoloDetector 实现细节（PIMPL）：推理后端、订阅、检测线程与统计。
struct YoloDetector::Impl {
    explicit Impl(YoloDetectorConfig config, std::unique_ptr<IDetectionBackend> backend)
        : config(std::move(config)), backend(std::move(backend)) {
        if (this->config.input_queue_capacity == 0) {
            throw std::invalid_argument("YOLO 解码帧订阅队列容量必须大于 0");
        }
        if (this->config.conf_threshold < 0.f || this->config.conf_threshold > 1.f) {
            throw std::invalid_argument("YOLO 置信度阈值必须在 [0,1]");
        }
        if (this->config.nms_threshold < 0.f || this->config.nms_threshold > 1.f) {
            throw std::invalid_argument("YOLO NMS 阈值必须在 [0,1]");
        }
        const auto& mode = this->config.npu_core_mode;
        if (mode != "auto" && mode != "core0" && mode != "core01" &&
            mode != "core012" && mode != "all") {
            throw std::invalid_argument(
                "YOLO npu_core_mode仅支持auto/core0/core01/core012/all");
        }
    }

    ~Impl() {
        Stop();
        if (backend != nullptr) {
            backend->Unload();
        }
    }

    YoloDetectorConfig config;
    std::unique_ptr<IDetectionBackend> backend;
    std::atomic<bool> stop_requested{false};
    std::thread thread;
    bool load_failed = false;  // 后端加载失败后不再重复尝试（防刷屏）

    common::Topic<video::FrameHandle>::Subscription input_sub;
    common::Topic<video::FrameHandle>* input_topic = nullptr;  // SetInput 记录，重启时重新订阅
    common::Topic<common::DetectionResult> detection_output;
    // 帧级单目标观测输出：每个成功推理帧一条（允许无目标）。
    common::Topic<common::VisualTargetObservation> observation_output;

    // 统计
    std::atomic<uint64_t> processed_count{0};
    std::atomic<uint64_t> error_count{0};
    std::atomic<uint64_t> sequence{0};
    std::atomic<uint64_t> observation_count{0};
    std::atomic<uint64_t> detected_observation_count{0};
    std::atomic<uint64_t> observation_sequence{0};
    std::atomic<float> avg_inference_ms{0.f};
    common::LatencyStatistics input_queue_latency;
    common::LatencyStatistics inference_latency;
    common::LatencyStatistics ingress_to_inference_latency;

    /// 更新推理平均耗时（EMA）。
    // α=0.1 在响应近期变化和抑制单帧抖动之间折中，不保存完整历史样本。
    void UpdateAvg(float elapsed_ms) {
        constexpr float kAlpha = 0.1f;
        float current = avg_inference_ms.load();
        float next = current == 0.f ? elapsed_ms
                                    : current * (1.f - kAlpha) + elapsed_ms * kAlpha;
        avg_inference_ms.store(next);
    }

    /// 检测线程主循环。
    // 订阅队列采用有限等待，Stop 重置订阅后线程能及时从等待中退出。
    void DetectLoop() {
        while (!stop_requested.load()) {
            auto message = input_sub.WaitTakeFor(std::chrono::milliseconds(100));
            if (!message) {
                continue;  // 超时或主题关闭；循环顶检查停止标志
            }
            const auto& frame = **message;

            // 帧元数据校验（Topic 只发布有效句柄，防御性检查）
            if (!frame.Info().Valid()) {
                const uint64_t errors = error_count.fetch_add(1) + 1;
                if (ShouldLogThrottled(errors)) {
                    SPDLOG_WARN("YOLO 检测收到无效帧（元数据缺失）跳过，累计 {}",
                                errors);
                }
                continue;
            }

            // 推理：后端只返回原图坐标系检测框，检测器负责计时和消息格式转换。
            // 队列等待在开始推理前计算、成功后补记，既排除在推理计时窗口之外，
            // 也保证失败帧不进入“推理成功”的延迟分布。
            const auto detect_loop_start = std::chrono::steady_clock::now();
            const std::int64_t detect_loop_start_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    detect_loop_start.time_since_epoch()).count();
            const std::int64_t frame_timestamp_ms = frame.Info().timestamp_ms;
            const bool record_queue_latency =
                config.collect_detailed_latency && frame_timestamp_ms > 0;
            const double queue_wait_ms = record_queue_latency
                                             ? static_cast<double>(detect_loop_start_ms -
                                                                   frame_timestamp_ms)
                                             : 0.0;

            // 计时窗口只包住 backend->Detect() 本身，不包含队列统计写入。
            // 后端内部各子阶段的统计写入仍属于调用开销（详见探针文档观察者效应）。
            DetectionBackendResult backend_result;
            const auto start = std::chrono::steady_clock::now();
            try {
                backend_result = backend->Detect(frame);
            } catch (const std::exception& e) {
                const uint64_t errors = error_count.fetch_add(1) + 1;
                if (ShouldLogThrottled(errors)) {
                    SPDLOG_ERROR("YOLO 推理异常: {}，累计 {}", e.what(), errors);
                }
                continue;
            }
            const auto end = std::chrono::steady_clock::now();
            if (!backend_result.success) {
                // 后端已记录具体失败原因（RGA/NPU 等），这里只累计错误计数；
                // 失败帧不写入推理耗时、不发布检测结果与“无目标”帧级观测。
                ++error_count;
                continue;
            }
            if (record_queue_latency) {
                input_queue_latency.Add(queue_wait_ms);
            }
            const float elapsed_ms =
                std::chrono::duration<float, std::milli>(end - start).count();
            UpdateAvg(elapsed_ms);
            if (config.collect_detailed_latency) {
                inference_latency.Add(elapsed_ms);
            }
            // 端到端延迟只在携带有效入口时间戳时填写；缺失入口时间戳时保持 0，
            // 不能用纯推理耗时冒充 ingress→推理完成。
            float e2e_ms = 0.f;
            if (frame.Info().pipeline_ingress_time_ms > 0) {
                const auto end_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                    end.time_since_epoch()).count();
                const double diff = static_cast<double>(
                    end_ms - frame.Info().pipeline_ingress_time_ms);
                ingress_to_inference_latency.Add(diff);
                if (diff >= 0.0) {
                    e2e_ms = static_cast<float>(diff);
                }
            }
            ++processed_count;
            std::vector<BackendDetection> detections =
                std::move(backend_result.detections);

            // 采样统计 NV12 亮度均值与过曝像素占比（步长 16，1280x720 仅读 ~3600 字节，
            // 耗时 <0.02 ms），用于离线 CSV 关联定位摄像头过曝导致的置信度骤降。
            float luma_mean = 0.f;
            float overexposed_pct = 0.f;
            if (frame.Data() != nullptr && frame.Info().width > 0 &&
                frame.Info().height > 0 && frame.Info().hor_stride >= frame.Info().width) {
                const auto* y_plane = reinterpret_cast<const std::uint8_t*>(frame.Data());
                const std::uint32_t w = frame.Info().width;
                const std::uint32_t h = frame.Info().height;
                const std::uint32_t stride = frame.Info().hor_stride;
                std::uint64_t sum = 0;
                std::uint64_t over = 0;
                std::uint64_t samples = 0;
                for (std::uint32_t y = 0; y < h; y += 16) {
                    const std::uint8_t* row = y_plane + static_cast<std::size_t>(y) * stride;
                    for (std::uint32_t x = 0; x < w; x += 16) {
                        const std::uint8_t v = row[x];
                        sum += v;
                        if (v > 245) {
                            ++over;
                        }
                        ++samples;
                    }
                }
                if (samples > 0) {
                    luma_mean = static_cast<float>(sum) / static_cast<float>(samples);
                    overexposed_pct = 100.f * static_cast<float>(over) /
                                      static_cast<float>(samples);
                }
            }

            // 发布检测结果：每个目标一条消息，共享帧序号与推理耗时。
            // 一帧无目标时不发布消息，由叠加器/融合模块按帧序号处理“无检测”。
            const std::uint64_t frame_sequence = frame.Info().sequence;
            const std::int64_t source_time_ms = frame.Info().timestamp_ms;
            for (const auto& d : detections) {
                common::DetectionResult result;
                result.header.sequence = sequence.fetch_add(1) + 1;
                result.header.source_time_ms =
                    static_cast<std::uint64_t>(source_time_ms);
                result.header.receive_time_ms =
                    static_cast<std::uint64_t>(SteadyNowMs());
                result.frame_sequence = frame_sequence;
                result.class_id = static_cast<std::uint32_t>(d.class_id);
                result.confidence = d.confidence;
                result.bbox_x = d.x1;
                result.bbox_y = d.y1;
                result.bbox_w = d.x2 - d.x1;
                result.bbox_h = d.y2 - d.y1;
                result.center_pixel_x = (d.x1 + d.x2) * 0.5f;
                result.center_pixel_y = (d.y1 + d.y2) * 0.5f;
                result.inference_time_ms = elapsed_ms;
                (void)detection_output.Emplace(std::move(result));
            }

            // 帧级单目标观测：每个成功推理的帧发布且仅发布一条，允许无目标。
            // 解码帧会被输入队列丢弃，因此下游只能靠本消息区分
            // “本帧确实没有目标” 与 “本帧还没推理完”。
            // 当前按“单目标”约定取置信度最高者，不做ID关联或NMS后重选。
            const BackendDetection* primary = nullptr;
            for (const auto& d : detections) {
                if (primary == nullptr || d.confidence > primary->confidence) {
                    primary = &d;
                }
            }

            common::VisualTargetObservation observation;
            observation.header.sequence = observation_sequence.fetch_add(1) + 1;
            observation.header.source_time_ms =
                static_cast<std::uint64_t>(source_time_ms);
            observation.header.receive_time_ms =
                static_cast<std::uint64_t>(SteadyNowMs());
            observation.frame_sequence = frame_sequence;
            observation.candidate_count =
                static_cast<std::uint32_t>(detections.size());
            observation.frame_width = frame.Info().width;
            observation.frame_height = frame.Info().height;
            observation.inference_time_ms = elapsed_ms;
            observation.luma_mean = luma_mean;
            observation.overexposed_pct = overexposed_pct;
            observation.e2e_latency_ms = e2e_ms;
            observation.detections.reserve(detections.size());
            for (const auto& d : detections) {
                common::VisualDetectionBox box;
                box.class_id = static_cast<std::uint32_t>(d.class_id);
                box.confidence = d.confidence;
                box.x1 = d.x1;
                box.y1 = d.y1;
                box.x2 = d.x2;
                box.y2 = d.y2;
                observation.detections.push_back(box);
            }
            if (primary != nullptr) {
                observation.detected = true;
                observation.class_id = static_cast<std::uint32_t>(primary->class_id);
                observation.confidence = primary->confidence;
                observation.bbox_x = primary->x1;
                observation.bbox_y = primary->y1;
                observation.bbox_w = primary->x2 - primary->x1;
                observation.bbox_h = primary->y2 - primary->y1;
                observation.center_pixel_x = (primary->x1 + primary->x2) * 0.5f;
                observation.center_pixel_y = (primary->y1 + primary->y2) * 0.5f;
            }
            const bool detected = observation.detected;
            (void)observation_output.Emplace(std::move(observation));
            ++observation_count;
            if (detected) {
                ++detected_observation_count;
            }
        }
    }

    // 停止顺序：设置停止标志 → Reset 输入订阅唤醒线程 → join，保证后端不被并发访问。
    void Stop() {
        if (!thread.joinable()) {
            return;
        }
        stop_requested = true;
        input_sub.Reset();  // 唤醒 WaitTakeFor 中的等待
        thread.join();
    }
};

YoloDetector::YoloDetector(YoloDetectorConfig config,
                           std::unique_ptr<IDetectionBackend> backend) {
    if (backend == nullptr) {
        backend = CreateDefaultDetectionBackend(config.model_path,
                                                config.conf_threshold,
                                                config.nms_threshold,
                                                config.npu_core_mode,
                                                config.collect_npu_internal_perf,
                                                config.collect_npu_perf_detail,
                                                config.collect_detailed_latency);
    }
    impl_ = std::make_unique<Impl>(std::move(config), std::move(backend));
    SPDLOG_INFO("YOLO 检测器创建: 模型={} 置信度阈值={} NMS阈值={} 订阅队列={} NPU核心={} 内部性能统计={} 逐层性能报告={} 细分延迟统计={} 后端={}",
                impl_->config.model_path.empty() ? "(注入后端)" : impl_->config.model_path,
                impl_->config.conf_threshold, impl_->config.nms_threshold,
                impl_->config.input_queue_capacity, impl_->config.npu_core_mode,
                impl_->config.collect_npu_internal_perf,
                impl_->config.collect_npu_perf_detail,
                impl_->config.collect_detailed_latency,
                impl_->backend != nullptr ? "已配置" : "缺失(启动将失败)");
}

YoloDetector::~YoloDetector() {
    if (impl_ != nullptr) {
        impl_->Stop();
    }
    SPDLOG_INFO("YOLO 检测器销毁");
}

// 启动必须先确认后端存在且 Load 成功，避免无后端时线程空转；加载失败只记录一次。
bool YoloDetector::Start() {
    if (impl_->thread.joinable()) {
        return true;  // 已启动，幂等
    }
    if (impl_->backend == nullptr) {
        ++impl_->error_count;
        SPDLOG_ERROR("YOLO 检测器启动失败: 无推理后端（未启用 RKNN 编译或未注入后端）");
        return false;
    }
    if (impl_->load_failed) {
        ++impl_->error_count;
        SPDLOG_ERROR("YOLO 检测器启动失败: 后端加载此前已失败，不再重试");
        return false;
    }
    if (!impl_->backend->Load()) {
        impl_->load_failed = true;
        ++impl_->error_count;
        SPDLOG_ERROR("YOLO 检测器启动失败: 后端加载失败，模型路径={}",
                     impl_->config.model_path.empty() ? "(注入后端)" : impl_->config.model_path);
        return false;
    }

    // Stop 会 Reset 输入订阅，重启时重新订阅（幂等：已打开则不重复）
    if (!impl_->input_sub.IsOpen() && impl_->input_topic != nullptr) {
        impl_->input_sub =
            impl_->input_topic->Subscribe(impl_->config.input_queue_capacity);
    }

    impl_->stop_requested = false;
    impl_->thread = std::thread(&Impl::DetectLoop, impl_.get());
    SPDLOG_INFO("YOLO 检测器启动");
    return true;
}

void YoloDetector::Stop() {
    impl_->Stop();
    SPDLOG_INFO("YOLO 检测器停止");
}

bool YoloDetector::IsRunning() const {
    return impl_->thread.joinable();
}

void YoloDetector::SetInput(common::Topic<video::FrameHandle>& input) {
    // 队列容量默认 2（丢最旧）：解码 25fps，推理慢时只处理最新帧，
    // 与 docs/数据接口文档.md kDecodedFrame 建议一致
    impl_->input_topic = &input;
    impl_->input_sub = input.Subscribe(impl_->config.input_queue_capacity);
}

common::Topic<common::DetectionResult>& YoloDetector::DetectionOutput() {
    return impl_->detection_output;
}

common::Topic<common::VisualTargetObservation>& YoloDetector::ObservationOutput() {
    return impl_->observation_output;
}

uint64_t YoloDetector::ProcessedFrameCount() const {
    return impl_->processed_count.load();
}

uint64_t YoloDetector::ObservationCount() const {
    return impl_->observation_count.load();
}

uint64_t YoloDetector::DetectedObservationCount() const {
    return impl_->detected_observation_count.load();
}

float YoloDetector::InferenceTimeMsAvg() const {
    return impl_->avg_inference_ms.load();
}

uint64_t YoloDetector::ErrorCount() const {
    return impl_->error_count.load();
}

common::LatencySummary YoloDetector::InputQueueLatency() const {
    return impl_->input_queue_latency.Snapshot();
}

common::LatencySummary YoloDetector::InferenceLatency() const {
    return impl_->inference_latency.Snapshot();
}

common::LatencySummary YoloDetector::IngressToInferenceLatency() const {
    return impl_->ingress_to_inference_latency.Snapshot();
}

DetectionBackendLatencySnapshot YoloDetector::BackendLatencySnapshot() const {
    return impl_->backend != nullptr ? impl_->backend->LatencySnapshot()
                                     : DetectionBackendLatencySnapshot{};
}

}  // namespace drone::perception
