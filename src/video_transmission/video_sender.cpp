/**
 * @file video_sender.cpp
 * @brief IVideoSender 真实实现（VideoSender）与骨架占位（VideoSenderStub）
 *
 * VideoSender：订阅 FrameCompositor 产出的标注帧（kAnnotatedFrame，
 * NV12 FrameHandle），经 IVideoEncoderBackend 编码并 RTSP 推流给图传。
 * - 图传拥塞/失败只丢图传帧：订阅队列使用 kDropOldest，编码失败直接跳过该帧，
 *   不阻塞、不反压上游感知链路。
 * - 编码后端经工厂 CreateVideoEncoderBackend 创建（rkmpp 硬编优先 / 软编回退），
 *   便于替换图传协议或编码设备。
 * - 消费线程与编码后端同一线程串行推进（单消费者订阅句柄），无需额外锁。
 *
 * VideoSenderStub：保留供骨架冒烟测试与装配联调。
 */
#include "video_transmission/video_sender.h"

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include <spdlog/spdlog.h>

namespace drone::video_transmission {

// VideoSender 数据流：标注帧 Topic → 有界订阅队列 → 消费线程 → 编码/推流后端。
// 队列拥塞或编码失败只影响图传，不阻塞视频采集和感知链路。

/// VideoSender 实现细节（PIMPL）：消费线程、编码后端与计数。
struct VideoSender::Impl {
    explicit Impl(VideoSenderConfig cfg) : config(std::move(cfg)) {
        if (config.input_queue == 0) {
            throw std::invalid_argument("图传订阅队列容量必须大于 0");
        }
    }

    ~Impl() { Stop(); }

    VideoSenderConfig config;
    std::atomic<bool> stop_requested{false};
    std::thread thread;
    std::unique_ptr<IVideoEncoderBackend> backend;

    common::Topic<video::FrameHandle>::Subscription input_sub;
    common::Topic<video::FrameHandle>* input_topic = nullptr;

    std::atomic<uint64_t> sent_count{0};
    std::atomic<uint64_t> dropped_count{0};
    std::atomic<uint64_t> error_count{0};
    common::LatencyStatistics input_queue_latency;
    common::LatencyStatistics encode_and_push_latency;
    common::LatencyStatistics ingress_to_rtsp_latency;

    /// 消费线程主循环：取标注帧 → 编码推流；失败即丢该帧，不反压。
    // WaitTakeFor 使用有限等待，既能避免空转，也能让 Stop 在没有帧时及时生效。
    void SendLoop() {
        while (!stop_requested.load()) {
            auto message = input_sub.WaitTakeFor(std::chrono::milliseconds(100));
            if (!message) {
                continue;  // 超时或主题关闭；循环顶检查停止标志
            }
            const auto& handle = **message;
            if (!handle.Valid()) {
                ++error_count;
                ++dropped_count;
                continue;
            }
            const auto encode_start = std::chrono::steady_clock::now();
            const auto encode_start_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    encode_start.time_since_epoch()).count();
            if (config.collect_detailed_latency && handle.Info().timestamp_ms > 0) {
                input_queue_latency.Add(static_cast<double>(
                    encode_start_ms - handle.Info().timestamp_ms));
            }
            if (backend != nullptr && !backend->EncodeFrame(handle)) {
                ++dropped_count;   // 编码/推流失败：丢图传帧，不反压
                continue;
            }
            const auto encode_end = std::chrono::steady_clock::now();
            if (config.collect_detailed_latency) {
                encode_and_push_latency.Add(
                    std::chrono::duration<double, std::milli>(encode_end - encode_start)
                        .count());
            }
            if (handle.Info().pipeline_ingress_time_ms > 0) {
                const auto encode_end_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        encode_end.time_since_epoch()).count();
                ingress_to_rtsp_latency.Add(static_cast<double>(
                    encode_end_ms - handle.Info().pipeline_ingress_time_ms));
            }
            if (backend != nullptr) {
                ++sent_count;
            }
        }
    }

    // 停止顺序：设置停止标志 → 关闭订阅唤醒等待 → 等待消费线程 → 停止编码后端。
    void Stop() {
        if (!thread.joinable()) {
            return;
        }
        stop_requested = true;
        input_sub.Reset();  // 唤醒 WaitTakeFor 中的等待
        thread.join();
        if (backend != nullptr) {
            backend->Stop();
        }
    }

    // 启动阶段线程创建/订阅失败时的回滚：此时 thread 不可 join，Impl::Stop 会
    // 直接返回而不会停止后端；必须显式停止已 Start 成功的后端并复位订阅与停止
    // 标志，避免后端运行残留，并保证后续 Stop/Start 仍幂等可重试。
    void RollbackStartFailed() noexcept {
        stop_requested = true;
        input_sub.Reset();
        if (backend != nullptr) {
            try {
                backend->Stop();
            } catch (...) {
                SPDLOG_ERROR("图传发送器启动失败回滚时停止编码后端发生异常");
            }
        }
    }
};

VideoSender::VideoSender(VideoSenderConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {
    SPDLOG_INFO("图传发送器创建: 编码={} 地址={} 分辨率={}x{}@{}fps",
                impl_->config.encode.codec, impl_->config.encode.url,
                impl_->config.encode.width, impl_->config.encode.height,
                impl_->config.encode.fps);
}

VideoSender::~VideoSender() {
    if (impl_ != nullptr) {
        impl_->Stop();
    }
    SPDLOG_INFO("图传发送器销毁");
}

// 启动时创建/复用编码后端，建立会话后重新订阅输入 Topic，再启动消费线程。
// 后端复用是为了避免 Stop/Start 重启时重复创建工厂对象造成会话抖动。
bool VideoSender::Start() {
    if (impl_->thread.joinable()) {
        return true;  // 已启动，幂等
    }
    impl_->stop_requested = false;
    // 重启时复用已建后端，不重新走工厂（避免后端/RTSP 会话重建抖动）
    if (impl_->backend == nullptr) {
        if (impl_->config.backend_factory) {
            impl_->backend = impl_->config.backend_factory();
        } else {
            impl_->backend = CreateVideoEncoderBackend(impl_->config.encode);
        }
    }
    if (impl_->backend == nullptr) {
        impl_->error_count.fetch_add(1);
        SPDLOG_ERROR("图传发送器创建编码后端失败");
        return false;
    }
    if (!impl_->backend->Start()) {
        impl_->error_count.fetch_add(1);
        SPDLOG_ERROR("图传发送器后端启动失败（推流地址不可达或无可用编码器）");
        return false;
    }
    try {
        // Stop 会 Reset 订阅，重启时重新订阅（幂等：已打开则不重复）
        if (!impl_->input_sub.IsOpen() && impl_->input_topic != nullptr) {
            impl_->input_sub =
                impl_->input_topic->Subscribe(impl_->config.input_queue);
        }
        auto send_loop = [this]() { impl_->SendLoop(); };
        if (impl_->config.thread_launcher) {
            impl_->thread = impl_->config.thread_launcher(std::move(send_loop));
        } else {
            impl_->thread = std::thread(std::move(send_loop));
        }
    } catch (const std::exception& e) {
        // 后端已 Start 成功但消费线程创建失败：回滚后端，避免资源/后端运行残留。
        impl_->RollbackStartFailed();
        impl_->error_count.fetch_add(1);
        SPDLOG_ERROR("图传发送器启动消费线程失败: {}，已回滚编码后端", e.what());
        return false;
    } catch (...) {
        impl_->RollbackStartFailed();
        impl_->error_count.fetch_add(1);
        SPDLOG_ERROR("图传发送器启动消费线程失败（未知异常），已回滚编码后端");
        return false;
    }
    SPDLOG_INFO("图传发送器启动");
    return true;
}

void VideoSender::Stop() {
    impl_->Stop();
    SPDLOG_INFO("图传发送器停止");
}

bool VideoSender::IsRunning() const {
    return impl_->thread.joinable();
}

// 绑定标注帧输入；默认小容量 + kDropOldest 使图传落后时优先淘汰旧帧。
void VideoSender::SetInput(common::Topic<video::FrameHandle>& input) {
    // 队列容量小（默认 2）+ kDropOldest：图传落后只丢图传帧，不反压感知
    impl_->input_topic = &input;
    impl_->input_sub = input.Subscribe(impl_->config.input_queue);
}

uint64_t VideoSender::SentFrameCount() const {
    return impl_->sent_count.load();
}

uint64_t VideoSender::DroppedFrameCount() const {
    return impl_->dropped_count.load();
}

uint64_t VideoSender::ErrorCount() const {
    return impl_->error_count.load();
}

common::LatencySummary VideoSender::InputQueueLatency() const {
    return impl_->input_queue_latency.Snapshot();
}

common::LatencySummary VideoSender::EncodeAndPushLatency() const {
    return impl_->encode_and_push_latency.Snapshot();
}

common::LatencySummary VideoSender::IngressToRtspLatency() const {
    return impl_->ingress_to_rtsp_latency.Snapshot();
}

common::LatencySummary VideoSender::FramePrepareLatency() const {
    return impl_->backend ? impl_->backend->FramePrepareLatency()
                          : common::LatencySummary{};
}

common::LatencySummary VideoSender::PacketWriteLatency() const {
    return impl_->backend ? impl_->backend->PacketWriteLatency()
                          : common::LatencySummary{};
}

// ---------------------------------------------------------------------------
// 骨架占位实现（保留供冒烟测试与装配联调）
// ---------------------------------------------------------------------------

VideoSenderStub::VideoSenderStub() {
    SPDLOG_INFO("图传发送部件骨架创建");
}

VideoSenderStub::~VideoSenderStub() {
    SPDLOG_INFO("图传发送部件骨架销毁");
}

bool VideoSenderStub::Start() {
    running_ = true;
    SPDLOG_INFO("图传发送部件骨架启动");
    return true;
}

void VideoSenderStub::Stop() {
    if (!running_) {
        return;
    }
    running_ = false;
    SPDLOG_INFO("图传发送部件骨架停止");
}

bool VideoSenderStub::IsRunning() const {
    return running_;
}

void VideoSenderStub::SetInput(common::Topic<video::FrameHandle>& /*input*/) {
    // 骨架期忽略输入绑定
}

uint64_t VideoSenderStub::SentFrameCount() const {
    return sent_count_;
}

uint64_t VideoSenderStub::DroppedFrameCount() const {
    return dropped_count_;
}

uint64_t VideoSenderStub::ErrorCount() const {
    return error_count_;
}

}  // namespace drone::video_transmission
