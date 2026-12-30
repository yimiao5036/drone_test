/**
 * @file video_decoder.h
 * @brief 视频解码部件接口（IVideoDecoder）
 *
 * 属于 drone/video 模块。职责：订阅 H.264/H.265/MJPEG 码流块，解码为图像帧
 * （当前链路为 NV12，后续按需扩展），解码帧以 video::FrameHandle
 * 形式发布，多订阅者零拷贝共享，底层缓冲最后引用释放时归还内存池。
 *
 * 骨架期说明：
 * - 本接口为纯虚抽象，硬件（MPP）或软件解码后端在实现期接入。
 * - VideoDecoderStub 为骨架占位实现：生命周期可运行，业务方法
 *   记录"未实现"节流日志并返回默认值。
 *
 * 数据流：common::Topic<EncodedFrame> ──► IVideoDecoder ──► common::Topic<FrameHandle>
 * 可替换边界：软件/硬件解码后端。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "common/latency_statistics.h"
#include "common/topic.h"
#include "common/types.h"
#include "video/video_frame.h"

namespace drone::video {

/// 视频解码配置。
struct VideoDecoderConfig {
    std::size_t pool_capacity = 8;          ///< 解码帧内存池容量（槽位数）
    std::uint32_t width = 0;                ///< 预知分辨率宽；0=首帧确定（懒建池）。非0时写入
                                            ///< codec_ctx（mjpeg_rkmpp 按宽高预分配输出缓冲，必需）；
                                            ///< UVC 链路由配置解析自动透传 uvc_width
    std::uint32_t height = 0;               ///< 预知分辨率高；同 width，UVC 透传 uvc_height
    std::uint32_t stride_alignment = 64;    ///< 水平 stride 像素对齐（MPP/RGA 友好）
    bool prefer_hardware = true;            ///< 优先 rkmpp 硬解码（香橙派）；否则软解
    double slow_frame_threshold_ms = 0.0;   ///< 慢解码诊断阈值；0=关闭逐事件节流日志
    bool prefer_rga_dma_transfer = false;   ///< 优先RGA DMA-BUF直传到NV12内存池
    bool collect_detailed_latency = true;   ///< 中间阶段延迟细分统计；false=只留ingress→解码输出链（探针首尾模式）
};

/// 视频解码部件抽象接口。
class IVideoDecoder {
public:
    virtual ~IVideoDecoder() = default;

    // ---- 生命周期 ----
    /// 启动解码（创建解码器、启动消费线程）。返回是否成功启动。
    virtual bool Start() = 0;
    /// 停止解码并释放解码器；幂等。
    virtual void Stop() = 0;
    /// 是否已启动。
    virtual bool IsRunning() const = 0;

    // ---- 输入 ----
    /// 绑定码流输入主题（ICameraReceiver::StreamOutput()）。
    virtual void SetInput(common::Topic<common::EncodedFrame>& input) = 0;

    // ---- 输出 ----
    /// 解码帧输出主题：video::FrameHandle（像素格式见 VideoFrameInfo）。
    virtual common::Topic<FrameHandle>& FrameOutput() = 0;

    // ---- 状态查询 ----
    /// 累计成功解码帧数。
    virtual uint64_t DecodedFrameCount() const = 0;
    /// 累计丢弃帧数（解码失败、超龄等）。
    virtual uint64_t DroppedFrameCount() const = 0;
    /// 累计错误次数。
    virtual uint64_t ErrorCount() const = 0;
    virtual common::LatencySummary InputQueueLatency() const = 0;
    virtual common::LatencySummary DecodeLatency() const = 0;
    virtual common::LatencySummary IngressToDecodedLatency() const = 0;
    /// 最近最多256个样本的解码细分统计，用于定位rkmpp长尾。
    virtual common::LatencySummary PacketPrepareLatency() const = 0;
    virtual common::LatencySummary SendPacketLatency() const = 0;
    virtual common::LatencySummary ReceiveFrameLatency() const = 0;
    virtual common::LatencySummary HardwareTransferPrepareLatency() const = 0;
    virtual common::LatencySummary HardwareTransferLatency() const = 0;
    virtual common::LatencySummary RgaDmaTransferLatency() const = 0;
    virtual common::LatencySummary FrameCopyLatency() const = 0;
    /// 当前输入编码和实际解码模式。
    virtual common::VideoCodec ActiveCodec() const = 0;
    virtual bool IsHardwareDecoder() const = 0;
    /// 已送入解码器的数据访问单元、字节和关键帧累计值。
    virtual uint64_t EncodedFrameCount() const = 0;
    virtual uint64_t EncodedBytes() const = 0;
    virtual uint64_t KeyFrameCount() const = 0;
    /// DRM硬件帧转存目标缓冲累计构建次数；稳定分辨率下通常为1。
    virtual uint64_t HardwareTransferBufferBuildCount() const = 0;
    virtual uint64_t RgaDmaTransferCount() const = 0;
    virtual uint64_t RgaDmaFallbackCount() const = 0;
};

/// 视频解码器（实现 IVideoDecoder）。
///
/// 职责：订阅码流块（common::EncodedFrame），解码为 NV12 帧并从内存池
/// 分配 FrameHandle 发布（零拷贝共享，最后引用释放自动归还内存池）。
/// 解码器优先选择 rkmpp 硬解（香橙派），不可用时回退 FFmpeg 软解
/// （开发机可验证）。内部使用 FFmpeg（avcodec/avutil/swscale），实现
/// 细节通过 PIMPL 隔离，接口头文件不依赖 FFmpeg。
///
/// 日志约定：解码器创建/销毁、池满丢帧（WARN 节流）、解码错误（ERROR
/// 节流）为关键路径日志，逐帧热路径不打日志。
class VideoDecoder final : public IVideoDecoder {
public:
    explicit VideoDecoder(VideoDecoderConfig config);
    ~VideoDecoder() override;

    VideoDecoder(const VideoDecoder&) = delete;
    VideoDecoder& operator=(const VideoDecoder&) = delete;

    bool Start() override;
    void Stop() override;
    bool IsRunning() const override;

    void SetInput(common::Topic<common::EncodedFrame>& input) override;

    common::Topic<FrameHandle>& FrameOutput() override;

    uint64_t DecodedFrameCount() const override;
    uint64_t DroppedFrameCount() const override;
    uint64_t ErrorCount() const override;
    common::LatencySummary InputQueueLatency() const override;
    common::LatencySummary DecodeLatency() const override;
    common::LatencySummary IngressToDecodedLatency() const override;
    common::LatencySummary PacketPrepareLatency() const override;
    common::LatencySummary SendPacketLatency() const override;
    common::LatencySummary ReceiveFrameLatency() const override;
    common::LatencySummary HardwareTransferPrepareLatency() const override;
    common::LatencySummary HardwareTransferLatency() const override;
    common::LatencySummary RgaDmaTransferLatency() const override;
    common::LatencySummary FrameCopyLatency() const override;
    common::VideoCodec ActiveCodec() const override;
    bool IsHardwareDecoder() const override;
    uint64_t EncodedFrameCount() const override;
    uint64_t EncodedBytes() const override;
    uint64_t KeyFrameCount() const override;
    uint64_t HardwareTransferBufferBuildCount() const override;
    uint64_t RgaDmaTransferCount() const override;
    uint64_t RgaDmaFallbackCount() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// 骨架占位实现：生命周期完整，业务方法打印"未实现"节流日志并返回默认值。
class VideoDecoderStub final : public IVideoDecoder {
public:
    VideoDecoderStub();
    ~VideoDecoderStub() override;

    VideoDecoderStub(const VideoDecoderStub&) = delete;
    VideoDecoderStub& operator=(const VideoDecoderStub&) = delete;

    bool Start() override;
    void Stop() override;
    bool IsRunning() const override;

    void SetInput(common::Topic<common::EncodedFrame>& input) override;

    common::Topic<FrameHandle>& FrameOutput() override;

    uint64_t DecodedFrameCount() const override;
    uint64_t DroppedFrameCount() const override;
    uint64_t ErrorCount() const override;
    common::LatencySummary InputQueueLatency() const override { return {}; }
    common::LatencySummary DecodeLatency() const override { return {}; }
    common::LatencySummary IngressToDecodedLatency() const override { return {}; }
    common::LatencySummary PacketPrepareLatency() const override { return {}; }
    common::LatencySummary SendPacketLatency() const override { return {}; }
    common::LatencySummary ReceiveFrameLatency() const override { return {}; }
    common::LatencySummary HardwareTransferPrepareLatency() const override { return {}; }
    common::LatencySummary HardwareTransferLatency() const override { return {}; }
    common::LatencySummary RgaDmaTransferLatency() const override { return {}; }
    common::LatencySummary FrameCopyLatency() const override { return {}; }
    common::VideoCodec ActiveCodec() const override { return common::VideoCodec::kUnknown; }
    bool IsHardwareDecoder() const override { return false; }
    uint64_t EncodedFrameCount() const override { return 0; }
    uint64_t EncodedBytes() const override { return 0; }
    uint64_t KeyFrameCount() const override { return 0; }
    uint64_t HardwareTransferBufferBuildCount() const override { return 0; }
    uint64_t RgaDmaTransferCount() const override { return 0; }
    uint64_t RgaDmaFallbackCount() const override { return 0; }

private:
    bool running_ = false;
    uint64_t decoded_count_ = 0;
    uint64_t dropped_count_ = 0;
    uint64_t error_count_ = 0;
    common::Topic<FrameHandle> frame_output_;
};

/// 解码送包有界重试的纯逻辑（与 FFmpeg 错误码解耦，便于单元测试模拟 EAGAIN）。
namespace detail {

/// avcodec_send_packet 返回值的三分类（公开头文件不引入 FFmpeg 错误码）。
enum class PacketSendOutcome {
    kAccepted,  ///< 已接收
    kAgain,     ///< EAGAIN：输入槽已满，需先 drain 输出再重送同一 packet
    kFailed,    ///< 其他错误（不可重试）
};

/// 有界“送包 EAGAIN → drain 输出 → 重送同一 packet”顺序控制。
/// @param send 调用一次送包并返回三分类结果。
/// @param drain 取出并发布当前全部可用输出帧；返回 false 表示 drain 阶段
///              遇到不可恢复错误（错误已由调用方处理），应立即停止重试。
/// @param max_retries EAGAIN 后最多补送次数（0 表示不重试）。
/// @return 最后一次 send 的结果；drain 返回 false 时返回 kAgain。
/// 正常路径（非 EAGAIN）只调用一次 send 且不触发 drain，行为与原实现一致。
template <typename SendFn, typename DrainFn>
PacketSendOutcome SendPacketWithBoundedDrain(SendFn&& send, DrainFn&& drain,
                                             int max_retries) {
    PacketSendOutcome outcome = send();
    for (int retry = 0;
         outcome == PacketSendOutcome::kAgain && retry < max_retries; ++retry) {
        if (!drain()) {
            break;
        }
        outcome = send();
    }
    return outcome;
}

}  // namespace detail

}  // namespace drone::video
