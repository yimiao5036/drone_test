/**
 * @file video_decoder.cpp
 * @brief 视频解码器实现（VideoDecoder）
 *
 * 订阅 H.264/H.265/MJPEG 码流块（common::EncodedFrame），解码为 NV12 帧，
 * 从内存池分配 FrameHandle 发布（零拷贝共享，最后引用释放自动归还）。
 *
 * 设计要点：
 * - PIMPL 隔离 FFmpeg 头文件，接口头文件不依赖 FFmpeg。
 * - 解码器优先 rkmpp 硬解（香橙派）：hevc/h264 输出 NV12；mjpeg_rkmpp 输出
 *   NV16（YCbCr422SP），经 RGA imcvtcolor 转 NV12 写入内存池。硬解不可用或
 *   打开失败时回退 FFmpeg 软解（开发机验证，YUV420P/YUVJ420P 经 swscale 转
 *   NV12；RGA 拒绝的硬件帧经 av_hwframe_transfer_data 转存后也走 sws，sws
 *   支持 NV16 输入）。
 * - MJPEG（USB UVC 双目）：一帧一个访问单元、无参数集、帧间无依赖，
 *   单帧解码失败计丢帧继续，无 H.26x 的参数集同步问题。
 * - 帧内存池懒创建：配置未给分辨率时首帧确定尺寸后创建。
 * - 输出统一 NV12（与 video_frame.h PixelFormat::kYuv420SpNv12 对应），
 *   后续 YOLO 经 RGA 转 RGB 输入。
 */
#include "video/video_decoder.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include "video/drm_nv12_transfer.h"
#include "video/video_frame_pool.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_drm.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

#include <spdlog/spdlog.h>

namespace drone::video {

namespace {

// 解码数据流：EncodedFrame 码流块 → FFmpeg 解码 → NV12 → VideoFramePool → FrameHandle Topic。
// rkmpp 路径用于香橙派硬件解码，开发机或硬解不可用时回退 FFmpeg 软解。

/// 异常日志节流：第 1 次与每满 100 次才打印，避免高频异常刷屏。
bool ShouldLogThrottled(std::uint64_t count) {
    return count == 1 || count % 100 == 0;
}

const char* CodecName(common::VideoCodec codec) {
    switch (codec) {
        case common::VideoCodec::kH264:
            return "H.264";
        case common::VideoCodec::kH265:
            return "H.265";
        case common::VideoCodec::kMjpeg:
            return "MJPEG";
        default:
            return "未知";
    }
}

/// 各编码对应的 rkmpp 硬解器名；无 rkmpp 版本时返回 nullptr（直接软解）。
const char* RkmppDecoderName(AVCodecID codec_id) {
    switch (codec_id) {
        case AV_CODEC_ID_HEVC:
            return "hevc_rkmpp";
        case AV_CODEC_ID_H264:
            return "h264_rkmpp";
        case AV_CODEC_ID_MJPEG:
            // ffmpeg-rockchip 是否提供 mjpeg_rkmpp 由查找结果决定；
            // 找不到时走既有软解回退，MJPG 软解负载低。
            return "mjpeg_rkmpp";
        default:
            return nullptr;
    }
}

/// 将 FFmpeg 错误码转换为可读字符串。
std::string AvErrorToString(int errnum) {
    char buf[AV_ERROR_MAX_STRING_SIZE] = {0};
    av_make_error_string(buf, sizeof(buf), errnum);
    return std::string(buf);
}

/// DRM fourcc 转可读字符（如 "NV12"/"NV16"）；不可打印字节以 '.' 代替。
std::string FourccToString(std::uint32_t fourcc) {
    char text[5] = {0};
    for (int i = 0; i < 4; ++i) {
        const char c = static_cast<char>((fourcc >> (8 * i)) & 0xFFU);
        text[i] = (c >= 32 && c < 127) ? c : '.';
    }
    return std::string(text, 4);
}

/// 创建 RK 硬解设备上下文（hevc/h264/mjpeg 三编码统一入口）。
/// 优先运行时探测 ffmpeg-rockchip 的 "rkmpp" 设备类型——编译期绝不引用
/// AV_HWDEVICE_TYPE_RKMMPP 枚举（FFmpeg 6.1 头文件没有，8.1 才有）；
/// 探测不到则回退 AV_HWDEVICE_TYPE_DRM（旧 fork 行为，6.1 也支持）。
/// 成功返回设备并输出设备类型名（供日志定位）；失败返回 nullptr。
AVBufferRef* CreateRkHardwareDevice(const char** device_name) {
    AVHWDeviceType type = av_hwdevice_find_type_by_name("rkmpp");
    const char* name = "rkmpp";
    if (type == AV_HWDEVICE_TYPE_NONE) {
        type = AV_HWDEVICE_TYPE_DRM;
        name = "drm";
    }
    AVBufferRef* device = av_hwdevice_ctx_alloc(type);
    if (device == nullptr) {
        return nullptr;
    }
    if (av_hwdevice_ctx_init(device) != 0) {
        av_buffer_unref(&device);
        return nullptr;
    }
    if (device_name != nullptr) {
        *device_name = name;
    }
    return device;
}

/// 像素对齐（向上取整）。
std::int64_t MonotonicUs() {
    return static_cast<std::int64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

std::int64_t MonotonicMs() {
    return MonotonicUs() / 1000;
}

std::uint32_t AlignUp(std::uint32_t value, std::uint32_t alignment) {
    if (alignment == 0) {
        return value;
    }
    return (value + alignment - 1) / alignment * alignment;
}

/// 硬解持续性失败的会话级回退阈值（约 30fps×3 秒）：解码器能 open 但送包/取帧
/// 持续全败（如 MPP 输出缓冲分配失败）时，重建为软解，避免无限报错且永不出图。
constexpr std::uint32_t kHwFailureFallbackThreshold = 90;

/// 送包 EAGAIN 的最大“drain 后重送”次数：EAGAIN 时先取出全部已解码帧再重送
/// 同一访问单元；理论上 drain 后重送不应再 EAGAIN，3 次上限兜底异常解码器。
constexpr int kMaxSendPacketRetries = 3;

}  // namespace

/// VideoDecoder 实现细节（PIMPL）：FFmpeg 解码上下文、内存池与解码线程。
struct VideoDecoder::Impl {
    explicit Impl(VideoDecoderConfig config) : config(std::move(config)) {
        if (this->config.pool_capacity == 0) {
            throw std::invalid_argument("解码帧内存池容量必须大于 0");
        }
        if (this->config.stride_alignment == 0) {
            throw std::invalid_argument("水平 stride 对齐必须大于 0");
        }
        if (!std::isfinite(this->config.slow_frame_threshold_ms) ||
            this->config.slow_frame_threshold_ms < 0.0) {
            throw std::invalid_argument("慢解码诊断阈值必须是非负有限值");
        }
    }

    ~Impl() {
        Stop();
        CleanupDecoder();
    }

    VideoDecoderConfig config;
    std::atomic<bool> stop_requested{false};
    std::thread thread;

    common::Topic<common::EncodedFrame>::Subscription input_sub;
    common::Topic<common::EncodedFrame>* input_topic = nullptr;  // Stop 后据此重新订阅
    common::Topic<FrameHandle> frame_output;

    // FFmpeg 解码上下文
    const AVCodec* decoder = nullptr;
    AVCodecContext* codec_ctx = nullptr;
    AVBufferRef* hw_device = nullptr;  // RK 硬件设备（硬解路径，rkmpp 或 drm 类型）
    bool is_hardware = false;
    const char* hw_device_type_name = "";  // 硬解设备类型名（rkmpp/drm），供日志
    bool decoder_creation_failed = false;  // 创建失败后不再重试（避免刷屏）
    SwsContext* sws_ctx = nullptr;
    int sws_src_format = -1;  // 当前 sws 上下文对应的源格式/宽高（缓存键）
    int sws_src_width = 0;
    int sws_src_height = 0;
    AVFrame* decoded_frame = nullptr;
    AVFrame* sw_frame = nullptr;  // 硬解转存帧（NV12）

    // 帧内存池（懒创建；分辨率变化时重建，旧池由在途 FrameHandle 保活）
    std::shared_ptr<VideoFramePool> pool;
    std::uint32_t pool_width = 0;   // 当前帧池对应的解码分辨率
    std::uint32_t pool_height = 0;
    std::unique_ptr<IDrmNv12Transfer> drm_nv12_transfer = CreateDrmNv12Transfer();

    // 状态计数
    std::atomic<uint64_t> decoded_count{0};
    std::atomic<uint64_t> dropped_count{0};
    std::atomic<uint64_t> error_count{0};
    std::atomic<uint64_t> encoded_frame_count{0};
    std::atomic<uint64_t> encoded_bytes{0};
    std::atomic<uint64_t> key_frame_count{0};
    std::atomic<uint64_t> slow_decode_count{0};
    std::atomic<uint64_t> hardware_transfer_buffer_build_count{0};
    std::atomic<uint64_t> rga_dma_transfer_count{0};
    std::atomic<uint64_t> rga_dma_fallback_count{0};
    std::atomic<bool> drm_layout_logged{false};
    bool rga_dma_disabled = false;  // 仅解码线程访问；布局不支持时会话内关闭
    bool hardware_disabled_session = false;  // 硬解持续失败后本会话禁用（仅解码线程）
    std::uint32_t consecutive_hw_failures = 0;  // 仅解码线程访问
    std::atomic<common::VideoCodec> active_codec{common::VideoCodec::kUnknown};
    std::atomic<bool> hardware_decoder_active{false};
    common::LatencyStatistics input_queue_latency;
    common::LatencyStatistics decode_latency;
    common::LatencyStatistics ingress_to_decoded_latency;
    // 细分统计使用约10秒的256样本窗口，便于观察长时间运行后的突发变化。
    common::LatencyStatistics packet_prepare_latency{256};
    common::LatencyStatistics send_packet_latency{256};
    common::LatencyStatistics receive_frame_latency{256};
    common::LatencyStatistics hardware_transfer_prepare_latency{256};
    common::LatencyStatistics hardware_transfer_latency{256};
    common::LatencyStatistics rga_dma_transfer_latency{256};
    common::LatencyStatistics frame_copy_latency{256};

    /// 创建帧内存池（按解码分辨率）。
    /// @throw std::invalid_argument / std::bad_alloc 池参数非法或内存不足
    // 同分辨率解码期间复用池，避免每帧申请大块 NV12 缓冲；输入分辨率变化时由
    // EnsurePool 重建，旧池由在途 FrameHandle 持有的 shared_ptr 保活。
    void CreatePool(int width, int height) {
        VideoFrameInfo frame_template;
        frame_template.width = static_cast<std::uint32_t>(width);
        frame_template.height = static_cast<std::uint32_t>(height);
        frame_template.hor_stride =
            AlignUp(frame_template.width, config.stride_alignment);
        frame_template.ver_stride = frame_template.height;
        frame_template.format = PixelFormat::kYuv420SpNv12;
        // 先建新池再替换，创建失败时保留旧池不被破坏。
        auto new_pool =
            std::make_shared<VideoFramePool>(config.pool_capacity, frame_template);
        pool = std::move(new_pool);
        pool_width = frame_template.width;
        pool_height = frame_template.height;
        SPDLOG_INFO("解码帧内存池创建: 容量={} 分辨率={}x{} 水平stride={} 槽位={}B",
                    config.pool_capacity, frame_template.width,
                    frame_template.height, frame_template.hor_stride,
                    pool->SlotSize());
    }

    bool EnsurePool(int width, int height) {
        if (width <= 0 || height <= 0) {
            return false;
        }
        // 仅当池尺寸与当前解码帧一致才复用；尺寸变化必须重建并切换目标 stride。
        if (pool != nullptr &&
            pool_width == static_cast<std::uint32_t>(width) &&
            pool_height == static_cast<std::uint32_t>(height)) {
            return true;
        }
        try {
            CreatePool(width, height);
            return true;
        } catch (const std::exception& e) {
            ++error_count;
            if (ShouldLogThrottled(error_count)) {
                SPDLOG_ERROR("视频解码器创建帧内存池失败: {}，累计 {}",
                             e.what(), error_count.load());
            }
            return false;
        }
    }

    /// 创建解码器；优先 rkmpp 硬解，不可用或失败时回退软解。
    /// @param parameter_sets 流级参数集（SPS/PPS 等，可空），在打开解码器前设置。
    // 硬解创建失败不影响开发机软解验证，但实机需要关注 rkmpp/DRM 日志。
    bool CreateDecoder(common::VideoCodec codec,
                       const std::vector<uint8_t>& parameter_sets) {
        AVCodecID codec_id = AV_CODEC_ID_NONE;
        if (codec == common::VideoCodec::kH265) {
            codec_id = AV_CODEC_ID_HEVC;
        } else if (codec == common::VideoCodec::kH264) {
            codec_id = AV_CODEC_ID_H264;
        } else if (codec == common::VideoCodec::kMjpeg) {
            codec_id = AV_CODEC_ID_MJPEG;
        }
        if (codec_id == AV_CODEC_ID_NONE) {
            ++error_count;
            SPDLOG_ERROR("视频解码器不支持的编码类型: codec={}", static_cast<int>(codec));
            return false;
        }

        // 硬解优先：RK3588 的 rkmpp 解码器（无对应 rkmpp 名时直接软解）
        // hardware_disabled_session：硬解能 open 但持续解码失败时被置位，
        // 本会话不再尝试硬解（NoteHardwareDecodeFailure）。
        bool hardware_attempted = false;
        const char* rkmpp_name = RkmppDecoderName(codec_id);
        if (config.prefer_hardware && !hardware_disabled_session &&
            rkmpp_name != nullptr) {
            const AVCodec* hw_decoder = avcodec_find_decoder_by_name(rkmpp_name);
            if (hw_decoder != nullptr) {
                hardware_attempted = true;
                if (TryCreateCodec(hw_decoder, true, parameter_sets)) {
                    active_codec.store(codec);
                    hardware_decoder_active.store(true);
                    return true;
                }
            }
        }

        // 回退软解（开发机无 rkmpp 为正常路径，打 INFO；硬件存在但打开失败打 WARN）
        const AVCodec* sw_decoder = avcodec_find_decoder(codec_id);
        if (sw_decoder == nullptr) {
            ++error_count;
            SPDLOG_ERROR("视频解码器未找到对应软解解码器: codec_id={}", static_cast<int>(codec_id));
            return false;
        }
        if (!TryCreateCodec(sw_decoder, false, parameter_sets)) {
            return false;
        }
        active_codec.store(codec);
        hardware_decoder_active.store(false);
        if (hardware_attempted) {
            SPDLOG_WARN("视频解码器回退软解（rkmpp 不可用）: {}", sw_decoder->name);
        } else {
            SPDLOG_INFO("视频解码器使用软解: {}", sw_decoder->name);
        }
        return true;
    }

    /// 用指定解码器创建上下文并打开；失败时释放资源返回 false。
    /// @param parameter_sets 流级参数集；在 avcodec_open2 前写入 extradata。
    bool TryCreateCodec(const AVCodec* codec, bool hardware,
                        const std::vector<uint8_t>& parameter_sets) {
        CleanupCodec();

        decoder = codec;
        is_hardware = hardware;
        codec_ctx = avcodec_alloc_context3(decoder);
        if (codec_ctx == nullptr) {
            ++error_count;
            SPDLOG_ERROR("视频解码器分配上下文失败: {}", decoder->name);
            CleanupCodec();
            return false;
        }
        codec_ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;

        // 预知分辨率写入解码上下文（0 则不写）：ffmpeg-rockchip 8.1 的
        // mjpeg_rkmpp 在送包路径（rkmpp_mjpeg_put_packet）按
        // avctx->width×height 预分配输出缓冲，宽高为 0 时 mpp_buffer_get(0)
        // 失败、首包即被拒，永远触发不了 info_change 形成死锁；其余解码器
        // 仅把它当初始 hint，码流内分辨率变化仍会覆盖。
        if (config.width > 0 && config.height > 0) {
            codec_ctx->width = static_cast<int>(config.width);
            codec_ctx->height = static_cast<int>(config.height);
        }

        // 流级参数集（SPS/PPS 等）：RTSP/容器流在流头而非逐帧码流中。
        // 重要（对齐已验证成功的原型 videoPart/rtsp_yolo_stream）：
        // - HEVC（本相机）的容器 extradata 是 HEVCDecoderConfigurationRecord
        //   （MP4 格式），而非 Annex-B NALU 序列。整块塞给 rkmpp 硬解当作参数
        //   集是错误的，会导致 rkmpp 一打开就对码流报 `invalid pps id 0` 并段错误。
        // - 正确做法：硬解交给 rkmpp 从码流内嵌的 SPS/PPS 自行解析（LIVE555 的
        //   RTP 流内嵌参数，原型实测可行），不塞容器 extradata。
        // - 软解（libx264/hevc 等）接受 mp4 config 格式 extradata，保留塞入以
        //   支持“容器头带参数”的流（H264 容器 extradata 是 Annex-B，也可用）。
        if (!is_hardware && !parameter_sets.empty()) {
            codec_ctx->extradata = static_cast<uint8_t*>(
                av_mallocz(parameter_sets.size() + AV_INPUT_BUFFER_PADDING_SIZE));
            if (codec_ctx->extradata == nullptr) {
                ++error_count;
                SPDLOG_ERROR("视频解码器分配参数集内存失败: {}", decoder->name);
                CleanupCodec();
                return false;
            }
            std::memcpy(codec_ctx->extradata, parameter_sets.data(),
                        parameter_sets.size());
            codec_ctx->extradata_size = static_cast<int>(parameter_sets.size());
        }

        if (is_hardware) {
            hw_device = CreateRkHardwareDevice(&hw_device_type_name);
            if (hw_device == nullptr) {
                ++error_count;
                if (ShouldLogThrottled(error_count)) {
                    SPDLOG_WARN("视频解码器初始化 RK 硬件设备失败，回退软解，累计 {}",
                                error_count.load());
                }
                CleanupCodec();
                return false;
            }
            codec_ctx->hw_device_ctx = av_buffer_ref(hw_device);
        }

        const int open_ret = avcodec_open2(codec_ctx, decoder, nullptr);
        if (open_ret < 0) {
            ++error_count;
            if (ShouldLogThrottled(error_count)) {
                // 不做设备类型重试矩阵：打开失败直接走既有软解回退，
                // WARN 带设备名便于定位是哪种设备上下文被拒。
                if (is_hardware) {
                    SPDLOG_WARN("视频解码器打开失败: {} 设备={} ({})，累计 {}",
                                decoder->name, hw_device_type_name,
                                AvErrorToString(open_ret), error_count.load());
                } else {
                    SPDLOG_WARN("视频解码器打开失败: {} ({})，累计 {}",
                                decoder->name, AvErrorToString(open_ret),
                                error_count.load());
                }
            }
            // 失败返回前释放本次已分配的上下文/硬件设备，保证
            // TryCreateCodec 返回 false 时 codec_ctx 必为 nullptr，不残留半初始化资源。
            CleanupCodec();
            return false;
        }

        if (is_hardware) {
            SPDLOG_INFO("视频解码器创建: {} 模式=rkmpp 硬解 设备={}", decoder->name,
                        hw_device_type_name);
        } else {
            SPDLOG_INFO("视频解码器创建: {} 模式=软解", decoder->name);
        }
        return true;
    }

    /// 释放解码器相关资源（幂等）。
    void CleanupCodec() {
        if (sws_ctx != nullptr) {
            sws_freeContext(sws_ctx);
            sws_ctx = nullptr;
        }
        sws_src_format = -1;
        sws_src_width = 0;
        sws_src_height = 0;
        if (decoded_frame != nullptr) {
            av_frame_free(&decoded_frame);
            decoded_frame = nullptr;
        }
        if (sw_frame != nullptr) {
            av_frame_free(&sw_frame);
            sw_frame = nullptr;
        }
        if (codec_ctx != nullptr) {
            avcodec_free_context(&codec_ctx);
            codec_ctx = nullptr;
        }
        if (hw_device != nullptr) {
            av_buffer_unref(&hw_device);
            hw_device = nullptr;
        }
        hw_device_type_name = "";
        decoder = nullptr;
        is_hardware = false;
    }

    void CleanupDecoder() {
        CleanupCodec();
        pool.reset();
        pool_width = 0;
        pool_height = 0;
        // 会话结束清理创建失败/连续失败计数；硬件禁用策略与配置语义保持不变。
        decoder_creation_failed = false;
        consecutive_hw_failures = 0;
    }

    /// 解码线程主循环。
    // 参数集消息只负责初始化；数据消息全部送入解码器，避免丢失 IDR 前的 SPS/PPS 小包。
    void DecodeLoop() {
        AVPacket* packet = av_packet_alloc();
        if (packet == nullptr) {
            ++error_count;
            SPDLOG_ERROR("视频解码器分配 AVPacket 失败");
            return;
        }

        while (!stop_requested.load()) {
            auto message = input_sub.WaitTakeFor(std::chrono::milliseconds(100));
            if (!message) {
                // Stop 关闭订阅后循环顶会退出；若尚未请求停止但订阅已关闭/未建立，
                // WaitTakeFor 会立即返回，短暂让出 CPU 避免空转忙等。
                if (!input_sub.IsOpen() && !stop_requested.load()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                continue;  // 超时或主题关闭；循环顶检查停止标志
            }
            const auto& frame = **message;

            // 参数集消息（data 空但带参数集）：仅用于初始化解码器
            if (frame.data.empty()) {
                if (!frame.parameter_sets.empty() && codec_ctx == nullptr &&
                    !decoder_creation_failed) {
                    if (!CreateDecoder(frame.codec, frame.parameter_sets)) {
                        decoder_creation_failed = true;
                    }
                }
                continue;
            }
            // 不再按“未初始化跳过非关键帧”：本款摄像头 RTSP 的 SPS/PPS 是 IDR
            // 之前独立到达的非关键帧小包，旧逻辑会丢弃它们，使 rkmpp 永远收不到
            // 参数集，随后解析 IDR 报 invalid pps 并段错误。
            // 修正（对齐原型 videoPart/rtsp_yolo_stream）：解码器未创建时，由
            // below 的 DecodeOne 用首个数据帧（任意类型）创建并与该帧一并送包，
            // 之后全量送包，由 rkmpp 自行完成 SPS/PPS 参数同步与关键帧等待。
            if (decoder_creation_failed) {
                continue;  // 创建已失败，跳过，避免无效空转
            }
            DecodeOne(frame, packet);
        }
        av_packet_free(&packet);
    }

    /// 硬解持续性失败保护（仅解码线程）：能 open 但送包/取帧持续全败时，
    /// 会话级禁用硬解并释放解码器，下个数据帧到来时重建为软解。
    // 一次性切换不反复：此后 hardware_disabled_session 保持置位到进程重启。
    void NoteHardwareDecodeFailure() {
        if (!is_hardware) {
            return;
        }
        ++consecutive_hw_failures;
        if (consecutive_hw_failures < kHwFailureFallbackThreshold) {
            return;
        }
        SPDLOG_WARN("视频解码器硬解连续 {} 次送包/取帧失败，本会话回退软解",
                    consecutive_hw_failures);
        hardware_disabled_session = true;
        consecutive_hw_failures = 0;
        CleanupCodec();
    }

    /// 取出解码器当前所有可用输出帧并发布。
    /// 正常路径在送包成功后调用一次；送包 EAGAIN 时由重试流程先调用本函数
    /// drain 出已解码帧（并发布），再重送同一访问单元。
    /// @return false 表示取帧遇到不可恢复错误（已计数、记录并触发硬解失败保护）。
    bool ReceiveAndPublishFrames(const common::EncodedFrame& encoded,
                                 std::int64_t ingress_ms,
                                 std::int64_t decode_start_us,
                                 double packet_prepare_ms,
                                 double send_packet_ms) {
        for (;;) {
            av_frame_unref(decoded_frame);
            const std::int64_t receive_start_us = MonotonicUs();
            const int recv_ret = avcodec_receive_frame(codec_ctx, decoded_frame);
            const std::int64_t receive_elapsed_us = MonotonicUs() - receive_start_us;
            if (recv_ret == AVERROR(EAGAIN) || recv_ret == AVERROR_EOF) {
                return true;
            }
            if (recv_ret < 0) {
                ++error_count;
                if (ShouldLogThrottled(error_count)) {
                    SPDLOG_ERROR("视频解码器取帧失败: {}，累计 {}",
                                 AvErrorToString(recv_ret), error_count.load());
                }
                NoteHardwareDecodeFailure();
                return false;
            }
            consecutive_hw_failures = 0;  // 成功出帧，硬解失败计数清零
            const double receive_frame_ms =
                static_cast<double>(receive_elapsed_us) / 1000.0;
            if (config.collect_detailed_latency) {
                receive_frame_latency.Add(receive_frame_ms);
            }
            PublishFrame(decoded_frame, encoded, ingress_ms, decode_start_us,
                         packet_prepare_ms, send_packet_ms, receive_frame_ms);
        }
    }

    /// 解码单个码流块并发布所有输出帧。
    // packet 使用独立 FFmpeg 缓冲，处理完后由下一次 av_packet_unref 回收复用。
    void DecodeOne(const common::EncodedFrame& encoded, AVPacket* packet) {
        const std::int64_t decode_start_us = MonotonicUs();
        encoded_frame_count.fetch_add(1);
        encoded_bytes.fetch_add(static_cast<uint64_t>(encoded.data.size()));
        if (encoded.is_key_frame) {
            key_frame_count.fetch_add(1);
        }
        const std::int64_t ingress_ms =
            static_cast<std::int64_t>(encoded.header.receive_time_ms);
        if (ingress_ms > 0 && config.collect_detailed_latency) {
            input_queue_latency.Add(
                static_cast<double>(decode_start_us / 1000 - ingress_ms));
        }
        // 首个数据帧确定编码类型并创建解码器（参数集随帧或已由参数集消息提供）
        if (codec_ctx == nullptr && !decoder_creation_failed) {
            if (!CreateDecoder(encoded.codec, encoded.parameter_sets)) {
                decoder_creation_failed = true;
                return;
            }
        }
        if (codec_ctx == nullptr) {
            return;  // 解码器创建失败，无法继续
        }
        // 分配解码/转存帧（解码器确定后尺寸已知，创建一次）
        if (decoded_frame == nullptr) {
            decoded_frame = av_frame_alloc();
            sw_frame = av_frame_alloc();
            if (decoded_frame == nullptr || sw_frame == nullptr) {
                ++error_count;
                SPDLOG_ERROR("视频解码器分配 AVFrame 失败");
                return;
            }
        }

        // 拷贝码流数据到 packet（packet 拥有缓冲，unref 语义安全；
        // 骨架期接受拷贝开销，实测不足时再优化为零拷贝引用）
        const std::int64_t packet_prepare_start_us = MonotonicUs();
        av_packet_unref(packet);
        // av_grow_packet 在空包上等价 av_new_packet（分配缓冲+padding）；
        // av_new_packet 已在 FFmpeg 8 删除，此写法 6.1/8.1 双版本通用
        const int alloc_ret =
            av_grow_packet(packet, static_cast<int>(encoded.data.size()));
        if (alloc_ret < 0) {
            ++error_count;
            if (ShouldLogThrottled(error_count)) {
                SPDLOG_ERROR("视频解码器分配 packet 失败: {}，累计 {}",
                             AvErrorToString(alloc_ret), error_count.load());
            }
            return;
        }
        std::memcpy(packet->data, encoded.data.data(), encoded.data.size());
        const double packet_prepare_ms =
            static_cast<double>(MonotonicUs() - packet_prepare_start_us) / 1000.0;
        if (config.collect_detailed_latency) {
            packet_prepare_latency.Add(packet_prepare_ms);
        }

        // 送包：正常路径单次 avcodec_send_packet 后统一 drain；
        // 若返回 EAGAIN（解码器输入槽已满），必须先取出并发布已解码帧，
        // 再重送同一 AVPacket——官方语义要求此时不得丢弃该访问单元，否则
        // H.264/H.265 参考链断裂会导致后续花屏。重试次数有界（kMaxSendPacketRetries）。
        std::int64_t send_elapsed_us = 0;
        int last_send_ret = 0;
        auto send_once = [&]() {
            const std::int64_t attempt_start_us = MonotonicUs();
            last_send_ret = avcodec_send_packet(codec_ctx, packet);
            send_elapsed_us += MonotonicUs() - attempt_start_us;
            if (last_send_ret == 0) {
                return detail::PacketSendOutcome::kAccepted;
            }
            if (last_send_ret == AVERROR(EAGAIN)) {
                return detail::PacketSendOutcome::kAgain;
            }
            return detail::PacketSendOutcome::kFailed;
        };
        bool drain_failed = false;
        auto drain_once = [&]() {
            // EAGAIN 时 packet 保持未 unref 状态，drain 后直接把同一 AVPacket 重送。
            const double partial_send_ms =
                static_cast<double>(send_elapsed_us) / 1000.0;
            if (!ReceiveAndPublishFrames(encoded, ingress_ms, decode_start_us,
                                         packet_prepare_ms, partial_send_ms)) {
                drain_failed = true;
                return false;
            }
            return true;
        };
        const detail::PacketSendOutcome send_outcome =
            detail::SendPacketWithBoundedDrain(send_once, drain_once,
                                               kMaxSendPacketRetries);
        const double send_packet_ms =
            static_cast<double>(send_elapsed_us) / 1000.0;
        if (config.collect_detailed_latency) {
            send_packet_latency.Add(send_packet_ms);
        }
        if (drain_failed) {
            return;  // drain 阶段错误已由 ReceiveAndPublishFrames 计数并记录
        }
        if (send_outcome == detail::PacketSendOutcome::kFailed) {
            ++error_count;
            if (ShouldLogThrottled(error_count)) {
                SPDLOG_ERROR("视频解码器送包失败: {}，累计 {}",
                             AvErrorToString(last_send_ret), error_count.load());
            }
            NoteHardwareDecodeFailure();
            return;
        }
        if (send_outcome == detail::PacketSendOutcome::kAgain) {
            // 已 drain 并重试上限次后仍 EAGAIN：解码器拒绝输入，计数本次访问单元
            // 丢弃并走硬解失败保护（软解场景仅计数）。
            ++error_count;
            ++dropped_count;
            if (ShouldLogThrottled(error_count)) {
                SPDLOG_ERROR(
                    "视频解码器送包持续 EAGAIN（已重试 {} 次），丢弃当前访问单元，累计 {}",
                    kMaxSendPacketRetries, error_count.load());
            }
            NoteHardwareDecodeFailure();
            return;
        }

        // 取出全部可用输出帧；正常路径与旧实现一致，仅此处调用一次 drain。
        (void)ReceiveAndPublishFrames(encoded, ingress_ms, decode_start_us,
                                      packet_prepare_ms, send_packet_ms);
    }

    /// 首次收到DRM_PRIME帧时记录DMA-BUF对象/图层/平面布局，为RGA直通适配提供依据。
    void LogDrmLayoutOnce(const AVFrame* source) {
        if (source == nullptr || source->format != AV_PIX_FMT_DRM_PRIME ||
            source->data[0] == nullptr || drm_layout_logged.exchange(true)) {
            return;
        }
        const auto* descriptor =
            reinterpret_cast<const AVDRMFrameDescriptor*>(source->data[0]);
        SPDLOG_INFO("DRM帧布局: 显示={}x{} objects={} layers={}",
                    source->width, source->height, descriptor->nb_objects,
                    descriptor->nb_layers);
        for (int object_index = 0; object_index < descriptor->nb_objects;
             ++object_index) {
            const auto& object = descriptor->objects[object_index];
            SPDLOG_INFO(
                "DRM对象[{}]: fd={} size={} modifier=0x{:016x}",
                object_index, object.fd, object.size, object.format_modifier);
        }
        for (int layer_index = 0; layer_index < descriptor->nb_layers;
             ++layer_index) {
            const auto& layer = descriptor->layers[layer_index];
            SPDLOG_INFO("DRM图层[{}]: format=0x{:08x}({}) planes={}", layer_index,
                        layer.format, FourccToString(layer.format),
                        layer.nb_planes);
            for (int plane_index = 0; plane_index < layer.nb_planes;
                 ++plane_index) {
                const auto& plane = layer.planes[plane_index];
                SPDLOG_INFO(
                    "DRM图层[{}]平面[{}]: object={} offset={} pitch={}",
                    layer_index, plane_index, plane.object_index, plane.offset,
                    plane.pitch);
            }
        }
    }

    void CompleteFrame(FrameHandle handle, const common::EncodedFrame& encoded,
                       std::int64_t ingress_ms, std::int64_t decode_start_us,
                       double packet_prepare_ms, double send_packet_ms,
                       double receive_frame_ms,
                       double hardware_transfer_prepare_ms,
                       double hardware_transfer_ms, double rga_dma_ms,
                       double frame_copy_ms) {
        const std::int64_t completed_us = MonotonicUs();
        const std::int64_t completed_ms = completed_us / 1000;
        handle.SetTiming(completed_ms, ingress_ms);
        const double total_decode_ms =
            static_cast<double>(completed_us - decode_start_us) / 1000.0;
        if (config.collect_detailed_latency) {
            decode_latency.Add(total_decode_ms);
        }
        if (config.slow_frame_threshold_ms > 0.0 && decoded_count.load() >= 100 &&
            total_decode_ms >= config.slow_frame_threshold_ms) {
            const uint64_t count = slow_decode_count.fetch_add(1) + 1;
            if (ShouldLogThrottled(count)) {
                const double measured_ms = packet_prepare_ms + send_packet_ms +
                                           receive_frame_ms +
                                           hardware_transfer_prepare_ms +
                                           hardware_transfer_ms + rga_dma_ms +
                                           frame_copy_ms;
                const double other_ms = std::max(0.0, total_decode_ms - measured_ms);
                SPDLOG_WARN(
                    "视频解码慢帧: codec={} 触发包序号={} 字节={} 关键帧={} "
                    "总耗时={:.3f}ms D1={:.3f} D2={:.3f} D3={:.3f} "
                    "D4P={:.3f} D4={:.3f} D4R={:.3f} D5={:.3f} "
                    "其余={:.3f} 累计={}",
                    CodecName(encoded.codec), encoded.header.sequence,
                    encoded.data.size(), encoded.is_key_frame, total_decode_ms,
                    packet_prepare_ms, send_packet_ms, receive_frame_ms,
                    hardware_transfer_prepare_ms, hardware_transfer_ms,
                    rga_dma_ms, frame_copy_ms, other_ms, count);
            }
        }
        if (ingress_ms > 0) {
            ingress_to_decoded_latency.Add(
                static_cast<double>(completed_ms - ingress_ms));
        }
        (void)frame_output.Emplace(std::move(handle));
        ++decoded_count;
    }

    bool TryPublishDrmFrameWithRga(
        AVFrame* source, const common::EncodedFrame& encoded,
        std::int64_t ingress_ms, std::int64_t decode_start_us,
        double packet_prepare_ms, double send_packet_ms,
        double receive_frame_ms) {
        if (!config.prefer_rga_dma_transfer || rga_dma_disabled ||
            source == nullptr || source->format != AV_PIX_FMT_DRM_PRIME ||
            source->data[0] == nullptr) {
            return false;
        }
        if (drm_nv12_transfer == nullptr || !drm_nv12_transfer->IsAvailable()) {
            rga_dma_disabled = true;
            const uint64_t count = rga_dma_fallback_count.fetch_add(1) + 1;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("RGA DMA-BUF转存不可用，回退FFmpeg硬件帧转存");
            }
            return false;
        }

        const auto* descriptor =
            reinterpret_cast<const AVDRMFrameDescriptor*>(source->data[0]);
        if (descriptor->nb_objects != 1 || descriptor->nb_layers != 1 ||
            descriptor->layers[0].nb_planes != 2) {
            rga_dma_disabled = true;
            const uint64_t count = rga_dma_fallback_count.fetch_add(1) + 1;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "RGA DMA-BUF不支持当前DRM对象布局: objects={} layers={} "
                    "planes={}，回退FFmpeg转存",
                    descriptor->nb_objects, descriptor->nb_layers,
                    descriptor->nb_layers == 1
                        ? descriptor->layers[0].nb_planes
                        : -1);
            }
            return false;
        }

        const auto& object = descriptor->objects[0];
        const auto& layer = descriptor->layers[0];
        DrmNv12Layout layout;
        layout.fd = object.fd;
        layout.object_size = object.size;
        layout.format_modifier = object.format_modifier;
        layout.drm_format = layer.format;
        layout.width = static_cast<std::uint32_t>(source->width);
        layout.height = static_cast<std::uint32_t>(source->height);
        layout.y_object_index = layer.planes[0].object_index;
        layout.y_offset = layer.planes[0].offset;
        layout.y_pitch = layer.planes[0].pitch;
        layout.uv_object_index = layer.planes[1].object_index;
        layout.uv_offset = layer.planes[1].offset;
        layout.uv_pitch = layer.planes[1].pitch;

        if (!EnsurePool(source->width, source->height)) {
            return true;
        }
        auto handle = pool->Acquire(ingress_ms);
        if (!handle.Valid()) {
            ++dropped_count;
            if (ShouldLogThrottled(dropped_count)) {
                SPDLOG_WARN("解码帧内存池已满丢帧，累计 {}", dropped_count.load());
            }
            return true;
        }

        std::string transfer_error;
        const std::int64_t rga_start_us = MonotonicUs();
        const DrmNv12TransferStatus status = drm_nv12_transfer->CopyToNv12(
            layout, handle.Data(), handle.Info().hor_stride, &transfer_error);
        const double rga_dma_ms =
            static_cast<double>(MonotonicUs() - rga_start_us) / 1000.0;
        if (status != DrmNv12TransferStatus::kSuccess) {
            const uint64_t count = rga_dma_fallback_count.fetch_add(1) + 1;
            if (status == DrmNv12TransferStatus::kUnsupportedLayout) {
                rga_dma_disabled = true;
            }
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("RGA DMA-BUF转存失败并回退FFmpeg: status={} 原因={} 累计={}",
                            static_cast<int>(status), transfer_error, count);
            }
            return false;
        }

        if (config.collect_detailed_latency) {
            rga_dma_transfer_latency.Add(rga_dma_ms);
        }
        const uint64_t success_count = rga_dma_transfer_count.fetch_add(1) + 1;
        if (success_count == 1) {
            SPDLOG_INFO(
                "视频解码启用RGA DMA-BUF直传: fd={} 分辨率={}x{} 源格式={} pitch={} "
                "目标stride={}",
                layout.fd, layout.width, layout.height,
                ClassifyDrmSpFormat(layout.drm_format) == DrmSpFormat::kNv16
                    ? "NV16转NV12"
                    : "NV12复制",
                layout.y_pitch, handle.Info().hor_stride);
        }
        CompleteFrame(std::move(handle), encoded, ingress_ms, decode_start_us,
                      packet_prepare_ms, send_packet_ms, receive_frame_ms,
                      0.0, 0.0, rga_dma_ms, 0.0);
        return true;
    }

    /// 将解码帧转为 NV12 写入内存池并发布。
    // 硬件帧优先经RGA DMA-BUF直传到内存池；失败时回退FFmpeg转存。
    void PublishFrame(AVFrame* source, const common::EncodedFrame& encoded,
                      std::int64_t ingress_ms, std::int64_t decode_start_us,
                      double packet_prepare_ms, double send_packet_ms,
                      double receive_frame_ms) {
        LogDrmLayoutOnce(source);
        if (TryPublishDrmFrameWithRga(
                source, encoded, ingress_ms, decode_start_us,
                packet_prepare_ms, send_packet_ms, receive_frame_ms)) {
            return;
        }

        // 硬解帧（DRM_PRIME 或带 hw_frames_ctx）：回退从DRM转存到系统内存NV12。
        AVFrame* frame = source;
        double hardware_transfer_prepare_ms = 0.0;
        double hardware_transfer_ms = 0.0;
        if (source->format == AV_PIX_FMT_DRM_PRIME ||
            source->hw_frames_ctx != nullptr) {
            const std::int64_t transfer_prepare_start_us = MonotonicUs();
            // av_hwframe_transfer_data允许复用已分配的目标帧。旧实现每帧unref，
            // 会使FFmpeg每帧重新av_frame_get_buffer；实机已定位到D4偶发从约
            // 1.8ms升至10~15ms，因此保留首帧自动分配的NV12缓冲并重复写入。
            bool needs_build = sw_frame->buf[0] == nullptr;
            if (!needs_build &&
                (sw_frame->width != source->width ||
                 sw_frame->height != source->height)) {
                av_frame_unref(sw_frame);
                needs_build = true;
            }
            if (!needs_build) {
                const int writable_ret = av_frame_make_writable(sw_frame);
                if (writable_ret < 0) {
                    ++error_count;
                    if (ShouldLogThrottled(error_count)) {
                        SPDLOG_ERROR("视频解码器硬件转存目标帧不可写: {}，累计 {}",
                                     AvErrorToString(writable_ret), error_count.load());
                    }
                    return;
                }
            }

            hardware_transfer_prepare_ms = static_cast<double>(
                MonotonicUs() - transfer_prepare_start_us) / 1000.0;
            if (config.collect_detailed_latency) {
                hardware_transfer_prepare_latency.Add(hardware_transfer_prepare_ms);
            }

            const std::int64_t transfer_start_us = MonotonicUs();
            int transfer_ret = av_hwframe_transfer_data(sw_frame, source, 0);
            // 像素格式或硬件上下文变化时，复用缓冲可能不再兼容；清空后允许
            // FFmpeg按新硬件帧参数重建一次，避免整条视频链路中断。
            if (transfer_ret < 0 && !needs_build) {
                av_frame_unref(sw_frame);
                needs_build = true;
                transfer_ret = av_hwframe_transfer_data(sw_frame, source, 0);
            }
            if (transfer_ret < 0) {
                ++error_count;
                if (ShouldLogThrottled(error_count)) {
                    SPDLOG_ERROR("视频解码器硬件帧转存失败: {}，累计 {}",
                                 AvErrorToString(transfer_ret), error_count.load());
                }
                return;
            }
            if (needs_build) {
                hardware_transfer_buffer_build_count.fetch_add(1);
            }
            hardware_transfer_ms =
                static_cast<double>(MonotonicUs() - transfer_start_us) / 1000.0;
            if (config.collect_detailed_latency) {
                hardware_transfer_latency.Add(hardware_transfer_ms);
            }
            frame = sw_frame;
        }

        const int width = frame->width;
        const int height = frame->height;
        if (width <= 0 || height <= 0) {
            return;
        }

        // 懒建池：首帧确定分辨率
        if (!EnsurePool(width, height)) {
            return;
        }

        const std::int64_t frame_copy_start_us = MonotonicUs();
        auto handle = pool->Acquire(ingress_ms);
        if (!handle.Valid()) {
            ++dropped_count;
            if (ShouldLogThrottled(dropped_count)) {
                SPDLOG_WARN("解码帧内存池已满丢帧，累计 {}", dropped_count.load());
            }
            return;
        }

        const VideoFrameInfo& info = handle.Info();
        std::byte* dst = handle.Data();
        const int dst_stride = static_cast<int>(info.hor_stride);

        // 目标 NV12（Y 平面 + UV 半平面）。
        // 硬解（rkmpp）输出为 NV12，直接按源 linesize 逐行 memcpy，不经过
        // sws_scale（sws_scale 在部分源码 linesize/UV 指针组合下会踩内存段错误，
        // 且 NV12→NV12 同形时是纯拷贝，无缩放）。
        // 仅软解（YUV420P）需要 sws_scale 转 NV12。
        if (frame->format == AV_PIX_FMT_NV12) {
            if (frame->data[0] == nullptr || frame->data[1] == nullptr) {
                ++error_count;
                if (ShouldLogThrottled(error_count)) {
                    SPDLOG_ERROR("视频解码器 NV12 帧数据指针为空，累计 {}",
                                 error_count.load());
                }
                return;
            }
            const int src_stride_v = frame->linesize[0];
            const uint8_t* src_y = frame->data[0];
            uint8_t* dst_y = reinterpret_cast<uint8_t*>(dst);
            for (int row = 0; row < height; ++row) {
                std::memcpy(dst_y + static_cast<size_t>(row) * dst_stride,
                            src_y + static_cast<size_t>(row) * src_stride_v,
                            static_cast<size_t>(width));
            }
            // UV 半平面：高度 h/2 行，每行 2 字节/像素
            const int src_stride_uv = frame->linesize[1];
            const uint8_t* src_uv = frame->data[1];
            uint8_t* dst_uv =
                reinterpret_cast<uint8_t*>(dst) +
                static_cast<size_t>(dst_stride) * height;
            for (int row = 0; row < height / 2; ++row) {
                std::memcpy(dst_uv + static_cast<size_t>(row) * dst_stride,
                            src_uv + static_cast<size_t>(row) * src_stride_uv,
                            static_cast<size_t>(width));
            }
        } else {
            // 软解 YUV420P → NV12 经 sws_scale。
            uint8_t* dst_planes[2] = {reinterpret_cast<uint8_t*>(dst),
                                      reinterpret_cast<uint8_t*>(dst) +
                                          static_cast<size_t>(dst_stride) * height};
            int dst_linesize[2] = {dst_stride, dst_stride};

            // sws 上下文按源格式 + 宽高缓存：任一项变化都必须重建，避免按旧尺寸
            // 转换导致新帧内容缺失/布局错乱。
            if (sws_ctx == nullptr || sws_src_format != frame->format ||
                sws_src_width != width || sws_src_height != height) {
                if (sws_ctx != nullptr) {
                    sws_freeContext(sws_ctx);
                    sws_ctx = nullptr;
                }
                sws_src_format = -1;
                sws_src_width = 0;
                sws_src_height = 0;
                // 现代创建路径（sws_alloc_context + av_opt + sws_init_context）：
                // FFmpeg 8 libswscale 9 下旧式 sws_getContext 有弃用风险，
                // 该写法 5.1+ 引入，6.1/8.1 双版本通用
                sws_ctx = sws_alloc_context();
                if (sws_ctx != nullptr) {
                    av_opt_set_int(sws_ctx, "srcw", width, 0);
                    av_opt_set_int(sws_ctx, "srch", height, 0);
                    av_opt_set_int(sws_ctx, "dstw", width, 0);
                    av_opt_set_int(sws_ctx, "dsth", height, 0);
                    av_opt_set_pixel_fmt(sws_ctx, "src_format",
                                         static_cast<AVPixelFormat>(frame->format), 0);
                    av_opt_set_pixel_fmt(sws_ctx, "dst_format", AV_PIX_FMT_NV12, 0);
                    av_opt_set_int(sws_ctx, "sws_flags", SWS_BILINEAR, 0);
                    if (sws_init_context(sws_ctx, nullptr, nullptr) < 0) {
                        sws_freeContext(sws_ctx);
                        sws_ctx = nullptr;
                    }
                }
                if (sws_ctx == nullptr) {
                    ++error_count;
                    if (ShouldLogThrottled(error_count)) {
                        SPDLOG_ERROR("视频解码器创建 sws 转换上下文失败(源格式={})，累计 {}",
                                     frame->format, error_count.load());
                    }
                    return;
                }
                sws_src_format = frame->format;
                sws_src_width = width;
                sws_src_height = height;
            }

            sws_scale(sws_ctx, frame->data, frame->linesize, 0, height,
                      dst_planes, dst_linesize);
        }

        const double frame_copy_ms =
            static_cast<double>(MonotonicUs() - frame_copy_start_us) / 1000.0;
        if (config.collect_detailed_latency) {
            frame_copy_latency.Add(frame_copy_ms);
        }
        CompleteFrame(std::move(handle), encoded, ingress_ms, decode_start_us,
                      packet_prepare_ms, send_packet_ms, receive_frame_ms,
                      hardware_transfer_prepare_ms, hardware_transfer_ms,
                      0.0, frame_copy_ms);
    }

    // 停止时关闭输入订阅并等待解码线程退出，保证不会有线程继续访问池或输出 Topic。
    void Stop() {
        if (!thread.joinable()) {
            return;
        }
        stop_requested = true;
        input_sub.Reset();  // 唤醒 WaitTakeFor 中的等待
        thread.join();
        // join 后清理会话资源（解码器/sws/帧缓冲/内存池），再次 Start 可干净重建；
        // 已发布的在途 FrameHandle 通过 shared_ptr 保活旧池，不受清理影响。
        CleanupDecoder();
    }
};

VideoDecoder::VideoDecoder(VideoDecoderConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {
    SPDLOG_INFO(
        "视频解码器创建: 池容量={} 预置分辨率={}x{} 硬解优先={} "
        "RGA_DMA优先={} RGA_DMA可用={}",
        impl_->config.pool_capacity, impl_->config.width, impl_->config.height,
        impl_->config.prefer_hardware, impl_->config.prefer_rga_dma_transfer,
        impl_->drm_nv12_transfer != nullptr &&
            impl_->drm_nv12_transfer->IsAvailable());
}

VideoDecoder::~VideoDecoder() {
    if (impl_ != nullptr) {
        impl_->Stop();
    }
    SPDLOG_INFO("视频解码器销毁");
}

// 启动：已知分辨率时预建池；未知分辨率则由首个解码帧懒创建。
bool VideoDecoder::Start() {
    if (impl_->thread.joinable()) {
        return true;  // 已启动，幂等
    }
    impl_->stop_requested = false;
    // 预知分辨率时预建池（避免首帧瞬时分配大块内存）
    if (impl_->config.width > 0 && impl_->config.height > 0) {
        try {
            impl_->CreatePool(impl_->config.width, impl_->config.height);
        } catch (const std::exception& e) {
            impl_->error_count.fetch_add(1);
            SPDLOG_ERROR("视频解码器启动失败（预建内存池）: {}", e.what());
            return false;
        }
    }
    // Stop 会 Reset 输入订阅；重启时若已关闭则重新订阅同一主题（已打开则不重复）。
    if (!impl_->input_sub.IsOpen() && impl_->input_topic != nullptr) {
        impl_->input_sub = impl_->input_topic->Subscribe(8);
    }
    impl_->thread = std::thread(&Impl::DecodeLoop, impl_.get());
    SPDLOG_INFO("视频解码器启动");
    return true;
}

void VideoDecoder::Stop() {
    impl_->Stop();
    SPDLOG_INFO("视频解码器停止");
}

bool VideoDecoder::IsRunning() const {
    return impl_->thread.joinable();
}

void VideoDecoder::SetInput(common::Topic<common::EncodedFrame>& input) {
    impl_->input_topic = &input;  // 保存主题指针，供 Stop 后 Start 重新订阅
    // 队列容量 8：码流块小、频率 25fps，适度缓冲抗抖动；解码落后由
    // kDropOldest 策略保证只处理最新
    impl_->input_sub = input.Subscribe(8);
}

common::Topic<FrameHandle>& VideoDecoder::FrameOutput() {
    return impl_->frame_output;
}

uint64_t VideoDecoder::DecodedFrameCount() const {
    return impl_->decoded_count.load();
}

uint64_t VideoDecoder::DroppedFrameCount() const {
    return impl_->dropped_count.load();
}

uint64_t VideoDecoder::ErrorCount() const {
    return impl_->error_count.load();
}

common::LatencySummary VideoDecoder::InputQueueLatency() const {
    return impl_->input_queue_latency.Snapshot();
}

common::LatencySummary VideoDecoder::DecodeLatency() const {
    return impl_->decode_latency.Snapshot();
}

common::LatencySummary VideoDecoder::IngressToDecodedLatency() const {
    return impl_->ingress_to_decoded_latency.Snapshot();
}

common::LatencySummary VideoDecoder::PacketPrepareLatency() const {
    return impl_->packet_prepare_latency.Snapshot();
}

common::LatencySummary VideoDecoder::SendPacketLatency() const {
    return impl_->send_packet_latency.Snapshot();
}

common::LatencySummary VideoDecoder::ReceiveFrameLatency() const {
    return impl_->receive_frame_latency.Snapshot();
}

common::LatencySummary VideoDecoder::HardwareTransferPrepareLatency() const {
    return impl_->hardware_transfer_prepare_latency.Snapshot();
}

common::LatencySummary VideoDecoder::HardwareTransferLatency() const {
    return impl_->hardware_transfer_latency.Snapshot();
}

common::LatencySummary VideoDecoder::RgaDmaTransferLatency() const {
    return impl_->rga_dma_transfer_latency.Snapshot();
}

common::LatencySummary VideoDecoder::FrameCopyLatency() const {
    return impl_->frame_copy_latency.Snapshot();
}

common::VideoCodec VideoDecoder::ActiveCodec() const {
    return impl_->active_codec.load();
}

bool VideoDecoder::IsHardwareDecoder() const {
    return impl_->hardware_decoder_active.load();
}

uint64_t VideoDecoder::EncodedFrameCount() const {
    return impl_->encoded_frame_count.load();
}

uint64_t VideoDecoder::EncodedBytes() const {
    return impl_->encoded_bytes.load();
}

uint64_t VideoDecoder::KeyFrameCount() const {
    return impl_->key_frame_count.load();
}

uint64_t VideoDecoder::HardwareTransferBufferBuildCount() const {
    return impl_->hardware_transfer_buffer_build_count.load();
}

uint64_t VideoDecoder::RgaDmaTransferCount() const {
    return impl_->rga_dma_transfer_count.load();
}

uint64_t VideoDecoder::RgaDmaFallbackCount() const {
    return impl_->rga_dma_fallback_count.load();
}

}  // namespace drone::video
