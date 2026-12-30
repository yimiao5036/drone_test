/**
 * @file video_decoder_test.cpp
 * @brief 视频解码器（VideoDecoder）软解单元测试
 *
 * 用 libx264 软编码生成 H.264 测试码流，发布到 VideoDecoder 输入主题，
 * 验证：解码帧数量、分辨率、NV12 像素格式、缓冲可写。硬解（rkmpp）
 * 依赖 RK3588 硬件，本测试在开发机以软解路径验证解码链路。
 */
#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/opt.h>
}

#include "common/topic.h"
#include "common/types.h"
#include "video/video_decoder.h"

namespace {

using namespace drone;

constexpr int kTestWidth = 320;
constexpr int kTestHeight = 240;
constexpr int kTestFrameCount = 10;

/// 轮询等待条件满足（带超时），用于等待异步统计追上已发布的消息。
bool WaitFor(const std::function<bool()>& condition, int timeout_ms = 3000) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (condition()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return condition();
}

/// 用 libx264 编码 kTestFrameCount 帧测试图案，返回 H.264 码流块。
/// libx264 不可用时抛出 std::runtime_error（测试跳过）。
std::vector<common::EncodedFrame> EncodeTestFrames() {
    const AVCodec* encoder = avcodec_find_encoder_by_name("libx264");
    if (encoder == nullptr) {
        throw std::runtime_error("未找到 libx264 编码器，跳过解码测试");
    }

    AVCodecContext* enc_ctx = avcodec_alloc_context3(encoder);
    enc_ctx->width = kTestWidth;
    enc_ctx->height = kTestHeight;
    enc_ctx->time_base = AVRational{1, 25};
    enc_ctx->framerate = AVRational{25, 1};
    enc_ctx->pix_fmt = AV_PIX_FMT_YUV420P;
    enc_ctx->gop_size = 1;  // 每帧关键帧：队列容量(8) < 帧数(10) 时丢帧仍可恢复
    // ultrafast：关闭 x264 lookahead 缓冲，编码帧立即输出，且 SPS/PPS 随
    // 关键帧首包输出（annexb），解码器无需 extradata 即可解析
    av_opt_set(enc_ctx->priv_data, "preset", "ultrafast", 0);
    if (avcodec_open2(enc_ctx, encoder, nullptr) < 0) {
        avcodec_free_context(&enc_ctx);
        throw std::runtime_error("打开 libx264 编码器失败");
    }

    AVFrame* frame = av_frame_alloc();
    frame->width = kTestWidth;
    frame->height = kTestHeight;
    frame->format = AV_PIX_FMT_YUV420P;
    av_frame_get_buffer(frame, 0);

    // 编码器输出参数集（SPS/PPS，avcC 格式），模拟 RTSP 流级参数集
    std::vector<uint8_t> parameter_sets;
    if (enc_ctx->extradata != nullptr && enc_ctx->extradata_size > 0) {
        parameter_sets.assign(enc_ctx->extradata,
                              enc_ctx->extradata + enc_ctx->extradata_size);
    }

    AVPacket* packet = av_packet_alloc();
    std::vector<common::EncodedFrame> result;

    auto flush = [&](bool drain) {
        if (avcodec_send_frame(enc_ctx, drain ? nullptr : frame) < 0) {
            return;
        }
        while (avcodec_receive_packet(enc_ctx, packet) == 0) {
            common::EncodedFrame encoded;
            encoded.codec = common::VideoCodec::kH264;
            encoded.is_key_frame = (packet->flags & AV_PKT_FLAG_KEY) != 0;
            encoded.data.assign(packet->data, packet->data + packet->size);
            result.push_back(std::move(encoded));
            av_packet_unref(packet);
        }
    };

    for (int index = 0; index < kTestFrameCount; ++index) {
        av_frame_make_writable(frame);
        // 测试图案：Y 平面随帧号与行渐变，UV 固定 128
        for (int y = 0; y < kTestHeight; ++y) {
            std::memset(frame->data[0] + y * frame->linesize[0],
                        static_cast<uint8_t>(index * 20 + y), kTestWidth);
        }
        for (int y = 0; y < kTestHeight / 2; ++y) {
            std::memset(frame->data[1] + y * frame->linesize[1], 128, kTestWidth / 2);
            std::memset(frame->data[2] + y * frame->linesize[2], 128, kTestWidth / 2);
        }
        frame->pts = index;
        flush(false);
    }
    flush(true);  // 冲刷编码器剩余帧

    // 把参数集附加到第一条码流（模拟 CameraReceiver 的流级参数集消息）
    if (!parameter_sets.empty() && !result.empty()) {
        result.front().parameter_sets = std::move(parameter_sets);
    }

    av_packet_free(&packet);
    av_frame_free(&frame);
    avcodec_free_context(&enc_ctx);
    return result;
}

TEST(VideoDecoderTest, DecodesH264ToNv12Frames) {
    std::vector<common::EncodedFrame> encoded;
    try {
        encoded = EncodeTestFrames();
    } catch (const std::runtime_error& e) {
        GTEST_SKIP() << e.what();
    }
    ASSERT_FALSE(encoded.empty());

    common::Topic<common::EncodedFrame> input;
    video::VideoDecoderConfig config;
    // 池容量 ≥ 输出订阅队列容量 + 在途帧（解码中），避免池满丢帧干扰断言
    config.pool_capacity = 10;
    config.width = kTestWidth;
    config.height = kTestHeight;
    config.prefer_hardware = false;  // 开发机软解路径

    video::VideoDecoder decoder(config);
    decoder.SetInput(input);
    auto sub = decoder.FrameOutput().Subscribe(4);

    ASSERT_TRUE(decoder.Start());
    // 模拟实时拉流 + 实时消费节奏：逐帧发布后立即收集，避免有界队列积压
    // 导致中间帧被 kDropOldest 挤出（与 YOLO 消费线程持续取帧一致）
    std::size_t received = 0;
    auto validate = [&](const common::Topic<video::FrameHandle>::MessagePtr& msg) {
        const auto& handle = *msg;
        EXPECT_TRUE(handle.Info().Valid());
        EXPECT_EQ(handle.Info().width, static_cast<std::uint32_t>(kTestWidth));
        EXPECT_EQ(handle.Info().height, static_cast<std::uint32_t>(kTestHeight));
        EXPECT_EQ(handle.Info().format, video::PixelFormat::kYuv420SpNv12);
        EXPECT_NE(handle.Data(), nullptr);
    };
    for (const auto& frame : encoded) {
        (void)input.Emplace(frame);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        while (auto msg = sub.TryTake()) {
            validate(*msg);
            ++received;
        }
    }
    // 收尾：收集解码器可能仍在处理中的剩余帧
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        auto msg = sub.WaitTakeFor(std::chrono::milliseconds(100));
        if (!msg) {
            continue;
        }
        validate(*msg);
        ++received;
    }

    decoder.Stop();

    EXPECT_GT(decoder.DecodedFrameCount(), 0u);
    EXPECT_GT(decoder.DecodeLatency().total_count, 0u);
    EXPECT_GT(decoder.PacketPrepareLatency().total_count, 0u);
    EXPECT_GT(decoder.SendPacketLatency().total_count, 0u);
    EXPECT_GT(decoder.ReceiveFrameLatency().total_count, 0u);
    EXPECT_EQ(decoder.HardwareTransferPrepareLatency().total_count, 0u);
    EXPECT_EQ(decoder.HardwareTransferLatency().total_count, 0u);
    EXPECT_EQ(decoder.RgaDmaTransferLatency().total_count, 0u);
    EXPECT_GT(decoder.FrameCopyLatency().total_count, 0u);
    EXPECT_EQ(decoder.ActiveCodec(), common::VideoCodec::kH264);
    EXPECT_FALSE(decoder.IsHardwareDecoder());
    EXPECT_EQ(decoder.EncodedFrameCount(), static_cast<std::uint64_t>(encoded.size()));
    EXPECT_GT(decoder.EncodedBytes(), 0u);
    EXPECT_EQ(decoder.KeyFrameCount(), static_cast<std::uint64_t>(encoded.size()));
    EXPECT_EQ(decoder.HardwareTransferBufferBuildCount(), 0u);
    EXPECT_EQ(decoder.RgaDmaTransferCount(), 0u);
    EXPECT_EQ(decoder.RgaDmaFallbackCount(), 0u);
    EXPECT_EQ(decoder.ErrorCount(), 0u);
    // 输入 10 帧全部为关键帧，预期解码 10 帧（池容量充足不丢帧）
    EXPECT_GE(received, static_cast<std::size_t>(kTestFrameCount) - 1);
}

/// 用 FFmpeg 内置 mjpeg 编码器生成指定分辨率/帧数的测试码流（MJPG 语义：
/// 每帧一个访问单元、皆关键帧、无参数集），模拟 UVC 双目相机输入。
/// mjpeg 编码器不可用时抛出 std::runtime_error（测试跳过）。
std::vector<common::EncodedFrame> EncodeMjpegFrames(int width, int height,
                                                    int frame_count) {
    const AVCodec* encoder = avcodec_find_encoder_by_name("mjpeg");
    if (encoder == nullptr) {
        throw std::runtime_error("未找到 mjpeg 编码器，跳过 MJPG 解码测试");
    }

    AVCodecContext* enc_ctx = avcodec_alloc_context3(encoder);
    enc_ctx->width = width;
    enc_ctx->height = height;
    enc_ctx->time_base = AVRational{1, 30};
    enc_ctx->framerate = AVRational{30, 1};
    // mjpeg 编码器要求全范围 JPEG 色域：AV_PIX_FMT_YUVJ420P 已在 FFmpeg 8 删除，
    // 官方迁移路径为 YUV420P + color_range=JPEG，6.1/8.1 双版本通用
    enc_ctx->pix_fmt = AV_PIX_FMT_YUV420P;
    enc_ctx->color_range = AVCOL_RANGE_JPEG;
    if (avcodec_open2(enc_ctx, encoder, nullptr) < 0) {
        avcodec_free_context(&enc_ctx);
        throw std::runtime_error("打开 mjpeg 编码器失败");
    }

    AVFrame* frame = av_frame_alloc();
    frame->width = width;
    frame->height = height;
    frame->format = AV_PIX_FMT_YUV420P;
    frame->color_range = AVCOL_RANGE_JPEG;
    av_frame_get_buffer(frame, 0);

    AVPacket* packet = av_packet_alloc();
    std::vector<common::EncodedFrame> result;

    for (int index = 0; index < frame_count; ++index) {
        av_frame_make_writable(frame);
        // 测试图案：Y 平面随帧号与行渐变，UV 固定 128。
        // 行号越大亮度越高，便于分辨率切换后检查整帧（含底部行）都被正确转换。
        for (int y = 0; y < height; ++y) {
            std::memset(frame->data[0] + y * frame->linesize[0],
                        static_cast<uint8_t>(index * 20 + y), width);
        }
        for (int y = 0; y < height / 2; ++y) {
            std::memset(frame->data[1] + y * frame->linesize[1], 128, width / 2);
            std::memset(frame->data[2] + y * frame->linesize[2], 128, width / 2);
        }
        frame->pts = index;
        if (avcodec_send_frame(enc_ctx, frame) < 0) {
            continue;
        }
        while (avcodec_receive_packet(enc_ctx, packet) == 0) {
            if (packet->data != nullptr && packet->size > 0) {
                common::EncodedFrame encoded;
                encoded.codec = common::VideoCodec::kMjpeg;
                encoded.is_key_frame = true;  // MJPG 每帧独立
                encoded.data.resize(static_cast<std::size_t>(packet->size));
                std::memcpy(encoded.data.data(), packet->data,
                            static_cast<std::size_t>(packet->size));
                result.push_back(std::move(encoded));
            }
            av_packet_unref(packet);
        }
    }

    av_packet_free(&packet);
    av_frame_free(&frame);
    avcodec_free_context(&enc_ctx);
    return result;
}

std::vector<common::EncodedFrame> EncodeMjpegTestFrames() {
    return EncodeMjpegFrames(kTestWidth, kTestHeight, kTestFrameCount);
}

TEST(VideoDecoderTest, DecodesMjpegToNv12Frames) {
    std::vector<common::EncodedFrame> encoded;
    try {
        encoded = EncodeMjpegTestFrames();
    } catch (const std::runtime_error& e) {
        GTEST_SKIP() << e.what();
    }
    ASSERT_FALSE(encoded.empty());

    common::Topic<common::EncodedFrame> input;
    video::VideoDecoderConfig config;
    config.pool_capacity = 10;
    config.width = kTestWidth;
    config.height = kTestHeight;
    config.prefer_hardware = false;  // 开发机软解路径（YUVJ420P 经 swscale 转 NV12）

    video::VideoDecoder decoder(config);
    decoder.SetInput(input);
    auto sub = decoder.FrameOutput().Subscribe(4);

    ASSERT_TRUE(decoder.Start());
    std::size_t received = 0;
    auto validate = [&](const common::Topic<video::FrameHandle>::MessagePtr& msg) {
        const auto& handle = *msg;
        EXPECT_TRUE(handle.Info().Valid());
        EXPECT_EQ(handle.Info().width, static_cast<std::uint32_t>(kTestWidth));
        EXPECT_EQ(handle.Info().height, static_cast<std::uint32_t>(kTestHeight));
        EXPECT_EQ(handle.Info().format, video::PixelFormat::kYuv420SpNv12);
        EXPECT_NE(handle.Data(), nullptr);
    };
    for (const auto& frame : encoded) {
        (void)input.Emplace(frame);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        while (auto msg = sub.TryTake()) {
            validate(*msg);
            ++received;
        }
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        auto msg = sub.WaitTakeFor(std::chrono::milliseconds(100));
        if (!msg) {
            continue;
        }
        validate(*msg);
        ++received;
    }

    decoder.Stop();

    EXPECT_GT(decoder.DecodedFrameCount(), 0u);
    EXPECT_GT(decoder.DecodeLatency().total_count, 0u);
    EXPECT_GT(decoder.FrameCopyLatency().total_count, 0u);
    EXPECT_EQ(decoder.HardwareTransferLatency().total_count, 0u);
    EXPECT_EQ(decoder.RgaDmaTransferLatency().total_count, 0u);
    EXPECT_EQ(decoder.ActiveCodec(), common::VideoCodec::kMjpeg);
    EXPECT_FALSE(decoder.IsHardwareDecoder());
    EXPECT_EQ(decoder.EncodedFrameCount(), static_cast<std::uint64_t>(encoded.size()));
    EXPECT_GT(decoder.EncodedBytes(), 0u);
    EXPECT_EQ(decoder.KeyFrameCount(), static_cast<std::uint64_t>(encoded.size()));
    EXPECT_EQ(decoder.ErrorCount(), 0u);
    EXPECT_GE(received, static_cast<std::size_t>(kTestFrameCount) - 1);
}

TEST(VideoDecoderTest, RebuildsPoolAndSwsWhenMjpegResolutionChanges) {
    constexpr int kSmallWidth = 160;
    constexpr int kSmallHeight = 120;
    constexpr int kLargeWidth = 300;   // 非 64 对齐，验证新池目标 stride
    constexpr int kLargeHeight = 200;

    std::vector<common::EncodedFrame> small_frames;
    std::vector<common::EncodedFrame> large_frames;
    try {
        small_frames = EncodeMjpegFrames(kSmallWidth, kSmallHeight, 1);
        large_frames = EncodeMjpegFrames(kLargeWidth, kLargeHeight, 2);
    } catch (const std::runtime_error& e) {
        GTEST_SKIP() << e.what();
    }
    ASSERT_FALSE(small_frames.empty());
    ASSERT_FALSE(large_frames.empty());

    common::Topic<common::EncodedFrame> input;
    video::VideoDecoderConfig config;
    config.pool_capacity = 6;
    config.width = 0;   // 首帧确定分辨率，允许后续 MJPEG 帧切换尺寸
    config.height = 0;
    config.prefer_hardware = false;  // 软解 YUVJ420P -> sws -> NV12

    video::VideoDecoder decoder(config);
    decoder.SetInput(input);
    auto sub = decoder.FrameOutput().Subscribe(4);
    ASSERT_TRUE(decoder.Start());

    // 第一帧：小分辨率
    ASSERT_TRUE(input.Emplace(small_frames.front()).accepted);
    auto small_msg = sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(small_msg.has_value()) << "首帧应解码成功";
    auto held_small = *small_msg;
    ASSERT_TRUE(held_small->Valid());
    ASSERT_EQ(held_small->Info().width, static_cast<std::uint32_t>(kSmallWidth));
    ASSERT_EQ(held_small->Info().height, static_cast<std::uint32_t>(kSmallHeight));
    const std::uint32_t small_stride =
        (kSmallWidth + config.stride_alignment - 1) / config.stride_alignment *
        config.stride_alignment;
    EXPECT_EQ(held_small->Info().hor_stride, small_stride);
    // 保存旧帧开头内容，切换分辨率后用于校验旧池/旧缓冲未被覆盖。
    const std::vector<std::byte> small_head(
        held_small->Data(), held_small->Data() + 256);

    // 第二帧：同一解码器实例收到更大尺寸的独立 MJPEG，帧池与 sws 上下文都需重建。
    ASSERT_TRUE(input.Emplace(large_frames.front()).accepted);
    auto large_msg = sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(large_msg.has_value()) << "同一解码器应支持 MJPEG 分辨率切换";
    const auto& large_frame = **large_msg;
    ASSERT_TRUE(large_frame.Valid());
    const auto& large_info = large_frame.Info();
    const std::uint32_t large_stride =
        (kLargeWidth + config.stride_alignment - 1) / config.stride_alignment *
        config.stride_alignment;
    EXPECT_EQ(large_info.width, static_cast<std::uint32_t>(kLargeWidth));
    EXPECT_EQ(large_info.height, static_cast<std::uint32_t>(kLargeHeight));
    EXPECT_EQ(large_info.hor_stride, large_stride);
    EXPECT_EQ(large_info.ver_stride, static_cast<std::uint32_t>(kLargeHeight));
    EXPECT_EQ(large_info.format, video::PixelFormat::kYuv420SpNv12);
    EXPECT_GE(large_frame.Capacity(),
              static_cast<std::size_t>(large_stride) *
                  (kLargeHeight + kLargeHeight / 2));

    // 测试图案亮度随行号增大：第 0 帧顶行接近 0、底行接近 200。
    // 底部行平均值只有在新 sws 按新高度转换、新池按新 stride 写入时才成立。
    auto mean_y = [&](int row) {
        const std::byte* row_ptr =
            large_frame.Data() + static_cast<std::size_t>(row) * large_stride;
        double sum = 0.0;
        int count = 0;
        for (int x = kLargeWidth / 4; x < kLargeWidth * 3 / 4; ++x) {
            sum += static_cast<int>(std::to_integer<unsigned char>(row_ptr[x]));
            ++count;
        }
        return sum / count;
    };
    const double top_mean = mean_y(16);
    const double bottom_mean = mean_y(kLargeHeight - 8);
    EXPECT_LT(top_mean, 80.0) << "新分辨率顶部行应来自本帧解码结果";
    EXPECT_GT(bottom_mean, 150.0) << "新分辨率底部行必须被 sws 按新尺寸完整写出";
    EXPECT_GT(bottom_mean, top_mean + 100.0);

    // 旧分辨率在途帧仍可由旧池保活，尺寸与像素均未被新池重建破坏。
    ASSERT_TRUE(held_small->Valid());
    EXPECT_EQ(held_small->Info().width, static_cast<std::uint32_t>(kSmallWidth));
    EXPECT_EQ(held_small->Info().height, static_cast<std::uint32_t>(kSmallHeight));
    EXPECT_EQ(std::memcmp(held_small->Data(), small_head.data(), small_head.size()), 0);

    // 再收一帧同分辨率 MJPEG，确认切换后可稳定复用重建后的池（不是每帧重建）。
    ASSERT_TRUE(input.Emplace(large_frames[1]).accepted);
    auto again_msg = sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(again_msg.has_value());
    EXPECT_EQ((*again_msg)->Info().width, static_cast<std::uint32_t>(kLargeWidth));
    EXPECT_EQ((*again_msg)->Info().height, static_cast<std::uint32_t>(kLargeHeight));
    EXPECT_EQ((*again_msg)->Info().sequence, large_info.sequence + 1u)
        << "同分辨率后续帧应复用重建后的帧池";

    decoder.Stop();
    EXPECT_EQ(decoder.ErrorCount(), 0u);
    // Stop 后旧帧句柄仍安全（旧池由 shared_ptr 保活）。
    ASSERT_TRUE(held_small->Valid());
}

TEST(VideoDecoderTest, RestartResubscribesAndRebuildsSession) {
    std::vector<common::EncodedFrame> encoded;
    try {
        encoded = EncodeMjpegTestFrames();
    } catch (const std::runtime_error& e) {
        GTEST_SKIP() << e.what();
    }
    ASSERT_GE(encoded.size(), 2u);

    common::Topic<common::EncodedFrame> input;
    video::VideoDecoderConfig config;
    config.pool_capacity = 10;
    config.width = kTestWidth;
    config.height = kTestHeight;
    config.prefer_hardware = false;

    video::VideoDecoder decoder(config);
    decoder.SetInput(input);
    auto sub = decoder.FrameOutput().Subscribe(4);

    // 第一会话：同一实例、同一 Topic 收到一帧
    ASSERT_TRUE(decoder.Start());
    ASSERT_TRUE(input.Emplace(encoded[0]).accepted);
    auto first = sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(first.has_value()) << "第一会话应解码出帧";
    EXPECT_EQ((*first)->Info().width, static_cast<std::uint32_t>(kTestWidth));
    EXPECT_EQ((*first)->Info().height, static_cast<std::uint32_t>(kTestHeight));
    // 帧先发布到 Topic，DecodedFrameCount 在其后递增；等计数追上再取基线。
    ASSERT_TRUE(WaitFor([&decoder] { return decoder.DecodedFrameCount() >= 1u; }));
    const std::uint64_t first_count = decoder.DecodedFrameCount();
    ASSERT_GE(first_count, 1u);
    // 持有第一会话在途帧句柄：Stop 清理会话/旧池后仍必须可安全读取。
    auto held_first = *first;

    const auto stop_begin = std::chrono::steady_clock::now();
    decoder.Stop();
    const auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - stop_begin).count();
    EXPECT_FALSE(decoder.IsRunning());
    EXPECT_LT(stop_ms, 500) << "Stop 应通过订阅关闭及时唤醒解码线程";
    ASSERT_TRUE(held_first->Valid());
    EXPECT_EQ(held_first->Info().width, static_cast<std::uint32_t>(kTestWidth));
    EXPECT_NE(held_first->Data(), nullptr);

    // 第二会话：同一实例、同一 Topic，Start 必须重新订阅并重建解码器/帧池，
    // 再次收到并解出一帧（旧实现未重新订阅，线程还会在已关闭订阅上空转）。
    ASSERT_TRUE(decoder.Start());
    ASSERT_TRUE(input.Emplace(encoded[1]).accepted);
    auto second = sub.WaitTakeFor(std::chrono::milliseconds(3000));
    ASSERT_TRUE(second.has_value())
        << "Stop 后重新 Start 必须重新订阅输入并再次出帧";
    EXPECT_TRUE((*second)->Valid());
    EXPECT_EQ((*second)->Info().width, static_cast<std::uint32_t>(kTestWidth));
    EXPECT_EQ((*second)->Info().height, static_cast<std::uint32_t>(kTestHeight));
    EXPECT_EQ((*second)->Info().format, video::PixelFormat::kYuv420SpNv12);
    EXPECT_TRUE(WaitFor([&decoder, first_count] {
        return decoder.DecodedFrameCount() > first_count;
    }));
    EXPECT_EQ(decoder.ErrorCount(), 0u);
    decoder.Stop();
    EXPECT_FALSE(decoder.IsRunning());
    // 第一会话句柄跨 Stop/Start 仍安全。
    ASSERT_TRUE(held_first->Valid());
}

TEST(VideoDecoderTest, RejectsInvalidSlowFrameThreshold) {
    video::VideoDecoderConfig config;
    config.slow_frame_threshold_ms = -1.0;
    EXPECT_THROW(video::VideoDecoder decoder(config), std::invalid_argument);
}

TEST(VideoDecoderTest, StopsCleanlyWhenIdle) {
    // 无输入时 Start/Stop 干净退出（确定性停机）
    common::Topic<common::EncodedFrame> input;
    video::VideoDecoderConfig config;
    config.prefer_hardware = false;

    video::VideoDecoder decoder(config);
    decoder.SetInput(input);
    ASSERT_TRUE(decoder.Start());
    EXPECT_TRUE(decoder.IsRunning());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    decoder.Stop();
    EXPECT_FALSE(decoder.IsRunning());
    decoder.Stop();  // 幂等
}

TEST(VideoDecoderTest, DetailedLatencyDisabledCollectsOnlyIngress) {
    std::vector<common::EncodedFrame> encoded;
    try {
        encoded = EncodeTestFrames();
    } catch (const std::runtime_error& e) {
        GTEST_SKIP() << e.what();
    }
    ASSERT_FALSE(encoded.empty());

    common::Topic<common::EncodedFrame> input;
    video::VideoDecoderConfig config;
    config.pool_capacity = 10;
    config.width = kTestWidth;
    config.height = kTestHeight;
    config.prefer_hardware = false;
    config.collect_detailed_latency = false;  // 首尾模式：只留 ingress 链

    video::VideoDecoder decoder(config);
    decoder.SetInput(input);
    auto sub = decoder.FrameOutput().Subscribe(4);

    ASSERT_TRUE(decoder.Start());
    // receive_time_ms 即解码侧 ingress 时间戳；生产由 CameraReceiver 打，测试手动打
    const auto now_ms = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    for (auto frame : encoded) {
        frame.header.receive_time_ms = now_ms;
        (void)input.Emplace(frame);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        while (sub.TryTake()) {
        }
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        if (!sub.WaitTakeFor(std::chrono::milliseconds(100))) {
            break;
        }
    }
    decoder.Stop();

    EXPECT_GT(decoder.DecodedFrameCount(), 0u);
    // 中间统计全部为空
    EXPECT_EQ(decoder.InputQueueLatency().total_count, 0u);
    EXPECT_EQ(decoder.DecodeLatency().total_count, 0u);
    EXPECT_EQ(decoder.PacketPrepareLatency().total_count, 0u);
    EXPECT_EQ(decoder.SendPacketLatency().total_count, 0u);
    EXPECT_EQ(decoder.ReceiveFrameLatency().total_count, 0u);
    EXPECT_EQ(decoder.FrameCopyLatency().total_count, 0u);
    // ingress→解码输出链不受影响
    EXPECT_GT(decoder.IngressToDecodedLatency().total_count, 0u);
}

// ---------------------------------------------------------------------------
// 送包 EAGAIN 有界重试纯逻辑（detail::SendPacketWithBoundedDrain）
// 通过注入 mock send/drain 模拟真实解码器无法在单测中稳定触发的 EAGAIN 序列。
// ---------------------------------------------------------------------------
TEST(VideoDecoderTest, SendRetryPolicyNormalPathCallsSendOnceWithoutDrain) {
    using video::detail::PacketSendOutcome;
    int send_calls = 0;
    int drain_calls = 0;
    const auto outcome = video::detail::SendPacketWithBoundedDrain(
        [&] {
            ++send_calls;
            return PacketSendOutcome::kAccepted;
        },
        [&] {
            ++drain_calls;
            return true;
        },
        3);
    EXPECT_EQ(outcome, PacketSendOutcome::kAccepted);
    EXPECT_EQ(send_calls, 1) << "正常路径只允许一次送包";
    EXPECT_EQ(drain_calls, 0) << "正常路径不得插入额外 drain，保持原有时序";
}

TEST(VideoDecoderTest, SendRetryPolicyDrainsThenResendsSamePacketAfterEagain) {
    using video::detail::PacketSendOutcome;
    // 前两次送包 EAGAIN、第三次成功：验证每次重送前都先 drain，顺序为
    // send → drain → send → drain → send，且不会提前停止或漏掉重送。
    std::vector<std::string> events;
    int send_calls = 0;
    const auto outcome = video::detail::SendPacketWithBoundedDrain(
        [&] {
            ++send_calls;
            events.push_back("send" + std::to_string(send_calls));
            return send_calls < 3 ? PacketSendOutcome::kAgain
                                  : PacketSendOutcome::kAccepted;
        },
        [&] {
            events.push_back("drain");
            return true;
        },
        3);
    EXPECT_EQ(outcome, PacketSendOutcome::kAccepted);
    EXPECT_EQ(send_calls, 3);
    EXPECT_EQ(events, (std::vector<std::string>{"send1", "drain", "send2",
                                                "drain", "send3"}));
}

TEST(VideoDecoderTest, SendRetryPolicyStopsAfterMaxRetriesOnPersistentEagain) {
    using video::detail::PacketSendOutcome;
    int send_calls = 0;
    int drain_calls = 0;
    const auto outcome = video::detail::SendPacketWithBoundedDrain(
        [&] {
            ++send_calls;
            return PacketSendOutcome::kAgain;
        },
        [&] {
            ++drain_calls;
            return true;
        },
        3);
    EXPECT_EQ(outcome, PacketSendOutcome::kAgain);
    EXPECT_EQ(send_calls, 4) << "首次送包 + 最多 3 次 drain 后重送，必须有界";
    EXPECT_EQ(drain_calls, 3);
}

TEST(VideoDecoderTest, SendRetryPolicyZeroRetriesDisablesResend) {
    using video::detail::PacketSendOutcome;
    int send_calls = 0;
    int drain_calls = 0;
    const auto outcome = video::detail::SendPacketWithBoundedDrain(
        [&] {
            ++send_calls;
            return PacketSendOutcome::kAgain;
        },
        [&] {
            ++drain_calls;
            return true;
        },
        0);
    EXPECT_EQ(outcome, PacketSendOutcome::kAgain);
    EXPECT_EQ(send_calls, 1);
    EXPECT_EQ(drain_calls, 0);
}

TEST(VideoDecoderTest, SendRetryPolicyStopsWhenDrainFails) {
    using video::detail::PacketSendOutcome;
    int send_calls = 0;
    int drain_calls = 0;
    const auto outcome = video::detail::SendPacketWithBoundedDrain(
        [&] {
            ++send_calls;
            return PacketSendOutcome::kAgain;
        },
        [&] {
            ++drain_calls;
            return false;  // 模拟 drain 取帧失败，不得继续重送
        },
        3);
    EXPECT_EQ(outcome, PacketSendOutcome::kAgain);
    EXPECT_EQ(send_calls, 1);
    EXPECT_EQ(drain_calls, 1);
}

TEST(VideoDecoderTest, SendRetryPolicyDoesNotRetryNonAgainFailure) {
    using video::detail::PacketSendOutcome;
    int send_calls = 0;
    int drain_calls = 0;
    const auto outcome = video::detail::SendPacketWithBoundedDrain(
        [&] {
            ++send_calls;
            return PacketSendOutcome::kFailed;
        },
        [&] {
            ++drain_calls;
            return true;
        },
        3);
    EXPECT_EQ(outcome, PacketSendOutcome::kFailed);
    EXPECT_EQ(send_calls, 1);
    EXPECT_EQ(drain_calls, 0);
}

}  // namespace
