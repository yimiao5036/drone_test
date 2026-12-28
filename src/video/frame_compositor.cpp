/**
 * @file frame_compositor.cpp
 * @brief 视频帧叠加器实现（FrameCompositor）
 *
 * 订阅解码帧（NV12）与检测结果，输出叠加检测框 + 类型/置信度文字的标注帧。
 * 详细说明见 include/video/frame_compositor.h 与 frame_compositor.md。
 *
 * 绘制实现（零外部依赖）：
 * - 检测框：NV12 上按行描彩色矩形边框（边框像素改 Y → 亮度，改对应 U/V → 颜色）。
 * - 文字：内置 5×7 点阵 ASCII 字模（数字、大写字母、'.'、'%'、' '、'-'），
 *   用于渲染"类型标记 + 置信度%"（如 "UAV 85%"、"OBS 63%"）。
 *
 * 归并策略：逐帧先应用上次抽样后累积的检测结果（按 receive_time 顺序），
 * 即"取到一帧时，把截至当前收到的最新检测画上去"，实现帧-检测异步对齐。
 */
#include "video/frame_compositor.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "video/video_frame_pool.h"

#include <spdlog/spdlog.h>

namespace drone::video {

namespace {

// 叠加数据流：解码 NV12 帧 + 异步 DetectionResult → 独立输出池副本 → 标注帧 Topic。
// 输出不修改共享输入帧，避免 YOLO/RGA 与绘制线程并发访问同一缓冲。

/// 异常日志节流：第 1 次与每满 100 次才打印。
bool ShouldLogThrottled(std::uint64_t count) {
    return count == 1 || count % 100 == 0;
}

std::int64_t MonotonicUs() {
    return static_cast<std::int64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

/// 像素对齐（向上取整）。
std::uint32_t AlignUp(std::uint32_t value, std::uint32_t alignment) {
    if (alignment == 0) {
        return value;
    }
    return (value + alignment - 1) / alignment * alignment;
}

// ---------------------------------------------------------------------------
// NV12 像素写入辅助
// ---------------------------------------------------------------------------
struct Nv12Surface {
    std::byte* data = nullptr;          // 帧缓冲首地址
    std::uint32_t hor_stride = 0;       // 水平 stride（像素）
    std::uint32_t height = 0;

    std::byte* Y(uint32_t x, uint32_t y) const {
        return data + static_cast<size_t>(y) * hor_stride + x;
    }
    // NV12 UV 平面：偏移 = hor_stride*height，UV 交替存储。
    // 像素 (x,y) 对应 UV 采样 (x/2, y/2)，每采样 2 字节(U,V)。
    // 注意 NV12 第 1 字节为 U(Cb)、第 2 字节为 V(Cr)。
    std::byte* U(uint32_t x, uint32_t y) const {
        const size_t uv_base = static_cast<size_t>(hor_stride) * height;
        const size_t off = static_cast<size_t>(y / 2) * hor_stride + (x / 2) * 2;
        return data + uv_base + off;
    }
    std::byte* V(uint32_t x, uint32_t y) const {
        return U(x, y) + 1;
    }
};

struct Nv12Color {
    std::uint8_t y;
    std::uint8_t u;
    std::uint8_t v;
};

/// 高饱和红色（limited-range YUV 近似值）：用于检测框与标签实心底栏。
constexpr Nv12Color kBoxRed{82, 90, 240};
/// 原始候选检测框（未选为主目标）用亮黄色，与控制用主轨迹框区分。
constexpr Nv12Color kBoxRawYellow{173, 42, 26};
/// 主轨迹实测框且已绑定同帧同框有效测距：绿色。
constexpr Nv12Color kBoxTrackGreen{145, 52, 34};
/// 主轨迹纯预测（Coast，无本帧实测框）：洋红。
constexpr Nv12Color kBoxTrackPredicted{200, 192, 210};
/// 高亮纯白（纯亮度、中性色度）：画在红色底栏上，避免 NV12 4:2:0 色度模糊。
constexpr Nv12Color kTextWhite{235, 128, 128};

/// 绘制一个指定颜色像素：写 Y 亮度与对应采样 U/V。
inline void PlotPixel(Nv12Surface& s, uint32_t x, uint32_t y,
                      Nv12Color color = kBoxRed) {
    if (x >= s.hor_stride || y >= s.height) {
        return;
    }
    *s.Y(x, y) = static_cast<std::byte>(color.y);
    *s.U(x, y) = static_cast<std::byte>(color.u);
    *s.V(x, y) = static_cast<std::byte>(color.v);
}

/// 填充实心矩形区域（用于标签底栏，提高文字在复杂背景与压缩流下的可读性）。
void FillRect(Nv12Surface& s, int x0, int y0, int rect_w, int rect_h,
              Nv12Color color) {
    const int cx0 = std::max(0, x0);
    const int cy0 = std::max(0, y0);
    const int cx1 = std::min(static_cast<int>(s.hor_stride), x0 + rect_w);
    const int cy1 = std::min(static_cast<int>(s.height), y0 + rect_h);
    for (int y = cy0; y < cy1; ++y) {
        for (int x = cx0; x < cx1; ++x) {
            PlotPixel(s, static_cast<std::uint32_t>(x),
                      static_cast<std::uint32_t>(y), color);
        }
    }
}

// ---------------------------------------------------------------------------
// 5×7 点阵 ASCII 字模
// ---------------------------------------------------------------------------
// 使用函数而非庞大表：仅当 label 用到时才查，降低出错面。
// 每字符 7 行，每行低 5 位（bit4..bit0）表示左→右 5 点。
// 覆盖：空格、数字0-9、'.'、'%'、'-'、大写字母（类型简写用）。
std::uint8_t GlyphByte(char ch, int row) {
    // 行号 row ∈ [0,7)。字符基础字形定义。
    switch (ch) {
        case ' ': return 0x00;
        case '0': { const std::uint8_t g[7]={0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}; return g[row]; }
        case '1': { const std::uint8_t g[7]={0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}; return g[row]; }
        case '2': { const std::uint8_t g[7]={0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}; return g[row]; }
        case '3': { const std::uint8_t g[7]={0x0E,0x11,0x01,0x0E,0x01,0x11,0x0E}; return g[row]; }
        case '4': { const std::uint8_t g[7]={0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}; return g[row]; }
        case '5': { const std::uint8_t g[7]={0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}; return g[row]; }
        case '6': { const std::uint8_t g[7]={0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}; return g[row]; }
        case '7': { const std::uint8_t g[7]={0x1F,0x01,0x02,0x04,0x08,0x08,0x08}; return g[row]; }
        case '8': { const std::uint8_t g[7]={0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}; return g[row]; }
        case '9': { const std::uint8_t g[7]={0x0E,0x11,0x11,0x0F,0x01,0x01,0x0E}; return g[row]; }
        case '.': { const std::uint8_t g[7]={0x00,0x00,0x00,0x00,0x0C,0x0C,0x00}; return g[row]; }
        case '%': { const std::uint8_t g[7]={0x11,0x12,0x04,0x08,0x10,0x11,0x01}; return g[row]; }
        case '-': { const std::uint8_t g[7]={0x00,0x00,0x00,0x1F,0x00,0x00,0x00}; return g[row]; }
        case 'U': { const std::uint8_t g[7]={0x11,0x11,0x11,0x11,0x11,0x11,0x0E}; return g[row]; }
        case 'A': { const std::uint8_t g[7]={0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}; return g[row]; }
        case 'V': { const std::uint8_t g[7]={0x11,0x11,0x11,0x11,0x0A,0x0A,0x04}; return g[row]; }
        case 'B': { const std::uint8_t g[7]={0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}; return g[row]; }
        case 'C': { const std::uint8_t g[7]={0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}; return g[row]; }
        case 'D': { const std::uint8_t g[7]={0x1E,0x11,0x11,0x11,0x11,0x11,0x1E}; return g[row]; }
        case 'E': { const std::uint8_t g[7]={0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}; return g[row]; }
        case 'F': { const std::uint8_t g[7]={0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}; return g[row]; }
        case 'G': { const std::uint8_t g[7]={0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}; return g[row]; }
        case 'H': { const std::uint8_t g[7]={0x11,0x11,0x11,0x1F,0x11,0x11,0x11}; return g[row]; }
        case 'I': { const std::uint8_t g[7]={0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}; return g[row]; }
        case 'J': { const std::uint8_t g[7]={0x07,0x02,0x02,0x02,0x12,0x12,0x0C}; return g[row]; }
        case 'K': { const std::uint8_t g[7]={0x11,0x12,0x14,0x18,0x14,0x12,0x11}; return g[row]; }
        case 'L': { const std::uint8_t g[7]={0x10,0x10,0x10,0x10,0x10,0x10,0x1F}; return g[row]; }
        case 'M': { const std::uint8_t g[7]={0x11,0x1B,0x15,0x15,0x11,0x11,0x11}; return g[row]; }
        case 'N': { const std::uint8_t g[7]={0x11,0x19,0x15,0x13,0x11,0x11,0x11}; return g[row]; }
        case 'O': { const std::uint8_t g[7]={0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}; return g[row]; }
        case 'P': { const std::uint8_t g[7]={0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}; return g[row]; }
        case 'Q': { const std::uint8_t g[7]={0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}; return g[row]; }
        case 'R': { const std::uint8_t g[7]={0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}; return g[row]; }
        case 'S': { const std::uint8_t g[7]={0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}; return g[row]; }
        case 'T': { const std::uint8_t g[7]={0x1F,0x04,0x04,0x04,0x04,0x04,0x04}; return g[row]; }
        case 'W': { const std::uint8_t g[7]={0x11,0x11,0x11,0x15,0x15,0x15,0x0A}; return g[row]; }
        case 'X': { const std::uint8_t g[7]={0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}; return g[row]; }
        case 'Y': { const std::uint8_t g[7]={0x11,0x11,0x0A,0x04,0x04,0x04,0x04}; return g[row]; }
        case 'Z': { const std::uint8_t g[7]={0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}; return g[row]; }
        default: return 0x00;
    }
}

/// 在 NV12 表面绘制一行文字。
/// @param s 表面
/// @param x0 起点像素 x（左）
/// @param y0 起点像素 y（文字顶行）
/// @param text UTF-8 文本（此处仅用 ASCII）
/// @param scale 放大倍数（每字符占 5*scale 宽 × 7*scale 高）
void DrawText(Nv12Surface& s, int x0, int y0, const std::string& text,
              int scale, Nv12Color color = kTextWhite) {
    if (scale <= 0) {
        scale = 1;
    }
    const std::uint32_t w = s.hor_stride;
    const std::uint32_t h = s.height;
    int cursor = x0;
    for (char ch : text) {
        for (int row = 0; row < 7; ++row) {
            const std::uint8_t bits = GlyphByte(ch, row);
            for (int col = 0; col < 5; ++col) {
                if (bits & (0x10u >> col)) {
                    for (int dy = 0; dy < scale; ++dy) {
                        for (int dx = 0; dx < scale; ++dx) {
                            const int px_i = cursor + col * scale + dx;
                            const int py_i = y0 + row * scale + dy;
                            if (px_i >= 0 && py_i >= 0 &&
                                static_cast<std::uint32_t>(px_i) < w &&
                                static_cast<std::uint32_t>(py_i) < h) {
                                PlotPixel(s, static_cast<std::uint32_t>(px_i),
                                          static_cast<std::uint32_t>(py_i),
                                          color);
                            }
                        }
                    }
                }
            }
        }
        cursor += 6 * scale;  // 字符间距 1 列
    }
}

/// 绘制带实心红底的白字标签：优先紧贴框顶边外侧，顶边空间不足时自动贴到框内左上角，
/// 并做画面左右/上下钳制，确保大框与贴边目标的标签始终清晰可见。
void DrawLabelBadge(Nv12Surface& s, std::uint32_t frame_w, float bx, float by,
                    int box_thick, const std::string& text, int scale) {
    if (text.empty()) {
        return;
    }
    if (scale <= 0) {
        scale = 1;
    }
    if (box_thick <= 0) {
        box_thick = 1;
    }
    const int text_w = static_cast<int>(text.size()) * 6 * scale - scale;
    const int text_h = 7 * scale;
    const int pad_x = 3 * scale;
    const int pad_y = 2 * scale;
    const int pill_w = text_w + 2 * pad_x;
    const int pill_h = text_h + 2 * pad_y;
    const int max_x = std::max(0, static_cast<int>(frame_w) - pill_w);
    const int max_y = std::max(0, static_cast<int>(s.height) - pill_h);
    const int x0 = std::max(0, static_cast<int>(bx));
    const int y0 = std::max(0, static_cast<int>(by));
    const int pill_x = std::clamp(x0, 0, max_x);
    int pill_y = y0 - pill_h;
    if (pill_y < 0) {
        // 顶边空间不足（大框或贴顶目标）→ 贴到框内左上角，不掉出底边
        pill_y = std::clamp(y0 + box_thick, 0, max_y);
    }
    FillRect(s, pill_x, pill_y, pill_w, pill_h, kBoxRed);
    DrawText(s, pill_x + pad_x, pill_y + pad_y, text, scale, kTextWhite);
}

/// 绘制 NV12 矩形框。
void DrawBox(Nv12Surface& s, float bx, float by, float bw, float bh, int thick,
             Nv12Color color = kBoxRed) {
    if (thick <= 0) {
        thick = 1;
    }
    const std::uint32_t w = s.hor_stride;
    const std::uint32_t h = s.height;
    const int x0 = std::max(0, static_cast<int>(bx));
    const int y0 = std::max(0, static_cast<int>(by));
    const int x1 = std::min(static_cast<int>(w) - 1, static_cast<int>(bx + bw));
    const int y1 = std::min(static_cast<int>(h) - 1, static_cast<int>(by + bh));
    if (x1 <= x0 || y1 <= y0) {
        return;
    }
    for (int t = 0; t < thick; ++t) {
        // 上下横边
        for (int x = x0; x <= x1; ++x) {
            int yy0 = y0 + t;
            int yy1 = y1 - t;
                if (yy0 >= 0 && yy0 < static_cast<int>(h)) PlotPixel(s, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(yy0), color);
                if (yy1 >= 0 && yy1 < static_cast<int>(h) && yy1 != yy0) PlotPixel(s, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(yy1), color);
        }
        // 左右竖边
        for (int y = y0; y <= y1; ++y) {
            int xx0 = x0 + t;
            int xx1 = x1 - t;
                if (xx0 >= 0 && xx0 < static_cast<int>(w)) PlotPixel(s, static_cast<std::uint32_t>(xx0), static_cast<std::uint32_t>(y), color);
                if (xx1 >= 0 && xx1 < static_cast<int>(w) && xx1 != xx0) PlotPixel(s, static_cast<std::uint32_t>(xx1), static_cast<std::uint32_t>(y), color);
        }
    }
}

/// 将 JSON 类别名称规范成点阵可显示的 ASCII，并限制长度避免标签越界过长。
std::string NormalizeClassLabel(const std::string& label) {
    constexpr std::size_t kMaxLabelLength = 16;
    std::string normalized;
    bool has_visible_character = false;
    normalized.reserve(std::min(label.size(), kMaxLabelLength));
    for (char ch : label) {
        if (normalized.size() >= kMaxLabelLength) {
            break;
        }
        if (ch >= 'a' && ch <= 'z') {
            ch = static_cast<char>(ch - 'a' + 'A');
        }
        const bool supported = (ch >= 'A' && ch <= 'Z') ||
                               (ch >= '0' && ch <= '9') || ch == ' ' ||
                               ch == '.' || ch == '-' || ch == '%';
        const char output = supported ? ch : ' ';
        normalized.push_back(output);
        has_visible_character = has_visible_character || output != ' ';
    }
    return has_visible_character ? normalized : "OBJ";
}

/// 类别 ID → JSON 配置名称；越界或空名称回退 OBJ。
std::string ClassToken(const std::vector<std::string>& class_names,
                       std::uint32_t class_id) {
    if (class_id >= class_names.size() || class_names[class_id].empty()) {
        return "OBJ";
    }
    return NormalizeClassLabel(class_names[class_id]);
}

}  // namespace

/// FrameCompositor 实现细节（PIMPL）：两路订阅、输出池与消费线程。
struct FrameCompositor::Impl {
    explicit Impl(CompositorConfig cfg) : config(std::move(cfg)) {
        if (config.pool_capacity == 0) {
            throw std::invalid_argument("叠加器输出池容量必须大于 0");
        }
    }

    CompositorConfig config;
    std::atomic<bool> stop_requested{false};
    std::thread thread;

    common::Topic<FrameHandle>::Subscription decoded_sub;
    common::Topic<common::DetectionResult>::Subscription detection_sub;
    common::Topic<common::VisualTargetStatus>::Subscription visual_status_sub;
    common::Topic<common::StereoTargetDistance>::Subscription bound_distance_sub;
    common::Topic<FrameHandle> annotated_output;

    // 主题指针：Stop 会 Reset 订阅，重启时据此重新订阅（幂等）
    common::Topic<FrameHandle>* decoded_topic = nullptr;
    common::Topic<common::DetectionResult>* detection_topic = nullptr;
    common::Topic<common::VisualTargetStatus>* visual_status_topic = nullptr;
    common::Topic<common::StereoTargetDistance>* bound_distance_topic = nullptr;

    // 检测结果跨线程暂存：检测订阅在消费线程读取，无需锁（单独线程）。
    // 但 SetDetectionInput 与等待循环同线程，这里存放"取帧时尚未处理的最新结果"。
    // 只保留最新检测帧的一组目标；同一 frame_sequence 的多目标一起保留。
    std::vector<common::DetectionResult> pending_detections;
    std::uint64_t latest_detection_frame_sequence = 0;
    bool has_detection_frame_sequence = false;
    // 追踪器平滑状态缓存（可选）：存在且主目标活跃时优先绘制平滑/外推框。
    common::VisualTargetStatus latest_visual_status;
    bool has_visual_status = false;
    // 绑定器输出的主目标距离（含无效占位）；仅同 track_id、同实测帧且有效时显示 D。
    common::StereoTargetDistance latest_bound_distance;
    bool has_bound_distance = false;

    std::shared_ptr<VideoFramePool> pool;  // 输出标注帧池（按输入分辨率懒建/重建）
    std::uint32_t pool_width = 0;   // 当前输出池对应的输入分辨率
    std::uint32_t pool_height = 0;  // 输入尺寸变化时必须重建输出池
    std::atomic<uint64_t> annotated_count{0};
    std::atomic<uint64_t> dropped_count{0};
    std::atomic<uint64_t> error_count{0};
    common::LatencyStatistics input_queue_latency;
    common::LatencyStatistics compose_latency;
    common::LatencyStatistics ingress_to_annotated_latency;

    void CreatePool(std::uint32_t width, std::uint32_t height) {
        VideoFrameInfo tmpl;
        tmpl.width = width;
        tmpl.height = height;
        tmpl.hor_stride = AlignUp(width, config.stride_alignment);
        tmpl.ver_stride = height;
        tmpl.format = PixelFormat::kYuv420SpNv12;
        // 先建新池再替换：创建失败时保留旧池；旧池由在途 FrameHandle 持有的
        // shared_ptr 保活，直到最后一个旧帧句柄释放才析构，不会悬垂。
        auto new_pool =
            std::make_shared<VideoFramePool>(config.pool_capacity, tmpl);
        pool = std::move(new_pool);
        pool_width = width;
        pool_height = height;
        SPDLOG_INFO("叠加器输出池创建: 容量={} 分辨率={}x{} 水平stride={} 槽位={}B",
                    config.pool_capacity, tmpl.width, tmpl.height, tmpl.hor_stride,
                    pool->SlotSize());
    }

    /// 拉取检测结果，只保留最新 frame_sequence 的整组目标。
    /// 旧实现持续 push_back 且从不清空，导致历史位置的框被每帧重复绘制。
    // 同一 frame_sequence 的多目标保留，较旧序号的迟到结果直接忽略。
    void DrainDetections() {
        for (;;) {
            auto msg = detection_sub.TryTake();
            if (!msg) {
                break;
            }
            const auto& detection = **msg;
            if (!has_detection_frame_sequence ||
                detection.frame_sequence > latest_detection_frame_sequence) {
                pending_detections.clear();
                latest_detection_frame_sequence = detection.frame_sequence;
                has_detection_frame_sequence = true;
            }
            if (detection.frame_sequence == latest_detection_frame_sequence) {
                pending_detections.push_back(detection);
            }
            // 晚到的旧帧检测直接丢弃，避免框倒退到历史位置。
        }
    }

    /// 连续无检测时按帧序号清除旧框，避免目标消失后最后一个框永久停留。
    // 该清理依赖解码帧序号而非墙上时钟，能适应输入帧率变化。
    void ExpireStaleDetections(std::uint64_t current_frame_sequence) {
        if (pending_detections.empty() || !has_detection_frame_sequence ||
            current_frame_sequence <= latest_detection_frame_sequence) {
            return;
        }
        if (current_frame_sequence - latest_detection_frame_sequence >
            config.max_detection_frame_lag) {
            pending_detections.clear();
            latest_detection_frame_sequence = 0;
            has_detection_frame_sequence = false;
        }
    }

    void DrainVisualStatus() {
        while (auto msg = visual_status_sub.TryTake()) {
            latest_visual_status = **msg;
            has_visual_status = true;
        }
    }

    void DrainBoundDistance() {
        while (auto msg = bound_distance_sub.TryTake()) {
            latest_bound_distance = **msg;
            has_bound_distance = true;
        }
    }

    /// 若追踪器平滑状态有效且未超帧滞后，合成一条平滑/轻度外推后的主目标框用于绘制；
    /// 否则返回 false 回退原始检测框。
    bool TryBuildTrackedOverlay(std::uint64_t current_frame_sequence,
                                common::DetectionResult& out_det) const {
        if (!has_visual_status) {
            return false;
        }
        const bool active =
            latest_visual_status.state == common::VisualTargetState::kLocked ||
            latest_visual_status.state == common::VisualTargetState::kAcquiring;
        if (!active || !(latest_visual_status.bbox_w > 0.f) ||
            !(latest_visual_status.bbox_h > 0.f)) {
            return false;
        }
        // 2026-12-28：低置信/极小框只保留任务观测，不在图传上画成“锁定框”。
        const float visual_conf = latest_visual_status.confidence;
        const float min_short_side = static_cast<float>(
            config.visual_overlay_min_bbox_short_side_px);
        if (!std::isfinite(visual_conf) ||
            visual_conf < config.visual_overlay_min_confidence) {
            return false;
        }
        if (min_short_side > 0.f &&
            std::min(latest_visual_status.bbox_w,
                     latest_visual_status.bbox_h) < min_short_side) {
            return false;
        }
        const std::uint64_t ref_sequence =
            latest_visual_status.observation_frame_sequence > 0
                ? latest_visual_status.observation_frame_sequence
                : latest_visual_status.frame_sequence;
        // 正向超帧滞后，或断流重连导致帧序号归零倒退超过容限，均视为过期回退。
        if (current_frame_sequence > ref_sequence &&
            current_frame_sequence - ref_sequence >
                config.max_detection_frame_lag) {
            return false;
        }
        if (ref_sequence > current_frame_sequence &&
            ref_sequence - current_frame_sequence >
                config.max_detection_frame_lag) {
            return false;
        }
        double lead_steps = 0.0;
        // Coast 期间 VisualTargetMonitor 已按卡尔曼预测推进中心，不得再次叠加外推；
        // 实测帧按推理步长换算解码帧差（速度单位为 px/YOLO 帧），避免抽帧时过冲。
        if (!latest_visual_status.is_predicted &&
            current_frame_sequence > ref_sequence) {
            const double stride = std::max<double>(
                1.0, static_cast<double>(
                         latest_visual_status.inference_frame_stride));
            lead_steps = std::min<double>(
                static_cast<double>(current_frame_sequence - ref_sequence) /
                    stride,
                3.0);
        }
        const float cx = latest_visual_status.center_pixel_x +
                         static_cast<float>(latest_visual_status.velocity_pixel_x *
                                            lead_steps);
        const float cy = latest_visual_status.center_pixel_y +
                         static_cast<float>(latest_visual_status.velocity_pixel_y *
                                            lead_steps);
        out_det = common::DetectionResult{};
        out_det.frame_sequence = current_frame_sequence;
        out_det.class_id = latest_visual_status.class_id;
        out_det.confidence = latest_visual_status.confidence;
        out_det.bbox_w = latest_visual_status.bbox_w;
        out_det.bbox_h = latest_visual_status.bbox_h;
        out_det.bbox_x = cx - latest_visual_status.bbox_w * 0.5f;
        out_det.bbox_y = cy - latest_visual_status.bbox_h * 0.5f;
        out_det.center_pixel_x = cx;
        out_det.center_pixel_y = cy;
        out_det.track_id = latest_visual_status.track_id >= 0
                               ? static_cast<std::uint32_t>(
                                     latest_visual_status.track_id)
                               : 0u;
        return true;
    }

    /// 消费线程主循环。
    // 取帧前后各拉取一次检测，尽量让等待期间到达的检测应用到当前帧。
    void Run() {
        while (!stop_requested.load()) {
            DrainDetections();
            DrainVisualStatus();
            DrainBoundDistance();
            auto message = decoded_sub.WaitTakeFor(std::chrono::milliseconds(100));
            if (!message) {
                continue;  // 超时或主题关闭；循环顶检查停止标志
            }
            const auto& in_handle = **message;
            if (!in_handle.Valid() ||
                in_handle.Info().format != PixelFormat::kYuv420SpNv12) {
                ++error_count;
                if (ShouldLogThrottled(error_count)) {
                    SPDLOG_ERROR("叠加器输入帧非法(格式/句柄)，累计 {}",
                                 error_count.load());
                }
                continue;
            }
            // 检测 Topic 不会唤醒 decoded_sub 的等待；取到帧后再拉一次，确保等待
            // 期间到达的新检测在本帧立即生效，而不是延迟到下一帧。
            DrainDetections();
            DrainVisualStatus();
            DrainBoundDistance();
            ExpireStaleDetections(in_handle.Info().sequence);
            if (config.collect_detailed_latency && in_handle.Info().timestamp_ms > 0) {
                input_queue_latency.Add(static_cast<double>(
                    MonotonicUs() / 1000 - in_handle.Info().timestamp_ms));
            }
            common::DetectionResult tracked_det;
            const bool has_primary =
                TryBuildTrackedOverlay(in_handle.Info().sequence, tracked_det);
            Compose(in_handle, pending_detections,
                    has_primary ? &tracked_det : nullptr);
        }
    }

    /// 拷贝输入帧 → 新池帧 → 叠加 → 发布。
    // 先复制 Y/UV 两个平面，再在副本上绘制框和文字，确保输出帧可独立归还。
    void Compose(const FrameHandle& in,
                 const std::vector<common::DetectionResult>& raw_dets,
                 const common::DetectionResult* primary) {
        const std::int64_t compose_start_us = MonotonicUs();
        const VideoFrameInfo& src = in.Info();
        const std::uint32_t w = src.width;
        const std::uint32_t h = src.height;
        // 拷贝前校验源帧元数据与实际缓冲容量：UV 半平面紧跟在 Y 平面
        // （偏移 hor_stride × height）之后，共需 hor_stride × (height + height/2) 字节。
        const std::size_t src_stride = src.hor_stride;
        const std::size_t src_required =
            src_stride *
            (static_cast<std::size_t>(h) + static_cast<std::size_t>(h / 2));
        if (w == 0 || h == 0 || src_stride < w || src.ver_stride < h ||
            src.format != PixelFormat::kYuv420SpNv12 ||
            in.Capacity() < src_required) {
            ++error_count;
            if (ShouldLogThrottled(error_count)) {
                SPDLOG_ERROR(
                    "叠加器输入帧缓冲非法(尺寸={}x{} stride={} ver_stride={} "
                    "容量={}B 需要>={}B)，累计 {}",
                    w, h, src.hor_stride, src.ver_stride, in.Capacity(),
                    src_required, error_count.load());
            }
            return;
        }
        // 输入分辨率变化时重建输出池，避免沿用旧池的 stride/高度越界或布局错乱。
        if (pool == nullptr || pool_width != w || pool_height != h) {
            try {
                CreatePool(w, h);
            } catch (const std::exception& e) {
                ++error_count;
                if (ShouldLogThrottled(error_count)) {
                    SPDLOG_ERROR("叠加器创建输出池失败: {}，累计 {}", e.what(),
                                 error_count.load());
                }
                return;
            }
        }

        auto out = pool->Acquire(src.pipeline_ingress_time_ms);
        if (!out.Valid()) {
            ++dropped_count;
            if (ShouldLogThrottled(dropped_count)) {
                SPDLOG_WARN("叠加器输出池满丢帧，累计 {}", dropped_count.load());
            }
            return;
        }

        // NV12 拷贝：Y 与 UV 平面按行（源 stride 可能 ≠ 输出 stride）
        const VideoFrameInfo& dst_info = out.Info();
        const unsigned out_stride = dst_info.hor_stride;
        {
            std::byte* dst = out.Data();
            const std::byte* s = in.Data();
            for (std::uint32_t row = 0; row < h; ++row) {
                std::memcpy(dst + static_cast<size_t>(row) * out_stride,
                            s + static_cast<size_t>(row) * src_stride, w);
            }
            // UV 平面
            const std::byte* src_uv = s + static_cast<size_t>(src_stride) * h;
            std::byte* dst_uv = dst + static_cast<size_t>(out_stride) * h;
            for (std::uint32_t row = 0; row < h / 2; ++row) {
                std::memcpy(dst_uv + static_cast<size_t>(row) * out_stride,
                            src_uv + static_cast<size_t>(row) * src_stride, w);
            }
        }

        // 已绑定 OC-SORT 追踪输入（visual_status_topic != nullptr）时，图传只叠加
        // OC-SORT 追踪结果，不绘制原始 YOLO 候选黄框；仅在未绑定追踪器的独立探针/
        // 纯检测模式下回退绘制原始检测框。
        Nv12Surface surface{out.Data(), out_stride, h};
        if (visual_status_topic == nullptr) {
            for (const auto& d : raw_dets) {
                DrawBox(surface, d.bbox_x, d.bbox_y, d.bbox_w, d.bbox_h,
                        config.box_line_thickness, kBoxRawYellow);
                if (config.draw_text) {
                    const int conf_pct =
                        static_cast<int>(d.confidence * 100 + 0.5f);
                    std::string text = ClassToken(config.class_names, d.class_id) +
                                       " RAW " + std::to_string(conf_pct) + "%";
                    DrawLabelBadge(surface, w, d.bbox_x, d.bbox_y,
                                   config.box_line_thickness, text,
                                   config.text_scale);
                }
            }
        }
        if (primary != nullptr) {
            const bool predicted =
                has_visual_status && latest_visual_status.is_predicted;
            const std::int64_t now_ms = MonotonicUs() / 1000;
            const std::int64_t bound_receive_ms =
                static_cast<std::int64_t>(
                    latest_bound_distance.header.receive_time_ms);
            const bool bound_fresh =
                latest_bound_distance.header.receive_time_ms > 0 &&
                now_ms >= bound_receive_ms &&
                static_cast<std::uint64_t>(now_ms - bound_receive_ms) <=
                    config.bound_distance_stale_ms;
            // 双目测距（settle 50ms + 匹配 ~25ms）天然比 YOLO/OC-SORT 晚 1~3 帧到达：
            // PrimaryTargetRangeBinder 已严格完成同帧同框绑定并标注 track_id；图传展示侧
            // 在同 track_id、valid=true、未超 bound_distance_stale_ms 且帧序滞后在允许范围内
            // 即视为有效距离并标绿显示，避免异步流水线下图传长期误显 D--。
            const bool bound_seq_aligned =
                latest_bound_distance.frame_sequence <=
                    latest_visual_status.frame_sequence &&
                (latest_visual_status.frame_sequence -
                 latest_bound_distance.frame_sequence) <=
                    config.max_detection_frame_lag;
            const bool bound_valid =
                has_bound_distance && latest_bound_distance.valid &&
                bound_fresh && bound_seq_aligned &&
                std::isfinite(latest_bound_distance.forward_distance_m) &&
                latest_bound_distance.forward_distance_m > 0.f &&
                has_visual_status && latest_visual_status.track_id >= 0 &&
                latest_bound_distance.track_id ==
                    static_cast<std::uint32_t>(latest_visual_status.track_id);
            const Nv12Color color =
                predicted ? kBoxTrackPredicted
                          : (bound_valid ? kBoxTrackGreen : kBoxRed);
            DrawBox(surface, primary->bbox_x, primary->bbox_y,
                    primary->bbox_w, primary->bbox_h,
                    config.box_line_thickness, color);
            if (config.draw_text) {
                char distance_buf[24];
                if (bound_valid) {
                    std::snprintf(distance_buf, sizeof(distance_buf), "%.2fM",
                                  static_cast<double>(
                                      latest_bound_distance.forward_distance_m));
                } else {
                    std::snprintf(distance_buf, sizeof(distance_buf), "D--");
                }
                const int track_id =
                    has_visual_status && latest_visual_status.track_id >= 0
                        ? latest_visual_status.track_id
                        : 0;
                const float clamped_conf =
                    std::isfinite(primary->confidence)
                        ? std::clamp(primary->confidence, 0.0f, 1.0f)
                        : 0.0f;
                const int conf_pct =
                    static_cast<int>(clamped_conf * 100.0f + 0.5f);
                const std::string text =
                    "T" + std::to_string(track_id) + " " +
                    std::to_string(conf_pct) + "% " +
                    (predicted ? "PRED " : "") + distance_buf;
                DrawLabelBadge(surface, w, primary->bbox_x, primary->bbox_y,
                               config.box_line_thickness, text,
                               config.text_scale);
            }
        }

        const std::int64_t completed_us = MonotonicUs();
        const std::int64_t completed_ms = completed_us / 1000;
        out.SetTiming(completed_ms, src.pipeline_ingress_time_ms);
        if (config.collect_detailed_latency) {
            compose_latency.Add(
                static_cast<double>(completed_us - compose_start_us) / 1000.0);
        }
        if (src.pipeline_ingress_time_ms > 0) {
            ingress_to_annotated_latency.Add(static_cast<double>(
                completed_ms - src.pipeline_ingress_time_ms));
        }
        (void)annotated_output.Emplace(std::move(out));
        ++annotated_count;
    }

    // 停止通过 Reset 订阅唤醒 WaitTakeFor，再等待唯一消费线程退出并清理缓存状态，
    // 防止重启或断流重连后旧框/旧视觉状态残留。
    void Stop() {
        if (!thread.joinable()) {
            return;
        }
        stop_requested = true;
        decoded_sub.Reset();  // 唤醒 WaitTakeFor
        thread.join();
        detection_sub.Reset();
        visual_status_sub.Reset();
        bound_distance_sub.Reset();
        pending_detections.clear();
        latest_detection_frame_sequence = 0;
        has_detection_frame_sequence = false;
        latest_visual_status = common::VisualTargetStatus{};
        has_visual_status = false;
        latest_bound_distance = common::StereoTargetDistance{};
        has_bound_distance = false;
    }
};

FrameCompositor::FrameCompositor(CompositorConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {
    SPDLOG_INFO("叠加器创建: 池容量={} 线宽={} 文字={}",
                impl_->config.pool_capacity, impl_->config.box_line_thickness,
                impl_->config.draw_text ? "开" : "关");
}

FrameCompositor::~FrameCompositor() {
    if (impl_ != nullptr) {
        impl_->Stop();
    }
    SPDLOG_INFO("叠加器销毁");
}

bool FrameCompositor::Start() {
    if (impl_->thread.joinable()) {
        return true;  // 幂等
    }
    impl_->stop_requested = false;
    // Stop 会 Reset 订阅，重启时重新订阅（幂等：已打开则不重复）
    if (!impl_->decoded_sub.IsOpen() && impl_->decoded_topic != nullptr) {
        impl_->decoded_sub = impl_->decoded_topic->Subscribe(4);
    }
    if (!impl_->detection_sub.IsOpen() && impl_->detection_topic != nullptr) {
        impl_->detection_sub = impl_->detection_topic->Subscribe(32);
    }
    if (!impl_->visual_status_sub.IsOpen() &&
        impl_->visual_status_topic != nullptr) {
        impl_->visual_status_sub = impl_->visual_status_topic->Subscribe(4);
    }
    if (!impl_->bound_distance_sub.IsOpen() &&
        impl_->bound_distance_topic != nullptr) {
        impl_->bound_distance_sub = impl_->bound_distance_topic->Subscribe(16);
    }
    impl_->thread = std::thread(&Impl::Run, impl_.get());
    SPDLOG_INFO("叠加器启动");
    return true;
}

void FrameCompositor::Stop() {
    impl_->Stop();
    SPDLOG_INFO("叠加器停止");
}

bool FrameCompositor::IsRunning() const {
    return impl_->thread.joinable();
}

void FrameCompositor::SetDecodedInput(common::Topic<FrameHandle>& decoded) {
    impl_->decoded_topic = &decoded;
    impl_->decoded_sub = decoded.Subscribe(4);  // 丢最旧，落后只丢重叠加帧
}

void FrameCompositor::SetDetectionInput(
    common::Topic<common::DetectionResult>& detection) {
    impl_->detection_topic = &detection;
    impl_->detection_sub = detection.Subscribe(32);  // 缓存检测结果供对齐
}

void FrameCompositor::SetVisualStatusInput(
    common::Topic<common::VisualTargetStatus>& status) {
    impl_->visual_status_topic = &status;
    impl_->visual_status_sub = status.Subscribe(4);  // 丢最旧，仅需最新平滑状态
}

void FrameCompositor::SetBoundDistanceInput(
    common::Topic<common::StereoTargetDistance>& distance) {
    impl_->bound_distance_topic = &distance;
    impl_->bound_distance_sub = distance.Subscribe(16);
}

common::Topic<FrameHandle>& FrameCompositor::AnnotatedOutput() {
    return impl_->annotated_output;
}

std::uint64_t FrameCompositor::AnnotatedCount() const {
    return impl_->annotated_count.load();
}

std::uint64_t FrameCompositor::DroppedFrameCount() const {
    return impl_->dropped_count.load();
}

std::uint64_t FrameCompositor::ErrorCount() const {
    return impl_->error_count.load();
}

common::LatencySummary FrameCompositor::InputQueueLatency() const {
    return impl_->input_queue_latency.Snapshot();
}

common::LatencySummary FrameCompositor::ComposeLatency() const {
    return impl_->compose_latency.Snapshot();
}

common::LatencySummary FrameCompositor::IngressToAnnotatedLatency() const {
    return impl_->ingress_to_annotated_latency.Snapshot();
}

}  // namespace drone::video
