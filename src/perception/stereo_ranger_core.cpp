#include "perception/stereo_ranger_core.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace drone::perception {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// ============================================================================
// stereo_ranger_core —— 双目测距 v2（稀疏 Census）纯算法实现。
//
// 语义与参考实现 tools/camera_test_ok/stereo_core.py 逐条对齐（设计文档 §4）：
//   基准图 = SBS 右半 = 物理左目（主工程左目 Topic）；d = u_ref - u_aux > 0。
//   Census 窗口预提取 + 批量 gather；粗(stride)→精(±halfwidth)→抛物线亚像素
//   →唯一性(峰位±2 外次优)→左右一致性(x_L = x_R + d)；bbox 近端簇分位聚合。
//
// 实现注记（与 Python 的已知差异，均不影响深度正确性）：
//   - 影像只在检测框联合区域的行带（±kBandMargin）上做 remap/census/提点，
//     带内结果与全幅逐像素一致（census 只依赖自身邻域）；边界按复制延拓裁剪。
//   - Shi-Tomasi 为等价自研（Sobel3×3 梯度 + blockSize5 矩形和 + 3×3 局部极大
//     + minDistance 贪心抑制 + 质量降序），与 OpenCV 非逐位一致；单测用注入
//     关键点隔离该差异。
//   - remap 为 double 精度双线性（OpenCV 为定点），差 ≤1 LSB；越界抽头取 0。
// ============================================================================

// 行带余量：覆盖 Census 半径(r≤3)、Shi-Tomasi 块(±2)与双线性采样余量。
constexpr int kBandMargin = 8;

// numpy 语义百分位（线性插值）；v 需已升序，空数组返回 NaN。
double PercentileSorted(const std::vector<double>& sorted_v, double q) {
    const std::size_t n = sorted_v.size();
    if (n == 0) {
        return kNaN;
    }
    if (n == 1) {
        return sorted_v[0];
    }
    const double pos = q / 100.0 * static_cast<double>(n - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = std::min(lo + 1, n - 1);
    const double frac = pos - static_cast<double>(lo);
    return sorted_v[lo] + (sorted_v[hi] - sorted_v[lo]) * frac;
}

double MedianSorted(const std::vector<double>& sorted_v) {
    return PercentileSorted(sorted_v, 50.0);
}

// ---- 时序野值门控（2026-12-30）----
// 生产双目约 30Hz：换轨后/中值窗未满的前两帧没有中值保护，单帧或连续两帧误匹配
// （如 6m/0.5m 尖峰）若直接透传，会经绑定链进入控制。门控策略：
//   1) 同轨新测量相对当前中值窗参考值跳变超过 max(0.08m, 30%) 时，不立即写入
//      中值窗/EMA，先挂入待确认队列；确认期内输出保持上一稳定估计（或新轨尚未
//      确认时按 kTemporalUnconfirmed 发布无效占位），单/双帧尖峰无法穿透。
//   2) 待确认样本需连续 3 帧（30Hz 约 100ms）相互邻接一致或同向演进才确认；
//      单/双帧尖峰（≤67ms）不满足，持续真实机动（含连续快速位移）在第 3 帧被
//      接受并重置/更新中值窗。阈值 30% 远高于 30Hz 下 10m/s 接近在 2m 处的
//      约 17%/帧，又低于 2m→6m/0.5m 这类 75%~200% 的野值跳变。
//   3) 换 track_id 时旧轨中值窗/EMA/时间与中心状态直接删除，新轨从零确认，
//      不复用旧轨深度；主目标单框链路的带 track_id 新轨（含首次捕获与换轨）
//      一律连续 3 帧同轨一致后才输出有效距离，避免前两帧单/双帧野值初始化轨迹。
//      track_id==0 或多框 Top-K 的旧兼容模式保持“首帧立即有效”，不改旧语义。
constexpr double kTemporalJumpRelLimit = 0.30;
constexpr double kTemporalJumpAbsFloorM = 0.08;
constexpr double kTemporalPendingAdjacentRelLimit = 0.40;
constexpr double kTemporalPendingAdjacentAbsFloorM = 0.10;
constexpr std::size_t kTemporalConfirmFrames = 3;

double WindowMedian(const std::deque<double>& window) {
    if (window.empty()) {
        return kNaN;
    }
    std::vector<double> sorted(window.begin(), window.end());
    std::sort(sorted.begin(), sorted.end());
    return MedianSorted(sorted);
}

// 当前同轨已接受测量的参考深度：窗未满 3 帧取最近一帧已接受值，否则取中值。
double WindowReference(const std::deque<double>& window) {
    if (window.empty()) {
        return kNaN;
    }
    if (window.size() < 3U) {
        return window.back();
    }
    return WindowMedian(window);
}

inline int ClampInt(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// 四舍五入到最近整数（半值取偶，同 numpy.rint）后转 int。
inline int RintToInt(double v) {
    return static_cast<int>(std::nearbyint(v));
}

// remap 双线性采样；越界抽头取 0（对齐 OpenCV BORDER_CONSTANT 语义）。
inline double SampleBilinearZero(const std::uint8_t* src, int width, int height,
                                 int stride, double sx, double sy) {
    if (sx < -1.0 || sx > static_cast<double>(width) || sy < -1.0 ||
        sy > static_cast<double>(height)) {
        return 0.0;
    }
    const int x0 = static_cast<int>(std::floor(sx));
    const int y0 = static_cast<int>(std::floor(sy));
    const double fx = sx - static_cast<double>(x0);
    const double fy = sy - static_cast<double>(y0);
    double value = 0.0;
    for (int dy = 0; dy < 2; ++dy) {
        const int y = y0 + dy;
        if (y < 0 || y >= height) {
            continue;
        }
        const double wy = dy == 0 ? 1.0 - fy : fy;
        if (wy == 0.0) {
            continue;
        }
        const std::uint8_t* row = src + static_cast<std::size_t>(y) * stride;
        for (int dx = 0; dx < 2; ++dx) {
            const int x = x0 + dx;
            if (x < 0 || x >= width) {
                continue;
            }
            const double wx = dx == 0 ? 1.0 - fx : fx;
            value += wx * wy * static_cast<double>(row[x]);
        }
    }
    return value;
}

// remap 双线性快路径：四抽头全部在图内时无分支、无逐抽头越界判断
// （行带 remap 的绝大多数像素走此路径）；否则退回通用零边界实现。
// 两者数学等价，浮点末位可能有差（≤1 LSB，落回 uint8 前），与既有
// "remap 与 OpenCV 定点实现差 ≤1 LSB" 的口径一致。
inline double SampleBilinearFast(const std::uint8_t* src, int width, int height,
                                 int stride, double sx, double sy) {
    if (sx >= 0.0 && sx < static_cast<double>(width - 1) && sy >= 0.0 &&
        sy < static_cast<double>(height - 1)) {
        const int x0 = static_cast<int>(sx);
        const int y0 = static_cast<int>(sy);
        const double fx = sx - static_cast<double>(x0);
        const double fy = sy - static_cast<double>(y0);
        const std::uint8_t* row0 =
            src + static_cast<std::size_t>(y0) * stride + x0;
        const std::uint8_t* row1 = row0 + stride;
        const double top = static_cast<double>(row0[0]) * (1.0 - fx) +
                           static_cast<double>(row0[1]) * fx;
        const double bottom = static_cast<double>(row1[0]) * (1.0 - fx) +
                              static_cast<double>(row1[1]) * fx;
        return top * (1.0 - fy) + bottom * fy;
    }
    return SampleBilinearZero(src, width, height, stride, sx, sy);
}

// 构建 rect→source 映射表（等价 cv2.initUndistortRectifyMap 的正向畸变模型）。
void BuildRectToSourceMap(const double k[9], const double d[5], const double r[9],
                          const double p[12], int width, int height,
                          std::vector<float>* map_x, std::vector<float>* map_y) {
    const double fx_p = p[0];
    const double fy_p = p[5];
    const double cx_p = p[2];
    const double cy_p = p[6];
    const double fx_k = k[0];
    const double fy_k = k[4];
    const double cx_k = k[2];
    const double cy_k = k[5];
    const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4];
    map_x->resize(static_cast<std::size_t>(width) * height);
    map_y->resize(static_cast<std::size_t>(width) * height);
    for (int v = 0; v < height; ++v) {
        for (int u = 0; u < width; ++u) {
            const double x = (u - cx_p) / fx_p;
            const double y = (v - cy_p) / fy_p;
            // [X,Y,Z]ᵀ = Rᵀ·[x,y,1]ᵀ（R 行主序：Rᵀ 的行 = R 的列）
            const double rx = r[0] * x + r[3] * y + r[6];
            const double ry = r[1] * x + r[4] * y + r[7];
            const double rz = r[2] * x + r[5] * y + r[8];
            const double xr = rx / rz;
            const double yr = ry / rz;
            const double rr = xr * xr + yr * yr;
            const double radial = 1.0 + ((k3 * rr + k2) * rr + k1) * rr;
            const double xd =
                xr * radial + 2.0 * p1 * xr * yr + p2 * (rr + 2.0 * xr * xr);
            const double yd =
                yr * radial + p1 * (rr + 2.0 * yr * yr) + 2.0 * p2 * xr * yr;
            const std::size_t idx = static_cast<std::size_t>(v) * width + u;
            (*map_x)[idx] = static_cast<float>(fx_k * xd + cx_k);
            (*map_y)[idx] = static_cast<float>(fy_k * yd + cy_k);
        }
    }
}

// 源图 → 校正图（解析式）：K⁻¹ 归一化 → 畸变逆解（定点迭代 10 次，同
// OpenCV undistortPoints 定点法思路）→ R 旋转 → P 投影。用于检测框映射。
void SourceToRectPoint(const double k[9], const double d[5], const double r[9],
                       const double p[12], double u_src, double v_src,
                       double* u_rect, double* v_rect) {
    const double fx_k = k[0];
    const double fy_k = k[4];
    const double cx_k = k[2];
    const double cy_k = k[5];
    const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4];
    const double xd = (u_src - cx_k) / fx_k;
    const double yd = (v_src - cy_k) / fy_k;
    double x = xd;
    double y = yd;
    for (int i = 0; i < 10; ++i) {
        const double rr = x * x + y * y;
        const double radial = 1.0 + ((k3 * rr + k2) * rr + k1) * rr;
        if (std::abs(radial) < 1e-12) {
            break;
        }
        const double delta_x = 2.0 * p1 * x * y + p2 * (rr + 2.0 * x * x);
        const double delta_y = p1 * (rr + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (xd - delta_x) / radial;
        y = (yd - delta_y) / radial;
    }
    // [X,Y,Z]ᵀ = R·[x,y,1]ᵀ
    const double rx = r[0] * x + r[1] * y + r[2];
    const double ry = r[3] * x + r[4] * y + r[5];
    const double rz = r[6] * x + r[7] * y + r[8];
    const double inv_z = 1.0 / rz;
    *u_rect = p[0] * rx * inv_z + p[2];
    *v_rect = p[5] * ry * inv_z + p[6];
}

/// Shi-Tomasi 内部临时缓冲（组件复用；避免每帧重复分配 MB 级数组）。
struct CornerScratch {
    std::vector<double> eigen;
    std::vector<double> integral_x;
    std::vector<double> integral_y;
    std::vector<double> integral_xy;
    std::vector<std::uint8_t> suppressed;
};

/// Shi-Tomasi 角点（等价 goodFeaturesToTrack 语义：Sobel3×3 → blockSize5 矩阵和
/// → 最小特征值 → 3×3 局部极大 → 质量降序 → minDistance 贪心抑制 → 掩膜过滤）。
/// 返回行带局部坐标（按质量降序）。
/// 性能要点（2026-10-10 / 2026-11-30）：临时缓冲复用；Sobel 与三路 double 积分图
/// 单次融合遍历、仅覆盖掩膜包围盒 ±half 子窗口（省去 5 张全带中间数组并消除
/// ROI 外计算），最小特征值与阈值/候选集合与全带计算逐位等价。
std::vector<std::pair<float, float>> DetectCornersShiTomasi(
    const std::uint8_t* img, const std::uint8_t* mask, int width, int height,
    int stride, int block_size, double quality, int min_distance,
    int max_corners, int region_x0, int region_x1, int region_y0, int region_y1,
    CornerScratch* scratch) {
    std::vector<std::pair<float, float>> result;
    if (width < block_size + 2 || height < block_size + 2 || max_corners <= 0) {
        return result;
    }
    const int half = block_size / 2;
    const int rx0 = ClampInt(region_x0, half, width);
    const int rx1 = ClampInt(region_x1, rx0, width);
    const int ry0 = ClampInt(region_y0, half, height);
    const int ry1 = ClampInt(region_y1, ry0, height);
    if (rx0 >= rx1 || ry0 >= ry1) {
        return result;
    }

    // 积分图子窗口：覆盖 [rx0-half, rx1+half) × [ry0-half, ry1+half)，
    // 与全带积分图在 [rx0, rx1) × [ry0, ry1) 内任意 blockSize 窗口和逐位等价。
    const int sub_x0 = ClampInt(rx0 - half, 0, width);
    const int sub_x1 = ClampInt(rx1 + half, sub_x0, width);
    const int sub_y0 = ClampInt(ry0 - half, 0, height);
    const int sub_y1 = ClampInt(ry1 + half, sub_y0, height);
    const int sub_w = sub_x1 - sub_x0;
    const int sub_h = sub_y1 - sub_y0;
    if (sub_w <= 0 || sub_h <= 0) {
        return result;
    }

    const std::size_t iw = static_cast<std::size_t>(sub_w + 1);
    const std::size_t icount = iw * static_cast<std::size_t>(sub_h + 1);
    scratch->integral_x.assign(icount, 0.0);
    scratch->integral_y.assign(icount, 0.0);
    scratch->integral_xy.assign(icount, 0.0);
    double* int_x = scratch->integral_x.data();
    double* int_y = scratch->integral_y.data();
    double* int_xy = scratch->integral_xy.data();

    for (int ly = 0; ly < sub_h; ++ly) {
        const int y = sub_y0 + ly;
        const bool y_interior = (y >= 1 && y + 1 < height);
        const std::uint8_t* up =
            y_interior ? img + static_cast<std::size_t>(y - 1) * stride : nullptr;
        const std::uint8_t* mid =
            y_interior ? img + static_cast<std::size_t>(y) * stride : nullptr;
        const std::uint8_t* down =
            y_interior ? img + static_cast<std::size_t>(y + 1) * stride : nullptr;
        const std::size_t prev_row = static_cast<std::size_t>(ly) * iw;
        const std::size_t cur_row = prev_row + iw;
        double row_sx = 0.0;
        double row_sy = 0.0;
        double row_sxy = 0.0;
        for (int lx = 0; lx < sub_w; ++lx) {
            const int x = sub_x0 + lx;
            if (y_interior && x >= 1 && x + 1 < width) {
                const double tl = up[x - 1], tc = up[x], tr = up[x + 1];
                const double ml = mid[x - 1], mr = mid[x + 1];
                const double bl = down[x - 1], bc = down[x], br = down[x + 1];
                const double gx = (tr + 2.0 * mr + br) - (tl + 2.0 * ml + bl);
                const double gy = (bl + 2.0 * bc + br) - (tl + 2.0 * tc + tr);
                row_sx += gx * gx;
                row_sy += gy * gy;
                row_sxy += gx * gy;
            }
            const std::size_t col = static_cast<std::size_t>(lx + 1);
            int_x[cur_row + col] = int_x[prev_row + col] + row_sx;
            int_y[cur_row + col] = int_y[prev_row + col] + row_sy;
            int_xy[cur_row + col] = int_xy[prev_row + col] + row_sxy;
        }
    }

    auto box_sum = [iw, sub_w, sub_h, sub_x0, sub_y0](
                       const double* integral, int cx, int cy, int h) {
        const int x0 = ClampInt(cx - h - sub_x0, 0, sub_w);
        const int x1 = ClampInt(cx + h + 1 - sub_x0, 0, sub_w);
        const int y0 = ClampInt(cy - h - sub_y0, 0, sub_h);
        const int y1 = ClampInt(cy + h + 1 - sub_y0, 0, sub_h);
        return integral[static_cast<std::size_t>(y1) * iw + x1] -
               integral[static_cast<std::size_t>(y0) * iw + x1] -
               integral[static_cast<std::size_t>(y1) * iw + x0] +
               integral[static_cast<std::size_t>(y0) * iw + x0];
    };

    const std::size_t sub_count = static_cast<std::size_t>(sub_w) * sub_h;
    scratch->eigen.assign(sub_count, 0.0);
    double* eigen = scratch->eigen.data();
    double max_eigen = 0.0;
    for (int y = ry0; y < ry1; ++y) {
        const std::size_t eig_row = static_cast<std::size_t>(y - sub_y0) * sub_w;
        const std::size_t mask_row = static_cast<std::size_t>(y) * width;
        for (int x = rx0; x < rx1; ++x) {
            const double a = box_sum(int_x, x, y, half);
            const double c = box_sum(int_y, x, y, half);
            const double b = box_sum(int_xy, x, y, half);
            const double mid = 0.5 * (a + c);
            const double root =
                std::sqrt(std::max(0.25 * (a - c) * (a - c) + b * b, 0.0));
            const double val = mid - root;
            eigen[eig_row + static_cast<std::size_t>(x - sub_x0)] = val;
            // 阈值基准只统计掩膜内像素（对齐 OpenCV minMaxLoc(..., mask)）
            if ((mask == nullptr || mask[mask_row + x] != 0) && val > max_eigen) {
                max_eigen = val;
            }
        }
    }
    if (max_eigen <= 0.0) {
        return result;
    }
    const double threshold = quality * max_eigen;

    // 3×3 局部极大（含相等，等价 dilate+CMP_GE）+ 阈值 + 掩膜，行主序收集
    struct Candidate {
        double value;
        int x;
        int y;
    };
    std::vector<Candidate> candidates;
    const int cx0 = std::max(rx0, half + 1);
    const int cx1 = std::min(rx1, width - half - 1);
    const int cy0 = std::max(ry0, half + 1);
    const int cy1 = std::min(ry1, height - half - 1);
    for (int y = cy0; y < cy1; ++y) {
        const std::size_t mask_row = static_cast<std::size_t>(y) * width;
        const int sy_loc = y - sub_y0;
        for (int x = cx0; x < cx1; ++x) {
            if (mask != nullptr && mask[mask_row + x] == 0) {
                continue;
            }
            const int sx_loc = x - sub_x0;
            const double value =
                eigen[static_cast<std::size_t>(sy_loc) * sub_w + sx_loc];
            if (value < threshold) {
                continue;
            }
            bool is_max = true;
            for (int dy = -1; dy <= 1 && is_max; ++dy) {
                const double* nrow =
                    eigen + static_cast<std::size_t>(sy_loc + dy) * sub_w;
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    if (nrow[sx_loc + dx] > value) {
                        is_max = false;
                        break;
                    }
                }
            }
            if (is_max) {
                candidates.push_back({value, x, y});
            }
        }
    }
    // 质量降序（稳定排序：同值保持行主序，贴近 OpenCV 排序语义）
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Candidate& a, const Candidate& b) {
                         return a.value > b.value;
                     });

    // minDistance 贪心抑制（矩形半径，复用 sub_w×sub_h 局部抑制图）
    const int md = std::max(min_distance, 1);
    scratch->suppressed.assign(sub_count, 0);
    std::uint8_t* suppressed = scratch->suppressed.data();
    for (const Candidate& c : candidates) {
        const int sx_loc = c.x - sub_x0;
        const int sy_loc = c.y - sub_y0;
        if (suppressed[static_cast<std::size_t>(sy_loc) * sub_w + sx_loc] != 0) {
            continue;
        }
        result.emplace_back(static_cast<float>(c.x), static_cast<float>(c.y));
        if (static_cast<int>(result.size()) >= max_corners) {
            break;
        }
        const int y0 = std::max(0, sy_loc - md);
        const int y1 = std::min(sub_h - 1, sy_loc + md);
        const int x0 = std::max(0, sx_loc - md);
        const int x1 = std::min(sub_w - 1, sx_loc + md);
        for (int y = y0; y <= y1; ++y) {
            std::uint8_t* row =
                suppressed + static_cast<std::size_t>(y) * sub_w;
            for (int x = x0; x <= x1; ++x) {
                row[x] = 1;
            }
        }
    }
    return result;
}

/// 网格轮转取点（对齐参考实现 detect_keypoints 的"网格分散"语义：
/// 按整幅校正图尺寸划分 grid_cells×grid_cells 网格，坐标用全局像素）。
std::vector<std::pair<float, float>> SpreadByGrid(
    const std::vector<std::pair<float, float>>& pts, int max_points,
    int grid_cells, int view_w, int view_h) {
    std::vector<std::pair<float, float>> out;
    const std::size_t limit =
        std::min<std::size_t>(pts.size(), static_cast<std::size_t>(max_points));
    if (grid_cells <= 1 || pts.size() <= limit) {
        out.assign(pts.begin(), pts.begin() + static_cast<std::ptrdiff_t>(limit));
        return out;
    }
    const double cw = static_cast<double>(view_w) / grid_cells;
    const double ch = static_cast<double>(view_h) / grid_cells;
    std::vector<std::vector<std::pair<float, float>>> buckets(
        static_cast<std::size_t>(grid_cells) * grid_cells);
    for (const auto& p : pts) {
        const int ci = ClampInt(static_cast<int>(p.second / ch), 0, grid_cells - 1);
        const int cj = ClampInt(static_cast<int>(p.first / cw), 0, grid_cells - 1);
        buckets[static_cast<std::size_t>(ci) * grid_cells + cj].push_back(p);
    }
    std::size_t idx = 0;
    bool any_left = true;
    while (out.size() < limit && any_left) {
        any_left = false;
        for (auto& bucket : buckets) {
            if (idx < bucket.size()) {
                out.push_back(bucket[idx]);
                any_left = true;
                if (out.size() >= limit) {
                    break;
                }
            }
        }
        ++idx;
    }
    return out;
}

/// 通用 Census 单像素（全列裁剪路径；win=7 的边界列与 win≠7 使用）。
/// bit 序：按 (dy, dx) 行主序跳过中心，与常量展开路径严格一致。
inline std::uint64_t CensusPixelClamped(const std::uint8_t* const* row_ptr,
                                        int win, int r, int x, int width) {
    const int center = row_ptr[r][x];
    std::uint64_t code = 0;
    int bit = 0;
    for (int i = 0; i < win; ++i) {
        const std::uint8_t* row = row_ptr[i];
        for (int j = 0; j < win; ++j) {
            if (i == r && j == r) {
                continue;
            }
            const int nx = ClampInt(x + j - r, 0, width - 1);
            code |= static_cast<std::uint64_t>(row[nx] >= center) << bit;
            ++bit;
        }
    }
    return code;
}

// win=7 内部列的 48 邻位常量展开（bit 序号为 (dy,dx) 行主序跳过中心的编号，
// 位移与列偏移均为编译期常量；与 CensusPixelClamped 位序一致）。
#define DRONE_CENSUS_BIT(row_idx, off, bit_index)                            \
    code |= static_cast<std::uint64_t>(row_ptr[row_idx][x + (off)] >= center) \
            << (bit_index)

inline std::uint64_t CensusPixelFast7(const std::uint8_t* const* row_ptr, int x) {
    const int center = row_ptr[3][x];
    std::uint64_t code = 0;
    DRONE_CENSUS_BIT(0, -3, 0);  DRONE_CENSUS_BIT(0, -2, 1);
    DRONE_CENSUS_BIT(0, -1, 2);  DRONE_CENSUS_BIT(0, 0, 3);
    DRONE_CENSUS_BIT(0, 1, 4);   DRONE_CENSUS_BIT(0, 2, 5);
    DRONE_CENSUS_BIT(0, 3, 6);
    DRONE_CENSUS_BIT(1, -3, 7);  DRONE_CENSUS_BIT(1, -2, 8);
    DRONE_CENSUS_BIT(1, -1, 9);  DRONE_CENSUS_BIT(1, 0, 10);
    DRONE_CENSUS_BIT(1, 1, 11);  DRONE_CENSUS_BIT(1, 2, 12);
    DRONE_CENSUS_BIT(1, 3, 13);
    DRONE_CENSUS_BIT(2, -3, 14); DRONE_CENSUS_BIT(2, -2, 15);
    DRONE_CENSUS_BIT(2, -1, 16); DRONE_CENSUS_BIT(2, 0, 17);
    DRONE_CENSUS_BIT(2, 1, 18);  DRONE_CENSUS_BIT(2, 2, 19);
    DRONE_CENSUS_BIT(2, 3, 20);
    DRONE_CENSUS_BIT(3, -3, 21); DRONE_CENSUS_BIT(3, -2, 22);
    DRONE_CENSUS_BIT(3, -1, 23);
    DRONE_CENSUS_BIT(3, 1, 24);  DRONE_CENSUS_BIT(3, 2, 25);
    DRONE_CENSUS_BIT(3, 3, 26);
    DRONE_CENSUS_BIT(4, -3, 27); DRONE_CENSUS_BIT(4, -2, 28);
    DRONE_CENSUS_BIT(4, -1, 29); DRONE_CENSUS_BIT(4, 0, 30);
    DRONE_CENSUS_BIT(4, 1, 31);  DRONE_CENSUS_BIT(4, 2, 32);
    DRONE_CENSUS_BIT(4, 3, 33);
    DRONE_CENSUS_BIT(5, -3, 34); DRONE_CENSUS_BIT(5, -2, 35);
    DRONE_CENSUS_BIT(5, -1, 36); DRONE_CENSUS_BIT(5, 0, 37);
    DRONE_CENSUS_BIT(5, 1, 38);  DRONE_CENSUS_BIT(5, 2, 39);
    DRONE_CENSUS_BIT(5, 3, 40);
    DRONE_CENSUS_BIT(6, -3, 41); DRONE_CENSUS_BIT(6, -2, 42);
    DRONE_CENSUS_BIT(6, -1, 43); DRONE_CENSUS_BIT(6, 0, 44);
    DRONE_CENSUS_BIT(6, 1, 45);  DRONE_CENSUS_BIT(6, 2, 46);
    DRONE_CENSUS_BIT(6, 3, 47);
    return code;
}

/// 单像素按需 Census（用于参考图稀疏关键点缓存，与整行变换逐位等价）。
inline std::uint64_t CensusPixelAt(const std::uint8_t* img, int width,
                                   int img_height, int stride, int win, int r,
                                   int x, int y) {
    const std::uint8_t* row_ptr[7];
    for (int i = 0; i < win; ++i) {
        row_ptr[i] = img + static_cast<std::size_t>(
                               ClampInt(y + i - r, 0, img_height - 1)) * stride;
    }
    if (win == 7 && x >= 3 && x + 3 < width) {
        return CensusPixelFast7(row_ptr, x);
    }
    return CensusPixelClamped(row_ptr, win, r, x, width);
}

/// 行区间并行执行（最多 1 个工作线程 + 当前线程）：仅当总像素达到门限时启用，
/// 小图保持串行避免线程创建开销；线程创建失败时自动退回全串行。
template <typename Fn>
void RunRowRangeParallel(int rows, std::size_t pixels, Fn&& fn) {
    constexpr std::size_t kMinParallelPixels = 12000;
    if (rows < 2 || pixels < kMinParallelPixels) {
        fn(0, rows);
        return;
    }
    const int mid = rows / 2;
    std::thread worker;
    bool parallel = true;
    try {
        worker = std::thread([&fn, mid, rows] { fn(mid, rows); });
    } catch (...) {
        parallel = false;  // 资源不足时退回串行，保证实时线程不中断
    }
    if (!parallel) {
        fn(0, rows);
        return;
    }
    fn(0, mid);
    worker.join();
}

/// 按行区间计算 Census 到复用缓冲（仅计算 row_x0[y]..row_x1[y] 覆盖的列，
/// 未触及行与列直接跳过；与全带计算在所有被访问像素上逐位等价）。
void CensusTransformRowSpans(const std::uint8_t* img, int width, int img_height,
                             int stride, int win, const int* row_x0,
                             const int* row_x1,
                             std::vector<std::uint64_t>* out) {
    const int r = win / 2;
    out->resize(static_cast<std::size_t>(img_height) * width);
    const int inner_lo = ClampInt(r, 0, width);
    const int inner_hi = ClampInt(width - r, inner_lo, width);
    auto process_rows = [&](int y_begin, int y_end) {
    for (int y = y_begin; y < y_end; ++y) {
        const int span_x0 = ClampInt(row_x0[y], 0, width);
        const int span_x1 = ClampInt(row_x1[y], span_x0, width);
        if (span_x0 >= span_x1) {
            continue;
        }
        const std::uint8_t* row_ptr[7];
        for (int i = 0; i < win; ++i) {
            row_ptr[i] = img + static_cast<std::size_t>(
                                   ClampInt(y + i - r, 0, img_height - 1)) * stride;
        }
        std::uint64_t* dst = out->data() + static_cast<std::size_t>(y) * width;
        if (win == 7) {
            const int fast_lo = std::max(span_x0, inner_lo);
            const int fast_hi = std::min(span_x1, inner_hi);
            for (int x = span_x0; x < fast_lo; ++x) {
                dst[x] = CensusPixelClamped(row_ptr, 7, 3, x, width);
            }
            for (int x = fast_lo; x < fast_hi; ++x) {
                dst[x] = CensusPixelFast7(row_ptr, x);
            }
            for (int x = std::max(fast_hi, span_x0); x < span_x1; ++x) {
                dst[x] = CensusPixelClamped(row_ptr, 7, 3, x, width);
            }
        } else {
            for (int x = span_x0; x < span_x1; ++x) {
                dst[x] = CensusPixelClamped(row_ptr, win, r, x, width);
            }
        }
    }
    };
    RunRowRangeParallel(
        img_height,
        static_cast<std::size_t>(img_height) * static_cast<std::size_t>(width),
        process_rows);
}

/// Census 变换（win×win 邻域，>= 判据，跳过中心；边界复制延拓；供单测对拍）。
std::vector<std::uint64_t> CensusTransform(const std::uint8_t* img, int width,
                                           int img_height, int stride, int win,
                                           int row0, int row1) {
    const int rows = row1 - row0;
    std::vector<std::uint64_t> full;
    std::vector<int> rx0(static_cast<std::size_t>(img_height), width);
    std::vector<int> rx1(static_cast<std::size_t>(img_height), 0);
    for (int y = row0; y < row1; ++y) {
        rx0[static_cast<std::size_t>(y)] = 0;
        rx1[static_cast<std::size_t>(y)] = width;
    }
    CensusTransformRowSpans(img, width, img_height, stride, win, rx0.data(),
                            rx1.data(), &full);
    if (row0 == 0 && rows == img_height) {
        return full;
    }
    std::vector<std::uint64_t> out(static_cast<std::size_t>(rows) * width, 0);
    const std::size_t offset = static_cast<std::size_t>(row0) * width;
    std::copy(full.begin() + static_cast<std::ptrdiff_t>(offset),
              full.begin() +
                  static_cast<std::ptrdiff_t>(offset + out.size()),
              out.begin());
    return out;
}

#undef DRONE_CENSUS_BIT

inline int Popcount64(std::uint64_t v) {
    return __builtin_popcountll(v);
}

}  // namespace

// ============================================================================
// 配置校验
// ============================================================================
void StereoRangerConfig::Validate() const {
    auto require = [](bool ok, const char* field, const char* reason) {
        if (!ok) {
            throw std::invalid_argument(std::string("stereo_ranger.") + field +
                                        " 非法: " + reason);
        }
    };
    require(disp_min_px > 0.0, "disp_min_px", "必须为正");
    require(disp_max_px > disp_min_px, "disp_max_px", "必须大于 disp_min_px");
    require(coarse_stride >= 1, "coarse_stride", "必须 ≥1");
    require(fine_halfwidth >= 1, "fine_halfwidth", "必须 ≥1");
    require(uniqueness_ratio >= 1.0, "uniqueness_ratio", "必须 ≥1");
    require(lr_tol_px >= 0.0, "lr_tol_px", "不得为负");
    require(std::isfinite(fallback_uniqueness_ratio) &&
                fallback_uniqueness_ratio >= 1.0 &&
                fallback_uniqueness_ratio <= uniqueness_ratio,
            "fallback_uniqueness_ratio",
            "必须为 [1, uniqueness_ratio] 内的有限数");
    require(std::isfinite(fallback_lr_tol_px) && fallback_lr_tol_px >= 0.0,
            "fallback_lr_tol_px", "必须为非负有限数");
    require(std::isfinite(fallback_max_iqr_px) && fallback_max_iqr_px > 0.0,
            "fallback_max_iqr_px", "必须为有限正数");
    require(census_win == 3 || census_win == 5 || census_win == 7, "census_win",
            "仅支持 3/5/7");
    require(max_points_per_target >= 1, "max_points_per_target", "必须 ≥1");
    require(grid_cells >= 1, "grid_cells", "必须 ≥1");
    require(warmup_frames >= 0, "warmup_frames", "不得为负");
    require(black_frame_mean_threshold >= 0.0, "black_frame_mean_threshold",
            "不得为负");
    require(bbox_erode_px >= 0, "bbox_erode_px", "不得为负");
    require(max_roi_width >= 0, "max_roi_width", "不得为负");
    require(max_roi_height >= 0, "max_roi_height", "不得为负");
    require(min_roi_size >= 0, "min_roi_size", "不得为负");
    if (max_roi_width > 0 && min_roi_size > 0) {
        require(max_roi_width >= min_roi_size, "max_roi_width",
                "不得小于 min_roi_size");
    }
    if (max_roi_height > 0 && min_roi_size > 0) {
        require(max_roi_height >= min_roi_size, "max_roi_height",
                "不得小于 min_roi_size");
    }
    require(min_points >= 1, "min_points", "必须 ≥1");
    require(std::isfinite(size_gate_min_target_extent_m) &&
                size_gate_min_target_extent_m > 0.0,
            "size_gate_min_target_extent_m", "必须为有限正数");
    require(std::isfinite(size_gate_max_target_extent_m) &&
                size_gate_max_target_extent_m >= size_gate_min_target_extent_m,
            "size_gate_max_target_extent_m", "必须有限且不小于 min_target_extent");
    require(near_pct > 0.0 && near_pct <= 100.0, "near_pct", "取值 (0,100]");
    require(near_tol_px >= 0.0, "near_tol_px", "不得为负");
    require(smooth_alpha >= 0.0 && smooth_alpha <= 1.0, "smooth_alpha",
            "取值 [0,1]");
    require(median_window >= 1 && median_window <= 15 &&
                (median_window % 2) == 1,
            "median_window", "必须为 [1,15] 内的奇数");
    require(std::isfinite(temporal_assoc_radius_px) &&
                temporal_assoc_radius_px >= 0.0,
            "temporal_assoc_radius_px", "必须为非负有限数");
    require(input_queue_capacity >= 1, "input_queue_capacity", "必须 ≥1");
    require(detection_queue_capacity >= 1, "detection_queue_capacity", "必须 ≥1");
    require(frame_buffer_depth >= 2, "frame_buffer_depth", "必须 ≥2");
    require(pair_window.count() > 0, "pair_window_ms", "必须为正");
    require(settle.count() > 0, "settle_ms", "必须为正");
    require(summary_log_interval.count() > 0, "summary_log_interval_ms",
            "必须为正");
}

// ============================================================================
// 核心实现
// ============================================================================
struct StereoRangerCore::Impl {
    StereoRangerConfig config;
    StereoRectifyMatrices matrices;

    // 映射表（rect→source，float32，view_width×view_height）
    std::vector<float> map_ref_x;
    std::vector<float> map_ref_y;
    std::vector<float> map_aux_x;
    std::vector<float> map_aux_y;

    // 时序滤波状态：track_id != 0 时严格按 (class_id, track_id) 关联并隔离，
    // 换轨立即删除旧状态；track_id == 0（旧 Top-K/未跟踪兼容）才按近邻像素中心
    // （或 40px 网格兜底）关联。先做跳变确认门控 + 滑动窗口中值滤除单/双帧误匹配
    // 尖峰，再做 EMA 平滑；按时长/帧距过期清理。
    struct TemporalTrack {
        std::uint32_t class_id = 0;
        std::uint32_t track_id = 0;
        double cx = 0.0;
        double cy = 0.0;
        double ema_value = 0.0;
        /// 已接受并参与中值/EMA 的原始深度（仅通过门控的值）。
        std::deque<double> raw_window;
        /// 待确认的跳变候选（confirmed=false 时为新轨确认队列）。
        std::deque<double> pending_values;
        /// 待确认序列的演进方向（+1 上升 / -1 下降 / 0 未定）。
        int pending_direction = 0;
        /// false = 新轨尚未完成连续确认，期间不发布有效距离。
        bool confirmed = true;
        std::chrono::steady_clock::time_point updated_at{};
        std::uint64_t frame_index = 0;
        std::uint64_t last_claimed_frame = 0;
    };
    std::vector<TemporalTrack> temporal_tracks;

    // 测试注入关键点（校正图坐标；非空时跳过 Shi-Tomasi）
    std::vector<std::pair<float, float>> keypoints_override;

    // 复用缓冲（避免每帧分配）
    std::vector<std::uint8_t> band_ref;
    std::vector<std::uint8_t> band_aux;
    std::vector<std::uint8_t> band_mask;
    std::vector<std::uint64_t> census_ref;
    std::vector<std::uint32_t> census_ref_stamp;
    std::uint32_t census_ref_epoch = 0;
    std::vector<std::uint64_t> census_aux;
    std::vector<int> aux_row_x0;
    std::vector<int> aux_row_x1;
    std::vector<std::uint64_t> ref_window;  // N × win²
    std::vector<int> win_row;               // N × win²（census 行，带内局部）
    std::vector<int> win_col;               // N × win²（参考列，已裁剪）

    // Shi-Tomasi 复用缓冲（避免每帧分配 MB 级数组）
    CornerScratch corner_scratch;

    // 测试接口用的逐点快照（生产路径只写入，供 LastPointDebugForTest 读取）
    std::vector<StereoRangerCore::PointDebug> last_points;

    // 统计
    std::uint64_t processed_frames = 0;
    std::uint64_t matched_frames = 0;
    std::uint64_t available_count = 0;
    std::uint64_t clipped_count = 0;
    std::uint64_t skipped_frames = 0;
    double last_match_ms = 0.0;
    double last_total_ms = 0.0;

    // 阶段耗时滚动窗口（每帧 Add 5 次：互斥+存值 ≈ 百纳秒级，远小于帧耗时；
    // 摘要时才 Snapshot 复制排序，符合"热路径不分配"约定）。
    common::LatencyStatistics stage_remap{512};
    common::LatencyStatistics stage_keypoints{512};
    common::LatencyStatistics stage_census{512};
    common::LatencyStatistics stage_match{512};
    common::LatencyStatistics stage_aggregate{512};
};

// ---- 构造 / 销毁 ------------------------------------------------------------

StereoRangerCore::StereoRangerCore(StereoRangerConfig config,
                                   StereoRectifyMatrices matrices)
    : impl_(std::make_unique<Impl>()) {
    config.Validate();
    // 矩阵自洽校验（config 加载路径已校验，此处兜底防结构体直构误用）：
    // view 尺寸、焦距、基线必须为正，fxb 必须等于 fx_rect × baseline。
    if (matrices.view_width <= 0 || matrices.view_height <= 0 ||
        !(matrices.k_ref[0] > 0.0) || !(matrices.k_aux[0] > 0.0) ||
        !(matrices.p_ref[0] > 0.0) || !(matrices.p_ref[5] > 0.0) ||
        !(matrices.baseline_m > 0.0)) {
        throw std::invalid_argument(
            "双目测距: 校正矩阵 view/焦距/基线非法（检查 export_rectify.py 产物）");
    }
    const double expected_fxb = matrices.p_ref[0] * matrices.baseline_m;
    if (std::abs(matrices.fx_rect_px - matrices.p_ref[0]) >
            1e-6 * std::abs(matrices.p_ref[0]) ||
        std::abs(matrices.fxb_m_px - expected_fxb) >
            1e-6 * std::abs(expected_fxb)) {
        throw std::invalid_argument(
            "双目测距: 校正矩阵 fx_rect/fxb 与 P 不自洽（重跑 export_rectify.py）");
    }
    impl_->config = std::move(config);
    impl_->matrices = matrices;
    const int w = impl_->matrices.view_width;
    const int h = impl_->matrices.view_height;
    BuildRectToSourceMap(impl_->matrices.k_ref, impl_->matrices.d_ref,
                         impl_->matrices.r_ref, impl_->matrices.p_ref, w, h,
                         &impl_->map_ref_x, &impl_->map_ref_y);
    BuildRectToSourceMap(impl_->matrices.k_aux, impl_->matrices.d_aux,
                         impl_->matrices.r_aux, impl_->matrices.p_aux, w, h,
                         &impl_->map_aux_x, &impl_->map_aux_y);
}

StereoRangerCore::~StereoRangerCore() = default;

void StereoRangerCore::SetKeypointsOverride(
    std::vector<std::pair<float, float>> rect_points) {
    impl_->keypoints_override = std::move(rect_points);
}

std::vector<std::uint64_t> StereoRangerCore::CensusEncodeForTest(
    const std::uint8_t* data, int width, int height, int stride, int win) {
    return CensusTransform(data, width, height, stride, win, 0, height);
}

std::vector<StereoRangerCore::PointDebug>
StereoRangerCore::LastPointDebugForTest() const {
    return impl_->last_points;
}

bool StereoRangerCore::RectToSourceRef(float u_rect, float v_rect, float* u_src,
                                       float* v_src) const {
    const int w = impl_->matrices.view_width;
    const int h = impl_->matrices.view_height;
    const int x = static_cast<int>(std::lround(u_rect));
    const int y = static_cast<int>(std::lround(v_rect));
    if (x < 0 || x >= w || y < 0 || y >= h) {
        return false;
    }
    const std::size_t idx = static_cast<std::size_t>(y) * w + x;
    *u_src = impl_->map_ref_x[idx];
    *v_src = impl_->map_ref_y[idx];
    return true;
}

bool StereoRangerCore::SourceToRectRef(double u_src, double v_src,
                                       double* u_rect, double* v_rect) const {
    SourceToRectPoint(impl_->matrices.k_ref, impl_->matrices.d_ref,
                      impl_->matrices.r_ref, impl_->matrices.p_ref, u_src,
                      v_src, u_rect, v_rect);
    return std::isfinite(*u_rect) && std::isfinite(*v_rect);
}

std::uint64_t StereoRangerCore::ProcessedFrameCount() const {
    return impl_->processed_frames;
}
std::uint64_t StereoRangerCore::MatchedFrameCount() const {
    return impl_->matched_frames;
}
std::uint64_t StereoRangerCore::AvailableCount() const {
    return impl_->available_count;
}
std::uint64_t StereoRangerCore::ClippedCount() const {
    return impl_->clipped_count;
}
std::uint64_t StereoRangerCore::SkippedFrameCount() const {
    return impl_->skipped_frames;
}
double StereoRangerCore::LastMatchMs() const { return impl_->last_match_ms; }
double StereoRangerCore::LastTotalMs() const { return impl_->last_total_ms; }

StereoStageLatency StereoRangerCore::StageLatency() const {
    StereoStageLatency stage;
    stage.remap = impl_->stage_remap.Snapshot();
    stage.keypoints = impl_->stage_keypoints.Snapshot();
    stage.census = impl_->stage_census.Snapshot();
    stage.match = impl_->stage_match.Snapshot();
    stage.aggregate = impl_->stage_aggregate.Snapshot();
    return stage;
}

void StereoRangerCore::Reset() {
    impl_->temporal_tracks.clear();
    impl_->last_match_ms = 0.0;
    impl_->last_total_ms = 0.0;
}

// ---- 主流程 -----------------------------------------------------------------

std::vector<StereoRangeResult> StereoRangerCore::Process(
    const GrayImageView& ref, const GrayImageView& aux,
    const std::vector<common::DetectionResult>& boxes) {
    const StereoRangerConfig& cfg = impl_->config;
    const StereoRectifyMatrices& mat = impl_->matrices;
    const int view_w = mat.view_width;
    const int view_h = mat.view_height;

    const auto t_total0 = std::chrono::steady_clock::now();
    ++impl_->processed_frames;

    std::vector<StereoRangeResult> results(boxes.size());

    // 输入合法性（尺寸/stride）；非法帧按跳过处理，不抛异常
    const bool input_ok = ref.Valid() && aux.Valid() &&
                          ref.width == view_w && ref.height == view_h &&
                          aux.width == view_w && aux.height == view_h;
    if (!input_ok ||
        impl_->processed_frames <= static_cast<std::uint64_t>(cfg.warmup_frames)) {
        ++impl_->skipped_frames;
        return results;
    }

    // ---- 1. 检测框：原始左图坐标 → 校正图坐标（8 点包围盒）----
    struct RectBox {
        double x0 = 0.0;
        double y0 = 0.0;
        double x1 = 0.0;
        double y1 = 0.0;
        bool valid = false;
    };
    std::vector<RectBox> rect_boxes(boxes.size());
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        const common::DetectionResult& b = boxes[i];
        if (!std::isfinite(b.bbox_x) || !std::isfinite(b.bbox_y) ||
            !std::isfinite(b.bbox_w) || !std::isfinite(b.bbox_h) ||
            !(b.bbox_w > 0.0f) || !(b.bbox_h > 0.0f)) {
            results[i].reject_reason = StereoRejectReason::kBoxInvalid;
            continue;
        }
        // 极小框下限：宽或高低于 min_roi_size 直接跳过测距（省 remap/census 算力并滤小误检）
        if (cfg.min_roi_size > 0 &&
            (b.bbox_w < static_cast<float>(cfg.min_roi_size) ||
             b.bbox_h < static_cast<float>(cfg.min_roi_size))) {
            results[i].reject_reason = StereoRejectReason::kBoxTooSmall;
            continue;
        }
        // 大框居中封顶：超出 max_roi_width/height 时以 YOLO 框中心定尺寸裁剪，
        // 锁住机身核心、避开四角背景并将最坏单帧算力封顶；中等框保持原 YOLO 框大小。
        double roi_w = static_cast<double>(b.bbox_w);
        double roi_h = static_cast<double>(b.bbox_h);
        const double raw_cx = static_cast<double>(b.bbox_x) + 0.5 * roi_w;
        const double raw_cy = static_cast<double>(b.bbox_y) + 0.5 * roi_h;
        if (cfg.max_roi_width > 0 &&
            roi_w > static_cast<double>(cfg.max_roi_width)) {
            roi_w = static_cast<double>(cfg.max_roi_width);
        }
        if (cfg.max_roi_height > 0 &&
            roi_h > static_cast<double>(cfg.max_roi_height)) {
            roi_h = static_cast<double>(cfg.max_roi_height);
        }
        const double x0 = raw_cx - 0.5 * roi_w;
        const double y0 = raw_cy - 0.5 * roi_h;
        const double x1 = raw_cx + 0.5 * roi_w;
        const double y1 = raw_cy + 0.5 * roi_h;
        const double probes[8][2] = {
            {x0, y0},
            {x1, y0},
            {x1, y1},
            {x0, y1},
            {0.5 * (x0 + x1), y0},
            {x1, 0.5 * (y0 + y1)},
            {0.5 * (x0 + x1), y1},
            {x0, 0.5 * (y0 + y1)}};
        double min_x = std::numeric_limits<double>::max();
        double min_y = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double max_y = std::numeric_limits<double>::lowest();
        bool ok = true;
        for (const auto& c : probes) {
            double ru = 0.0;
            double rv = 0.0;
            SourceToRectPoint(mat.k_ref, mat.d_ref, mat.r_ref, mat.p_ref, c[0],
                              c[1], &ru, &rv);
            if (!std::isfinite(ru) || !std::isfinite(rv)) {
                ok = false;
                break;
            }
            min_x = std::min(min_x, ru);
            min_y = std::min(min_y, rv);
            max_x = std::max(max_x, ru);
            max_y = std::max(max_y, rv);
        }
        if (!ok) {
            continue;
        }
        // 向外取整并裁剪到画面（映射后框略放大，避免关键点/簇点被裁掉）
        RectBox rb;
        rb.x0 = static_cast<double>(
            ClampInt(static_cast<int>(std::floor(min_x)) - 1, 0, view_w));
        rb.y0 = static_cast<double>(
            ClampInt(static_cast<int>(std::floor(min_y)) - 1, 0, view_h));
        rb.x1 = static_cast<double>(
            ClampInt(static_cast<int>(std::ceil(max_x)) + 1, 0, view_w));
        rb.y1 = static_cast<double>(
            ClampInt(static_cast<int>(std::ceil(max_y)) + 1, 0, view_h));
        rb.valid = rb.x1 - rb.x0 >= 2.0 && rb.y1 - rb.y0 >= 2.0;
        rect_boxes[i] = rb;
        if (rb.valid) {
            results[i].roi_width_px =
                static_cast<int>(std::lround(rb.x1 - rb.x0));
            results[i].roi_height_px =
                static_cast<int>(std::lround(rb.y1 - rb.y0));
        }
    }

    // ---- 2. 联合包围盒 → 行带 ----
    const bool collect = cfg.collect_detailed_latency;
    const auto t_remap0 = std::chrono::steady_clock::now();
    double ux0 = std::numeric_limits<double>::max();
    double uy0 = std::numeric_limits<double>::max();
    double ux1 = std::numeric_limits<double>::lowest();
    double uy1 = std::numeric_limits<double>::lowest();
    bool any_box = false;
    for (const RectBox& rb : rect_boxes) {
        if (!rb.valid) {
            continue;
        }
        ux0 = std::min(ux0, rb.x0);
        uy0 = std::min(uy0, rb.y0);
        ux1 = std::max(ux1, rb.x1);
        uy1 = std::max(uy1, rb.y1);
        any_box = true;
    }
    if (!any_box) {
        return results;
    }
    // 行带余量 = 采样余量 + Census 半径（census 直接在已校正行带上算，
    // 保证任何关键点的窗口都在带内，带外只在画面边缘发生复制延拓）。
    const int cr = cfg.census_win / 2;
    const int band_y0 = ClampInt(
        static_cast<int>(std::floor(uy0)) - kBandMargin - cr - 1, 0, view_h - 1);
    const int band_y1 = ClampInt(
        static_cast<int>(std::ceil(uy1)) + kBandMargin + cr + 1, 1, view_h);
    const int band_h = band_y1 - band_y0;
    if (band_h <= 0) {
        return results;
    }

    // ---- 2.5 基准/辅助独立列裁剪（与全幅逐像素等价）----
    // 辅助图（右目）需覆盖 [box_x0 - 2r - ceil(disp_max), box_x1 + 2r)；
    // 基准图（左目）不需向左扩展 disp_max，只需覆盖检测框（及测试注入关键点）±
    // (hr + 2r + 1) 与 Shi-Tomasi 邻域（≥8px），在 240px ROI 下省去 ~36% 左目像素。
    const int max_shift = static_cast<int>(std::ceil(cfg.disp_max_px));
    const int min_shift = static_cast<int>(std::floor(cfg.disp_min_px));
    const int hr = cfg.lr_tol_px > 0.0
                       ? static_cast<int>(std::ceil(cfg.lr_tol_px)) + 2
                       : 0;
    int box_x0 = view_w;
    int box_x1 = 0;
    for (const RectBox& rb : rect_boxes) {
        if (!rb.valid) {
            continue;
        }
        box_x0 = std::min(box_x0, static_cast<int>(std::lround(rb.x0)));
        box_x1 = std::max(box_x1, static_cast<int>(std::lround(rb.x1)));
    }
    int ref_box_x0 = box_x0;
    int ref_box_x1 = box_x1;
    for (const auto& kp : impl_->keypoints_override) {
        const int kx = RintToInt(kp.first);
        ref_box_x0 = std::min(ref_box_x0, kx);
        ref_box_x1 = std::max(ref_box_x1, kx);
    }
    const int aux_x0 = ClampInt(ref_box_x0 - 2 * cr - max_shift, 0, view_w - 1);
    const int aux_x1 = ClampInt(ref_box_x1 + 2 * cr, aux_x0 + 1, view_w);
    const int aux_w = aux_x1 - aux_x0;
    const int ref_margin = std::max(8, hr + 2 * cr + 1);
    const int ref_x0 = ClampInt(ref_box_x0 - ref_margin, 0, view_w - 1);
    int ref_x1 = ClampInt(ref_box_x1 + ref_margin, ref_x0 + 1, view_w);
    // 左边缘防御：当关键点靠左边缘（px < disp_max）时，LR 回搜的 xr 会在 aux_x0=0 处
    // 截断，回推列 xr+disp 最大可达 max_shift；此时补齐 ref_x1 以保持与全幅逐位一致。
    if (ref_box_x0 < max_shift) {
        ref_x1 = std::max(ref_x1, ClampInt(max_shift + ref_margin, ref_x0 + 1, view_w));
    }
    const int ref_w = ref_x1 - ref_x0;
    if (aux_w <= 0 || ref_w <= 0) {
        return results;
    }

    // ---- 3. 行带 remap（基准/辅助按各自列区间双线性采样）+ 黑帧检查 ----
    impl_->band_ref.resize(static_cast<std::size_t>(band_h) * ref_w);
    impl_->band_aux.resize(static_cast<std::size_t>(band_h) * aux_w);
    auto remap_rows = [&](int ly_begin, int ly_end) {
        for (int ly = ly_begin; ly < ly_end; ++ly) {
            const int y = band_y0 + ly;
            const float* mxr =
                impl_->map_ref_x.data() + static_cast<std::size_t>(y) * view_w;
            const float* myr =
                impl_->map_ref_y.data() + static_cast<std::size_t>(y) * view_w;
            const float* mxa =
                impl_->map_aux_x.data() + static_cast<std::size_t>(y) * view_w;
            const float* mya =
                impl_->map_aux_y.data() + static_cast<std::size_t>(y) * view_w;
            std::uint8_t* dr =
                impl_->band_ref.data() + static_cast<std::size_t>(ly) * ref_w;
            std::uint8_t* da =
                impl_->band_aux.data() + static_cast<std::size_t>(ly) * aux_w;
            for (int x = ref_x0; x < ref_x1; ++x) {
                dr[x - ref_x0] = static_cast<std::uint8_t>(std::lround(
                    SampleBilinearFast(ref.data, ref.width, ref.height, ref.stride,
                                       mxr[x], myr[x])));
            }
            for (int x = aux_x0; x < aux_x1; ++x) {
                da[x - aux_x0] = static_cast<std::uint8_t>(std::lround(
                    SampleBilinearFast(aux.data, aux.width, aux.height, aux.stride,
                                       mxa[x], mya[x])));
            }
        }
    };
    RunRowRangeParallel(
        band_h,
        static_cast<std::size_t>(band_h) *
            static_cast<std::size_t>(ref_w + aux_w),
        remap_rows);
    double mean_sum = 0.0;
    for (const std::uint8_t v : impl_->band_ref) {
        mean_sum += static_cast<double>(v);
    }
    const double band_mean = mean_sum / (static_cast<double>(band_h) * ref_w);
    if (collect) {
        impl_->stage_remap.Add(
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_remap0).count());
    }
    if (band_mean < cfg.black_frame_mean_threshold) {
        ++impl_->skipped_frames;
        return results;
    }

    // ---- 4. 联合掩膜（基准带局部坐标：行 −band_y0，列 −ref_x0）----
    impl_->band_mask.assign(static_cast<std::size_t>(band_h) * ref_w, 0);
    int mask_x0 = ref_w;
    int mask_x1 = 0;
    int mask_y0 = band_h;
    int mask_y1 = 0;
    for (const RectBox& rb : rect_boxes) {
        if (!rb.valid) {
            continue;
        }
        const int x0 = ClampInt(static_cast<int>(std::lround(rb.x0)) - ref_x0, 0, ref_w);
        const int x1 = ClampInt(static_cast<int>(std::lround(rb.x1)) - ref_x0, 0, ref_w);
        const int y0 =
            ClampInt(static_cast<int>(std::lround(rb.y0)) - band_y0, 0, band_h);
        const int y1 =
            ClampInt(static_cast<int>(std::lround(rb.y1)) - band_y0, 0, band_h);
        if (x0 < x1 && y0 < y1) {
            mask_x0 = std::min(mask_x0, x0);
            mask_x1 = std::max(mask_x1, x1);
            mask_y0 = std::min(mask_y0, y0);
            mask_y1 = std::max(mask_y1, y1);
        }
        for (int ly = y0; ly < y1; ++ly) {
            std::uint8_t* row =
                impl_->band_mask.data() + static_cast<std::size_t>(ly) * ref_w;
            for (int x = x0; x < x1; ++x) {
                row[x] = 1;
            }
        }
    }

    // ---- 5. 关键点（注入优先；否则 Shi-Tomasi + 网格分散）----
    const auto t_kp0 = std::chrono::steady_clock::now();
    std::vector<std::pair<float, float>> keypoints;  // 校正图全局坐标
    if (!impl_->keypoints_override.empty()) {
        keypoints = impl_->keypoints_override;
    } else {
        int box_count = 0;
        int min_box_dim = std::numeric_limits<int>::max();
        for (const RectBox& rb : rect_boxes) {
            if (!rb.valid) {
                continue;
            }
            ++box_count;
            const int rw = RintToInt(rb.x1) - RintToInt(rb.x0);
            const int rh = RintToInt(rb.y1) - RintToInt(rb.y0);
            min_box_dim = std::min(min_box_dim, std::min(rw, rh));
        }
        // 中远距小目标框适配（2026-12-02 实飞日志 0006/0010）：
        // 大框（短边 ≥ 100px）维持 block_size=5、min_distance=8 与参考实现逐位一致；
        // 小框按短边分档缩减角点间距至 5/3/2px，并在短边 < 48px 时改用 block_size=3
        //（5×5 平滑核在 30×18px 小框内局部极大值间隔过宽，会导致几何提点上限不足）。
        int corner_min_dist = 8;
        if (min_box_dim < 32) {
            corner_min_dist = 2;
        } else if (min_box_dim < 60) {
            corner_min_dist = 3;
        } else if (min_box_dim < 100) {
            corner_min_dist = 5;
        }
        const int corner_block_size = (min_box_dim < 48) ? 3 : 5;
        const int max_corners =
            std::max(cfg.max_points_per_target * std::max(box_count, 1) * 4, 16);
        const auto local = DetectCornersShiTomasi(
            impl_->band_ref.data(), impl_->band_mask.data(), ref_w, band_h,
            ref_w, /*block_size=*/corner_block_size, /*quality=*/0.01,
            /*min_distance=*/corner_min_dist, max_corners,
            /*region=*/mask_x0, mask_x1, mask_y0, mask_y1,
            &impl_->corner_scratch);
        std::vector<std::pair<float, float>> global;
        global.reserve(local.size());
        for (const auto& p : local) {
            global.emplace_back(p.first + static_cast<float>(ref_x0),
                                p.second + static_cast<float>(band_y0));
        }
        keypoints = SpreadByGrid(global,
                                 cfg.max_points_per_target * std::max(box_count, 1),
                                 cfg.grid_cells, view_w, view_h);
    }

    const int n = static_cast<int>(keypoints.size());
    if (collect) {
        impl_->stage_keypoints.Add(
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_kp0).count());
    }
    std::vector<double> disp(keypoints.size(), kNaN);
    std::vector<bool> point_valid(keypoints.size(), false);
    // 唯一性比值/左右回搜结果需跨越匹配块供逐框诊断与低纹理回退使用。
    std::vector<double> ratio(keypoints.size(), 0.0);
    std::vector<double> lr_best_back(keypoints.size(), kNaN);

    if (n > 0) {
        // ---- 6. 稀疏 Census：aux 按关键点覆盖行/列区间计算，ref 按需延迟计算+帧戳缓存 ----
        const auto t_census0 = std::chrono::steady_clock::now();
        const int k = cfg.census_win * cfg.census_win;
        const int wr = cr;
        const int win_side = cfg.census_win;

        const std::size_t ref_pixels = static_cast<std::size_t>(band_h) * ref_w;
        impl_->census_ref.resize(ref_pixels);
        if (impl_->census_ref_stamp.size() < ref_pixels) {
            impl_->census_ref_stamp.assign(ref_pixels, 0);
            impl_->census_ref_epoch = 0;
        }
        if (++impl_->census_ref_epoch == 0) {
            impl_->census_ref_stamp.assign(impl_->census_ref_stamp.size(), 0);
            impl_->census_ref_epoch = 1;
        }
        const std::uint32_t cur_epoch = impl_->census_ref_epoch;
        auto get_ref_census = [&](int ly, int lx) -> std::uint64_t {
            const std::size_t idx = static_cast<std::size_t>(ly) * ref_w + lx;
            if (impl_->census_ref_stamp[idx] != cur_epoch) {
                impl_->census_ref[idx] = CensusPixelAt(
                    impl_->band_ref.data(), ref_w, band_h, ref_w,
                    cfg.census_win, cr, lx, ly);
                impl_->census_ref_stamp[idx] = cur_epoch;
            }
            return impl_->census_ref[idx];
        };

        // 辅助图按行统计被关键点实际访问的列区间，未覆盖行与左右余量零计算。
        impl_->aux_row_x0.assign(static_cast<std::size_t>(band_h), aux_w);
        impl_->aux_row_x1.assign(static_cast<std::size_t>(band_h), 0);
        std::vector<int> kp_px(static_cast<std::size_t>(n));
        std::vector<int> kp_py(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const int px = ClampInt(RintToInt(keypoints[i].first), ref_x0, ref_x1 - 1);
            const int py = ClampInt(RintToInt(keypoints[i].second) - band_y0, 0, band_h - 1);
            kp_px[static_cast<std::size_t>(i)] = px;
            kp_py[static_cast<std::size_t>(i)] = py;
            const int c0 = ClampInt(px - wr - max_shift - aux_x0, 0, aux_w - 1);
            const int c1 = ClampInt(px + wr - min_shift - aux_x0 + 1, c0 + 1, aux_w);
            const int y_lo = std::max(0, py - wr);
            const int y_hi = std::min(band_h - 1, py + wr);
            for (int ly = y_lo; ly <= y_hi; ++ly) {
                impl_->aux_row_x0[static_cast<std::size_t>(ly)] =
                    std::min(impl_->aux_row_x0[static_cast<std::size_t>(ly)], c0);
                impl_->aux_row_x1[static_cast<std::size_t>(ly)] =
                    std::max(impl_->aux_row_x1[static_cast<std::size_t>(ly)], c1);
            }
        }
        CensusTransformRowSpans(impl_->band_aux.data(), aux_w, band_h, aux_w,
                                cfg.census_win, impl_->aux_row_x0.data(),
                                impl_->aux_row_x1.data(), &impl_->census_aux);

        // 预提取关键点参考窗口（同时触发 ref 稀疏 Census 填充）
        impl_->ref_window.resize(static_cast<std::size_t>(n) * k);
        impl_->win_row.resize(static_cast<std::size_t>(n) * k);
        impl_->win_col.resize(static_cast<std::size_t>(n) * k);
        for (int i = 0; i < n; ++i) {
            const int px = kp_px[static_cast<std::size_t>(i)];
            const int py = kp_py[static_cast<std::size_t>(i)];
            std::uint64_t* win =
                impl_->ref_window.data() + static_cast<std::size_t>(i) * k;
            int* bases = impl_->win_row.data() + static_cast<std::size_t>(i) * k;
            int* cols = impl_->win_col.data() + static_cast<std::size_t>(i) * k;
            int slot = 0;
            for (int oy = -wr; oy <= wr; ++oy) {
                const int ny = ClampInt(py + oy, 0, band_h - 1);
                const int aux_base = ny * aux_w - aux_x0;
                for (int ox = -wr; ox <= wr; ++ox) {
                    const int nx = ClampInt(px + ox, ref_x0, ref_x1 - 1);
                    bases[slot] = aux_base;
                    cols[slot] = nx;
                    win[slot] = get_ref_census(ny, nx - ref_x0);
                    ++slot;
                }
            }
        }
        if (collect) {
            impl_->stage_census.Add(
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_census0).count());
        }

        // 单关键点单视差代价：窗口完全落在 aux 内部时走连续无分支快路径，
        // 边界点回退精确逐槽裁剪（与全幅语义逐位等价）。
        // cutoff：早停上界（非负代价累加只会增大）。候选代价一旦 >= 当前最优，
        // 不可能再严格更优，直接返回；并列时仍保留先出现的候选，结果逐位等价。
        const std::uint64_t* aux_census = impl_->census_aux.data();
        auto point_cost = [&](int i, int di,
                              int cutoff = std::numeric_limits<int>::max()) -> int {
            const std::uint64_t* win =
                impl_->ref_window.data() + static_cast<std::size_t>(i) * k;
            const int px = kp_px[static_cast<std::size_t>(i)];
            const int py = kp_py[static_cast<std::size_t>(i)];
            const int tx0 = px - wr - di;
            if (py >= wr && py + wr < band_h && px >= ref_x0 + wr &&
                px + wr < ref_x1 && tx0 >= aux_x0 &&
                tx0 + win_side <= aux_x1) {
                const int lx0 = tx0 - aux_x0;
                const std::uint64_t* wptr = win;
                int sum = 0;
                for (int oy = -wr; oy <= wr; ++oy) {
                    const std::uint64_t* trow =
                        aux_census + static_cast<std::size_t>(py + oy) * aux_w +
                        lx0;
                    for (int ox = 0; ox < win_side; ++ox) {
                        sum += Popcount64(wptr[ox] ^ trow[ox]);
                    }
                    if (sum >= cutoff) {
                        return sum;
                    }
                    wptr += win_side;
                }
                return sum;
            }
            const int* bases = impl_->win_row.data() + static_cast<std::size_t>(i) * k;
            const int* cols = impl_->win_col.data() + static_cast<std::size_t>(i) * k;
            int sum = 0;
            for (int slot = 0; slot < k; ++slot) {
                const int nx = ClampInt(cols[slot] - di, aux_x0, aux_x1 - 1);
                sum += Popcount64(win[slot] ^ aux_census[bases[slot] + nx]);
                if (sum >= cutoff) {
                    return sum;
                }
            }
            return sum;
        };

        // ---- 7. 粗搜索（stride；逐点内循环保 L1 命中，免粗代价矩阵分配）----
        const auto t_match0 = std::chrono::steady_clock::now();
        const double d0 = cfg.disp_min_px;
        const double d1 = cfg.disp_max_px;
        std::vector<double> coarse;
        for (double d = d0; d <= d1 + 1e-6; d += cfg.coarse_stride) {
            coarse.push_back(d);
        }
        if (coarse.size() < 3) {
            coarse.clear();
            for (int i = 0; i < 9; ++i) {
                coarse.push_back(d0 + (d1 - d0) * i / 8.0);
            }
        }
        std::vector<int> coarse_rounded(coarse.size());
        for (std::size_t c = 0; c < coarse.size(); ++c) {
            coarse_rounded[c] = RintToInt(coarse[c]);
        }
        std::vector<double> d_coarse(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            int best_c = 0;
            int best_cost = point_cost(i, coarse_rounded[0]);
            for (std::size_t c = 1; c < coarse.size(); ++c) {
                // 粗搜索候选远多于精搜索：用当前最优做早停，随机错误视差通常在
                // 第一/第二行 Census 累加后即被剪掉，正确峰位不受影响。
                const int cost = point_cost(i, coarse_rounded[c], best_cost);
                if (cost < best_cost) {  // 严格小于：并列取先出现（同 np.argmin）
                    best_cost = cost;
                    best_c = static_cast<int>(c);
                }
            }
            d_coarse[static_cast<std::size_t>(i)] = coarse[static_cast<std::size_t>(best_c)];
        }

        // ---- 8. 精搜索（仅算每点自身 ±halfwidth 的 2h+1 个候选）+ 亚像素 + 唯一性 ----
        const int fine_n = 2 * cfg.fine_halfwidth + 1;
        std::vector<double> fc(static_cast<std::size_t>(fine_n));
        std::vector<double> fdisp(static_cast<std::size_t>(fine_n));
        for (int i = 0; i < n; ++i) {
            int prev_di = std::numeric_limits<int>::min();
            double prev_cost = 0.0;
            for (int j = 0; j < fine_n; ++j) {
                const double cand = std::max(
                    d0, std::min(d1, d_coarse[static_cast<std::size_t>(i)] +
                                         (j - cfg.fine_halfwidth)));
                fdisp[static_cast<std::size_t>(j)] = cand;
                const int di = RintToInt(cand);
                if (j > 0 && di == prev_di) {
                    fc[static_cast<std::size_t>(j)] = prev_cost;
                } else {
                    prev_di = di;
                    prev_cost = static_cast<double>(point_cost(i, di));
                    fc[static_cast<std::size_t>(j)] = prev_cost;
                }
            }
            int best = 0;
            for (int j = 1; j < fine_n; ++j) {
                if (fc[static_cast<std::size_t>(j)] < fc[static_cast<std::size_t>(best)]) {
                    best = j;
                }
            }
            const int km = ClampInt(best - 1, 0, fine_n - 1);
            const int kp = ClampInt(best + 1, 0, fine_n - 1);
            const double denom =
                fc[static_cast<std::size_t>(km)] -
                2.0 * fc[static_cast<std::size_t>(best)] +
                fc[static_cast<std::size_t>(kp)];
            double sub = 0.0;
            if (std::abs(denom) > 1e-9) {
                sub = 0.5 *
                      (fc[static_cast<std::size_t>(km)] -
                       fc[static_cast<std::size_t>(kp)]) /
                      denom;
            }
            sub = std::max(-1.0, std::min(1.0, sub));
            disp[static_cast<std::size_t>(i)] = std::max(
                d0, std::min(d1, fdisp[static_cast<std::size_t>(best)] + sub));
            // 唯一性：峰位 ±2 之外的次优代价 / 最优代价
            double second = std::numeric_limits<double>::infinity();
            for (int j = 0; j < fine_n; ++j) {
                if (std::abs(j - best) <= 2) {
                    continue;
                }
                second = std::min(second, fc[static_cast<std::size_t>(j)]);
            }
            ratio[static_cast<std::size_t>(i)] =
                second > 0.0
                    ? second / std::max(fc[static_cast<std::size_t>(best)], 1e-6)
                    : std::numeric_limits<double>::infinity();
        }

        // ---- 9. 左右一致性（回搜索 x_L = x_R + d，延迟按需计算 ref Census）----
        std::vector<bool> lr_ok(keypoints.size(), true);
        if (cfg.lr_tol_px > 0.0) {
            const int back_n = 2 * hr + 1;
            std::vector<std::uint64_t> back_win(static_cast<std::size_t>(k));
            std::vector<int> back_y(static_cast<std::size_t>(k));
            std::vector<int> back_x(static_cast<std::size_t>(k));
            for (int i = 0; i < n; ++i) {
                const int xr = ClampInt(
                    kp_px[static_cast<std::size_t>(i)] -
                        RintToInt(disp[static_cast<std::size_t>(i)]),
                    aux_x0, aux_x1 - 1);
                const int py = kp_py[static_cast<std::size_t>(i)];
                int slot = 0;
                for (int oy = -wr; oy <= wr; ++oy) {
                    const int ny = ClampInt(py + oy, 0, band_h - 1);
                    const int aux_base = ny * aux_w - aux_x0;
                    for (int ox = -wr; ox <= wr; ++ox) {
                        const int nx = ClampInt(xr + ox, aux_x0, aux_x1 - 1);
                        back_y[static_cast<std::size_t>(slot)] = ny;
                        back_x[static_cast<std::size_t>(slot)] = nx;
                        back_win[static_cast<std::size_t>(slot)] =
                            aux_census[aux_base + nx];
                        ++slot;
                    }
                }
                double best_cost = std::numeric_limits<double>::infinity();
                double best_back = kNaN;
                for (int j = 0; j < back_n; ++j) {
                    const double cand = std::max(
                        d0, std::min(d1, disp[static_cast<std::size_t>(i)] + (j - hr)));
                    const int d_back = RintToInt(cand);
                    const int cutoff =
                        std::isfinite(best_cost)
                            ? static_cast<int>(best_cost)
                            : std::numeric_limits<int>::max();
                    int sum = 0;
                    for (int s = 0; s < k; ++s) {
                        const int nx = ClampInt(
                            back_x[static_cast<std::size_t>(s)] + d_back,
                            ref_x0, ref_x1 - 1);
                        const std::uint64_t t = get_ref_census(
                            back_y[static_cast<std::size_t>(s)], nx - ref_x0);
                        sum += Popcount64(back_win[static_cast<std::size_t>(s)] ^ t);
                        if (sum >= cutoff) {
                            break;
                        }
                    }
                    if (static_cast<double>(sum) < best_cost) {
                        best_cost = static_cast<double>(sum);
                        best_back = cand;
                    }
                }
                lr_best_back[static_cast<std::size_t>(i)] = best_back;
                lr_ok[static_cast<std::size_t>(i)] =
                    std::isfinite(best_back) &&
                    std::abs(disp[static_cast<std::size_t>(i)] - best_back) <=
                        cfg.lr_tol_px;
            }
        }

        for (int i = 0; i < n; ++i) {
            point_valid[i] = std::isfinite(disp[i]) &&
                             ratio[i] >= cfg.uniqueness_ratio && lr_ok[i];
        }
        impl_->last_points.clear();
        if (collect) {
            impl_->last_points.resize(keypoints.size());
            for (int i = 0; i < n; ++i) {
                StereoRangerCore::PointDebug debug;
                debug.x = keypoints[i].first;
                debug.y = keypoints[i].second;
                debug.disparity = static_cast<float>(disp[i]);
                debug.uniqueness_ratio = static_cast<float>(ratio[i]);
                debug.lr_ok = lr_ok[i];
                debug.lr_best_back = static_cast<float>(lr_best_back[i]);
                debug.valid = point_valid[i];
                impl_->last_points[static_cast<std::size_t>(i)] = debug;
            }
        }
        impl_->last_match_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t_match0).count();
        if (collect) {
            impl_->stage_match.Add(impl_->last_match_ms);
        }
    }
    ++impl_->matched_frames;

    // ---- 10. 逐框近端簇聚合 + EMA ----
    const auto t_agg0 = std::chrono::steady_clock::now();
    const double fxb = mat.fxb_m_px;
    const double fx = mat.p_ref[0];
    const double fy = mat.p_ref[5];
    const double cx = mat.p_ref[2];
    const double cy = mat.p_ref[6];

    for (std::size_t bi = 0; bi < boxes.size(); ++bi) {
        StereoRangeResult& out = results[bi];
        const RectBox& rb = rect_boxes[bi];
        if (!rb.valid) {
            if (out.reject_reason == StereoRejectReason::kNone) {
                out.reject_reason = StereoRejectReason::kBoxInvalid;
            }
            continue;
        }
        // 小框自适应腐蚀与最少点数（2026-12-02 实飞日志 0006）：
        // 大框（短边 ≥ 50px 且腐蚀后面积 ≥ 6000 px²）严格维持 cfg.bbox_erode_px 与
        // cfg.min_points，保证与参考实现及黄金测试逐位一致；中远距小框（如 52x30px）
        // 按短边 10% 上限缩减腐蚀（保留 ≥1px 剔除背景边）、最少点数按面积线性缩放到
        // 下限 min(cfg.min_points, 8)，避免几何上限低于 30 点而整段无距。
        const int rect_w = RintToInt(rb.x1) - RintToInt(rb.x0);
        const int rect_h = RintToInt(rb.y1) - RintToInt(rb.y0);
        const int min_dim = std::min(rect_w, rect_h);
        const int erode =
            cfg.bbox_erode_px > 0
                ? std::min(cfg.bbox_erode_px, std::max(2, min_dim / 10))
                : 0;
        // 腐蚀：左上 +erode、右下 -erode，裁剪到画面（对齐参考实现）
        const int x1 = ClampInt(RintToInt(rb.x0) + erode, 0, view_w);
        const int x2 = ClampInt(RintToInt(rb.x1) - erode, 0, view_w);
        const int y1c = ClampInt(RintToInt(rb.y0) + erode, 0, view_h);
        const int y2c = ClampInt(RintToInt(rb.y1) - erode, 0, view_h);
        if (x2 - x1 < 8 || y2c - y1c < 8) {
            out.reject_reason = StereoRejectReason::kBoxTooSmall;
            continue;
        }
        constexpr int kSmallBoxAreaThreshold = 6000;
        constexpr int kSmallBoxMinPointsFloor = 5;
        const int inner_area = (x2 - x1) * (y2c - y1c);
        int effective_min_points = cfg.min_points;
        if (inner_area < kSmallBoxAreaThreshold &&
            cfg.min_points > kSmallBoxMinPointsFloor) {
            const int scaled = static_cast<int>(
                std::lround(static_cast<double>(cfg.min_points) *
                            static_cast<double>(inner_area) /
                            static_cast<double>(kSmallBoxAreaThreshold)));
            effective_min_points =
                ClampInt(scaled, kSmallBoxMinPointsFloor, cfg.min_points);
        }
        // 逐框统计落在腐蚀后 ROI 内的关键点与匹配点（诊断 + 低纹理回退判定）。
        auto point_in_roi = [&](std::size_t i) {
            const double px = static_cast<double>(keypoints[i].first);
            const double py = static_cast<double>(keypoints[i].second);
            return px >= static_cast<double>(x1) && px < static_cast<double>(x2) &&
                   py >= static_cast<double>(y1c) &&
                   py < static_cast<double>(y2c);
        };
        struct PointDisp {
            double d = 0.0;
            float x = 0.0f;
            float y = 0.0f;
        };
        auto percentile_points = [](const std::vector<PointDisp>& sorted_v,
                                    double q) {
            const std::size_t n = sorted_v.size();
            if (n == 0) {
                return kNaN;
            }
            if (n == 1) {
                return sorted_v[0].d;
            }
            const double pos = q / 100.0 * static_cast<double>(n - 1);
            const std::size_t lo =
                static_cast<std::size_t>(std::floor(pos));
            const std::size_t hi = std::min(lo + 1, n - 1);
            const double frac = pos - static_cast<double>(lo);
            return sorted_v[lo].d +
                   (sorted_v[hi].d - sorted_v[lo].d) * frac;
        };
        // 近距离大框整框回退时，用按重心距离加权的中位数代替全体点中位数：
        // 目标主体通常在框中心，远离中心的角点/边缘背景权重降低，但不减少有效点数，
        // 也不会像 2px 紧致度门那样把充满画面的近距离目标全部拒收。
        auto weighted_center_median =
            [&](const std::vector<PointDisp>& sorted_v) {
                const double half_w =
                    std::max(1e-6, 0.5 * static_cast<double>(x2 - x1));
                const double half_h =
                    std::max(1e-6, 0.5 * static_cast<double>(y2c - y1c));
                const double cx_box = 0.5 * (static_cast<double>(x1) +
                                             static_cast<double>(x2));
                const double cy_box = 0.5 * (static_cast<double>(y1c) +
                                             static_cast<double>(y2c));
                std::vector<double> weights;
                weights.reserve(sorted_v.size());
                double total = 0.0;
                for (const PointDisp& p : sorted_v) {
                    const double nx = (static_cast<double>(p.x) - cx_box) / half_w;
                    const double ny = (static_cast<double>(p.y) - cy_box) / half_h;
                    const double w = 1.0 / (1.0 + 2.0 * (nx * nx + ny * ny));
                    weights.push_back(w);
                    total += w;
                }
                if (!(total > 0.0)) {
                    return percentile_points(sorted_v, 50.0);
                }
                const double half = 0.5 * total;
                double accum = 0.0;
                for (std::size_t i = 0; i < sorted_v.size(); ++i) {
                    accum += weights[i];
                    if (accum >= half) {
                        return sorted_v[i].d;
                    }
                }
                return sorted_v.back().d;
            };
        std::vector<PointDisp> inside;
        inside.reserve(keypoints.size());
        int keypoints_in_roi = 0;
        for (std::size_t i = 0; i < keypoints.size(); ++i) {
            if (!point_in_roi(i)) {
                continue;
            }
            ++keypoints_in_roi;
            if (point_valid[i]) {
                inside.push_back({disp[i], keypoints[i].first,
                                  keypoints[i].second});
            }
        }
        out.keypoints_in_roi = keypoints_in_roi;
        out.valid_points_in_roi = static_cast<int>(inside.size());
        // 2026-12-28 实飞复盘 + 2026-12-29 扩展：严格唯一性+LR 门限下有效点常不足，
        // 或点数够但近端簇不足/紧致度失败。只要严格路径无法产出有效测距，就允许按
        // 更宽松门限重选一次；回退结果必须通过近端簇点数与 IQR 紧致度检查。
        auto make_loose_points = [&]() {
            std::vector<PointDisp> loose;
            loose.reserve(keypoints.size());
            for (std::size_t i = 0; i < keypoints.size(); ++i) {
                if (!point_in_roi(i) || !std::isfinite(disp[i]) ||
                    ratio[i] < cfg.fallback_uniqueness_ratio) {
                    continue;
                }
                if (cfg.lr_tol_px > 0.0 &&
                    (!std::isfinite(lr_best_back[i]) ||
                     std::abs(disp[i] - lr_best_back[i]) >
                         cfg.fallback_lr_tol_px)) {
                    continue;
                }
                loose.push_back({disp[i], keypoints[i].first,
                                 keypoints[i].second});
            }
            return loose;
        };
        auto evaluate_points =
            [&](std::vector<PointDisp>& pts, bool is_fallback,
                double& d_med_out, double& iqr_out, int& cluster_points_out,
                bool& used_cluster_fallback_out,
                StereoRejectReason& reject_out) -> bool {
            d_med_out = 0.0;
            iqr_out = 0.0;
            cluster_points_out = 0;
            used_cluster_fallback_out = false;
            if (static_cast<int>(pts.size()) < effective_min_points) {
                reject_out = StereoRejectReason::kInsufficientPoints;
                return false;
            }
            std::sort(pts.begin(), pts.end(),
                      [](const PointDisp& lhs, const PointDisp& rhs) {
                          return lhs.d < rhs.d;
                      });
            const double d_near = percentile_points(pts, cfg.near_pct);
            std::vector<PointDisp> cluster;
            cluster.reserve(pts.size());
            for (const PointDisp& p : pts) {
                if (p.d >= d_near - cfg.near_tol_px) {
                    cluster.push_back(p);
                }
            }
            if (static_cast<int>(cluster.size()) < effective_min_points) {
                if (is_fallback) {
                    // 回退结果必须形成紧致近端簇，不得退回全体混合背景。
                    reject_out = StereoRejectReason::kInsufficientPoints;
                    return false;
                }
                // 近端簇不足时只允许近距离大框（目标充满 bbox）退回 ROI 内全部
                // 有效点，并以中心加权中位数聚合，显式标记 used_cluster_fallback；
                // 中远距/小框不得绕过近端簇门把前景与背景混合成"有效测距"。
                if (inner_area < kSmallBoxAreaThreshold) {
                    reject_out = StereoRejectReason::kInsufficientPoints;
                    return false;
                }
                cluster = pts;
                used_cluster_fallback_out = true;
            }
            const double candidate_d =
                used_cluster_fallback_out
                    ? weighted_center_median(cluster)
                    : percentile_points(cluster, 50.0);
            if (!(candidate_d > 0.0)) {
                reject_out = StereoRejectReason::kInvalidDisparity;
                return false;
            }
            const double candidate_iqr =
                percentile_points(cluster, 75.0) -
                percentile_points(cluster, 25.0);
            if (is_fallback && candidate_iqr > cfg.fallback_max_iqr_px) {
                reject_out = StereoRejectReason::kInsufficientPoints;
                return false;
            }
            d_med_out = candidate_d;
            iqr_out = candidate_iqr;
            cluster_points_out = static_cast<int>(cluster.size());
            reject_out = StereoRejectReason::kNone;
            return true;
        };

        bool fallback_used = false;
        double d_med = 0.0;
        double iqr = 0.0;
        int cluster_points = 0;
        bool used_cluster_fallback = false;
        StereoRejectReason reject_reason = StereoRejectReason::kInsufficientPoints;
        bool accepted =
            evaluate_points(inside, false, d_med, iqr, cluster_points,
                            used_cluster_fallback, reject_reason);
        if (!accepted && cfg.low_texture_fallback_enabled) {
            std::vector<PointDisp> loose = make_loose_points();
            if (static_cast<int>(loose.size()) >= effective_min_points) {
                inside = std::move(loose);
                fallback_used = true;
                out.valid_points_in_roi = static_cast<int>(inside.size());
                accepted = evaluate_points(inside, true, d_med, iqr,
                                           cluster_points,
                                           used_cluster_fallback,
                                           reject_reason);
            }
        }
        if (!accepted) {
            out.reject_reason = reject_reason;
            continue;
        }
        const double z_raw = fxb / d_med;
        const double u = 0.5 * (static_cast<double>(x1) + static_cast<double>(x2));
        const double v = 0.5 * (static_cast<double>(y1c) + static_cast<double>(y2c));
        const double x_raw = (u - cx) * z_raw / fx;
        const double y_raw = (v - cy) * z_raw / fy;
        out.raw_z_m = z_raw;
        out.used_fallback = fallback_used;
        out.used_cluster_fallback = used_cluster_fallback;

        // 时序滤波：track_id 隔离（换轨清窗）→ 跳变确认野值门控 → 滑窗中值 → EMA；
        // 按时长/帧距过期清理，防跨架次或旧目标残影污染新目标。
        double z = z_raw;
        bool outlier_held = false;
        if (cfg.smooth_alpha > 0.0 || cfg.median_window > 1) {
            const auto is_track_expired = [&](const Impl::TemporalTrack& entry) {
                if (cfg.ema_max_age_ms > 0 &&
                    (t_total0 - entry.updated_at) >
                        std::chrono::milliseconds(cfg.ema_max_age_ms)) {
                    return true;
                }
                if (cfg.ema_max_frame_gap > 0 &&
                    impl_->processed_frames > entry.frame_index &&
                    (impl_->processed_frames - entry.frame_index) >
                        static_cast<std::uint64_t>(cfg.ema_max_frame_gap)) {
                    return true;
                }
                return false;
            };
            impl_->temporal_tracks.erase(
                std::remove_if(impl_->temporal_tracks.begin(),
                               impl_->temporal_tracks.end(), is_track_expired),
                impl_->temporal_tracks.end());

            const double raw_cx = static_cast<double>(boxes[bi].bbox_x) +
                                  0.5 * static_cast<double>(boxes[bi].bbox_w);
            const double raw_cy = static_cast<double>(boxes[bi].bbox_y) +
                                  0.5 * static_cast<double>(boxes[bi].bbox_h);
            const std::uint32_t cls = boxes[bi].class_id;
            const std::uint32_t tid = boxes[bi].track_id;
            const bool single_box = boxes.size() == 1U;

            // 单框帧（生产主目标模式恒为单框）：先删除不同 track_id 的旧轨迹状态。
            // 这一步发生在查找之前，保证换轨后旧中值窗/EMA 不会残留或回用；
            // 多框帧（旧 Top-K 兼容）只在同帧内各自认领，不互相清除。
            bool switched_in = false;
            if (single_box) {
                for (auto it = impl_->temporal_tracks.begin();
                     it != impl_->temporal_tracks.end();) {
                    if (it->class_id == cls && it->track_id != tid) {
                        switched_in = true;
                        it = impl_->temporal_tracks.erase(it);
                    } else {
                        ++it;
                    }
                }
            }

            auto append_to_window = [&](Impl::TemporalTrack& track, double value) {
                track.raw_window.push_back(value);
                while (static_cast<int>(track.raw_window.size()) >
                       cfg.median_window) {
                    track.raw_window.pop_front();
                }
            };
            auto accept_value = [&](Impl::TemporalTrack& track,
                                    double value) -> double {
                append_to_window(track, value);
                double z_med = value;
                if (cfg.median_window >= 3 && track.raw_window.size() >= 3U) {
                    z_med = WindowMedian(track.raw_window);
                }
                double z_out = z_med;
                if (cfg.smooth_alpha > 0.0) {
                    z_out = cfg.smooth_alpha * z_med +
                            (1.0 - cfg.smooth_alpha) * track.ema_value;
                }
                track.ema_value = z_out;
                return z_out;
            };
            // 待确认队列：相邻帧差 <= max(0.10m, 40%) 视为同一新水平；已确定方向后
            // 同向连续演进（真实快速位移/持续机动）也允许累计，反向/跳回则重新计数。
            // 单/双帧尖峰最多累计 1~2 帧，无法达到 kTemporalConfirmFrames=3。
            auto append_pending = [&](std::deque<double>& pending, int& direction,
                                      double value,
                                      bool use_reference_direction,
                                      double reference) {
                if (pending.empty()) {
                    pending.push_back(value);
                    direction =
                        use_reference_direction
                            ? (value > reference ? 1
                                                 : (value < reference ? -1 : 0))
                            : 0;
                    return;
                }
                const double prev = pending.back();
                const double diff = value - prev;
                const double adjacent_limit =
                    std::max(kTemporalPendingAdjacentAbsFloorM,
                             kTemporalPendingAdjacentRelLimit *
                                 std::max(prev, 1e-6));
                const bool adjacent = std::fabs(diff) <= adjacent_limit;
                const int step_dir =
                    diff > 0.0 ? 1 : (diff < 0.0 ? -1 : 0);
                const bool same_direction =
                    direction != 0 && step_dir == direction;
                if (adjacent || same_direction) {
                    pending.push_back(value);
                    if (direction == 0 && step_dir != 0) {
                        direction = step_dir;
                    }
                } else {
                    pending.clear();
                    pending.push_back(value);
                    direction =
                        use_reference_direction
                            ? (value > reference ? 1
                                                 : (value < reference ? -1 : 0))
                            : 0;
                }
            };
            auto fill_unconfirmed_diagnostics = [&]() {
                out.disparity_px = d_med;
                out.iqr_px = iqr;
                out.cluster_points = cluster_points;
                out.center_x_rect = u;
                out.center_y_rect = v;
                out.reject_reason = StereoRejectReason::kTemporalUnconfirmed;
            };

            Impl::TemporalTrack* matched = nullptr;
            double best_dist = std::numeric_limits<double>::infinity();
            for (auto& track : impl_->temporal_tracks) {
                if (track.class_id != cls ||
                    track.last_claimed_frame == impl_->processed_frames) {
                    continue;
                }
                if (tid != 0U) {
                    // 有 OC-SORT 编号：只认同一 track_id，绝不靠中心距离跨轨关联。
                    if (track.track_id == tid) {
                        matched = &track;
                        break;
                    }
                    continue;
                }
                // track_id==0（旧 Top-K/未跟踪兼容）：只与同样未跟踪的槽按位置关联。
                if (track.track_id != 0U) {
                    continue;
                }
                if (cfg.temporal_assoc_radius_px > 0.0) {
                    const double dist =
                        std::hypot(raw_cx - track.cx, raw_cy - track.cy);
                    if (dist <= cfg.temporal_assoc_radius_px && dist < best_dist) {
                        best_dist = dist;
                        matched = &track;
                    }
                } else {
                    const int gx = static_cast<int>(raw_cx) / 40;
                    const int gy = static_cast<int>(raw_cy) / 40;
                    const int tx = static_cast<int>(track.cx) / 40;
                    const int ty = static_cast<int>(track.cy) / 40;
                    if (gx == tx && gy == ty) {
                        matched = &track;
                        break;
                    }
                }
            }

            if (matched == nullptr) {
                if (impl_->temporal_tracks.size() >= 64U) {
                    auto oldest = std::min_element(
                        impl_->temporal_tracks.begin(),
                        impl_->temporal_tracks.end(),
                        [](const Impl::TemporalTrack& a,
                           const Impl::TemporalTrack& b) {
                            return a.frame_index < b.frame_index;
                        });
                    impl_->temporal_tracks.erase(oldest);
                }
                Impl::TemporalTrack entry;
                entry.class_id = cls;
                entry.track_id = tid;
                entry.cx = raw_cx;
                entry.cy = raw_cy;
                entry.updated_at = t_total0;
                entry.frame_index = impl_->processed_frames;
                entry.last_claimed_frame = impl_->processed_frames;
                // 主目标单框链路的带 track_id 新轨（首次捕获或换轨）必须连续 3 帧
                // 同轨一致才确认，不能用旧轨深度或单帧/双帧野值初始化；
                // track_id==0 或多框 Top-K 的旧兼容模式保持首帧立即有效。
                const bool require_confirmation =
                    cfg.median_window > 1 &&
                    (switched_in || (tid != 0U && single_box));
                if (require_confirmation) {
                    entry.confirmed = false;
                    entry.ema_value = 0.0;
                    entry.pending_values.push_back(z_raw);
                    entry.pending_direction = 0;
                    impl_->temporal_tracks.push_back(std::move(entry));
                    fill_unconfirmed_diagnostics();
                    continue;
                }
                entry.confirmed = true;
                entry.ema_value = z_raw;
                entry.raw_window.push_back(z_raw);
                impl_->temporal_tracks.push_back(std::move(entry));
                z = z_raw;
            } else {
                matched->cx = raw_cx;
                matched->cy = raw_cy;
                matched->updated_at = t_total0;
                matched->frame_index = impl_->processed_frames;
                matched->last_claimed_frame = impl_->processed_frames;
                if (!matched->confirmed) {
                    // 新轨确认期：连续同轨样本相互一致/同向演进满 3 帧才初始化中值窗。
                    append_pending(matched->pending_values,
                                   matched->pending_direction, z_raw, false, 0.0);
                    if (matched->pending_values.size() <
                        kTemporalConfirmFrames) {
                        fill_unconfirmed_diagnostics();
                        continue;
                    }
                    matched->raw_window.clear();
                    for (double value : matched->pending_values) {
                        append_to_window(*matched, value);
                    }
                    matched->pending_values.clear();
                    matched->pending_direction = 0;
                    matched->confirmed = true;
                    const double z_med = WindowMedian(matched->raw_window);
                    matched->ema_value = z_med;
                    z = z_med;
                } else {
                    if (cfg.median_window <= 1) {
                        // 仅 EMA 模式（中值窗关闭，旧单测/兼容配置）：不做跳变挂起，
                        // 保持既有“逐帧 EMA”语义；野值门控只在开启中值窗时生效。
                        matched->pending_values.clear();
                        matched->pending_direction = 0;
                        z = accept_value(*matched, z_raw);
                    } else {
                        // 已确认轨道：以当前中值窗参考值判断是否离谱跳变（不用
                        // 滞后于原始测量的 EMA 输出作参考，避免真实机动收敛时被
                        // 反复挂起）。
                        const double reference =
                            WindowReference(matched->raw_window);
                        const double allowed_step =
                            std::max(kTemporalJumpAbsFloorM,
                                     kTemporalJumpRelLimit * reference);
                        if (std::fabs(z_raw - reference) <= allowed_step) {
                            matched->pending_values.clear();
                            matched->pending_direction = 0;
                            z = accept_value(*matched, z_raw);
                        } else {
                            append_pending(matched->pending_values,
                                           matched->pending_direction, z_raw,
                                           true, reference);
                            if (matched->pending_values.size() >=
                                kTemporalConfirmFrames) {
                                // 连续 3 帧同向/一致的跳变 = 真实机动：把确认样本
                                // 写入中值窗并由 EMA 平滑跟上（alpha=0 直接取新中值）。
                                for (double value : matched->pending_values) {
                                    append_to_window(*matched, value);
                                }
                                matched->pending_values.clear();
                                matched->pending_direction = 0;
                                double z_med = z_raw;
                                if (cfg.median_window >= 3 &&
                                    matched->raw_window.size() >= 3U) {
                                    z_med = WindowMedian(matched->raw_window);
                                }
                                if (cfg.smooth_alpha > 0.0) {
                                    z = cfg.smooth_alpha * z_med +
                                        (1.0 - cfg.smooth_alpha) *
                                            matched->ema_value;
                                } else {
                                    z = z_med;
                                }
                                matched->ema_value = z;
                            } else {
                                // 确认期内保持上一稳定估计，本次原始值仅进
                                // raw_z_m/视差诊断。
                                z = matched->ema_value;
                                outlier_held = true;
                            }
                        }
                    }
                }
            }
        }
        out.temporal_outlier_held = outlier_held;
        const double scale = z_raw > 0.0 ? z / z_raw : 1.0;
        const double x = x_raw * scale;
        const double y = y_raw * scale;

        out.available = true;
        out.clipped = d_med >= cfg.disp_max_px - 2.0;
        out.z_m = z;
        out.x_m = x;
        out.y_m = y;
        out.euclid_m = std::sqrt(x * x + y * y + z * z);
        out.disparity_px = d_med;
        out.iqr_px = iqr;
        out.cluster_points = cluster_points;
        out.center_x_rect = u;
        out.center_y_rect = v;
        ++impl_->available_count;
        if (out.clipped) {
            ++impl_->clipped_count;
        }
    }

    const auto t_total1 = std::chrono::steady_clock::now();
    impl_->last_total_ms =
        std::chrono::duration<double, std::milli>(t_total1 - t_total0).count();
    if (collect) {
        impl_->stage_aggregate.Add(std::chrono::duration<double, std::milli>(
            t_total1 - t_agg0).count());
    }
    return results;
}

}  // namespace drone::perception
