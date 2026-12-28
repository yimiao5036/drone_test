#pragma once

// OC-SORT PC 测试子工程的几何与相似度工具（纯标准库，无第三方依赖）。
//
// 算法与 oc_sort_probe/scripts/ocsort.py 对齐：
//   - IoU/GIoU/DIoU/CIoU 均按官方 association.py 的约定从 [-1,1] 映射到 [0,1]；
//   - ct_dist 需要整批距离归一化，因此只在 SimilarityMatrix 内实现；
//   - 对无效/占位框沿用上游的“宽高先 clamp 到 0”算法，避免改变 GIoU/DIoU
//     在占位框上的数值语义。

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace ocsort_pc {

/// 与 Python 版本一致的数值下限。
inline constexpr double kEpsilon = 1e-6;

struct Box {
    double x1 = 0.0;
    double y1 = 0.0;
    double x2 = 0.0;
    double y2 = 0.0;

    double width() const { return x2 - x1; }
    double height() const { return y2 - y1; }
    double center_x() const { return 0.5 * (x1 + x2); }
    double center_y() const { return 0.5 * (y1 + y2); }
    bool valid() const { return x2 > x1 && y2 > y1; }
};

/// 每帧检测框。字段顺序与主工程 drone::perception::Detection 一致。
struct Detection {
    double x1 = 0.0;
    double y1 = 0.0;
    double x2 = 0.0;
    double y2 = 0.0;
    double conf = 0.0;
    int cls_id = 0;

    Box box() const { return Box{x1, y1, x2, y2}; }
};

inline bool IsFinite(const Detection& detection) {
    return std::isfinite(detection.x1) && std::isfinite(detection.y1) &&
           std::isfinite(detection.x2) && std::isfinite(detection.y2) &&
           std::isfinite(detection.conf);
}

inline bool IsFinite(const Box& box) {
    return std::isfinite(box.x1) && std::isfinite(box.y1) &&
           std::isfinite(box.x2) && std::isfinite(box.y2);
}

/// 关联相似度度量。字符串与 Python 端 asso_func 名称一致。
enum class AssociationMetric {
    kIou,
    kGiou,
    kDiou,
    kCiou,
    kCenterDistance,
};

inline const char* AssociationMetricToString(AssociationMetric metric) {
    switch (metric) {
        case AssociationMetric::kIou:
            return "iou";
        case AssociationMetric::kGiou:
            return "giou";
        case AssociationMetric::kDiou:
            return "diou";
        case AssociationMetric::kCiou:
            return "ciou";
        case AssociationMetric::kCenterDistance:
            return "ct_dist";
    }
    return "iou";
}

inline AssociationMetric ParseAssociationMetric(const std::string& text) {
    if (text == "iou") {
        return AssociationMetric::kIou;
    }
    if (text == "giou") {
        return AssociationMetric::kGiou;
    }
    if (text == "diou") {
        return AssociationMetric::kDiou;
    }
    if (text == "ciou") {
        return AssociationMetric::kCiou;
    }
    if (text == "ct_dist") {
        return AssociationMetric::kCenterDistance;
    }
    throw std::invalid_argument(
        "不支持的 asso_func: " + text + "（可选 iou/giou/diou/ciou/ct_dist）");
}

namespace detail {

struct BoxOverlap {
    double inter = 0.0;
    double area_a = 0.0;
    double area_b = 0.0;
    double union_area = 0.0;
};

inline BoxOverlap ComputeOverlap(const Box& a, const Box& b) {
    const double w =
        std::max(0.0, std::min(a.x2, b.x2) - std::max(a.x1, b.x1));
    const double h =
        std::max(0.0, std::min(a.y2, b.y2) - std::max(a.y1, b.y1));
    BoxOverlap overlap;
    overlap.inter = w * h;
    overlap.area_a =
        std::max(0.0, a.x2 - a.x1) * std::max(0.0, a.y2 - a.y1);
    overlap.area_b =
        std::max(0.0, b.x2 - b.x1) * std::max(0.0, b.y2 - b.y1);
    overlap.union_area =
        overlap.area_a + overlap.area_b - overlap.inter;
    return overlap;
}

inline double SafeIou(const BoxOverlap& overlap) {
    return overlap.union_area > kEpsilon
               ? overlap.inter / std::max(overlap.union_area, kEpsilon)
               : 0.0;
}

inline double NormalizeSignedSimilarity(double value) {
    return std::max(0.0, std::min(1.0, 0.5 * (value + 1.0)));
}

}  // namespace detail

inline double Iou(const Box& a, const Box& b) {
    return detail::SafeIou(detail::ComputeOverlap(a, b));
}

inline double Giou(const Box& a, const Box& b) {
    const detail::BoxOverlap overlap = detail::ComputeOverlap(a, b);
    const double iou = detail::SafeIou(overlap);
    const double enclose_w =
        std::max(0.0,
                 std::max(a.x2, b.x2) - std::min(a.x1, b.x1));
    const double enclose_h =
        std::max(0.0,
                 std::max(a.y2, b.y2) - std::min(a.y1, b.y1));
    const double enclose_area = enclose_w * enclose_h;
    const double giou =
        enclose_area > kEpsilon
            ? iou -
                  (enclose_area - overlap.union_area) /
                      std::max(enclose_area, kEpsilon)
            : 0.0;
    // 与 Python 端一致：结果为 (giou + 1) / 2，再钳制到 [0,1] 兼容数值误差。
    return detail::NormalizeSignedSimilarity(giou);
}

inline double Diou(const Box& a, const Box& b) {
    const detail::BoxOverlap overlap = detail::ComputeOverlap(a, b);
    const double iou = detail::SafeIou(overlap);
    const double center_dx = a.center_x() - b.center_x();
    const double center_dy = a.center_y() - b.center_y();
    const double inner_diag =
        center_dx * center_dx + center_dy * center_dy;
    const double outer_w =
        std::max(a.x2, b.x2) - std::min(a.x1, b.x1);
    const double outer_h =
        std::max(a.y2, b.y2) - std::min(a.y1, b.y1);
    const double outer_diag = outer_w * outer_w + outer_h * outer_h;
    const double center_ratio =
        outer_diag > kEpsilon
            ? inner_diag / std::max(outer_diag, kEpsilon)
            : 0.0;
    return detail::NormalizeSignedSimilarity(iou - center_ratio);
}

inline double Ciou(const Box& a, const Box& b) {
    const detail::BoxOverlap overlap = detail::ComputeOverlap(a, b);
    const double iou = detail::SafeIou(overlap);
    const double center_dx = a.center_x() - b.center_x();
    const double center_dy = a.center_y() - b.center_y();
    const double inner_diag =
        center_dx * center_dx + center_dy * center_dy;
    const double outer_w =
        std::max(a.x2, b.x2) - std::min(a.x1, b.x1);
    const double outer_h =
        std::max(a.y2, b.y2) - std::min(a.y1, b.y1);
    const double outer_diag = outer_w * outer_w + outer_h * outer_h;
    const double center_ratio =
        outer_diag > kEpsilon
            ? inner_diag / std::max(outer_diag, kEpsilon)
            : 0.0;

    const double w1 = a.x2 - a.x1;
    const double w2 = b.x2 - b.x1;
    const double h1 = std::max(a.y2 - a.y1 + 1.0, kEpsilon);
    const double h2 = std::max(b.y2 - b.y1 + 1.0, kEpsilon);
    const double arctan_diff =
        std::atan(w2 / h2) - std::atan(w1 / h1);
    constexpr double kPi = 3.14159265358979323846;
    const double v =
        (4.0 / (kPi * kPi)) * arctan_diff * arctan_diff;
    const double s = 1.0 - iou;
    const double alpha =
        s + v > kEpsilon ? v / std::max(s + v, kEpsilon) : 0.0;
    const double ciou = iou - center_ratio - alpha * v;
    return detail::NormalizeSignedSimilarity(ciou);
}

inline double CenterDistance(const Box& a, const Box& b) {
    return std::hypot(a.center_x() - b.center_x(),
                      a.center_y() - b.center_y());
}

inline double SignedSimilarity(AssociationMetric metric, const Box& a,
                               const Box& b) {
    switch (metric) {
        case AssociationMetric::kIou:
            return Iou(a, b);
        case AssociationMetric::kGiou:
            return Giou(a, b);
        case AssociationMetric::kDiou:
            return Diou(a, b);
        case AssociationMetric::kCiou:
            return Ciou(a, b);
        case AssociationMetric::kCenterDistance:
            // 中心距离必须在整批矩阵上归一化，使用 SimilarityMatrix。
            return 0.0;
    }
    return 0.0;
}

/// 两组框的逐对相似度矩阵（行=第一组，列=第二组）。
inline std::vector<std::vector<double>> SimilarityMatrix(
    AssociationMetric metric, const std::vector<Box>& first,
    const std::vector<Box>& second) {
    const size_t rows = first.size();
    const size_t cols = second.size();
    std::vector<std::vector<double>> similarity(
        rows, std::vector<double>(cols, 0.0));
    if (metric != AssociationMetric::kCenterDistance) {
        for (size_t i = 0; i < rows; ++i) {
            for (size_t j = 0; j < cols; ++j) {
                similarity[i][j] = SignedSimilarity(metric, first[i], second[j]);
            }
        }
        return similarity;
    }

    // ct_dist 与 Python 端一致：按整批最大中心距离归一化。
    double max_distance = 0.0;
    for (size_t i = 0; i < rows; ++i) {
        for (size_t j = 0; j < cols; ++j) {
            similarity[i][j] = CenterDistance(first[i], second[j]);
            max_distance = std::max(max_distance, similarity[i][j]);
        }
    }
    if (max_distance <= kEpsilon) {
        for (auto& row : similarity) {
            std::fill(row.begin(), row.end(), 1.0);
        }
        return similarity;
    }
    for (auto& row : similarity) {
        for (double& value : row) {
            value = 1.0 - value / max_distance;
        }
    }
    return similarity;
}

}  // namespace ocsort_pc
