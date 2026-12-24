#pragma once

// =============================================================================
// ocsort_geometry.h —— OC-SORT 几何与关联相似度工具（纯 C++17 标准库）
//
// 自 oc_sort_pc/include/ocsort_pc/geometry.h 移植至主工程：
//   - IoU / GIoU / DIoU / CIoU 均按官方 OC-SORT 约定从 [-1,1] 映射到 [0,1]；
//   - ct_dist 需要整批距离归一化，只在 SimilarityMatrix 内实现；
//   - 零外部依赖，可直接部署于 ARM64 机载端。
// =============================================================================

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace drone::perception {

/// OC-SORT 几何与滤波数值下限。
inline constexpr double kOcSortEpsilon = 1e-6;

/// 图像像素坐标系轴对齐边界框 [x1, y1, x2, y2]。
struct OcSortBox {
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

/// 单帧检测框输入 [x1, y1, x2, y2, conf, cls_id]。
struct OcSortDetection {
    double x1 = 0.0;
    double y1 = 0.0;
    double x2 = 0.0;
    double y2 = 0.0;
    double conf = 0.0;
    int cls_id = 0;

    OcSortBox box() const { return OcSortBox{x1, y1, x2, y2}; }
};

inline bool IsFinite(const OcSortDetection& detection) {
    return std::isfinite(detection.x1) && std::isfinite(detection.y1) &&
           std::isfinite(detection.x2) && std::isfinite(detection.y2) &&
           std::isfinite(detection.conf);
}

inline bool IsFinite(const OcSortBox& box) {
    return std::isfinite(box.x1) && std::isfinite(box.y1) &&
           std::isfinite(box.x2) && std::isfinite(box.y2);
}

/// 关联相似度度量。字符串与官方 OC-SORT asso_func 名称一致。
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
        "不支持的 asso_metric: " + text + "（可选 iou/giou/diou/ciou/ct_dist）");
}

namespace ocsort_detail {

struct BoxOverlap {
    double inter = 0.0;
    double area_a = 0.0;
    double area_b = 0.0;
    double union_area = 0.0;
};

inline BoxOverlap ComputeOverlap(const OcSortBox& a, const OcSortBox& b) {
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
    return overlap.union_area > kOcSortEpsilon
               ? overlap.inter / std::max(overlap.union_area, kOcSortEpsilon)
               : 0.0;
}

inline double NormalizeSignedSimilarity(double value) {
    return std::max(0.0, std::min(1.0, 0.5 * (value + 1.0)));
}

}  // namespace ocsort_detail

inline double ComputeOcSortIou(const OcSortBox& a, const OcSortBox& b) {
    return ocsort_detail::SafeIou(ocsort_detail::ComputeOverlap(a, b));
}

inline double ComputeOcSortGiou(const OcSortBox& a, const OcSortBox& b) {
    const ocsort_detail::BoxOverlap overlap =
        ocsort_detail::ComputeOverlap(a, b);
    const double iou = ocsort_detail::SafeIou(overlap);
    const double enclose_w =
        std::max(0.0, std::max(a.x2, b.x2) - std::min(a.x1, b.x1));
    const double enclose_h =
        std::max(0.0, std::max(a.y2, b.y2) - std::min(a.y1, b.y1));
    const double enclose_area = enclose_w * enclose_h;
    const double giou =
        enclose_area > kOcSortEpsilon
            ? iou - (enclose_area - overlap.union_area) /
                        std::max(enclose_area, kOcSortEpsilon)
            : 0.0;
    return ocsort_detail::NormalizeSignedSimilarity(giou);
}

inline double ComputeOcSortDiou(const OcSortBox& a, const OcSortBox& b) {
    const ocsort_detail::BoxOverlap overlap =
        ocsort_detail::ComputeOverlap(a, b);
    const double iou = ocsort_detail::SafeIou(overlap);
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
        outer_diag > kOcSortEpsilon
            ? inner_diag / std::max(outer_diag, kOcSortEpsilon)
            : 0.0;
    return ocsort_detail::NormalizeSignedSimilarity(iou - center_ratio);
}

inline double ComputeOcSortCiou(const OcSortBox& a, const OcSortBox& b) {
    const ocsort_detail::BoxOverlap overlap =
        ocsort_detail::ComputeOverlap(a, b);
    const double iou = ocsort_detail::SafeIou(overlap);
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
        outer_diag > kOcSortEpsilon
            ? inner_diag / std::max(outer_diag, kOcSortEpsilon)
            : 0.0;

    const double w1 = a.x2 - a.x1;
    const double w2 = b.x2 - b.x1;
    const double h1 = std::max(a.y2 - a.y1 + 1.0, kOcSortEpsilon);
    const double h2 = std::max(b.y2 - b.y1 + 1.0, kOcSortEpsilon);
    const double arctan_diff =
        std::atan(w2 / h2) - std::atan(w1 / h1);
    constexpr double kPi = 3.14159265358979323846;
    const double v =
        (4.0 / (kPi * kPi)) * arctan_diff * arctan_diff;
    const double s = 1.0 - iou;
    const double alpha =
        s + v > kOcSortEpsilon ? v / std::max(s + v, kOcSortEpsilon) : 0.0;
    const double ciou = iou - center_ratio - alpha * v;
    return ocsort_detail::NormalizeSignedSimilarity(ciou);
}

inline double ComputeOcSortCenterDistance(const OcSortBox& a,
                                          const OcSortBox& b) {
    return std::hypot(a.center_x() - b.center_x(),
                      a.center_y() - b.center_y());
}

inline double ComputeOcSortSignedSimilarity(AssociationMetric metric,
                                            const OcSortBox& a,
                                            const OcSortBox& b) {
    switch (metric) {
        case AssociationMetric::kIou:
            return ComputeOcSortIou(a, b);
        case AssociationMetric::kGiou:
            return ComputeOcSortGiou(a, b);
        case AssociationMetric::kDiou:
            return ComputeOcSortDiou(a, b);
        case AssociationMetric::kCiou:
            return ComputeOcSortCiou(a, b);
        case AssociationMetric::kCenterDistance:
            // 中心距离必须在整批矩阵上归一化，使用 ComputeOcSortSimilarityMatrix。
            return 0.0;
    }
    return 0.0;
}

/// 两组框的逐对相似度矩阵（行=第一组，列=第二组）。
inline std::vector<std::vector<double>> ComputeOcSortSimilarityMatrix(
    AssociationMetric metric, const std::vector<OcSortBox>& first,
    const std::vector<OcSortBox>& second) {
    const std::size_t rows = first.size();
    const std::size_t cols = second.size();
    std::vector<std::vector<double>> similarity(
        rows, std::vector<double>(cols, 0.0));
    if (metric != AssociationMetric::kCenterDistance) {
        for (std::size_t i = 0; i < rows; ++i) {
            for (std::size_t j = 0; j < cols; ++j) {
                similarity[i][j] =
                    ComputeOcSortSignedSimilarity(metric, first[i], second[j]);
            }
        }
        return similarity;
    }

    double max_distance = 0.0;
    for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j < cols; ++j) {
            similarity[i][j] =
                ComputeOcSortCenterDistance(first[i], second[j]);
            max_distance = std::max(max_distance, similarity[i][j]);
        }
    }
    if (max_distance <= kOcSortEpsilon) {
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

}  // namespace drone::perception
