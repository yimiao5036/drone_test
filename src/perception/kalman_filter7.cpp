#include "perception/kalman_filter7.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace drone::perception {
namespace {

/// 位置新息协方差行列式下限，低于该值视为不可逆（保守返回 +inf 拒收）。
constexpr double kMinInnovationCovarianceDet = 1e-12;

bool Invert4(const std::array<std::array<double, 4>, 4>& s,
             std::array<std::array<double, 4>, 4>& out) {
    // 高斯-约当消元（4×4，带部分主元）。S 为对称正定矩阵，加 1e-9 正则化防奇异。
    double a[4][8]{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            a[i][j] = s[i][j];
        }
        a[i][i] += 1e-9;
        a[i][i + 4] = 1.0;
    }
    for (int col = 0; col < 4; ++col) {
        int pivot = col;
        for (int row = col + 1; row < 4; ++row) {
            if (std::fabs(a[row][col]) > std::fabs(a[pivot][col])) {
                pivot = row;
            }
        }
        if (std::fabs(a[pivot][col]) < 1e-12) {
            return false;
        }
        if (pivot != col) {
            for (int j = 0; j < 8; ++j) {
                std::swap(a[pivot][j], a[col][j]);
            }
        }
        const double inv_pivot = 1.0 / a[col][col];
        for (int j = 0; j < 8; ++j) {
            a[col][j] *= inv_pivot;
        }
        for (int row = 0; row < 4; ++row) {
            if (row == col) {
                continue;
            }
            const double factor = a[row][col];
            if (factor == 0.0) {
                continue;
            }
            for (int j = 0; j < 8; ++j) {
                a[row][j] -= factor * a[col][j];
            }
        }
    }
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            out[i][j] = a[i][j + 4];
        }
    }
    return true;
}

}  // namespace

KalmanFilter7::KalmanFilter7() {
    x_.fill(0.0);
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            p_[i][j] = (i == j) ? 1.0 : 0.0;
            q_[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            r_[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
}

void KalmanFilter7::Initiate(const OcSortBox& box) {
    x_.fill(0.0);
    const KfMeasurement z = BoxToZ(box);
    x_[0] = z[0];
    x_[1] = z[1];
    x_[2] = z[2];
    x_[3] = z[3];

    // 与官方 OC-SORT KalmanBoxTracker 构造一致：
    //   R[2:,2:] *= 10；P[4:,4:] *= 1000；P *= 10；
    //   Q[-1,-1] *= 0.01；Q[4:,4:] *= 0.01。
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            p_[i][j] = 0.0;
            q_[i][j] = (i == j) ? 1.0 : 0.0;
        }
        p_[i][i] = (i >= 4) ? 10000.0 : 10.0;
    }
    q_[4][4] = 0.01;
    q_[5][5] = 0.01;
    q_[6][6] = 0.0001;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            r_[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    r_[2][2] = 10.0;
    r_[3][3] = 10.0;

    observed_ = false;
    last_observed_.reset();
    steps_since_last_observed_ = 0;
    saved_state_.reset();
}

void KalmanFilter7::Predict() {
    // x' = F x：F 把 x[4]/x[5]/x[6] 分别加到 x[0]/x[1]/x[2]。
    x_[0] += x_[4];
    x_[1] += x_[5];
    x_[2] += x_[6];

    // F P F^T + Q；F = I + E(0,4) + E(1,5) + E(2,6)。
    Matrix7 fp{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            fp[i][j] = p_[i][j];
            if (i < 3) {
                fp[i][j] += p_[i + 4][j];
            }
        }
    }
    Matrix7 next{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            double value = fp[i][j];
            if (j < 3) {
                value += fp[i][j + 4];
            }
            next[i][j] = value + q_[i][j];
        }
    }
    p_ = next;
}

void KalmanFilter7::ApplyMeasurement(const KfMeasurement& z) {
    // H = [I4 | 0]，残差 y = z - x[0..3]。
    double y[4]{};
    for (int i = 0; i < 4; ++i) {
        y[i] = z[i] - x_[i];
    }

    // PHT = P * H^T（P 的前 4 列）。
    double pht[7][4]{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 4; ++j) {
            pht[i][j] = p_[i][j];
        }
    }

    // S = H P H^T + R。
    Matrix4 s{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            s[i][j] = p_[i][j] + r_[i][j];
        }
    }

    Matrix4 si{};
    if (!Invert4(s, si)) {
        return;  // 极端数值下放弃本帧观测更新，保留预测状态。
    }

    // K = PHT * S^-1（7×4）。
    double k[7][4]{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 4; ++j) {
            double value = 0.0;
            for (int m = 0; m < 4; ++m) {
                value += pht[i][m] * si[m][j];
            }
            k[i][j] = value;
        }
    }

    // x += K y。
    for (int i = 0; i < 7; ++i) {
        double value = 0.0;
        for (int j = 0; j < 4; ++j) {
            value += k[i][j] * y[j];
        }
        x_[i] += value;
    }

    // P = (I - K H) P (I - K H)^T + K R K^T（Joseph 形式）。
    Matrix7 i_kh{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            i_kh[i][j] =
                (i == j ? 1.0 : 0.0) - (j < 4 ? k[i][j] : 0.0);
        }
    }
    Matrix7 tmp{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            double value = 0.0;
            for (int m = 0; m < 7; ++m) {
                value += i_kh[i][m] * p_[m][j];
            }
            tmp[i][j] = value;
        }
    }
    Matrix7 next{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            double value = 0.0;
            for (int m = 0; m < 7; ++m) {
                value += tmp[i][m] * i_kh[j][m];
            }
            next[i][j] = value;
        }
    }

    // K R K^T。
    Matrix7 krk{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            double value = 0.0;
            for (int a = 0; a < 4; ++a) {
                for (int b = 0; b < 4; ++b) {
                    value += k[i][a] * r_[a][b] * k[j][b];
                }
            }
            krk[i][j] = value;
        }
    }
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 7; ++j) {
            p_[i][j] = next[i][j] + krk[i][j];
        }
    }
}

void KalmanFilter7::Freeze() {
    // 常量内存保存冻结状态与最近实测观测，替代无界 history 向量拷贝。
    saved_state_ = SavedState{x_, p_, observed_, last_observed_};
}

bool KalmanFilter7::Unfreeze(const KfMeasurement& current_z) {
    if (!saved_state_.has_value()) {
        return false;
    }

    SavedState saved = std::move(*saved_state_);
    saved_state_.reset();
    x_ = saved.x;
    p_ = saved.p;
    observed_ = saved.observed;
    last_observed_ = saved.last_observed;

    // 缺失前必须存在上次实测观测且间隔步数 >= 1 才回放 ORU 虚拟轨迹。
    const std::size_t time_gap = steps_since_last_observed_;
    if (!saved.last_observed.has_value() || time_gap == 0) {
        return false;
    }

    const KfMeasurement& box1 = *saved.last_observed;
    const KfMeasurement& box2 = current_z;
    const double x1 = box1[0];
    const double y1 = box1[1];
    const double s1 = box1[2];
    const double r1 = box1[3];
    const double x2 = box2[0];
    const double y2 = box2[1];
    const double s2 = box2[2];
    const double r2 = box2[3];
    const double w1 = std::sqrt(std::max(s1, kOcSortEpsilon) *
                                std::max(r1, kOcSortEpsilon));
    const double h1 = std::sqrt(std::max(s1, kOcSortEpsilon) /
                                std::max(r1, kOcSortEpsilon));
    const double w2 = std::sqrt(std::max(s2, kOcSortEpsilon) *
                                std::max(r2, kOcSortEpsilon));
    const double h2 = std::sqrt(std::max(s2, kOcSortEpsilon) /
                                std::max(r2, kOcSortEpsilon));

    const double dx = (x2 - x1) / static_cast<double>(time_gap);
    const double dy = (y2 - y1) / static_cast<double>(time_gap);
    const double dw = (w2 - w1) / static_cast<double>(time_gap);
    const double dh = (h2 - h1) / static_cast<double>(time_gap);
    for (std::size_t i = 0; i < time_gap; ++i) {
        const double step = static_cast<double>(i + 1);
        const double x = x1 + step * dx;
        const double y = y1 + step * dy;
        const double w = w1 + step * dw;
        const double h = h1 + step * dh;
        const double s = w * h;
        const double r = w / std::max(h, kOcSortEpsilon);
        const KfMeasurement virtual_box{x, y, s, r};
        ApplyMeasurement(virtual_box);
        if (i + 1 != time_gap) {
            Predict();
        }
    }
    // 回放末步的 virtual_box 与 current_z 重合，当前实测已在此处应用一次；
    // 返回 true 让 Update 跳过末尾的重复 ApplyMeasurement。
    return true;
}

void KalmanFilter7::Update(const KfMeasurement& z) {
    if (last_observed_.has_value()) {
        ++steps_since_last_observed_;
    }
    bool measurement_applied = false;
    if (!observed_) {
        // 失联恢复：回放已应用当前实测时，Update 不得再次更新；
        // 无冻结快照、无上次实测或 gap==0 时 Unfreeze 返回 false，仍走常规单次更新。
        measurement_applied = Unfreeze(z);
    }
    observed_ = true;
    last_observed_ = z;
    steps_since_last_observed_ = 0;
    if (!measurement_applied) {
        ApplyMeasurement(z);
    }
}

void KalmanFilter7::UpdateMissing() {
    if (last_observed_.has_value()) {
        ++steps_since_last_observed_;
    }
    if (observed_) {
        Freeze();
    }
    observed_ = false;
}

double KalmanFilter7::CenterInnovationMahalanobisSquared(
    const OcSortBox& measurement_box, double extra_center_variance) const {
    if (!IsFinite(measurement_box) || !measurement_box.valid() ||
        !std::isfinite(extra_center_variance) ||
        extra_center_variance < 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    const KfMeasurement z = BoxToZ(measurement_box);
    const double innovation_x = z[0] - x_[0];
    const double innovation_y = z[1] - x_[1];

    // 位置新息协方差 S_pos = H P H^T + R 的前 2×2 子块，再叠加额外中心噪声方差。
    const double s_xx = p_[0][0] + r_[0][0] + extra_center_variance;
    const double s_xy = p_[0][1] + r_[0][1];
    const double s_yy = p_[1][1] + r_[1][1] + extra_center_variance;
    const double determinant = s_xx * s_yy - s_xy * s_xy;
    if (!std::isfinite(determinant) ||
        determinant <= kMinInnovationCovarianceDet) {
        return std::numeric_limits<double>::infinity();
    }
    const double mahalanobis_sq =
        (s_yy * innovation_x * innovation_x -
         2.0 * s_xy * innovation_x * innovation_y +
         s_xx * innovation_y * innovation_y) /
        determinant;
    if (!std::isfinite(mahalanobis_sq)) {
        return std::numeric_limits<double>::infinity();
    }
    // 数值误差可能产生极小负值，按 0 处理；其余保持解析结果。
    return std::max(0.0, mahalanobis_sq);
}

KfMeasurement BoxToZ(const OcSortBox& box) {
    const double w = box.width();
    const double h = box.height();
    return {box.center_x(), box.center_y(), w * h,
            w / (h + kOcSortEpsilon)};
}

OcSortBox StateToBox(const KfState& x) {
    double s = x[2];
    double r = x[3];
    if (!std::isfinite(s) || s <= kOcSortEpsilon) {
        s = kOcSortEpsilon;
    }
    if (!std::isfinite(r) || r <= kOcSortEpsilon) {
        r = kOcSortEpsilon;
    }
    const double w = std::sqrt(s * r);
    const double h = s / w;
    return OcSortBox{x[0] - w * 0.5, x[1] - h * 0.5, x[0] + w * 0.5,
                     x[1] + h * 0.5};
}

}  // namespace drone::perception
