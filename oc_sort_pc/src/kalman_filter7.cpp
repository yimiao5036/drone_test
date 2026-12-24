#include "ocsort_pc/kalman_filter7.h"

#include <algorithm>
#include <cmath>

namespace ocsort_pc {
namespace {

bool Invert4(const std::array<std::array<double, 4>, 4>& s,
             std::array<std::array<double, 4>, 4>& out) {
    // 高斯-约当消元（4×4，带部分主元）。S 为对称正定矩阵，实际不会奇异；
    // 仍加 1e-9 正则化，避免浮点误差导致求逆失败。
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

void KalmanFilter7::Initiate(const Box& box) {
    x_.fill(0.0);
    const KfMeasurement z = BoxToZ(box);
    x_[0] = z[0];
    x_[1] = z[1];
    x_[2] = z[2];
    x_[3] = z[3];

    // Python KalmanBoxTracker 构造：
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

    history_.clear();
    observed_ = false;
    saved_state_.reset();
}

void KalmanFilter7::Predict() {
    // x' = F x：F 把 x[4]/x[5]/x[6] 分别加到 x[0]/x[1]/x[2]。
    x_[0] += x_[4];
    x_[1] += x_[5];
    x_[2] += x_[6];

    // F P；随后乘 F^T；F = I + E(0,4) + E(1,5) + E(2,6)。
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
    // H = [I4 | 0]。残差 y = z - x[0..3]。
    double y[4]{};
    for (int i = 0; i < 4; ++i) {
        y[i] = z[i] - x_[i];
    }

    // PHT = P * H^T：取 P 的前 4 列。
    double pht[7][4]{};
    for (int i = 0; i < 7; ++i) {
        for (int j = 0; j < 4; ++j) {
            pht[i][j] = p_[i][j];
        }
    }

    // S = H P H^T + R：取 P 左上 4×4 加 R。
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
    // Python freeze() 保存状态与历史；Q/R/F/H 为常量，无需重复保存。
    saved_state_ = SavedState{x_, p_, observed_, history_};
}

void KalmanFilter7::Unfreeze() {
    if (!saved_state_.has_value()) {
        return;
    }

    // 与 Python unfreeze() 一致：保留含当前观测在内的 history 副本，
    // 恢复 freeze 时的状态并去掉那一帧 None，然后用非 None 观测回放虚拟轨迹。
    const std::vector<std::optional<KfMeasurement>> new_history = history_;
    SavedState saved = std::move(*saved_state_);
    saved_state_.reset();
    x_ = saved.x;
    p_ = saved.p;
    observed_ = saved.observed;
    history_ = std::move(saved.history);
    if (!history_.empty()) {
        history_.pop_back();
    }

    std::vector<size_t> observed_indices;
    observed_indices.reserve(new_history.size());
    for (size_t i = 0; i < new_history.size(); ++i) {
        if (new_history[i].has_value()) {
            observed_indices.push_back(i);
        }
    }
    if (observed_indices.size() < 2) {
        return;
    }
    const size_t index1 = observed_indices[observed_indices.size() - 2];
    const size_t index2 = observed_indices.back();
    const size_t time_gap = index2 - index1;
    if (time_gap == 0) {
        return;
    }

    const KfMeasurement& box1 = *new_history[index1];
    const KfMeasurement& box2 = *new_history[index2];
    const double x1 = box1[0];
    const double y1 = box1[1];
    const double s1 = box1[2];
    const double r1 = box1[3];
    const double x2 = box2[0];
    const double y2 = box2[1];
    const double s2 = box2[2];
    const double r2 = box2[3];
    const double w1 = std::sqrt(std::max(s1, kEpsilon) *
                                std::max(r1, kEpsilon));
    const double h1 = std::sqrt(std::max(s1, kEpsilon) /
                                std::max(r1, kEpsilon));
    const double w2 = std::sqrt(std::max(s2, kEpsilon) *
                                std::max(r2, kEpsilon));
    const double h2 = std::sqrt(std::max(s2, kEpsilon) /
                                std::max(r2, kEpsilon));

    const double dx = (x2 - x1) / static_cast<double>(time_gap);
    const double dy = (y2 - y1) / static_cast<double>(time_gap);
    const double dw = (w2 - w1) / static_cast<double>(time_gap);
    const double dh = (h2 - h1) / static_cast<double>(time_gap);
    for (size_t i = 0; i < time_gap; ++i) {
        const double step = static_cast<double>(i + 1);
        const double x = x1 + step * dx;
        const double y = y1 + step * dy;
        const double w = w1 + step * dw;
        const double h = h1 + step * dh;
        const double s = w * h;
        const double r = w / std::max(h, kEpsilon);
        const KfMeasurement virtual_box{x, y, s, r};
        // 这里调用公共 Update：恢复后的 observed_=true，不会再递归 unfreeze。
        Update(virtual_box);
        if (i + 1 != time_gap) {
            Predict();
        }
    }
}

void KalmanFilter7::Update(const KfMeasurement& z) {
    // 与 Python KalmanFilter.update 一致：先记录本次观测（missing 由
    // UpdateMissing 记录 None）。
    history_.push_back(z);
    if (!observed_) {
        Unfreeze();
    }
    observed_ = true;
    ApplyMeasurement(z);
}

void KalmanFilter7::UpdateMissing() {
    history_.emplace_back(std::nullopt);
    if (observed_) {
        Freeze();
    }
    observed_ = false;
}

KfMeasurement BoxToZ(const Box& box) {
    const double w = box.width();
    const double h = box.height();
    return {box.center_x(), box.center_y(), w * h,
            w / (h + kEpsilon)};
}

Box StateToBox(const KfState& x) {
    double s = x[2];
    double r = x[3];
    if (!std::isfinite(s) || s <= kEpsilon) {
        s = kEpsilon;
    }
    if (!std::isfinite(r) || r <= kEpsilon) {
        r = kEpsilon;
    }
    const double w = std::sqrt(s * r);
    const double h = s / w;
    return Box{x[0] - w * 0.5, x[1] - h * 0.5, x[0] + w * 0.5,
               x[1] + h * 0.5};
}

}  // namespace ocsort_pc
