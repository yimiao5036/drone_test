#pragma once

// =============================================================================
// kalman_filter7.h —— OC-SORT 7 维恒定速度卡尔曼滤波器（含 ORU）
//
// 自 oc_sort_pc/include/ocsort_pc/kalman_filter7.h 移植至主工程，并针对机载
// 长时运行加固为 O(1) 常量内存：
//   - 状态 x = [cx, cy, s, r, vx, vy, vs]，观测 z = [cx, cy, s, r]；
//   - Joseph 形式协方差更新保证数值正定；
//   - 失联 Freeze() 仅保存冻结快照与最近实测观测，重连 Unfreeze() 按精确间隔步数
//     回放虚拟轨迹（ORU），数学语义与完整 history 列表逐位等价，避免长飞内存增长。
// =============================================================================

#include <array>
#include <cstddef>
#include <optional>

#include "perception/ocsort_geometry.h"

namespace drone::perception {

using KfState = std::array<double, 7>;
using KfMeasurement = std::array<double, 4>;

class KalmanFilter7 {
public:
    KalmanFilter7();

    /// 用首次观测初始化滤波状态与 P/Q/R。
    void Initiate(const OcSortBox& box);

    /// x = F x；P = F P F^T + Q。
    void Predict();

    /// 有观测更新；失联恢复时自动触发 ORU unfreeze 虚拟轨迹回放，当前实测只应用一次。
    /// 返回 false 表示测量未应用（非有限测量或新息协方差求逆失败/结果非有限），
    /// 此时状态、协方差、观测记账与 ORU 冻结快照均保持调用前不变。
    bool Update(const KfMeasurement& z);

    /// 本帧无观测：推进缺失步数，首次缺失时 Freeze 保存状态。
    void UpdateMissing();

    /// 预测中心位置新息的 2 维马氏距离平方：
    ///   y = [z_cx - x_cx, z_cy - x_cy]（z 由 measurement_box 计算），
    ///   S = P[0:2,0:2] + R[0:2,0:2] + extra_center_variance * I，
    ///   d² = y^T S^-1 y。
    /// 约定调用前先 Predict() 得到先验状态与协方差；extra_center_variance 用于叠加
    /// 与目标尺度相关的最小中心观测噪声底，避免稳态 R/Q 过小误拒正常检测抖动。
    /// 本方法只读，不修改状态；框非法、输入非有限或协方差奇异时返回 +inf。
    double CenterInnovationMahalanobisSquared(
        const OcSortBox& measurement_box,
        double extra_center_variance = 0.0) const;

    const KfState& State() const { return x_; }
    KfState& MutableState() { return x_; }
    bool Observed() const { return observed_; }

private:
    using Matrix7 = std::array<std::array<double, 7>, 7>;
    using Matrix4 = std::array<std::array<double, 4>, 4>;

    struct SavedState {
        KfState x{};
        Matrix7 p{};
        bool observed = false;
        std::optional<KfMeasurement> last_observed;
    };

    void Freeze();
    /// 回放 ORU 虚拟轨迹；返回 false 表示回放中测量更新失败（调用方需回滚）。
    /// measurement_applied=true 表示 current_z 已由回放末步应用，调用方勿重复更新。
    bool Unfreeze(const KfMeasurement& current_z, bool& measurement_applied);
    /// 返回 false 表示未应用（测量非有限或 S 奇异/结果非有限），状态与协方差不变。
    bool ApplyMeasurement(const KfMeasurement& z);

    KfState x_{};
    Matrix7 p_{};
    Matrix7 q_{};
    Matrix4 r_{};
    bool observed_ = false;
    std::optional<KfMeasurement> last_observed_;
    std::size_t steps_since_last_observed_ = 0;
    std::optional<SavedState> saved_state_;

    /// 单测辅助：构造奇异/非有限协方差以覆盖安全回滚路径（不参与生产逻辑）。
    friend class KalmanFilter7TestHelper;
};

/// [x1, y1, x2, y2] → z = [cx, cy, s, r]。
KfMeasurement BoxToZ(const OcSortBox& box);

/// 状态 → [x1, y1, x2, y2]。
OcSortBox StateToBox(const KfState& x);

}  // namespace drone::perception
