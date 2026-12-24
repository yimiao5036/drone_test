#pragma once

// OC-SORT 的 7 维恒定速度卡尔曼滤波器，带官方 ORU（freeze/unfreeze）。
//
// 状态 x = [cx, cy, s, r, vx, vy, vs]；观测 z = [cx, cy, s, r]：
//   - s = w * h，r = w / h；
//   - 与 Python 端 KalmanFilter 一致，使用 Joseph 形式更新协方差；
//   - 缺失帧调用 UpdateMissing()，首次缺失时 Freeze() 保存状态；
//   - 重新观测时 Update(z) 先 Unfreeze()，用两次观测之间的虚拟轨迹回放
//     Predict/Update，即 OC-SORT 的 Observation-centric Re-Update。
//
// Python 参考：oc_sort_probe/scripts/ocsort.py 中 KalmanFilter/convert_*。

#include <array>
#include <optional>
#include <vector>

#include "ocsort_pc/geometry.h"

namespace ocsort_pc {

using KfState = std::array<double, 7>;
using KfMeasurement = std::array<double, 4>;

class KalmanFilter7 {
public:
    KalmanFilter7();

    /// 用首次观测初始化滤波状态与 P/Q/R（对应 Python KalmanBoxTracker 构造）。
    void Initiate(const Box& box);

    /// x = F x；P = F P F^T + Q。
    void Predict();

    /// 有观测更新。内部按官方语义维护历史并在需要时触发 ORU unfreeze。
    void Update(const KfMeasurement& z);

    /// 本帧无观测：记录 missing、必要时 Freeze，并推进 coasting 状态。
    void UpdateMissing();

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
        std::vector<std::optional<KfMeasurement>> history;
    };

    void Freeze();
    void Unfreeze();
    void ApplyMeasurement(const KfMeasurement& z);

    KfState x_{};
    Matrix7 p_{};
    Matrix7 q_{};
    Matrix4 r_{};
    std::vector<std::optional<KfMeasurement>> history_;
    bool observed_ = false;
    std::optional<SavedState> saved_state_;
};

/// [x1,y1,x2,y2] → z = [cx,cy,s,r]。
KfMeasurement BoxToZ(const Box& box);

/// 状态 → [x1,y1,x2,y2]（对应 Python convert_x_to_bbox）。
Box StateToBox(const KfState& x);

}  // namespace ocsort_pc
