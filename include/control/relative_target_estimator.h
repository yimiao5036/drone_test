#pragma once

// =============================================================================
// relative_target_estimator.h —— 视觉目标相对 NED 状态估计器
//
// 2026-12-30 完整重构：把 OC-SORT 平滑像素 LOS 与同帧双目测距融合为一个
// 相对系 6 状态卡尔曼滤波器：
//   x = [p_rel_N, p_rel_E, p_rel_D, v_target_N, v_target_E, v_target_D]
//   p_rel = p_target - p_self（局部 NED 相对位置）
//   p_rel_dot = v_target - v_self
// 本机速度/姿态由 FlightStateSnapshot 作为已知输入与观测时刻姿态对齐来源。
//
// 唯一滤波归属：
//   - 小噪声/正常测量：线性位置测量更新；
//   - 大野值：马氏距离新息门控拒绝，不更新状态、不 reset，继续运动预测；
//   - 持续一致的新水平：连续 N 帧超门且彼此一致，才 reset 重新初始化；
//   - 测距短时缺失：用运动模型 Coast，并在无距离时做保守 LOS-only 方位更新；
//   - 持续缺失/不确定性超限/换轨：Invalid，由控制律冻结或交 S7 退出。
// 控制端不再对 LOS/距离/目标速度做任何 EMA。
// =============================================================================

#include <cstdint>
#include <memory>

#include "common/types.h"
#include "control/tracking_config.h"

namespace drone::control {

/// 相对估计状态（面向控制）：
///   kUninitialized：尚未攒足确认帧
///   kTracking：最近有完整 LOS+range 测量，位置/距离可用于控制
///   kCoasting：已初始化，但最近没有完整测量；用运动模型预测
///   kInvalid：超时/不确定性超限/换轨/输入失效，控制必须冻结或退出
enum class RelativeEstimateState : std::uint8_t {
    kUninitialized = 0,
    kTracking,
    kCoasting,
    kInvalid,
};

/// 相对目标估计输出，所有位置/速度均已预测到 receive_time_ms（当前控制时刻）。
struct RelativeTargetEstimate {
    RelativeEstimateState state = RelativeEstimateState::kUninitialized;
    /// 相对位置/目标速度可用于航向（LOS）与运动预测。
    bool position_valid = false;
    /// 前向距离测量足够新鲜、前向标准差合格，可用于距离 PID/垂直控高。
    bool range_valid = false;
    /// 本拍是否处于运动预测（没有新完整测量）。
    bool is_coasting = false;

    std::uint32_t track_id = 0;
    std::uint64_t frame_sequence = 0;
    /// 最近一次被接受完整测量的采集源时间（毫秒，单调时钟）。
    std::int64_t source_time_ms = 0;
    /// 最近一次被接受测量（完整或 LOS-only）的时间。
    std::int64_t last_update_time_ms = 0;
    /// 最近一次完整 LOS+range 测量被接受（含 reset）的时间。
    std::int64_t last_range_update_time_ms = 0;
    /// 本拍输出时刻，等于 Update 的 now_ms。
    std::int64_t receive_time_ms = 0;
    /// 距最近一次被接受测量/完整测距的年龄（毫秒；无有效值时 -1）。
    std::int64_t measurement_age_ms = -1;
    std::int64_t range_age_ms = -1;

    /// 相对位置（目标 − 本机，局部 NED；输出时刻）。
    double position_n_m = 0.0;
    double position_e_m = 0.0;
    double position_d_m = 0.0;
    /// 目标 NED 速度估计（输出时刻；相对速度由控制律用本机速度相减）。
    double target_velocity_n_mps = 0.0;
    double target_velocity_e_mps = 0.0;
    double target_velocity_d_mps = 0.0;
    bool target_velocity_valid = false;
    /// 轴/位置标准差（输出时刻，来自协方差对角线）。
    double position_std_n_m = 0.0;
    double position_std_e_m = 0.0;
    double position_std_d_m = 0.0;
    double velocity_std_n_mps = 0.0;
    double velocity_std_e_mps = 0.0;
    double velocity_std_d_mps = 0.0;
    /// 输出时刻前向（机体 X 在 NED 的投影）距离及其标准差。
    double forward_range_m = 0.0;
    double forward_range_std_m = 0.0;
    double slant_range_m = 0.0;

    /// 诊断：最近一次门控 NIS、连续拒绝计数、reset 次数、完整/仅方位更新次数。
    double last_nis = 0.0;
    std::uint32_t reject_count = 0;
    std::uint32_t reset_count = 0;
    std::uint32_t accepted_full_count = 0;
    std::uint32_t accepted_bearing_count = 0;
};

/// 相对目标估计器。单线程调用（S7 决策线程）。
class RelativeTargetEstimator {
public:
    RelativeTargetEstimator(TrackingCameraGroupConfig camera,
                            TrackingRelativeEstimatorConfig config);
    ~RelativeTargetEstimator();

    RelativeTargetEstimator(const RelativeTargetEstimator&) = delete;
    RelativeTargetEstimator& operator=(const RelativeTargetEstimator&) = delete;

    /// 每个控制拍调用一次：
    ///   - flight：最新 PX4 姿态/速度/时间戳（用于自身运动积分与采集时刻对齐）；
    ///   - visual：最新 VisualTargetStatus（LOCKED + !is_predicted 才构成测量）；
    ///   - distance：最新绑定 StereoTargetDistance（须同 track/frame、非预测复用）；
    ///   - now_ms：当前单调时钟毫秒。
    /// 同一帧（frame_sequence 不变）重复调用不会重复更新滤波。
    RelativeTargetEstimate Update(const common::FlightStateSnapshot* flight,
                                  const common::VisualTargetStatus* visual,
                                  const common::StereoTargetDistance* distance,
                                  std::uint64_t now_ms);

    /// 清空目标滤波、待配对队列、轨道与诊断状态（保留最近 2s 自机姿态/速度
    /// 历史，供重新捕获时按采集时刻对齐）。
    void Reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace drone::control
