// =============================================================================
// relative_target_estimator.cpp —— 视觉目标相对 NED 状态估计器实现
//
// 坐标系与状态（与头文件一致）：
//   x = [p_rel_N, p_rel_E, p_rel_D, v_target_N, v_target_E, v_target_D]
//   p_rel = p_target − p_self（局部 NED）
//   p_rel_dot = v_target − v_self
// 相机/机体约定：相机系 (右/下/前) → 机体 FRD (前/右/下)，取单位前向量得
//   b_body = [1, tanβ, tanα]，β = atan((x−cx)/fx)、α = atan((y−cy)/fy)；
//   R = Rz(yaw)·Ry(pitch)·Rx(roll)（与 tracking_control_law 同一约定）。
//
// 时间对齐：
//   - 本机姿态/速度作为已知输入，按采样时间戳保留最近约 2s 历史；
//     attitude_time_ms / local_position_time_ms 缺失时回退 header.receive_time_ms，
//     再缺失回退 now_ms；姿态（roll/yaw 最短角、pitch 线性）与速度线性插值，
//     查询时刻早于/晚于历史端点时使用最近端点值；
//   - 视觉测量时刻取 capture_time_ms（缺失回退 header.source_time_ms、
//     receive_time_ms、now_ms），并钳制不超过 now_ms；
//   - 滤波状态时间 state_time_ms 只在有测量帧时推进到该帧采集时刻；
//     每拍输出用非破坏性的状态副本再预测到 now_ms（传播 dt 统一上限 1s）。
//   - 本机速度积分 ∫v_self dt 用速度历史分段梯形积分（无中间样本时即端点平均）。
//
// 测量与更新：
//   - 完整测量：z = p_meas_rel_ned（3 维位置），H = [I 0]；
//     R_ned = R_body_to_ned · diag(σ_r², σ_lat², σ_lat²) · R_body_to_ned^T，
//     σ_r = max(range_sigma_floor_m, range_sigma_ratio·z_forward)，
//     σ_lat = max(0.05, z_forward·tan(los_angle_std_rad))；
//   - NIS = y^T S^-1 y，3 自由度；NIS ≤ measurement_gate_chi2 才接受；
//   - LOS-only：z = r_pred·u_los_ned，H = [I 0]，
//     R = 25·u u^T + (r_pred·tan(los_angle_std_rad))²·(I − u u^T)，
//     径向方差极大以保持径向预测，仅保守修正横向方位；不接受则只计 reject；
//   - 完整测量连续超门且彼此一致（任意两候选距离 ≤ reset_max_step_m）达
//     reset_confirm_frames 帧才 reset 到新水平；LOS-only 不产生/不清除 reset 候选。
//
// 数值保护：传播 dt 上限 1s；完整测量距状态时间 >1s 时丢弃旧滤波状态重新
// 走初始化确认；无自身速度样本时按 v_self=0 处理；无姿态样本时跳过视觉测量。
// =============================================================================

#include "control/relative_target_estimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>

namespace drone::control {
namespace {

// ---- 内部常量（全部为模型/数值保护参数） ------------------------------------
/// 自身姿态/速度历史保留窗口（毫秒）：覆盖视觉采集时刻回看需求。
constexpr std::int64_t kSelfHistoryWindowMs = 2000;
/// 状态传播最大单步时间（毫秒）：超过按截断；测量间隔超过该值时丢弃旧状态。
constexpr std::int64_t kMaxPropagationDtMs = 1000;
/// 端点差分估计初速度所需的最小时间间隔（秒）。
constexpr double kMinVelocityDeltaTimeS = 0.005;
/// 初始化/重置后的位置标准差（米）与速度标准差（米/秒）。
constexpr double kInitPositionStdM = 0.3;
constexpr double kInitVelocityStdMps = 2.0;
/// 完整测量的横向噪声下限（米）与 LOS-only 的径向方差（米²）。
constexpr double kMinLateralSigmaM = 0.05;
constexpr double kLosRadialVarianceM2 = 25.0;
/// 完整测量前向距离/像素角的最小可用预测距离（米）。
constexpr double kMinPredictedRangeM = 1.0e-3;
/// 异步视觉帧等待同帧双目测距的队列上限（防止异常时钟/断距时无界增长）。
constexpr std::size_t kMaxPendingVisualFrames = 8;
/// 尚未被视觉帧消费的测距缓存保留时长（毫秒）与条数上限。
constexpr std::int64_t kPendingRangeRetentionMs = 1000;
constexpr std::size_t kMaxPendingRanges = 16;

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<std::array<double, 3>, 3>;
using Vec6 = std::array<double, 6>;
using Mat6 = std::array<std::array<double, 6>, 6>;
using Mat63 = std::array<std::array<double, 3>, 6>;
using Mat36 = std::array<std::array<double, 6>, 3>;

template <std::size_t Rows, std::size_t Inner, std::size_t Cols>
std::array<std::array<double, Cols>, Rows> Multiply(
    const std::array<std::array<double, Inner>, Rows>& a,
    const std::array<std::array<double, Cols>, Inner>& b) {
    std::array<std::array<double, Cols>, Rows> out{};
    for (std::size_t i = 0; i < Rows; ++i) {
        for (std::size_t k = 0; k < Inner; ++k) {
            const double aik = a[i][k];
            for (std::size_t j = 0; j < Cols; ++j) {
                out[i][j] += aik * b[k][j];
            }
        }
    }
    return out;
}

template <std::size_t Rows, std::size_t Cols>
std::array<std::array<double, Rows>, Cols> Transpose(
    const std::array<std::array<double, Cols>, Rows>& a) {
    std::array<std::array<double, Rows>, Cols> out{};
    for (std::size_t i = 0; i < Rows; ++i) {
        for (std::size_t j = 0; j < Cols; ++j) {
            out[j][i] = a[i][j];
        }
    }
    return out;
}

Vec3 Mat3Vec(const Mat3& a, const Vec3& v) {
    Vec3 out{};
    for (std::size_t i = 0; i < 3; ++i) {
        out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2];
    }
    return out;
}

double Dot3(const Vec3& a, const Vec3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double Norm3(const Vec3& v) {
    return std::sqrt(Dot3(v, v));
}

double Distance3(const Vec3& a, const Vec3& b) {
    const Vec3 d = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    return Norm3(d);
}

bool Finite3(const Vec3& v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

/// 3x3 高斯-约当求逆（S = P_pp + R 对称正定）；奇异或非有限返回 false。
bool Invert3(const Mat3& a, Mat3& inv) {
    double aug[3][6] = {};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            aug[i][j] = a[i][j];
        }
        aug[i][3 + i] = 1.0;
    }
    for (std::size_t col = 0; col < 3; ++col) {
        std::size_t pivot = col;
        double best = std::fabs(aug[col][col]);
        for (std::size_t row = col + 1; row < 3; ++row) {
            const double cand = std::fabs(aug[row][col]);
            if (cand > best) {
                best = cand;
                pivot = row;
            }
        }
        if (!std::isfinite(best) || best < 1.0e-12) {
            return false;
        }
        if (pivot != col) {
            for (std::size_t j = 0; j < 6; ++j) {
                std::swap(aug[col][j], aug[pivot][j]);
            }
        }
        const double inv_pivot = 1.0 / aug[col][col];
        for (std::size_t j = 0; j < 6; ++j) {
            aug[col][j] *= inv_pivot;
        }
        for (std::size_t row = 0; row < 3; ++row) {
            if (row == col) {
                continue;
            }
            const double factor = aug[row][col];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t j = 0; j < 6; ++j) {
                aug[row][j] -= factor * aug[col][j];
            }
        }
    }
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            inv[i][j] = aug[i][3 + j];
            if (!std::isfinite(inv[i][j])) {
                return false;
            }
        }
    }
    return true;
}

/// 3x3 矩阵加法（S = P_pp + R）。
Mat3 Mat3Add(const Mat3& a, const Mat3& b) {
    Mat3 out{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            out[i][j] = a[i][j] + b[i][j];
        }
    }
    return out;
}

/// 角度差规范到 (−π, π]，供姿态最短角插值使用。
double ShortestAngleDelta(double delta) {
    return std::atan2(std::sin(delta), std::cos(delta));
}

/// 机体 FRD → 局部 NED 的旋转矩阵：Rz(yaw)·Ry(pitch)·Rx(roll)。
Mat3 BodyToNedMatrix(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    Mat3 r{};
    r[0][0] = cy * cp;
    r[0][1] = cy * sp * sr - sy * cr;
    r[0][2] = cy * sp * cr + sy * sr;
    r[1][0] = sy * cp;
    r[1][1] = sy * sp * sr + cy * cr;
    r[1][2] = sy * sp * cr - cy * sr;
    r[2][0] = -sp;
    r[2][1] = cp * sr;
    r[2][2] = cp * cr;
    return r;
}

bool AllFinite6(const Vec6& x) {
    for (double v : x) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return true;
}

bool DiagFinite(const Mat6& p) {
    for (std::size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(p[i][i])) {
            return false;
        }
    }
    return true;
}

/// 由方差取标准差：非有限值返回 +inf（便于一致性判定），负数按 0 处理。
double StdFromVariance(double variance) {
    if (!std::isfinite(variance)) {
        return std::numeric_limits<double>::infinity();
    }
    return std::sqrt(std::max(0.0, variance));
}

/// 历史样本：采集时刻姿态（弧度）。
struct AttitudeSample {
    std::int64_t time_ms = 0;
    double roll_rad = 0.0;
    double pitch_rad = 0.0;
    double yaw_rad = 0.0;
};

/// 历史样本：采集时刻本机 NED 速度（米/秒）。
struct VelocitySample {
    std::int64_t time_ms = 0;
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double vz_mps = 0.0;
};

/// 待确认/待 reset 的完整测量（NED 相对位置 + 采样时刻）。
struct PositionSample {
    std::int64_t time_ms = 0;
    Vec3 position_ned{};
};

/// 已到达但尚未与同帧测距配对的视觉测量（保留采集时刻、姿态与视线）。
struct PendingVisualMeasurement {
    std::uint64_t frame_sequence = 0;
    std::int32_t track_id = -1;
    std::int64_t t_meas = 0;
    std::int64_t enqueued_at_ms = 0;
    AttitudeSample attitude{};
    Vec3 ray_ned{};
    Vec3 unit_los_ned{};
};

/// 已到达但等待对应视觉帧的完整测距（按 track_id + frame_sequence 配对）。
struct PendingRangeMeasurement {
    std::uint64_t frame_sequence = 0;
    std::int32_t track_id = -1;
    double forward_range_m = 0.0;
    std::int64_t ingested_at_ms = 0;
};

enum class GateOutcome : std::uint8_t {
    kAccepted = 0,
    kRejected,
};

/// 从快照时间字段解析样本时刻：样本时间 > header.receive_time_ms > now_ms。
std::int64_t ResolveFlightSampleTime(bool time_valid, std::uint64_t sample_time_ms,
                                     std::uint64_t header_receive_time_ms,
                                     std::uint64_t now_ms) {
    if (time_valid && sample_time_ms > 0) {
        return static_cast<std::int64_t>(sample_time_ms);
    }
    if (header_receive_time_ms > 0) {
        return static_cast<std::int64_t>(header_receive_time_ms);
    }
    return static_cast<std::int64_t>(now_ms);
}

/// 视觉测量采集时刻：capture_time_ms > header.source_time_ms >
/// header.receive_time_ms > now_ms；钳制不超过 now_ms，避免未来时间导致负 dt。
std::int64_t ResolveMeasurementTime(const common::VisualTargetStatus& visual,
                                    std::uint64_t now_ms) {
    const std::int64_t now = static_cast<std::int64_t>(now_ms);
    std::int64_t time_ms = now;
    if (visual.capture_time_ms > 0) {
        time_ms = static_cast<std::int64_t>(visual.capture_time_ms);
    } else if (visual.header.source_time_ms > 0) {
        time_ms = static_cast<std::int64_t>(visual.header.source_time_ms);
    } else if (visual.header.receive_time_ms > 0) {
        time_ms = static_cast<std::int64_t>(visual.header.receive_time_ms);
    }
    return std::min(time_ms, now);
}

void ValidateCameraAndConfig(const TrackingCameraGroupConfig& camera,
                             const TrackingRelativeEstimatorConfig& config) {
    if (camera.image_width <= 0 || camera.image_height <= 0) {
        throw std::invalid_argument(
            "visual_tracking.camera.image_width/height 必须为正");
    }
    if (!std::isfinite(camera.fx_px) || camera.fx_px <= 0.0 ||
        !std::isfinite(camera.fy_px) || camera.fy_px <= 0.0) {
        throw std::invalid_argument(
            "visual_tracking.camera.fx_px/fy_px 必须为正");
    }
    if (!std::isfinite(camera.cx_px) || camera.cx_px < 0.0 ||
        camera.cx_px > static_cast<double>(camera.image_width) ||
        !std::isfinite(camera.cy_px) || camera.cy_px < 0.0 ||
        camera.cy_px > static_cast<double>(camera.image_height)) {
        throw std::invalid_argument(
            "visual_tracking.camera.cx_px/cy_px 必须落在画面范围内");
    }
    const auto require_positive = [](double value, const char* field) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument(
                std::string("visual_tracking.relative_estimator.") + field +
                " 必须为有限正数");
        }
    };
    const auto require_nonnegative = [](double value, const char* field) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument(
                std::string("visual_tracking.relative_estimator.") + field +
                " 必须为有限非负数");
        }
    };
    if (config.max_coast_ms <= 0) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.max_coast_ms 必须为正");
    }
    if (config.max_range_coast_ms <= 0) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.max_range_coast_ms 必须为正");
    }
    if (config.range_bind_wait_ms < 0) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.range_bind_wait_ms 不得为负");
    }
    if (config.range_bind_wait_ms > config.max_range_coast_ms) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.range_bind_wait_ms 不得大于 "
            "max_range_coast_ms");
    }
    require_positive(config.max_position_std_m, "max_position_std_m");
    require_positive(config.max_forward_std_m, "max_forward_std_m");
    require_positive(config.max_velocity_std_mps, "max_velocity_std_mps");
    require_positive(config.process_accel_std_mps2, "process_accel_std_mps2");
    require_positive(config.los_angle_std_rad, "los_angle_std_rad");
    require_positive(config.range_sigma_floor_m, "range_sigma_floor_m");
    require_nonnegative(config.range_sigma_ratio, "range_sigma_ratio");
    require_positive(config.measurement_gate_chi2, "measurement_gate_chi2");
    if (config.init_confirm_frames < 1) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.init_confirm_frames 必须 ≥ 1");
    }
    if (config.reset_confirm_frames < 1) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.reset_confirm_frames 必须 ≥ 1");
    }
    require_positive(config.init_max_step_m, "init_max_step_m");
    require_positive(config.reset_max_step_m, "reset_max_step_m");
    require_positive(config.min_range_m, "min_range_m");
    require_positive(config.max_range_m, "max_range_m");
    if (config.max_range_m <= config.min_range_m) {
        throw std::invalid_argument(
            "visual_tracking.relative_estimator.max_range_m 必须大于 min_range_m");
    }
    require_nonnegative(config.min_forward_m, "min_forward_m");
    require_positive(config.max_target_speed_mps, "max_target_speed_mps");
}

}  // namespace

struct RelativeTargetEstimator::Impl {
    Impl(TrackingCameraGroupConfig camera, TrackingRelativeEstimatorConfig config)
        : camera_(camera), config_(config) {
        ValidateCameraAndConfig(camera_, config_);
    }

    RelativeTargetEstimate Update(const common::FlightStateSnapshot* flight,
                                  const common::VisualTargetStatus* visual,
                                  const common::StereoTargetDistance* distance,
                                  std::uint64_t now_ms);
    void Reset();

private:
    bool VisualIsMeasurable(const common::VisualTargetStatus* visual) const;
    bool IsUsableRange(const common::StereoTargetDistance* distance) const;
    bool EnqueueVisual(const common::VisualTargetStatus& visual,
                       std::int64_t now_ms);
    void IngestDistance(const common::StereoTargetDistance* distance,
                        std::int64_t now_ms);
    bool TakeMatchingRange(std::uint64_t frame_sequence,
                           std::int32_t track_id, double& forward_range_m);
    bool HasMatchingRange(std::uint64_t frame_sequence,
                          std::int32_t track_id) const;
    void DrainPendingMeasurements(std::int64_t now_ms, bool& accepted_full);
    void IngestFlight(const common::FlightStateSnapshot* flight,
                      std::uint64_t now_ms);
    void PruneHistory(std::int64_t now_ms);
    void PushAttitude(std::int64_t time_ms, const AttitudeSample& sample);
    void PushVelocity(std::int64_t time_ms, const Vec3& velocity);
    bool AttitudeAt(std::int64_t time_ms, AttitudeSample& out) const;
    Vec3 VelocityAt(std::int64_t time_ms) const;
    Vec3 IntegrateSelfVelocity(std::int64_t from_ms, std::int64_t to_ms) const;
    void Propagate(Vec6& x, Mat6& p, std::int64_t from_ms,
                   std::int64_t to_ms) const;
    bool StateFinite() const;
    bool BuildBodyRay(const common::VisualTargetStatus& visual, Vec3& b_body) const;
    bool RotateRayToNed(const Vec3& b_body, const AttitudeSample& attitude,
                        Vec3& ray_ned, Vec3& unit_los_ned) const;
    void BuildFullMeasurement(const Vec3& ray_ned, double forward_range_m,
                              const AttitudeSample& attitude, Vec3& z,
                              Mat3& r_ned) const;
    GateOutcome GateAndUpdate(const Vec3& z, const Mat3& r);
    void ProcessFullMeasurement(std::int64_t t_meas, const Vec3& z, const Mat3& r,
                                bool& accepted_full);
    void ProcessLosOnly(std::int64_t t_meas, const Vec3& unit_los_ned);
    RelativeTargetEstimate BuildOutput(std::uint64_t now_ms,
                                       bool accepted_full_this_tick) const;
    double InflatedVelocityStd() const;
    void ResetAll();
    void ResetFilter();

    TrackingCameraGroupConfig camera_;
    TrackingRelativeEstimatorConfig config_;

    // ---- 滤波状态 ----
    bool initialized_ = false;
    std::int64_t state_time_ms_ = 0;
    Vec6 x_{};
    Mat6 p_{};
    std::deque<PositionSample> pending_;          // 未初始化阶段的确认帧
    std::deque<PositionSample> reset_candidates_; // 已初始化阶段的超门候选
    std::deque<PendingVisualMeasurement> pending_visual_;  // 等待同帧测距的视觉帧
    std::deque<PendingRangeMeasurement> pending_ranges_;   // 已到达的完整测距
    std::deque<AttitudeSample> attitude_history_;
    std::deque<VelocitySample> velocity_history_;

    // ---- 跟踪/诊断元数据 ----
    std::int32_t track_id_ = -1;
    std::uint64_t last_frame_sequence_ = 0;
    std::uint64_t last_processed_frame_sequence_ = 0;
    std::uint64_t last_ingested_distance_frame_ = 0;
    std::int32_t last_ingested_distance_track_ = -1;
    std::int64_t source_time_ms_ = 0;
    std::int64_t last_update_time_ms_ = 0;
    bool has_update_time_ = false;
    std::int64_t last_range_update_time_ms_ = 0;
    bool has_range_update_time_ = false;
    double last_nis_ = 0.0;
    std::uint32_t reject_count_ = 0;
    std::uint32_t reset_count_ = 0;
    std::uint32_t accepted_full_count_ = 0;
    std::uint32_t accepted_bearing_count_ = 0;
};

double RelativeTargetEstimator::Impl::InflatedVelocityStd() const {
    // 初速度估计不可信时放大速度方差，避免后续门控对速度先验过度自信。
    return std::max(config_.max_target_speed_mps, kInitVelocityStdMps);
}

void RelativeTargetEstimator::Impl::ResetFilter() {
    initialized_ = false;
    state_time_ms_ = 0;
    x_.fill(0.0);
    p_ = Mat6{};
    pending_.clear();
    reset_candidates_.clear();
    last_nis_ = 0.0;
    reject_count_ = 0;
    source_time_ms_ = 0;
    last_update_time_ms_ = 0;
    has_update_time_ = false;
    last_range_update_time_ms_ = 0;
    has_range_update_time_ = false;
}

void RelativeTargetEstimator::Impl::ResetAll() {
    ResetFilter();
    pending_visual_.clear();
    pending_ranges_.clear();
    track_id_ = -1;
    last_frame_sequence_ = 0;
    last_processed_frame_sequence_ = 0;
    last_ingested_distance_frame_ = 0;
    last_ingested_distance_track_ = -1;
    reset_count_ = 0;
    accepted_full_count_ = 0;
    accepted_bearing_count_ = 0;
}

void RelativeTargetEstimator::Impl::Reset() {
    ResetAll();
}

bool RelativeTargetEstimator::Impl::VisualIsMeasurable(
    const common::VisualTargetStatus* visual) const {
    if (visual == nullptr) {
        return false;
    }
    if (visual->state != common::VisualTargetState::kLocked ||
        visual->is_predicted || visual->track_id < 0 ||
        visual->frame_sequence == 0) {
        return false;
    }
    return std::isfinite(visual->center_pixel_x) &&
           std::isfinite(visual->center_pixel_y);
}

bool RelativeTargetEstimator::Impl::IsUsableRange(
    const common::StereoTargetDistance* distance) const {
    if (distance == nullptr) {
        return false;
    }
    if (!distance->valid || distance->is_predicted_reuse) {
        return false;
    }
    if (distance->track_id >
        static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())) {
        return false;
    }
    const double forward_range = static_cast<double>(distance->forward_distance_m);
    if (!std::isfinite(forward_range)) {
        return false;
    }
    return forward_range >= config_.min_range_m &&
           forward_range <= config_.max_range_m;
}

bool RelativeTargetEstimator::Impl::EnqueueVisual(
    const common::VisualTargetStatus& visual, std::int64_t now_ms) {
    const std::int64_t t_meas = ResolveMeasurementTime(
        visual, static_cast<std::uint64_t>(std::max<std::int64_t>(0, now_ms)));
    AttitudeSample attitude;
    if (!AttitudeAt(t_meas, attitude)) {
        return false;
    }
    Vec3 b_body{};
    Vec3 ray_ned{};
    Vec3 unit_los_ned{};
    if (!BuildBodyRay(visual, b_body) ||
        !RotateRayToNed(b_body, attitude, ray_ned, unit_los_ned)) {
        return false;
    }
    PendingVisualMeasurement measurement;
    measurement.frame_sequence = visual.frame_sequence;
    measurement.track_id = visual.track_id;
    measurement.t_meas = t_meas;
    measurement.enqueued_at_ms = now_ms;
    measurement.attitude = attitude;
    measurement.ray_ned = ray_ned;
    measurement.unit_los_ned = unit_los_ned;
    pending_visual_.push_back(measurement);
    last_frame_sequence_ = visual.frame_sequence;
    return true;
}

void RelativeTargetEstimator::Impl::IngestDistance(
    const common::StereoTargetDistance* distance, std::int64_t now_ms) {
    if (!IsUsableRange(distance)) {
        return;
    }
    const std::int32_t track_id = static_cast<std::int32_t>(distance->track_id);
    while (!pending_ranges_.empty() &&
           (pending_ranges_.size() > kMaxPendingRanges ||
            now_ms - pending_ranges_.front().ingested_at_ms >
                kPendingRangeRetentionMs)) {
        pending_ranges_.pop_front();
    }

    // frame_sequence==0 为未携带帧号的兼容消息：保留通配项，配对时匹配同 track
    // 的待处理视觉帧（兼容旧调用方；生产 StereoRanger 总是携带帧号）。
    const std::uint64_t frame_sequence = distance->frame_sequence;
    // 同一最新测距会被每拍重复传入；同 key 不重复入队，避免消费后再次入队。
    if (frame_sequence == last_ingested_distance_frame_ &&
        track_id == last_ingested_distance_track_) {
        return;
    }
    const double forward_range =
        static_cast<double>(distance->forward_distance_m);
    for (auto& range : pending_ranges_) {
        if (range.frame_sequence == frame_sequence &&
            range.track_id == track_id) {
            range.forward_range_m = forward_range;
            range.ingested_at_ms = now_ms;
            last_ingested_distance_frame_ = frame_sequence;
            last_ingested_distance_track_ = track_id;
            return;
        }
    }
    pending_ranges_.push_back(
        {frame_sequence, track_id, forward_range, now_ms});
    last_ingested_distance_frame_ = frame_sequence;
    last_ingested_distance_track_ = track_id;
}

bool RelativeTargetEstimator::Impl::TakeMatchingRange(
    std::uint64_t frame_sequence, std::int32_t track_id,
    double& forward_range_m) {
    // 先精确帧号匹配；无精确项时再匹配同 track 的通配测距（frame_sequence==0）。
    for (auto it = pending_ranges_.begin(); it != pending_ranges_.end(); ++it) {
        if (it->frame_sequence == frame_sequence &&
            it->track_id == track_id) {
            forward_range_m = it->forward_range_m;
            pending_ranges_.erase(it);
            return true;
        }
    }
    for (auto it = pending_ranges_.begin(); it != pending_ranges_.end(); ++it) {
        if (it->frame_sequence == 0 && it->track_id == track_id) {
            forward_range_m = it->forward_range_m;
            pending_ranges_.erase(it);
            return true;
        }
    }
    return false;
}

bool RelativeTargetEstimator::Impl::HasMatchingRange(
    std::uint64_t frame_sequence, std::int32_t track_id) const {
    for (const auto& range : pending_ranges_) {
        if (range.track_id != track_id) {
            continue;
        }
        if (range.frame_sequence == frame_sequence ||
            range.frame_sequence == 0) {
            return true;
        }
    }
    return false;
}

void RelativeTargetEstimator::Impl::DrainPendingMeasurements(
    std::int64_t now_ms, bool& accepted_full) {
    while (!pending_visual_.empty()) {
        PendingVisualMeasurement visual = pending_visual_.front();
        double forward_range = 0.0;
        if (TakeMatchingRange(visual.frame_sequence, visual.track_id,
                              forward_range)) {
            pending_visual_.pop_front();
            Vec3 z{};
            Mat3 r{};
            BuildFullMeasurement(visual.ray_ned, forward_range,
                                 visual.attitude, z, r);
            last_processed_frame_sequence_ = visual.frame_sequence;
            ProcessFullMeasurement(visual.t_meas, z, r, accepted_full);
            continue;
        }
        // 视觉帧通常先于同帧双目距离 1~2 个处理拍到达：宽限期内等待完整
        // 测距配对，超时或队列过长才降级 LOS-only（保留航向，不丢失完整测距）。
        const bool grace_expired =
            now_ms - visual.enqueued_at_ms >= config_.range_bind_wait_ms;
        const bool queue_overflow =
            pending_visual_.size() > kMaxPendingVisualFrames;
        // 后续帧的同帧测距已就绪而队首仍缺测距时，提前把队首按 LOS-only 收口，
        // 避免头阻塞（HOL）让已就绪的新帧一直等到宽限超时甚至被拖过有效期。
        bool later_full_ready = false;
        for (std::size_t i = 1; i < pending_visual_.size(); ++i) {
            if (HasMatchingRange(pending_visual_[i].frame_sequence,
                                 pending_visual_[i].track_id)) {
                later_full_ready = true;
                break;
            }
        }
        if (!grace_expired && !queue_overflow && !later_full_ready) {
            break;
        }
        pending_visual_.pop_front();
        last_processed_frame_sequence_ = visual.frame_sequence;
        ProcessLosOnly(visual.t_meas, visual.unit_los_ned);
    }
}

void RelativeTargetEstimator::Impl::PruneHistory(std::int64_t now_ms) {
    const std::int64_t cutoff = now_ms - kSelfHistoryWindowMs;
    // 至少保留最近一个样本，供查询时刻晚于历史时使用最近值。
    while (attitude_history_.size() > 1 &&
           attitude_history_.front().time_ms < cutoff) {
        attitude_history_.pop_front();
    }
    while (velocity_history_.size() > 1 &&
           velocity_history_.front().time_ms < cutoff) {
        velocity_history_.pop_front();
    }
}

void RelativeTargetEstimator::Impl::PushAttitude(std::int64_t time_ms,
                                                 const AttitudeSample& sample) {
    AttitudeSample stamped = sample;
    stamped.time_ms = time_ms;
    if (!attitude_history_.empty()) {
        const std::int64_t last_time = attitude_history_.back().time_ms;
        if (time_ms < last_time) {
            return;  // 乱序旧样本，丢弃
        }
        if (time_ms == last_time) {
            attitude_history_.back() = stamped;  // 同一采样时刻覆盖
            return;
        }
    }
    attitude_history_.push_back(stamped);
}

void RelativeTargetEstimator::Impl::PushVelocity(std::int64_t time_ms,
                                                 const Vec3& velocity) {
    if (!velocity_history_.empty()) {
        const std::int64_t last_time = velocity_history_.back().time_ms;
        if (time_ms < last_time) {
            return;  // 乱序旧样本，丢弃
        }
        if (time_ms == last_time) {
            velocity_history_.back() = {time_ms, velocity[0], velocity[1],
                                        velocity[2]};
            return;
        }
    }
    velocity_history_.push_back({time_ms, velocity[0], velocity[1], velocity[2]});
}

void RelativeTargetEstimator::Impl::IngestFlight(
    const common::FlightStateSnapshot* flight, std::uint64_t now_ms) {
    if (flight == nullptr) {
        return;
    }
    const std::int64_t now = static_cast<std::int64_t>(now_ms);
    PruneHistory(now);
    if (flight->attitude_valid) {
        const double roll = static_cast<double>(flight->roll_rad);
        const double pitch = static_cast<double>(flight->pitch_rad);
        const double yaw = static_cast<double>(flight->yaw_rad);
        if (std::isfinite(roll) && std::isfinite(pitch) && std::isfinite(yaw)) {
            const std::int64_t t = ResolveFlightSampleTime(
                flight->attitude_time_valid, flight->attitude_time_ms,
                flight->header.receive_time_ms, now_ms);
            PushAttitude(t, {t, roll, pitch, yaw});
        }
    }
    if (flight->local_position_valid) {
        const Vec3 velocity = {static_cast<double>(flight->vx_mps),
                               static_cast<double>(flight->vy_mps),
                               static_cast<double>(flight->vz_mps)};
        if (Finite3(velocity)) {
            const std::int64_t t = ResolveFlightSampleTime(
                flight->local_position_time_valid, flight->local_position_time_ms,
                flight->header.receive_time_ms, now_ms);
            PushVelocity(t, velocity);
        }
    }
}

bool RelativeTargetEstimator::Impl::AttitudeAt(std::int64_t time_ms,
                                               AttitudeSample& out) const {
    const auto& history = attitude_history_;
    if (history.empty()) {
        return false;
    }
    if (time_ms <= history.front().time_ms) {
        out = history.front();
        out.time_ms = time_ms;
        return true;
    }
    if (time_ms >= history.back().time_ms) {
        out = history.back();
        out.time_ms = time_ms;
        return true;
    }
    const auto it = std::lower_bound(
        history.begin(), history.end(), time_ms,
        [](const AttitudeSample& sample, std::int64_t t) {
            return sample.time_ms < t;
        });
    const AttitudeSample& b = *it;
    const AttitudeSample& a = *(it - 1);
    const double span = static_cast<double>(b.time_ms - a.time_ms);
    const double w = span > 0.0 ? (static_cast<double>(time_ms - a.time_ms) / span)
                                : 0.0;
    out.time_ms = time_ms;
    out.roll_rad = a.roll_rad + ShortestAngleDelta(b.roll_rad - a.roll_rad) * w;
    out.pitch_rad = a.pitch_rad + (b.pitch_rad - a.pitch_rad) * w;
    out.yaw_rad = a.yaw_rad + ShortestAngleDelta(b.yaw_rad - a.yaw_rad) * w;
    return true;
}

Vec3 RelativeTargetEstimator::Impl::VelocityAt(std::int64_t time_ms) const {
    const auto& history = velocity_history_;
    if (history.empty()) {
        return {0.0, 0.0, 0.0};  // 无自身速度可用时按静止处理
    }
    const auto to_vec = [](const VelocitySample& sample) {
        return Vec3{sample.vx_mps, sample.vy_mps, sample.vz_mps};
    };
    if (time_ms <= history.front().time_ms) {
        return to_vec(history.front());
    }
    if (time_ms >= history.back().time_ms) {
        return to_vec(history.back());
    }
    const auto it = std::lower_bound(
        history.begin(), history.end(), time_ms,
        [](const VelocitySample& sample, std::int64_t t) {
            return sample.time_ms < t;
        });
    const VelocitySample& b = *it;
    const VelocitySample& a = *(it - 1);
    const double span = static_cast<double>(b.time_ms - a.time_ms);
    const double w = span > 0.0 ? (static_cast<double>(time_ms - a.time_ms) / span)
                                : 0.0;
    const Vec3 va = to_vec(a);
    const Vec3 vb = to_vec(b);
    return {va[0] + (vb[0] - va[0]) * w, va[1] + (vb[1] - va[1]) * w,
            va[2] + (vb[2] - va[2]) * w};
}

Vec3 RelativeTargetEstimator::Impl::IntegrateSelfVelocity(
    std::int64_t from_ms, std::int64_t to_ms) const {
    Vec3 delta = {0.0, 0.0, 0.0};
    if (to_ms <= from_ms || velocity_history_.empty()) {
        return delta;
    }
    // 断点 = 区间端点 + 区间内历史样本时刻；速度在断点间线性，
    // 分段梯形积分即精确积分（无中间样本时退化为端点平均）。
    // 直接遍历历史样本、不构造临时时间数组，避免 30Hz 热路径每拍堆分配。
    std::int64_t prev_time = from_ms;
    Vec3 prev = VelocityAt(from_ms);
    for (const auto& sample : velocity_history_) {
        if (sample.time_ms <= from_ms || sample.time_ms >= to_ms) {
            continue;
        }
        const Vec3 cur = {sample.vx_mps, sample.vy_mps, sample.vz_mps};
        const double dt =
            static_cast<double>(sample.time_ms - prev_time) / 1000.0;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            delta[axis] += 0.5 * (prev[axis] + cur[axis]) * dt;
        }
        prev = cur;
        prev_time = sample.time_ms;
    }
    const Vec3 last = VelocityAt(to_ms);
    const double tail_dt = static_cast<double>(to_ms - prev_time) / 1000.0;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        delta[axis] += 0.5 * (prev[axis] + last[axis]) * tail_dt;
    }
    return delta;
}

void RelativeTargetEstimator::Impl::Propagate(Vec6& x, Mat6& p,
                                              std::int64_t from_ms,
                                              std::int64_t to_ms) const {
    if (to_ms <= from_ms) {
        return;
    }
    const std::int64_t capped_ms =
        std::min<std::int64_t>(to_ms - from_ms, kMaxPropagationDtMs);
    const double dt = static_cast<double>(capped_ms) / 1000.0;
    // p_rel += v_tgt·dt − ∫v_self dt（v_tgt 在 dt 内视为常值）
    const Vec3 d_self = IntegrateSelfVelocity(from_ms, from_ms + capped_ms);
    for (std::size_t i = 0; i < 3; ++i) {
        x[i] += x[3 + i] * dt - d_self[i];
    }
    // F = [[I, I·dt], [0, I]]；P = F·P·Fᵀ + Q
    Mat6 fp{};
    for (std::size_t j = 0; j < 6; ++j) {
        for (std::size_t i = 0; i < 3; ++i) {
            fp[i][j] = p[i][j] + dt * p[i + 3][j];
            fp[i + 3][j] = p[i + 3][j];
        }
    }
    Mat6 pn{};
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            pn[i][j] = fp[i][j] + dt * fp[i][j + 3];
            pn[i][j + 3] = fp[i][j + 3];
        }
    }
    // 连续白加速度离散：位置块 q²dt⁴/4、交叉 q²dt³/2、速度块 q²dt²，三轴独立。
    const double q = config_.process_accel_std_mps2;
    const double q2 = q * q;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    const double qpp = q2 * dt4 / 4.0;
    const double qpv = q2 * dt3 / 2.0;
    const double qvv = q2 * dt2;
    for (std::size_t i = 0; i < 3; ++i) {
        pn[i][i] += qpp;
        pn[i + 3][i + 3] += qvv;
        pn[i][i + 3] += qpv;
        pn[i + 3][i] += qpv;
    }
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = i + 1; j < 6; ++j) {
            const double sym = 0.5 * (pn[i][j] + pn[j][i]);
            pn[i][j] = sym;
            pn[j][i] = sym;
        }
    }
    p = pn;
}

bool RelativeTargetEstimator::Impl::StateFinite() const {
    return AllFinite6(x_) && DiagFinite(p_);
}

bool RelativeTargetEstimator::Impl::BuildBodyRay(
    const common::VisualTargetStatus& visual, Vec3& b_body) const {
    const double pixel_x = static_cast<double>(visual.center_pixel_x);
    const double pixel_y = static_cast<double>(visual.center_pixel_y);
    const double dx = (pixel_x - camera_.cx_px) / camera_.fx_px;
    const double dy = (pixel_y - camera_.cy_px) / camera_.fy_px;
    if (!std::isfinite(dx) || !std::isfinite(dy)) {
        return false;
    }
    const double beta = std::atan(dx);
    const double alpha = std::atan(dy);
    const double tan_beta = std::tan(beta);
    const double tan_alpha = std::tan(alpha);
    if (!std::isfinite(tan_beta) || !std::isfinite(tan_alpha)) {
        return false;
    }
    b_body = {1.0, tan_beta, tan_alpha};  // 机体 FRD：前/右/下
    return true;
}

bool RelativeTargetEstimator::Impl::RotateRayToNed(
    const Vec3& b_body, const AttitudeSample& attitude, Vec3& ray_ned,
    Vec3& unit_los_ned) const {
    const Mat3 r = BodyToNedMatrix(attitude.roll_rad, attitude.pitch_rad,
                                   attitude.yaw_rad);
    ray_ned = Mat3Vec(r, b_body);
    const double norm = Norm3(ray_ned);
    if (!Finite3(ray_ned) || !std::isfinite(norm) || norm <= 1.0e-12) {
        return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        unit_los_ned[i] = ray_ned[i] / norm;
    }
    return Finite3(unit_los_ned);
}

void RelativeTargetEstimator::Impl::BuildFullMeasurement(
    const Vec3& ray_ned, double forward_range_m,
    const AttitudeSample& attitude, Vec3& z, Mat3& r_ned) const {
    // p_meas = range · (R · b_body)：机体系前向距离 = range（b_body[0]=1）。
    for (std::size_t i = 0; i < 3; ++i) {
        z[i] = ray_ned[i] * forward_range_m;
    }
    const double sigma_r =
        std::max(config_.range_sigma_floor_m,
                 config_.range_sigma_ratio * forward_range_m);
    const double sigma_lat =
        std::max(kMinLateralSigmaM,
                 forward_range_m * std::tan(config_.los_angle_std_rad));
    Mat3 r_body{};
    r_body[0][0] = sigma_r * sigma_r;
    r_body[1][1] = sigma_lat * sigma_lat;
    r_body[2][2] = sigma_lat * sigma_lat;
    const Mat3 rot = BodyToNedMatrix(attitude.roll_rad, attitude.pitch_rad,
                                     attitude.yaw_rad);
    r_ned = Multiply(Multiply(rot, r_body), Transpose(rot));
}

GateOutcome RelativeTargetEstimator::Impl::GateAndUpdate(const Vec3& z,
                                                         const Mat3& r) {
    // H = [I 0]：新息 y = z − p_pred，S = P_pp + R。
    Vec3 y{};
    for (std::size_t i = 0; i < 3; ++i) {
        y[i] = z[i] - x_[i];
    }
    Mat3 p_pp{};
    Mat3 p_vp{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            p_pp[i][j] = p_[i][j];
            p_vp[i][j] = p_[i + 3][j];
        }
    }
    const Mat3 s = Mat3Add(p_pp, r);
    Mat3 s_inv{};
    if (!Finite3(y) || !Invert3(s, s_inv)) {
        last_nis_ = std::numeric_limits<double>::infinity();
        return GateOutcome::kRejected;
    }
    const Vec3 s_inv_y = Mat3Vec(s_inv, y);
    const double nis = Dot3(y, s_inv_y);
    last_nis_ = nis;
    if (!std::isfinite(nis) || nis > config_.measurement_gate_chi2) {
        return GateOutcome::kRejected;
    }
    // K = P·Hᵀ·S⁻¹ = [P_pp·S⁻¹; P_vp·S⁻¹]
    const Mat3 k_top = Multiply(p_pp, s_inv);
    const Mat3 k_bot = Multiply(p_vp, s_inv);
    for (std::size_t i = 0; i < 3; ++i) {
        x_[i] += Dot3(k_top[i], y);
        x_[i + 3] += Dot3(k_bot[i], y);
    }
    // Joseph 形式：P' = (I−KH)P(I−KH)ᵀ + KRKᵀ，保持对称正定。
    Mat63 k{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            k[i][j] = k_top[i][j];
            k[i + 3][j] = k_bot[i][j];
        }
    }
    Mat6 a{};
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            const double identity = (i == j) ? 1.0 : 0.0;
            a[i][j] = identity - (j < 3 ? k[i][j] : 0.0);
        }
    }
    const Mat6 ap = Multiply(a, p_);
    const Mat6 ap_at = Multiply(ap, Transpose(a));
    const Mat63 kr = Multiply(k, r);
    const Mat6 kr_kt = Multiply(kr, Transpose(k));
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            const double value = 0.5 * ((ap_at[i][j] + kr_kt[i][j]) +
                                        (ap_at[j][i] + kr_kt[j][i]));
            p_[i][j] = value;
        }
    }
    return GateOutcome::kAccepted;
}

void RelativeTargetEstimator::Impl::ProcessFullMeasurement(
    std::int64_t t_meas, const Vec3& z, const Mat3& r, bool& accepted_full) {
    // 最大 dt 保护：距状态时间超过 1s 的旧状态直接丢弃，当前帧重新进入确认流程。
    if (initialized_ && t_meas - state_time_ms_ > kMaxPropagationDtMs) {
        ResetFilter();
    }
    if (initialized_ && t_meas < state_time_ms_) {
        // 采集时刻早于已融合状态：旧观测不得被当作当前测量回灌。
        ++reject_count_;
        return;
    }
    if (!initialized_) {
        // 初始化确认：相邻完整测量（NED 相对位置）跨度 ≤ init_max_step_m 才累计；
        // 时间回退或间隔 >1s 同样重新累计。
        if (!pending_.empty()) {
            const PositionSample& prev = pending_.back();
            const std::int64_t gap = t_meas - prev.time_ms;
            const double step = Distance3(z, prev.position_ned);
            if (!(gap >= 0 && gap <= kMaxPropagationDtMs) ||
                !(step <= config_.init_max_step_m)) {
                pending_.clear();
            }
        }
        pending_.push_back({t_meas, z});
        if (static_cast<int>(pending_.size()) < config_.init_confirm_frames) {
            return;
        }
        const PositionSample& first = pending_.front();
        const PositionSample& last = pending_.back();
        Vec3 velocity = {0.0, 0.0, 0.0};
        bool velocity_ok = false;
        const double dt =
            static_cast<double>(last.time_ms - first.time_ms) / 1000.0;
        if (dt > kMinVelocityDeltaTimeS) {
            // 状态速度是目标 NED 绝对速度：相对位置端点差还需加上本机位移
            // ∫v_self dt（已知输入），否则会把本机速度误并入目标速度初值。
            const Vec3 self_delta =
                IntegrateSelfVelocity(first.time_ms, last.time_ms);
            for (std::size_t i = 0; i < 3; ++i) {
                velocity[i] = (last.position_ned[i] - first.position_ned[i] +
                               self_delta[i]) /
                              dt;
            }
            const double speed = Norm3(velocity);
            velocity_ok =
                std::isfinite(speed) && speed <= config_.max_target_speed_mps;
        }
        const double velocity_std =
            velocity_ok ? kInitVelocityStdMps : InflatedVelocityStd();
        if (!velocity_ok) {
            velocity = {0.0, 0.0, 0.0};
        }
        x_.fill(0.0);
        p_ = Mat6{};
        for (std::size_t i = 0; i < 3; ++i) {
            x_[i] = last.position_ned[i];
            x_[i + 3] = velocity[i];
            p_[i][i] = kInitPositionStdM * kInitPositionStdM;
            p_[i + 3][i + 3] = velocity_std * velocity_std;
        }
        initialized_ = true;
        state_time_ms_ = last.time_ms;
        pending_.clear();
        reset_candidates_.clear();
        reject_count_ = 0;
        source_time_ms_ = last.time_ms;
        last_update_time_ms_ = last.time_ms;
        has_update_time_ = true;
        last_range_update_time_ms_ = last.time_ms;
        has_range_update_time_ = true;
        ++accepted_full_count_;
        accepted_full = true;
        return;
    }

    // 已初始化：先预测到测量采集时刻（采集时刻早于状态时刻时按状态时刻处理）。
    const std::int64_t t_update = std::max(t_meas, state_time_ms_);
    Propagate(x_, p_, state_time_ms_, t_update);
    state_time_ms_ = t_update;
    if (!StateFinite()) {
        // 数值异常：丢弃滤波状态，当前帧作为新 pending 首帧（保留累计计数/历史）。
        ResetFilter();
        pending_.push_back({t_update, z});
        return;
    }

    const GateOutcome outcome = GateAndUpdate(z, r);
    if (outcome == GateOutcome::kAccepted) {
        reject_count_ = 0;
        reset_candidates_.clear();
        source_time_ms_ = t_update;
        last_update_time_ms_ = t_update;
        has_update_time_ = true;
        last_range_update_time_ms_ = t_update;
        has_range_update_time_ = true;
        ++accepted_full_count_;
        accepted_full = true;
        return;
    }

    // 门控拒绝：状态保持预测值；完整测量加入 reset 候选。
    ++reject_count_;
    // 候选彼此一致：与所有已有候选的 NED 距离均 ≤ reset_max_step_m（覆盖相邻与跨度）。
    bool consistent = true;
    for (const auto& candidate : reset_candidates_) {
        if (Distance3(candidate.position_ned, z) > config_.reset_max_step_m) {
            consistent = false;
            break;
        }
    }
    if (!consistent) {
        reset_candidates_.clear();  // 丢弃旧候选，保留最近
    }
    reset_candidates_.push_back({t_update, z});
    if (static_cast<int>(reset_candidates_.size()) < config_.reset_confirm_frames) {
        return;
    }

    // 连续 N 帧一致超门：reset 到新水平。
    const PositionSample& first = reset_candidates_.front();
    const PositionSample& last = reset_candidates_.back();
    Vec3 velocity = {0.0, 0.0, 0.0};
    bool velocity_ok = false;
    const double dt =
        static_cast<double>(last.time_ms - first.time_ms) / 1000.0;
    if (dt > kMinVelocityDeltaTimeS) {
        const Vec3 self_delta =
            IntegrateSelfVelocity(first.time_ms, last.time_ms);
        for (std::size_t i = 0; i < 3; ++i) {
            velocity[i] =
                (last.position_ned[i] - first.position_ned[i] + self_delta[i]) /
                dt;
        }
        const double speed = Norm3(velocity);
        velocity_ok =
            std::isfinite(speed) && speed <= config_.max_target_speed_mps;
    }
    double velocity_std = kInitVelocityStdMps;
    if (!velocity_ok) {
        // 候选斜率不合理（时间跨度不足/超速）：保留旧速度（有限时），放大速度方差。
        for (std::size_t i = 0; i < 3; ++i) {
            velocity[i] = std::isfinite(x_[i + 3]) ? x_[i + 3] : 0.0;
        }
        velocity_std = InflatedVelocityStd();
    }
    x_.fill(0.0);
    p_ = Mat6{};
    for (std::size_t i = 0; i < 3; ++i) {
        x_[i] = last.position_ned[i];
        x_[i + 3] = velocity[i];
        p_[i][i] = kInitPositionStdM * kInitPositionStdM;
        p_[i + 3][i + 3] = velocity_std * velocity_std;
    }
    initialized_ = true;
    state_time_ms_ = t_update;
    pending_.clear();
    reset_candidates_.clear();
    reject_count_ = 0;
    ++reset_count_;
    source_time_ms_ = t_update;
    last_update_time_ms_ = t_update;
    has_update_time_ = true;
    last_range_update_time_ms_ = t_update;
    has_range_update_time_ = true;
    ++accepted_full_count_;
    accepted_full = true;
}

void RelativeTargetEstimator::Impl::ProcessLosOnly(std::int64_t t_meas,
                                                   const Vec3& unit_los_ned) {
    if (!initialized_) {
        return;  // 不得初始化无距离状态
    }
    if (t_meas - state_time_ms_ > kMaxPropagationDtMs) {
        return;  // 状态过旧：跳过本次 LOS 更新，等待完整测量重新确认
    }
    if (t_meas < state_time_ms_) {
        // 乱序旧帧不得回灌当前状态（等宽时序由完整测量/下一条 LOS 推进）。
        ++reject_count_;
        return;
    }
    const std::int64_t t_update = std::max(t_meas, state_time_ms_);
    Propagate(x_, p_, state_time_ms_, t_update);
    state_time_ms_ = t_update;
    if (!StateFinite()) {
        ResetFilter();
        return;
    }
    const Vec3 p_pred = {x_[0], x_[1], x_[2]};
    const double r_pred = Norm3(p_pred);
    if (!std::isfinite(r_pred) || r_pred <= kMinPredictedRangeM ||
        !Finite3(unit_los_ned)) {
        return;  // 预测距离/方向非法，跳过
    }
    // 伪测量：z = r_pred·u；R = σ_rad²·u uᵀ + σ_lat²·(I − u uᵀ)。
    Vec3 z{};
    for (std::size_t i = 0; i < 3; ++i) {
        z[i] = unit_los_ned[i] * r_pred;
    }
    const double sigma_lat = r_pred * std::tan(config_.los_angle_std_rad);
    if (!std::isfinite(sigma_lat) || sigma_lat <= 0.0) {
        return;
    }
    Mat3 r_los{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            const double outer = unit_los_ned[i] * unit_los_ned[j];
            const double identity = (i == j) ? 1.0 : 0.0;
            r_los[i][j] = kLosRadialVarianceM2 * outer +
                          sigma_lat * sigma_lat * (identity - outer);
        }
    }
    const GateOutcome outcome = GateAndUpdate(z, r_los);
    if (outcome == GateOutcome::kAccepted) {
        last_update_time_ms_ = t_update;
        has_update_time_ = true;
        ++accepted_bearing_count_;
        // LOS-only 不是完整测距确认帧：打断“连续完整超门帧”候选链，避免
        // 稀疏 full 野值跨方位帧拼凑出 reset；reject_count_ 只统计 full 拒绝。
        reset_candidates_.clear();
    } else {
        ++reject_count_;  // 不混入完整测量的 reset 候选
    }
}

RelativeTargetEstimate RelativeTargetEstimator::Impl::BuildOutput(
    std::uint64_t now_ms, bool accepted_full_this_tick) const {
    RelativeTargetEstimate out;
    const std::int64_t now = static_cast<std::int64_t>(now_ms);
    out.receive_time_ms = now;
    out.track_id = track_id_ >= 0 ? static_cast<std::uint32_t>(track_id_) : 0U;
    out.frame_sequence = last_processed_frame_sequence_;
    out.source_time_ms = source_time_ms_;
    out.last_update_time_ms = last_update_time_ms_;
    out.last_range_update_time_ms = last_range_update_time_ms_;
    out.measurement_age_ms =
        has_update_time_ ? now - last_update_time_ms_ : -1;
    out.range_age_ms =
        has_range_update_time_ ? now - last_range_update_time_ms_ : -1;
    out.last_nis = last_nis_;
    out.reject_count = reject_count_;
    out.reset_count = reset_count_;
    out.accepted_full_count = accepted_full_count_;
    out.accepted_bearing_count = accepted_bearing_count_;

    if (!initialized_) {
        out.state = RelativeEstimateState::kUninitialized;
        out.is_coasting = false;
        return out;
    }

    // 输出再预测到 now_ms（非破坏性：状态时间仍停留在上次测量时刻）。
    Vec6 x = x_;
    Mat6 p = p_;
    Propagate(x, p, state_time_ms_, now);
    out.position_n_m = x[0];
    out.position_e_m = x[1];
    out.position_d_m = x[2];
    out.target_velocity_n_mps = x[3];
    out.target_velocity_e_mps = x[4];
    out.target_velocity_d_mps = x[5];
    out.position_std_n_m = StdFromVariance(p[0][0]);
    out.position_std_e_m = StdFromVariance(p[1][1]);
    out.position_std_d_m = StdFromVariance(p[2][2]);
    out.velocity_std_n_mps = StdFromVariance(p[3][3]);
    out.velocity_std_e_mps = StdFromVariance(p[4][4]);
    out.velocity_std_d_mps = StdFromVariance(p[5][5]);
    // 本拍没有接受完整测量即标记 is_coasting（用于诊断/调用方判断是否使用
    // 预测状态；30Hz 控制与 30Hz 视觉异步时可能与 state 短暂不同步）。
    out.is_coasting = !accepted_full_this_tick;

    const bool state_finite = AllFinite6(x) && DiagFinite(p);
    const double max_position_std = std::max(
        {out.position_std_n_m, out.position_std_e_m, out.position_std_d_m});
    const bool position_valid =
        state_finite && out.measurement_age_ms >= 0 &&
        out.measurement_age_ms <= config_.max_coast_ms &&
        max_position_std <= config_.max_position_std_m;

    // 前向距离：位置向量 · 当前（now）本机 forward 轴；方差 fᵀ·P_pp·f。
    double forward_range = 0.0;
    double forward_std = std::numeric_limits<double>::infinity();
    AttitudeSample attitude_now;
    if (AttitudeAt(now, attitude_now)) {
        const double cy = std::cos(attitude_now.yaw_rad);
        const double sy = std::sin(attitude_now.yaw_rad);
        const double cp = std::cos(attitude_now.pitch_rad);
        const double sp = std::sin(attitude_now.pitch_rad);
        const Vec3 forward = {cy * cp, sy * cp, -sp};
        forward_range = forward[0] * x[0] + forward[1] * x[1] + forward[2] * x[2];
        double variance = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                variance += forward[i] * p[i][j] * forward[j];
            }
        }
        forward_std = StdFromVariance(variance);
    }
    out.forward_range_m = forward_range;
    out.forward_range_std_m = forward_std;
    out.slant_range_m = Norm3(Vec3{x[0], x[1], x[2]});

    out.position_valid = position_valid;
    const double max_velocity_std =
        std::max({out.velocity_std_n_mps, out.velocity_std_e_mps,
                  out.velocity_std_d_mps});
    out.target_velocity_valid =
        position_valid && std::isfinite(x[3]) && std::isfinite(x[4]) &&
        std::isfinite(x[5]) && std::isfinite(max_velocity_std) &&
        (!out.is_coasting ||
         max_velocity_std <= config_.max_velocity_std_mps);

    const bool range_fresh =
        has_range_update_time_ && out.range_age_ms >= 0 &&
        out.range_age_ms <= config_.max_range_coast_ms;
    const bool range_valid =
        position_valid && range_fresh && std::isfinite(forward_range) &&
        std::isfinite(forward_std) && forward_range > config_.min_forward_m &&
        forward_std <= config_.max_forward_std_m;
    out.range_valid = range_valid;

    if (!position_valid) {
        out.state = RelativeEstimateState::kInvalid;
    } else if (range_fresh) {
        out.state = RelativeEstimateState::kTracking;
    } else {
        out.state = RelativeEstimateState::kCoasting;
    }
    return out;
}

RelativeTargetEstimate RelativeTargetEstimator::Impl::Update(
    const common::FlightStateSnapshot* flight,
    const common::VisualTargetStatus* visual,
    const common::StereoTargetDistance* distance, std::uint64_t now_ms) {
    bool accepted_full = false;
    const bool visual_measurable = VisualIsMeasurable(visual);

    // 换轨 / 帧序号回退：立即 Reset（清空全部状态、历史与计数），再重新摄入当前 flight。
    if (visual_measurable) {
        const bool track_changed =
            track_id_ >= 0 && visual->track_id != track_id_;
        const bool frame_rolled_back =
            track_id_ >= 0 && visual->frame_sequence < last_frame_sequence_;
        if (track_changed || frame_rolled_back) {
            ResetAll();
        }
        track_id_ = visual->track_id;
    }

    IngestFlight(flight, now_ms);

    // 新视觉帧只入待配对队列；同 frame_sequence 重复发布不重复入队。
    if (visual_measurable && visual->frame_sequence > last_frame_sequence_) {
        (void)EnqueueVisual(*visual, static_cast<std::int64_t>(now_ms));
    }
    // 测距独立于视觉帧到达时刻入缓存；配对与处理统一在队列中按帧序完成，
    // 避免“视觉先到→先走 LOS-only→同帧距离随后到达却永远被去重丢弃”。
    IngestDistance(distance, static_cast<std::int64_t>(now_ms));
    DrainPendingMeasurements(static_cast<std::int64_t>(now_ms), accepted_full);

    return BuildOutput(now_ms, accepted_full);
}

RelativeTargetEstimator::RelativeTargetEstimator(
    TrackingCameraGroupConfig camera, TrackingRelativeEstimatorConfig config)
    : impl_(std::make_unique<Impl>(camera, config)) {}

RelativeTargetEstimator::~RelativeTargetEstimator() = default;

RelativeTargetEstimate RelativeTargetEstimator::Update(
    const common::FlightStateSnapshot* flight,
    const common::VisualTargetStatus* visual,
    const common::StereoTargetDistance* distance, std::uint64_t now_ms) {
    return impl_->Update(flight, visual, distance, now_ms);
}

void RelativeTargetEstimator::Reset() {
    impl_->Reset();
}

}  // namespace drone::control
