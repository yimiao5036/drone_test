// =============================================================================
// relative_target_estimator_test.cpp —— RelativeTargetEstimator 单元测试
//
// 覆盖：无噪声初始化/跟踪与 LOS+距离反变换、小噪声收敛、野值 NIS 门控与
// 连续一致新水平 reset（含候选不一致丢弃）、LOS-only 方位更新与 range/
// position 超时语义、完全无测量 coast→Invalid、换轨/frame_sequence 回退
// 立即 Reset、测距不同 track/frame/is_predicted_reuse 拒绝、姿态历史采集
// 时刻对齐（含跨 ±π 最短角）与本机速度补偿、构造参数校验。
// =============================================================================

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <random>

#include "control/relative_target_estimator.h"

namespace {

using namespace drone::control;
namespace common = drone::common;

// ---- 测试侧独立几何工具（矩阵逐级相乘展开 Rz·Ry·Rx） -----------------------

struct Vec3d {
    double n = 0.0;
    double e = 0.0;
    double d = 0.0;
};

Vec3d operator+(const Vec3d& a, const Vec3d& b) {
    return {a.n + b.n, a.e + b.e, a.d + b.d};
}

Vec3d operator-(const Vec3d& a, const Vec3d& b) {
    return {a.n - b.n, a.e - b.e, a.d - b.d};
}

Vec3d operator*(const Vec3d& a, double scale) {
    return {a.n * scale, a.e * scale, a.d * scale};
}

double Dot(const Vec3d& a, const Vec3d& b) {
    return a.n * b.n + a.e * b.e + a.d * b.d;
}

double Norm(const Vec3d& a) {
    return std::sqrt(Dot(a, a));
}

struct Attitude {
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

using Mat3d = std::array<std::array<double, 3>, 3>;

Mat3d Mul3(const Mat3d& a, const Mat3d& b) {
    Mat3d out{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            for (std::size_t k = 0; k < 3; ++k) {
                out[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    return out;
}

Mat3d BodyToNed(const Attitude& att) {
    const double cr = std::cos(att.roll);
    const double sr = std::sin(att.roll);
    const double cp = std::cos(att.pitch);
    const double sp = std::sin(att.pitch);
    const double cy = std::cos(att.yaw);
    const double sy = std::sin(att.yaw);
    const Mat3d rz = {{{cy, -sy, 0.0}, {sy, cy, 0.0}, {0.0, 0.0, 1.0}}};
    const Mat3d ry = {{{cp, 0.0, sp}, {0.0, 1.0, 0.0}, {-sp, 0.0, cp}}};
    const Mat3d rx = {{{1.0, 0.0, 0.0}, {0.0, cr, -sr}, {0.0, sr, cr}}};
    return Mul3(Mul3(rz, ry), rx);
}

Vec3d Rotate(const Mat3d& r, const Vec3d& v) {
    return {r[0][0] * v.n + r[0][1] * v.e + r[0][2] * v.d,
            r[1][0] * v.n + r[1][1] * v.e + r[1][2] * v.d,
            r[2][0] * v.n + r[2][1] * v.e + r[2][2] * v.d};
}

/// NED 向量 → 机体 FRD（Rᵀ·v），分量槽位仍为 n/e/d = 前/右/下。
Vec3d ToBody(const Vec3d& ned, const Attitude& att) {
    const Mat3d r = BodyToNed(att);
    return {r[0][0] * ned.n + r[1][0] * ned.e + r[2][0] * ned.d,
            r[0][1] * ned.n + r[1][1] * ned.e + r[2][1] * ned.d,
            r[0][2] * ned.n + r[1][2] * ned.e + r[2][2] * ned.d};
}

Vec3d ForwardNed(const Attitude& att) {
    return Rotate(BodyToNed(att), Vec3d{1.0, 0.0, 0.0});
}

// ---- 测试消息构造 -----------------------------------------------------------

struct Observation {
    double px = 0.0;
    double py = 0.0;
    double forward_range = 0.0;
};

/// 由真实相对 NED 位置与姿态合成像素中心 + 机体系前向距离（针孔模型）。
Observation Synthesize(const Vec3d& rel_ned, const Attitude& att,
                       const TrackingCameraGroupConfig& cam) {
    const Vec3d b = ToBody(rel_ned, att);
    Observation obs;
    obs.forward_range = b.n;
    obs.px = cam.cx_px + cam.fx_px * (b.e / b.n);
    obs.py = cam.cy_px + cam.fy_px * (b.d / b.n);
    return obs;
}

common::FlightStateSnapshot MakeFlight(
    std::int64_t now_ms, const Attitude& att, const Vec3d& self_vel,
    std::int64_t attitude_time_ms = -1, std::int64_t local_position_time_ms = -1) {
    common::FlightStateSnapshot f;
    f.header.receive_time_ms = static_cast<std::uint64_t>(now_ms);
    f.attitude_valid = true;
    f.attitude_time_valid = true;
    f.attitude_time_ms = static_cast<std::uint64_t>(
        attitude_time_ms >= 0 ? attitude_time_ms : now_ms);
    f.roll_rad = static_cast<float>(att.roll);
    f.pitch_rad = static_cast<float>(att.pitch);
    f.yaw_rad = static_cast<float>(att.yaw);
    f.local_position_valid = true;
    f.local_position_time_valid = true;
    f.local_position_time_ms = static_cast<std::uint64_t>(
        local_position_time_ms >= 0 ? local_position_time_ms : now_ms);
    f.vx_mps = static_cast<float>(self_vel.n);
    f.vy_mps = static_cast<float>(self_vel.e);
    f.vz_mps = static_cast<float>(self_vel.d);
    return f;
}

common::VisualTargetStatus MakeVisual(
    std::uint64_t frame_sequence, std::int32_t track_id, double px, double py,
    std::uint64_t capture_time_ms, bool is_predicted = false,
    common::VisualTargetState state = common::VisualTargetState::kLocked) {
    common::VisualTargetStatus v;
    v.state = state;
    v.frame_sequence = frame_sequence;
    v.track_id = track_id;
    v.center_pixel_x = static_cast<float>(px);
    v.center_pixel_y = static_cast<float>(py);
    v.capture_time_ms = capture_time_ms;
    v.last_seen_ms = capture_time_ms;
    v.header.source_time_ms = capture_time_ms;
    v.header.receive_time_ms = capture_time_ms;
    v.valid = state == common::VisualTargetState::kLocked;
    v.is_predicted = is_predicted;
    return v;
}

common::StereoTargetDistance MakeDistance(
    std::uint64_t frame_sequence, std::uint32_t track_id, double forward_range,
    bool valid = true, bool is_predicted_reuse = false) {
    common::StereoTargetDistance d;
    d.frame_sequence = frame_sequence;
    d.track_id = track_id;
    d.forward_distance_m = static_cast<float>(forward_range);
    d.valid = valid;
    d.is_predicted_reuse = is_predicted_reuse;
    return d;
}

struct FrameInputs {
    common::FlightStateSnapshot flight;
    common::VisualTargetStatus visual;
    common::StereoTargetDistance distance;
};

/// 完整 LOS+range 帧：测量按采集时刻真值合成，flight 按当前时刻姿态/速度。
FrameInputs MakeFrame(const TrackingCameraGroupConfig& cam, std::int64_t now_ms,
                      std::int64_t capture_ms, std::uint64_t frame_sequence,
                      std::int32_t track_id, const Vec3d& rel_ned_at_capture,
                      const Attitude& att_capture, const Attitude& att_now,
                      const Vec3d& self_vel, bool with_range = true,
                      double noise_px_x = 0.0, double noise_px_y = 0.0,
                      double noise_range = 0.0) {
    FrameInputs f;
    f.flight = MakeFlight(now_ms, att_now, self_vel);
    const Observation obs =
        Synthesize(rel_ned_at_capture, att_capture, cam);
    f.visual = MakeVisual(frame_sequence, track_id,
                          obs.px + noise_px_x, obs.py + noise_px_y,
                          static_cast<std::uint64_t>(capture_ms));
    f.distance = MakeDistance(frame_sequence,
                              static_cast<std::uint32_t>(track_id),
                              obs.forward_range + noise_range);
    if (!with_range) {
        f.distance.valid = false;
    }
    return f;
}

/// 零姿态、本机静止的静态目标帧（供门控/超时类测试复用）。
RelativeTargetEstimate FeedStatic(RelativeTargetEstimator& est,
                                  const TrackingConfig& cfg,
                                  std::int64_t now_ms,
                                  std::uint64_t frame_sequence,
                                  std::int32_t track_id, const Vec3d& rel_ned,
                                  bool with_range = true) {
    const Attitude zero{};
    const Vec3d self{};
    const FrameInputs f =
        MakeFrame(cfg.camera, now_ms, now_ms, frame_sequence, track_id, rel_ned,
                  zero, zero, self, with_range);
    return est.Update(&f.flight, &f.visual, &f.distance,
                      static_cast<std::uint64_t>(now_ms));
}

// ---- 测试用例 ---------------------------------------------------------------

TEST(RelativeTargetEstimatorTest, ConstructsWithDefaultConfig) {
    TrackingConfig cfg;
    RelativeTargetEstimator estimator(cfg.camera, cfg.relative_estimator);
    const auto out = estimator.Update(nullptr, nullptr, nullptr, 1000);
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_FALSE(out.position_valid);
    EXPECT_FALSE(out.range_valid);
    EXPECT_FALSE(out.target_velocity_valid);
    EXPECT_EQ(out.receive_time_ms, 1000);
    EXPECT_EQ(out.measurement_age_ms, -1);
    EXPECT_EQ(out.range_age_ms, -1);
    EXPECT_EQ(out.track_id, 0u);
    EXPECT_EQ(out.frame_sequence, 0u);
}

TEST(RelativeTargetEstimatorTest, RejectsInvalidConfigAndCameraIntrinsics) {
    TrackingConfig cfg;
    EXPECT_NO_THROW(
        RelativeTargetEstimator(cfg.camera, cfg.relative_estimator));

    const auto expect_bad_config = [&](const std::function<void(
                                          TrackingRelativeEstimatorConfig&)>&
                                          mutate) {
        TrackingRelativeEstimatorConfig bad = cfg.relative_estimator;
        mutate(bad);
        EXPECT_THROW(RelativeTargetEstimator(cfg.camera, bad),
                     std::invalid_argument);
    };
    expect_bad_config([](auto& c) { c.max_coast_ms = 0; });
    expect_bad_config([](auto& c) { c.max_range_coast_ms = 0; });
    expect_bad_config([](auto& c) { c.max_position_std_m = 0.0; });
    expect_bad_config([](auto& c) { c.max_forward_std_m = -1.0; });
    expect_bad_config([](auto& c) { c.process_accel_std_mps2 = 0.0; });
    expect_bad_config([](auto& c) { c.los_angle_std_rad = 0.0; });
    expect_bad_config([](auto& c) { c.range_sigma_floor_m = 0.0; });
    expect_bad_config([](auto& c) { c.range_sigma_ratio = -0.1; });
    expect_bad_config([](auto& c) {
        c.measurement_gate_chi2 = std::numeric_limits<double>::quiet_NaN();
    });
    expect_bad_config([](auto& c) { c.init_confirm_frames = 0; });
    expect_bad_config([](auto& c) { c.reset_confirm_frames = 0; });
    expect_bad_config([](auto& c) { c.init_max_step_m = 0.0; });
    expect_bad_config([](auto& c) { c.reset_max_step_m = 0.0; });
    expect_bad_config([](auto& c) { c.min_range_m = 0.0; });
    expect_bad_config([](auto& c) { c.max_range_m = c.min_range_m; });
    expect_bad_config([](auto& c) { c.min_forward_m = -0.1; });
    expect_bad_config([](auto& c) { c.max_target_speed_mps = 0.0; });
    expect_bad_config([](auto& c) { c.range_bind_wait_ms = -1; });
    expect_bad_config([](auto& c) { c.range_bind_wait_ms = 251; });

    TrackingCameraGroupConfig bad_cam = cfg.camera;
    bad_cam.fx_px = 0.0;
    EXPECT_THROW(
        RelativeTargetEstimator(bad_cam, cfg.relative_estimator),
        std::invalid_argument);
    bad_cam = cfg.camera;
    bad_cam.cx_px = static_cast<double>(bad_cam.image_width) + 1.0;
    EXPECT_THROW(
        RelativeTargetEstimator(bad_cam, cfg.relative_estimator),
        std::invalid_argument);
    bad_cam = cfg.camera;
    bad_cam.image_height = 0;
    EXPECT_THROW(
        RelativeTargetEstimator(bad_cam, cfg.relative_estimator),
        std::invalid_argument);
}

TEST(RelativeTargetEstimatorTest, InitializesAndTracksNoiselessWithAttitude) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude att{0.12, -0.06, 0.25};
    const Vec3d p0{6.0, 0.8, -0.3};
    const Vec3d v_target{0.4, -0.2, 0.05};
    const Vec3d self_vel{0.0, 0.0, 0.0};
    const std::int64_t t0 = 10000;
    const std::int64_t step = 33;
    const std::int32_t track = 7;

    RelativeTargetEstimate out;
    for (int k = 0; k < 3; ++k) {
        const std::int64_t now = t0 + k * step;
        const Vec3d rel = p0 + v_target * (static_cast<double>(now - t0) / 1000.0);
        const FrameInputs f = MakeFrame(cfg.camera, now, now,
                                        static_cast<std::uint64_t>(10 + k),
                                        track, rel, att, att, self_vel);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(now));
        if (k < 2) {
            EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
            EXPECT_FALSE(out.position_valid);
            EXPECT_FALSE(out.range_valid);
        }
    }
    // 第三帧完成初始化：位置 = 最后确认帧，速度 = 端点差分（无噪声应精确）。
    const std::int64_t t_init = t0 + 2 * step;
    const Vec3d rel_init = p0 + v_target * (static_cast<double>(t_init - t0) / 1000.0);
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.target_velocity_valid);
    EXPECT_FALSE(out.is_coasting);
    EXPECT_EQ(out.track_id, static_cast<std::uint32_t>(track));
    EXPECT_EQ(out.frame_sequence, 12u);
    EXPECT_EQ(out.receive_time_ms, t_init);
    EXPECT_EQ(out.source_time_ms, t_init);
    EXPECT_EQ(out.last_update_time_ms, t_init);
    EXPECT_EQ(out.last_range_update_time_ms, t_init);
    EXPECT_EQ(out.measurement_age_ms, 0);
    EXPECT_EQ(out.range_age_ms, 0);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_NEAR(out.position_n_m, rel_init.n, 0.01);
    EXPECT_NEAR(out.position_e_m, rel_init.e, 0.01);
    EXPECT_NEAR(out.position_d_m, rel_init.d, 0.01);
    EXPECT_NEAR(out.target_velocity_n_mps, v_target.n, 0.02);
    EXPECT_NEAR(out.target_velocity_e_mps, v_target.e, 0.02);
    EXPECT_NEAR(out.target_velocity_d_mps, v_target.d, 0.02);
    EXPECT_NEAR(out.position_std_n_m, 0.3, 1e-9);
    EXPECT_NEAR(out.position_std_e_m, 0.3, 1e-9);
    EXPECT_NEAR(out.position_std_d_m, 0.3, 1e-9);
    EXPECT_NEAR(out.velocity_std_n_mps, 2.0, 1e-9);
    EXPECT_NEAR(out.velocity_std_e_mps, 2.0, 1e-9);
    EXPECT_NEAR(out.velocity_std_d_mps, 2.0, 1e-9);
    // 前向距离/斜距：按当前姿态的前向轴投影。
    const Vec3d fwd = ForwardNed(att);
    EXPECT_NEAR(out.forward_range_m, Dot(rel_init, fwd), 0.01);
    EXPECT_NEAR(out.forward_range_std_m, 0.3, 1e-9);
    EXPECT_NEAR(out.slant_range_m, Norm(rel_init), 0.01);

    // 继续无噪声跟踪：状态保持 Tracking、无拒绝/无 reset、位置/速度收敛到真值。
    for (int k = 3; k < 24; ++k) {
        const std::int64_t now = t0 + k * step;
        const Vec3d rel = p0 + v_target * (static_cast<double>(now - t0) / 1000.0);
        const FrameInputs f = MakeFrame(cfg.camera, now, now,
                                        static_cast<std::uint64_t>(10 + k),
                                        track, rel, att, att, self_vel);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(now));
    }
    const std::int64_t t_last = t0 + 23 * step;
    const Vec3d rel_last =
        p0 + v_target * (static_cast<double>(t_last - t0) / 1000.0);
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.target_velocity_valid);
    EXPECT_FALSE(out.is_coasting);
    EXPECT_EQ(out.track_id, static_cast<std::uint32_t>(track));
    EXPECT_EQ(out.frame_sequence, 33u);
    EXPECT_EQ(out.receive_time_ms, t_last);
    EXPECT_EQ(out.measurement_age_ms, 0);
    EXPECT_EQ(out.range_age_ms, 0);
    EXPECT_EQ(out.accepted_full_count, 22u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_LE(out.last_nis, cfg.relative_estimator.measurement_gate_chi2);
    EXPECT_NEAR(out.position_n_m, rel_last.n, 0.01);
    EXPECT_NEAR(out.position_e_m, rel_last.e, 0.01);
    EXPECT_NEAR(out.position_d_m, rel_last.d, 0.01);
    EXPECT_NEAR(out.target_velocity_n_mps, v_target.n, 0.02);
    EXPECT_NEAR(out.target_velocity_e_mps, v_target.e, 0.02);
    EXPECT_NEAR(out.target_velocity_d_mps, v_target.d, 0.02);
    EXPECT_NEAR(out.forward_range_m, Dot(rel_last, fwd), 0.01);
    EXPECT_NEAR(out.slant_range_m, Norm(rel_last), 0.01);
}

TEST(RelativeTargetEstimatorTest, ConvergesWithSmallNoise) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude att{0.08, -0.04, 0.3};
    const Vec3d p0{5.0, 0.5, -0.2};
    const Vec3d v_target{0.6, 0.3, -0.1};
    const Vec3d self_vel{1.0, -0.4, 0.1};
    const Vec3d rel_vel = v_target - self_vel;
    const std::int64_t t0 = 20000;
    const std::int64_t step = 33;
    const std::int64_t lag = 20;
    const int frames = 80;
    std::mt19937 rng(20261230u);
    std::normal_distribution<double> pixel_noise(0.0, 0.5);
    std::normal_distribution<double> range_noise(0.0, 0.015);

    RelativeTargetEstimate out;
    for (int k = 0; k < frames; ++k) {
        const std::int64_t now = t0 + k * step;
        const std::int64_t capture = now - lag;
        const double dt_now = static_cast<double>(now - t0) / 1000.0;
        const double dt_cap = static_cast<double>(capture - t0) / 1000.0;
        const Vec3d rel_now = p0 + rel_vel * dt_now;
        (void)rel_now;
        const Vec3d rel_cap = p0 + rel_vel * dt_cap;
        const FrameInputs f =
            MakeFrame(cfg.camera, now, capture,
                      static_cast<std::uint64_t>(100 + k), 3, rel_cap, att, att,
                      self_vel, true, pixel_noise(rng), pixel_noise(rng),
                      range_noise(rng));
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(now));
    }
    const std::int64_t t_last = t0 + (frames - 1) * step;
    const Vec3d rel_true =
        p0 + rel_vel * (static_cast<double>(t_last - t0) / 1000.0);
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.target_velocity_valid);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_LE(out.reject_count, 2u);
    EXPECT_GT(out.accepted_full_count, 60u);
    const Vec3d pos_err = Vec3d{out.position_n_m, out.position_e_m,
                                out.position_d_m} - rel_true;
    const Vec3d vel_err = Vec3d{out.target_velocity_n_mps,
                                out.target_velocity_e_mps,
                                out.target_velocity_d_mps} - v_target;
    EXPECT_LT(Norm(pos_err), 0.35);
    EXPECT_LT(Norm(vel_err), 0.8);
    EXPECT_GT(out.position_std_n_m, 0.0);
    EXPECT_LT(out.position_std_n_m, 0.5);
    EXPECT_GT(out.velocity_std_n_mps, 0.0);
    EXPECT_TRUE(std::isfinite(out.last_nis));
}

TEST(RelativeTargetEstimatorTest, RejectsOutliersAndResetsOnConsistentNewLevel) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{5.0, 0.0, 0.0};
    std::int64_t now = 30000 - 33;
    std::uint64_t seq = 0;
    const auto feed = [&](const Vec3d& q) {
        now += 33;
        ++seq;
        return FeedStatic(est, cfg, now, seq, 1, q, true);
    };
    RelativeTargetEstimate out;
    for (int i = 0; i < 3; ++i) {
        out = feed(p0);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    for (int i = 0; i < 10; ++i) {
        out = feed(p0);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    ASSERT_NEAR(out.position_n_m, p0.n, 0.05);

    // 单帧 6m 野值：NIS 拒绝、状态不被拉走、不计 reset、不刷新测距时间。
    const std::uint32_t full_before = out.accepted_full_count;
    const std::int64_t range_time_before = out.last_range_update_time_ms;
    out = feed({11.0, 0.2, 0.0});
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 1u);
    EXPECT_EQ(out.accepted_full_count, full_before);
    EXPECT_EQ(out.last_range_update_time_ms, range_time_before);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.2);
    EXPECT_NEAR(out.position_d_m, p0.d, 0.2);
    EXPECT_TRUE(out.position_valid);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    out = feed(p0);  // 正常帧恢复并清空候选/拒绝计数
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.accepted_full_count, full_before + 1u);

    // 连续 2 帧 0.5m 横向野值：均拒绝，不 upset 状态、不触发 reset。
    const std::uint32_t full_before_2 = out.accepted_full_count;
    out = feed({5.0, 0.5, 0.0});
    EXPECT_EQ(out.reject_count, 1u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.accepted_full_count, full_before_2);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.2);
    out = feed({5.0, 0.5, 0.0});
    EXPECT_EQ(out.reject_count, 2u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.accepted_full_count, full_before_2);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.2);
    out = feed(p0);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);

    // 连续 3 帧 6m 野值：仍拒绝；第 4 帧一致新水平才触发 reset。
    const std::uint32_t full_before_3 = out.accepted_full_count;
    const Vec3d new_level{11.0, 0.1, 0.0};
    for (int i = 0; i < 3; ++i) {
        out = feed(new_level);
        EXPECT_EQ(out.reset_count, 0u);
        EXPECT_EQ(out.accepted_full_count, full_before_3);
        EXPECT_NEAR(out.position_n_m, p0.n, 0.3);
        EXPECT_NEAR(out.position_e_m, p0.e, 0.3);
    }
    EXPECT_EQ(out.reject_count, 3u);
    const std::int64_t last_accepted_time = out.last_update_time_ms;
    out = feed(new_level);
    EXPECT_EQ(out.reset_count, 1u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.accepted_full_count, full_before_3 + 1u);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.target_velocity_valid);
    EXPECT_EQ(out.receive_time_ms, now);
    EXPECT_EQ(out.source_time_ms, now);
    EXPECT_EQ(out.last_update_time_ms, now);
    EXPECT_EQ(out.last_range_update_time_ms, now);
    EXPECT_NEAR(out.last_update_time_ms, last_accepted_time + 4 * 33, 0);
    EXPECT_EQ(out.measurement_age_ms, 0);
    EXPECT_EQ(out.range_age_ms, 0);
    EXPECT_EQ(out.frame_sequence, seq);
    EXPECT_NEAR(out.position_n_m, new_level.n, 0.2);
    EXPECT_NEAR(out.position_e_m, new_level.e, 0.2);
    EXPECT_NEAR(out.position_d_m, new_level.d, 0.2);
    EXPECT_NEAR(out.target_velocity_n_mps, 0.0, 0.2);
    EXPECT_NEAR(out.forward_range_m, new_level.n, 0.2);
    // reset 后在新水平继续正常跟踪，不重复 reset。
    for (int i = 0; i < 3; ++i) {
        out = feed(new_level);
        EXPECT_EQ(out.reset_count, 1u);
        EXPECT_EQ(out.reject_count, 0u);
    }
    EXPECT_EQ(out.accepted_full_count, full_before_3 + 4u);
    EXPECT_NEAR(out.position_n_m, new_level.n, 0.2);
}

TEST(RelativeTargetEstimatorTest, InconsistentResetCandidatesAreDiscarded) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{5.0, 0.0, 0.0};
    std::int64_t now = 33000 - 33;
    std::uint64_t seq = 0;
    const auto feed = [&](const Vec3d& q) {
        now += 33;
        ++seq;
        return FeedStatic(est, cfg, now, seq, 1, q, true);
    };
    RelativeTargetEstimate out;
    for (int i = 0; i < 3; ++i) {
        out = feed(p0);
    }
    for (int i = 0; i < 8; ++i) {
        out = feed(p0);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);

    // 3 帧 q1 超门：候选累计 3 帧，尚不 reset。
    const Vec3d q1{11.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i) {
        out = feed(q1);
    }
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 3u);
    // 2 帧 q2（与 q1 相差 2m > reset_max_step_m=1m）：旧候选丢弃，只保留 q2。
    const Vec3d q2{13.0, 0.0, 0.0};
    for (int i = 0; i < 2; ++i) {
        out = feed(q2);
    }
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 5u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.3);
    // 正常帧通过门控：清空候选与拒绝计数，不 reset。
    out = feed(p0);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    // 此前被丢弃的 q1 候选不会与后续 q1 累计：再 3 帧 q1 仍不 reset。
    for (int i = 0; i < 3; ++i) {
        out = feed(q1);
    }
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 3u);
    out = feed(p0);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
}

TEST(RelativeTargetEstimatorTest, LosOnlyUpdatesAndCoastTimeoutSemantics) {
    TrackingConfig cfg;
    cfg.relative_estimator.range_bind_wait_ms = 0;  // 本用例验证同步输入下立即 LOS-only
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.3, -0.1};
    std::int64_t now = 40000 - 33;
    std::uint64_t seq = 0;
    const auto feed = [&](const Vec3d& q, bool with_range) {
        now += 33;
        ++seq;
        return FeedStatic(est, cfg, now, seq, 2, q, with_range);
    };
    RelativeTargetEstimate out;
    for (int i = 0; i < 3; ++i) {
        out = feed(p0, true);
    }
    for (int i = 0; i < 3; ++i) {
        out = feed(p0, true);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    ASSERT_EQ(out.accepted_bearing_count, 0u);
    const std::uint32_t full_before = out.accepted_full_count;
    const std::int64_t range_time = out.last_range_update_time_ms;
    ASSERT_EQ(range_time, 40000 + 5 * 33);

    // 第 1 帧 LOS-only：接受方位更新，last_update 前进，last_range 不变；
    // 距完整测距年龄 33ms 内 range_valid 保持 true。
    out = feed(p0, false);
    EXPECT_EQ(out.accepted_bearing_count, 1u);
    EXPECT_EQ(out.accepted_full_count, full_before);
    EXPECT_EQ(out.last_range_update_time_ms, range_time);
    EXPECT_EQ(out.last_update_time_ms, now);
    EXPECT_EQ(out.measurement_age_ms, 0);
    EXPECT_EQ(out.range_age_ms, now - range_time);
    EXPECT_TRUE(out.is_coasting);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    // 无新完整测距且经历多帧后速度标准差超过 1.0 m/s，Coast 期间自动关闭前馈。
    EXPECT_FALSE(out.target_velocity_valid);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.2);
    EXPECT_NEAR(out.position_d_m, p0.d, 0.2);
    EXPECT_NEAR(out.forward_range_m, p0.n, 0.2);

    // 再 2 帧 LOS-only（range_age=99ms）：方位更新继续接受，range_valid 仍 true。
    out = feed(p0, false);
    out = feed(p0, false);
    EXPECT_EQ(out.accepted_bearing_count, 3u);
    EXPECT_EQ(out.accepted_full_count, full_before);
    EXPECT_EQ(out.range_age_ms, 99);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.position_valid);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.2);

    // 继续 LOS-only 直到完整测距年龄 > max_range_coast_ms(250)：仅 range 失效，
    // 位置仍有效（方位持续更新），状态降为 Coasting。
    for (int i = 0; i < 5; ++i) {
        out = feed(p0, false);  // 总帧序：6 完整 + 8 仅方位，now = 40429
    }
    EXPECT_EQ(now, 40000 + 13 * 33);
    EXPECT_EQ(out.accepted_bearing_count, 8u);
    EXPECT_EQ(out.last_update_time_ms, 40429);
    EXPECT_EQ(out.last_range_update_time_ms, range_time);
    EXPECT_EQ(out.range_age_ms, 264);
    EXPECT_GT(out.range_age_ms, cfg.relative_estimator.max_range_coast_ms);
    EXPECT_EQ(out.measurement_age_ms, 0);
    EXPECT_TRUE(out.position_valid);
    EXPECT_FALSE(out.range_valid);
    EXPECT_FALSE(out.target_velocity_valid);
    EXPECT_TRUE(out.is_coasting);
    EXPECT_EQ(out.state, RelativeEstimateState::kCoasting);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.forward_range_m, p0.n, 0.2);

    // LOS-only 方位野值（约 18° 偏移）：NIS 拒绝，不更新 last_update，不进 reset 候选。
    const Vec3d bad_los{6.0, 2.0, 0.0};
    out = feed(bad_los, false);
    EXPECT_EQ(out.reject_count, 1u);
    EXPECT_EQ(out.accepted_bearing_count, 8u);
    EXPECT_EQ(out.last_update_time_ms, 40429);
    EXPECT_EQ(out.measurement_age_ms, 33);
    EXPECT_FALSE(out.range_valid);
    EXPECT_TRUE(out.position_valid);
    EXPECT_EQ(out.state, RelativeEstimateState::kCoasting);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.2);

    // 完全无视觉：age=233ms 时 position 仍有效；age>max_coast_ms(250) 后 Invalid。
    const Attitude zero{};
    const Vec3d self{};
    const std::int64_t last_update = 40429;
    {
        const std::int64_t t = 40662;  // age = 233
        const auto flight = MakeFlight(t, zero, self);
        out = est.Update(&flight, nullptr, nullptr,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.measurement_age_ms, t - last_update);
        EXPECT_EQ(out.range_age_ms, t - range_time);
        EXPECT_TRUE(out.position_valid);
        EXPECT_FALSE(out.range_valid);
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_TRUE(out.is_coasting);
        EXPECT_EQ(out.state, RelativeEstimateState::kCoasting);
        EXPECT_NEAR(out.position_n_m, p0.n, 0.3);
    }
    {
        const std::int64_t t = 40713;  // age = 284 > 250
        const auto flight = MakeFlight(t, zero, self);
        out = est.Update(&flight, nullptr, nullptr,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.measurement_age_ms, 284);
        EXPECT_EQ(out.range_age_ms, t - range_time);
        EXPECT_FALSE(out.position_valid);
        EXPECT_FALSE(out.range_valid);
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_TRUE(out.is_coasting);
        EXPECT_EQ(out.state, RelativeEstimateState::kInvalid);
    }
}

TEST(RelativeTargetEstimatorTest, LosOnlyCannotInitializeWithoutRange) {
    TrackingConfig cfg;
    cfg.relative_estimator.range_bind_wait_ms = 0;  // 无测距立即走方位通道（不初始化）
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.3, 0.0};
    std::int64_t now = 85000 - 33;
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 1; seq <= 6; ++seq) {
        now += 33;
        out = FeedStatic(est, cfg, now, seq, 1, p0, false);
        EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        EXPECT_FALSE(out.position_valid);
        EXPECT_FALSE(out.range_valid);
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_TRUE(out.is_coasting == false);
        EXPECT_EQ(out.accepted_bearing_count, 0u);
        EXPECT_EQ(out.accepted_full_count, 0u);
        EXPECT_EQ(out.measurement_age_ms, -1);
        EXPECT_EQ(out.range_age_ms, -1);
    }
    // 之后完整测量仍能正常初始化（LOS-only 帧不污染 pending）。
    for (std::uint64_t seq = 7; seq <= 9; ++seq) {
        now += 33;
        out = FeedStatic(est, cfg, now, seq, 1, p0, true);
        if (seq < 9) {
            EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        }
    }
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.05);
}

TEST(RelativeTargetEstimatorTest, CoastsToInvalidWithoutMeasurements) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.0, 0.0};
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 1; seq <= 3; ++seq) {
        const std::int64_t t = 60000 + static_cast<std::int64_t>(seq - 1) * 33;
        out = FeedStatic(est, cfg, t, seq, 1, p0, true);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    const std::int64_t t_measure = 60066;
    const Attitude zero{};
    const Vec3d self{};

    {
        const std::int64_t t = 60100;  // age 34
        const auto flight = MakeFlight(t, zero, self);
        out = est.Update(&flight, nullptr, nullptr,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.measurement_age_ms, t - t_measure);
        EXPECT_EQ(out.range_age_ms, t - t_measure);
        EXPECT_TRUE(out.position_valid);
        EXPECT_TRUE(out.range_valid);
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_TRUE(out.is_coasting);
        EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
        EXPECT_NEAR(out.forward_range_m, p0.n, 0.2);
        EXPECT_NEAR(out.slant_range_m, p0.n, 0.2);
    }
    {
        const std::int64_t t = 60250;  // age 184
        const auto flight = MakeFlight(t, zero, self);
        out = est.Update(&flight, nullptr, nullptr,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.measurement_age_ms, 184);
        EXPECT_TRUE(out.position_valid);
        EXPECT_TRUE(out.range_valid);
        EXPECT_TRUE(out.is_coasting);
        EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    }
    {
        const std::int64_t t = 60350;  // age 284 > 250
        const auto flight = MakeFlight(t, zero, self);
        out = est.Update(&flight, nullptr, nullptr,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.measurement_age_ms, 284);
        EXPECT_EQ(out.range_age_ms, 284);
        EXPECT_FALSE(out.position_valid);
        EXPECT_FALSE(out.range_valid);
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_TRUE(out.is_coasting);
        EXPECT_EQ(out.state, RelativeEstimateState::kInvalid);
        EXPECT_EQ(out.accepted_full_count, 1u);
    }
    // 视觉 kLost（非 LOCKED）即使带有效距离也不更新、不重新初始化。
    {
        const std::int64_t t = 60383;
        const FrameInputs f =
            MakeFrame(cfg.camera, t, t, 10, 1, p0, zero, zero, self, true);
        auto visual = f.visual;
        visual.state = common::VisualTargetState::kLost;
        visual.valid = false;
        out = est.Update(&f.flight, &visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.state, RelativeEstimateState::kInvalid);
        EXPECT_EQ(out.accepted_full_count, 1u);
        EXPECT_EQ(out.reject_count, 0u);
        EXPECT_EQ(out.frame_sequence, 3u);
        EXPECT_EQ(out.track_id, 1u);
    }
    // 视觉 Coast（is_predicted=true）同样不更新、不推进帧序号。
    {
        const std::int64_t t = 60416;
        const FrameInputs f =
            MakeFrame(cfg.camera, t, t, 11, 1, p0, zero, zero, self, true);
        auto visual = f.visual;
        visual.is_predicted = true;
        out = est.Update(&f.flight, &visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.state, RelativeEstimateState::kInvalid);
        EXPECT_EQ(out.accepted_full_count, 1u);
        EXPECT_EQ(out.accepted_bearing_count, 0u);
        EXPECT_EQ(out.reject_count, 0u);
        EXPECT_EQ(out.frame_sequence, 3u);
        EXPECT_EQ(out.measurement_age_ms, t - t_measure);
    }
}

TEST(RelativeTargetEstimatorTest, PredictedOrNonLockedVisualNeverInitializes) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.0, 0.0};
    std::int64_t t = 82000;
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 1; seq <= 3; ++seq) {
        const FrameInputs f =
            MakeFrame(cfg.camera, t, t, seq, 1, p0, zero, zero, self, true);
        auto visual = f.visual;
        visual.is_predicted = true;
        out = est.Update(&f.flight, &visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        EXPECT_EQ(out.accepted_full_count, 0u);
        EXPECT_EQ(out.accepted_bearing_count, 0u);
        EXPECT_EQ(out.measurement_age_ms, -1);
        t += 33;
    }
    // 两个真实完整帧：若预测帧污染 pending 则此处会提前初始化；实际仍 Uninitialized。
    for (std::uint64_t seq = 4; seq <= 5; ++seq) {
        const FrameInputs f =
            MakeFrame(cfg.camera, t, t, seq, 1, p0, zero, zero, self, true);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        EXPECT_EQ(out.accepted_full_count, 0u);
        t += 33;
    }
    const FrameInputs f6 =
        MakeFrame(cfg.camera, t, t, 6, 1, p0, zero, zero, self, true);
    out = est.Update(&f6.flight, &f6.visual, &f6.distance,
                     static_cast<std::uint64_t>(t));
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.frame_sequence, 6u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.05);
}

TEST(RelativeTargetEstimatorTest, TrackChangeResetsImmediately) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.0, 0.0};
    const Vec3d q{7.0, 0.5, 0.0};
    const auto feed = [&](RelativeTargetEstimator& target, std::int64_t t,
                          std::uint64_t seq, std::int32_t track,
                          const Vec3d& rel) {
        const FrameInputs f = MakeFrame(cfg.camera, t, t, seq, track, rel, zero,
                                        zero, self, true);
        return target.Update(&f.flight, &f.visual, &f.distance,
                             static_cast<std::uint64_t>(t));
    };

    std::int64_t t = 70000;
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 1; seq <= 3; ++seq) {
        out = feed(est, t, seq, 5, p0);
        t += 33;
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    ASSERT_EQ(out.track_id, 5u);
    // 新 track_id：立即清空状态/计数，回到 Uninitialized，当前帧作为新 pending 首帧。
    out = feed(est, t, 10, 9, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.track_id, 9u);
    EXPECT_EQ(out.frame_sequence, 10u);
    EXPECT_FALSE(out.position_valid);
    EXPECT_FALSE(out.range_valid);
    EXPECT_FALSE(out.target_velocity_valid);
    EXPECT_EQ(out.accepted_full_count, 0u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.measurement_age_ms, -1);
    EXPECT_EQ(out.range_age_ms, -1);
    EXPECT_EQ(out.source_time_ms, 0);
    EXPECT_DOUBLE_EQ(out.position_n_m, 0.0);
    // 新轨道需重新攒满 3 帧确认，且位置来自新轨道测量而非旧状态。
    out = feed(est, t, 11, 9, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    out = feed(est, t, 12, 9, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.track_id, 9u);
    EXPECT_EQ(out.frame_sequence, 12u);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_NEAR(out.position_n_m, q.n, 0.1);
    EXPECT_NEAR(out.position_e_m, q.e, 0.1);
    EXPECT_NEAR(out.position_d_m, q.d, 0.1);

    // 未初始化阶段换轨同样清空旧 pending：否则旧 2 帧 + 新 1 帧会提前初始化。
    RelativeTargetEstimator est2(cfg.camera, cfg.relative_estimator);
    t = 71000;
    for (std::uint64_t seq = 1; seq <= 2; ++seq) {
        out = feed(est2, t, seq, 5, p0);
        t += 33;
        EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    }
    out = feed(est2, t, 10, 9, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.track_id, 9u);
    out = feed(est2, t, 11, 9, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.accepted_full_count, 0u);
    out = feed(est2, t, 12, 9, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_NEAR(out.position_n_m, q.n, 0.1);
    EXPECT_NEAR(out.position_e_m, q.e, 0.1);
}

TEST(RelativeTargetEstimatorTest, FrameSequenceRollbackResetsImmediately) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.0, 0.0};
    const Vec3d q{4.0, 1.0, 0.0};
    std::int64_t t = 80000;
    const auto feed = [&](std::uint64_t seq, const Vec3d& rel) {
        const FrameInputs f = MakeFrame(cfg.camera, t, t, seq, 3, rel, zero,
                                        zero, self, true);
        return est.Update(&f.flight, &f.visual, &f.distance,
                          static_cast<std::uint64_t>(t));
    };
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 10; seq <= 12; ++seq) {
        out = feed(seq, p0);
        t += 33;
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    ASSERT_EQ(out.frame_sequence, 12u);
    // frame_sequence 回退到 5：立即 Reset（计数清零、pending 从该帧重新累计）。
    out = feed(5, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.track_id, 3u);
    EXPECT_EQ(out.frame_sequence, 5u);
    EXPECT_FALSE(out.position_valid);
    EXPECT_FALSE(out.range_valid);
    EXPECT_FALSE(out.target_velocity_valid);
    EXPECT_EQ(out.accepted_full_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.measurement_age_ms, -1);
    EXPECT_EQ(out.range_age_ms, -1);
    EXPECT_DOUBLE_EQ(out.position_n_m, 0.0);
    out = feed(6, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    out = feed(7, q);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.frame_sequence, 7u);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_NEAR(out.position_n_m, q.n, 0.1);
    EXPECT_NEAR(out.position_e_m, q.e, 0.1);
    EXPECT_NEAR(out.position_d_m, q.d, 0.1);
}

TEST(RelativeTargetEstimatorTest, DuplicateFrameSequenceIsNotProcessedTwice) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.0, 0.0};
    std::int64_t t = 81000;
    const auto feed = [&](std::int64_t now, std::uint64_t seq,
                          const Vec3d& rel) {
        const FrameInputs f =
            MakeFrame(cfg.camera, now, now, seq, 1, rel, zero, zero, self, true);
        return est.Update(&f.flight, &f.visual, &f.distance,
                          static_cast<std::uint64_t>(now));
    };
    RelativeTargetEstimate out = feed(t, 1, p0);
    t += 33;
    out = feed(t, 2, p0);
    t += 33;
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    // 重复 frame_sequence=2（时间略晚）：不得重复入 pending，故仍只有 2 帧。
    out = feed(t + 10, 2, p0);
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.accepted_full_count, 0u);
    EXPECT_EQ(out.frame_sequence, 2u);
    EXPECT_EQ(out.measurement_age_ms, -1);
    // 第 3 个不同帧才初始化。
    t += 33;
    out = feed(t, 3, p0);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 1u);
    const std::int64_t last_update = out.last_update_time_ms;
    const std::uint32_t full_count = out.accepted_full_count;
    const double pos_n = out.position_n_m;
    // 跟踪后重复同一帧：不再次更新滤波、不刷新时间戳/计数。
    out = feed(t + 33, 3, {9.0, 0.0, 0.0});
    EXPECT_EQ(out.accepted_full_count, full_count);
    EXPECT_EQ(out.last_update_time_ms, last_update);
    EXPECT_EQ(out.last_range_update_time_ms, last_update);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.frame_sequence, 3u);
    EXPECT_DOUBLE_EQ(out.position_n_m, pos_n);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
}

TEST(RelativeTargetEstimatorTest, DistanceMismatchFallsBackToLosOnly) {
    TrackingConfig cfg;
    cfg.relative_estimator.range_bind_wait_ms = 0;  // 本用例验证失配立即退化
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.4, -0.2};
    const auto make_full = [&](std::int64_t t, std::uint64_t seq) {
        return MakeFrame(cfg.camera, t, t, seq, 4, p0, zero, zero, self, true);
    };
    RelativeTargetEstimate out;
    std::uint64_t seq = 0;
    std::int64_t t = 90000 - 33;
    for (int i = 0; i < 3; ++i) {
        t += 33;
        ++seq;
        const FrameInputs f = make_full(t, seq);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
    }
    for (int i = 0; i < 3; ++i) {
        t += 33;
        ++seq;
        const FrameInputs f = make_full(t, seq);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    // 3 帧初始化计 1 次接受 + 随后 3 帧正常完整更新 = 4。
    ASSERT_EQ(out.accepted_full_count, 4u);
    ASSERT_EQ(out.accepted_bearing_count, 0u);
    const std::int64_t range_time = out.last_range_update_time_ms;
    ASSERT_EQ(range_time, 90000 + 5 * 33);

    std::uint32_t bearing = 0;
    const auto feed_variant = [&](const std::function<void(
                                    common::StereoTargetDistance&)>& mutate) {
        ++seq;
        t += 33;
        FrameInputs f = make_full(t, seq);
        mutate(f.distance);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        ++bearing;
        // 测距绑定失败 → 仅方位更新：完整计数/测距时间不变，方位计数递增。
        EXPECT_EQ(out.accepted_full_count, 4u);
        EXPECT_EQ(out.accepted_bearing_count, bearing);
        EXPECT_EQ(out.reject_count, 0u);
        EXPECT_EQ(out.last_range_update_time_ms, range_time);
        EXPECT_EQ(out.last_update_time_ms, t);
        EXPECT_EQ(out.measurement_age_ms, 0);
        EXPECT_EQ(out.range_age_ms, t - range_time);
        EXPECT_TRUE(out.position_valid);
        // Coast 中速度协方差已超 max_velocity_std_mps，前馈必须关闭。
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_TRUE(out.is_coasting);
        EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
        EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
        EXPECT_NEAR(out.position_e_m, p0.e, 0.2);
        EXPECT_NEAR(out.position_d_m, p0.d, 0.2);
    };

    // ① 不同 track_id（测距 track=5 vs 视觉 track=4）。
    feed_variant([](common::StereoTargetDistance& d) { d.track_id = 5; });  // seq 7
    // ② 不同 frame_sequence（测距为上一帧）。
    feed_variant([&](common::StereoTargetDistance& d) {
        d.frame_sequence = seq - 1;
    });  // seq 8
    // ③ 预测复用标记。
    feed_variant([](common::StereoTargetDistance& d) {
        d.is_predicted_reuse = true;
    });  // seq 9
    // ④ valid=false。
    feed_variant([](common::StereoTargetDistance& d) { d.valid = false; });  // seq 10
    // ⑤ forward_distance_m 非有限。
    feed_variant([](common::StereoTargetDistance& d) {
        d.forward_distance_m = std::numeric_limits<float>::quiet_NaN();
    });  // seq 11
    // ⑥ 超出 max_range_m（>20m）。
    feed_variant([](common::StereoTargetDistance& d) {
        d.forward_distance_m = 20.5f;
    });  // seq 12
    // ⑦ 低于 min_range_m（<0.3m）。
    feed_variant([](common::StereoTargetDistance& d) {
        d.forward_distance_m = 0.2f;
    });  // seq 13
    ASSERT_EQ(out.accepted_bearing_count, 7u);

    // 测距 frame_sequence=0 视为未携带帧号，track 匹配即作为完整测量接受。
    {
        ++seq;
        t += 33;
        FrameInputs f = make_full(t, seq);
        f.distance.frame_sequence = 0;
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.accepted_full_count, 5u);
        EXPECT_EQ(out.accepted_bearing_count, 7u);
        EXPECT_EQ(out.last_range_update_time_ms, t);
        EXPECT_EQ(out.last_update_time_ms, t);
        EXPECT_EQ(out.reject_count, 0u);
        EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
        EXPECT_NEAR(out.position_n_m, p0.n, 0.2);
        EXPECT_NEAR(out.position_e_m, p0.e, 0.2);
        ++seq;
        t += 33;
    }

    // 视觉 is_predicted=true（Coast）：带合法测距也不更新任何计数/时间/帧序号。
    {
        FrameInputs f = make_full(t, seq);
        f.visual.is_predicted = true;
        f.distance.track_id = 4;
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.accepted_full_count, 5u);
        EXPECT_EQ(out.accepted_bearing_count, 7u);
        EXPECT_EQ(out.reject_count, 0u);
        EXPECT_EQ(out.last_update_time_ms, t - 33);
        EXPECT_EQ(out.last_range_update_time_ms, t - 33);
        EXPECT_EQ(out.frame_sequence, seq - 1);
        EXPECT_EQ(out.measurement_age_ms, 33);
        EXPECT_TRUE(out.position_valid);
        EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
        EXPECT_TRUE(out.is_coasting);
        ++seq;
        t += 33;
    }
    // 视觉 kLost（非 LOCKED）：同样不更新。
    {
        FrameInputs f = make_full(t, seq);
        f.visual.state = common::VisualTargetState::kLost;
        f.visual.valid = false;
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        EXPECT_EQ(out.accepted_full_count, 5u);
        EXPECT_EQ(out.accepted_bearing_count, 7u);
        EXPECT_EQ(out.reject_count, 0u);
        EXPECT_EQ(out.last_update_time_ms, t - 66);
        EXPECT_EQ(out.frame_sequence, seq - 2);
        EXPECT_TRUE(out.position_valid);
        EXPECT_TRUE(out.is_coasting);
    }
}

TEST(RelativeTargetEstimatorTest, CompensatesSelfVelocityAndAlignsCaptureTime) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude att{0.1, -0.05, 0.1};
    const Vec3d self_vel{2.0, -1.0, 0.2};
    const Vec3d target_vel{0.0, 0.0, 0.0};  // 目标相对地面静止
    const Vec3d rel_vel = target_vel - self_vel;
    const Vec3d p0{6.0, 0.5, -0.2};
    const std::int64_t t0 = 10000;
    const std::int64_t step = 33;
    const std::int64_t lag = 30;
    const int frames = 60;
    RelativeTargetEstimate out;
    for (int k = 0; k < frames; ++k) {
        const std::int64_t now = t0 + k * step;
        const std::int64_t capture = now - lag;
        const Vec3d rel_cap =
            p0 + rel_vel * (static_cast<double>(capture - t0) / 1000.0);
        const FrameInputs f =
            MakeFrame(cfg.camera, now, capture,
                      static_cast<std::uint64_t>(k + 1), 1, rel_cap, att, att,
                      self_vel, true);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(now));
    }
    const std::int64_t t_last = t0 + (frames - 1) * step;
    const Vec3d rel_true =
        p0 + rel_vel * (static_cast<double>(t_last - t0) / 1000.0);
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.target_velocity_valid);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    const Vec3d pos_err = Vec3d{out.position_n_m, out.position_e_m,
                                out.position_d_m} - rel_true;
    EXPECT_LT(Norm(pos_err), 0.3);
    // 若未做本机速度补偿，目标速度会收敛到 −v_self=(-2,1,-0.2)；正确应接近 0。
    EXPECT_LT(std::fabs(out.target_velocity_n_mps), 0.4);
    EXPECT_LT(std::fabs(out.target_velocity_e_mps), 0.4);
    EXPECT_LT(std::fabs(out.target_velocity_d_mps), 0.4);
    const Vec3d fwd = ForwardNed(att);
    EXPECT_NEAR(out.forward_range_m, Dot(rel_true, fwd), 0.3);
    EXPECT_NEAR(out.slant_range_m, Norm(rel_true), 0.3);
    EXPECT_LT(out.forward_range_std_m, cfg.relative_estimator.max_forward_std_m);
}

TEST(RelativeTargetEstimatorTest, YawInterpolationUsesShortestAngleAcrossWrap) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const TrackingCameraGroupConfig& cam = cfg.camera;
    const double roll = 0.05;
    const double pitch = 0.08;
    const std::int64_t t_base = 1000;
    const std::int64_t step = 33;
    const auto yaw_unwrapped = [&](std::int64_t t_ms) {
        return 3.02 + 0.5 * (static_cast<double>(t_ms - t_base) / 1000.0);
    };
    const auto yaw_wrapped = [&](std::int64_t t_ms) {
        const double y = yaw_unwrapped(t_ms);
        return std::atan2(std::sin(y), std::cos(y));
    };
    const auto rel_at = [&](std::int64_t t_ms) {
        const Attitude a{roll, pitch, yaw_unwrapped(t_ms)};
        return ForwardNed(a) * 5.0;
    };
    RelativeTargetEstimate out;
    for (int k = 0; k <= 10; ++k) {
        const std::int64_t now = t_base + k * step;
        const Attitude att_now{roll, pitch, yaw_wrapped(now)};
        const common::FlightStateSnapshot flight =
            MakeFlight(now, att_now, Vec3d{});
        if (k < 8) {
            out = est.Update(&flight, nullptr, nullptr,
                             static_cast<std::uint64_t>(now));
            EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
            continue;
        }
        // 采集时刻提前 15ms，落在两个历史样本之间（k=8 时跨 ±π 回绕）。
        const std::int64_t capture = now - 15;
        const Attitude att_capture{roll, pitch, yaw_unwrapped(capture)};
        const Observation obs =
            Synthesize(rel_at(capture), att_capture, cam);
        ASSERT_GT(obs.forward_range, 0.0);
        auto visual = MakeVisual(static_cast<std::uint64_t>(k), 1, obs.px,
                                 obs.py, static_cast<std::uint64_t>(capture));
        auto distance = MakeDistance(static_cast<std::uint64_t>(k), 1,
                                     obs.forward_range);
        out = est.Update(&flight, &visual, &distance,
                         static_cast<std::uint64_t>(now));
        if (k <= 9) {
            EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        }
    }
    // k=10（第 3 帧）完成初始化；采集时刻 yaw≈3.17（跨过 π）。
    const std::int64_t t_last = t_base + 10 * step;
    const Vec3d rel_true = rel_at(t_last);
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_TRUE(out.target_velocity_valid);
    EXPECT_EQ(out.track_id, 1u);
    EXPECT_EQ(out.frame_sequence, 10u);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.measurement_age_ms, 15);
    EXPECT_EQ(out.range_age_ms, 15);
    // 若 yaw 跨 ±π 时错误地做原始线性插值（3.14 → -3.10 会穿过 0），
    // 旋转后的位置会远离真值；最短角插值应接近 5·forward(yaw≈3.185)。
    EXPECT_LT(out.position_n_m, -4.0);
    const Vec3d pos_err = Vec3d{out.position_n_m, out.position_e_m,
                                out.position_d_m} - rel_true;
    EXPECT_LT(Norm(pos_err), 0.15);
    // 目标沿机体前向 5m 随姿态旋转；前向距离/斜距应保持约 5m。
    EXPECT_NEAR(out.forward_range_m, 5.0, 0.1);
    EXPECT_NEAR(out.slant_range_m, 5.0, 0.1);
    EXPECT_TRUE(out.range_valid);
    // 期望目标速度 = d/dt(5·forward(yaw))，yaw_rate=0.5 rad/s。
    const double yaw_last = yaw_unwrapped(t_last);
    const double cp = std::cos(pitch);
    const Vec3d v_expected{-2.5 * std::sin(yaw_last) * cp,
                           2.5 * std::cos(yaw_last) * cp, 0.0};
    const Vec3d v_err = Vec3d{out.target_velocity_n_mps,
                              out.target_velocity_e_mps,
                              out.target_velocity_d_mps} -
                        v_expected;
    EXPECT_LT(Norm(v_err), 0.2);
}

TEST(RelativeTargetEstimatorTest, UsesNearestAttitudeWhenCapturePrecedesHistory) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude att{0.0, 0.0, 0.5};
    const Vec3d p0{6.0, 0.5, 0.1};
    const Vec3d self{};
    RelativeTargetEstimate out;
    for (int k = 0; k < 3; ++k) {
        const std::int64_t now = 2000 + k * 33;
        // 三个采集时刻（1900/1933/1966）均早于首个姿态历史样本（2000）：
        // 历史不足时使用最近值（首个样本姿态 yaw=0.5）。
        const std::int64_t capture = 1900 + k * 33;
        const FrameInputs f =
            MakeFrame(cfg.camera, now, capture,
                      static_cast<std::uint64_t>(k + 1), 1, p0, att, att, self,
                      true);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(now));
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_EQ(out.measurement_age_ms, 100);  // now=2066, state_time=1966
    EXPECT_EQ(out.range_age_ms, 100);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.05);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.05);
    EXPECT_NEAR(out.position_d_m, p0.d, 0.05);
    EXPECT_NEAR(out.forward_range_m, Dot(p0, ForwardNed(att)), 0.05);
    EXPECT_NEAR(out.slant_range_m, Norm(p0), 0.05);
}

TEST(RelativeTargetEstimatorTest, SeparatesPositionAndRangeValidityGates) {
    const Vec3d p0{6.0, 0.0, 0.0};
    {
        // 位置标准差超限：即使刚完成完整更新（age=0）也判 Invalid。
        TrackingConfig cfg;
        cfg.relative_estimator.max_position_std_m = 0.1;
        RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
        RelativeTargetEstimate out;
        for (std::uint64_t seq = 1; seq <= 3; ++seq) {
            const std::int64_t t =
                86000 + static_cast<std::int64_t>(seq - 1) * 33;
            out = FeedStatic(est, cfg, t, seq, 1, p0, true);
        }
        EXPECT_EQ(out.state, RelativeEstimateState::kInvalid);
        EXPECT_FALSE(out.position_valid);
        EXPECT_FALSE(out.range_valid);
        EXPECT_FALSE(out.target_velocity_valid);
        EXPECT_EQ(out.measurement_age_ms, 0);
        EXPECT_EQ(out.range_age_ms, 0);
        EXPECT_NEAR(out.position_std_n_m, 0.3, 1e-9);
        EXPECT_GT(out.position_std_n_m, cfg.relative_estimator.max_position_std_m);
    }
    {
        // 前向标准差超限：range_valid=false，但位置仍有效，状态仍因完整测距
        // 新鲜而保持 Tracking（位置/距离有效性由独立标志表达）。
        TrackingConfig cfg;
        cfg.relative_estimator.max_forward_std_m = 0.1;
        RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
        RelativeTargetEstimate out;
        for (std::uint64_t seq = 1; seq <= 3; ++seq) {
            const std::int64_t t =
                86000 + static_cast<std::int64_t>(seq - 1) * 33;
            out = FeedStatic(est, cfg, t, seq, 1, p0, true);
        }
        EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
        EXPECT_TRUE(out.position_valid);
        EXPECT_FALSE(out.range_valid);
        EXPECT_TRUE(out.target_velocity_valid);
        EXPECT_EQ(out.measurement_age_ms, 0);
        EXPECT_EQ(out.range_age_ms, 0);
        EXPECT_NEAR(out.forward_range_std_m, 0.3, 1e-9);
        EXPECT_GT(out.forward_range_std_m, cfg.relative_estimator.max_forward_std_m);
    }
}

TEST(RelativeTargetEstimatorTest,
     ResetClearsTargetStateAndKeepsSelfHistoryForReacquisition) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.0, 0.0};
    const Vec3d q{12.0, 0.0, 0.0};
    std::int64_t t = 87000;
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 1; seq <= 3; ++seq) {
        out = FeedStatic(est, cfg, t, seq, 1, p0, true);
        t += 33;
    }
    ASSERT_EQ(out.accepted_full_count, 1u);
    out = FeedStatic(est, cfg, t, 4, 1, p0, true);
    t += 33;
    ASSERT_EQ(out.accepted_full_count, 2u);
    // 3 帧超门候选（6m 偏移）未达 4 帧：reject_count=3、reset_count=0。
    for (std::uint64_t seq = 5; seq <= 7; ++seq) {
        out = FeedStatic(est, cfg, t, seq, 1, q, true);
        t += 33;
    }
    ASSERT_EQ(out.reject_count, 3u);
    ASSERT_EQ(out.reset_count, 0u);
    ASSERT_EQ(out.accepted_full_count, 2u);

    est.Reset();
    out = est.Update(nullptr, nullptr, nullptr, static_cast<std::uint64_t>(t));
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.track_id, 0u);
    EXPECT_EQ(out.frame_sequence, 0u);
    EXPECT_FALSE(out.position_valid);
    EXPECT_FALSE(out.range_valid);
    EXPECT_FALSE(out.target_velocity_valid);
    EXPECT_FALSE(out.is_coasting);
    EXPECT_EQ(out.accepted_full_count, 0u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_EQ(out.last_nis, 0.0);
    EXPECT_EQ(out.source_time_ms, 0);
    EXPECT_EQ(out.last_update_time_ms, 0);
    EXPECT_EQ(out.last_range_update_time_ms, 0);
    EXPECT_EQ(out.measurement_age_ms, -1);
    EXPECT_EQ(out.range_age_ms, -1);
    EXPECT_DOUBLE_EQ(out.position_n_m, 0.0);
    EXPECT_DOUBLE_EQ(out.slant_range_m, 0.0);
    EXPECT_DOUBLE_EQ(out.forward_range_m, 0.0);

    // Reset 只清目标状态/计数，保留最近 2s 自机姿态与速度历史：即使本拍暂时
    // 没有 flight 输入，也能把新视觉帧按采集时刻姿态对齐并重新建轨。
    for (std::uint64_t seq = 30; seq <= 32; ++seq) {
        const FrameInputs f = MakeFrame(cfg.camera, t, t, seq, 2, p0, zero,
                                        zero, self, true);
        out = est.Update(nullptr, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
        t += 33;
        if (seq < 32) {
            EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        }
    }
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.track_id, 2u);
    EXPECT_EQ(out.frame_sequence, 32u);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.reject_count, 0u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.05);
}

TEST(RelativeTargetEstimatorTest, LongGapDropsStateAndReacquiresFromPending) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.0, 0.0};
    const Vec3d q{7.0, 1.0, 0.0};
    RelativeTargetEstimate out;
    for (std::uint64_t seq = 1; seq <= 3; ++seq) {
        const std::int64_t t = 95000 + static_cast<std::int64_t>(seq - 1) * 33;
        out = FeedStatic(est, cfg, t, seq, 1, p0, true);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    ASSERT_EQ(out.accepted_full_count, 1u);
    ASSERT_EQ(out.last_range_update_time_ms, 95066);

    // 距状态时间 1034ms（>1s 上限）的完整测量：旧滤波状态丢弃，重新进入确认，
    // 当前帧仅作为新 pending 首帧（不直接初始化、不沿用旧水平）。
    out = FeedStatic(est, cfg, 96100, 4, 1, q, true);
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.frame_sequence, 4u);
    EXPECT_EQ(out.track_id, 1u);
    EXPECT_FALSE(out.position_valid);
    EXPECT_FALSE(out.range_valid);
    EXPECT_EQ(out.accepted_full_count, 1u);  // 累计计数保留，未新增接受
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.measurement_age_ms, -1);
    EXPECT_EQ(out.range_age_ms, -1);
    EXPECT_DOUBLE_EQ(out.position_n_m, 0.0);

    out = FeedStatic(est, cfg, 96133, 5, 1, q, true);
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.accepted_full_count, 1u);
    out = FeedStatic(est, cfg, 96166, 6, 1, q, true);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 2u);
    EXPECT_EQ(out.reset_count, 0u);
    EXPECT_EQ(out.frame_sequence, 6u);
    EXPECT_EQ(out.measurement_age_ms, 0);
    EXPECT_EQ(out.range_age_ms, 0);
    EXPECT_NEAR(out.position_n_m, q.n, 0.05);
    EXPECT_NEAR(out.position_e_m, q.e, 0.05);
    EXPECT_NEAR(out.position_d_m, q.d, 0.05);
}

TEST(RelativeTargetEstimatorTest, OverspeedInitialVelocityIsZeroedWithInflatedVariance) {
    TrackingConfig cfg;
    cfg.relative_estimator.init_max_step_m = 3.0;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    RelativeTargetEstimate out;
    // 横向 25m/s（> max_target_speed_mps=20）：相邻相对位置步长 0.825m < 3m，
    // 可完成确认；端点差分得到 25m/s 属不合理初速度 → 置 0 并放大速度方差。
    for (int k = 0; k < 3; ++k) {
        const std::int64_t t = 97000 + k * 33;
        const Vec3d rel{10.0, 0.825 * static_cast<double>(k), 0.0};
        const FrameInputs f = MakeFrame(cfg.camera, t, t,
                                        static_cast<std::uint64_t>(k + 1), 1,
                                        rel, zero, zero, self, true);
        out = est.Update(&f.flight, &f.visual, &f.distance,
                         static_cast<std::uint64_t>(t));
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_DOUBLE_EQ(out.target_velocity_n_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.target_velocity_e_mps, 0.0);
    EXPECT_DOUBLE_EQ(out.target_velocity_d_mps, 0.0);
    const double inflated_std =
        std::max(cfg.relative_estimator.max_target_speed_mps, 2.0);
    EXPECT_NEAR(out.velocity_std_n_mps, inflated_std, 1e-9);
    EXPECT_NEAR(out.velocity_std_e_mps, inflated_std, 1e-9);
    EXPECT_NEAR(out.velocity_std_d_mps, inflated_std, 1e-9);
    EXPECT_NEAR(out.position_n_m, 10.0, 0.05);
    EXPECT_NEAR(out.position_e_m, 1.65, 0.05);
    EXPECT_NEAR(out.position_d_m, 0.0, 0.05);
}

TEST(RelativeTargetEstimatorTest, InvalidVisualFramesAreIgnored) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Attitude zero{};
    const Vec3d self{};
    const Vec3d p0{6.0, 0.0, 0.0};
    RelativeTargetEstimate out;
    const auto feed_custom = [&](std::int64_t t, std::uint64_t seq,
                                 const std::function<void(
                                     common::VisualTargetStatus&)>& mutate) {
        FrameInputs f =
            MakeFrame(cfg.camera, t, t, seq, 1, p0, zero, zero, self, true);
        mutate(f.visual);
        return est.Update(&f.flight, &f.visual, &f.distance,
                          static_cast<std::uint64_t>(t));
    };
    // ① center 非有限。
    out = feed_custom(98000, 1, [](common::VisualTargetStatus& v) {
        v.center_pixel_x = std::numeric_limits<float>::quiet_NaN();
    });
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.frame_sequence, 0u);
    // ② track_id < 0。
    out = feed_custom(98033, 2, [](common::VisualTargetStatus& v) {
        v.track_id = -1;
    });
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.frame_sequence, 0u);
    EXPECT_EQ(out.track_id, 0u);
    // ③ frame_sequence == 0。
    out = feed_custom(98066, 0, [](common::VisualTargetStatus&) {});
    EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
    EXPECT_EQ(out.frame_sequence, 0u);
    EXPECT_EQ(out.accepted_full_count, 0u);
    // 无效帧不进入 pending：两个真实完整帧后仍未初始化，第三帧才初始化。
    for (std::uint64_t seq = 4; seq <= 5; ++seq) {
        const std::int64_t t = 98066 + static_cast<std::int64_t>(seq - 3) * 33;
        out = FeedStatic(est, cfg, t, seq, 1, p0, true);
        EXPECT_EQ(out.state, RelativeEstimateState::kUninitialized);
        EXPECT_EQ(out.accepted_full_count, 0u);
    }
    out = FeedStatic(est, cfg, 98165, 6, 1, p0, true);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.frame_sequence, 6u);
    EXPECT_EQ(out.track_id, 1u);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.05);
}

TEST(RelativeTargetEstimatorTest,
     AsyncVisualBeforeDistanceInitializesAndKeepsFullUpdates) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.8, -0.2};
    const Attitude zero{};
    const Vec3d self{};
    const std::int64_t t0 = 120000;
    RelativeTargetEstimate out;

    // 生产时序：视觉帧 N 在本拍到达，同帧双目距离 N 在下一拍才到达。
    // 每拍传入 visual(N+1) + distance(N)，持续 11 拍；不得丢弃任何一帧的
    // 完整测距，且必须能在异步输入下完成 3 帧初始化。
    for (int tick = 0; tick <= 10; ++tick) {
        const std::int64_t now = t0 + tick * 33;
        const std::uint64_t visual_seq = static_cast<std::uint64_t>(tick + 1);
        FrameInputs current = MakeFrame(cfg.camera, now, now, visual_seq, 7, p0,
                                       zero, zero, self, true);
        common::StereoTargetDistance stale_distance;
        stale_distance.valid = false;
        const common::StereoTargetDistance* distance =
            tick == 0 ? &stale_distance : nullptr;
        if (tick > 0) {
            const std::int64_t prev_time = t0 + (tick - 1) * 33;
            FrameInputs previous =
                MakeFrame(cfg.camera, prev_time, prev_time,
                          static_cast<std::uint64_t>(tick), 7, p0, zero,
                          zero, self, true);
            stale_distance = previous.distance;
            distance = &stale_distance;
        }
        out = est.Update(&current.flight, &current.visual, distance,
                         static_cast<std::uint64_t>(now));
    }
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_EQ(out.accepted_full_count, 8u);  // 初始化 1 + 帧 4..10 共 7 次更新
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.frame_sequence, 10u);
    EXPECT_EQ(out.measurement_age_ms, 33);
    EXPECT_EQ(out.range_age_ms, 33);
    EXPECT_NEAR(out.position_n_m, p0.n, 0.1);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.1);
    EXPECT_NEAR(out.forward_range_m, p0.n, 0.1);
}

TEST(RelativeTargetEstimatorTest, SameFrameRangeWithinBindWaitCompletesFullUpdate) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.4, 0.0};
    const Attitude zero{};
    const Vec3d self{};
    RelativeTargetEstimate out;
    for (int i = 0; i < 3; ++i) {
        const std::int64_t t = 130000 + i * 33;
        out = FeedStatic(est, cfg, t, static_cast<std::uint64_t>(i + 1), 3, p0,
                         true);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    ASSERT_EQ(out.accepted_full_count, 1u);

    // 视觉帧 4 先到（无测距）：进入等待，不立即消费成 LOS-only。
    const std::int64_t t4 = 130099;
    const FrameInputs frame4 =
        MakeFrame(cfg.camera, t4, t4, 4, 3, p0, zero, zero, self, true);
    common::StereoTargetDistance unavailable;
    unavailable.valid = false;
    out = est.Update(&frame4.flight, &frame4.visual, &unavailable,
                     static_cast<std::uint64_t>(t4));
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.frame_sequence, 3u);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);

    // 33ms 后（小于 range_bind_wait_ms=100）同帧测距到达：补做完整测量。
    const std::int64_t t4_late = t4 + 33;
    const FrameInputs flight_now =
        MakeFrame(cfg.camera, t4_late, t4, 4, 3, p0, zero, zero, self, true);
    out = est.Update(&flight_now.flight, &frame4.visual, &frame4.distance,
                     static_cast<std::uint64_t>(t4_late));
    EXPECT_EQ(out.accepted_full_count, 2u);
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.frame_sequence, 4u);
    EXPECT_EQ(out.measurement_age_ms, 33);
    EXPECT_EQ(out.range_age_ms, 33);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.range_valid);
    EXPECT_NEAR(out.position_e_m, p0.e, 0.1);
}

TEST(RelativeTargetEstimatorTest, LosOnlyFallbackAfterRangeBindWaitExpires) {
    TrackingConfig cfg;
    RelativeTargetEstimator est(cfg.camera, cfg.relative_estimator);
    const Vec3d p0{6.0, 0.2, 0.0};
    const Attitude zero{};
    const Vec3d self{};
    RelativeTargetEstimate out;
    for (int i = 0; i < 3; ++i) {
        const std::int64_t t = 140000 + i * 33;
        out = FeedStatic(est, cfg, t, static_cast<std::uint64_t>(i + 1), 4, p0,
                         true);
    }
    ASSERT_EQ(out.state, RelativeEstimateState::kTracking);
    const std::int64_t t4 = 140099;
    const FrameInputs frame4 =
        MakeFrame(cfg.camera, t4, t4, 4, 4, p0, zero, zero, self, true);
    common::StereoTargetDistance unavailable;
    unavailable.valid = false;
    // 到达时入队，等待未满不消费。
    out = est.Update(&frame4.flight, &frame4.visual, &unavailable,
                     static_cast<std::uint64_t>(t4));
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.frame_sequence, 3u);
    // 等待 66ms：仍未退化。
    out = est.Update(&frame4.flight, &frame4.visual, &unavailable,
                     static_cast<std::uint64_t>(t4 + 66));
    EXPECT_EQ(out.accepted_bearing_count, 0u);
    EXPECT_EQ(out.frame_sequence, 3u);
    // 等待达到 100ms：没有完整测距，退化为 LOS-only 并释放帧。
    const std::int64_t t_fallback = t4 + 100;
    out = est.Update(&frame4.flight, &frame4.visual, &unavailable,
                     static_cast<std::uint64_t>(t_fallback));
    EXPECT_EQ(out.accepted_full_count, 1u);
    EXPECT_EQ(out.accepted_bearing_count, 1u);
    EXPECT_EQ(out.frame_sequence, 4u);
    EXPECT_EQ(out.measurement_age_ms, 100);
    EXPECT_TRUE(out.position_valid);
    EXPECT_TRUE(out.is_coasting);
    EXPECT_EQ(out.state, RelativeEstimateState::kTracking);
}

}  // namespace
