#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "control/approach_speed_law.h"
#include "control/fence_geometry.h"
#include "control/return_speed_law.h"

#include "../common/property_test.h"

namespace {

using namespace drone;
using namespace drone::control;
using drone::test::CheckStatefulProperty;
using drone::test::PbtConfig;

bool IsFinite(double v) { return std::isfinite(v); }

// =============================================================================
// 1. ApproachSpeedLaw 速度包络与数值安全不变量测试
// =============================================================================

struct ApproachStep {
    bool do_reset = false;
    bool own_valid = true;
    bool target_valid = true;
    double own_n = 0.0;
    double own_e = 0.0;
    double own_d = -10.0;
    double own_vn = 0.0;
    double own_ve = 0.0;
    double own_vd = 0.0;
    double tgt_n = 20.0;
    double tgt_e = 5.0;
    double tgt_d = -12.0;
    double tgt_vn = 0.0;
    double tgt_ve = 0.0;
    double tgt_vd = 0.0;
    int64_t dt_ms = 50;
    int64_t sample_lag_ms = 0;
};

TEST(ApproachSpeedLawPbt, BoundedVelocityAndNoNaNUnderRandomTrajectories) {
    PbtConfig cfg;
    cfg.trials = 150;
    cfg.min_steps = 30;
    cfg.max_steps = 100;
    cfg.base_seed = 0xA9900001ULL;

    auto gen = [](std::mt19937_64& rng) -> ApproachStep {
        std::bernoulli_distribution reset_dist(0.04);
        std::bernoulli_distribution valid_dist(0.92);
        std::uniform_real_distribution<double> pos_dist(-200.0, 200.0);
        std::uniform_real_distribution<double> alt_dist(-50.0, 0.0);
        std::uniform_real_distribution<double> vel_dist(-18.0, 18.0);
        std::uniform_real_distribution<double> vz_dist(-5.0, 5.0);
        std::uniform_int_distribution<int64_t> dt_dist(-20, 500);
        std::uniform_int_distribution<int64_t> lag_dist(0, 600);

        ApproachStep s;
        s.do_reset = reset_dist(rng);
        s.own_valid = valid_dist(rng);
        s.target_valid = valid_dist(rng);
        s.own_n = pos_dist(rng);
        s.own_e = pos_dist(rng);
        s.own_d = alt_dist(rng);
        s.own_vn = vel_dist(rng);
        s.own_ve = vel_dist(rng);
        s.own_vd = vz_dist(rng);
        s.tgt_n = pos_dist(rng);
        s.tgt_e = pos_dist(rng);
        s.tgt_d = alt_dist(rng);
        s.tgt_vn = vel_dist(rng);
        s.tgt_ve = vel_dist(rng);
        s.tgt_vd = vz_dist(rng);
        s.dt_ms = dt_dist(rng);
        s.sample_lag_ms = lag_dist(rng);
        return s;
    };

    auto run = [](const std::vector<ApproachStep>& steps)
        -> std::optional<std::string> {
        ApproachSpeedLawConfig lcfg;
        lcfg.Validate();
        const double max_speed_mps = 10.0;
        ApproachSpeedLaw law(lcfg, max_speed_mps);
        int64_t now_ms = 10000;
        bool has_prev_out = false;
        double prev_horiz_speed = 0.0;
        double prev_abs_vd = 0.0;

        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& s = steps[i];
            now_ms += s.dt_ms;
            if (s.do_reset) {
                law.Reset();
                has_prev_out = false;
                prev_horiz_speed = 0.0;
                prev_abs_vd = 0.0;
                continue;
            }
            ApproachInput in;
            in.own_valid = s.own_valid;
            in.target_valid = s.target_valid;
            in.own_n_m = s.own_n;
            in.own_e_m = s.own_e;
            in.own_d_m = s.own_d;
            in.own_vn_mps = s.own_vn;
            in.own_ve_mps = s.own_ve;
            in.own_vd_mps = s.own_vd;
            in.target_n_m = s.tgt_n;
            in.target_e_m = s.tgt_e;
            in.target_d_m = s.tgt_d;
            in.target_vn_mps = s.tgt_vn;
            in.target_ve_mps = s.tgt_ve;
            in.target_vd_mps = s.tgt_vd;
            in.target_sample_ms = now_ms - s.sample_lag_ms;

            const ApproachOutput out = law.Update(in, now_ms);
            if (!s.own_valid || !s.target_valid) {
                if (out.valid) {
                    return "步骤 " + std::to_string(i) +
                           ": 输入无效却输出 valid=true";
                }
                continue;
            }
            if (!out.valid) {
                return "步骤 " + std::to_string(i) +
                       ": 有效输入下输出 valid=false";
            }
            if (!IsFinite(out.v_n_mps) || !IsFinite(out.v_e_mps) ||
                !IsFinite(out.v_d_mps) || !IsFinite(out.ref_n_m) ||
                !IsFinite(out.ref_e_m) || !IsFinite(out.ref_d_m) ||
                !IsFinite(out.distance_m) || !IsFinite(out.closing_mps)) {
                return "步骤 " + std::to_string(i) + ": 输出出现 NaN/Inf";
            }
            const double horiz_speed = std::hypot(out.v_n_mps, out.v_e_mps);
            const double abs_vd = std::fabs(out.v_d_mps);
            // 不变量：包络内永不越限；若首拍初始速度超限，slew 只能单调向包络收敛
            const double horiz_bound =
                has_prev_out ? std::max(max_speed_mps, prev_horiz_speed)
                             : std::max(max_speed_mps,
                                        std::hypot(s.own_vn, s.own_ve));
            const double vd_bound =
                has_prev_out ? std::max(lcfg.vertical_speed_cap_mps, prev_abs_vd)
                             : std::max(lcfg.vertical_speed_cap_mps,
                                        std::fabs(s.own_vd));
            if (horiz_speed > horiz_bound + 1e-4) {
                return "步骤 " + std::to_string(i) +
                       ": 水平输出速率越限 " + std::to_string(horiz_speed) +
                       " > " + std::to_string(horiz_bound);
            }
            if (abs_vd > vd_bound + 1e-4) {
                return "步骤 " + std::to_string(i) +
                       ": 垂直输出速率越限 " + std::to_string(abs_vd) +
                       " > " + std::to_string(vd_bound);
            }
            if (out.distance_m < -1e-9) {
                return "步骤 " + std::to_string(i) + ": distance_m 为负";
            }
            has_prev_out = true;
            prev_horiz_speed = horiz_speed;
            prev_abs_vd = abs_vd;
        }
        return std::nullopt;
    };

    auto fmt = [](const ApproachStep& s) {
        std::ostringstream oss;
        if (s.do_reset) {
            oss << "Reset";
        } else {
            oss << "Step(valid=" << s.own_valid << "/" << s.target_valid
                << ", dt=" << s.dt_ms << "ms, lag=" << s.sample_lag_ms << "ms)";
        }
        return oss.str();
    };

    CheckStatefulProperty("ApproachSpeedLaw 速度包络与数值安全不变量",
                          cfg, gen, run, fmt);
}

// =============================================================================
// 2. ReturnSpeedLaw 速度剖面下界/上界与无效隔离不变量测试
// =============================================================================

struct ReturnStep {
    bool do_reset = false;
    bool valid = true;
    double remaining_m = 20.0;
    double ground_speed_mps = 2.0;
    double dt_s = 0.05;
};

TEST(ReturnSpeedLawPbt, BoundedPositiveSpeedCapAndInvalidInputIsolation) {
    PbtConfig cfg;
    cfg.trials = 180;
    cfg.min_steps = 30;
    cfg.max_steps = 120;
    cfg.base_seed = 0x51200002ULL;

    auto gen = [](std::mt19937_64& rng) -> ReturnStep {
        std::bernoulli_distribution reset_dist(0.05);
        std::bernoulli_distribution valid_dist(0.90);
        std::uniform_real_distribution<double> rem_dist(-2.0, 150.0);
        std::uniform_real_distribution<double> spd_dist(-1.0, 18.0);
        std::uniform_real_distribution<double> dt_dist(-0.05, 0.5);
        ReturnStep s;
        s.do_reset = reset_dist(rng);
        s.valid = valid_dist(rng);
        s.remaining_m = rem_dist(rng);
        s.ground_speed_mps = spd_dist(rng);
        s.dt_s = dt_dist(rng);
        return s;
    };

    auto run = [](const std::vector<ReturnStep>& steps)
        -> std::optional<std::string> {
        ReturnSpeedLawConfig lcfg;
        ReturnSpeedState state;
        const double min_floor =
            std::min(kReturnSpeedMinCapMps, lcfg.cruise_mps);

        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& s = steps[i];
            if (s.do_reset) {
                ResetReturnSpeedState(state);
                if (state.initialized || state.prev_speed_mps != 0.0) {
                    return "步骤 " + std::to_string(i) + ": Reset 后状态未清空";
                }
                continue;
            }
            const ReturnSpeedState before = state;
            ReturnSpeedInput in;
            in.valid = s.valid;
            in.remaining_m = s.remaining_m;
            in.ground_speed_mps = s.ground_speed_mps;
            in.dt_s = s.dt_s;

            const auto out = ComputeReturnSpeed(lcfg, in, state);
            if (!s.valid) {
                if (out.valid || state.initialized != before.initialized ||
                    state.prev_speed_mps != before.prev_speed_mps) {
                    return "步骤 " + std::to_string(i) +
                           ": valid=false 时意外输出或污染了状态";
                }
                continue;
            }
            if (!out.valid || !IsFinite(out.speed_mps)) {
                return "步骤 " + std::to_string(i) +
                       ": 有效输入下输出无效或非有限";
            }
            // 不变量 1：有效限速恒 >= min_floor（避免 0 触发控制器解除相位限速）
            if (out.speed_mps < min_floor - 1e-9) {
                return "步骤 " + std::to_string(i) +
                       ": 输出限速低于下界 " + std::to_string(out.speed_mps);
            }
            // 不变量 2：输出绝不超过 max(cruise, ground_speed)
            const double upper =
                std::max(lcfg.cruise_mps, std::max(0.0, s.ground_speed_mps));
            if (out.speed_mps > upper + 1e-6) {
                return "步骤 " + std::to_string(i) +
                       ": 输出速率超出上界 " + std::to_string(out.speed_mps) +
                       " > " + std::to_string(upper);
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const ReturnStep& s) {
        std::ostringstream oss;
        oss << (s.do_reset ? "Reset" : "Compute")
            << "(valid=" << s.valid << ", rem=" << s.remaining_m
            << ", spd=" << s.ground_speed_mps << ", dt=" << s.dt_s << ")";
        return oss.str();
    };

    CheckStatefulProperty("ReturnSpeedLaw 速度剖面上下界与隔离不变量",
                          cfg, gen, run, fmt);
}

// =============================================================================
// 3. 多边形围栏几何不变量测试（覆盖凸多边形 + L 形凹多边形）
// =============================================================================

struct FenceQuery {
    bool use_concave = false;
    double x = 0.0;
    double y = 0.0;
    double margin_m = 2.0;
    double dir_angle_rad = 0.0;
    double speed_mps = 5.0;
};

TEST(FenceGeometryPbt, PolygonClampSignedDistanceAndRayInvariants) {
    PbtConfig cfg;
    cfg.trials = 120;
    cfg.min_steps = 40;
    cfg.max_steps = 80;
    cfg.base_seed = 0xFE4CE003ULL;

    const std::vector<common::Vec2Ned> convex = {
        {0.0, 0.0}, {100.0, 0.0}, {100.0, 80.0}, {0.0, 80.0},
    };
    const std::vector<common::Vec2Ned> concave_l = {
        {0.0, 0.0},  {100.0, 0.0}, {100.0, 40.0},
        {40.0, 40.0}, {40.0, 100.0}, {0.0, 100.0},
    };

    auto gen = [](std::mt19937_64& rng) -> FenceQuery {
        std::bernoulli_distribution poly_dist(0.5);
        std::uniform_real_distribution<double> coord_dist(-60.0, 160.0);
        std::uniform_real_distribution<double> margin_dist(-2.0, 10.0);
        std::uniform_real_distribution<double> ang_dist(0.0, 6.283185307);
        std::uniform_real_distribution<double> spd_dist(0.0, 15.0);

        FenceQuery q;
        q.use_concave = poly_dist(rng);
        q.x = coord_dist(rng);
        q.y = coord_dist(rng);
        q.margin_m = margin_dist(rng);
        q.dir_angle_rad = ang_dist(rng);
        q.speed_mps = spd_dist(rng);
        return q;
    };

    auto run = [&](const std::vector<FenceQuery>& queries)
        -> std::optional<std::string> {
        for (std::size_t i = 0; i < queries.size(); ++i) {
            const auto& q = queries[i];
            const auto& poly = q.use_concave ? concave_l : convex;
            const common::Vec2Ned p{q.x, q.y};

            const bool inside = fence::PointInPolygon(poly, p);
            const double dist = fence::DistanceToBoundary(poly, p);
            const double sdist = fence::SignedDistanceToBoundary(poly, p);

            if (!IsFinite(dist) || dist < -1e-9 || !IsFinite(sdist)) {
                return "步骤 " + std::to_string(i) + ": 距离计算非有限或为负";
            }
            if (std::fabs(std::fabs(sdist) - dist) > 1e-6) {
                return "步骤 " + std::to_string(i) +
                       ": |SignedDistance| 与 DistanceToBoundary 不一致";
            }
            if (inside && sdist < -1e-6) {
                return "步骤 " + std::to_string(i) +
                       ": PointInPolygon=true 但 SignedDistance<0";
            }
            if (!inside && sdist > 1e-6) {
                return "步骤 " + std::to_string(i) +
                       ": PointInPolygon=false 但 SignedDistance>0";
            }

            const common::Vec2Ned clamped =
                fence::ClampIntoPolygon(poly, p, q.margin_m);
            if (!IsFinite(clamped.north_m) || !IsFinite(clamped.east_m)) {
                return "步骤 " + std::to_string(i) + ": ClampIntoPolygon 输出非有限";
            }
            if (inside) {
                // 不变量：已在界内点必须原样返回，绝不向质心跳变
                if (clamped.north_m != p.north_m ||
                    clamped.east_m != p.east_m) {
                    return "步骤 " + std::to_string(i) +
                           ": 界内点被 ClampIntoPolygon 篡改";
                }
            } else {
                // 不变量：界外点钳制后必须落在界内或边界上
                const double clamped_sdist =
                    fence::SignedDistanceToBoundary(poly, clamped);
                if (clamped_sdist < -1e-4) {
                    return "步骤 " + std::to_string(i) +
                           ": 界外点钳制后仍在多边形外 sdist=" +
                           std::to_string(clamped_sdist);
                }
            }

            const common::Vec2Ned dir{std::cos(q.dir_angle_rad),
                                      std::sin(q.dir_angle_rad)};
            const double ray_d = fence::RayDistanceToBoundary(poly, p, dir);
            if (!inside) {
                if (ray_d != 0.0) {
                    return "步骤 " + std::to_string(i) +
                           ": 界外起点 RayDistanceToBoundary 不为 0";
                }
            } else if (!IsFinite(ray_d) || ray_d < -1e-9) {
                return "步骤 " + std::to_string(i) +
                       ": 界内起点 RayDistanceToBoundary 非法";
            }

            // 停止距离与允许速度互逆一致性
            const double decel = 2.5;
            const double react = 0.25;
            const double stop_d = fence::StopDistance(q.speed_mps, decel, react);
            const double back_v =
                fence::AllowedSpeedForStop(stop_d, decel, react);
            if (!IsFinite(stop_d) || !IsFinite(back_v) ||
                std::fabs(back_v - q.speed_mps) > 1e-4) {
                return "步骤 " + std::to_string(i) +
                       ": StopDistance 与 AllowedSpeedForStop 互逆误差过大";
            }
        }
        return std::nullopt;
    };

    auto fmt = [](const FenceQuery& q) {
        std::ostringstream oss;
        oss << (q.use_concave ? "ConcaveL" : "Convex") << " p=(" << q.x << ","
            << q.y << ") margin=" << q.margin_m;
        return oss.str();
    };

    CheckStatefulProperty("FenceGeometry 多边形围栏几何不变量",
                          cfg, gen, run, fmt);
}

}  // namespace
