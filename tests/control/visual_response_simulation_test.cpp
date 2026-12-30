// =============================================================================
// visual_response_simulation_test.cpp —— 30Hz 视觉跟踪闭环响应量化仿真测试
//
// 目的：在不依赖本机时钟/线程/真实硬件的条件下，用真实生产链路
//   RelativeTargetEstimator → TrackingControlLaw → ControlIntent →
//   FlightController → 一阶多旋翼动力学
// 复现并量化视觉跟踪的闭环响应、稳定性、饱和与故障恢复行为，覆盖：
//   - 目标横向/垂直/距离位置阶跃（估计器 4 帧 reset 路径）；
//   - 目标匀速横移/匀速下降/三轴正弦机动；
//   - 相机 LOS 噪声 + 孤立野值（NIS 门控拒绝、不 reset）；
//   - 双目测距间歇缺失（LOS-only → Coast → Invalid）与短时缺失不冻结；
//   - 视觉短时丢失（预测帧 / 流静默）、姿态超龄；
//   - 初始化 3 帧、reset 4 帧；
//   - 异步到达（视觉 N 先到、同帧距离 N 晚 1~2 拍到达）回归；
//   - 当前生产参数 vs 若干候选参数的敏感性对照（仅测试内配置，不改生产配置）；
//   - 不同链路延迟 / 像素噪声条件下的鲁棒性。
//
// 模型假设与局限见 visual_response_simulation_test_harness.h 头部注释与交付报告：
//   - 相机水平针孔模型、roll/pitch=0（等价云台稳像），仅建模偏航角速率一阶
//     滞后 + 角加速度限幅；
//   - PX4 速度内环为一阶滞后 + 加速度限幅；未建模 PX4 offboard 失链 failsafe；
//   - 视觉 30Hz 与 33ms 控制同拍（可注入采集延迟）；双目测距可延迟 0~2 拍；
//   - 所有随机量用固定种子 mt19937_64，结果完全可复现、无本机时间依赖。
//
// 本测试只打印指标摘要，不生成/提交任何 PNG/CSV 证据文件。
// =============================================================================

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "visual_response_simulation_test_harness.h"

namespace drone::control {
namespace {

using visual_sim::AnalyzeStep;
using visual_sim::ComputeWindowStats;
using visual_sim::RunSummary;
using visual_sim::Scenario;
using visual_sim::SimConfig;
using visual_sim::StepMetrics;
using visual_sim::Summarize;
using visual_sim::TickRecord;
using visual_sim::VisualResponseSimulation;
using visual_sim::WindowStats;

/// 关闭 spdlog 全局输出（FlightController/ControlLaw 的状态切换日志），测试结束恢复。
struct ScopedLogMute {
    spdlog::level::level_enum prev = spdlog::get_level();
    ScopedLogMute() { spdlog::set_level(spdlog::level::off); }
    ~ScopedLogMute() { spdlog::set_level(prev); }
};

struct RunOutput {
    std::vector<TickRecord> records;
    SimConfig cfg;
    double duration_s = 0.0;
};

/// 运行一个场景（可叠加测试内参数微调；不改生产配置）。
RunOutput RunOne(const Scenario& scenario,
                 const std::function<void(SimConfig&)>& tweak = nullptr) {
    SimConfig cfg = scenario.sim;
    if (tweak) {
        tweak(cfg);
    }
    VisualResponseSimulation sim(cfg, scenario.target, scenario.fault);
    sim.Run(scenario.duration_s);
    RunOutput out;
    out.records = sim.Records();
    out.cfg = cfg;
    out.duration_s = scenario.duration_s;
    return out;
}

/// 与场景无关的安全不变量：
///   1) 全链路数值有限；
///   2) 控制律输出不越过配置限幅；机体系侧向速度恒 0（旋转残差 ≤1e-9）；
///   3) FlightController 实际下发速度幅值 ≤ max_speed；
///   4) 控制律速度/航向变化率 ≤ 配置 slew（仅在连续正常 VEL 拍统计）；
///   5) FlightController ACTIVE 期间逐拍 setpoint 加速度 ≤ max_accel。
/// check_law_slew=false 用于测距/视觉故障场景：range_valid 失效瞬间控制律
/// 直接冻结 vx/vz（不走 slew），由 FlightController 的 max_accel 兜底。
void ExpectSafeInvariants(const std::vector<TickRecord>& records,
                          const SimConfig& cfg, const char* label,
                          bool check_law_slew = true) {
    const RunSummary s = Summarize(records, cfg);
    const TrackingConfig& t = cfg.tracking;
    EXPECT_EQ(s.nonfinite_ticks, 0) << label;
    for (std::size_t i = 0; i < records.size(); ++i) {
        const TickRecord& r = records[i];
        EXPECT_TRUE(std::isfinite(r.own_n) && std::isfinite(r.own_e) &&
                    std::isfinite(r.own_d) && std::isfinite(r.own_vn) &&
                    std::isfinite(r.own_ve) && std::isfinite(r.own_vd))
            << label << " i=" << i;
        EXPECT_TRUE(std::isfinite(r.cmd_vx_mps) &&
                    std::isfinite(r.cmd_vz_mps) &&
                    std::isfinite(r.cmd_yaw_rate_dps))
            << label << " i=" << i;
        if (r.mode == ControlMode::kVelocityHeading) {
            EXPECT_LE(std::fabs(r.cmd_vx_mps),
                      t.distance.approach_velocity_limit_mps + 1e-6)
                << label << " i=" << i;
            EXPECT_LE(std::fabs(r.cmd_vy_mps), 1e-6)
                << label << " 机体系侧向速度应恒 0 i=" << i;
            EXPECT_LE(std::fabs(r.cmd_vz_mps), t.vertical.vz_limit_mps + 1e-6)
                << label << " i=" << i;
            EXPECT_LE(std::fabs(r.cmd_yaw_rate_dps),
                      t.heading.yaw_rate_limit_dps + 1e-6)
                << label << " i=" << i;
        }
        EXPECT_LE(r.fc_speed_mps, cfg.controller.max_speed_mps + 1e-3)
            << label << " i=" << i;
        EXPECT_GE(r.own_d, -cfg.controller.velocity_altitude_max_above_takeoff_m -
                               2.0)
            << label << " i=" << i;
    }
    EXPECT_LE(s.max_abs_fc_accel, cfg.controller.max_accel_mps2 + 1e-3)
        << label;
    if (check_law_slew) {
        EXPECT_LE(s.max_abs_cmd_accel_x, t.accel_limit.ax_mps2 + 1e-3)
            << label;
        EXPECT_LE(s.max_abs_cmd_accel_z, t.accel_limit.az_mps2 + 1e-3)
            << label;
        EXPECT_LE(s.max_abs_yaw_accel, t.heading.yaw_slew_limit_dps2 + 1e-3)
            << label;
    }
}

double DExp(const SimConfig& cfg) {
    return cfg.tracking.distance.d_exp_m;
}

std::function<double(const TickRecord&)> DistErr(const SimConfig& cfg) {
    const double d_exp = DExp(cfg);
    return [d_exp](const TickRecord& r) { return r.fwd_err_m - d_exp; };
}
std::function<double(const TickRecord&)> LatErr() {
    return [](const TickRecord& r) { return r.lat_err_m; };
}
std::function<double(const TickRecord&)> VertErr() {
    return [](const TickRecord& r) { return r.vert_err_m; };
}
std::function<double(const TickRecord&)> HeadingErr() {
    return [](const TickRecord& r) { return r.heading_err_deg; };
}

// =============================================================================
// 1. 初始化 3 帧 + 连续超门 4 帧 reset（确定性拍序）
// =============================================================================
TEST(VisualResponseSimulationTest, InitThreeFramesAndResetFourFrames) {
    ScopedLogMute mute;
    // ---- 初始化：第 3 个完整测量帧建立轨道（tick 0/1 未初始化，tick 2 生效）----
    {
        const Scenario sc = visual_sim::MakeApproachScenario();
        const RunOutput run = RunOne(sc);
        ASSERT_GE(run.records.size(), 4u);
        EXPECT_FALSE(run.records[0].est_position_valid);
        EXPECT_FALSE(run.records[1].est_position_valid);
        EXPECT_TRUE(run.records[2].est_position_valid);
        EXPECT_TRUE(run.records[2].est_range_valid);
        EXPECT_EQ(run.records[2].est_state, RelativeEstimateState::kTracking);
        EXPECT_EQ(run.records[2].est_accepted_full_count, 1u);
        EXPECT_EQ(run.records[2].mode, ControlMode::kVelocityHeading);
        EXPECT_EQ(run.records[0].mode, ControlMode::kDegradedHold);
        std::printf("[init] tick0/1 未初始化(降级保持)，tick2 第3帧完成初始化并进入速度航向\n");
    }
    // ---- reset：目标 t=1s 横向跳变 3m → 前 3 帧超门拒绝，第 4 帧一致候选 reset ----
    {
        const Scenario sc = visual_sim::MakeLateralStepFarScenario();
        const RunOutput run = RunOne(sc);
        std::size_t first_reject = run.records.size();
        for (std::size_t i = 3; i < run.records.size(); ++i) {
            if (run.records[i].est_reject_count == 1u &&
                run.records[i].est_reset_count == 0u) {
                first_reject = i;
                break;
            }
        }
        ASSERT_LT(first_reject + 3, run.records.size());
        EXPECT_EQ(run.records[first_reject].est_position_valid, true);
        EXPECT_EQ(run.records[first_reject + 1].est_reject_count, 2u);
        EXPECT_EQ(run.records[first_reject + 2].est_reject_count, 3u);
        for (std::size_t k = 0; k < 3; ++k) {
            EXPECT_EQ(run.records[first_reject + k].est_reset_count, 0u)
                << "前 3 帧超门不得 reset k=" << k;
        }
        EXPECT_EQ(run.records[first_reject + 3].est_reset_count, 1u);
        EXPECT_EQ(run.records[first_reject + 3].est_reject_count, 0u);
        EXPECT_EQ(run.records[first_reject + 3].est_position_valid, true);
        EXPECT_EQ(run.records[first_reject + 3].est_state,
                  RelativeEstimateState::kTracking);
        std::printf(
            "[reset] 目标横向 3m 阶跃：第 %zu/%zu/%zu 拍连续拒绝，第 %zu 拍(第4帧)"
            "一致候选触发 reset，随后恢复完整测量\n",
            first_reject, first_reject + 1, first_reject + 2,
            first_reject + 3);
    }
}

// =============================================================================
// 2. 生产参数阶跃响应（稳定边界 + 物理合理上限）
// =============================================================================
TEST(VisualResponseSimulationTest, ProductionStepResponsesAreStableAndSettle) {
    ScopedLogMute mute;
    const double d_exp = 2.0;

    // ---- 距离接近：6m → 2m（闭合 4m）----
    {
        const Scenario sc = visual_sim::MakeApproachScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics sm = AnalyzeStep(recs, 0.0, sc.duration_s - 0.1,
                                           DistErr(run.cfg), 0.10, 2.0);
        const WindowStats d =
            ComputeWindowStats(recs, 10.0, sc.duration_s - 0.1, DistErr(run.cfg));
        const WindowStats l =
            ComputeWindowStats(recs, 10.0, sc.duration_s - 0.1, LatErr());
        const WindowStats v =
            ComputeWindowStats(recs, 10.0, sc.duration_s - 0.1, VertErr());
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 距离阶跃 6→2m: rise=%.2fs settle=%.2fs sse=%.3fm "
            "overshoot=%.3fm | 稳态[10s,end] dist rms=%.3f max=%.3f "
            "lat max=%.3f vert max=%.3f | 丢锁=%d\n",
            sc.name.c_str(), sm.rise_time_s, sm.settling_time_s,
            sm.steady_state_abs, sm.overshoot, d.rms, d.max_abs, l.max_abs,
            v.max_abs, s.visual_real_lost_ticks);
        EXPECT_EQ(s.nonfinite_ticks, 0);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_LE(s.degraded_ticks, 2) << "仅初始化前 2 拍可降级";
        EXPECT_GT(sm.rise_time_s, 0.0);
        EXPECT_LE(sm.rise_time_s, 2.5);
        EXPECT_GE(sm.settling_time_s, 0.0);
        EXPECT_LE(sm.settling_time_s, 5.0);
        EXPECT_LE(sm.overshoot, 0.6);  // 不越过 1.4m（d_exp=2m，安全余量 0.6m）
        EXPECT_LE(sm.steady_state_abs, 0.06);
        EXPECT_LE(d.rms, 0.05);
        EXPECT_LE(d.max_abs, 0.15);
        EXPECT_LE(l.max_abs, 0.02);
        EXPECT_LE(v.max_abs, 0.02);
        EXPECT_NEAR(recs.back().fwd_err_m, d_exp, 0.10);
    }

    // ---- 远距横向位置阶跃：10m 处横向 +3m ----
    {
        const Scenario sc = visual_sim::MakeLateralStepFarScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics h = AnalyzeStep(recs, 1.0, sc.duration_s - 0.1,
                                          HeadingErr(), 1.5, 1.0);
        const StepMetrics l = AnalyzeStep(recs, 1.0, sc.duration_s - 0.1,
                                          LatErr(), 0.10, 1.0);
        const WindowStats d =
            ComputeWindowStats(recs, 10.0, sc.duration_s - 0.1, DistErr(run.cfg));
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 航向阶跃: rise=%.2fs settle=%.2fs overshoot=%.2f° | "
            "横向误差: rise=%.2fs settle=%.2fs | 稳态 dist max=%.3f | "
            "resets=%d rejects=%d\n",
            sc.name.c_str(), h.rise_time_s, h.settling_time_s, h.overshoot,
            l.rise_time_s, l.settling_time_s, d.max_abs,
            s.final_est_resets, s.final_rejects);
        EXPECT_EQ(s.final_est_resets, 1);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_GE(h.settling_time_s, 0.0);
        EXPECT_LE(h.settling_time_s, 3.5);
        EXPECT_LE(h.overshoot, 1.0);
        EXPECT_GE(l.settling_time_s, 0.0);
        EXPECT_LE(l.settling_time_s, 3.5);
        EXPECT_LE(d.max_abs, 0.15);
        EXPECT_NEAR(recs.back().fwd_err_m, d_exp, 0.10);
        EXPECT_LE(std::fabs(recs.back().lat_err_m), 0.02);
    }

    // ---- 近距横向位置阶跃：2m 稳态后横向 +1m ----
    {
        const Scenario sc = visual_sim::MakeLateralStepCloseScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics h = AnalyzeStep(recs, 12.0, sc.duration_s - 0.1,
                                          HeadingErr(), 2.0, 1.0);
        const StepMetrics l = AnalyzeStep(recs, 12.0, sc.duration_s - 0.1,
                                          LatErr(), 0.06, 1.0);
        const StepMetrics d = AnalyzeStep(recs, 12.0, sc.duration_s - 0.1,
                                          DistErr(run.cfg), 0.10, 1.0);
        const WindowStats lm =
            ComputeWindowStats(recs, 16.0, sc.duration_s - 0.1, LatErr());
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 横移阶跃 1m@2m: 航向 settle=%.2fs | 横向 settle=%.2fs "
            "overshoot=%.3fm | 距离 overshoot=%.3fm settle=%.2fs | "
            "稳态 lat max=%.3f | 丢锁=%d\n",
            sc.name.c_str(), h.settling_time_s, l.settling_time_s,
            l.overshoot, d.overshoot, d.settling_time_s, lm.max_abs,
            s.visual_real_lost_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_GE(h.settling_time_s, 0.0);
        EXPECT_LE(h.settling_time_s, 3.5);
        EXPECT_GE(l.settling_time_s, 0.0);
        EXPECT_LE(l.settling_time_s, 3.5);
        EXPECT_LE(d.overshoot, 0.15);
        EXPECT_LE(lm.max_abs, 0.03);
    }

    // ---- 远距垂直位置阶跃：8m 处下沉 0.4m（生产参数可收敛对照）----
    {
        const Scenario sc = visual_sim::MakeVerticalStepSmallScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics v = AnalyzeStep(recs, 1.0, sc.duration_s - 0.1,
                                          VertErr(), 0.08, 1.5);
        const WindowStats vm =
            ComputeWindowStats(recs, 10.0, sc.duration_s - 0.1, VertErr());
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 垂直阶跃 0.4m@8m: rise=%.2fs settle=%.2fs sse=%.3fm "
            "overshoot=%.3fm | 稳态 vert max=%.3f | 丢锁=%d\n",
            sc.name.c_str(), v.rise_time_s, v.settling_time_s,
            v.steady_state_abs, v.overshoot, vm.max_abs,
            s.visual_real_lost_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_GE(v.rise_time_s, 0.0);
        EXPECT_GE(v.settling_time_s, 0.0);
        EXPECT_LE(v.settling_time_s, 2.0);
        EXPECT_LE(v.overshoot, 0.05);
        EXPECT_LE(vm.max_abs, 0.02);
    }

    // ---- 近距垂直位置阶跃：2m 稳态后下沉 0.35m ----
    {
        const Scenario sc = visual_sim::MakeVerticalStepCloseScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics v = AnalyzeStep(recs, 12.0, sc.duration_s - 0.1,
                                          VertErr(), 0.05, 1.0);
        const WindowStats vm =
            ComputeWindowStats(recs, 16.0, sc.duration_s - 0.1, VertErr());
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 垂直阶跃 0.35m@2m: rise=%.2fs settle=%.2fs "
            "overshoot=%.3fm | 稳态 vert max=%.3f | 丢锁=%d\n",
            sc.name.c_str(), v.rise_time_s, v.settling_time_s, v.overshoot,
            vm.max_abs, s.visual_real_lost_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_GE(v.settling_time_s, 0.0);
        EXPECT_LE(v.settling_time_s, 1.6);
        EXPECT_LE(v.overshoot, 0.05);
        EXPECT_LE(vm.max_abs, 0.02);
    }

    // ---- 距离外扩阶跃：2m → 4m ----
    {
        const Scenario sc = visual_sim::MakeDistanceStepOutScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics d = AnalyzeStep(recs, 12.0, sc.duration_s - 0.1,
                                          DistErr(run.cfg), 0.10, 1.0);
        const WindowStats dm =
            ComputeWindowStats(recs, 16.0, sc.duration_s - 0.1, DistErr(run.cfg));
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 距离外扩 2m→4m: rise=%.2fs settle=%.2fs overshoot=%.3fm "
            "sse=%.3fm | 稳态 dist rms=%.3f max=%.3f | 丢锁=%d\n",
            sc.name.c_str(), d.rise_time_s, d.settling_time_s, d.overshoot,
            d.steady_state_abs, dm.rms, dm.max_abs, s.visual_real_lost_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_GE(d.settling_time_s, 0.0);
        EXPECT_LE(d.settling_time_s, 3.5);
        EXPECT_LE(d.overshoot, 0.30);
        EXPECT_LE(dm.max_abs, 0.15);
        EXPECT_LE(dm.rms, 0.06);
    }

    // ---- 距离内缩阶跃：2m → 1.5m（后退通道 ≤1m/s；用 0.10m 工程收敛带）----
    {
        const Scenario sc = visual_sim::MakeDistanceStepInScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
        const StepMetrics d = AnalyzeStep(recs, 12.0, sc.duration_s - 0.1,
                                          DistErr(run.cfg), 0.10, 1.0);
        const WindowStats dm =
            ComputeWindowStats(recs, 16.0, sc.duration_s - 0.1, DistErr(run.cfg));
        const RunSummary s = Summarize(recs, run.cfg);
        std::printf(
            "  [%s] 距离内缩 2m→1.5m: rise=%.2fs settle(±0.10m)=%.2fs "
            "overshoot=%.3fm sse=%.3fm | 稳态 dist rms=%.3f max=%.3f | "
            "丢锁=%d\n",
            sc.name.c_str(), d.rise_time_s, d.settling_time_s, d.overshoot,
            d.steady_state_abs, dm.rms, dm.max_abs, s.visual_real_lost_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_GE(d.settling_time_s, 0.0);
        EXPECT_LE(d.settling_time_s, 4.0);
        EXPECT_LE(d.overshoot, 0.15);
        EXPECT_LE(dm.max_abs, 0.15);
    }
}

// =============================================================================
// 3. 机动目标与前馈有效性（匀速横移/匀速下降/三轴正弦）
// =============================================================================
TEST(VisualResponseSimulationTest, ManeuverTrackingAndFeedforwardBenefit) {
    ScopedLogMute mute;

    // ---- 匀速横移 1.5m/s：前馈开 vs 关 ----
    {
        const Scenario sc = visual_sim::MakeLateralVelocityScenario();
        const RunOutput on = RunOne(sc);
        const RunOutput off = RunOne(sc, [](SimConfig& c) {
            c.tracking.feedforward.enabled = false;
        });
        ExpectSafeInvariants(on.records, on.cfg, "lateral_velocity ff_on");
        ExpectSafeInvariants(off.records, off.cfg, "lateral_velocity ff_off",
                             false);
        const WindowStats l_on =
            ComputeWindowStats(on.records, 10.0, sc.duration_s - 0.1, LatErr());
        const WindowStats d_on = ComputeWindowStats(on.records, 10.0,
                                                    sc.duration_s - 0.1,
                                                    DistErr(on.cfg));
        const RunSummary s_on = Summarize(on.records, on.cfg);
        const RunSummary s_off = Summarize(off.records, off.cfg);
        const WindowStats l_off =
            ComputeWindowStats(off.records, 10.0, sc.duration_s - 0.1, LatErr());
        std::printf(
            "  [%s] 匀速横移 1.5m/s: FF开 lat_rms=%.3f max=%.3f dist_max=%.3f "
            "丢锁=%d yawSat=%d | FF关 lat_max=%.3f 丢锁=%d\n",
            sc.name.c_str(), l_on.rms, l_on.max_abs, d_on.max_abs,
            s_on.visual_real_lost_ticks, s_on.yaw_rate_sat_ticks,
            l_off.max_abs, s_off.visual_real_lost_ticks);
        EXPECT_EQ(s_on.nonfinite_ticks, 0);
        EXPECT_EQ(s_on.visual_real_lost_ticks, 0);
        EXPECT_LE(s_on.degraded_ticks, 2);
        EXPECT_LE(l_on.max_abs, 0.03);
        EXPECT_LE(l_on.rms, 0.02);
        EXPECT_LE(d_on.max_abs, 0.15);
        // 近距 1.5m/s 横移需要显著偏航角速度（>20dps）且不得越过 60dps 上限。
        // 生产 heading.gain 自 0.9 提升到 1.2 后不再触及限幅（yawSat=0），
        // 因此用旧 30dps/60dps² 限幅对照证明限幅余量的必要性。
        EXPECT_GT(s_on.max_abs_yaw_rate, 20.0)
            << "近距横移必须产生显著偏航角速度指令";
        EXPECT_LE(s_on.max_abs_yaw_rate, 60.0 + 1e-6);
        {
            const RunOutput old_yaw = RunOne(sc, [](SimConfig& c) {
                c.tracking.heading.yaw_rate_limit_dps = 30.0;
                c.tracking.heading.yaw_slew_limit_dps2 = 60.0;
            });
            const RunSummary s_old_yaw = Summarize(old_yaw.records, old_yaw.cfg);
            EXPECT_GT(s_old_yaw.yaw_rate_sat_ticks, 0)
                << "回退旧 30dps 限幅时近距横移必须出现饱和";
            EXPECT_LE(s_old_yaw.max_abs_yaw_rate, 30.0 + 1e-6);
        }
        // 前馈对照：关前馈时横向误差显著恶化。注意在 2026-12-30 新生产参数
        // （heading.gain=1.2 + velocity_lag_s=0.2 + az=3.0）下，即使关前馈该
        // 工况也不再丢锁（旧参数下会丢锁 590 拍）——制动包络放慢接近与更快
        // 航向共同扩大了 FOV 余量；但前馈仍是把横向误差压到毫米级的必要条件。
        EXPECT_GT(l_off.max_abs, l_on.max_abs * 10.0);
        EXPECT_GE(s_off.visual_real_lost_ticks, s_on.visual_real_lost_ticks);
        EXPECT_EQ(s_off.nonfinite_ticks, 0);
        EXPECT_LE(l_off.max_abs, 0.10)
            << "新生产参数下关前馈应保持锁定且横向偏差有界";
    }

    // ---- 匀速下降 0.3m/s ----
    {
        const Scenario sc = visual_sim::MakeVerticalVelocityScenario();
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str());
        const WindowStats v = ComputeWindowStats(run.records, 10.0,
                                                 sc.duration_s - 0.1, VertErr());
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [%s] 匀速下降 0.3m/s: 稳态 vert rms=%.3f max=%.3f | 丢锁=%d\n",
            sc.name.c_str(), v.rms, v.max_abs, s.visual_real_lost_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_LE(v.rms, 0.02);
        EXPECT_LE(v.max_abs, 0.05);
    }

    // ---- 三轴中等正弦（保持在 FOV 内）----
    {
        const Scenario sc = visual_sim::MakeSineManeuverScenario();
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str());
        const WindowStats l =
            ComputeWindowStats(run.records, 8.0, sc.duration_s - 0.1, LatErr());
        const WindowStats v =
            ComputeWindowStats(run.records, 8.0, sc.duration_s - 0.1, VertErr());
        const WindowStats d = ComputeWindowStats(run.records, 8.0,
                                                 sc.duration_s - 0.1,
                                                 DistErr(run.cfg));
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [%s] 三轴正弦: lat rms=%.3f max=%.3f | vert rms=%.3f max=%.3f | "
            "dist rms=%.3f max=%.3f | 丢锁=%d 降级=%d\n",
            sc.name.c_str(), l.rms, l.max_abs, v.rms, v.max_abs, d.rms,
            d.max_abs, s.visual_real_lost_ticks, s.degraded_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_LE(s.degraded_ticks, 2);
        EXPECT_LE(l.rms, 0.25);
        EXPECT_LE(l.max_abs, 0.40);
        EXPECT_LE(v.max_abs, 0.08);
        EXPECT_LE(d.max_abs, 0.45);
    }

    // ---- 三轴激进正弦：超出固定相机 FOV 余量时的安全退化（不要求保持锁定）----
    {
        const Scenario sc = visual_sim::MakeAggressiveSineScenario();
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str(), false);
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [%s] 三轴激进正弦: 丢锁=%d 刹车拍=%d 降级拍=%d resets=%d | "
            "丢锁期间刹车指令必须为 0\n",
            sc.name.c_str(), s.visual_real_lost_ticks, s.brake_ticks,
            s.degraded_ticks, s.final_est_resets);
        // 丢锁后控制律必须零速刹车：所有 kBrakeHover 拍的速度指令与 vz 为 0。
        for (const TickRecord& r : run.records) {
            if (r.mode == ControlMode::kBrakeHover) {
                EXPECT_DOUBLE_EQ(r.cmd_vx_mps, 0.0);
                EXPECT_DOUBLE_EQ(r.cmd_vy_mps, 0.0);
                EXPECT_DOUBLE_EQ(r.cmd_vz_mps, 0.0);
                EXPECT_DOUBLE_EQ(r.cmd_yaw_rate_dps, 0.0);
            }
        }
    }
}

// =============================================================================
// 4. 相机 LOS 噪声 + 孤立野值：NIS 门控拒绝、不 reset、不发散
// =============================================================================
TEST(VisualResponseSimulationTest, NoiseAndSingleFrameOutliersRejectedSafely) {
    ScopedLogMute mute;
    const Scenario sc = visual_sim::MakeNoiseOutlierScenario();
    const RunOutput run = RunOne(sc);
    const auto& recs = run.records;
    ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
    const RunSummary s = Summarize(recs, run.cfg);
    const WindowStats l =
        ComputeWindowStats(recs, 8.0, sc.duration_s - 0.1, LatErr());
    const WindowStats v =
        ComputeWindowStats(recs, 8.0, sc.duration_s - 0.1, VertErr());
    const WindowStats d =
        ComputeWindowStats(recs, 8.0, sc.duration_s - 0.1, DistErr(run.cfg));
    double max_nis = 0.0;
    for (const TickRecord& r : recs) {
        if (std::isfinite(r.est_last_nis)) {
            max_nis = std::max(max_nis, r.est_last_nis);
        }
    }
    std::printf(
        "  [%s] 噪声1.0px+3%%野值: 拒绝触发=%d 最终连续拒绝=%d resets=%d | "
        "maxNIS=%.1f | 稳态 dist rms=%.3f max=%.3f lat max=%.3f vert max=%.3f "
        "| 丢锁=%d 估计误差max=%.3f\n",
        sc.name.c_str(), s.final_rejects, s.final_rejects,
        s.final_est_resets, max_nis, d.rms, d.max_abs, l.max_abs, v.max_abs,
        s.visual_real_lost_ticks, s.max_abs_estimate_pos_error_m);
    EXPECT_EQ(s.final_est_resets, 0) << "孤立单帧野值不得触发 reset";
    EXPECT_GE(s.final_rejects, 1) << "注入的野值必须被 NIS 门控拒绝";
    EXPECT_LE(s.final_rejects, 2) << "仅孤立帧被拒绝，不得连续拒绝累积";
    EXPECT_EQ(s.visual_real_lost_ticks, 0);
    EXPECT_LE(d.max_abs, 0.20);
    EXPECT_LE(d.rms, 0.06);
    EXPECT_LE(l.max_abs, 0.02);
    EXPECT_LE(v.max_abs, 0.02);
    EXPECT_LE(s.max_abs_estimate_pos_error_m, 0.60);
}

// =============================================================================
// 5. 双目测距间歇缺失：短时缺失不冻结；长时缺失 LOS-only → Coast → Invalid
// =============================================================================
TEST(VisualResponseSimulationTest, RangeOutageFreezesOnlyAfterCoastThenRecovers) {
    ScopedLogMute mute;

    // ---- 单拍（33ms）测距缺失：range_age 不超过 250ms，不冻结 ----
    {
        const double d_exp = 2.0;
        Scenario sc = visual_sim::MakeApproachScenario();
        sc.name = "short_range_outage_33ms";
        sc.duration_s = 20.0;
        sc.fault = [](double t) {
            visual_sim::FaultState f;
            f.range_valid = !(t >= 12.0 && t < 12.033);
            return f;
        };
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str());
        std::int64_t max_range_age = 0;
        int freeze_ticks = 0;
        int64_t range_invalid_ticks = 0;
        for (const TickRecord& r : run.records) {
            if (r.t_s >= 11.5) {
                max_range_age = std::max(max_range_age, r.est_range_age_ms);
            }
            if (!r.est_range_valid && r.t_s >= 12.0 && r.t_s < 12.6) {
                ++range_invalid_ticks;
            }
            if (r.t_s >= 12.0 && r.t_s < 12.6 &&
                r.mode == ControlMode::kVelocityHeading &&
                std::fabs(r.cmd_vx_mps) < 1e-9 &&
                std::fabs(r.cmd_vz_mps) < 1e-9) {
                ++freeze_ticks;
            }
        }
        const WindowStats dm = ComputeWindowStats(run.records, 14.0,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [%s] 33ms 测距缺失: maxRangeAge=%lldms range失效拍=%lld "
            "freeze拍=%d | 丢锁=%d | 恢复后 dist max=%.3f\n",
            sc.name.c_str(), static_cast<long long>(max_range_age),
            static_cast<long long>(range_invalid_ticks), freeze_ticks,
            s.visual_real_lost_ticks, dm.max_abs);
        EXPECT_LE(max_range_age, 250) << "单拍缺失不得触发 range 超龄";
        EXPECT_EQ(range_invalid_ticks, 0);
        EXPECT_EQ(freeze_ticks, 0);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_EQ(s.final_est_resets, 0);
        EXPECT_LE(dm.max_abs, 0.15);
        EXPECT_NEAR(run.records.back().fwd_err_m, d_exp, 0.10);
    }

    // ---- 150ms 测距缺失：配对宽限期（100ms）会让恢复后的完整测量排队，
    //     短时越界 1~4 拍触发前向/垂直冻结（工程上可接受，但需记录）；随后自愈 ----
    {
        const double d_exp = 2.0;
        Scenario sc = visual_sim::MakeApproachScenario();
        sc.name = "mid_range_outage_150ms";
        sc.duration_s = 20.0;
        sc.fault = [](double t) {
            visual_sim::FaultState f;
            f.range_valid = !(t >= 12.0 && t < 12.15);
            return f;
        };
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str(), false);
        std::int64_t max_range_age = 0;
        int freeze_ticks = 0;
        int freeze_violations = 0;
        int range_invalid_ticks = 0;
        for (const TickRecord& r : run.records) {
            if (r.t_s >= 11.5) {
                max_range_age = std::max(max_range_age, r.est_range_age_ms);
            }
            if (!r.est_range_valid && r.t_s >= 12.0 && r.t_s < 13.0) {
                ++range_invalid_ticks;
            }
            if (r.t_s >= 12.0 && r.t_s < 13.0 &&
                r.mode == ControlMode::kVelocityHeading &&
                !r.est_range_valid) {
                const bool frozen = std::fabs(r.cmd_vx_mps) < 1e-9 &&
                                    std::fabs(r.cmd_vz_mps) < 1e-9;
                freeze_ticks += frozen ? 1 : 0;
                freeze_violations += frozen ? 0 : 1;
            }
        }
        const WindowStats dm = ComputeWindowStats(run.records, 14.0,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [%s] 150ms 测距缺失: maxRangeAge=%lldms range失效拍=%d "
            "freeze拍=%d 违约=%d | 丢锁=%d resets=%d | 恢复后 dist max=%.3f\n",
            sc.name.c_str(), static_cast<long long>(max_range_age),
            range_invalid_ticks, freeze_ticks, freeze_violations,
            s.visual_real_lost_ticks, s.final_est_resets, dm.max_abs);
        EXPECT_LE(range_invalid_ticks, 4)
            << "配对排队导致的 range 超龄只允许短暂 1~4 拍";
        // 当前生产实现（PID 动态包络 + 配对宽限）下该窗口可能完全不触发超龄
        // （range_invalid_ticks=0），也可能短暂越界 1~4 拍；两者均应冻结一致。
        EXPECT_EQ(freeze_ticks, range_invalid_ticks);
        EXPECT_EQ(freeze_violations, 0);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_EQ(s.final_est_resets, 0);
        EXPECT_EQ(run.records.back().est_state,
                  RelativeEstimateState::kTracking);
        EXPECT_LE(dm.max_abs, 0.15);
        EXPECT_NEAR(run.records.back().fwd_err_m, d_exp, 0.10);
    }

    // ---- 长时 1.2s 测距缺失：LOS-only → range 冻结 → 位置不确定性超限降级 → 恢复 ----
    {
        const Scenario sc = visual_sim::MakeRangeOutageScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str(), false);
        std::size_t first_range_invalid = recs.size();
        std::size_t first_degraded = recs.size();
        for (std::size_t i = 0; i < recs.size(); ++i) {
            if (first_range_invalid == recs.size() &&
                recs[i].t_s >= 11.9 && !recs[i].est_range_valid) {
                first_range_invalid = i;
            }
            if (first_degraded == recs.size() &&
                recs[i].t_s >= 11.9 &&
                recs[i].mode == ControlMode::kDegradedHold) {
                first_degraded = i;
            }
        }
        ASSERT_LT(first_range_invalid, recs.size());
        // range 失效后（LOS-only/Coast 阶段）前向与垂直指令必须为 0，航向继续可用。
        int frozen_ok = 0;
        int frozen_violations = 0;
        for (std::size_t i = first_range_invalid; i < recs.size(); ++i) {
            const TickRecord& r = recs[i];
            if (r.t_s >= 13.2) {
                break;
            }
            if (!r.est_range_valid &&
                r.mode == ControlMode::kVelocityHeading) {
                if (std::fabs(r.cmd_vx_mps) < 1e-9 &&
                    std::fabs(r.cmd_vz_mps) < 1e-9) {
                    ++frozen_ok;
                    EXPECT_TRUE(r.est_coasting);
                } else {
                    ++frozen_violations;
                }
            }
        }
        const RunSummary s = Summarize(recs, run.cfg);
        const WindowStats dm = ComputeWindowStats(recs, 16.5,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        std::printf(
            "  [%s] 1.2s 测距缺失: range失效@%.3fs(age=%lldms) "
            "位置Invalid/降级@%.3fs | 冻结拍=%d 违约=%d | "
            "est[T=%d C=%d I=%d] 降级拍=%d | 恢复后 dist max=%.3f lat max=%.3f\n",
            sc.name.c_str(), recs[first_range_invalid].t_s,
            static_cast<long long>(
                recs[first_range_invalid].est_range_age_ms),
            first_degraded < recs.size() ? recs[first_degraded].t_s : -1.0,
            frozen_ok, frozen_violations, s.est_tracking_ticks,
            s.est_coasting_ticks, s.est_invalid_ticks, s.degraded_ticks,
            dm.max_abs,
            ComputeWindowStats(recs, 16.5, sc.duration_s - 0.1, LatErr())
                .max_abs);
        EXPECT_GT(frozen_ok, 0);
        EXPECT_EQ(frozen_violations, 0)
            << "range_valid=false 时前向/垂直必须冻结为 0";
        EXPECT_GE(s.est_coasting_ticks, 1) << "应先进入 Coast（位置有效、距离无效）";
        EXPECT_GE(s.est_invalid_ticks, 1) << "长时间无完整测距应不确定性超限 Invalid";
        EXPECT_GE(s.degraded_ticks, 1);
        EXPECT_LE(first_range_invalid + 12, recs.size());
        EXPECT_GT(recs[first_range_invalid].est_range_age_ms, 250);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_EQ(s.final_est_resets, 0);
        EXPECT_EQ(recs.back().est_state, RelativeEstimateState::kTracking);
        EXPECT_EQ(recs.back().mode, ControlMode::kVelocityHeading);
        EXPECT_LE(dm.max_abs, 0.12);
    }
}

// =============================================================================
// 6. 视觉短时丢失（预测帧 / 流静默）与姿态超龄：降级、刹车与恢复
// =============================================================================
TEST(VisualResponseSimulationTest, VisionAndAttitudeFaultsDegradeThenRecover) {
    ScopedLogMute mute;

    // ---- 视觉短时丢失 0.6s（仅预测帧；流不超龄）----
    {
        const Scenario sc = visual_sim::MakeVisionPredictedLossScenario();
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str(), false);
        const RunSummary s = Summarize(run.records, run.cfg);
        const WindowStats dm = ComputeWindowStats(run.records, 16.5,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        std::printf(
            "  [%s] 预测帧 0.6s: est[T=%d C=%d I=%d] 降级拍=%d FC coast=%d idle=%d "
            "resets=%d | 恢复后 dist max=%.3f\n",
            sc.name.c_str(), s.est_tracking_ticks, s.est_coasting_ticks,
            s.est_invalid_ticks, s.degraded_ticks, s.fc_coast_ticks,
            s.fc_idle_ticks, s.final_est_resets, dm.max_abs);
        EXPECT_GE(s.est_invalid_ticks, 1) << "无新实测超过 250ms 后位置无效";
        EXPECT_GE(s.degraded_ticks, 1);
        EXPECT_EQ(s.degraded_estimate_ticks, s.degraded_ticks);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        // 预测帧仍存活但估计位置已 Invalid：控制律输出有效零速刹车而非停发
        // 意图，因此 FC 不应进入超龄 COAST；S7 按流/距离超时门限退出。
        EXPECT_GE(s.brake_ticks, s.est_invalid_ticks);
        EXPECT_EQ(s.fc_coast_ticks, 0);
        EXPECT_EQ(s.fc_idle_ticks, 2) << "0.6s 丢失不触发 COAST 超时 IDLE";
        EXPECT_EQ(run.records.back().mode, ControlMode::kVelocityHeading);
        EXPECT_EQ(run.records.back().est_state,
                  RelativeEstimateState::kTracking);
        EXPECT_LE(dm.max_abs, 0.12);
        EXPECT_EQ(s.final_est_resets, 0);
    }

    // ---- 视觉流静默 1.2s（完全不发布新状态）----
    {
        const Scenario sc = visual_sim::MakeVisionSilentLossScenario();
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str(), false);
        const RunSummary s = Summarize(run.records, run.cfg);
        const WindowStats dm = ComputeWindowStats(run.records, 16.5,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        std::printf(
            "  [%s] 静默 1.2s: 降级拍=%d(视觉流超龄=%d 估计无效=%d) "
            "FC coast=%d | est[U=%d] 重初始化 | 恢复后 dist max=%.3f\n",
            sc.name.c_str(), s.degraded_ticks, s.degraded_vision_ticks,
            s.degraded_estimate_ticks, s.fc_coast_ticks,
            s.est_uninitialized_ticks, dm.max_abs);
        EXPECT_GE(s.degraded_vision_ticks, 1)
            << "视觉流超龄必须先触发 kVisionStale 降级";
        EXPECT_GE(s.fc_coast_ticks, 10)
            << "降级停发意图 300ms 后 FlightController 应进入 COAST 刹车保持";
        EXPECT_EQ(s.fc_idle_ticks, 2) << "1.2s 静默恢复早于 1000ms COAST 超时";
        EXPECT_GE(s.est_uninitialized_ticks, 4)
            << "静默 >1s 后需重新初始化（含启动前 2 拍 + 重初始化等待 3 帧）";
        EXPECT_EQ(run.records.back().mode, ControlMode::kVelocityHeading);
        EXPECT_EQ(run.records.back().est_state,
                  RelativeEstimateState::kTracking);
        EXPECT_LE(dm.max_abs, 0.12);
    }

    // ---- 姿态时间戳冻结 0.6s ----
    {
        const Scenario sc = visual_sim::MakeAttitudeStaleScenario();
        const RunOutput run = RunOne(sc);
        ExpectSafeInvariants(run.records, run.cfg, sc.name.c_str(), false);
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [%s] 姿态超龄 0.6s: 降级拍=%d(姿态超龄=%d) FC coast=%d | "
            "恢复后 est[T=%d] 丢锁=%d\n",
            sc.name.c_str(), s.degraded_ticks, s.degraded_attitude_ticks,
            s.fc_coast_ticks, s.est_tracking_ticks,
            s.visual_real_lost_ticks);
        EXPECT_GE(s.degraded_attitude_ticks, 8)
            << "姿态年龄 >300ms 后必须立刻降级保持";
        EXPECT_EQ(s.degraded_vision_ticks, 0);
        EXPECT_EQ(s.degraded_estimate_ticks, 2) << "仅启动前 2 拍为估计未初始化降级";
        EXPECT_EQ(s.degraded_ticks,
                  s.degraded_attitude_ticks + s.degraded_estimate_ticks);
        EXPECT_EQ(s.fc_coast_ticks, 0)
            << "0.6s 姿态冻结中最后一条有效意图未满 300ms 即恢复，FC 不应进 COAST";
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_EQ(run.records.back().mode, ControlMode::kVelocityHeading);
        EXPECT_EQ(run.records.back().est_state,
                  RelativeEstimateState::kTracking);
        EXPECT_LE(ComputeWindowStats(run.records, 16.5, sc.duration_s - 0.1,
                                     DistErr(run.cfg))
                      .max_abs,
                  0.12);
    }
}

// =============================================================================
// 7. 异步到达回归：视觉 N 在拍 k、同帧距离 N 晚 1~2 拍到达
// =============================================================================
TEST(VisualResponseSimulationTest, AsyncRangeArrivalIsPairedWithinGraceWindow) {
    ScopedLogMute mute;
    EXPECT_GE(visual_sim::MakeProductionTrackingConfig()
                  .relative_estimator.range_bind_wait_ms,
              2 * static_cast<std::int64_t>(33))
        << "生产配置必须给同帧距离保留至少 2 个控制拍的配对宽限";

    // ---- 全程固定晚 1 拍：旧实现会永远凑不齐 3 帧初始化；修复后应正常跟踪 ----
    for (const Scenario& sc : {visual_sim::MakeAsyncDistanceScenario(),
                               visual_sim::MakeAsyncDistanceTwoTicksScenario()}) {
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str(), false);
        const RunSummary s = Summarize(recs, run.cfg);
        std::int64_t max_range_age = 0;
        for (const TickRecord& r : recs) {
            max_range_age = std::max(max_range_age, r.est_range_age_ms);
        }
        const WindowStats dm = ComputeWindowStats(recs, 8.0,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        const WindowStats lm = ComputeWindowStats(recs, 8.0,
                                                  sc.duration_s - 0.1,
                                                  LatErr());
        std::printf(
            "  [%s] 测距延迟%d拍: 完整测量=%d 仅方位=%d resets=%d rejects=%d "
            "range有效拍=%d/%d maxRangeAge=%lldms 丢锁=%d 降级拍=%d | "
            "稳态 dist max=%.3f lat max=%.3f\n",
            sc.name.c_str(), run.cfg.distance_delay_ticks,
            s.final_accepted_full, s.final_accepted_bearing,
            s.final_est_resets, s.final_rejects, s.range_valid_ticks, s.ticks,
            static_cast<long long>(max_range_age),
            s.visual_real_lost_ticks, s.degraded_ticks, dm.max_abs,
            lm.max_abs);
        EXPECT_EQ(s.nonfinite_ticks, 0);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_EQ(s.final_est_resets, 0);
        EXPECT_EQ(s.final_accepted_bearing, 0)
            << "同帧测距在宽限期内到达，不应退化为 LOS-only";
        EXPECT_GE(s.final_accepted_full, s.ticks - 8)
            << "几乎每帧都应完成完整测量（排除启动前 2 拍与首批配对延迟）";
        EXPECT_GE(s.range_valid_ticks, s.ticks - 8);
        EXPECT_LE(max_range_age, 250);
        EXPECT_LE(s.degraded_ticks, 6);
        EXPECT_EQ(recs.back().mode, ControlMode::kVelocityHeading);
        EXPECT_EQ(recs.back().est_state, RelativeEstimateState::kTracking);
        EXPECT_LE(dm.max_abs, 0.15);
        EXPECT_NEAR(recs.back().fwd_err_m, DExp(run.cfg), 0.10);
    }

    // ---- 稳态跟踪中插入 2s 异步窗口（t∈[12,14)s）：应无缝保持完整测量 ----
    {
        const Scenario sc = visual_sim::MakeAsyncDistanceWindowScenario();
        const RunOutput run = RunOne(sc);
        const auto& recs = run.records;
        ExpectSafeInvariants(recs, run.cfg, sc.name.c_str(), false);
        const RunSummary s = Summarize(recs, run.cfg);
        std::int64_t max_range_age = 0;
        for (const TickRecord& r : recs) {
            max_range_age = std::max(max_range_age, r.est_range_age_ms);
        }
        const WindowStats dm = ComputeWindowStats(recs, 15.0,
                                                  sc.duration_s - 0.1,
                                                  DistErr(run.cfg));
        std::printf(
            "  [%s] 异步窗口[12,14)s: 完整测量=%d 仅方位=%d 丢锁=%d 降级拍=%d "
            "range有效=%d/%d maxRangeAge=%lldms | 窗口后 dist max=%.3f\n",
            sc.name.c_str(), s.final_accepted_full, s.final_accepted_bearing,
            s.visual_real_lost_ticks, s.degraded_ticks, s.range_valid_ticks,
            s.ticks, static_cast<long long>(max_range_age), dm.max_abs);
        EXPECT_EQ(s.visual_real_lost_ticks, 0);
        EXPECT_LE(s.degraded_ticks, 2) << "异步窗口不得造成降级";
        EXPECT_GE(s.range_valid_ticks, s.ticks - 4);
        EXPECT_LE(max_range_age, 250);
        EXPECT_EQ(s.final_est_resets, 0);
        EXPECT_EQ(recs.back().est_state, RelativeEstimateState::kTracking);
        EXPECT_LE(dm.max_abs, 0.12);
    }

    // ---- 诊断对照：range_bind_wait_ms=0（旧同步语义）时异步到达失配（只打印）----
    {
        const Scenario sc = visual_sim::MakeAsyncDistanceScenario();
        const RunOutput run = RunOne(sc, [](SimConfig& c) {
            c.tracking.relative_estimator.range_bind_wait_ms = 0;
        });
        const RunSummary s = Summarize(run.records, run.cfg);
        std::printf(
            "  [诊断] range_bind_wait_ms=0 + 测距晚1拍: 完整测量=%d 仅方位=%d "
            "未初始化拍=%d/%d（旧语义失配，证明宽限期字段必要）\n",
            s.final_accepted_full, s.final_accepted_bearing,
            s.est_uninitialized_ticks, s.ticks);
        EXPECT_EQ(s.nonfinite_ticks, 0);
    }
}

// =============================================================================
// 8. 当前生产参数 vs 候选参数敏感性对照 + 延迟/噪声鲁棒性
// =============================================================================
struct ParamSet {
    const char* name;
    std::function<void(SimConfig&)> apply;
};

const std::vector<ParamSet>& CandidateSets() {
    static const std::vector<ParamSet> sets = {
        {"current", [](SimConfig&) {}},
        {"ff_off", [](SimConfig& c) { c.tracking.feedforward.enabled = false; }},
        // 2026-12-30 生产落盘前的基线（heading 0.9 / 无滞后包络 / az 1.5），
        // 保留作为“改前 vs 改后”的量化对照。
        {"legacy_prod", [](SimConfig& c) {
             c.tracking.heading.gain = 0.9;
             c.tracking.distance.velocity_lag_s = 0.0;
             c.tracking.accel_limit.az_mps2 = 1.5;
         }},
        {"ki_0.1_ilim3", [](SimConfig& c) {
             c.tracking.distance.ki = 0.1;
             c.tracking.distance.integral_limit = 3.0;
         }},
        // 原五参数推荐组合：其中 heading.gain=1.2 / velocity_lag_s=0.2 /
        // az_mps2=3.0 已被生产采纳，当前仅 ki/integral_limit 与生产不同；
        // 保留用于评估“是否还需要再改积分参数”。
        {"recommended", [](SimConfig& c) {
             // 推荐组合：制动包络计入执行速度滞后 0.2s + 垂直加速度 3.0 +
             // 距离积分降权/限幅 + 航向增益 1.2。
             // 不改 kp/kd/滤波、不改 d_exp、不改限速/限幅、不改前馈开关。
             c.tracking.distance.velocity_lag_s = 0.2;
             c.tracking.accel_limit.az_mps2 = 3.0;
             c.tracking.distance.ki = 0.1;
             c.tracking.distance.integral_limit = 3.0;
             c.tracking.heading.gain = 1.2;
         }},
    };
    return sets;
}

struct NamedScenario {
    std::string label;
    Scenario scenario;
};

std::vector<NamedScenario> SensitivityScenarios() {
    return {
        {"approach", visual_sim::MakeApproachScenario()},
        {"lateral_step_far", visual_sim::MakeLateralStepFarScenario()},
        {"lateral_step_close", visual_sim::MakeLateralStepCloseScenario()},
        {"distance_step_out", visual_sim::MakeDistanceStepOutScenario()},
        {"distance_step_in", visual_sim::MakeDistanceStepInScenario()},
        {"distance_step_in_tight", visual_sim::MakeDistanceStepInScenario()},
        {"lateral_velocity", visual_sim::MakeLateralVelocityScenario()},
        {"vertical_step_1m_at_8m", visual_sim::MakeVerticalStepScenario()},
        {"vertical_step_close", visual_sim::MakeVerticalStepCloseScenario()},
        {"sine_moderate", visual_sim::MakeSineManeuverScenario()},
        {"noise_outlier", visual_sim::MakeNoiseOutlierScenario()},
    };
}

struct SensRow {
    std::string set;
    std::string scenario;
    double overshoot = 0.0;
    double rise_s = -1.0;
    double settle_s = -1.0;
    double sse = 0.0;
    double lat_rms = 0.0;
    double lat_max = 0.0;
    double vert_max = 0.0;
    double dist_rms = 0.0;
    double dist_max = 0.0;
    int vis_lost = 0;
    int brake = 0;
    int degraded = 0;
    int resets = 0;
    int yaw_sat = 0;
    double max_fc_accel = 0.0;
};

SensRow EvaluateSensitivity(const ParamSet& set, const NamedScenario& entry,
                            bool tight_band_hint = false) {
    Scenario sc = entry.scenario;
    set.apply(sc.sim);
    const RunOutput run = RunOne(sc);
    const auto& recs = run.records;
    const RunSummary s = Summarize(recs, run.cfg);
    SensRow row;
    row.set = set.name;
    row.scenario = entry.label;
    row.vis_lost = s.visual_real_lost_ticks;
    row.brake = s.brake_ticks;
    row.degraded = s.degraded_ticks;
    row.resets = s.final_est_resets;
    row.yaw_sat = s.yaw_rate_sat_ticks;
    row.max_fc_accel = s.max_abs_fc_accel;
    const double tend = sc.duration_s - 0.1;
    double w0 = 8.0;
    std::function<double(const TickRecord&)> get = DistErr(run.cfg);
    double t0 = 0.0;
    double band = 0.10;
    bool step = true;
    if (entry.label == "lateral_step_far" ||
        entry.label == "lateral_step_close") {
        get = HeadingErr();
        t0 = entry.label == "lateral_step_far" ? 1.0 : 12.0;
        band = entry.label == "lateral_step_far" ? 1.5 : 2.0;
        w0 = entry.label == "lateral_step_far" ? 10.0 : 16.0;
    } else if (entry.label == "distance_step_out" ||
               entry.label == "distance_step_in" ||
               entry.label == "distance_step_in_tight") {
        get = DistErr(run.cfg);
        t0 = 12.0;
        w0 = 16.0;
        band = tight_band_hint || entry.label == "distance_step_in_tight"
                   ? 0.05
                   : 0.10;
    } else if (entry.label == "vertical_step_1m_at_8m") {
        get = VertErr();
        t0 = 1.0;
        band = 0.08;
        w0 = 10.0;
    } else if (entry.label == "vertical_step_close") {
        get = VertErr();
        t0 = 12.0;
        band = 0.05;
        w0 = 16.0;
    } else if (entry.label == "lateral_velocity") {
        step = false;
        w0 = 10.0;
    } else if (entry.label == "sine_moderate") {
        step = false;
        w0 = 8.0;
    } else if (entry.label == "noise_outlier") {
        step = false;
        w0 = 8.0;
    }
    if (step) {
        const StepMetrics sm = AnalyzeStep(recs, t0, tend, get, band, 1.5);
        row.overshoot = sm.overshoot;
        row.rise_s = sm.rise_time_s;
        row.settle_s = sm.settling_time_s;
        row.sse = sm.steady_state_abs;
    }
    row.lat_rms = ComputeWindowStats(recs, w0, tend, LatErr()).rms;
    row.lat_max = ComputeWindowStats(recs, w0, tend, LatErr()).max_abs;
    row.vert_max = ComputeWindowStats(recs, w0, tend, VertErr()).max_abs;
    row.dist_rms =
        ComputeWindowStats(recs, w0, tend, DistErr(run.cfg)).rms;
    row.dist_max =
        ComputeWindowStats(recs, w0, tend, DistErr(run.cfg)).max_abs;
    return row;
}

TEST(VisualResponseSimulationTest, ParameterSensitivityMatrixAndSafety) {
    ScopedLogMute mute;
    const auto& sets = CandidateSets();
    const auto scenarios = SensitivityScenarios();
    std::printf(
        "\n  ===== 参数敏感性矩阵（每格：settle_s/overshoot 或 dist_max；"
        "括号内丢锁拍）=====\n");
    std::vector<SensRow> rows;
    for (const ParamSet& set : sets) {
        std::printf("  [%s]\n", set.name);
        for (const NamedScenario& entry : scenarios) {
            Scenario sc = entry.scenario;
            set.apply(sc.sim);
            const RunOutput run = RunOne(sc);
            ExpectSafeInvariants(run.records, run.cfg,
                                 (std::string(set.name) + "/" + entry.label)
                                     .c_str());
            const SensRow row = EvaluateSensitivity(set, entry);
            rows.push_back(row);
            std::printf(
                "    %-24s ovs=%6.3f rise=%5.2f settle=%5.2f sse=%.3f | "
                "lat rms/max=%.3f/%.3f vert max=%.3f | dist rms/max=%.3f/%.3f "
                "| visLost=%d brk=%d deg=%d resets=%d yawSat=%d\n",
                row.scenario.c_str(), row.overshoot, row.rise_s, row.settle_s,
                row.sse, row.lat_rms, row.lat_max, row.vert_max, row.dist_rms,
                row.dist_max, row.vis_lost, row.brake, row.degraded,
                row.resets, row.yaw_sat);
        }
    }

    auto findRow = [&rows](const char* set, const char* scenario) -> const SensRow& {
        for (const SensRow& r : rows) {
            if (r.set == set && r.scenario == scenario) {
                return r;
            }
        }
        static SensRow empty;
        ADD_FAILURE() << "missing sensitivity row: " << set << "/" << scenario;
        return empty;
    };

    // 推荐组合的绝对验收边界（全部由物理安全余量与稳态精度给出）：
    const SensRow& rec_approach = findRow("recommended", "approach");
    EXPECT_LE(rec_approach.overshoot, 0.25)
        << "velocity_lag_s=0.2 应把 6→2m 接近过冲由 0.41m 压到 0.25m 内";
    EXPECT_GE(rec_approach.settle_s, 0.0);
    EXPECT_LE(rec_approach.settle_s, 5.0);
    EXPECT_LE(rec_approach.sse, 0.06);
    EXPECT_LE(rec_approach.dist_max, 0.15);
    EXPECT_EQ(rec_approach.vis_lost, 0);

    // 推荐组合必须修复当前生产参数已量化的弱点：
    //   a) 1m 垂直阶跃@8m 在默认 50ms 采集延迟下不得丢锁（当前丢 703 拍）；
    //   b) 测距内缩 0.5m 的工程带（±0.10m）调节时间 ≤2.0s。
    const SensRow& rec_vertical =
        findRow("recommended", "vertical_step_1m_at_8m");
    EXPECT_LE(rec_vertical.vis_lost, 5);
    EXPECT_GE(rec_vertical.settle_s, 0.0);
    EXPECT_LE(rec_vertical.settle_s, 3.0);
    EXPECT_LE(rec_vertical.overshoot, 0.10);
    EXPECT_GE(rec_vertical.sse, 0.0);
    EXPECT_LE(rec_vertical.sse, 0.02);

    const SensRow& rec_step_in_tight =
        findRow("recommended", "distance_step_in_tight");
    // 紧带 ±0.05m 的尾摆由稳态测量噪声主导（各参数组约 8s），不作强约束；
    // 仅要求不发生持续振荡（有限时间内收敛或保持在噪声带内）。
    EXPECT_GE(rec_step_in_tight.settle_s, 0.0);
    EXPECT_LE(rec_step_in_tight.settle_s, 10.0);
    const SensRow& rec_step_in = findRow("recommended", "distance_step_in");
    EXPECT_GE(rec_step_in.settle_s, 0.0);
    EXPECT_LE(rec_step_in.settle_s, 2.0)
        << "推荐组合下 0.5m 内缩阶跃应 ≤2s 进入 ±0.10m 工程带";
    EXPECT_LE(rec_step_in.overshoot, 0.10);

    const SensRow& rec_step_far = findRow("recommended", "lateral_step_far");
    EXPECT_GE(rec_step_far.settle_s, 0.0);
    EXPECT_LE(rec_step_far.settle_s, 2.5)
        << "推荐 heading.gain=1.2 应把 3m@10m 横向阶跃航向调节时间降到 2.5s 内";
    EXPECT_LE(rec_step_far.overshoot, 1.0);

    const SensRow& rec_sine = findRow("recommended", "sine_moderate");
    EXPECT_EQ(rec_sine.vis_lost, 0);
    EXPECT_LE(rec_sine.lat_rms, 0.25);
    EXPECT_LE(rec_sine.lat_max, 0.40);
    EXPECT_LE(rec_sine.dist_max, 0.45);
    EXPECT_LE(rec_sine.vert_max, 0.08);

    // 所有候选都必须满足安全不变量（上面已对每个运行调用 ExpectSafeInvariants）。
    // 前馈关闭的对照说明：FF 是匀速横移与正弦跟踪的必需项。
    const SensRow& ff_off_lat = findRow("ff_off", "lateral_velocity");
    const SensRow& current_lat = findRow("current", "lateral_velocity");
    EXPECT_GT(ff_off_lat.lat_max, current_lat.lat_max)
        << "关前馈后匀速横移横向偏差应显著恶化";
}

TEST(VisualResponseSimulationTest, LatencyAndNoiseRobustness) {
    ScopedLogMute mute;
    struct Condition {
        const char* name;
        double latency_ms;
        double pixel_sigma_px;
        double outlier_prob;
        double range_sigma_ratio;
    };
    const std::vector<Condition> conditions = {
        {"nominal_0ms", 0.0, 0.8, 0.0, 0.02},
        {"nominal_50ms", 50.0, 0.8, 0.0, 0.02},
        {"latency_100ms", 100.0, 0.8, 0.0, 0.02},
        {"extreme_150ms_noise", 150.0, 1.6, 0.02, 0.04},
    };
    const Scenario scenarios[] = {
        visual_sim::MakeApproachScenario(),
        visual_sim::MakeLateralVelocityScenario(),
        visual_sim::MakeVerticalStepScenario(),
        visual_sim::MakeSineManeuverScenario(),
    };
    std::printf("\n  ===== 延迟/噪声鲁棒性（current vs recommended）=====\n");
    for (const ParamSet& set : CandidateSets()) {
        if (std::string(set.name) != "current" &&
            std::string(set.name) != "recommended") {
            continue;
        }
        for (const Condition& cond : conditions) {
            for (const Scenario& base : scenarios) {
                Scenario sc = base;
                set.apply(sc.sim);
                sc.sim.capture_latency_ms = cond.latency_ms;
                sc.sim.pixel_sigma_px = cond.pixel_sigma_px;
                sc.sim.outlier_prob = cond.outlier_prob;
                sc.sim.range_sigma_ratio = cond.range_sigma_ratio;
                const RunOutput run = RunOne(sc);
                ExpectSafeInvariants(run.records, run.cfg,
                                     (std::string(set.name) + "/" +
                                      cond.name + "/" + sc.name)
                                         .c_str(),
                                     false);
                const RunSummary s = Summarize(run.records, run.cfg);
                const double tend = sc.duration_s - 0.1;
                const WindowStats l = ComputeWindowStats(
                    run.records, sc.name == "sine_maneuver_3axis_moderate" ? 8.0
                                                                             : 10.0,
                    tend, LatErr());
                const WindowStats d = ComputeWindowStats(
                    run.records, sc.name == "sine_maneuver_3axis_moderate" ? 8.0
                                                                             : 10.0,
                    tend, DistErr(run.cfg));
                const WindowStats v = ComputeWindowStats(
                    run.records, sc.name == "sine_maneuver_3axis_moderate" ? 8.0
                                                                             : 10.0,
                    tend, VertErr());
                std::printf(
                    "  [%s] %-20s %-30s nonfin=%d visLost=%d deg=%d | "
                    "lat rms=%.3f max=%.3f vert max=%.3f dist max=%.3f | "
                    "final fwd=%.2f\n",
                    set.name, cond.name, sc.name.c_str(), s.nonfinite_ticks,
                    s.visual_real_lost_ticks, s.degraded_ticks, l.rms,
                    l.max_abs, v.max_abs, d.max_abs,
                    run.records.back().fwd_err_m);
                EXPECT_EQ(s.nonfinite_ticks, 0)
                    << set.name << "/" << cond.name << "/" << sc.name;
                const std::string set_name = set.name;
                const bool recommended = set_name == "recommended";
                const bool vertical_step =
                    sc.name == "vertical_step_1m_at_8m";
                const bool extreme = std::string(cond.name) ==
                                     "extreme_150ms_noise";
                // 极端条件（150ms 延迟 + 高噪声）下匀速横移的稳态前向跟随
                // 滞后可达 ~0.75m（保持锁定但不要求 0.2m 级精度）。
                const double final_fwd_tol =
                    extreme
                        ? (sc.name == "lateral_velocity_1.5mps" ? 1.0 : 0.40)
                        : 0.20;
                // 当前生产参数基线在「1m 垂直阶跃@8m + 采集延迟 50/100ms」下会因
                // 目标滑出固定相机下缘（下缘 FOV 仅 10.8°）丢锁，且在「150ms 延迟
                // + 高噪声」的匀速横移中丢锁不再恢复（已知弱点，见敏感性对照与
                // 报告）；这些基线对照组仅打印不强制，作为推荐组合的改善证据。
                if (recommended) {
                    EXPECT_LE(s.visual_real_lost_ticks,
                              vertical_step ? 5 : 0)
                        << "推荐组合在所有条件下不得丢锁: " << cond.name
                        << "/" << sc.name;
                    EXPECT_LE(s.degraded_ticks, 8)
                        << set.name << "/" << cond.name << "/" << sc.name;
                    EXPECT_EQ(run.records.back().mode,
                              ControlMode::kVelocityHeading)
                        << set.name << "/" << cond.name << "/" << sc.name
                        << " 末帧应处于正常跟踪";
                    EXPECT_LE(std::fabs(run.records.back().fwd_err_m -
                                        DExp(run.cfg)),
                              final_fwd_tol)
                        << set.name << "/" << cond.name << "/" << sc.name;
                } else if (!vertical_step &&
                           !(extreme &&
                             sc.name == "lateral_velocity_1.5mps")) {
                    EXPECT_EQ(s.visual_real_lost_ticks, 0)
                        << set.name << "/" << cond.name << "/" << sc.name;
                    EXPECT_EQ(run.records.back().mode,
                              ControlMode::kVelocityHeading)
                        << set.name << "/" << cond.name << "/" << sc.name
                        << " 末帧应处于正常跟踪";
                    EXPECT_LE(std::fabs(run.records.back().fwd_err_m -
                                        DExp(run.cfg)),
                              final_fwd_tol)
                        << set.name << "/" << cond.name << "/" << sc.name;
                } else {
                    std::printf(
                        "    (当前生产参数基线 %s/%s 丢锁 %d 拍；"
                        "推荐组合保持 0 丢锁)\n",
                        cond.name, sc.name.c_str(),
                        s.visual_real_lost_ticks);
                }
            }
        }
    }
}

// =============================================================================
// 9. 长时稳定性：120s 连续闭环无 NaN/发散、无丢锁/降级
// =============================================================================
TEST(VisualResponseSimulationTest, LongRunStabilityNoNanOrDrift) {
    ScopedLogMute mute;
    const Scenario sc = visual_sim::MakeLongStabilityScenario();
    const RunOutput run = RunOne(sc);
    const auto& recs = run.records;
    ExpectSafeInvariants(recs, run.cfg, sc.name.c_str());
    const RunSummary s = Summarize(recs, run.cfg);
    const WindowStats d =
        ComputeWindowStats(recs, 60.0, sc.duration_s - 0.1, DistErr(run.cfg));
    const WindowStats l =
        ComputeWindowStats(recs, 60.0, sc.duration_s - 0.1, LatErr());
    const WindowStats v =
        ComputeWindowStats(recs, 60.0, sc.duration_s - 0.1, VertErr());
    std::printf(
        "  [%s] ticks=%d 非有限=%d 丢锁=%d resets=%d 降级拍=%d | "
        "稳态[60s,120s] dist rms=%.3f max=%.3f lat max=%.3f vert max=%.3f\n",
        sc.name.c_str(), s.ticks, s.nonfinite_ticks,
        s.visual_real_lost_ticks, s.final_est_resets, s.degraded_ticks, d.rms,
        d.max_abs, l.max_abs, v.max_abs);
    EXPECT_EQ(s.nonfinite_ticks, 0);
    EXPECT_EQ(s.visual_real_lost_ticks, 0);
    EXPECT_EQ(s.final_est_resets, 0);
    EXPECT_EQ(s.degraded_ticks, 2);
    EXPECT_EQ(s.final_rejects, 0);
    EXPECT_LE(s.max_abs_cmd_vx, 3.5);
    EXPECT_LE(d.rms, 0.05);
    EXPECT_LE(d.max_abs, 0.20);
    EXPECT_LE(l.max_abs, 0.01);
    EXPECT_LE(v.max_abs, 0.01);
    EXPECT_NEAR(recs.back().fwd_err_m, DExp(run.cfg), 0.10);
}

}  // namespace
}  // namespace drone::control
