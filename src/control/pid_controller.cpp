// =============================================================================
// pid_controller.cpp —— 位置式 PID 控制器实现
//
// 对应规格：docs/物理追踪思路.md
//   §6.2 前向速度指令 = PID(Δd)
//   §6.4 Coast 时积分项清空（ResetIntegral）
//
// anti-windup 策略（条件积分）：输出达到饱和限幅且本拍积分增量仍在
// 推深饱和时，冻结本步积分累加（不采纳候选积分值），防止积分饱和；
// 误差反号后增量反向、允许积分回卷，避免饱和残留。
// =============================================================================

#include "control/pid_controller.h"

#include <cmath>

#include "control/rate_limiter.h"

namespace drone::control {

PidController::PidController(const PidParams& params) : params_(params) {}

double PidController::Update(double error, double dt_s) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0 || !std::isfinite(error)) {
        // 异常节拍/输入保护：保持上次输出；本拍没有真正计算，分解标记为无效，
        // 避免整定 CSV 把"沿用上一拍"误读成"本拍三项算出来就是这样"，
        // 也避免 NaN/Inf 污染积分、微分历史和输出。
        last_terms_.valid = false;
        return last_output_;
    }

    // ---- 积分：候选值先钳位（积分限幅）+ 积分分离（大误差仅冻结同向累积，允许反向回卷） ----
    // 2026-12-07 修复反向大误差死锁：若已有非零积分而误差突然反向阶跃到分离门限外，
    // 允许积分向零回卷（并在大误差区过零时止步于 0，不向反方向推深），避免旧积分锁死对抗 P 项。
    const bool outside_sep =
        params_.integral_separation_error > 0.0 &&
        std::fabs(error) > params_.integral_separation_error;
    const bool unwinding_existing_integral =
        (integral_ > 0.0 && error < 0.0) || (integral_ < 0.0 && error > 0.0);
    const bool integrate_allowed = !outside_sep || unwinding_existing_integral;
    double integral_candidate = integral_;
    if (integrate_allowed) {
        integral_candidate = integral_ + error * dt_s;
        if (outside_sep && unwinding_existing_integral &&
            ((integral_ > 0.0 && integral_candidate < 0.0) ||
             (integral_ < 0.0 && integral_candidate > 0.0))) {
            integral_candidate = 0.0;
        }
        if (params_.integral_limit > 0.0) {
            integral_candidate = Clamp(integral_candidate,
                                       -params_.integral_limit,
                                       params_.integral_limit);
        }
    }

    // ---- 微分：一阶低通滤波（系数 ∈ [0,1)，0 = 不滤波） ----
    double derivative = 0.0;
    if (has_prev_error_) {
        derivative = (error - prev_error_) / dt_s;
        const double coef = params_.derivative_filter_coef;
        derivative = coef * filtered_derivative_ + (1.0 - coef) * derivative;
    }
    filtered_derivative_ = derivative;
    prev_error_ = error;
    has_prev_error_ = true;

    // ---- 位置式合成 ----
    const double integral_term = params_.ki * integral_candidate;
    const double raw = params_.kp * error + integral_term + params_.kd * derivative;

    // ---- anti-windup（条件积分，C1 + 2026-12-03 P1-07 非对称限幅支持） ----
    // 冻结判据基于"本拍积分增量方向"（error·dt）：输出达到对应方向饱和限幅
    // 且本拍增量仍在推深该方向饱和时冻结积分；误差反号后允许立即回卷。
    const bool has_asymmetric = params_.min_output_limit < params_.max_output_limit;
    const bool has_limit = has_asymmetric || params_.output_limit > 0.0;
    const double min_out =
        has_asymmetric ? params_.min_output_limit : -params_.output_limit;
    const double max_out =
        has_asymmetric ? params_.max_output_limit : params_.output_limit;
    const bool saturated_high = has_limit && raw > max_out;
    const bool saturated_low = has_limit && raw < min_out;
    const bool increment_pushes_deeper =
        (saturated_high && error * dt_s > 0.0) ||
        (saturated_low && error * dt_s < 0.0);
    if (!increment_pushes_deeper) {
        integral_ = integral_candidate;
    }

    // ---- 输出限幅 ----
    if (has_limit) {
        last_output_ = Clamp(raw, min_out, max_out);
    } else {
        last_output_ = raw;
    }

    // ---- 三项分解（2026-12-04，整定/排查用；热路径仅写几个 double） ----
    last_terms_.valid = true;
    last_terms_.error = error;
    last_terms_.p_term = params_.kp * error;
    last_terms_.i_term = integral_term;
    last_terms_.d_term = params_.kd * derivative;
    last_terms_.integral = integral_;
    last_terms_.raw = raw;
    last_terms_.output = last_output_;
    last_terms_.saturated_high = saturated_high;
    last_terms_.saturated_low = saturated_low;
    return last_output_;
}

void PidController::ResetIntegral() {
    integral_ = 0.0;  // §6.4：Coast 清积分，防积分饱和
    // 诊断快照同步失效：避免调用方在 ResetIntegral 之后仍读到复位前的
    // i_term/integral/valid=true，把旧闭环数据误当成复位后的状态。
    last_terms_ = PidTerms{};
}

void PidController::Reset() {
    integral_ = 0.0;
    prev_error_ = 0.0;
    filtered_derivative_ = 0.0;
    last_output_ = 0.0;
    has_prev_error_ = false;
    last_terms_ = PidTerms{};  // 复位后不得留下上一次闭环的三项分解
}

}  // namespace drone::control
