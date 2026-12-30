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
// 2026-12-30：支持每拍传入运行期动态输出限幅（如距离制动包络），anti-windup
// 与输出钳位都按“静态限幅 ∩ 动态限幅”生效；饱和冻结留下的卷绕积分在误差
// 反号/归零时清零，避免旧积分对抗反向控制（包络外钳位时尤其重要）。
// =============================================================================

#include "control/pid_controller.h"

#include <cmath>

#include "control/rate_limiter.h"

namespace drone::control {

PidController::PidController(const PidParams& params) : params_(params) {}

double PidController::Update(double error, double dt_s) {
    return UpdateInternal(error, dt_s, /*use_dynamic_limits=*/false, 0.0, 0.0);
}

double PidController::Update(double error, double dt_s,
                             double min_output_limit,
                             double max_output_limit) {
    return UpdateInternal(error, dt_s, /*use_dynamic_limits=*/true,
                          min_output_limit, max_output_limit);
}

double PidController::UpdateInternal(double error, double dt_s,
                                     bool use_dynamic_limits,
                                     double dynamic_min,
                                     double dynamic_max) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0 || !std::isfinite(error)) {
        // 异常节拍/输入保护：保持上次输出；本拍没有真正计算，分解标记为无效，
        // 避免整定 CSV 把"沿用上一拍"误读成"本拍三项算出来就是这样"，
        // 也避免 NaN/Inf 污染积分、微分历史和输出。
        last_terms_.valid = false;
        return last_output_;
    }

    // ---- 本拍生效的输出限幅：静态限幅 ∩ 运行期动态限幅（制动包络） ----
    // 静态：非对称 min<max 优先，否则对称 output_limit（<=0 表示不限幅）。
    // 动态：上下界均有限且 min<=max 时生效（包络在 |Δd|=0 处为 0，允许 min==max）；
    //       与静态限幅交集为空时保守退回静态限幅，避免矛盾边界导致无界输出。
    const bool has_static_asymmetric =
        params_.min_output_limit < params_.max_output_limit;
    const bool has_static_limit =
        has_static_asymmetric || params_.output_limit > 0.0;
    double min_out = has_static_asymmetric ? params_.min_output_limit
                                           : -params_.output_limit;
    double max_out = has_static_asymmetric ? params_.max_output_limit
                                           : params_.output_limit;
    bool has_limit = has_static_limit;
    if (use_dynamic_limits && std::isfinite(dynamic_min) &&
        std::isfinite(dynamic_max) && dynamic_min <= dynamic_max) {
        if (has_limit) {
            const double combined_min = std::max(min_out, dynamic_min);
            const double combined_max = std::min(max_out, dynamic_max);
            if (combined_min <= combined_max) {
                min_out = combined_min;
                max_out = combined_max;
            }
        } else {
            min_out = dynamic_min;
            max_out = dynamic_max;
            has_limit = true;
        }
    }

    // ---- 饱和卷绕后的积分回退（2026-12-30 动态包络 anti-windup） ----
    // 条件积分在正向/负向限幅处冻结期间积分停在饱和边界；若误差随后反向
    // 或归零，旧积分只会对抗新的控制方向（例如距离由远变近仍推着前进）。
    // 清零卷绕积分并从本拍反向误差重新累积；从未发生饱和卷绕时不触发，
    // 线性区行为保持不变。
    if ((windup_high_ && error <= 0.0) || (windup_low_ && error >= 0.0)) {
        integral_ = 0.0;
        windup_high_ = false;
        windup_low_ = false;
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

    // ---- anti-windup（条件积分，C1 + 2026-12-03 P1-07 非对称限幅支持 +
    //      2026-12-30 运行期动态限幅/包络支持） ----
    // 冻结判据基于"本拍积分增量方向"（error·dt）：输出达到对应方向饱和限幅
    // 且本拍增量仍在推深该方向饱和时冻结积分；误差反号后允许立即回卷。
    const bool saturated_high = has_limit && raw > max_out;
    const bool saturated_low = has_limit && raw < min_out;
    const bool increment_pushes_deeper =
        (saturated_high && error * dt_s > 0.0) ||
        (saturated_low && error * dt_s < 0.0);
    if (!increment_pushes_deeper) {
        integral_ = integral_candidate;
    }
    // 标记卷绕方向：同向推深饱和时冻结的积分可能在误差反号后继续占优，
    // 下一次 Update 入口按上方位/反号规则清零。
    if (saturated_high && error > 0.0) {
        windup_high_ = true;
    } else if (saturated_low && error < 0.0) {
        windup_low_ = true;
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
    windup_high_ = false;
    windup_low_ = false;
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
    windup_high_ = false;
    windup_low_ = false;
    last_terms_ = PidTerms{};  // 复位后不得留下上一次闭环的三项分解
}

}  // namespace drone::control
