#pragma once

// =============================================================================
// pid_controller.h —— 位置式 PID 控制器（纯算法构件）
//
// 对应规格：docs/物理追踪思路.md
//   §6.2 距离控制律：前向速度指令 = PID(Δd)，Δd = d − d_exp
//   §8   PID 参数（Kp/Ki/Kd、积分限幅、微分滤波）全部待定/配置化
//
// 特性（热路径零分配、无虚函数、无锁）：
//   - 位置式输出：out = Kp·e + Ki·∫e + Kd·d(e)/dt；
//   - 积分钳位：积分项限幅在 ±integral_limit；
//   - anti-windup（条件积分）：输出饱和且本拍积分增量仍推深饱和时冻结积分，
//     误差反号后允许积分回卷，防止积分饱和与残留；
//   - 运行期动态限幅（2026-12-30）：Update(e, dt, min, max) 叠加本拍动态输出
//     上下限（如距离制动包络），anti-windup 与输出钳位同时感知包络；饱和
//     卷绕后误差反号/归零时清零旧积分，保证反向指令立即生效；
//   - 微分一阶低通：derivative_filter_coef ∈ [0,1)，0 = 不滤波；
//   - ResetIntegral() / Reset() 均 O(1)（Coast 清积分，§6.4）。
// =============================================================================

namespace drone::control {

/// PID 参数（全部来自配置，代码不写死任何数值）
struct PidParams {
    double kp = 0.0;  // 比例增益
    double ki = 0.0;  // 积分增益
    double kd = 0.0;  // 微分增益
    double integral_limit = 0.0;        // 积分项限幅（<=0 表示不限幅）
    double derivative_filter_coef = 0.0;  // 微分一阶低通系数 ∈ [0,1)：越大滤波越强
    double output_limit = 0.0;          // 对称输出限幅（<=0 表示不限幅）
    // 可选非对称输出限幅（2026-12-03 P1-07）：min_output_limit < max_output_limit 时
    // 优先于对称 output_limit 生效，使 anti-windup 在非对称接近/后退限幅下精确触发。
    double min_output_limit = 0.0;
    double max_output_limit = 0.0;
    /// 积分分离门限（2026-12-04 数据驱动，0 = 关闭）：`|error|` 超过该值时**冻结**
    /// 积分累积（已积累的保留），回到门限内再继续。
    /// 为什么必须有：条件积分（anti-windup）只在**输出饱和**时生效，而远距大误差下
    /// 输出远未到限幅（实测 raw=9.1 / 上限 10），于是积分照样一路打满，
    /// 过冲后仍残留 +0.7~+0.8 m/s 顶着前进——SITL 实测过冲 1.59 m 的主因。
    double integral_separation_error = 0.0;
};

/// 单拍 PID 分解（诊断/整定用，2026-12-04）：把"误差 → 三项 → 合成 → 限幅后输出"
/// 全链路暴露出来。调参时只有这一组数能回答"是 P 不够、I 被限死、还是 D 在抖"。
struct PidTerms {
    bool valid = false;   ///< 本拍是否真正参与计算（false = 未调用/dt 非正/被复位）
    double error = 0.0;      ///< 本拍误差 e
    double p_term = 0.0;     ///< kp·e
    double i_term = 0.0;     ///< ki·∫e（∫e 已钳位）
    double d_term = 0.0;     ///< kd·de/dt（已低通）
    double integral = 0.0;   ///< 钳位后的 ∫e 累计值（判断饱和与否）
    double raw = 0.0;        ///< 三项合成、限幅前
    double output = 0.0;     ///< 限幅后输出（= Update 返回值）
    bool saturated_high = false;  ///< raw > max_out
    bool saturated_low = false;   ///< raw < min_out
};

/// 位置式 PID 控制器
class PidController {
public:
    explicit PidController(const PidParams& params);

    /// 单步更新：输入误差与采样间隔（秒），返回限幅后的输出。
    /// dt_s <= 0 时保持上次输出（异常节拍保护）。
    double Update(double error, double dt_s);

    /// 单步更新（运行期动态限幅版）：min_output_limit / max_output_limit 为
    /// 本拍额外生效的输出上下限（如距离制动包络），与构造期静态限幅取交集
    /// 后共同参与 anti-windup 与输出钳位；动态边界非有限或 min > max 时
    /// 忽略动态限幅。无饱和时与两参 Update 行为一致；触及限幅且误差同向
    /// 推深时冻结积分，饱和卷绕后误差反号/归零时清零卷绕积分，避免旧积分
    /// 对抗反向控制（例如距离由远变近后仍残留前进速度）。
    double Update(double error, double dt_s, double min_output_limit,
                  double max_output_limit);

    /// 清空积分项（§6.4：Coast 时防止积分饱和）；保留微分历史与上次输出
    void ResetIntegral();

    /// 清空全部内部状态（积分、微分历史、上次输出）
    void Reset();

    /// 上次输出（只读）
    double LastOutput() const { return last_output_; }

    /// 最近一拍的三项分解（整定/排查用；见 PidTerms 注释）
    const PidTerms& LastTerms() const { return last_terms_; }

private:
    /// 单步更新实现：use_dynamic_limits=true 时把运行期动态限幅与静态限幅
    /// 取交集（交集为空或动态边界非法时退回静态限幅）。
    double UpdateInternal(double error, double dt_s, bool use_dynamic_limits,
                          double dynamic_min, double dynamic_max);

    PidParams params_;

    double integral_ = 0.0;            // 积分累计（已钳位）
    double prev_error_ = 0.0;          // 上次误差（微分用）
    double filtered_derivative_ = 0.0; // 低通后的微分值
    double last_output_ = 0.0;         // 上次输出
    bool has_prev_error_ = false;      // 是否存在有效微分历史
    bool windup_high_ = false;         // 正向饱和卷绕过积分（误差反号/归零时清零）
    bool windup_low_ = false;          // 负向饱和卷绕过积分（误差反号/归零时清零）
    PidTerms last_terms_{};            // 最近一拍的三项分解
};

}  // namespace drone::control
