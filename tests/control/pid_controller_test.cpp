// =============================================================================
// pid_controller_test.cpp —— PidController 单元测试
//
// 覆盖（物理追踪思路 §6.2 / §6.4）：
//   位置式 P/I/D 三项、积分钳位、输出限幅、异常节拍保护、
//   anti-windup 条件积分（C1 修复回归：饱和冻结 + 误差反号回卷）、
//   ResetIntegral / Reset 行为。
// =============================================================================

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "control/pid_controller.h"

namespace {

using drone::control::PidController;
using drone::control::PidParams;

PidParams MakeParams(double kp, double ki, double kd, double integral_limit,
                     double output_limit, double filter_coef = 0.0) {
    PidParams p;
    p.kp = kp;
    p.ki = ki;
    p.kd = kd;
    p.integral_limit = integral_limit;
    p.derivative_filter_coef = filter_coef;
    p.output_limit = output_limit;
    return p;
}

TEST(PidControllerTest, ProportionalOnly) {
    PidController pid(MakeParams(2.0, 0.0, 0.0, 0.0, 0.0));
    EXPECT_DOUBLE_EQ(pid.Update(3.0, 0.1), 6.0);
    EXPECT_DOUBLE_EQ(pid.Update(-1.5, 0.1), -3.0);
}

TEST(PidControllerTest, IntegralAccumulates) {
    PidController pid(MakeParams(0.0, 1.0, 0.0, 0.0, 0.0));
    // 两拍 error=2、dt=0.5：积分累计 1.0 → 2.0
    EXPECT_DOUBLE_EQ(pid.Update(2.0, 0.5), 1.0);
    EXPECT_DOUBLE_EQ(pid.Update(2.0, 0.5), 2.0);
}

TEST(PidControllerTest, IntegralClampedToLimit) {
    PidController pid(MakeParams(0.0, 1.0, 0.0, /*integral_limit=*/1.0, 0.0));
    for (int i = 0; i < 5; ++i) {
        pid.Update(10.0, 1.0);
    }
    // 积分候选值被钳位在 1.0 → 输出恒为 1.0
    EXPECT_DOUBLE_EQ(pid.LastOutput(), 1.0);
}

TEST(PidControllerTest, OutputClampedToLimit) {
    PidController pid(MakeParams(10.0, 0.0, 0.0, 0.0, /*output_limit=*/3.0));
    EXPECT_DOUBLE_EQ(pid.Update(1.0, 0.1), 3.0);
    EXPECT_DOUBLE_EQ(pid.Update(-1.0, 0.1), -3.0);
}

TEST(PidControllerTest, AntiWindupFreezeWhileSaturatedSameDirection) {
    // kp=0、ki=2、output_limit=5：error=+1 持续饱和时积分冻结，
    // 输出恒钉在 +5（10 拍累计 10 拍也不会让积分继续增长）。
    PidController pid(MakeParams(0.0, 2.0, 0.0, 0.0, 5.0));
    for (int i = 0; i < 10; ++i) {
        EXPECT_DOUBLE_EQ(pid.Update(10.0, 1.0), 5.0);
    }
}

TEST(PidControllerTest, AntiWindupUnwindsAfterErrorFlips) {
    // C1 回归：误差反号后积分必须立即回卷（旧判据"积分与输出同向"会
    // 冻结回卷、输出一直钉在 +5）。
    // kp=0、ki=2、limit=5：+10 饱和 3 拍、积分冻结在 0；
    // error=-1 首拍 → 输出 2×(-1) = -2（立即回卷）；
    // 持续负误差使输出到达负饱和 -5（积分冻结在 -2，输出 = clamp(-6)）。
    PidController pid(MakeParams(0.0, 2.0, 0.0, 0.0, 5.0));
    for (int i = 0; i < 3; ++i) {
        EXPECT_DOUBLE_EQ(pid.Update(10.0, 1.0), 5.0);
    }
    EXPECT_DOUBLE_EQ(pid.Update(-1.0, 1.0), -2.0);  // 首拍立即回卷
    double out = -2.0;
    for (int i = 1; i < 12; ++i) {
        out = pid.Update(-1.0, 1.0);
    }
    EXPECT_NEAR(out, -5.0, 1e-9);  // 旧判据此处仍为 +5.0
}

TEST(PidControllerTest, DerivativeFirstStepIsZero) {
    PidController pid(MakeParams(0.0, 0.0, 1.0, 0.0, 0.0));
    // 首拍无微分历史：微分项为 0
    EXPECT_DOUBLE_EQ(pid.Update(5.0, 1.0), 0.0);
}

TEST(PidControllerTest, DerivativeWithLowPassFilter) {
    PidController pid(MakeParams(0.0, 0.0, 1.0, 0.0, 0.0, /*filter=*/0.5));
    pid.Update(0.0, 1.0);  // 建立微分历史（导数 0）
    // 第二拍原始导数 1.0，低通后 0.5×0 + 0.5×1.0 = 0.5
    EXPECT_DOUBLE_EQ(pid.Update(1.0, 1.0), 0.5);
}

TEST(PidControllerTest, ZeroOrNegativeDtHoldsLastOutput) {
    PidController pid(MakeParams(1.0, 0.0, 0.0, 0.0, 0.0));
    EXPECT_DOUBLE_EQ(pid.Update(2.0, 0.1), 2.0);
    EXPECT_DOUBLE_EQ(pid.Update(99.0, 0.0), 2.0);
    EXPECT_DOUBLE_EQ(pid.Update(99.0, -1.0), 2.0);
}

TEST(PidControllerTest, NonFiniteDtOrErrorHoldsLastOutputWithoutStatePollution) {
    PidController pid(MakeParams(1.0, 1.0, 1.0, 10.0, 0.0));
    ASSERT_DOUBLE_EQ(pid.Update(2.0, 0.5), 3.0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_DOUBLE_EQ(pid.Update(99.0, nan), 3.0);
    EXPECT_DOUBLE_EQ(pid.Update(99.0, inf), 3.0);
    EXPECT_DOUBLE_EQ(pid.Update(nan, 0.5), 3.0);
    EXPECT_DOUBLE_EQ(pid.Update(inf, 0.5), 3.0);
    EXPECT_FALSE(pid.LastTerms().valid);
    // 输入恢复有限后：积分/微分历史未被 NaN 污染（积分仍为 1.0，prev_error=2.0）。
    const double out = pid.Update(2.0, 0.5);
    EXPECT_TRUE(std::isfinite(out));
    EXPECT_DOUBLE_EQ(pid.LastTerms().integral, 2.0);
    EXPECT_DOUBLE_EQ(pid.LastTerms().d_term, 0.0);
}

TEST(PidControllerTest, ResetIntegralClearsOnlyIntegral) {
    PidController pid(MakeParams(0.0, 1.0, 1.0, 0.0, 0.0));
    pid.Update(2.0, 1.0);  // 积分 = 2
    pid.ResetIntegral();
    // 积分清零、微分历史保留：输出应为 kd×(0−2)/1 = −2
    EXPECT_DOUBLE_EQ(pid.Update(0.0, 1.0), -2.0);
}

TEST(PidControllerTest, ResetIntegralInvalidatesStaleTerms) {
    PidController pid(MakeParams(0.0, 1.0, 0.0, 10.0, 0.0));
    pid.Update(2.0, 1.0);
    ASSERT_TRUE(pid.LastTerms().valid);
    ASSERT_DOUBLE_EQ(pid.LastTerms().integral, 2.0);
    pid.ResetIntegral();
    EXPECT_FALSE(pid.LastTerms().valid);
    EXPECT_DOUBLE_EQ(pid.LastTerms().integral, 0.0);
    EXPECT_DOUBLE_EQ(pid.LastTerms().i_term, 0.0);
    EXPECT_DOUBLE_EQ(pid.Update(0.0, 1.0), 0.0);
}

TEST(PidControllerTest, ResetClearsEverything) {
    PidController pid(MakeParams(1.0, 1.0, 1.0, 0.0, 0.0));
    pid.Update(5.0, 1.0);
    pid.Reset();
    EXPECT_DOUBLE_EQ(pid.LastOutput(), 0.0);
    // 全清后等同全新控制器：首拍无微分历史
    EXPECT_DOUBLE_EQ(pid.Update(3.0, 1.0), 3.0 + 3.0);  // kp·e + ki·∫e
}

// 回归（P1-07）：非对称输出限幅（如后退 -1.0 / 前进 +3.0）下，
// 负向输出在 -1.0 即触发 anti-windup 冻结积分，不得卷绕到 -3.0。
TEST(PidControllerTest, AsymmetricLimitsTriggerAntiWindupAtNegativeBound) {
    PidParams p;
    p.kp = 0.5;
    p.ki = 1.0;
    p.kd = 0.0;
    p.integral_limit = 10.0;
    p.output_limit = 3.0;
    p.min_output_limit = -1.0;
    p.max_output_limit = 3.0;
    PidController pid(p);

    // 连续 20 拍大负误差：输出钳在 -1.0，积分应在首拍触达 -1.0 后立即冻结。
    for (int i = 0; i < 20; ++i) {
        EXPECT_DOUBLE_EQ(pid.Update(-5.0, 0.1), -1.0);
    }
    // 误差翻正 (+2.0)：kp*2 = +1.0，若积分未卷绕（保持 0），首拍输出立即可正；
    // 若旧实现对负向按 -3.0 判饱和，积分已卷绕到 -2.5+，首拍输出仍为负。
    EXPECT_GT(pid.Update(2.0, 0.1), 0.5)
        << "非对称限幅下负向饱和点(-1.0)应立即冻结积分，误差翻正后立即恢复正向响应";
}

TEST(PidControllerTest, IntegralSeparationUnwindsOnReverseLargeStepWithoutOvershoot) {
    // 回归用例（2026-12-07）：积分分离门限 1.0，小误差区累积正积分后，
    // 1) 同向大误差(+3.0) 必须冻结积分不继续推深；
    // 2) 反向大误差(-3.0) 必须允许旧正积分回卷并止步于 0，不得锁死对抗 P 项，
    //    也不得在大误差区反向累积出负积分。
    PidParams p;
    p.kp = 0.0;
    p.ki = 1.0;
    p.kd = 0.0;
    p.integral_limit = 10.0;
    p.integral_separation_error = 1.0;
    PidController pid(p);

    // 小误差区累积正积分至 +1.0
    EXPECT_DOUBLE_EQ(pid.Update(0.5, 1.0), 0.5);
    EXPECT_DOUBLE_EQ(pid.Update(0.5, 1.0), 1.0);

    // 同向大误差 +3.0 (>1.0)：冻结在 +1.0
    EXPECT_DOUBLE_EQ(pid.Update(3.0, 1.0), 1.0);
    EXPECT_DOUBLE_EQ(pid.LastTerms().integral, 1.0);

    // 反向大误差 -2.0 (>1.0)，dt=0.25：回卷 1.0 + (-2.0*0.25) = +0.5
    EXPECT_DOUBLE_EQ(pid.Update(-2.0, 0.25), 0.5);
    EXPECT_DOUBLE_EQ(pid.LastTerms().integral, 0.5);

    // 再来一拍反向大误差 -2.0，dt=1.0：过零止步于 0.0，不得反向推深到 -1.5
    EXPECT_DOUBLE_EQ(pid.Update(-2.0, 1.0), 0.0);
    EXPECT_DOUBLE_EQ(pid.LastTerms().integral, 0.0);

    // 后续保持 -2.0：积分留在 0.0
    EXPECT_DOUBLE_EQ(pid.Update(-2.0, 1.0), 0.0);
    EXPECT_DOUBLE_EQ(pid.LastTerms().integral, 0.0);
}

}  // namespace
