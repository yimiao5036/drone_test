// =============================================================================
// kalman_filter7_test.cpp —— KalmanFilter7 更新前位置新息门控单测
//
// 覆盖：
//   - 新建轨迹先验协方差很大时允许较大首帧新息，并与解析 2×2 马氏距离一致；
//   - 额外中心噪声方差按公式增大 S、降低马氏距离平方；
//   - 成熟轨迹单帧大跳变超过 χ²(2, 0.9999) 门限，轻微抖动仍可通过；
//   - Coasting 期间预测协方差增长，ORU 式重连新息仍可通过门限；
//   - 非法输入返回 +inf，查询过程不修改滤波器状态。
// =============================================================================

#include <cmath>
#include <cstddef>
#include <limits>

#include <gtest/gtest.h>

#include "perception/kalman_filter7.h"
#include "perception/ocsort.h"
#include "perception/ocsort_geometry.h"

namespace drone::perception {
namespace {

OcSortBox MakeBox(double x1, double y1, double x2, double y2) {
    return OcSortBox{x1, y1, x2, y2};
}

OcSortBox CenteredBox(double center_x, double center_y, double width,
                      double height = -1.0) {
    const double box_height = height < 0.0 ? width : height;
    return MakeBox(center_x - width * 0.5, center_y - box_height * 0.5,
                   center_x + width * 0.5, center_y + box_height * 0.5);
}

double GateNoiseVariance(double box_width, double box_height) {
    const double scale = std::sqrt(box_width * box_height);
    const double center_noise =
        std::max(kOcSortGateCenterNoiseRatio * scale,
                 kOcSortGateMinCenterNoisePx);
    return center_noise * center_noise;
}

TEST(KalmanFilter7GateTest,
     FreshTrackPriorAllowsLargeFirstInnovationWithAnalyticMahalanobis) {
    // Initiate 后 P 位置方差 10、速度方差 10000，Q[0..3]=1、R[0..1]=1。
    // 首帧 Predict 后 S_pos = 10 + 10000 + 1 + 1 = 10012（无额外噪声底）。
    KalmanFilter7 filter;
    filter.Initiate(CenteredBox(0.0, 0.0, 100.0));
    filter.Predict();

    const OcSortBox shifted = CenteredBox(30.0, 40.0, 100.0);
    const double distance_sq =
        filter.CenterInnovationMahalanobisSquared(shifted, 0.0);
    EXPECT_NEAR(distance_sq, 2500.0 / 10012.0, 1e-9);

    // 同点观测新息为 0。
    EXPECT_NEAR(filter.CenterInnovationMahalanobisSquared(
                    CenteredBox(0.0, 0.0, 100.0), 0.0),
                0.0, 1e-12);

    // 先验协方差很大：30,40 的像素新息仍远低于 99.99% 卡方门限。
    EXPECT_LT(distance_sq, kOcSortGateMaxCenterMahalanobisSq);
}

TEST(KalmanFilter7GateTest, ExtraCenterVarianceReducesMahalanobisDistance) {
    KalmanFilter7 filter;
    filter.Initiate(CenteredBox(0.0, 0.0, 100.0));
    filter.Predict();

    const OcSortBox shifted = CenteredBox(30.0, 40.0, 100.0);
    const double base =
        filter.CenterInnovationMahalanobisSquared(shifted, 0.0);
    const double dilated =
        filter.CenterInnovationMahalanobisSquared(shifted, 100.0);
    EXPECT_NEAR(dilated, 2500.0 / (10012.0 + 100.0), 1e-9);
    EXPECT_LT(dilated, base);
}

TEST(KalmanFilter7GateTest,
     MatureTrackRejectsLargeJumpButAllowsMildJitter) {
    const double box_width = 160.0;
    const double box_height = 160.0;
    const OcSortBox target = CenteredBox(640.0, 360.0, box_width, box_height);
    KalmanFilter7 filter;
    filter.Initiate(target);
    for (int frame = 0; frame < 5; ++frame) {
        filter.Predict();
        filter.Update(BoxToZ(target));
    }
    filter.Predict();

    const double extra = GateNoiseVariance(box_width, box_height);
    const double jump_distance_sq = filter.CenterInnovationMahalanobisSquared(
        CenteredBox(695.0, 325.0, box_width, box_height), extra);
    EXPECT_GT(jump_distance_sq, kOcSortGateMaxCenterMahalanobisSq);
    EXPECT_GT(jump_distance_sq, 3.0 * kOcSortGateMaxCenterMahalanobisSq);

    const double jitter_distance_sq =
        filter.CenterInnovationMahalanobisSquared(
            CenteredBox(643.0, 358.0, box_width, box_height), extra);
    EXPECT_LT(jitter_distance_sq, kOcSortGateMaxCenterMahalanobisSq);
    EXPECT_GT(jitter_distance_sq, 0.0);
}

TEST(KalmanFilter7GateTest,
     CoastingCovarianceGrowthAllowsOruStyleReconnect) {
    // 与 OcSortTest.OruKeepsIdAcrossMissingFramesAndRecoversVelocity 相同的
    // 观测序列：匀速 10px/帧 3 帧、漏检 3 帧后重连到前方 20px。
    KalmanFilter7 filter;
    filter.Initiate(MakeBox(100.0, 100.0, 140.0, 140.0));
    filter.Predict();
    filter.Update(BoxToZ(MakeBox(110.0, 100.0, 150.0, 140.0)));
    filter.Predict();
    filter.Update(BoxToZ(MakeBox(120.0, 100.0, 160.0, 140.0)));
    for (int missing = 0; missing < 3; ++missing) {
        filter.Predict();
        filter.UpdateMissing();
    }
    filter.Predict();

    const double extra = GateNoiseVariance(40.0, 40.0);
    const double reconnect_distance_sq =
        filter.CenterInnovationMahalanobisSquared(
            CenteredBox(180.0, 120.0, 40.0), extra);
    EXPECT_GT(reconnect_distance_sq, 0.0);
    EXPECT_LE(reconnect_distance_sq, kOcSortGateMaxCenterMahalanobisSq)
        << "Coasting 协方差增长后 ORU 重连新息不应被位置门控误拒";
}

TEST(KalmanFilter7GateTest,
     InvalidInputsReturnInfinityAndDoNotMutateState) {
    KalmanFilter7 filter;
    filter.Initiate(CenteredBox(100.0, 100.0, 80.0));
    filter.Predict();
    const KfState before = filter.State();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(std::isinf(filter.CenterInnovationMahalanobisSquared(
        MakeBox(10.0, 10.0, 5.0, 5.0), 0.0)));
    EXPECT_TRUE(std::isinf(filter.CenterInnovationMahalanobisSquared(
        MakeBox(nan, 10.0, 20.0, 20.0), 0.0)));
    EXPECT_TRUE(std::isinf(filter.CenterInnovationMahalanobisSquared(
        CenteredBox(100.0, 100.0, 80.0), -1.0)));
    EXPECT_TRUE(std::isinf(filter.CenterInnovationMahalanobisSquared(
        CenteredBox(100.0, 100.0, 80.0), nan)));
    EXPECT_TRUE(std::isinf(filter.CenterInnovationMahalanobisSquared(
        CenteredBox(100.0, 100.0, 80.0), inf)));

    const double valid = filter.CenterInnovationMahalanobisSquared(
        CenteredBox(102.0, 100.0, 80.0), 0.0);
    EXPECT_TRUE(std::isfinite(valid));
    EXPECT_GE(valid, 0.0);
    EXPECT_EQ(filter.State(), before);
}

}  // namespace
}  // namespace drone::perception
