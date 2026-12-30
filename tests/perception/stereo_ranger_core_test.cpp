// =============================================================================
// stereo_ranger_core_test —— 双目测距 v2（稀疏 Census）核心单测
//
// 覆盖：
//   - 校正映射表黄金采样点（对拍 OpenCV initUndistortRectifyMap）
//   - 源图→校正图映射与映射表互逆（往返一致性）
//   - 黄金场景端到端：合成标定渲染图 + 注入关键点 → 聚合距离/视差/点数/IQR
//     对拍 Python 参考实现（tests/perception/data/stereo_golden.h）
//   - 合成视差场：整数视差复原、近端簇选择、截断标志
//   - 单帧原始测量：无时序滤波/确认，单帧野值原样输出，track_id 换轨无旧状态，
//     多框 Top-K 兼容（时序门控/平滑由下游 RelativeTargetEstimator 负责）
//   - 预热/黑帧跳过、输入尺寸非法、配置与矩阵校验拒绝
// =============================================================================

#include "perception/stereo_ranger_core.h"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "data/stereo_golden.h"

namespace drone::perception {
namespace {

// 黄金数据（testdata）为 320×240 合成标定；合成视差场用例用 1280×240，
// 以便构造"参考窗口跨内列/边界列编码路径"的边缘关键点（列 ≥ W−3）。
using testdata::kViewHeight;
using testdata::kViewWidth;   // 仅黄金数据用例使用
constexpr int kSynthW = 1280;
constexpr int kSynthH = 240;

StereoRangerConfig TestConfig() {
    StereoRangerConfig cfg;
    cfg.disp_min_px = 4.0;
    cfg.disp_max_px = 40.0;
    cfg.coarse_stride = 2;
    cfg.fine_halfwidth = 6;
    cfg.warmup_frames = 0;
    return cfg;
}

common::DetectionResult MakeBox(double x0, double y0, double x1, double y1,
                                std::uint32_t class_id = 0) {
    common::DetectionResult box;
    box.class_id = class_id;
    box.confidence = 0.9f;
    box.bbox_x = static_cast<float>(x0);
    box.bbox_y = static_cast<float>(y0);
    box.bbox_w = static_cast<float>(x1 - x0);
    box.bbox_h = static_cast<float>(y1 - y0);
    return box;
}

common::DetectionResult MakeTrackedBox(double x0, double y0, double x1,
                                       double y1, std::uint32_t track_id) {
    common::DetectionResult box = MakeBox(x0, y0, x1, y1);
    box.track_id = track_id;
    return box;
}

std::vector<std::uint8_t> LoadBin(const std::string& name) {
    const std::string path =
        std::string(TEST_SOURCE_DIR) + "/tests/perception/data/" + name;
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        throw std::runtime_error("无法打开黄金数据: " + path);
    }
    std::vector<std::uint8_t> data(
        static_cast<std::size_t>(kViewWidth) * kViewHeight);
    input.read(reinterpret_cast<char*>(data.data()),
               static_cast<std::streamsize>(data.size()));
    if (input.gcount() != static_cast<std::streamsize>(data.size())) {
        throw std::runtime_error("黄金数据长度不符: " + path);
    }
    return data;
}

/// 合成确定性纹理，供视差场用例（与黄金数据无关，自包含）。
std::uint8_t TextureAt(int x, int y) {
    const int v =
        (x * 7 + y * 13 + (x / 3) * 5 + (y / 5) * 11 + (x * y) % 17) % 251;
    return static_cast<std::uint8_t>(v);
}

std::vector<std::uint8_t> MakeRefImage() {
    std::vector<std::uint8_t> img(static_cast<std::size_t>(kSynthW) * kSynthH);
    for (int y = 0; y < kSynthH; ++y) {
        for (int x = 0; x < kSynthW; ++x) {
            img[static_cast<std::size_t>(y) * kSynthW + x] = TextureAt(x, y);
        }
    }
    return img;
}

/// 目标图：aux(x,y) = ref(x + d(x), y)（列相关视差场，便于近端簇/截断用例）。
std::vector<std::uint8_t> MakeAuxImage(const std::vector<int>& disp_for_col) {
    const std::vector<std::uint8_t> ref = MakeRefImage();
    std::vector<std::uint8_t> aux(static_cast<std::size_t>(kSynthW) * kSynthH);
    for (int y = 0; y < kSynthH; ++y) {
        for (int x = 0; x < kSynthW; ++x) {
            const int sx = std::min(kSynthW - 1, x + disp_for_col[x]);
            aux[static_cast<std::size_t>(y) * kSynthW + x] =
                ref[static_cast<std::size_t>(y) * kSynthW + sx];
        }
    }
    return aux;
}

/// 单位校正矩阵（无畸变、R=I、主点居中、基线 B）：rect↔source 映射退化为
/// 恒等，合成"已校正"输入图可直接构造已知视差场（不经过真实校正几何）。
StereoRectifyMatrices IdentityMatrices(double fx = 200.0, double baseline = 0.05) {
    StereoRectifyMatrices m;
    m.view_width = kSynthW;
    m.view_height = kSynthH;
    const double cx = 0.5 * (kSynthW - 1);
    const double cy = 0.5 * (kSynthH - 1);
    m.k_ref[0] = fx; m.k_ref[4] = fx; m.k_ref[2] = cx; m.k_ref[5] = cy; m.k_ref[8] = 1.0;
    m.k_aux[0] = fx; m.k_aux[4] = fx; m.k_aux[2] = cx; m.k_aux[5] = cy; m.k_aux[8] = 1.0;
    m.r_ref[0] = m.r_ref[4] = m.r_ref[8] = 1.0;
    m.r_aux[0] = m.r_aux[4] = m.r_aux[8] = 1.0;
    m.p_ref[0] = fx; m.p_ref[5] = fx; m.p_ref[2] = cx; m.p_ref[6] = cy; m.p_ref[10] = 1.0;
    m.p_aux[0] = fx; m.p_aux[5] = fx; m.p_aux[2] = cx; m.p_aux[6] = cy; m.p_aux[10] = 1.0;
    m.p_aux[3] = -fx * baseline;
    m.baseline_m = baseline;
    m.fx_rect_px = fx;
    m.fxb_m_px = fx * baseline;
    return m;
}

GrayImageView View(const std::vector<std::uint8_t>& img) {
    return GrayImageView{img.data(), kViewWidth, kViewHeight, kViewWidth};
}

/// 合成视差场用例的视图（1280×240）。
GrayImageView ViewSynth(const std::vector<std::uint8_t>& img) {
    return GrayImageView{img.data(), kSynthW, kSynthH, kSynthW};
}

/// 6×8 网格关键点（≥min_points=30），覆盖目标区域。
std::vector<std::pair<float, float>> GridKeypoints() {
    std::vector<std::pair<float, float>> keypoints;
    for (int gy = 0; gy < 6; ++gy) {
        for (int gx = 0; gx < 8; ++gx) {
            keypoints.emplace_back(26.0f + gx * 36.0f, 34.0f + gy * 34.0f);
        }
    }
    return keypoints;
}

// ---------------------------------------------------------------------------
// 校正映射表：黄金采样点（对拍 OpenCV）
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, RectifyMapMatchesOpenCvGolden) {
    StereoRangerCore core(TestConfig(), testdata::Matrices());
    for (const auto& s : testdata::kMapSamples) {
        float u = 0.0f;
        float v = 0.0f;
        ASSERT_TRUE(core.RectToSourceRef(static_cast<float>(s.u),
                                         static_cast<float>(s.v), &u, &v))
            << "采样点越界: " << s.u << "," << s.v;
        EXPECT_NEAR(u, s.ref_x, 0.01f) << "ref_x @" << s.u << "," << s.v;
        EXPECT_NEAR(v, s.ref_y, 0.01f) << "ref_y @" << s.u << "," << s.v;
    }
}

// ---------------------------------------------------------------------------
// 映射互逆：校正→源→校正 往返一致（解析式与映射表互相印证）
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, SourceToRectRoundTrip) {
    StereoRangerCore core(TestConfig(), testdata::Matrices());
    int checked = 0;
    for (int y = 20; y < kViewHeight - 20; y += 17) {
        for (int x = 20; x < kViewWidth - 20; x += 19) {
            float su = 0.0f;
            float sv = 0.0f;
            ASSERT_TRUE(core.RectToSourceRef(static_cast<float>(x),
                                             static_cast<float>(y), &su, &sv));
            double rx = 0.0;
            double ry = 0.0;
            ASSERT_TRUE(core.SourceToRectRef(su, sv, &rx, &ry));
            EXPECT_NEAR(rx, x, 0.35) << "往返 x @" << x << "," << y;
            EXPECT_NEAR(ry, y, 0.35) << "往返 y @" << x << "," << y;
            ++checked;
        }
    }
    EXPECT_GT(checked, 100);
}

// ---------------------------------------------------------------------------
// 黄金场景端到端：与 Python 参考实现（同一合成标定 + 渲染图）对拍
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, GoldenSceneMatchesReferenceAggregate) {
    const std::vector<std::uint8_t> ref = LoadBin("stereo_ref.bin");
    const std::vector<std::uint8_t> aux = LoadBin("stereo_aux.bin");

    StereoRangerCore core(TestConfig(), testdata::Matrices());
    std::vector<std::pair<float, float>> keypoints;
    for (const auto& kp : testdata::kKeypoints) {
        keypoints.emplace_back(kp[0], kp[1]);
    }
    core.SetKeypointsOverride(keypoints);

    const auto box = MakeBox(testdata::kBboxX0, testdata::kBboxY0,
                             testdata::kBboxX1, testdata::kBboxY1);
    // 黄金数据为 320×240（testdata 尺寸），用 View 而非合成用例的 ViewSynth
    const auto results = core.Process(View(ref), View(aux), {box});
    ASSERT_EQ(results.size(), 1u);
    ASSERT_TRUE(results[0].available) << "黄金场景应可用（簇点数不足）";

    EXPECT_NEAR(results[0].z_m, testdata::kExpectedZ, 0.02)
        << "端到端 Z 与参考实现偏差过大";
    EXPECT_NEAR(results[0].disparity_px, testdata::kExpectedDisparity, 0.3)
        << "端到端视差与参考实现偏差过大";
    EXPECT_NEAR(results[0].iqr_px, testdata::kExpectedIqr, 0.15);
    EXPECT_NEAR(results[0].euclid_m, testdata::kExpectedEuclid, 0.05);
    EXPECT_GE(results[0].cluster_points, testdata::kExpectedClusterPoints - 3);
    EXPECT_FALSE(results[0].clipped);
    EXPECT_EQ(core.AvailableCount(), 1u);
    EXPECT_EQ(core.MatchedFrameCount(), 1u);
}

// ---------------------------------------------------------------------------
// 合成视差场：整数视差复原
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, RecoversConstantDisparity) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    core.SetKeypointsOverride(GridKeypoints());
    const auto results =
        core.Process(ViewSynth(ref), ViewSynth(aux),
                     {MakeBox(20, 20, kSynthW - 15, kSynthH - 5)});
    ASSERT_TRUE(results[0].available);
    EXPECT_NEAR(results[0].disparity_px, 12.0, 0.3);
    const double fxb = IdentityMatrices().fxb_m_px;
    EXPECT_NEAR(results[0].z_m, fxb / 12.0, 0.02 * fxb / 12.0);
    EXPECT_LT(results[0].iqr_px, 1.0);
}

// ---------------------------------------------------------------------------
// 近端簇：bbox 内前/背景两个深度峰 → 取近端
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, NearClusterPicksForeground) {
    const auto ref = MakeRefImage();
    std::vector<int> disp_for_col(kSynthW, 8);  // 远：d=8
    for (int x = 0; x < 150; ++x) {
        disp_for_col[x] = 16;  // 近：d=16（左半）
    }
    const auto aux = MakeAuxImage(disp_for_col);
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    // 近端 32 点（x<150），远端 16 点（x≥185），避开视差场边界
    std::vector<std::pair<float, float>> keypoints;
    for (int gy = 0; gy < 4; ++gy) {
        for (int gx = 0; gx < 8; ++gx) {
            keypoints.emplace_back(24.0f + gx * 15.0f, 40.0f + gy * 40.0f);
        }
    }
    for (int gy = 0; gy < 4; ++gy) {
        for (int gx = 0; gx < 4; ++gx) {
            keypoints.emplace_back(185.0f + gx * 28.0f, 40.0f + gy * 40.0f);
        }
    }
    core.SetKeypointsOverride(keypoints);
    const auto results = core.Process(ViewSynth(ref), ViewSynth(aux),
                                      {MakeBox(20, 20, kSynthW - 10, 220)});
    ASSERT_TRUE(results[0].available);
    EXPECT_NEAR(results[0].disparity_px, 16.0, 0.5) << "近端簇应选前景 d=16";
    EXPECT_GE(results[0].cluster_points, 30);
}

// ---------------------------------------------------------------------------
// 整框回退边界（2026-12-29）：近端簇不足时，仅近距离大框允许退回 ROI 全点中位数；
// 中远距/中小框必须判点不足，防止前景簇与背景混合被当成有效测距。
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, WholeRoiClusterFallbackOnlyAllowedForLargeBox) {
    const auto ref = MakeRefImage();
    std::vector<int> disp_for_col(kSynthW, 8);
    for (int x = 0; x < 150; ++x) {
        disp_for_col[x] = 16;  // 近处前景仅占少量列
    }
    const auto aux = MakeAuxImage(disp_for_col);

    std::vector<std::pair<float, float>> keypoints;
    for (float x : {121.0f, 124.0f, 127.0f, 130.0f}) {
        for (float y : {112.0f, 124.0f, 136.0f}) {
            keypoints.emplace_back(x, y);
        }
    }
    for (int col = 0; col < 10; ++col) {
        const float x = 151.0f + static_cast<float>(col) * 3.0f;
        for (float y : {112.0f, 124.0f, 136.0f, 148.0f}) {
            keypoints.emplace_back(x, y);
        }
    }

    // min_points=50：大框有效点下限 50；中小框按面积缩放到约 37。
    // 52 个有效点中近端簇约 28 点 → 中小框必须拒绝整框回退。
    StereoRangerConfig cfg = TestConfig();
    cfg.min_points = 50;
    StereoRangerCore small_core(cfg, IdentityMatrices());
    small_core.SetKeypointsOverride(keypoints);
    const auto small = small_core.Process(
        ViewSynth(ref), ViewSynth(aux), {MakeBox(112, 102, 187, 177)});
    ASSERT_EQ(small.size(), 1u);
    EXPECT_FALSE(small[0].available)
        << "中小框近端簇不足时不得退回整框混合背景; roi="
        << small[0].roi_width_px << "x" << small[0].roi_height_px
        << " kp=" << small[0].keypoints_in_roi
        << " valid=" << small[0].valid_points_in_roi
        << " cluster=" << small[0].cluster_points
        << " disp=" << small[0].disparity_px
        << " iqr=" << small[0].iqr_px
        << " cluster_fb=" << small[0].used_cluster_fallback;
    EXPECT_EQ(small[0].reject_reason, StereoRejectReason::kInsufficientPoints);
    EXPECT_FALSE(small[0].used_cluster_fallback);

    // 大框（近距离目标充满 bbox）：允许显式整框回退并打标，不得伪装成紧致近端簇。
    StereoRangerCore large_core(cfg, IdentityMatrices());
    large_core.SetKeypointsOverride(keypoints);
    const auto large = large_core.Process(
        ViewSynth(ref), ViewSynth(aux),
        {MakeBox(20, 20, kSynthW - 15, 225)});
    ASSERT_EQ(large.size(), 1u);
    ASSERT_TRUE(large[0].available)
        << "reject=" << static_cast<int>(large[0].reject_reason)
        << " cluster=" << large[0].cluster_points;
    EXPECT_TRUE(large[0].used_cluster_fallback);
    EXPECT_FALSE(large[0].used_fallback);
    EXPECT_GT(large[0].iqr_px, 2.0);
}

// ---------------------------------------------------------------------------
// 大框整框回退的鲁棒聚合（2026-12-29）：中心主体点少、边缘背景点多时，
// 中心加权中位数应选中主体深度，而不是被多数边缘背景点拉到背景深度。
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, WholeRoiFallbackUsesCenterWeightedMedian) {
    const auto ref = MakeRefImage();
    std::vector<int> disp_for_col(kSynthW, 8);
    for (int x = 500; x < 750; ++x) {
        disp_for_col[x] = 16;  // 画面中心区域：目标主体（仅 20 个点）
    }
    const auto aux = MakeAuxImage(disp_for_col);

    std::vector<std::pair<float, float>> keypoints;
    for (float x : {600.0f, 620.0f, 640.0f, 660.0f}) {
        for (float y : {80.0f, 100.0f, 120.0f, 140.0f, 160.0f}) {
            keypoints.emplace_back(x, y);
        }
    }
    for (float x : {230.0f, 250.0f, 270.0f, 290.0f,
                    1010.0f, 1030.0f, 1050.0f, 1070.0f}) {
        for (float y : {40.0f, 60.0f, 180.0f, 200.0f}) {
            keypoints.emplace_back(x, y);
        }
    }
    ASSERT_EQ(keypoints.size(), 52u);

    StereoRangerCore core(TestConfig(), IdentityMatrices());
    core.SetKeypointsOverride(keypoints);
    const auto res = core.Process(
        ViewSynth(ref), ViewSynth(aux), {MakeBox(200, 20, 1100, 220)});
    ASSERT_EQ(res.size(), 1u);
    ASSERT_TRUE(res[0].available)
        << "reject=" << static_cast<int>(res[0].reject_reason)
        << " cluster=" << res[0].cluster_points;
    EXPECT_TRUE(res[0].used_cluster_fallback);
    EXPECT_FALSE(res[0].used_fallback);
    // 近端簇只有 20 个主体点 < 30，必须走整框回退；
    // 普通中位数会被 32 个远处边缘背景点拉到 d=8，中心加权后应回到 d=16。
    EXPECT_NEAR(res[0].disparity_px, 16.0, 0.5);
    EXPECT_NEAR(res[0].raw_z_m,
                IdentityMatrices().fxb_m_px / 16.0, 0.01);
    EXPECT_GE(res[0].cluster_points, 52);
}

// ---------------------------------------------------------------------------
// Census 编码规格：内部列（常量展开）与边界列（通用裁剪）两条路径逐像素对拍
// 规格实现——位序 win×win 行主序跳过中心、邻域 >= 中心、越界复制延拓
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, CensusEncodingMatchesSpecOnBothPaths) {
    const int w = 16;
    const int h = 12;
    std::vector<std::uint8_t> img(static_cast<std::size_t>(w) * h);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            img[static_cast<std::size_t>(y) * w + x] = TextureAt(x, y);
        }
    }
    const auto codes =
        StereoRangerCore::CensusEncodeForTest(img.data(), w, h, w, 7);
    ASSERT_EQ(codes.size(), static_cast<std::size_t>(w) * h);
    const int r = 3;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            // 独立的规格实现（不复用被测代码）
            const int center = img[static_cast<std::size_t>(y) * w + x];
            std::uint64_t expected = 0;
            int bit = 0;
            for (int dy = -r; dy <= r; ++dy) {
                const int ny = std::clamp(y + dy, 0, h - 1);
                for (int dx = -r; dx <= r; ++dx) {
                    if (dy == 0 && dx == 0) {
                        continue;
                    }
                    const int nx = std::clamp(x + dx, 0, w - 1);
                    if (img[static_cast<std::size_t>(ny) * w + nx] >= center) {
                        expected |= (std::uint64_t{1} << bit);
                    }
                    ++bit;
                }
            }
            EXPECT_EQ(codes[static_cast<std::size_t>(y) * w + x], expected)
                << "像素 (" << x << "," << y << ")";
        }
    }
}

// ---------------------------------------------------------------------------
// 边缘关键点匹配：参考窗口跨"内列/边界列"两条编码路径（列 ≥ w−3 走通用路径），
// 目标窗口落在内列——两条路径位序若不一致，这些点会匹配失败或视差错乱
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, MatchingWorksForKeypointsStraddlingEdgeEncoding) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerConfig cfg = TestConfig();
    cfg.collect_detailed_latency = true;  // 本用例要用逐点快照
    StereoRangerCore core(cfg, IdentityMatrices());
    // 参考窗口落在 [W-7, W-2]：跨列 W-3（= kSynthW-3）的内列/边界列编码分界；
    // 目标窗口（左移 12px）完全落在内列——两条路径位序不一致时这些点必然失配。
    std::vector<std::pair<float, float>> keypoints;
    for (int gy = 0; gy < 6; ++gy) {
        for (int gx = 0; gx < 6; ++gx) {
            keypoints.emplace_back(static_cast<float>(kSynthW - 21 + gx * 3),
                                   40.0f + gy * 30.0f);
        }
    }
    core.SetKeypointsOverride(keypoints);
    const auto results = core.Process(
        ViewSynth(ref), ViewSynth(aux),
        {MakeBox(kSynthW - 40, 25, kSynthW, 215)});
    // 逐点直查：跨越编码分界的关键点必须全部有效且视差正确
    const auto points = core.LastPointDebugForTest();
    ASSERT_EQ(points.size(), keypoints.size());
    int valid = 0;
    for (const auto& p : points) {
        if (p.valid) {
            ++valid;
            EXPECT_NEAR(p.disparity, 12.0, 0.3)
                << "边界编码关键点 @" << p.x << "," << p.y;
        }
    }
    EXPECT_EQ(valid, static_cast<int>(keypoints.size()))
        << "跨编码分界的关键点存在失配（两条编码路径位序可能不一致）";
    ASSERT_TRUE(results[0].available)
        << "cluster_points=" << results[0].cluster_points
        << " d=" << results[0].disparity_px << " iqr=" << results[0].iqr_px;
    EXPECT_NEAR(results[0].disparity_px, 12.0, 0.3);
    EXPECT_GE(results[0].cluster_points, 30);
    const double fxb = IdentityMatrices().fxb_m_px;
    EXPECT_NEAR(results[0].z_m, fxb / 12.0, 0.02 * fxb / 12.0);
}

// ---------------------------------------------------------------------------
// 诊断开关：默认关闭时不留逐点快照、阶段窗口为空（生产热路径零诊断），
// 但测距功能不受影响
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, DetailedLatencyDisabledLeavesNoDiagnostics) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerConfig cfg = TestConfig();
    cfg.collect_detailed_latency = false;  // 显式关闭，验证门控（不依赖默认值）
    StereoRangerCore core(cfg, IdentityMatrices());
    core.SetKeypointsOverride(GridKeypoints());
    const auto results =
        core.Process(ViewSynth(ref), ViewSynth(aux),
                     {MakeBox(20, 20, kSynthW - 15, kSynthH - 5)});
    EXPECT_TRUE(results[0].available) << "诊断关闭不应影响测距功能";
    EXPECT_TRUE(core.LastPointDebugForTest().empty());
    EXPECT_EQ(core.StageLatency().remap.window_count, 0u);
    EXPECT_EQ(core.StageLatency().match.window_count, 0u);
}

// ---------------------------------------------------------------------------
// 列裁剪等价：同一场景、同一批关键点，窄框（裁剪生效）与全宽框结果必须完全一致
// （裁剪只省算力，不改变任何被访问列与裁剪语义；用窄框直接压这条路径）
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, ColumnCropDoesNotChangeResults) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    // 关键点全部落在窄框腐蚀后的区域内，两次聚合计数同一批点
    std::vector<std::pair<float, float>> keypoints;
    for (int gy = 0; gy < 6; ++gy) {
        for (int gx = 0; gx < 8; ++gx) {
            keypoints.emplace_back(212.0f + gx * 11.0f, 36.0f + gy * 33.0f);
        }
    }
    const StereoRectifyMatrices matrices = IdentityMatrices();
    StereoRangerCore narrow(TestConfig(), matrices);
    StereoRangerCore wide(TestConfig(), matrices);
    narrow.SetKeypointsOverride(keypoints);
    wide.SetKeypointsOverride(keypoints);

    const auto small =
        narrow.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(200, 25, 300, 225)});
    const auto full = wide.Process(ViewSynth(ref), ViewSynth(aux),
                                   {MakeBox(0, 0, kSynthW, kSynthH)});
    ASSERT_TRUE(small[0].available);
    ASSERT_TRUE(full[0].available);
    EXPECT_DOUBLE_EQ(small[0].z_m, full[0].z_m);
    EXPECT_DOUBLE_EQ(small[0].disparity_px, full[0].disparity_px);
    EXPECT_DOUBLE_EQ(small[0].iqr_px, full[0].iqr_px);
    EXPECT_EQ(small[0].cluster_points, full[0].cluster_points);
}

// ---------------------------------------------------------------------------
// 截断告警：视差顶到搜索上限
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, ClippedFlagAtSearchLimit) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 40));  // = disp_max
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    core.SetKeypointsOverride(GridKeypoints());
    const auto results =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(20, 20, kSynthW - 15, 230)});
    ASSERT_TRUE(results[0].available);
    EXPECT_TRUE(results[0].clipped);
    EXPECT_EQ(core.ClippedCount(), 1u);
}

// ---------------------------------------------------------------------------
// 预热与黑帧：跳过匹配但仍返回等长结果（全部不可用）
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, WarmupAndBlackFrameSkipped) {
    StereoRangerConfig cfg = TestConfig();
    cfg.warmup_frames = 2;
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerCore core(cfg, IdentityMatrices());
    const auto box = MakeBox(20, 20, kSynthW - 15, 230);
    EXPECT_FALSE(core.Process(ViewSynth(ref), ViewSynth(aux), {box})[0].available);
    EXPECT_FALSE(core.Process(ViewSynth(ref), ViewSynth(aux), {box})[0].available);
    EXPECT_TRUE(core.Process(ViewSynth(ref), ViewSynth(aux), {box})[0].available);
    EXPECT_EQ(core.SkippedFrameCount(), 2u);

    // 黑帧（行带均值 < 阈值）跳过，不产生可用结果
    std::vector<std::uint8_t> black(
        static_cast<std::size_t>(kSynthW) * kSynthH, 0);
    EXPECT_FALSE(core.Process(ViewSynth(black), ViewSynth(black), {box})[0].available);
    EXPECT_EQ(core.SkippedFrameCount(), 3u);
}

// ---------------------------------------------------------------------------
// 输入尺寸非法：不崩溃、返回不可用
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, RejectsMismatchedInputSize) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    const GrayImageView bad{ref.data(), kSynthW - 2, kSynthH, kSynthW - 2};
    const auto results =
        core.Process(bad, ViewSynth(aux), {MakeBox(20, 20, kSynthW - 15, 230)});
    ASSERT_EQ(results.size(), 1u);
    EXPECT_FALSE(results[0].available);
    EXPECT_EQ(core.MatchedFrameCount(), 0u);
}

// ---------------------------------------------------------------------------
// 配置校验：非法取值拒绝
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, ConfigValidationRejectsInvalidValues) {
    auto expect_throw = [](StereoRangerConfig cfg) {
        EXPECT_THROW(cfg.Validate(), std::invalid_argument);
    };
    StereoRangerConfig cfg = TestConfig();
    cfg.disp_max_px = cfg.disp_min_px;  // 必须大于
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.census_win = 4;
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.near_pct = 0.0;
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.frame_buffer_depth = 1;
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.coarse_stride = 0;
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.max_roi_width = -1;
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.min_roi_size = -1;
    expect_throw(cfg);
    cfg = TestConfig();
    cfg.min_roi_size = 40;
    cfg.max_roi_width = 32;  // 小于 min_roi_size
    expect_throw(cfg);
    EXPECT_NO_THROW(TestConfig().Validate());
}

// ---------------------------------------------------------------------------
// 矩阵自洽：view 尺寸/焦距/基线非法时构造抛异常
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, RejectsInvalidMatrices) {
    StereoRectifyMatrices m = testdata::Matrices();
    m.baseline_m = 0.0;
    EXPECT_THROW(StereoRangerCore(TestConfig(), m), std::invalid_argument);
    m = testdata::Matrices();
    m.view_width = 0;
    EXPECT_THROW(StereoRangerCore(TestConfig(), m), std::invalid_argument);
    m = testdata::Matrices();
    m.fxb_m_px = m.fxb_m_px * 1.1;  // 与 P 不自洽
    EXPECT_THROW(StereoRangerCore(TestConfig(), m), std::invalid_argument);
    EXPECT_NO_THROW(StereoRangerCore(TestConfig(), testdata::Matrices()));
}

// ---------------------------------------------------------------------------
// 拒绝原因分类：框过小 / 有效点数不足 / 正常可用
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, RejectReasonCoversTooSmallAndInsufficientPoints) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerCore core(TestConfig(), IdentityMatrices());

    // 1. 8x8 极小框（实飞背景误检常见尺寸）→ 归类为 kBoxTooSmall
    const auto too_small =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(100, 100, 108, 108)});
    ASSERT_EQ(too_small.size(), 1u);
    EXPECT_FALSE(too_small[0].available);
    EXPECT_EQ(too_small[0].reject_reason, StereoRejectReason::kBoxTooSmall);

    // 2. 正常尺寸框但关键点不足（< min_points）→ 归类为 kInsufficientPoints
    core.SetKeypointsOverride({{60.0f, 60.0f}, {80.0f, 80.0f}});
    const auto few_points =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(20, 20, 300, 220)});
    ASSERT_EQ(few_points.size(), 1u);
    EXPECT_FALSE(few_points[0].available);
    EXPECT_EQ(few_points[0].reject_reason, StereoRejectReason::kInsufficientPoints);

    // 3. 足够关键点 → 可用且 reject_reason 为 kNone
    core.SetKeypointsOverride(GridKeypoints());
    const auto ok =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(20, 20, kSynthW - 15, 230)});
    ASSERT_EQ(ok.size(), 1u);
    EXPECT_TRUE(ok[0].available);
    EXPECT_EQ(ok[0].reject_reason, StereoRejectReason::kNone);
}

// ---------------------------------------------------------------------------
// 三段式测距 ROI：大框居中封顶 / 中框原尺寸测距 / 极小框直接跳过（不进入匹配）
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, RoiClampCropsLargeBoxToCenterAndSkipsSmallBox) {
    const auto ref = MakeRefImage();
    // 构造中心 [420, 580) 视差 d=12，两侧外部视差 d=24（更近干扰）；
    // 大框 [100, 900) 若不居中裁剪，近端簇会被外部 d=24 拉偏；居中封顶 160x120 后只剩 d=12。
    std::vector<int> disp_for_col(kSynthW, 24);
    for (int x = 420; x < 580; ++x) {
        disp_for_col[x] = 12;
    }
    const auto aux = MakeAuxImage(disp_for_col);

    StereoRangerConfig cfg = TestConfig();
    cfg.max_roi_width = 160;
    cfg.max_roi_height = 120;
    cfg.min_roi_size = 28;
    StereoRangerCore core(cfg, IdentityMatrices());

    // 1. 极小框（24×40 < min_roi_size=28）→ 直接跳过，不触发匹配计数
    const auto small_res =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(480, 100, 504, 140)});
    ASSERT_EQ(small_res.size(), 1u);
    EXPECT_FALSE(small_res[0].available);
    EXPECT_EQ(small_res[0].reject_reason, StereoRejectReason::kBoxTooSmall);
    EXPECT_EQ(core.MatchedFrameCount(), 0u);

    // 2. 大框（800×220，中心 (500, 120)）→ 居中封顶为 160×120，仅采样中心 d=12 区域
    const auto large_res =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(100, 10, 900, 230)});
    ASSERT_EQ(large_res.size(), 1u);
    ASSERT_TRUE(large_res[0].available);
    EXPECT_NEAR(large_res[0].disparity_px, 12.0, 0.35);
    EXPECT_NEAR(large_res[0].center_x_rect, 500.0, 2.0);
    EXPECT_NEAR(large_res[0].center_y_rect, 120.0, 2.0);
    EXPECT_EQ(core.MatchedFrameCount(), 1u);

    // 3. 中框（120×100，介于 min/max 之间）→ 保持原框正常测距
    const auto mid_res =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(440, 70, 560, 170)});
    ASSERT_EQ(mid_res.size(), 1u);
    ASSERT_TRUE(mid_res[0].available);
    EXPECT_NEAR(mid_res[0].disparity_px, 12.0, 0.35);
}

// ---------------------------------------------------------------------------
// 中远距小目标框适配（2026-12-02 实飞日志 0006）：
// 52×30px 框走真实 Shi-Tomasi 提点与自适应腐蚀/最少点数后应稳定出距，
// 同时有效点低于下限（< 8 点）的纯低纹理框仍拒绝为 kInsufficientPoints。
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, SmallBoxAdaptsCornerDensityAndMinPoints) {
    StereoRangerConfig cfg = TestConfig();
    cfg.bbox_erode_px = 5;
    cfg.min_points = 30;
    cfg.min_roi_size = 28;
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerCore core(cfg, IdentityMatrices());

    // 1. 52×30px 实飞典型小框（不注入关键点，走真实 Shi-Tomasi）：应正常出距
    const auto small_res =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(474, 105, 526, 135)});
    ASSERT_EQ(small_res.size(), 1u);
    ASSERT_TRUE(small_res[0].available)
        << "52×30px 小框适配后应正常出距，reject="
        << static_cast<int>(small_res[0].reject_reason)
        << " cluster=" << small_res[0].cluster_points;
    EXPECT_EQ(small_res[0].reject_reason, StereoRejectReason::kNone);
    EXPECT_GE(small_res[0].cluster_points, 8);
    EXPECT_NEAR(small_res[0].disparity_px, 12.0, 0.35);

    // 2. 同尺寸小框但仅给 4 个关键点（低于下限 8 点）→ 仍归类为 kInsufficientPoints
    core.SetKeypointsOverride(
        {{485.0f, 115.0f}, {495.0f, 115.0f}, {505.0f, 125.0f}, {515.0f, 125.0f}});
    const auto too_few =
        core.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(474, 105, 526, 135)});
    ASSERT_EQ(too_few.size(), 1u);
    EXPECT_FALSE(too_few[0].available);
    EXPECT_EQ(too_few[0].reject_reason, StereoRejectReason::kInsufficientPoints);

    // 3. 30×18px 扁平小目标框（实飞日志 0010 中远距多旋翼典型尺寸，min_roi_size=16）：
    //    短边 < 32px 切 2px 角点间距后应正常出距，同时 14×12px 极小误检仍判 kBoxTooSmall。
    cfg.min_roi_size = 16;
    StereoRangerCore core_flat(cfg, IdentityMatrices());
    const auto flat_res =
        core_flat.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(485, 111, 515, 129)});
    ASSERT_EQ(flat_res.size(), 1u);
    ASSERT_TRUE(flat_res[0].available)
        << "30×18px 扁平小框应正常出距，reject="
        << static_cast<int>(flat_res[0].reject_reason)
        << " cluster=" << flat_res[0].cluster_points;
    EXPECT_NEAR(flat_res[0].disparity_px, 12.0, 0.4);
    const auto tiny_res =
        core_flat.Process(ViewSynth(ref), ViewSynth(aux), {MakeBox(490, 114, 504, 126)});
    ASSERT_EQ(tiny_res.size(), 1u);
    EXPECT_FALSE(tiny_res[0].available);
    EXPECT_EQ(tiny_res[0].reject_reason, StereoRejectReason::kBoxTooSmall);
}

// ---------------------------------------------------------------------------
// 单帧原始测量（2026-12-30 重构）：首帧（含带 track_id 的新轨/换轨）即输出本次
// 原始测量；无 3 帧确认、无中值/EMA。单帧或连续帧野值原样作为有效原始测量
// （valid=true）输出，时序野值门控与平滑统一由下游 RelativeTargetEstimator 负责。
// ---------------------------------------------------------------------------
TEST(StereoRangerCoreTest, SingleFrameMeasurementIsImmediateRawOutput) {
    const auto ref = MakeRefImage();
    const auto aux_far = MakeAuxImage(std::vector<int>(kSynthW, 12));
    const auto aux_spike = MakeAuxImage(std::vector<int>(kSynthW, 30));
    const StereoRectifyMatrices matrices = IdentityMatrices();
    const double fxb = matrices.fxb_m_px;
    StereoRangerCore core(TestConfig(), matrices);
    core.SetKeypointsOverride(GridKeypoints());
    const auto box = MakeTrackedBox(20, 20, kSynthW - 15, 230, 7);

    // 首帧：无确认期，立即输出 fxb/12 的原始测量。
    const auto first = core.Process(ViewSynth(ref), ViewSynth(aux_far), {box});
    ASSERT_EQ(first.size(), 1u);
    ASSERT_TRUE(first[0].available);
    EXPECT_EQ(first[0].reject_reason, StereoRejectReason::kNone);
    EXPECT_DOUBLE_EQ(first[0].z_m, first[0].raw_z_m);
    const double z_first = fxb / 12.0;
    EXPECT_NEAR(first[0].raw_z_m, z_first, 0.05);
    EXPECT_NEAR(first[0].z_m, z_first, 0.05);
    EXPECT_NEAR(first[0].disparity_px, 12.0, 0.3);
    EXPECT_GE(first[0].cluster_points, 30);
    EXPECT_TRUE(std::isfinite(first[0].iqr_px));
    EXPECT_LT(first[0].iqr_px, 1.0);
    // x_m/y_m 按本次原始 Z 重算（腐蚀 5px 后框中心 642.5,125；主点 639.5,119.5）。
    const double x_first = (642.5 - 639.5) * z_first / 200.0;
    const double y_first = (125.0 - 119.5) * z_first / 200.0;
    EXPECT_NEAR(first[0].x_m, x_first, 0.002);
    EXPECT_NEAR(first[0].y_m, y_first, 0.002);
    EXPECT_NEAR(first[0].euclid_m,
                std::sqrt(x_first * x_first + y_first * y_first +
                          z_first * z_first),
                0.002);
    EXPECT_EQ(core.AvailableCount(), 1u);

    // 第二帧骤变：原样输出本次原始测量，不被历史帧拉偏或挂起。
    const auto second = core.Process(ViewSynth(ref), ViewSynth(aux_spike), {box});
    ASSERT_TRUE(second[0].available);
    EXPECT_EQ(second[0].reject_reason, StereoRejectReason::kNone);
    EXPECT_DOUBLE_EQ(second[0].z_m, second[0].raw_z_m);
    const double z_second = fxb / 30.0;
    EXPECT_NEAR(second[0].raw_z_m, z_second, 0.03);
    EXPECT_NEAR(second[0].z_m, z_second, 0.03);
    const double x_second = (642.5 - 639.5) * z_second / 200.0;
    const double y_second = (125.0 - 119.5) * z_second / 200.0;
    EXPECT_NEAR(second[0].x_m, x_second, 0.002);
    EXPECT_NEAR(second[0].y_m, y_second, 0.002);
    EXPECT_EQ(core.AvailableCount(), 2u);
}

// 单帧/连续双帧尖峰与真实跳变均原样以有效原始测量输出（valid=true），
// 不做挂起/中值/EMA；何时接受/平滑由下游 KF 决定。
TEST(StereoRangerCoreTest, SingleFrameOutliersPassThroughAsRawMeasurements) {
    const auto ref = MakeRefImage();
    const auto aux_normal = MakeAuxImage(std::vector<int>(kSynthW, 12));
    const auto aux_far = MakeAuxImage(std::vector<int>(kSynthW, 30));
    const auto aux_near = MakeAuxImage(std::vector<int>(kSynthW, 120));
    StereoRangerConfig cfg = TestConfig();
    cfg.disp_max_px = 160.0;
    const auto matrices = IdentityMatrices(1200.0, 0.05);
    const double z_normal = matrices.fxb_m_px / 12.0;
    const double z_far = matrices.fxb_m_px / 30.0;
    const double z_near = matrices.fxb_m_px / 120.0;
    StereoRangerCore core(cfg, matrices);
    core.SetKeypointsOverride(GridKeypoints());
    const auto box = MakeTrackedBox(20, 20, 340, 230, 1);

    auto expect_raw = [&](const std::vector<StereoRangeResult>& res,
                          double expected_z, double tol) {
        ASSERT_EQ(res.size(), 1u);
        ASSERT_TRUE(res[0].available);
        EXPECT_EQ(res[0].reject_reason, StereoRejectReason::kNone);
        EXPECT_DOUBLE_EQ(res[0].z_m, res[0].raw_z_m);
        EXPECT_NEAR(res[0].raw_z_m, expected_z, tol);
        EXPECT_NEAR(res[0].z_m, expected_z, tol);
    };

    // 稳定 3 帧 2m。
    for (int i = 0; i < 3; ++i) {
        expect_raw(core.Process(ViewSynth(ref), ViewSynth(aux_normal), {box}),
                   z_normal, 0.05);
    }
    // 单帧 6m 尖峰：有效原始测量直接输出（下游 KF 负责野值门控）。
    expect_raw(core.Process(ViewSynth(ref), ViewSynth(aux_far), {box}),
               z_far, 0.15);
    // 连续两帧 0.5m 尖峰：同样逐帧原样输出，不做连续帧确认/挂起。
    for (int i = 0; i < 2; ++i) {
        expect_raw(core.Process(ViewSynth(ref), ViewSynth(aux_near), {box}),
                   z_near, 0.03);
    }
    // 回到 2m：立即输出 2m，无陈旧滤波状态。
    expect_raw(core.Process(ViewSynth(ref), ViewSynth(aux_normal), {box}),
               z_normal, 0.05);
}

// 连续帧原始输出：每帧 z_m == raw_z_m == fxb/d_this_frame，无跨帧平滑/确认。
TEST(StereoRangerCoreTest, ConsecutiveFramesOutputRawDepthEachFrame) {
    const auto ref = MakeRefImage();
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    core.SetKeypointsOverride(GridKeypoints());
    const auto box = MakeTrackedBox(20, 20, kSynthW - 15, 230, 1);
    const double fxb = IdentityMatrices().fxb_m_px;
    const std::vector<int> disparities = {20, 22, 24, 26, 28, 30, 32, 34};
    double last_z = std::numeric_limits<double>::infinity();
    for (int d : disparities) {
        const auto aux = MakeAuxImage(std::vector<int>(kSynthW, d));
        const auto res = core.Process(ViewSynth(ref), ViewSynth(aux), {box});
        ASSERT_EQ(res.size(), 1u);
        ASSERT_TRUE(res[0].available) << "d=" << d;
        EXPECT_EQ(res[0].reject_reason, StereoRejectReason::kNone);
        EXPECT_DOUBLE_EQ(res[0].z_m, res[0].raw_z_m);
        EXPECT_NEAR(res[0].raw_z_m, fxb / d, 0.03);
        EXPECT_LE(res[0].z_m, last_z + 1e-9);
        last_z = res[0].z_m;
    }
    // Reset 只清耗时统计，不改变单帧无状态语义：首帧依旧直接输出原始测量。
    core.Reset();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    const auto res = core.Process(ViewSynth(ref), ViewSynth(aux), {box});
    ASSERT_TRUE(res[0].available);
    EXPECT_DOUBLE_EQ(res[0].z_m, res[0].raw_z_m);
    EXPECT_NEAR(res[0].z_m, fxb / 12.0, 0.05);
}

// track_id 透传与换轨无旧状态：核心不保存任何跨帧轨道状态，换 track_id 后
// 首帧立即输出本次测量；同 track_id 的大位移/新测量也不借用旧深度。
TEST(StereoRangerCoreTest, TrackIdSwitchIsStatelessAndNeverBorrowsOldState) {
    const auto ref = MakeRefImage();
    const auto aux_a = MakeAuxImage(std::vector<int>(kSynthW, 12));
    const auto aux_b = MakeAuxImage(std::vector<int>(kSynthW, 8));
    const auto aux_spike = MakeAuxImage(std::vector<int>(kSynthW, 20));
    const double fxb = IdentityMatrices().fxb_m_px;
    const double z_a = fxb / 12.0;
    const double z_b = fxb / 8.0;
    const double z_spike = fxb / 20.0;
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    core.SetKeypointsOverride(GridKeypoints());
    const auto box_a = MakeTrackedBox(20, 20, kSynthW - 15, 230, 1);
    const auto box_b = MakeTrackedBox(20, 20, kSynthW - 15, 230, 2);
    const auto box_zero = MakeTrackedBox(20, 20, kSynthW - 15, 230, 0);

    auto expect_track = [&](const std::vector<StereoRangeResult>& res,
                            double expected_z) {
        ASSERT_EQ(res.size(), 1u);
        ASSERT_TRUE(res[0].available);
        EXPECT_EQ(res[0].reject_reason, StereoRejectReason::kNone);
        EXPECT_DOUBLE_EQ(res[0].z_m, res[0].raw_z_m);
        EXPECT_NEAR(res[0].z_m, expected_z, 0.05);
    };

    // 轨道 1 首帧即有效原始测量。
    expect_track(core.Process(ViewSynth(ref), ViewSynth(aux_a), {box_a}), z_a);
    // 立即换到轨道 2 → 首帧直接输出轨道 2 本次原始测量，不借用旧轨 1 深度。
    expect_track(core.Process(ViewSynth(ref), ViewSynth(aux_b), {box_b}), z_b);
    // 切回轨道 1 且本次是野值帧 → 仍直接输出本次原始测量，不沿用切换前 1.25m。
    expect_track(core.Process(ViewSynth(ref), ViewSynth(aux_spike), {box_a}),
                 z_spike);
    // track_id==0 兼容路径与带 track_id 路径完全一致（无状态、无门控差异）。
    expect_track(core.Process(ViewSynth(ref), ViewSynth(aux_b), {box_zero}), z_b);
    // 同 track_id 大位移（框中心从 642.5 移到 410，>80px）后换视差：
    // 仍输出本次原始测量（GridKeypoints 全部落在新框 ROI 内）。
    const auto box_moved = MakeTrackedBox(20, 20, 800, 230, 2);
    expect_track(core.Process(ViewSynth(ref), ViewSynth(aux_spike), {box_moved}),
                 z_spike);
}

// Top-K 兼容：同帧多框（含 track_id==0 与带编号检测框）各自独立返回本次原始测距，
// 互不串扰；空间近端簇/IQR 行为保持原样。
TEST(StereoRangerCoreTest, TopKMultiBoxFrameReturnsIndependentRawMeasurements) {
    const auto ref = MakeRefImage();
    std::vector<int> disp_for_col(kSynthW, 8);
    for (int x = 0; x < 140; ++x) {
        disp_for_col[x] = 16;  // 左半前景 d=16，右侧背景 d=8
    }
    const auto aux = MakeAuxImage(disp_for_col);
    std::vector<std::pair<float, float>> keypoints;
    for (int gy = 0; gy < 8; ++gy) {
        for (int gx = 0; gx < 40; ++gx) {
            keypoints.emplace_back(35.0f + gx * 30.0f, 36.0f + gy * 24.0f);
        }
    }
    StereoRangerCore core(TestConfig(), IdentityMatrices());
    core.SetKeypointsOverride(keypoints);
    const double fxb = IdentityMatrices().fxb_m_px;

    const auto box_left_zero = MakeTrackedBox(20, 20, 150, 225, 0);
    const auto box_right_tracked = MakeTrackedBox(160, 20, kSynthW - 15, 230, 5);
    const auto box_left_tracked = MakeTrackedBox(20, 20, 150, 225, 9);
    const auto res = core.Process(ViewSynth(ref), ViewSynth(aux),
                                  {box_left_zero, box_right_tracked,
                                   box_left_tracked});
    ASSERT_EQ(res.size(), 3u);
    for (const auto& r : res) {
        ASSERT_TRUE(r.available);
        EXPECT_EQ(r.reject_reason, StereoRejectReason::kNone);
        EXPECT_DOUBLE_EQ(r.z_m, r.raw_z_m);
        EXPECT_GE(r.cluster_points, 30);
        EXPECT_TRUE(std::isfinite(r.iqr_px));
        EXPECT_GE(r.iqr_px, 0.0);
    }
    // 左框取近端簇 d=16，右框取背景 d=8；两个左框（不同 track_id）结果一致。
    EXPECT_NEAR(res[0].disparity_px, 16.0, 0.4);
    EXPECT_NEAR(res[0].z_m, fxb / 16.0, 0.03);
    EXPECT_NEAR(res[1].disparity_px, 8.0, 0.4);
    EXPECT_NEAR(res[1].z_m, fxb / 8.0, 0.08);
    EXPECT_NEAR(res[2].z_m, res[0].z_m, 1e-9);
}

// 整框回退（IQR>2px）的首帧同样直接作为有效原始测量输出，不再要求 3 帧确认。
TEST(StereoRangerCoreTest, WeakFirstMeasurementIsImmediateRawOutput) {
    const auto ref = MakeRefImage();
    std::vector<int> disp_for_col(kSynthW, 8);
    for (int x = 0; x < 150; ++x) {
        disp_for_col[x] = 16;
    }
    const auto aux = MakeAuxImage(disp_for_col);
    std::vector<std::pair<float, float>> keypoints;
    for (float x : {121.0f, 124.0f, 127.0f, 130.0f}) {
        for (float y : {112.0f, 124.0f, 136.0f}) {
            keypoints.emplace_back(x, y);
        }
    }
    for (int col = 0; col < 10; ++col) {
        const float x = 151.0f + static_cast<float>(col) * 3.0f;
        for (float y : {112.0f, 124.0f, 136.0f, 148.0f}) {
            keypoints.emplace_back(x, y);
        }
    }
    StereoRangerConfig cfg = TestConfig();
    cfg.min_points = 50;
    StereoRangerCore core(cfg, IdentityMatrices());
    core.SetKeypointsOverride(keypoints);
    const auto box = MakeTrackedBox(20, 20, kSynthW - 15, 225, 9);

    const auto first = core.Process(ViewSynth(ref), ViewSynth(aux), {box});
    ASSERT_EQ(first.size(), 1u);
    ASSERT_TRUE(first[0].available)
        << "空间/质量门控通过的首帧应立即输出原始测量";
    EXPECT_EQ(first[0].reject_reason, StereoRejectReason::kNone);
    EXPECT_DOUBLE_EQ(first[0].z_m, first[0].raw_z_m);
    EXPECT_GT(first[0].iqr_px, 2.0);
    EXPECT_TRUE(first[0].used_cluster_fallback);
    EXPECT_NEAR(first[0].raw_z_m, IdentityMatrices().fxb_m_px / 16.0, 0.02);
    EXPECT_EQ(core.AvailableCount(), 1u);
}

TEST(StereoRangerCoreTest, SuccessfulRangeFillsPerFrameDiagnostics) {
    const auto ref = MakeRefImage();
    const auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    StereoRangerConfig cfg = TestConfig();
    StereoRangerCore core(cfg, IdentityMatrices());
    const auto box = MakeBox(20, 20, 300, 220);
    const auto res = core.Process(ViewSynth(ref), ViewSynth(aux), {box});
    ASSERT_TRUE(res[0].available);
    EXPECT_FALSE(res[0].used_fallback);
    EXPECT_GT(res[0].roi_width_px, 0);
    EXPECT_GT(res[0].roi_height_px, 0);
    EXPECT_GT(res[0].keypoints_in_roi, 0);
    EXPECT_GT(res[0].valid_points_in_roi, 0);
    EXPECT_GE(res[0].keypoints_in_roi, res[0].valid_points_in_roi);
    EXPECT_TRUE(std::isfinite(res[0].raw_z_m));
    EXPECT_DOUBLE_EQ(res[0].raw_z_m, res[0].z_m);
    EXPECT_EQ(res[0].reject_reason, StereoRejectReason::kNone);
}

TEST(StereoRangerCoreTest, LowTextureFallbackRecoversOnlyTightCluster) {
    const auto ref = MakeRefImage();
    auto aux = MakeAuxImage(std::vector<int>(kSynthW, 12));
    // 注入轻微确定性噪声，模拟真实低纹理/运动模糊下的非零匹配代价。
    for (std::size_t i = 0; i < aux.size(); ++i) {
        const int v = static_cast<int>(aux[i]) +
                      static_cast<int>((i * 37) % 5) - 2;
        aux[i] = static_cast<std::uint8_t>(std::max(0, std::min(255, v)));
    }
    const auto box = MakeBox(20, 20, 300, 220);
    // 先探测该场景下各关键点的唯一性比值，构造“严格门限全拒、宽松门限可恢复”的配置。
    StereoRangerConfig probe = TestConfig();
    probe.low_texture_fallback_enabled = false;
    StereoRangerCore probe_core(probe, IdentityMatrices());
    (void)probe_core.Process(ViewSynth(ref), ViewSynth(aux), {box});
    const auto points = probe_core.LastPointDebugForTest();
    ASSERT_FALSE(points.empty());
    double max_ratio = 1.0;
    for (const auto& p : points) {
        EXPECT_TRUE(std::isfinite(p.uniqueness_ratio));
        max_ratio = std::max(max_ratio,
                             static_cast<double>(p.uniqueness_ratio));
    }
    StereoRangerConfig strict_only = probe;
    strict_only.uniqueness_ratio = max_ratio * 1.05 + 0.5;
    StereoRangerCore strict_core(strict_only, IdentityMatrices());
    const auto strict_res =
        strict_core.Process(ViewSynth(ref), ViewSynth(aux), {box});
    ASSERT_FALSE(strict_res[0].available);
    EXPECT_EQ(strict_res[0].reject_reason,
              StereoRejectReason::kInsufficientPoints);
    EXPECT_GT(strict_res[0].keypoints_in_roi, 0);
    EXPECT_EQ(strict_res[0].valid_points_in_roi, 0);
    EXPECT_TRUE(std::isnan(strict_res[0].disparity_px));
    EXPECT_TRUE(std::isnan(strict_res[0].iqr_px));
    EXPECT_TRUE(std::isnan(strict_res[0].raw_z_m));

    StereoRangerConfig cfg = TestConfig();
    cfg.uniqueness_ratio = max_ratio * 1.05 + 0.5;
    cfg.fallback_uniqueness_ratio = 1.0;
    cfg.fallback_lr_tol_px = 2.0;
    cfg.fallback_max_iqr_px = 2.0;
    StereoRangerCore core(cfg, IdentityMatrices());
    const auto res = core.Process(ViewSynth(ref), ViewSynth(aux), {box});
    ASSERT_TRUE(res[0].available);
    EXPECT_TRUE(res[0].used_fallback);
    EXPECT_GE(res[0].cluster_points, 30);
    EXPECT_LE(res[0].iqr_px, cfg.fallback_max_iqr_px);
    EXPECT_NEAR(res[0].raw_z_m, res[0].z_m, 1e-9);
    EXPECT_GE(res[0].valid_points_in_roi, 30);
    EXPECT_GE(res[0].keypoints_in_roi, res[0].valid_points_in_roi);
    EXPECT_GT(res[0].roi_width_px, 0);
    EXPECT_GT(res[0].roi_height_px, 0);

    // 回退结果若视差离散度超紧致度门限，必须仍判点不足，不能放行野值。
    std::vector<int> mixed(kSynthW, 12);
    for (int x = 150; x < kSynthW; ++x) {
        mixed[static_cast<std::size_t>(x)] = 13;
    }
    auto aux_mixed = MakeAuxImage(mixed);
    for (std::size_t i = 0; i < aux_mixed.size(); ++i) {
        const int v = static_cast<int>(aux_mixed[i]) +
                      static_cast<int>((i * 37) % 5) - 2;
        aux_mixed[i] =
            static_cast<std::uint8_t>(std::max(0, std::min(255, v)));
    }
    StereoRangerConfig loose_cfg = cfg;
    loose_cfg.fallback_max_iqr_px = 0.5;  // 混合 12/13px 两簇 IQR≈1px > 0.5px
    StereoRangerCore loose_core(loose_cfg, IdentityMatrices());
    const auto loose_res =
        loose_core.Process(ViewSynth(ref), ViewSynth(aux_mixed), {box});
    EXPECT_FALSE(loose_res[0].available);
    EXPECT_EQ(loose_res[0].reject_reason,
              StereoRejectReason::kInsufficientPoints);
    EXPECT_FALSE(loose_res[0].used_fallback);
    EXPECT_GE(loose_res[0].valid_points_in_roi, 30);
}

TEST(StereoRangerCoreTest, RejectsInvalidFallbackConfig) {
    StereoRangerConfig bad_uniqueness = TestConfig();
    bad_uniqueness.fallback_uniqueness_ratio = 2.0;  // > uniqueness_ratio=1.05
    EXPECT_THROW(bad_uniqueness.Validate(), std::invalid_argument);
    StereoRangerConfig bad_iqr = TestConfig();
    bad_iqr.fallback_max_iqr_px = 0.0;
    EXPECT_THROW(bad_iqr.Validate(), std::invalid_argument);
    StereoRangerConfig bad_tol = TestConfig();
    bad_tol.fallback_lr_tol_px = -1.0;
    EXPECT_THROW(bad_tol.Validate(), std::invalid_argument);
}

}  // namespace
}  // namespace drone::perception
