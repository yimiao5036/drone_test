// =============================================================================
// stereo_ranger_test —— 双目测距 v2 组件壳单测
//
// 覆盖：三路输入接线校验、帧/检测批次配对（settle 闭合与新序号闭合）、
//   每框一条发布、右帧缺失降级（valid=false）、字段映射（帧序号/框/置信度）、
//   Stop 幂等与可重启、摘要静默抑制（静默窗口不打印，活动恢复照常打印）。
//
// 帧源用真实内存池（video::VideoFramePool）；输入图用黄金场景渲染图
// （tests/perception/data/stereo_*.bin），端到端期望值与参考实现一致。
// =============================================================================

#include "perception/stereo_ranger.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "../common/log_capture.h"
#include "common/topic.h"
#include "data/stereo_golden.h"
#include "perception/primary_target_range_binder.h"
#include "video/video_frame_pool.h"

namespace drone::perception {
namespace {

using namespace std::chrono_literals;
using testdata::kViewHeight;
using testdata::kViewWidth;

constexpr double kExpectedZ = 0.988;  // 黄金场景（参考实现聚合值）

/// 轮询等待条件成立（最长 timeout_ms）。
template <typename F>
bool WaitFor(F&& pred, int timeout_ms = 2000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
}

StereoRangerConfig TestConfig() {
    StereoRangerConfig cfg;
    cfg.disp_min_px = 4.0;
    cfg.disp_max_px = 40.0;
    cfg.warmup_frames = 0;            // 单帧用例不做预热丢弃
    cfg.pair_window = 50ms;
    cfg.settle = 30ms;                // 缩短批次闭合等待
    cfg.summary_log_interval = 24h;   // 测试不打摘要
    return cfg;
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
    return data;
}

video::VideoFrameInfo FrameTemplate() {
    video::VideoFrameInfo info;
    info.width = kViewWidth;
    info.height = kViewHeight;
    info.hor_stride = kViewWidth;
    info.ver_stride = kViewHeight;
    info.format = video::PixelFormat::kYuv420SpNv12;
    return info;
}

common::DetectionResult MakeBox(double x0, double y0, double x1, double y1,
                                std::uint32_t class_id = 0) {
    common::DetectionResult box;
    box.class_id = class_id;
    box.confidence = 0.85f;
    box.bbox_x = static_cast<float>(x0);
    box.bbox_y = static_cast<float>(y0);
    box.bbox_w = static_cast<float>(x1 - x0);
    box.bbox_h = static_cast<float>(y1 - y0);
    return box;
}

common::VisualTargetStatus MakePrimaryStatus(
    const common::DetectionResult& box, std::uint64_t frame_sequence,
    common::VisualTargetState state = common::VisualTargetState::kLocked,
    bool predicted = false, std::int32_t track_id = 1) {
    common::VisualTargetStatus status;
    status.state = state;
    status.frame_sequence = frame_sequence;
    status.observation_frame_sequence = frame_sequence;
    status.is_predicted = predicted;
    status.valid = state == common::VisualTargetState::kLocked;
    status.track_id = track_id;
    status.class_id = box.class_id;
    status.raw_match_valid = true;
    status.raw_bbox_x = box.bbox_x;
    status.raw_bbox_y = box.bbox_y;
    status.raw_bbox_w = box.bbox_w;
    status.raw_bbox_h = box.bbox_h;
    status.frame_width = kViewWidth;
    status.frame_height = kViewHeight;
    return status;
}

struct Fixture {
    StereoRangerConfig cfg = TestConfig();
    common::Topic<common::DetectionResult> detection_topic;
    common::Topic<video::FrameHandle> left_topic;
    common::Topic<video::FrameHandle> right_topic;
    std::shared_ptr<video::VideoFramePool> left_pool;
    std::shared_ptr<video::VideoFramePool> right_pool;
    StereoRanger ranger;

    explicit Fixture(StereoRangerConfig config = TestConfig())
        : cfg(std::move(config)),
          left_pool(std::make_shared<video::VideoFramePool>(6, FrameTemplate())),
          right_pool(std::make_shared<video::VideoFramePool>(6, FrameTemplate())),
          ranger(cfg, testdata::Matrices()) {
        ranger.SetDetectionInput(detection_topic);
        ranger.SetLeftFrameInput(left_topic);
        ranger.SetRightFrameInput(right_topic);
    }

    /// 发布一帧（Y 平面填充给定灰度；其余平面留 0）。
    std::uint64_t PublishFrame(const std::shared_ptr<video::VideoFramePool>& pool,
                               common::Topic<video::FrameHandle>& topic,
                               const std::vector<std::uint8_t>& gray,
                               std::int64_t timestamp_ms) {
        auto handle = pool->Acquire(0);
        if (!handle.Valid()) {
            throw std::runtime_error("测试内存池耗尽");
        }
        std::uint8_t* data = reinterpret_cast<std::uint8_t*>(handle.Data());
        if (gray.size() != static_cast<std::size_t>(kViewWidth) * kViewHeight) {
            throw std::runtime_error("测试灰度图尺寸不符");
        }
        std::copy(gray.begin(), gray.end(), data);
        handle.SetTiming(timestamp_ms, 0);
        const std::uint64_t sequence = handle.Info().sequence;
        (void)topic.Emplace(std::move(handle));
        return sequence;
    }
};

// ---------------------------------------------------------------------------
// 启动接线校验
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, StartRequiresAllThreeInputs) {
    StereoRangerConfig cfg = TestConfig();
    common::Topic<common::DetectionResult> detection_topic;
    common::Topic<video::FrameHandle> left_topic;
    StereoRanger ranger(cfg, testdata::Matrices());
    ranger.SetDetectionInput(detection_topic);
    ranger.SetLeftFrameInput(left_topic);  // 右目未接线
    EXPECT_FALSE(ranger.Start());
    EXPECT_FALSE(ranger.IsRunning());
    EXPECT_GE(ranger.ErrorCount(), 1u);
}

// ---------------------------------------------------------------------------
// 端到端：帧 + 检测 → 每框一条有效测距（settle 超时闭合批次）
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, PublishesValidDistancePerBoxAfterSettle) {
    Fixture f;
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 1000;
    const std::uint64_t left_seq = f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts + 1);

    common::DetectionResult box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box.frame_sequence = left_seq;  // 检测的帧序号 = 左目帧序号
    (void)f.detection_topic.Emplace(box);

    const auto msg = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(msg.has_value());
    EXPECT_TRUE((*msg)->valid);
    EXPECT_NEAR((*msg)->forward_distance_m, kExpectedZ, 0.08);
    EXPECT_GT((*msg)->disparity_px, 10.0f);
    EXPECT_LT((*msg)->disparity_px, 16.0f);
    // 相机系三维位置：z=forward_distance_m，x/y 有限且量级合理（黄金场景近距）
    EXPECT_TRUE(std::isfinite((*msg)->camera_x_m));
    EXPECT_TRUE(std::isfinite((*msg)->camera_y_m));
    EXPECT_NEAR((*msg)->camera_x_m, 0.0f, (*msg)->forward_distance_m);
    EXPECT_NEAR((*msg)->camera_y_m, 0.0f, (*msg)->forward_distance_m);
    EXPECT_EQ((*msg)->frame_sequence, left_seq);
    EXPECT_FLOAT_EQ((*msg)->bbox_x, 20.f);
    EXPECT_FLOAT_EQ((*msg)->bbox_w, static_cast<float>(kViewWidth - 35));
    EXPECT_FLOAT_EQ((*msg)->confidence, 0.85f);
    EXPECT_EQ((*msg)->header.sequence, 1u);
    EXPECT_GT((*msg)->header.receive_time_ms, 0u);
    EXPECT_EQ((*msg)->header.source_time_ms, static_cast<std::uint64_t>(ts));
    // 2026-12-24：质量元数据随有效测距发布，供主目标门禁与诊断消费。
    EXPECT_TRUE(std::isfinite((*msg)->disparity_iqr_px));
    EXPECT_GE((*msg)->disparity_iqr_px, 0.f);
    EXPECT_GT((*msg)->cluster_points, 0);
    EXPECT_FALSE((*msg)->clipped);
    // 2026-12-28：有效测距同时带逐帧诊断字段，供 vision_debug.csv 排障。
    EXPECT_EQ((*msg)->stereo_reject_reason, 0);
    EXPECT_GT((*msg)->roi_width_px, 0);
    EXPECT_GT((*msg)->roi_height_px, 0);
    EXPECT_GT((*msg)->keypoints_in_roi, 0);
    EXPECT_GT((*msg)->valid_points_in_roi, 0);
    EXPECT_GE((*msg)->keypoints_in_roi, (*msg)->valid_points_in_roi);
    EXPECT_TRUE(std::isfinite((*msg)->raw_z_m));

    f.ranger.Stop();
    EXPECT_EQ(f.ranger.BatchCount(), 1u);
    EXPECT_GE(f.ranger.AvailableCount(), 1u);
    EXPECT_EQ(f.ranger.FrameMissCount(), 0u);
}

TEST(StereoRangerTest, GeometryRejectStillPublishesDiagnosticFields) {
    // 几何一致性门拒绝时也必须带出原始 Z/视差/ROI/点数，并标记 reason=5，
    // 这样 vision_debug.csv 能区分“点不足”与“几何矛盾”。
    StereoRangerConfig cfg = TestConfig();
    cfg.size_gate_min_target_extent_m = 10.0;
    cfg.size_gate_max_target_extent_m = 20.0;
    Fixture f(cfg);
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 2000;
    const std::uint64_t left_seq =
        f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts + 1);
    common::DetectionResult box =
        MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box.frame_sequence = left_seq;
    (void)f.detection_topic.Emplace(box);

    const auto msg = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(msg.has_value());
    EXPECT_FALSE((*msg)->valid);
    EXPECT_EQ((*msg)->stereo_reject_reason, 5);
    EXPECT_TRUE(std::isfinite((*msg)->raw_z_m));
    EXPECT_GT((*msg)->raw_z_m, 0.f);
    EXPECT_TRUE(std::isfinite((*msg)->disparity_px));
    EXPECT_GT((*msg)->disparity_px, 10.f);
    EXPECT_GT((*msg)->roi_width_px, 0);
    EXPECT_GT((*msg)->keypoints_in_roi, 0);
    EXPECT_GE((*msg)->keypoints_in_roi, (*msg)->valid_points_in_roi);
    f.ranger.Stop();
}

// ---------------------------------------------------------------------------
// 每框一条：同帧多个检测框 → 多条消息
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, PublishesOneMessagePerBox) {
    Fixture f;
    auto out_sub = f.ranger.DistanceOutput().Subscribe(8);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 2000;
    const std::uint64_t left_seq = f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts);

    auto box1 = MakeBox(20, 20, 160, 230);
    box1.frame_sequence = left_seq;
    auto box2 = MakeBox(150, 20, kViewWidth - 15, 230);
    box2.frame_sequence = left_seq;
    (void)f.detection_topic.Emplace(box1);
    (void)f.detection_topic.Emplace(box2);

    int received = 0;
    for (int i = 0; i < 2; ++i) {
        const auto msg = out_sub.WaitTakeFor(2s);
        ASSERT_TRUE(msg.has_value()) << "第 " << i + 1 << " 条未收到";
        EXPECT_EQ((*msg)->frame_sequence, left_seq);
        ++received;
    }
    EXPECT_EQ(received, 2);
    EXPECT_FALSE(out_sub.WaitTakeFor(100ms).has_value());  // 恰好两条
    f.ranger.Stop();
}

// ---------------------------------------------------------------------------
// 新序号到达 ⇒ 上批闭合（无需等 settle）
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, NewSequenceClosesPreviousBatch) {
    Fixture f;
    auto out_sub = f.ranger.DistanceOutput().Subscribe(8);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::uint64_t seq_a = f.PublishFrame(f.left_pool, f.left_topic, ref, 3000);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, 3000);
    const std::uint64_t seq_b = f.PublishFrame(f.left_pool, f.left_topic, ref, 3100);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, 3100);

    auto box_a = MakeBox(20, 20, 160, 230);
    box_a.frame_sequence = seq_a;
    (void)f.detection_topic.Emplace(box_a);
    auto box_b = MakeBox(20, 20, 160, 230);
    box_b.frame_sequence = seq_b;  // 新序号 ⇒ 批 a 立即闭合
    (void)f.detection_topic.Emplace(box_b);

    const auto first = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ((*first)->frame_sequence, seq_a);
    const auto second = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ((*second)->frame_sequence, seq_b);
    f.ranger.Stop();
    EXPECT_EQ(f.ranger.BatchCount(), 2u);
}

// ---------------------------------------------------------------------------
// 右帧缺失：按无效发布（valid=false，距离 NaN），计数并保持节拍
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, MissingRightFramePublishesInvalid) {
    Fixture f;
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    // 先发一个"过新"的右帧（超出配对窗）：右缓冲最新帧已超过左帧时间 +
    // pair_window，组件据此判定该批次等不到右帧，立即降级。
    const auto aux = LoadBin("stereo_aux.bin");
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, 5000);
    std::this_thread::sleep_for(10ms);
    const auto ref = LoadBin("stereo_ref.bin");
    const std::uint64_t left_seq = f.PublishFrame(f.left_pool, f.left_topic, ref, 4000);

    auto box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box.frame_sequence = left_seq;
    (void)f.detection_topic.Emplace(box);

    const auto msg = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(msg.has_value());
    EXPECT_FALSE((*msg)->valid);
    EXPECT_TRUE(std::isnan((*msg)->forward_distance_m));
    EXPECT_TRUE(std::isnan((*msg)->disparity_px));
    EXPECT_TRUE(std::isnan((*msg)->camera_x_m));  // 无效帧相机系坐标不可用
    EXPECT_TRUE(std::isnan((*msg)->camera_y_m));
    EXPECT_EQ((*msg)->frame_sequence, left_seq);
    EXPECT_FLOAT_EQ((*msg)->bbox_x, 20.f);  // 方位字段照常发布
    f.ranger.Stop();
    EXPECT_GE(f.ranger.FrameMissCount(), 1u);
    EXPECT_EQ(f.ranger.AvailableCount(), 0u);
}

// ---------------------------------------------------------------------------
// Stop 幂等与可重启
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, StopIsIdempotentAndRestartable) {
    Fixture f;
    ASSERT_TRUE(f.ranger.Start());
    EXPECT_FALSE(f.ranger.Start());  // 重复启动返回 false，状态不变
    f.ranger.Stop();
    f.ranger.Stop();  // 幂等
    EXPECT_FALSE(f.ranger.IsRunning());
    EXPECT_TRUE(f.ranger.Start());  // 可重启（重新订阅）
    f.ranger.Stop();
}

// ---------------------------------------------------------------------------
// 未启动时不处理（发布到 Topic 但不消费）
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, NotStartedDoesNotPublish) {
    Fixture f;
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    const auto ref = LoadBin("stereo_ref.bin");
    auto box = MakeBox(20, 20, 300, 230);
    (void)f.left_topic.Emplace(video::FrameHandle{});
    (void)f.detection_topic.Emplace(box);
    EXPECT_FALSE(out_sub.WaitTakeFor(50ms).has_value());
}

// ---------------------------------------------------------------------------
// 摘要静默抑制（故障排查手册 §19）：静默窗口不重复打印，活动恢复照常打印
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, SummarySuppressedDuringSilenceAndResumesWithActivity) {
    drone::test::LogCapture capture;  // 须在组件启动前构造（见 log_capture.h）
    StereoRangerConfig cfg = TestConfig();
    cfg.summary_log_interval = 100ms;
    Fixture f(std::move(cfg));
    ASSERT_TRUE(f.ranger.Start());

    // 静默 5 个窗口（不发布任何帧/检测）：只有启动后首个窗口打印一次
    std::this_thread::sleep_for(550ms);
    EXPECT_EQ(capture.Count("双目测距摘要"), 1);

    // 恢复活动（帧 + 检测 → 批次处理）后，摘要照常出现
    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::uint64_t left_seq =
        f.PublishFrame(f.left_pool, f.left_topic, ref, 1000);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, 1000);
    common::DetectionResult box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box.frame_sequence = left_seq;
    (void)f.detection_topic.Emplace(box);

    EXPECT_TRUE(WaitFor([&capture] { return capture.Count("双目测距摘要") >= 2; }))
        << "活动恢复后摘要未打印";
    f.ranger.Stop();
}

// 回归用例（2026-12-03 P0-9）：warmup_frames 必须按相机输入帧计数而非检测批次数计数——
// 巡航期间无检测框但已收到 >= warmup_frames 帧图像后，首次发现目标的首帧必须立即出距。
TEST(StereoRangerTest, WarmupCountsCameraFramesNotDetectionBatches) {
    StereoRangerConfig cfg = TestConfig();
    cfg.warmup_frames = 3;
    Fixture f(std::move(cfg));
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    // 先连续推 3 帧左右图像（无任何检测框）完成相机预热
    for (int i = 0; i < 3; ++i) {
        const std::int64_t ts = 1000 + i * 33;
        (void)f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
        (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts);
        std::this_thread::sleep_for(15ms);
    }

    // 第 4 帧首次出现目标检测框 → 应立即出有效测距，不被 warmup_frames 丢弃
    const std::uint64_t seq = f.PublishFrame(f.left_pool, f.left_topic, ref, 1100);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, 1100);
    auto box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box.frame_sequence = seq;
    (void)f.detection_topic.Emplace(box);

    const auto msg = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(msg.has_value());
    EXPECT_TRUE((*msg)->valid)
        << "相机已收满 warmup_frames 帧后，首次发现目标首帧必须立即出有效测距";
    EXPECT_GT((*msg)->forward_distance_m, 0.0f);
    f.ranger.Stop();
}

// 2026-12-24：框尺寸—距离宽松物理一致性野值门（纯函数）。
// 62×30px 小框被报 0.725m/0.97m 属于数量级矛盾（对应 0035/0044 复盘），必须拒收；
// 正常近距/远距目标保持放行；无效输入保守返回 false。
TEST(StereoRangerTest, GeometryConsistencyRejectsImplausibleNearSmallBox) {
    constexpr double kFx = 1057.33;
    constexpr double kMinExtent = 0.10;
    constexpr double kMaxExtent = 2.0;
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        62.f, 30.f, 0.725, kFx, kMinExtent, kMaxExtent));
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        62.f, 30.f, 0.97, kFx, kMinExtent, kMaxExtent));
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        28.f, 20.f, 1.02, kFx, kMinExtent, kMaxExtent));

    // 2m 处 0.3m 目标约占 158px；8m 处约占 40px：均应通过宽松一致性校验。
    EXPECT_TRUE(IsStereoRangeGeometryConsistent(
        158.f, 120.f, 2.0, kFx, kMinExtent, kMaxExtent));
    EXPECT_TRUE(IsStereoRangeGeometryConsistent(
        40.f, 30.f, 8.0, kFx, kMinExtent, kMaxExtent));
    // 距离远到与框尺寸严重不符（框 62px 却报 100m）同样拒收。
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        62.f, 30.f, 100.0, kFx, kMinExtent, kMaxExtent));

    // 非法/缺失输入保守判不可信。
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        0.f, 30.f, 4.0, kFx, kMinExtent, kMaxExtent));
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        62.f, 30.f, std::numeric_limits<double>::quiet_NaN(), kFx,
        kMinExtent, kMaxExtent));
    EXPECT_FALSE(IsStereoRangeGeometryConsistent(
        62.f, 30.f, 4.0, kFx, 2.0, 0.1));
}

// 2026-12-24：配合 yolo.conf_threshold=0.10 的 OC-SORT BYTE 续命：
// 兼容路径（未接线 VisualTargetStatus）：单帧按置信度降序截断为 Top-K（默认
// Top-2），保留旧探针/旧单测语义；生产主目标过滤模式见下方新增用例。
TEST(StereoRangerTest, LimitsBatchToTopKBoxesByConfidence) {
    StereoRangerConfig cfg = TestConfig();
    cfg.max_boxes_per_frame = 2;
    Fixture f(std::move(cfg));
    auto out_sub = f.ranger.DistanceOutput().Subscribe(8);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 6000;
    const std::uint64_t seq1 = f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts);

    // 同帧发 4 个框（含低分框）：只应测距并发布置信度最高的 Top-2（0.85 和 0.25）。
    auto b_low1 = MakeBox(20, 20, 160, 230);
    b_low1.frame_sequence = seq1;
    b_low1.confidence = 0.12f;
    auto b_high = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    b_high.frame_sequence = seq1;
    b_high.confidence = 0.85f;
    auto b_low2 = MakeBox(150, 20, kViewWidth - 15, 230);
    b_low2.frame_sequence = seq1;
    b_low2.confidence = 0.25f;
    auto b_low3 = MakeBox(30, 30, 150, 200);
    b_low3.frame_sequence = seq1;
    b_low3.confidence = 0.18f;

    (void)f.detection_topic.Emplace(b_low1);
    (void)f.detection_topic.Emplace(b_high);
    (void)f.detection_topic.Emplace(b_low2);
    (void)f.detection_topic.Emplace(b_low3);

    const auto m1 = out_sub.WaitTakeFor(2s);
    const auto m2 = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(m1.has_value());
    ASSERT_TRUE(m2.has_value());
    EXPECT_FLOAT_EQ((*m1)->confidence, 0.85f);
    EXPECT_FLOAT_EQ((*m2)->confidence, 0.25f);
    EXPECT_TRUE((*m1)->valid);
    EXPECT_FALSE(out_sub.WaitTakeFor(100ms).has_value())
        << "超过 max_boxes_per_frame=2 的低分框不应被测距发布";

    f.ranger.Stop();
}

// ---------------------------------------------------------------------------
// 新设计（2026-12-29）：接线主目标状态后，双目只测当前 LOCKED 非预测主目标的
// 同帧原始框，不再按 YOLO raw confidence 选 Top-K；低分 BYTE 主目标不得被高分背景挤掉。
// ---------------------------------------------------------------------------
TEST(StereoRangerTest, RangesOnlyLockedPrimaryBoxEvenWhenLowScoreAndOthersHigher) {
    Fixture f;
    common::Topic<common::VisualTargetStatus> primary_topic;
    f.ranger.SetPrimaryTargetInput(primary_topic);
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 5000;
    // 测试帧池首帧序号为 0；绑定器与主目标过滤均要求非零 frame_sequence。
    // 先发一对无检测的占位帧，让真实测试帧使用序号 1。
    (void)f.PublishFrame(f.left_pool, f.left_topic, ref, ts - 500);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts - 499);
    // 低分主目标（BYTE 续命带内）恰好是有效测距框；另有两个高分背景/伪候选。
    // 带 track_id 的主目标新轨需连续 3 帧确认，前两帧按“时序未确认”(6) 占位，
    // 第 3 帧起输出有效距离，验证背景高分框始终不参与测距/发布。
    for (int i = 0; i < 3; ++i) {
        const std::int64_t frame_ts = ts + i * 100;
        const std::uint64_t left_seq =
            f.PublishFrame(f.left_pool, f.left_topic, ref, frame_ts);
        (void)f.PublishFrame(f.right_pool, f.right_topic, aux, frame_ts + 1);
        auto primary_low = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
        primary_low.frame_sequence = left_seq;
        primary_low.confidence = 0.12f;
        auto background_high = MakeBox(30, 30, 160, 200);
        background_high.frame_sequence = left_seq;
        background_high.confidence = 0.90f;
        auto background_mid = MakeBox(170, 30, kViewWidth - 20, 220);
        background_mid.frame_sequence = left_seq;
        background_mid.confidence = 0.80f;

        ASSERT_TRUE(primary_topic
                        .Emplace(MakePrimaryStatus(primary_low, left_seq))
                        .accepted);
        (void)f.detection_topic.Emplace(background_high);
        (void)f.detection_topic.Emplace(background_mid);
        (void)f.detection_topic.Emplace(primary_low);

        const auto msg = out_sub.WaitTakeFor(2s);
        ASSERT_TRUE(msg.has_value());
        EXPECT_EQ((*msg)->frame_sequence, left_seq);
        EXPECT_FLOAT_EQ((*msg)->confidence, 0.12f)
            << "必须输出低分锁定主目标，而不是高分背景框";
        EXPECT_FLOAT_EQ((*msg)->bbox_x, primary_low.bbox_x);
        EXPECT_FLOAT_EQ((*msg)->bbox_w, primary_low.bbox_w);
        if (i < 2) {
            EXPECT_FALSE((*msg)->valid);
            EXPECT_EQ((*msg)->stereo_reject_reason, 6);
        } else {
            EXPECT_TRUE((*msg)->valid);
            EXPECT_NEAR((*msg)->forward_distance_m, kExpectedZ, 0.08);
        }
    }
    EXPECT_FALSE(out_sub.WaitTakeFor(150ms).has_value())
        << "同帧背景候选不得再触发额外测距发布";

    f.ranger.Stop();
    EXPECT_EQ(f.ranger.BatchCount(), 3u);
}

TEST(StereoRangerTest, SkipsNonLockedAndPredictedPrimaryBatches) {
    Fixture f;
    common::Topic<common::VisualTargetStatus> primary_topic;
    f.ranger.SetPrimaryTargetInput(primary_topic);
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    auto box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);

    const std::int64_t ts1 = 6000;
    const std::uint64_t seq1 =
        f.PublishFrame(f.left_pool, f.left_topic, ref, ts1);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts1 + 1);
    box.frame_sequence = seq1;
    (void)f.detection_topic.Emplace(box);
    ASSERT_TRUE(primary_topic
                    .Emplace(MakePrimaryStatus(
                        box, seq1, common::VisualTargetState::kSearching))
                    .accepted);
    EXPECT_FALSE(out_sub.WaitTakeFor(250ms).has_value())
        << "未锁定帧不应做测距发布";
    EXPECT_GE(f.ranger.PrimarySkippedBatchCount(), 1u);

    // 预测帧即使带 raw_match_valid 也不得测距（无新测量）。
    const std::int64_t ts2 = 7000;
    const std::uint64_t seq2 =
        f.PublishFrame(f.left_pool, f.left_topic, ref, ts2);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts2 + 1);
    box.frame_sequence = seq2;
    (void)f.detection_topic.Emplace(box);
    ASSERT_TRUE(primary_topic
                    .Emplace(MakePrimaryStatus(
                        box, seq2, common::VisualTargetState::kLocked, true))
                    .accepted);
    EXPECT_FALSE(out_sub.WaitTakeFor(250ms).has_value())
        << "预测帧不得作为测距来源";
    EXPECT_GE(f.ranger.PrimarySkippedBatchCount(), 2u);

    f.ranger.Stop();
    EXPECT_EQ(f.ranger.BatchCount(), 0u);
}

TEST(StereoRangerTest, WaitsBrieflyForLateLockedPrimaryStatus) {
    Fixture f;
    common::Topic<common::VisualTargetStatus> primary_topic;
    f.ranger.SetPrimaryTargetInput(primary_topic);
    auto out_sub = f.ranger.DistanceOutput().Subscribe(4);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 8000;
    (void)f.PublishFrame(f.left_pool, f.left_topic, ref, ts - 500);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts - 499);
    // 第 1 帧：检测批次 settle(30ms) 后状态才到；组件应短暂等待并处理该帧
    // （收到“时序未确认”占位说明晚到主目标状态已被采用，而不是整批跳过）。
    const std::uint64_t first_seq =
        f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts + 1);
    auto box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box.frame_sequence = first_seq;
    (void)f.detection_topic.Emplace(box);
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    ASSERT_TRUE(primary_topic
                    .Emplace(MakePrimaryStatus(box, first_seq))
                    .accepted);
    const auto first_msg = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(first_msg.has_value());
    EXPECT_EQ((*first_msg)->frame_sequence, first_seq);
    EXPECT_FALSE((*first_msg)->valid);
    EXPECT_EQ((*first_msg)->stereo_reject_reason, 6);

    // 第 2/3 帧：同一 track_id 连续确认，第 3 帧发布有效测距。
    for (int i = 1; i < 3; ++i) {
        const std::int64_t frame_ts = ts + i * 100;
        const std::uint64_t seq =
            f.PublishFrame(f.left_pool, f.left_topic, ref, frame_ts);
        (void)f.PublishFrame(f.right_pool, f.right_topic, aux, frame_ts + 1);
        auto next_box = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
        next_box.frame_sequence = seq;
        (void)f.detection_topic.Emplace(next_box);
        ASSERT_TRUE(primary_topic
                        .Emplace(MakePrimaryStatus(next_box, seq))
                        .accepted);
        const auto msg = out_sub.WaitTakeFor(2s);
        ASSERT_TRUE(msg.has_value());
        EXPECT_EQ((*msg)->frame_sequence, seq);
        if (i == 1) {
            EXPECT_FALSE((*msg)->valid);
            EXPECT_EQ((*msg)->stereo_reject_reason, 6);
        } else {
            EXPECT_TRUE((*msg)->valid);
            EXPECT_NEAR((*msg)->forward_distance_m, kExpectedZ, 0.08);
        }
    }
    f.ranger.Stop();
}

// 2026-12-30：主目标 track_id 必须从 VisualTargetStatus 透传到测距输出，并驱动
// StereoRangerCore 的时序轨道隔离——带 track_id 的新轨（含首次捕获与换轨）前两帧
// 按“时序未确认”(6) 发布无效占位，连续 3 帧确认后才发布有效距离；同帧框/帧号
// 仍满足绑定器 RangeMatchesPrimaryRawBox。
TEST(StereoRangerTest, PrimaryTrackIdPropagatesAndSwitchResetsTemporalState) {
    Fixture f;
    common::Topic<common::VisualTargetStatus> primary_topic;
    f.ranger.SetPrimaryTargetInput(primary_topic);
    auto out_sub = f.ranger.DistanceOutput().Subscribe(8);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    // 占位帧（无检测）让真实帧序号从 1 开始；主目标缓存忽略 frame_sequence==0。
    (void)f.PublishFrame(f.left_pool, f.left_topic, ref, 4500);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, 4501);

    std::int64_t ts = 5000;
    auto publish_primary_frame = [&](std::int32_t track_id) {
        const std::uint64_t seq =
            f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
        (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts + 1);
        ts += 100;
        common::DetectionResult box =
            MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
        box.frame_sequence = seq;
        const common::VisualTargetStatus status = MakePrimaryStatus(
            box, seq, common::VisualTargetState::kLocked, false, track_id);
        EXPECT_TRUE(primary_topic.Emplace(status).accepted);
        (void)f.detection_topic.Emplace(box);
        return std::make_pair(seq, status);
    };

    // 帧 1~3：主目标 track_id=7 首次捕获。前两帧确认期按 kTemporalUnconfirmed(6)
    // 发布 valid=false 占位，第 3 帧确认后有效并输出真实 track_id，且绑定匹配成立。
    for (int i = 0; i < 3; ++i) {
        const auto [seq, status] = publish_primary_frame(7);
        const auto msg = out_sub.WaitTakeFor(2s);
        ASSERT_TRUE(msg.has_value());
        EXPECT_EQ((*msg)->frame_sequence, seq);
        EXPECT_EQ((*msg)->track_id, 7u);
        if (i < 2) {
            EXPECT_FALSE((*msg)->valid);
            EXPECT_EQ((*msg)->stereo_reject_reason, 6);
            EXPECT_TRUE(std::isnan((*msg)->forward_distance_m));
            EXPECT_FLOAT_EQ((*msg)->bbox_x, 20.f);
        } else {
            EXPECT_TRUE((*msg)->valid);
            EXPECT_EQ((*msg)->stereo_reject_reason, 0);
            EXPECT_NEAR((*msg)->forward_distance_m, kExpectedZ, 0.08);
            EXPECT_TRUE(RangeMatchesPrimaryRawBox(status, **msg))
                << "测距输出仍须与主目标实测原始框同帧同框匹配";
        }
    }

    // 帧 4~6：OC-SORT 换轨到 track_id=8。旧轨中值窗/EMA 必须清空，新轨前两帧
    // 仍按 kTemporalUnconfirmed(6) 发布无效占位（不得用旧轨深度顶替），第 3 帧有效。
    for (int i = 0; i < 3; ++i) {
        const auto [seq, status] = publish_primary_frame(8);
        const auto msg = out_sub.WaitTakeFor(2s);
        ASSERT_TRUE(msg.has_value());
        EXPECT_EQ((*msg)->frame_sequence, seq);
        EXPECT_EQ((*msg)->track_id, 8u);
        if (i < 2) {
            EXPECT_FALSE((*msg)->valid);
            EXPECT_EQ((*msg)->stereo_reject_reason, 6);
            EXPECT_TRUE(std::isnan((*msg)->forward_distance_m));
        } else {
            EXPECT_TRUE((*msg)->valid);
            EXPECT_EQ((*msg)->stereo_reject_reason, 0);
            EXPECT_NEAR((*msg)->forward_distance_m, kExpectedZ, 0.08);
            EXPECT_TRUE(RangeMatchesPrimaryRawBox(status, **msg));
        }
    }

    f.ranger.Stop();
}

// 2026-12-30：未接线主目标状态的 Top-K 兼容模式沿用检测框自带 track_id
// （默认 0=未跟踪），不伪造主目标身份；同时多框帧各自独立进入核心时序槽。
TEST(StereoRangerTest, TopKModeKeepsDetectionTrackIdSemantics) {
    StereoRangerConfig cfg = TestConfig();
    cfg.max_boxes_per_frame = 2;
    Fixture f(std::move(cfg));
    auto out_sub = f.ranger.DistanceOutput().Subscribe(8);
    ASSERT_TRUE(f.ranger.Start());

    const auto ref = LoadBin("stereo_ref.bin");
    const auto aux = LoadBin("stereo_aux.bin");
    const std::int64_t ts = 6000;
    const std::uint64_t seq =
        f.PublishFrame(f.left_pool, f.left_topic, ref, ts);
    (void)f.PublishFrame(f.right_pool, f.right_topic, aux, ts + 1);

    auto box_zero = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box_zero.frame_sequence = seq;
    box_zero.confidence = 0.90f;
    box_zero.track_id = 0;  // 旧约定：未跟踪/0 兼容
    auto box_three = MakeBox(20, 20, kViewWidth - 15, kViewHeight - 5);
    box_three.frame_sequence = seq;
    box_three.confidence = 0.80f;
    box_three.track_id = 3;  // 检测框已带跟踪编号时原样透传
    (void)f.detection_topic.Emplace(box_zero);
    (void)f.detection_topic.Emplace(box_three);

    const auto m1 = out_sub.WaitTakeFor(2s);
    const auto m2 = out_sub.WaitTakeFor(2s);
    ASSERT_TRUE(m1.has_value());
    ASSERT_TRUE(m2.has_value());
    EXPECT_TRUE((*m1)->valid);
    EXPECT_TRUE((*m2)->valid);
    EXPECT_EQ((*m1)->track_id, 0u);
    EXPECT_EQ((*m2)->track_id, 3u);
    EXPECT_FLOAT_EQ((*m1)->confidence, 0.90f);
    EXPECT_FLOAT_EQ((*m2)->confidence, 0.80f);
    EXPECT_NEAR((*m1)->forward_distance_m, kExpectedZ, 0.08);
    EXPECT_NEAR((*m2)->forward_distance_m, kExpectedZ, 0.08);
    EXPECT_FALSE(out_sub.WaitTakeFor(100ms).has_value());
    f.ranger.Stop();
}

}  // namespace
}  // namespace drone::perception
