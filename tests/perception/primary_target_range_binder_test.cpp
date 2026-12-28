// =============================================================================
// primary_target_range_binder_test.cpp —— 主目标视觉轨迹与双目测距绑定单测
// =============================================================================

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include "common/logger.h"
#include "common/topic.h"
#include "common/types.h"
#include "perception/primary_target_range_binder.h"

namespace drone::perception {
namespace {

using namespace std::chrono_literals;

std::uint64_t SteadyNowMs() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

constexpr float kPrimX = 100.f;
constexpr float kPrimY = 100.f;
constexpr float kPrimW = 60.f;
constexpr float kPrimH = 30.f;
constexpr float kOtherX = 900.f;
constexpr float kOtherY = 100.f;
constexpr float kOtherW = 80.f;
constexpr float kOtherH = 40.f;

common::VisualTargetStatus MakeVisual(std::uint64_t frame, int32_t track,
                                      bool predicted = false,
                                      std::uint64_t obs_frame = 0) {
    common::VisualTargetStatus v;
    v.header.sequence = frame * 10 + (predicted ? 2 : 1);
    v.header.source_time_ms = SteadyNowMs();
    v.header.receive_time_ms = v.header.source_time_ms;
    v.header.valid_for_ms = 200;
    v.header.source_id = 1;
    v.header.health = 1;
    v.state = common::VisualTargetState::kLocked;
    v.valid = true;
    v.track_id = track;
    v.frame_sequence = frame;
    v.observation_frame_sequence =
        obs_frame > 0 ? obs_frame : (predicted ? frame + 1 : frame);
    v.is_predicted = predicted;
    v.confidence = 0.8f;
    v.class_id = 0;
    v.bbox_w = kPrimW;
    v.bbox_h = kPrimH;
    v.center_pixel_x = kPrimX + kPrimW * 0.5f;
    v.center_pixel_y = kPrimY + kPrimH * 0.5f;
    v.raw_match_valid = !predicted;
    if (!predicted) {
        v.raw_bbox_x = kPrimX;
        v.raw_bbox_y = kPrimY;
        v.raw_bbox_w = kPrimW;
        v.raw_bbox_h = kPrimH;
    }
    return v;
}

common::StereoTargetDistance MakeRange(std::uint64_t frame, float x, float y,
                                       float w, float h, bool valid,
                                       float distance_m) {
    common::StereoTargetDistance r;
    r.header.source_time_ms = SteadyNowMs();
    r.header.receive_time_ms = r.header.source_time_ms;
    r.frame_sequence = frame;
    r.class_id = 0;
    r.track_id = 0;  // 原始 StereoRanger 约定：无主目标身份
    r.confidence = 0.8f;
    r.bbox_x = x;
    r.bbox_y = y;
    r.bbox_w = w;
    r.bbox_h = h;
    r.center_pixel_x_mid = x + w * 0.5f;
    r.valid = valid;
    if (valid) {
        r.forward_distance_m = distance_m;
        r.slant_range_m = distance_m;
    }
    return r;
}

class PrimaryTargetRangeBinderTest : public testing::Test {
protected:
    void SetUp() override {
        cfg_.control_period = 2ms;
        cfg_.distance_wait = 45ms;
        cfg_.reuse_stale = 120ms;
        cfg_.retention = 500ms;
        CreateBinder();
    }

    void CreateBinder() {
        binder_ = std::make_unique<PrimaryTargetRangeBinder>(cfg_);
        binder_->SetVisualInput(visual_);
        binder_->SetDistanceInput(raw_);
        bound_sub_ = binder_->BoundDistanceOutput().Subscribe(64);
        ASSERT_TRUE(binder_->Start());
    }

    void TearDown() override {
        if (binder_ != nullptr) {
            binder_->Stop();
        }
    }

    void PublishVisual(const common::VisualTargetStatus& status) {
        (void)visual_.Publish(
            std::make_shared<const common::VisualTargetStatus>(status));
    }

    void PublishRange(const common::StereoTargetDistance& range) {
        (void)raw_.Publish(
            std::make_shared<const common::StereoTargetDistance>(range));
    }

    std::optional<common::StereoTargetDistance> WaitNextBound(
        const std::function<bool(const common::StereoTargetDistance&)>& pred,
        std::chrono::milliseconds timeout = 800ms) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            auto msg = bound_sub_.WaitTakeFor(20ms);
            if (msg.has_value() && pred(**msg)) {
                return **msg;
            }
        }
        return std::nullopt;
    }

    PrimaryTargetRangeBinderConfig cfg_;
    std::unique_ptr<PrimaryTargetRangeBinder> binder_;
    common::Topic<common::VisualTargetStatus> visual_;
    common::Topic<common::StereoTargetDistance> raw_;
    common::Topic<common::StereoTargetDistance>::Subscription bound_sub_;
};

TEST(PrimaryRangeGeometryTest, RequiresSameFrameClassAndCloseBox) {
    const auto visual = MakeVisual(10, 7);
    auto range = MakeRange(10, kPrimX + 1.f, kPrimY, kPrimW, kPrimH, true, 3.0f);
    EXPECT_TRUE(RangeMatchesPrimaryRawBox(visual, range));
    auto shifted = range;
    shifted.bbox_x += 3.f;
    EXPECT_FALSE(RangeMatchesPrimaryRawBox(visual, shifted));
    auto wrong_frame = range;
    wrong_frame.frame_sequence = 9;
    EXPECT_FALSE(RangeMatchesPrimaryRawBox(visual, wrong_frame));
    auto wrong_class = range;
    wrong_class.class_id = 1;
    EXPECT_FALSE(RangeMatchesPrimaryRawBox(visual, wrong_class));
    auto predicted = MakeVisual(10, 7, true);
    EXPECT_FALSE(RangeMatchesPrimaryRawBox(predicted, range));
}

TEST_F(PrimaryTargetRangeBinderTest, AcceptsOnlyPrimaryBoxRangeEvenWhenOtherBoxIsLast) {
    PublishVisual(MakeVisual(10, 7));
    PublishRange(MakeRange(10, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.4f));
    PublishRange(MakeRange(10, kOtherX, kOtherY, kOtherW, kOtherH, true, 1.1f));
    const auto out = WaitNextBound([](const auto& m) { return m.valid; });
    ASSERT_TRUE(out.has_value());
    EXPECT_EQ(out->track_id, 7u);
    EXPECT_EQ(out->frame_sequence, 10u);
    EXPECT_FLOAT_EQ(out->forward_distance_m, 3.4f);
    EXPECT_FLOAT_EQ(out->bbox_x, kPrimX);
    std::this_thread::sleep_for(30ms);
    EXPECT_EQ(binder_->BoundValidCount(), 1u)
        << "其他候选框的有效测距不得被发布为主目标距离";
}

TEST_F(PrimaryTargetRangeBinderTest, MatchingInvalidSampleInvalidatesEvenIfOtherBoxValid) {
    PublishVisual(MakeVisual(11, 7));
    PublishRange(MakeRange(11, kOtherX, kOtherY, kOtherW, kOtherH, true, 1.1f));
    PublishRange(MakeRange(11, kPrimX, kPrimY, kPrimW, kPrimH, false, 0.f));
    const auto out = WaitNextBound([](const auto& m) { return !m.valid; });
    ASSERT_TRUE(out.has_value());
    EXPECT_EQ(out->track_id, 7u);
    EXPECT_EQ(out->frame_sequence, 11u);
    EXPECT_EQ(binder_->BoundValidCount(), 0u);
    EXPECT_GE(binder_->BoundInvalidCount(), 1u);
}

TEST_F(PrimaryTargetRangeBinderTest, WaitsForMatchingRangeArrivingAfterVisualStatus) {
    cfg_.distance_wait = 80ms;
    cfg_.retention = 500ms;
    binder_->Stop();
    CreateBinder();
    PublishVisual(MakeVisual(12, 7));
    std::this_thread::sleep_for(25ms);
    PublishRange(MakeRange(12, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.0f));
    const auto out = WaitNextBound([](const auto& m) { return m.valid; });
    ASSERT_TRUE(out.has_value());
    EXPECT_EQ(out->track_id, 7u);
    EXPECT_EQ(out->frame_sequence, 12u);
    EXPECT_FLOAT_EQ(out->forward_distance_m, 3.0f);
}

TEST_F(PrimaryTargetRangeBinderTest,
       KeepsWaitingFrameWhenNextVisualStatusArrivesBeforeItsRange) {
    cfg_.distance_wait = 100ms;
    cfg_.retention = 500ms;
    binder_->Stop();
    CreateBinder();
    // 真实流中双目收到下一帧检测才会闭合上一帧测距：F15 的距离可能晚于 F16 的
    // 视觉状态。绑定器必须保留 F15 的等待请求，不能被新状态覆盖而永久失配。
    PublishVisual(MakeVisual(15, 7));
    PublishVisual(MakeVisual(16, 7));
    PublishRange(MakeRange(15, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.4f));
    const auto first = WaitNextBound([](const auto& m) {
        return m.valid && m.frame_sequence == 15u && m.track_id == 7u;
    });
    ASSERT_TRUE(first.has_value());
    EXPECT_FLOAT_EQ(first->forward_distance_m, 3.4f);

    PublishRange(MakeRange(16, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.5f));
    const auto second = WaitNextBound([](const auto& m) {
        return m.valid && m.frame_sequence == 16u && m.track_id == 7u;
    });
    ASSERT_TRUE(second.has_value());
    EXPECT_FLOAT_EQ(second->forward_distance_m, 3.5f);
    EXPECT_EQ(binder_->BoundValidCount(), 2u);
}

TEST_F(PrimaryTargetRangeBinderTest, StaleFrameOrOtherOnlyTimesOutWithoutValidBinding) {
    cfg_.distance_wait = 20ms;
    binder_->Stop();
    CreateBinder();
    // 旧帧主目标框有效距离 + 当前帧其他框有效距离，都不能绑到当前主目标。
    PublishVisual(MakeVisual(13, 7));
    PublishRange(MakeRange(12, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.1f));
    PublishRange(MakeRange(13, kOtherX, kOtherY, kOtherW, kOtherH, true, 1.0f));
    const auto out = WaitNextBound([](const auto& m) { return !m.valid; });
    ASSERT_TRUE(out.has_value());
    EXPECT_EQ(out->track_id, 7u);
    EXPECT_EQ(out->frame_sequence, 13u);
    EXPECT_EQ(binder_->BoundValidCount(), 0u);
}

TEST_F(PrimaryTargetRangeBinderTest, PredictedReusesOnlySameTrackSameFrameFreshRange) {
    cfg_.reuse_stale = 90ms;
    cfg_.distance_wait = 30ms;
    cfg_.retention = 500ms;
    binder_->Stop();
    CreateBinder();
    PublishVisual(MakeVisual(20, 7));
    PublishRange(MakeRange(20, kPrimX, kPrimY, kPrimW, kPrimH, true, 2.6f));
    const auto measured = WaitNextBound([](const auto& m) { return m.valid; });
    ASSERT_TRUE(measured.has_value());
    const auto original_receive_ms = measured->header.receive_time_ms;
    EXPECT_FLOAT_EQ(measured->forward_distance_m, 2.6f);

    PublishVisual(MakeVisual(20, 7, /*predicted=*/true, /*obs_frame=*/22));
    const auto reused = WaitNextBound([](const auto& m) {
        return m.valid && m.frame_sequence == 20u && m.track_id == 7u;
    });
    ASSERT_TRUE(reused.has_value());
    EXPECT_FLOAT_EQ(reused->forward_distance_m, 2.6f);
    EXPECT_EQ(reused->header.receive_time_ms, original_receive_ms)
        << "预测复用必须保留原测距接收时刻，不能伪造新鲜度";

    std::this_thread::sleep_for(130ms);
    PublishVisual(MakeVisual(20, 7, /*predicted=*/true, /*obs_frame=*/24));
    const auto expired = WaitNextBound([](const auto& m) {
        return !m.valid && m.frame_sequence == 20u && m.track_id == 7u;
    });
    ASSERT_TRUE(expired.has_value());
}

TEST_F(PrimaryTargetRangeBinderTest, TrackChangeNeverReusesPreviousTargetRange) {
    PublishVisual(MakeVisual(30, 7));
    PublishRange(MakeRange(30, kPrimX, kPrimY, kPrimW, kPrimH, true, 2.6f));
    ASSERT_TRUE(WaitNextBound([](const auto& m) { return m.valid; }).has_value());

    // 新轨迹首帧：尚无属于 track 8 的测距，不得沿用 track 7 的 2.6m。
    PublishVisual(MakeVisual(31, 8));
    const auto invalid = WaitNextBound([](const auto& m) {
        return !m.valid && m.track_id == 8u && m.frame_sequence == 31u;
    });
    ASSERT_TRUE(invalid.has_value());
    EXPECT_EQ(binder_->BoundValidCount(), 1u);

    PublishVisual(MakeVisual(32, 8));
    PublishRange(MakeRange(32, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.8f));
    const auto rebound = WaitNextBound([](const auto& m) {
        return m.valid && m.track_id == 8u && m.frame_sequence == 32u;
    });
    ASSERT_TRUE(rebound.has_value());
    EXPECT_FLOAT_EQ(rebound->forward_distance_m, 3.8f);
}

TEST(PrimaryRangeConfigTest, RejectsInvalidDurations) {
    PrimaryTargetRangeBinderConfig cfg;
    cfg.control_period = 0ms;
    EXPECT_THROW(PrimaryTargetRangeBinder binder(cfg), std::invalid_argument);
    cfg = PrimaryTargetRangeBinderConfig{};
    cfg.distance_wait = -1ms;
    EXPECT_THROW(PrimaryTargetRangeBinder binder(cfg), std::invalid_argument);
    cfg = PrimaryTargetRangeBinderConfig{};
    cfg.reuse_stale = 0ms;
    EXPECT_THROW(PrimaryTargetRangeBinder binder(cfg), std::invalid_argument);
    cfg = PrimaryTargetRangeBinderConfig{};
    cfg.retention = 100ms;
    cfg.reuse_stale = 500ms;
    EXPECT_THROW(PrimaryTargetRangeBinder binder(cfg), std::invalid_argument);
}

TEST(PrimaryRangeDiagnosticsTest, WritesRawPrimaryAndBoundRowsWithStableColumns) {
    std::ostringstream csv_stream;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(csv_stream);
    auto csv_logger = std::make_shared<spdlog::logger>(
        common::kVisualDebugCsvLoggerName, sink);
    csv_logger->set_pattern("%v");
    csv_logger->set_level(spdlog::level::info);
    spdlog::drop(common::kVisualDebugCsvLoggerName);
    spdlog::register_logger(csv_logger);
    csv_logger->info(common::kVisualDebugCsvHeader);
    struct LoggerGuard {
        ~LoggerGuard() { spdlog::drop(common::kVisualDebugCsvLoggerName); }
    } guard;

    PrimaryTargetRangeBinderConfig cfg;
    cfg.control_period = 2ms;
    cfg.distance_wait = 40ms;
    cfg.reuse_stale = 120ms;
    cfg.retention = 500ms;
    PrimaryTargetRangeBinder binder(cfg);
    common::Topic<common::VisualTargetStatus> visual;
    common::Topic<common::StereoTargetDistance> raw;
    binder.SetVisualInput(visual);
    binder.SetDistanceInput(raw);
    auto sub = binder.BoundDistanceOutput().Subscribe(16);
    ASSERT_TRUE(binder.Start());

    (void)visual.Publish(
        std::make_shared<const common::VisualTargetStatus>(MakeVisual(40, 7)));
    (void)raw.Publish(std::make_shared<const common::StereoTargetDistance>(
        MakeRange(40, kOtherX, kOtherY, kOtherW, kOtherH, true, 1.2f)));
    auto primary_range =
        MakeRange(40, kPrimX, kPrimY, kPrimW, kPrimH, true, 3.6f);
    primary_range.disparity_px = 42.0f;
    primary_range.disparity_iqr_px = 0.50f;
    primary_range.cluster_points = 35;
    primary_range.roi_width_px = 136;
    primary_range.roi_height_px = 81;
    primary_range.keypoints_in_roi = 120;
    primary_range.valid_points_in_roi = 35;
    primary_range.raw_z_m = 1.5f;
    (void)raw.Publish(std::make_shared<const common::StereoTargetDistance>(
        primary_range));
    std::optional<common::StereoTargetDistance> bound;
    const auto deadline = std::chrono::steady_clock::now() + 800ms;
    while (!bound.has_value() && std::chrono::steady_clock::now() < deadline) {
        auto msg = sub.WaitTakeFor(20ms);
        if (msg.has_value() && (*msg)->valid) {
            bound = **msg;
        }
    }
    ASSERT_TRUE(bound.has_value());
    std::this_thread::sleep_for(20ms);
    binder.Stop();

    auto count_cols = [](const std::string& line) {
        std::size_t count = 1;
        for (char c : line) {
            if (c == ',') {
                ++count;
            }
        }
        return count;
    };
    const std::size_t expected_cols = count_cols(common::kVisualDebugCsvHeader);
    EXPECT_EQ(expected_cols, 28u);
    std::istringstream lines(csv_stream.str());
    std::string line;
    int header_rows = 0;
    int raw_rows = 0;
    int primary_rows = 0;
    int bound_rows = 0;
    while (std::getline(lines, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        EXPECT_EQ(count_cols(line), expected_cols) << line;
        if (line == common::kVisualDebugCsvHeader) {
            ++header_rows;
        } else if (line.find(",raw_range,") != std::string::npos) {
            ++raw_rows;
        } else if (line.find(",primary_status,") != std::string::npos) {
            ++primary_rows;
        } else if (line.find(",bound_select,") != std::string::npos) {
            ++bound_rows;
        }
    }
    EXPECT_EQ(header_rows, 1);
    EXPECT_EQ(raw_rows, 2);
    EXPECT_GE(primary_rows, 1);
    EXPECT_GE(bound_rows, 1);
    EXPECT_NE(csv_stream.str().find("raw_stereo"), std::string::npos);
    EXPECT_NE(csv_stream.str().find("matched_valid"), std::string::npos);
    // 2026-12-28 追加的逐帧测距诊断列：reason、原始 Z、视差/IQR、点数、ROI/关键点、几何门标记。
    EXPECT_NE(csv_stream.str().find(",none,1.500,42.00,0.50,35,136,81,120,35,1"),
              std::string::npos);
}

}  // namespace
}  // namespace drone::perception
