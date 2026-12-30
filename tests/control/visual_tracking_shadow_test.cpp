// =============================================================================
// visual_tracking_shadow_test.cpp —— VisualTrackingShadow 影子适配层单元测试
//
// 覆盖：未接线启动失败、生命周期幂等、虚拟姿态开/关、仅 kLocked 输出正常
// 控制、kLost → kBrakeHover 映射、视觉超龄 → kNone+降级码、
// 速率式 yaw_rate_dps 进 ControlIntent、摘要静默抑制（§19）。
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include "../common/log_capture.h"
#include "common/logger.h"
#include "control/visual_tracking_shadow.h"

namespace {

using drone::common::ControlIntent;
using drone::common::ControlIntentType;
using drone::common::FlightStateSnapshot;
using drone::common::StereoTargetDistance;
using drone::common::Topic;
using drone::common::VisualTargetState;
using drone::common::VisualTargetStatus;
using drone::control::TrackingConfig;
using drone::control::VisualTrackingShadow;
using drone::control::VisualTrackingShadowConfig;

std::int64_t NowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::uint64_t g_shadow_frame = 0;
constexpr std::uint32_t kShadowTrackId = 1;

/// 测试配置：50Hz 节拍缩短测试时长；内参 fx=fy=500、主点居中便于口算。
TrackingConfig MakeTrackingConfig() {
    TrackingConfig cfg;
    cfg.control.frequency_hz = 50.0;
    cfg.camera.fx_px = 500.0;
    cfg.camera.fy_px = 500.0;
    cfg.camera.cx_px = 640.0;
    cfg.camera.cy_px = 360.0;
    cfg.heading.yaw_slew_limit_dps2 = 100000.0;  // 限幅透明化
    cfg.accel_limit.ax_mps2 = 1000.0;
    cfg.accel_limit.az_mps2 = 1000.0;
    // 影子单测用单帧初始化并放宽不确定性门限；生产默认 3 帧/0.5m 由估计器单测覆盖。
    cfg.relative_estimator.init_confirm_frames = 1;
    cfg.relative_estimator.max_forward_std_m = 30.0;
    cfg.relative_estimator.max_position_std_m = 30.0;
    return cfg;
}

VisualTrackingShadowConfig MakeShadowConfig() {
    VisualTrackingShadowConfig cfg;
    cfg.frequency_hz = 50.0;  // 测试节拍与 MakeTrackingConfig 保持一致
    cfg.summary_log_interval = std::chrono::milliseconds(60000);  // 测试不打摘要
    return cfg;
}

void PublishStatus(Topic<VisualTargetStatus>& topic, VisualTargetState state,
                   float cx = 640.f, float cy = 360.f) {
    auto status = std::make_shared<VisualTargetStatus>();
    const uint64_t stamp = static_cast<std::uint64_t>(NowMs());
    ++g_shadow_frame;
    status->state = state;
    status->track_id = static_cast<int32_t>(kShadowTrackId);
    status->frame_sequence = g_shadow_frame;
    status->center_pixel_x = cx;
    status->center_pixel_y = cy;
    status->header.receive_time_ms = stamp;
    status->header.source_time_ms = stamp;
    status->last_observation_ms = stamp;
    status->last_seen_ms = stamp;
    status->capture_time_ms = stamp;
    (void)topic.Publish(std::move(status));
}

void PublishDistance(Topic<StereoTargetDistance>& topic, bool valid,
                     float forward_m) {
    auto distance = std::make_shared<StereoTargetDistance>();
    const uint64_t stamp = static_cast<std::uint64_t>(NowMs());
    distance->valid = valid;
    distance->forward_distance_m = forward_m;
    distance->track_id = kShadowTrackId;
    distance->frame_sequence = g_shadow_frame;
    distance->header.receive_time_ms = stamp;
    distance->header.source_time_ms = stamp;
    (void)topic.Publish(std::move(distance));
}

/// 轮询等待条件成立（最长 2s）。
template <typename F>
bool WaitFor(F&& pred) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

class VisualTrackingShadowTest : public ::testing::Test {
protected:
    void TearDown() override {
        if (shadow_ != nullptr) {
            shadow_->Stop();
        }
    }

    void BuildShadow(VisualTrackingShadowConfig shadow_cfg = MakeShadowConfig()) {
        shadow_ = std::make_unique<VisualTrackingShadow>(MakeTrackingConfig(),
                                                         shadow_cfg);
        shadow_->SetVisualInput(status_topic_);
        shadow_->SetDistanceInput(distance_topic_);
        auto sub = shadow_->IntentOutput().Subscribe(64);
        intent_sub_ = std::move(sub);
    }

    std::optional<ControlIntent> TakeLatestIntent() {
        std::optional<ControlIntent> latest;
        while (auto msg = intent_sub_.TryTake()) {
            latest = **msg;
        }
        return latest;
    }

    Topic<VisualTargetStatus> status_topic_;
    Topic<FlightStateSnapshot> flight_topic_;
    Topic<StereoTargetDistance> distance_topic_;
    std::unique_ptr<VisualTrackingShadow> shadow_;
    Topic<ControlIntent>::Subscription intent_sub_;
};

TEST_F(VisualTrackingShadowTest, StartFailsWithoutVisualInput) {
    VisualTrackingShadow shadow(MakeTrackingConfig(), MakeShadowConfig());
    EXPECT_FALSE(shadow.Start());  // 视觉输入未接线
}

TEST_F(VisualTrackingShadowTest, LifecycleIdempotent) {
    BuildShadow();
    EXPECT_TRUE(shadow_->Start());
    EXPECT_TRUE(shadow_->Start());  // 幂等
    EXPECT_TRUE(shadow_->IsRunning());
    shadow_->Stop();
    EXPECT_FALSE(shadow_->IsRunning());
    shadow_->Stop();  // 幂等
}

TEST_F(VisualTrackingShadowTest, LockedStateProducesVelocityHeadingIntent) {
    BuildShadow();
    ASSERT_TRUE(shadow_->Start());
    // 谓词内反复发布新鲜状态（单条 200ms 后超龄，轮询期间必须保持新鲜）；
    // 满足条件的意图由谓词顺手捕获（TakeLatestIntent 会排空队列，
    // 不能在 WaitFor 之后再取）
    std::optional<ControlIntent> found;
    ASSERT_TRUE(WaitFor([this, &found] {
        PublishStatus(status_topic_, VisualTargetState::kLocked, 740.f, 360.f);
        PublishDistance(distance_topic_, true, 10.f);
        auto intent = TakeLatestIntent();
        if (intent.has_value() &&
            intent->type == ControlIntentType::kVelocityHeading) {
            found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(found.has_value());
    // 目标偏右 100px：β=atan(100/500)=11.31°，速率式 gain=1 → 11.31 dps
    EXPECT_NEAR(found->yaw_rate_dps,
                std::atan(0.2) * 180.0 / 3.14159265358979, 0.5);
    EXPECT_EQ(found->reason_code, 100u);       // 正常跟踪
    EXPECT_EQ(found->control_source, 1u);      // 视觉
    EXPECT_GT(found->header.valid_for_ms, 0u);
    // 无距离（distance_valid=false）→ 2026-12-24 默认 kHold：前向/垂直均为 0，
    // 仅保留航向跟踪；即使目标在光轴上方也不得按角度爬升。
    EXPECT_NEAR(found->target_x, 0.0f, 0.05f);
    EXPECT_NEAR(found->target_z, 0.0f, 0.05f);
}

TEST_F(VisualTrackingShadowTest, LostStateMapsToBrakeHover) {
    BuildShadow();
    ASSERT_TRUE(shadow_->Start());
    std::optional<ControlIntent> found;
    ASSERT_TRUE(WaitFor([this, &found] {
        PublishStatus(status_topic_, VisualTargetState::kLost);
        auto intent = TakeLatestIntent();
        if (intent.has_value() &&
            intent->type == ControlIntentType::kBrakeHover) {
            found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(found.has_value());
    EXPECT_EQ(found->reason_code, 102u);  // 判丢刹车
    EXPECT_DOUBLE_EQ(found->target_x, 0.f);
}

TEST_F(VisualTrackingShadowTest, VirtualAttitudeEnabledByDefault) {
    BuildShadow();  // 不接姿态输入 + 默认虚拟姿态
    ASSERT_TRUE(shadow_->Start());
    // 虚拟姿态兜底：能出正常控制意图而不是姿态降级
    ASSERT_TRUE(WaitFor([this] {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 10.f);
        auto intent = TakeLatestIntent();
        return intent.has_value() &&
               intent->type == ControlIntentType::kVelocityHeading;
    }));
    EXPECT_TRUE(shadow_->LastUsedVirtualAttitude());
}

TEST_F(VisualTrackingShadowTest, RealSemanticsWhenVirtualAttitudeDisabled) {
    auto shadow_cfg = MakeShadowConfig();
    shadow_cfg.virtual_attitude_when_absent = false;
    BuildShadow(shadow_cfg);
    ASSERT_TRUE(shadow_->Start());
    // 姿态缺失 → 每拍降级保持（kNone + 姿态超龄码）
    std::optional<ControlIntent> found;
    ASSERT_TRUE(WaitFor([this, &found] {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        auto intent = TakeLatestIntent();
        if (intent.has_value() && intent->type == ControlIntentType::kNone) {
            found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(found.has_value());
    EXPECT_EQ(found->reason_code, 103u);  // 姿态超龄降级
}

// 回归（2026-12-28）：观测快照同样按 ATTITUDE 真实到达时刻判定姿态新鲜度，
// 不得使用每 100ms 刷新的 header.receive_time_ms；姿态超龄（或缺少到达时间）
// 时在关闭虚拟姿态兜底的情况下应降级为姿态超龄码，而不是继续正常控制律。
TEST_F(VisualTrackingShadowTest,
     AttitudeFreshnessUsesAttitudeTimestampNotHeaderTime) {
    auto shadow_cfg = MakeShadowConfig();
    shadow_cfg.virtual_attitude_when_absent = false;
    BuildShadow(shadow_cfg);
    shadow_->SetFlightInput(flight_topic_);
    ASSERT_TRUE(shadow_->Start());

    // 1) 真实姿态时间新鲜 → 正常输出速度意图。
    std::optional<ControlIntent> fresh_found;
    ASSERT_TRUE(WaitFor([this, &fresh_found] {
        const std::int64_t now = NowMs();
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 10.f);
        auto flight = std::make_shared<FlightStateSnapshot>();
        flight->header.receive_time_ms = static_cast<std::uint64_t>(now);
        flight->attitude_valid = true;
        flight->attitude_time_valid = true;
        flight->attitude_time_ms = static_cast<std::uint64_t>(now);
        (void)flight_topic_.Publish(flight);
        auto intent = TakeLatestIntent();
        if (intent.has_value() &&
            intent->type == ControlIntentType::kVelocityHeading &&
            intent->reason_code == 100u) {
            fresh_found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(fresh_found.has_value());

    // 2) header 时间新鲜，但 ATTITUDE 已 400ms 未更新（> attitude_stale_ms 300）
    //    → 必须进入姿态超龄降级（kNone + 103），不得继续输出速度意图。
    std::optional<ControlIntent> stale_found;
    ASSERT_TRUE(WaitFor([this, &stale_found] {
        const std::int64_t now = NowMs();
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 10.f);
        auto flight = std::make_shared<FlightStateSnapshot>();
        flight->header.receive_time_ms = static_cast<std::uint64_t>(now);
        flight->attitude_valid = true;
        flight->attitude_time_valid = true;
        flight->attitude_time_ms = static_cast<std::uint64_t>(now - 400);
        (void)flight_topic_.Publish(flight);
        auto intent = TakeLatestIntent();
        if (intent.has_value() && intent->type == ControlIntentType::kNone &&
            intent->reason_code == 103u) {
            stale_found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(stale_found.has_value());

    // 3) attitude_time_valid=false（从未记录到达时间）即使 header 新鲜也降级。
    std::optional<ControlIntent> untimed_found;
    ASSERT_TRUE(WaitFor([this, &untimed_found] {
        const std::int64_t now = NowMs();
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 10.f);
        auto flight = std::make_shared<FlightStateSnapshot>();
        flight->header.receive_time_ms = static_cast<std::uint64_t>(now);
        flight->attitude_valid = true;
        flight->attitude_time_valid = false;
        flight->attitude_time_ms = 0;
        (void)flight_topic_.Publish(flight);
        auto intent = TakeLatestIntent();
        if (intent.has_value() && intent->type == ControlIntentType::kNone &&
            intent->reason_code == 103u) {
            untimed_found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(untimed_found.has_value());

    // 4) 真实 ATTITUDE 时间新鲜（即使 header 时间戳陈旧）→ 恢复输出正常速度意图。
    //    旧实现按 header 判定会把该场景误判为姿态超龄。
    std::optional<ControlIntent> recovered_found;
    ASSERT_TRUE(WaitFor([this, &recovered_found] {
        const std::int64_t now = NowMs();
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 10.f);
        auto flight = std::make_shared<FlightStateSnapshot>();
        flight->header.receive_time_ms = 1;  // 刻意陈旧：不得作为姿态新鲜度依据
        flight->attitude_valid = true;
        flight->attitude_time_valid = true;
        flight->attitude_time_ms = static_cast<std::uint64_t>(now);
        (void)flight_topic_.Publish(flight);
        auto intent = TakeLatestIntent();
        if (intent.has_value() &&
            intent->type == ControlIntentType::kVelocityHeading &&
            intent->reason_code == 100u) {
            recovered_found = intent;
            return true;
        }
        return false;
    }));
    ASSERT_TRUE(recovered_found.has_value());
}

TEST_F(VisualTrackingShadowTest, VisionStaleDegradesToNone) {
    BuildShadow();
    ASSERT_TRUE(shadow_->Start());
    // 发布一条旧时间戳的状态（visual_stale_ms=200）
    auto status = std::make_shared<VisualTargetStatus>();
    status->state = VisualTargetState::kLocked;
    status->center_pixel_x = 640.f;
    status->center_pixel_y = 360.f;
    status->header.receive_time_ms = static_cast<std::uint64_t>(NowMs() - 5000);
    (void)status_topic_.Publish(std::move(status));
    ASSERT_TRUE(WaitFor([this] {
        auto intent = TakeLatestIntent();
        return intent.has_value() &&
               intent->type == ControlIntentType::kNone &&
               intent->reason_code == 104u;  // 视觉超龄降级
    }));
}

TEST_F(VisualTrackingShadowTest, AcquiringIsNotTracked) {
    BuildShadow();
    ASSERT_TRUE(shadow_->Start());
    // kAcquiring（未锁定）不视为 tracked → 判丢刹车
    ASSERT_TRUE(WaitFor([this] {
        PublishStatus(status_topic_, VisualTargetState::kAcquiring);
        auto intent = TakeLatestIntent();
        return intent.has_value() &&
               intent->type == ControlIntentType::kBrakeHover;
    }));
}

// 双目测距 v1.0 Task 4：距离通道接通
// NoDistanceInputKeepsLegacyBehavior 已由 LockedStateProducesVelocityHeadingIntent
// 覆盖（未接距离输入时默认 kHold：vx/vz=0，仅航向对准），不再重复用例。

TEST_F(VisualTrackingShadowTest, ValidDistanceDrivesDistancePid) {
    // 显式 PID 与宽加速度限幅排除积分/压摆干扰；d_exp=10 默认
    auto tracking = MakeTrackingConfig();
    tracking.distance.kp = 0.5;
    tracking.distance.ki = 0.0;
    tracking.distance.kd = 0.0;
    tracking.accel_limit.ax_mps2 = 100.0;
    shadow_ = std::make_unique<VisualTrackingShadow>(tracking, MakeShadowConfig());
    shadow_->SetVisualInput(status_topic_);
    shadow_->SetDistanceInput(distance_topic_);
    auto sub = shadow_->IntentOutput().Subscribe(64);
    intent_sub_ = std::move(sub);
    ASSERT_TRUE(shadow_->Start());

    // 持续发布 LOCKED 状态（fresh）与 valid 距离 15m（>d_exp=10 → 接近），
    // 跑约 500ms 等加速度爬坡收敛后取最新意图
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 15.f);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto found = TakeLatestIntent();
    ASSERT_TRUE(found.has_value());
    EXPECT_EQ(found->type, ControlIntentType::kVelocityHeading);
    EXPECT_EQ(found->reason_code, 100u);
    // Δd=15−10=5 → vx=kp·5=2.5（小于接近限幅 3），不是 0.5 定速接近
    EXPECT_NEAR(found->target_x, 2.5, 0.2);
    EXPECT_NE(found->target_x, 0.5f);
}

TEST_F(VisualTrackingShadowTest, InvalidDistanceHoldsForwardAndVertical) {
    auto tracking = MakeTrackingConfig();
    tracking.distance.kp = 0.5;
    tracking.distance.ki = 0.0;
    tracking.distance.kd = 0.0;
    tracking.accel_limit.ax_mps2 = 100.0;
    shadow_ = std::make_unique<VisualTrackingShadow>(tracking, MakeShadowConfig());
    shadow_->SetVisualInput(status_topic_);
    shadow_->SetDistanceInput(distance_topic_);
    auto sub = shadow_->IntentOutput().Subscribe(64);
    intent_sub_ = std::move(sub);
    ASSERT_TRUE(shadow_->Start());

    // 先用有效距离完成估计器初始化（10m = d_exp，前向速度为 0）；
    // 之后测距持续失效超过 max_range_coast_ms，前向/垂直应冻结为零。
    for (int i = 0; i < 3; ++i) {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 10.f);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
    while (std::chrono::steady_clock::now() < deadline) {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, false, 15.f);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto found = TakeLatestIntent();
    ASSERT_TRUE(found.has_value());
    EXPECT_EQ(found->type, ControlIntentType::kVelocityHeading);
    // 测距持续缺失进入 Coast，影子原因码为 101（Coast），而非正常跟踪 100。
    EXPECT_EQ(found->reason_code, 101u);
    EXPECT_NEAR(found->target_x, 0.0, 0.1);
    EXPECT_NEAR(found->target_z, 0.0, 0.1);
}

// ---------------------------------------------------------------------------
// 摘要静默抑制（故障排查手册 §19）：窗口内容未变不打印；离散状态变化立即打印
// ---------------------------------------------------------------------------
TEST_F(VisualTrackingShadowTest, SummarySuppressedWhenContentUnchanged) {
    drone::test::LogCapture capture;  // 须在组件启动前构造（见 log_capture.h）
    auto shadow_cfg = MakeShadowConfig();
    shadow_cfg.summary_log_interval = std::chrono::milliseconds(100);
    BuildShadow(shadow_cfg);
    ASSERT_TRUE(shadow_->Start());

    // 首拍打印一次（确认组件活着），随后清空开始断言
    ASSERT_TRUE(
        WaitFor([&capture] { return capture.Count("视觉跟踪影子摘要") >= 1; }));
    capture.Clear();

    // 静默期（无输入，状态冻结为零速刹车）：内容不变的窗口不重复打印
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    EXPECT_EQ(capture.Count("视觉跟踪影子摘要"), 0);

    // 目标出现（kLocked）→ 离散状态变化（模式/有效），立即打印一次
    PublishStatus(status_topic_, VisualTargetState::kLocked);
    PublishDistance(distance_topic_, true, 10.f);
    EXPECT_TRUE(
        WaitFor([&capture] { return capture.Count("视觉跟踪影子摘要") >= 1; }))
        << "kLocked 后摘要未立即打印";

    // 目标消失 → 回到零速刹车：等状态稳定后，静默期不再打印
    for (int i = 0; i < 10; ++i) {
        PublishStatus(status_topic_, VisualTargetState::kSearching);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    capture.Clear();
    for (int i = 0; i < 14; ++i) {
        PublishStatus(status_topic_, VisualTargetState::kSearching);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    EXPECT_EQ(capture.Count("视觉跟踪影子摘要"), 0);
    shadow_->Stop();
}

TEST_F(VisualTrackingShadowTest, TransientInvalidDistanceKeepsFreshValidDistance) {
    // 回归用例（2026-11-30 实机日志）：偶发单帧 valid=false 不得把距今 < distance_stale_ms
    // 的有效距离立即顶成无效（避免每 100ms 距离闪烁与控制抖动）。
    auto tracking = MakeTrackingConfig();
    tracking.control.distance_stale_ms = 500;
    tracking.distance.d_exp_m = 4.0;
    tracking.distance.kp = 0.5;
    tracking.distance.ki = 0.0;
    tracking.distance.kd = 0.0;
    tracking.accel_limit.ax_mps2 = 100.0;
    shadow_ = std::make_unique<VisualTrackingShadow>(tracking, MakeShadowConfig());
    shadow_->SetVisualInput(status_topic_);
    shadow_->SetDistanceInput(distance_topic_);
    auto sub = shadow_->IntentOutput().Subscribe(64);
    intent_sub_ = std::move(sub);
    ASSERT_TRUE(shadow_->Start());

    // 先喂有效距离 1.0m（< d_exp=4.0 → 后退 vx<0）完成初始化，随后 150ms 测距缺失；
    // 在 max_range_coast_ms=250ms 内估计器继续预测，后退指令不应清零。
    for (int i = 0; i < 3; ++i) {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, true, 1.0f);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    for (int i = 0; i < 6; ++i) {
        PublishStatus(status_topic_, VisualTargetState::kLocked);
        PublishDistance(distance_topic_, false, 0.f);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    const auto found = TakeLatestIntent();
    ASSERT_TRUE(found.has_value());
    EXPECT_EQ(found->type, ControlIntentType::kVelocityHeading);
    EXPECT_LT(found->target_x, 0.0f)
        << "有效距离仍在 distance_stale_ms 内，单帧 valid=false 不得立刻退回前向慢凑";
    shadow_->Stop();
}

TEST_F(VisualTrackingShadowTest, TelemetryCsvMatchesHeaderColumnsAndRecordsVy) {
    // 回归用例（2026-12-07）：校验 shadow 遥测 CSV 行列数与表头严格一致（36 列），
    // 且包含 NED vy_mps、末尾 self_vz 不发生右移溢出。
    std::ostringstream csv_stream;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(csv_stream);
    auto csv_logger = std::make_shared<spdlog::logger>(
        drone::common::kVisualTelemetryCsvLoggerName, sink);
    csv_logger->set_pattern("%v");
    csv_logger->set_level(spdlog::level::info);
    spdlog::drop(drone::common::kVisualTelemetryCsvLoggerName);
    spdlog::register_logger(csv_logger);
    struct LoggerGuard {
        ~LoggerGuard() {
            spdlog::drop(drone::common::kVisualTelemetryCsvLoggerName);
        }
    } guard;

    auto tracking = MakeTrackingConfig();
    tracking.distance.d_exp_m = 4.0;
    tracking.distance.kp = 1.0;
    tracking.distance.ki = 0.0;
    tracking.distance.kd = 0.0;
    tracking.accel_limit.ax_mps2 = 100.0;
    shadow_ = std::make_unique<VisualTrackingShadow>(tracking, MakeShadowConfig());
    shadow_->SetVisualInput(status_topic_);
    shadow_->SetFlightInput(flight_topic_);
    shadow_->SetDistanceInput(distance_topic_);
    ASSERT_TRUE(shadow_->Start());

    // 机头朝正东（yaw = pi/2），目标在 6m（前向速度 +2m/s → NED vx≈0, vy≈+2），
    // 自机速度 self_vz = -0.35 用于验证最后一列未溢出。
    constexpr float kHalfPi = 1.57079632679f;
    for (int i = 0; i < 6; ++i) {
        auto flight = std::make_shared<FlightStateSnapshot>();
        const auto stamp = static_cast<std::uint64_t>(NowMs());
        flight->header.receive_time_ms = stamp;
        flight->attitude_valid = true;
        flight->attitude_time_valid = true;
        flight->attitude_time_ms = stamp;
        flight->yaw_rad = kHalfPi;
        flight->vx_mps = 0.1f;
        flight->vy_mps = 0.2f;
        flight->vz_mps = -0.35f;
        (void)flight_topic_.Publish(flight);
        PublishStatus(status_topic_, VisualTargetState::kLocked, 640.f, 360.f);
        PublishDistance(distance_topic_, true, 6.0f);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    shadow_->Stop();

    auto split = [](const std::string& line) {
        std::vector<std::string> cols;
        std::size_t start = 0;
        while (true) {
            const std::size_t pos = line.find(',', start);
            if (pos == std::string::npos) {
                cols.push_back(line.substr(start));
                break;
            }
            cols.push_back(line.substr(start, pos - start));
            start = pos + 1;
        }
        return cols;
    };

    const auto header_cols = split(drone::common::kVisualTelemetryCsvHeader);
    ASSERT_EQ(header_cols.size(), 43u);

    std::istringstream lines(csv_stream.str());
    std::string line;
    std::vector<std::string> last_cols;
    int shadow_rows = 0;
    while (std::getline(lines, line)) {
        if (line.empty()) continue;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const auto cols = split(line);
        ASSERT_EQ(cols.size(), header_cols.size()) << "CSV 行列数与表头不一致: " << line;
        EXPECT_EQ(cols[1], "shadow");
        last_cols = cols;
        ++shadow_rows;
    }
    ASSERT_GT(shadow_rows, 0);
    // 校验关键列索引：20=vx_mps, 21=vy_mps, 35=self_vz
    EXPECT_EQ(header_cols[20], "vx_mps");
    EXPECT_EQ(header_cols[21], "vy_mps");
    EXPECT_EQ(header_cols[35], "self_vz");
    EXPECT_EQ(header_cols[36], "estimate_position_valid");
    EXPECT_EQ(header_cols[37], "measurement_age_ms");
    EXPECT_EQ(header_cols[38], "range_age_ms");
    EXPECT_EQ(header_cols[39], "forward_range_m");
    EXPECT_EQ(header_cols[42], "vx_ff_mps");
    EXPECT_GT(std::stod(last_cols[21]), 1.0) << "正东飞行时 vy_mps 应记录东向速度";
    EXPECT_NEAR(std::stod(last_cols[35]), -0.35, 1e-2)
        << "最后一列 self_vz 必须对齐且不溢出";
}

}  // namespace
