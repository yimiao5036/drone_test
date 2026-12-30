#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include "../common/log_capture.h"
#include "common/topic.h"
#include "common/types.h"
#include "perception/geodetic_converter.h"
#include "perception/linear_target_kalman_filter.h"
#include "perception/target_estimator.h"

namespace drone::perception {
namespace {

uint64_t NowMs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

template <typename Predicate>
bool WaitUntil(Predicate&& predicate, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return predicate();
}

common::FlightStateSnapshot MakeHome() {
    common::FlightStateSnapshot state;
    state.home_valid = true;
    state.home_lat_1e7 = 300000000;
    state.home_lon_1e7 = 1200000000;
    state.home_altitude_mm = 100000;
    // 转换基准：EKF 投影参考锚点（方案 C，2026-10-16）——默认与 Home 同点，
    // 使既有用例的换算期望保持不变；基准差异另见专用用例。
    state.ned_ref_valid = true;
    state.ned_ref_lat_1e7 = 300000000;
    state.ned_ref_lon_1e7 = 1200000000;
    state.ned_ref_alt_mm = 100000;
    state.ned_ref_received_count = 1;
    state.header.receive_time_ms = NowMs();
    return state;
}

common::GroundStationTarget MakeTarget(uint32_t sequence = 1) {
    common::GroundStationTarget target;
    target.header.sequence = sequence;
    target.header.receive_time_ms = NowMs();
    target.header.valid_for_ms = 1000;
    target.ground_station_boot_id = 7;
    target.update_seq = sequence;
    target.target_id = 42;
    target.latitude_1e7 = 300010000;   // 约向北111米
    target.longitude_1e7 = 1200000000;
    target.altitude_mm = 120000;
    target.alt_reference = 1;
    target.horizontal_accuracy_m = 2.0F;
    target.vertical_accuracy_m = 3.0F;
    target.validity_flags = (1U << 0U) | (1U << 1U) | (1U << 2U) |
                            (1U << 5U) | (1U << 6U);
    target.velocity_north_mps = 4.0F;
    target.velocity_east_mps = -1.0F;
    return target;
}

TEST(GeodeticConverterTest, SameCoordinateIsOrigin) {
    const GeodeticCoordinate origin{30.0, 120.0, 100.0};
    const auto ned = GeodeticToLocalNed(origin, origin);
    ASSERT_TRUE(ned.has_value());
    EXPECT_NEAR(ned->north_m, 0.0, 1e-9);
    EXPECT_NEAR(ned->east_m, 0.0, 1e-9);
    EXPECT_NEAR(ned->down_m, 0.0, 1e-9);
}

TEST(GeodeticConverterTest, ConvertsNorthEastAndDownSigns) {
    const auto ned = GeodeticToLocalNed(
        GeodeticCoordinate{30.0, 120.0, 100.0},
        GeodeticCoordinate{30.001, 120.001, 120.0});
    ASSERT_TRUE(ned.has_value());
    EXPECT_GT(ned->north_m, 110.0);
    EXPECT_LT(ned->north_m, 112.0);
    EXPECT_GT(ned->east_m, 95.0);
    EXPECT_LT(ned->east_m, 97.5);
    EXPECT_NEAR(ned->down_m, -20.0, 1e-9);
}

TEST(GeodeticConverterTest, RejectsInvalidLatitude) {
    EXPECT_FALSE(GeodeticToLocalNed(
        GeodeticCoordinate{91.0, 120.0, 0.0},
        GeodeticCoordinate{30.0, 120.0, 0.0}).has_value());
}

TEST(LinearTargetKalmanFilterTest, InitializesAndPredictsVelocity) {
    LinearTargetKalmanFilter filter;
    LinearTargetMeasurement measurement;
    measurement.north_m = 10.0;
    measurement.east_m = 20.0;
    measurement.horizontal_position_std_m = 2.0;
    measurement.velocity_north_valid = true;
    measurement.velocity_east_valid = true;
    measurement.velocity_north_mps = 3.0;
    measurement.velocity_east_mps = -2.0;

    ASSERT_TRUE(filter.Initialize(measurement));
    ASSERT_TRUE(filter.Predict(2.0));
    const auto state = filter.State();
    EXPECT_TRUE(state.horizontal_valid);
    EXPECT_FALSE(state.vertical_valid);
    EXPECT_NEAR(state.north_m, 16.0, 1e-9);
    EXPECT_NEAR(state.east_m, 16.0, 1e-9);
}

TEST(LinearTargetKalmanFilterTest, WithoutExplicitVelocityDropsVelocityFlagsOnly) {
    // 方案 A：显式速度位只走前馈，不进卡尔曼；去掉速度位后位置与有效位必须原样保留。
    LinearTargetMeasurement measurement;
    measurement.north_m = 12.5;
    measurement.east_m = -3.5;
    measurement.down_m = -20.0;
    measurement.down_valid = true;
    measurement.horizontal_position_std_m = 2.0;
    measurement.vertical_position_std_m = 3.0;
    measurement.velocity_north_mps = 4.0;
    measurement.velocity_east_mps = -1.0;
    measurement.velocity_down_mps = 0.5;
    measurement.velocity_north_valid = true;
    measurement.velocity_east_valid = true;
    measurement.velocity_down_valid = true;

    const auto position_only = WithoutExplicitVelocity(measurement);
    EXPECT_FALSE(position_only.velocity_north_valid);
    EXPECT_FALSE(position_only.velocity_east_valid);
    EXPECT_FALSE(position_only.velocity_down_valid);
    EXPECT_DOUBLE_EQ(position_only.north_m, measurement.north_m);
    EXPECT_DOUBLE_EQ(position_only.east_m, measurement.east_m);
    EXPECT_DOUBLE_EQ(position_only.down_m, measurement.down_m);
    EXPECT_TRUE(position_only.down_valid);
    EXPECT_DOUBLE_EQ(position_only.horizontal_position_std_m, 2.0);
    EXPECT_DOUBLE_EQ(position_only.vertical_position_std_m, 3.0);
    // 原量测不被修改（前馈链路还要用）。
    EXPECT_TRUE(measurement.velocity_north_valid);
    EXPECT_DOUBLE_EQ(measurement.velocity_north_mps, 4.0);
}

TEST(LinearTargetKalmanFilterTest, ExplicitVelocityIsNotFedIntoFilter) {
    // 同样两帧位置、不同显式速度：滤波结果必须一致（速度不参与滤波）。
    const auto run = [](double velocity_north) {
        LinearTargetKalmanFilter filter;
        LinearTargetMeasurement first;
        first.north_m = 0.0;
        first.horizontal_position_std_m = 1.0;
        EXPECT_TRUE(filter.Initialize(WithoutExplicitVelocity(first)));
        LinearTargetMeasurement second;
        second.north_m = 10.0;
        second.horizontal_position_std_m = 1.0;
        second.velocity_north_mps = velocity_north;
        second.velocity_north_valid = true;
        EXPECT_TRUE(filter.Predict(1.0));
        EXPECT_TRUE(filter.Update(WithoutExplicitVelocity(second)));
        return filter.State();
    };
    const auto zero_velocity = run(0.0);
    const auto fast_velocity = run(50.0);
    EXPECT_NEAR(zero_velocity.north_m, fast_velocity.north_m, 1e-9);
    EXPECT_NEAR(zero_velocity.velocity_north_mps, fast_velocity.velocity_north_mps,
                1e-9);
}

TEST(LinearTargetKalmanFilterTest, LaterAltitudeObservationInitializesVerticalAxis) {
    LinearTargetKalmanFilter filter;
    LinearTargetMeasurement first;
    first.horizontal_position_std_m = 1.0;
    ASSERT_TRUE(filter.Initialize(first));
    EXPECT_FALSE(filter.State().vertical_valid);

    LinearTargetMeasurement second = first;
    second.down_valid = true;
    second.down_m = -30.0;
    second.vertical_position_std_m = 2.0;
    ASSERT_TRUE(filter.Update(second));
    EXPECT_TRUE(filter.State().vertical_valid);
    EXPECT_NEAR(filter.State().down_m, -30.0, 1e-9);
}

TEST(LinearTargetKalmanFilterTest, PositionUpdatesInferVelocity) {
    LinearTargetKalmanFilter filter;
    LinearTargetMeasurement first;
    first.horizontal_position_std_m = 1.0;
    ASSERT_TRUE(filter.Initialize(first));
    ASSERT_TRUE(filter.Predict(1.0));

    LinearTargetMeasurement second = first;
    second.north_m = 10.0;
    ASSERT_TRUE(filter.Update(second));
    const auto state = filter.State();
    EXPECT_GT(state.north_m, 9.0);
    EXPECT_GT(state.velocity_north_mps, 5.0);
}

TEST(LinearTargetKalmanFilterTest, RejectsInvalidPredictionStep) {
    LinearTargetKalmanFilter filter;
    LinearTargetMeasurement measurement;
    measurement.horizontal_position_std_m = 1.0;
    ASSERT_TRUE(filter.Initialize(measurement));
    EXPECT_FALSE(filter.Predict(-0.1));
    EXPECT_FALSE(filter.Predict(10.1));
    EXPECT_FALSE(filter.Predict(std::numeric_limits<double>::quiet_NaN()));
}

TEST(TargetEstimatorTest, RequiresBothInputsBeforeStart) {
    TargetEstimator estimator;
    EXPECT_FALSE(estimator.Start());
    EXPECT_FALSE(estimator.IsRunning());
    EXPECT_EQ(estimator.ErrorCount(), 1U);
}

TEST(TargetEstimatorTest, PublishesGroundTargetAsLocalNedShadowState) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    auto output = estimator.EstimatedOutput().Subscribe(8);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(MakeTarget())).accepted);

    std::optional<std::shared_ptr<const common::TargetState>> received;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
        received = output.WaitTakeFor(std::chrono::milliseconds(30));
        if (received.has_value() && (*received)->valid) {
            break;
        }
    }
    estimator.Stop();

    ASSERT_TRUE(received.has_value());
    const auto& state = **received;
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(state.header.frame_id, 3U);
    EXPECT_EQ(state.target_id, 42U);
    EXPECT_GT(state.pos_x_m, 110.0F);
    EXPECT_LT(state.pos_x_m, 112.0F);
    EXPECT_NEAR(state.pos_y_m, 0.0F, 0.2F);
    EXPECT_NEAR(state.pos_z_m, -20.0F, 0.1F);
    EXPECT_NEAR(state.vel_x_mps, 4.0F, 0.1F);
    EXPECT_NEAR(state.vel_y_mps, -1.0F, 0.1F);
    // 地面站 N/E 速度位有效：立即可用，不受 KF 更新次数门限约束。
    EXPECT_EQ(state.velocity_valid_mask,
              static_cast<uint8_t>(common::kVelocityValidNorth |
                                   common::kVelocityValidEast));
    EXPECT_EQ(estimator.UpdateCount(), 1U);
}

TEST(TargetEstimatorTest, MissingAltitudePublishesHorizontalStateWithNanVertical) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    auto output = estimator.EstimatedOutput().Subscribe(4);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget();
    target.validity_flags &= ~(1U << 0U);
    target.alt_reference = 0;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);

    const auto received = output.WaitTakeFor(std::chrono::milliseconds(500));
    estimator.Stop();
    ASSERT_TRUE(received.has_value());
    EXPECT_TRUE((*received)->valid);
    EXPECT_TRUE(std::isnan((*received)->pos_z_m));
    EXPECT_TRUE(std::isnan((*received)->vel_z_mps));
    // 水平速度位可用；垂直轴无效 → D 位清零（逐轴独立）。
    EXPECT_EQ((*received)->velocity_valid_mask,
              static_cast<uint8_t>(common::kVelocityValidNorth |
                                   common::kVelocityValidEast));
}

TEST(TargetEstimatorTest, RejectsAlreadyExpiredGroundTarget) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    auto output = estimator.EstimatedOutput().Subscribe(4);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget();
    target.header.receive_time_ms = NowMs() - 100;
    target.header.valid_for_ms = 50;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);

    EXPECT_FALSE(output.WaitTakeFor(std::chrono::milliseconds(100)).has_value());
    estimator.Stop();
    EXPECT_EQ(estimator.UpdateCount(), 0U);
    EXPECT_EQ(estimator.ErrorCount(), 1U);
}

TEST(TargetEstimatorTest, PublishesOneInvalidStateWhenTargetExpires) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    auto output = estimator.EstimatedOutput().Subscribe(16);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget();
    target.header.valid_for_ms = 80;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);

    bool saw_valid = false;
    bool saw_invalid = false;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto item = output.WaitTakeFor(std::chrono::milliseconds(30));
        if (!item.has_value()) {
            continue;
        }
        saw_valid = saw_valid || (*item)->valid;
        saw_invalid = saw_invalid || !(*item)->valid;
        if (!(*item)->valid) {
            // 过期快照不得携带可用的速度前馈位。
            EXPECT_EQ((*item)->velocity_valid_mask, 0U);
        }
        if (saw_valid && saw_invalid) {
            break;
        }
    }
    estimator.Stop();
    EXPECT_TRUE(saw_valid);
    EXPECT_TRUE(saw_invalid);
}

TEST(TargetEstimatorTest, TargetIdChangeReinitializesFilter) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    auto output = estimator.EstimatedOutput().Subscribe(8);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(MakeTarget(1))).accepted);
    ASSERT_TRUE(output.WaitTakeFor(std::chrono::milliseconds(500)).has_value());

    auto second = MakeTarget(2);
    second.target_id = 99;
    second.latitude_1e7 = 300020000;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(second)).accepted);

    std::shared_ptr<const common::TargetState> latest;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto item = output.WaitTakeFor(std::chrono::milliseconds(30));
        if (item.has_value() && (*item)->target_id == 99U) {
            latest = *item;
            break;
        }
    }
    estimator.Stop();
    ASSERT_NE(latest, nullptr);
    EXPECT_GT(latest->pos_x_m, 220.0F);
    EXPECT_LT(latest->pos_x_m, 223.5F);
    EXPECT_EQ(estimator.UpdateCount(), 2U);
}

// 回归（B）：地面站会话失效事件必须先于普通目标校验处理；发布后立即 valid=false
// 且不计目标更新/错误，同 target_id 的新会话目标必须从新滤波器开始，不混旧状态。
TEST(TargetEstimatorTest, SessionResetInvalidatesImmediatelyAndFreshSessionStartsNewFilter) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    auto output = estimator.EstimatedOutput().Subscribe(16);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto old_target = MakeTarget(1);
    old_target.ground_station_boot_id = 7;
    old_target.target_id = 42;
    old_target.latitude_1e7 = 300010000;  // 约向北 111m
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(old_target)).accepted);
    ASSERT_TRUE(WaitUntil([&] {
        return estimator.UpdateCount() == 1U && estimator.LastState().valid;
    }, std::chrono::milliseconds(500)));
    EXPECT_GT(estimator.LastState().pos_x_m, 105.0F);
    // 清掉旧目标的有效周期快照，便于断言会话失效事件发布的失效快照。
    while (output.TryTake()) {
    }

    // 会话失效事件：故意给非零 target_id/valid_for，验证实现先看 session_reset，
    // 不会把它当作普通目标校验、更新或计入错误/更新计数。
    common::GroundStationTarget reset;
    reset.session_reset = true;
    reset.ground_station_boot_id = 8;
    reset.target_id = 42;
    reset.update_seq = 1;
    reset.header.receive_time_ms = NowMs();
    reset.header.valid_for_ms = 1000;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(reset)).accepted);
    ASSERT_TRUE(WaitUntil([&] { return !estimator.LastState().valid; },
                          std::chrono::milliseconds(500)))
        << "收到 session_reset 后目标状态必须立即 valid=false";
    EXPECT_EQ(estimator.UpdateCount(), 1U);
    EXPECT_EQ(estimator.ErrorCount(), 0U);
    std::shared_ptr<const common::TargetState> invalid_message;
    const auto invalid_deadline = std::chrono::steady_clock::now() +
                                  std::chrono::milliseconds(300);
    while (std::chrono::steady_clock::now() < invalid_deadline) {
        auto item = output.WaitTakeFor(std::chrono::milliseconds(30));
        if (item.has_value() && !(*item)->valid && (*item)->target_id == 0U) {
            invalid_message = *item;
            break;
        }
    }
    ASSERT_NE(invalid_message, nullptr)
        << "会话失效必须立即发布一条 valid=false 快照";

    // 重同步后的新会话：同 target_id、新 boot、seq 从 1 开始，必须从新滤波器开始。
    auto fresh = MakeTarget(1);
    fresh.ground_station_boot_id = 8;
    fresh.update_seq = 1;
    fresh.target_id = 42;
    fresh.latitude_1e7 = 300020000;  // 约向北 222m
    fresh.validity_flags = 0;        // 无显式速度/高度/精度
    fresh.horizontal_accuracy_m = 0.0F;
    fresh.vertical_accuracy_m = 0.0F;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(fresh)).accepted);
    ASSERT_TRUE(WaitUntil([&] {
        return estimator.UpdateCount() == 2U && estimator.LastState().valid;
    }, std::chrono::milliseconds(500)));
    const auto state = estimator.LastState();
    EXPECT_EQ(state.target_id, 42U);
    EXPECT_GT(state.pos_x_m, 215.0F)
        << "同 target_id 新会话必须从新滤波器初始化，不得混入旧会话状态";
    EXPECT_EQ(state.velocity_valid_mask, 0U)
        << "新滤波器仅一次位置更新，不应继承旧会话或提前给速度有效位";
    estimator.Stop();
}

// 防御（B）：即使新会话首个普通目标未经 session_reset 事件先行到达（例如链路
// 超时后重连，GroundStationLink 已清本地 boot 记录），TargetEstimator 也必须因
// boot_id 变化重置滤波器，禁止跨会话融合。
TEST(TargetEstimatorTest, BootChangeOnNormalTargetStartsNewFilter) {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    ASSERT_TRUE(estimator.Start());

    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome())).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto old_target = MakeTarget(1);
    old_target.ground_station_boot_id = 7;
    old_target.target_id = 42;
    old_target.latitude_1e7 = 300010000;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(old_target)).accepted);
    ASSERT_TRUE(WaitUntil([&] {
        return estimator.UpdateCount() == 1U && estimator.LastState().valid;
    }, std::chrono::milliseconds(500)));

    auto new_session = MakeTarget(1);
    new_session.ground_station_boot_id = 8;
    new_session.update_seq = 1;
    new_session.target_id = 42;
    new_session.latitude_1e7 = 300020000;
    new_session.validity_flags = 0;
    new_session.horizontal_accuracy_m = 0.0F;
    new_session.vertical_accuracy_m = 0.0F;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(new_session)).accepted);
    ASSERT_TRUE(WaitUntil([&] {
        return estimator.UpdateCount() == 2U && estimator.LastState().valid;
    }, std::chrono::milliseconds(500)));
    const auto state = estimator.LastState();
    EXPECT_EQ(state.target_id, 42U);
    EXPECT_GT(state.pos_x_m, 215.0F)
        << "boot_id 变化必须重置滤波器，不得与旧会话状态混合";
    estimator.Stop();
}

// ---------------------------------------------------------------------------
// 第二阶段：双目视觉观测融合（docs/物理追踪思路.md §6.3）
// 语义：视觉只细化、不初始化、不延展有效期；过期政策归状态机。
// ---------------------------------------------------------------------------

/// 完整快照：Home + 零姿态 + 原点局部位置（视觉转换所需全部字段有效）。
common::FlightStateSnapshot MakeFlightFull() {
    common::FlightStateSnapshot state = MakeHome();
    state.attitude_valid = true;
    state.roll_rad = 0.0F;
    state.pitch_rad = 0.0F;
    state.yaw_rad = 0.0F;
    state.local_position_valid = true;
    state.local_x_m = 0.0F;
    state.local_y_m = 0.0F;
    state.local_z_m = 0.0F;
    return state;
}

/// 视觉观测：准直安装 + 零姿态 + 自身原点下，cam(x,y,z) → NED(z, x, y)。
common::StereoTargetDistance MakeVisual(uint64_t frame_sequence, float z_m,
                                        float x_m = 0.0F, float y_m = 0.0F,
                                        uint64_t source_time_ms = 0) {
    common::StereoTargetDistance msg;
    msg.header.sequence = frame_sequence;
    msg.header.source_time_ms =
        source_time_ms == 0 ? NowMs() : source_time_ms;
    msg.header.receive_time_ms = NowMs();
    msg.frame_sequence = frame_sequence;
    msg.valid = true;
    msg.confidence = 0.9F;
    msg.forward_distance_m = z_m;
    msg.camera_x_m = x_m;
    msg.camera_y_m = y_m;
    return msg;
}

TargetEstimatorConfig MakeFusionConfig() {
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    config.visual.enabled = true;
    config.visual.fxb_m_px = 63.5665;
    // 放宽时间门禁，测试时序不被调度抖动影响（门禁本身有专门用例覆盖）
    config.visual.max_observation_age_ms = std::chrono::milliseconds(1000);
    config.visual.flight_state_max_age_ms = std::chrono::milliseconds(2000);
    return config;
}

/// 融合测试装配：估计器 + 三路 Topic；fusion_on=false 时视觉不接线
///（对应 runtime 开关关闭的装配行为）。
struct FusionFixture {
    explicit FusionFixture(bool fusion_on = true)
        : config(MakeFusionConfig()), estimator(config) {
        config.visual.enabled = fusion_on;
        estimator.SetGroundTargetInput(ground);
        estimator.SetFlightStateInput(flight);
        if (fusion_on) {
            estimator.SetVisualDistanceInput(visual);
        }
    }

    explicit FusionFixture(TargetEstimatorConfig custom_config)
        : config(std::move(custom_config)), estimator(config) {
        estimator.SetGroundTargetInput(ground);
        estimator.SetFlightStateInput(flight);
        if (config.visual.enabled) {
            estimator.SetVisualDistanceInput(visual);
        }
    }

    void PublishFlight() {
        ASSERT_TRUE(flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlightFull()))
                .accepted);
    }

    /// 地面站初始化滤波器（原点目标：N≈0/E≈0，无速度/高度观测）。
    void InitByGroundTarget(uint32_t sequence = 1) {
        PublishFlight();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        auto target = MakeTarget(sequence);
        target.latitude_1e7 = 300000000;  // 与 Home 同点 → NED 原点
        target.altitude_mm = 100000;
        target.validity_flags = 0;  // 无高度/速度/精度 → 默认 std
        target.horizontal_accuracy_m = 0.0F;
        target.vertical_accuracy_m = 0.0F;
        ASSERT_TRUE(ground.Publish(
            std::make_shared<const common::GroundStationTarget>(target))
                .accepted);
    }

    void PublishVisual(const common::StereoTargetDistance& msg) {
        ASSERT_TRUE(visual.Publish(
            std::make_shared<const common::StereoTargetDistance>(msg))
                .accepted);
    }

    /// 轮询直到地面站更新计数达到 expected（或超时）。
    bool WaitGroundUpdates(uint64_t expected, int timeout_ms = 1000) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (estimator.UpdateCount() >= expected) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }

    /// 轮询直到 LastState 已发布且有效。
    /// UpdateCount 在 HandleGroundTarget 内即时递增，而 LastState 只在
    /// publish_interval（10ms）节拍更新；只等计数会读到尚未发布的默认状态。
    bool WaitForValidLastState(int timeout_ms = 500) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (estimator.LastState().valid) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return estimator.LastState().valid;
    }

    /// 轮询直到视觉更新计数达到 expected（或超时）。
    bool WaitVisualUpdates(uint64_t expected, int timeout_ms = 1000) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (estimator.VisualUpdateCount() >= expected) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }

    TargetEstimatorConfig config;
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    common::Topic<common::StereoTargetDistance> visual;
    TargetEstimator estimator;
};

TEST(TargetEstimatorFusionTest, EnabledWithoutVisualInputFailsStart) {
    TargetEstimator estimator(MakeFusionConfig());
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    // 融合启用但视觉未接线：fail-fast（与未绑地面站/PX4 一致）
    EXPECT_FALSE(estimator.Start());
    EXPECT_EQ(estimator.ErrorCount(), 1U);
}

TEST(TargetEstimatorFusionTest, DisabledIgnoresVisualMessages) {
    TargetEstimatorConfig config = MakeFusionConfig();
    config.visual.enabled = false;
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    // 开关关闭时装配层不接线（drone_application 行为）；这里直接构造估计器
    // 也不接线，验证组件在开关关闭时无任何视觉行为
    ASSERT_TRUE(estimator.Start());
    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeFlightFull()))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    estimator.Stop();
    EXPECT_EQ(estimator.VisualUpdateCount(), 0U);
    EXPECT_EQ(estimator.ErrorCount(), 0U);
}

TEST(TargetEstimatorFusionTest, VisualDoesNotInitializeFilter) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    auto output = f.estimator.EstimatedOutput().Subscribe(4);
    f.PublishFlight();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    // 无地面站目标：视觉观测不造目标、不计错误、不产生输出
    f.PublishVisual(MakeVisual(1, 10.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U);
    EXPECT_EQ(f.estimator.ErrorCount(), 0U);
    EXPECT_FALSE(f.estimator.LastState().valid);
}

TEST(TargetEstimatorFusionTest, VisualUpdatesPullEstimateTowardObservation) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();  // 初始化于 NED 原点（默认 std 10m，拉力弱）
    // 视觉观测：前方 10m（cam z=10 → NED north=10）；σ≈0.79m 拉力强
    for (uint64_t i = 1; i <= 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        f.PublishFlight();
        f.PublishVisual(MakeVisual(i, 10.0F));
    }
    ASSERT_TRUE(f.WaitVisualUpdates(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    f.estimator.Stop();
    const auto state = f.estimator.LastState();
    EXPECT_TRUE(state.valid);
    EXPECT_GT(state.pos_x_m, 5.0F);   // 从原点被显著拉向 north=10
    EXPECT_NEAR(state.pos_y_m, 0.0F, 1.0F);
}

TEST(TargetEstimatorFusionTest, LowConfidenceMeasuredObservationStillFused) {
    // BYTE 低分续命的 LOCKED 实测帧仍应进入三维融合；置信度不在估计器二次截断。
    TargetEstimatorConfig cfg = MakeFusionConfig();
    cfg.visual.max_innovation_m = 6.0;
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();  // 初始化于 NED 原点
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    const uint64_t errors_before = f.estimator.ErrorCount();

    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    auto observation = MakeVisual(1, 3.0F);
    observation.confidence = 0.16F;  // 位于 BYTE [0.10, 0.35) 低分续命带
    f.PublishVisual(observation);
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before);
    EXPECT_GT(f.estimator.LastState().pos_x_m, 1.5F);
    EXPECT_NEAR(f.estimator.LastVisualInnovationM(), 3.0, 0.5);
}

// 回归（2026-12-30 P1-10）：视觉观测时刻早于当前 state_time 时不得直接丢弃。
// 地面站 5Hz 更新（observation_time≈receive）会把 state_time 推近当前时刻，而视觉
// capture/frame split 时间戳带 80~150ms 延迟，必然更早；旧实现直接拒绝导致视觉更新率
// 下降、error_count 增长，极端时 FreshVisualInnovationM 过期阻塞 S5→S6。新语义：按
// 非推进时间轴的时延补偿测量修正，state_time/last_observed_ms 保持单调不回退。
TEST(TargetEstimatorFusionTest,
     VisualOlderThanStateAcceptedAsNonAdvancingCorrection) {
    TargetEstimatorConfig cfg = MakeFusionConfig();
    // 仅放宽超龄门限避免调度抖动干扰；旧观测滞后仍由 state_time-obs_time=60~120ms 构造。
    cfg.visual.max_observation_age_ms = std::chrono::milliseconds(2000);
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.PublishFlight();
    const uint64_t now = NowMs();
    const uint64_t base = now - 1600;
    // 5Hz 地面站位置流：200ms 一包、每包向北约 2m（≈10m/s），覆盖 1.6s 建立速度。
    constexpr int kGroundUpdates = 9;
    constexpr int32_t kLatStep1e7 = 180;  // ≈2.0m
    for (int i = 0; i < kGroundUpdates; ++i) {
        auto target = MakeTarget(static_cast<uint32_t>(i + 1));
        target.latitude_1e7 = 300000000 + i * kLatStep1e7;
        target.longitude_1e7 = 1200000000;
        target.altitude_mm = 100000;
        target.validity_flags = (1U << 5U);  // 仅水平精度位：无显式速度/高度
        target.horizontal_accuracy_m = 1.0F;
        target.vertical_accuracy_m = 0.0F;
        target.header.receive_time_ms = base + static_cast<uint64_t>(i) * 200;
        target.header.valid_for_ms = 5000;
        target.transport_age_ms = 0;
        ASSERT_TRUE(f.ground
                        .Publish(std::make_shared<const common::GroundStationTarget>(
                            target))
                        .accepted);
        ASSERT_TRUE(f.WaitGroundUpdates(static_cast<uint64_t>(i + 1)))
            << "ground update " << i;
    }
    ASSERT_TRUE(f.WaitForValidLastState());
    const double step_north = GeodeticToLocalNed(
        GeodeticCoordinate{30.0, 120.0, 100.0},
        GeodeticCoordinate{30.0 + kLatStep1e7 * 1e-7, 120.0, 100.0})
                                  ->north_m;
    const double speed_mps = step_north / 0.2;
    // 最后一包地面站观测（第 8 步）处的真实北向位置（= state_time 处目标位置）。
    const double true_north_now =
        GeodeticToLocalNed(
            GeodeticCoordinate{30.0, 120.0, 100.0},
            GeodeticCoordinate{
                30.0 + (kGroundUpdates - 1) * kLatStep1e7 * 1e-7, 120.0, 100.0})
            ->north_m;

    // 视觉帧采集时刻均早于地面站状态时刻 now（延迟 120/90/60ms），且按 CV 真值
    // 在各自观测历元处给出目标位置（准直安装下 NED north = 相机前向距离）。
    const uint64_t lags_ms[] = {120, 90, 60};
    const uint64_t errors_before = f.estimator.ErrorCount();
    for (std::size_t i = 0; i < 3; ++i) {
        const uint64_t obs_time = now - lags_ms[i];
        const float observed_north = static_cast<float>(
            true_north_now -
            speed_mps * static_cast<double>(lags_ms[i]) * 1e-3);
        f.PublishVisual(
            MakeVisual(100 + i, observed_north, 0.0F, 0.0F, obs_time));
        ASSERT_TRUE(f.WaitVisualUpdates(static_cast<uint64_t>(i + 1)))
            << "滞后 " << lags_ms[i] << "ms 的视觉观测应被接受";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    f.estimator.Stop();
    const auto state = f.estimator.LastState();
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before);
    EXPECT_TRUE(state.valid);
    // 时延补偿后观测历元新息应接近 0，位置不被 120ms 旧观测拉回约 1.2m。
    EXPECT_LT(f.estimator.LastVisualInnovationM(), 0.8);
    // 发布状态会按速度外推到发布时刻，因此不会低于 state_time 处真值。
    EXPECT_GE(state.pos_x_m, static_cast<float>(true_north_now - 0.2));
    EXPECT_LE(state.pos_x_m, static_cast<float>(true_north_now + 3.0));
    // 时间轴不回退：最近观测时刻仍为地面站最新观测时刻 now。
    EXPECT_EQ(state.last_observed_ms, now);
}

TEST(TargetEstimatorFusionTest,
     VisualOlderThanStateBeyondMaxObservationAgeStillRejected) {
    TargetEstimatorConfig cfg = MakeFusionConfig();
    cfg.visual.max_observation_age_ms = std::chrono::milliseconds(150);
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.PublishFlight();
    auto target = MakeTarget(1);
    target.latitude_1e7 = 300000000;
    target.altitude_mm = 100000;
    target.validity_flags = (1U << 5U);
    target.horizontal_accuracy_m = 1.0F;
    target.header.receive_time_ms = NowMs();
    target.header.valid_for_ms = 5000;
    target.transport_age_ms = 0;
    ASSERT_TRUE(f.ground
                    .Publish(std::make_shared<const common::GroundStationTarget>(
                        target))
                    .accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    ASSERT_TRUE(f.WaitForValidLastState());
    const uint64_t errors_before = f.estimator.ErrorCount();
    f.PublishFlight();
    // 观测时刻早于 state_time 且距当前已超过 max_observation_age_ms=150ms。
    f.PublishVisual(MakeVisual(1, 10.0F, 0.0F, 0.0F, NowMs() - 260));
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U);
    EXPECT_GT(f.estimator.ErrorCount(), errors_before);
    EXPECT_TRUE(std::isnan(f.estimator.LastVisualInnovationM()));
}

// 安全回归：接受旧视觉观测后，未来时间戳/零时刻/非有限输入仍被拒绝，
// 且旧观测不得回退 state_time / last_observed_ms，后续新观测继续正常融合。
TEST(TargetEstimatorFusionTest,
     OldVisualCorrectionKeepsTimeMonotonicAndRejectsInvalidInputs) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    ASSERT_TRUE(f.WaitForValidLastState());
    const uint64_t ground_time = f.estimator.LastState().last_observed_ms;
    f.PublishFlight();
    // 先接受一条早于 state_time、但在最大观测年龄内的视觉观测。
    f.PublishVisual(MakeVisual(1, 10.0F, 0.0F, 0.0F, ground_time - 100));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    EXPECT_EQ(f.estimator.LastState().last_observed_ms, ground_time)
        << "旧视觉观测不得回退最近观测时刻";
    const uint64_t errors_before = f.estimator.ErrorCount();
    // 未来时间戳（钟域回跳/超前）与零时刻仍拒绝，且不影响已接受状态。
    f.PublishVisual(MakeVisual(2, 10.0F, 0.0F, 0.0F, NowMs() + 60000));
    auto zero_time = MakeVisual(3, 10.0F);
    zero_time.header.source_time_ms = 0;
    f.PublishVisual(zero_time);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 1U);
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before + 2);
    EXPECT_EQ(f.estimator.LastState().last_observed_ms, ground_time);
    // 时间继续前进后的新观测仍可融合（时间轴未被旧观测卡死）。
    f.PublishFlight();
    f.PublishVisual(MakeVisual(4, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(2));
    f.estimator.Stop();
    EXPECT_TRUE(f.estimator.LastState().valid);
}

TEST(TargetEstimatorFusionTest, LateGroundTargetDegradedNotStarved) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget(1);
    // 视觉推前状态时刻
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    // 地面站晚到观测（transport_age 使 obs_time 早于滤波状态）：
    // 开关开 → 原地降级更新，不拒绝不饿死
    auto late = MakeTarget(2);
    late.transport_age_ms = 300;
    ASSERT_TRUE(f.ground.Publish(
        std::make_shared<const common::GroundStationTarget>(late)).accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(2));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.UpdateCount(), 2U);  // 两条地面站观测都接受
}

TEST(TargetEstimatorFusionTest, LateGroundTargetRejectedWhenFusionOff) {
    // 回归：开关关闭时保持原有拒绝行为
    TargetEstimatorConfig config;
    config.publish_interval = std::chrono::milliseconds(10);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    ASSERT_TRUE(estimator.Start());
    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeHome()))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(MakeTarget(1)))
            .accepted);
    auto late = MakeTarget(2);
    late.transport_age_ms = 300;  // obs 早于状态 → 拒绝
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(late)).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    estimator.Stop();
    EXPECT_EQ(estimator.UpdateCount(), 1U);
    EXPECT_GE(estimator.ErrorCount(), 1U);
}

TEST(TargetEstimatorFusionTest, RejectsInvalidOrUntimelyVisualMessages) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.PublishFlight();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    auto invalid = MakeVisual(1, 10.0F);
    invalid.valid = false;
    f.PublishVisual(invalid);  // valid=false

    auto nan_msg = MakeVisual(2, std::numeric_limits<float>::quiet_NaN());
    f.PublishVisual(nan_msg);  // NaN 距离

    auto zero_time = MakeVisual(3, 10.0F);
    zero_time.header.source_time_ms = 0;
    f.PublishVisual(zero_time);  // 时刻为 0

    f.PublishVisual(MakeVisual(4, 10.0F, 0.0F, 0.0F, NowMs() + 60000));  // 未来

    f.PublishVisual(MakeVisual(5, 10.0F, 0.0F, 0.0F,
                               NowMs() - 60000));  // 超龄

    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U);
    // 2026-12-03 P2-3：`valid=false` 属正常结果（远距/关键点不足），归"跳过"，
    // 不计入 error_count；因此这里只有后四条（NaN/零时刻/未来/超龄）算错误。
    EXPECT_EQ(f.estimator.ErrorCount(), 4U);
}

TEST(TargetEstimatorFusionTest, RejectsSecondBoxOfSameFrame) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(100, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    const uint64_t errors_before = f.estimator.ErrorCount();
    // 同一左目帧的第二个框：多框歧义防线拒绝
    f.PublishVisual(MakeVisual(100, 12.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 1U);
    EXPECT_GT(f.estimator.ErrorCount(), errors_before);
}

TEST(TargetEstimatorFusionTest, PredictedReuseIsSkippedWithoutAmbiguousError) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(100, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    const uint64_t errors_before = f.estimator.ErrorCount();
    const uint64_t updates_before = f.estimator.VisualUpdateCount();

    // COASTING 期间 binder 复用的旧帧测距：不是新观测，应静默跳过，
    // 既不能重复融合，也不能被统计成"同一帧多框歧义"错误。
    auto reuse = MakeVisual(100, 10.0F);
    reuse.is_predicted_reuse = true;
    f.PublishVisual(reuse);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), updates_before);
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before);
}

TEST(TargetEstimatorFusionTest, VisualRejectedWhenAttitudeOrPositionInvalid) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    const uint64_t errors_before = f.estimator.ErrorCount();

    // 姿态无效
    auto no_attitude = MakeFlightFull();
    no_attitude.attitude_valid = false;
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(no_attitude))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    f.PublishVisual(MakeVisual(1, 10.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));

    // 位置无效（姿态恢复有效）
    auto no_position = MakeFlightFull();
    no_position.local_position_valid = false;
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(no_position))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    f.PublishVisual(MakeVisual(2, 10.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U);
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before + 2);
}

TEST(TargetEstimatorFusionTest, VisualRejectedWhenFlightSnapshotStale) {
    // 窄超龄门限（50ms）：快照超龄后视觉拒绝
    TargetEstimatorConfig config = MakeFusionConfig();
    config.visual.flight_state_max_age_ms = std::chrono::milliseconds(50);
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    common::Topic<common::StereoTargetDistance> visual;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    estimator.SetVisualDistanceInput(visual);
    ASSERT_TRUE(estimator.Start());
    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeFlightFull()))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget(1);
    target.latitude_1e7 = 300000000;
    target.altitude_mm = 100000;
    target.validity_flags = 0;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);
    // 快照超龄（>50ms 未刷新）后视觉拒绝
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    ASSERT_TRUE(visual.Publish(
        std::make_shared<const common::StereoTargetDistance>(
            MakeVisual(1, 10.0F)))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    estimator.Stop();
    EXPECT_EQ(estimator.VisualUpdateCount(), 0U);
    EXPECT_GE(estimator.ErrorCount(), 1U);
}

TEST(TargetEstimatorFusionTest, VisualSkippedAfterGroundExpiry) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    // 视觉在有效期内正常更新
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    // 等地面站有效期（1000ms）过后再发视觉：不延展、不计错误
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    const uint64_t errors_before = f.estimator.ErrorCount();
    f.PublishFlight();
    f.PublishVisual(MakeVisual(2, 10.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 1U);  // 过期后未再更新
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before);
    EXPECT_FALSE(f.estimator.LastState().valid);  // 过期语义不变
}

TEST(TargetEstimatorFusionTest, HomeChangeKeepsFilterStateAndVisualBookkeeping) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));

    // 方案 C（2026-10-16）：Home 变化仅记录（PX4 地面跟随/解锁冻结），
    // 不重置滤波器——锚点基准不随 Home 变化，视觉记账必须保留、后续观测照常接受。
    auto moved = MakeFlightFull();
    moved.home_lat_1e7 = 300100000;
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(moved)).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    EXPECT_FALSE(std::isnan(f.estimator.LastVisualInnovationM()));  // 记账保留
    const uint64_t errors_before = f.estimator.ErrorCount();
    f.PublishVisual(MakeVisual(2, 10.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 2U);  // Home 变化后视觉继续更新
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before);
}

TEST(TargetEstimatorFusionTest, HomeDriftLogsAreWindowedInsteadOfPerChange) {
    // Home 变化逐条 WARN 会以 0.5Hz 刷屏：首次明细 + 后续 30s 窗口汇总；
    // 停止时强制输出未满窗口，保证尾部观测不丢。
    drone::test::LogCapture logs;  // 必须在组件启动前挂载
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.PublishFlight();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    logs.Clear();

    // 连续 5 次 Home 变化（逐条等待消费，避开容量 2 的快照队列覆盖）：
    // 第 1 条打明细，第 2~5 条进入窗口，30s 未到不输出。
    for (int i = 1; i <= 5; ++i) {
        auto moved = MakeFlightFull();
        moved.home_lat_1e7 = 300000000 + i * 10;  // 每次约 0.11m
        ASSERT_TRUE(f.flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(moved)).accepted);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    EXPECT_EQ(logs.Count("PX4 Home变化（诊断记录"), 1);
    EXPECT_EQ(logs.Count("PX4 Home变化窗口汇总"), 0);

    f.estimator.Stop();
    EXPECT_EQ(logs.Count("PX4 Home变化窗口汇总"), 1);
    bool saw_stop_summary = false;
    for (const std::string& line : logs.Lines()) {
        if (line.find("PX4 Home变化窗口汇总（停止）") != std::string::npos) {
            saw_stop_summary = true;
            EXPECT_NE(line.find("变化=4次"), std::string::npos);
        }
    }
    EXPECT_TRUE(saw_stop_summary);
}

TEST(TargetEstimatorFusionTest, AnchorChangeResetsVisualBookkeeping) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));

    // 锚点变化（EKF 原点重设）→ 滤波器重置；此后视觉在无新地面站目标时不再更新
    auto moved = MakeFlightFull();
    moved.ned_ref_lat_1e7 = 300100000;
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(moved)).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    // 滤波器重置同时清空视觉创新诊断值（不得残留上一原点的创新）
    EXPECT_TRUE(std::isnan(f.estimator.LastVisualInnovationM()));
    const uint64_t errors_before = f.estimator.ErrorCount();
    f.PublishVisual(MakeVisual(2, 10.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    f.estimator.Stop();
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 1U);
    EXPECT_EQ(f.estimator.ErrorCount(), errors_before);
}

TEST(TargetEstimatorBaselineTest, GroundTargetConvertsWithAnchorBaseline) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    // 锚点比 Home 北移 0.0001°（≈11.1m）→ 两套基准可区分（方案 C 的核心断言）
    auto flight_state = MakeFlightFull();
    flight_state.ned_ref_lat_1e7 = 300001000;  // 30.0001°
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(flight_state))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget(1);
    target.latitude_1e7 = 300000000;  // 与 Home 同点（Home 基准下 NED≈0）
    target.altitude_mm = 100000;
    target.validity_flags = 0;
    target.horizontal_accuracy_m = 0.0F;
    target.vertical_accuracy_m = 0.0F;
    ASSERT_TRUE(f.ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    ASSERT_TRUE(f.WaitForValidLastState());
    const auto state = f.estimator.LastState();
    ASSERT_TRUE(state.valid);
    // 期望值 = GeodeticToLocalNed(锚点, 目标)：以锚点为原点换算
    const auto expected = GeodeticToLocalNed(
        GeodeticCoordinate{30.0001, 120.0, 100.0},
        GeodeticCoordinate{30.0, 120.0, 100.0});
    ASSERT_TRUE(expected.has_value());
    EXPECT_LT(state.pos_x_m, -8.0F);  // 目标在锚点以南 ≈11m（Home 基准会给出 ≈0）
    EXPECT_NEAR(state.pos_x_m, expected->north_m, 0.5);
    EXPECT_NEAR(state.pos_y_m, expected->east_m, 0.5);
    // 目标高度无效（flags=0）→ 垂直通道按既有语义发布 NaN
    EXPECT_TRUE(std::isnan(state.pos_z_m));
    f.estimator.Stop();
}

TEST(TargetEstimatorBaselineTest, WaitsForAnchorBeforeAcceptingGroundTarget) {
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    auto flight_state = MakeFlightFull();
    flight_state.ned_ref_valid = false;  // 锚点未到（#49 尚未收到）
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(flight_state))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget(1);
    target.latitude_1e7 = 300000000;
    target.altitude_mm = 100000;
    target.validity_flags = 0;
    ASSERT_TRUE(f.ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    EXPECT_EQ(f.estimator.UpdateCount(), 0U);  // 等待锚点：不处理

    // 锚点到齐后同一条目标流可正常接受
    flight_state = MakeFlightFull();
    ASSERT_TRUE(f.flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(flight_state))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    target.update_seq = 2;
    target.header.sequence = 2;
    ASSERT_TRUE(f.ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    f.estimator.Stop();
}

TEST(TargetEstimatorFusionTest, MountYawRotatesVisualObservation) {
    FusionFixture f;
    f.estimator.Stop();  // 重建以替换配置
    TargetEstimatorConfig config = MakeFusionConfig();
    config.visual.mount.yaw_deg = 45.0;  // 相机光轴相对机体右偏 45°
    TargetEstimator estimator(config);
    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    common::Topic<common::StereoTargetDistance> visual;
    estimator.SetGroundTargetInput(ground);
    estimator.SetFlightStateInput(flight);
    estimator.SetVisualDistanceInput(visual);
    ASSERT_TRUE(estimator.Start());
    ASSERT_TRUE(flight.Publish(
        std::make_shared<const common::FlightStateSnapshot>(MakeFlightFull()))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto target = MakeTarget(1);
    target.latitude_1e7 = 300000000;  // 原点初始化
    target.altitude_mm = 100000;
    target.validity_flags = 0;
    ASSERT_TRUE(ground.Publish(
        std::make_shared<const common::GroundStationTarget>(target)).accepted);
    // 相机正前方 10m，光轴右偏 45° → NED (10·cos45, 10·sin45, 0)
    for (uint64_t i = 1; i <= 6; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        ASSERT_TRUE(flight.Publish(
            std::make_shared<const common::FlightStateSnapshot>(
                MakeFlightFull()))
                .accepted);
        ASSERT_TRUE(visual.Publish(
            std::make_shared<const common::StereoTargetDistance>(
                MakeVisual(i, 10.0F)))
                .accepted);
    }
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
        if (estimator.VisualUpdateCount() >= 6) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    estimator.Stop();
    const auto state = estimator.LastState();
    ASSERT_TRUE(state.valid);
    // 东向偏移显著为正且与北向同量级（45° 旋转生效）
    EXPECT_GT(state.pos_y_m, 2.0F);
    EXPECT_NEAR(state.pos_x_m, state.pos_y_m, 2.0F);
}

TEST(TargetEstimatorFusionTest, InnovationDiagnosticsReflectsObservationOffset) {
    // 交接创新门限（阶段四 Task 8）的数据来源：最近一次接受的视觉观测与
    // 卡尔曼预测的水平距离，须在观测-预测差距大时显著、收敛后显著减小；
    // 无任何视觉更新时为 NaN（表示无值，不被门限误当作"一致"）。
    FusionFixture f;
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();  // 原点初始化：预测在 NED 原点
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    EXPECT_TRUE(std::isnan(f.estimator.LastVisualInnovationM()));

    // 视觉观测在前方 10m（cam z=10 → NED north=10）：创新≈10m
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    const double first = f.estimator.LastVisualInnovationM();
    EXPECT_NEAR(first, 10.0, 0.5);

    // 同位置第二条观测（滤波器已被第一条拉近）：创新显著减小但不为负/NaN
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(2, 10.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(2));
    const double second = f.estimator.LastVisualInnovationM();
    f.estimator.Stop();
    EXPECT_GT(second, 0.0);
    EXPECT_LT(second, first);
}

// 回归用例（2026-12-02 实飞日志 0010）：S5 接近途中出现 22m 野值近距误检（z=0.65m）时，
// 配置 max_innovation_m > 0 必须拒收野值、不修改卡尔曼位置也不污染创新诊断值；
// 随后门限内的真实目标视觉观测应正常融合并收敛。
TEST(TargetEstimatorFusionTest, InnovationGateRejectsOutlierWithoutCorruptingFilter) {
    TargetEstimatorConfig cfg = MakeFusionConfig();
    cfg.visual.max_innovation_m = 6.0;
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();  // 初始化于 NED 原点 (0, 0)
    ASSERT_TRUE(f.WaitGroundUpdates(1));
    const uint64_t errors_before = f.estimator.ErrorCount();

    // 1. 注入 20m 外野值（超 max_innovation_m=6.0）→ 拒绝、不拉偏滤波器、创新仍 NaN
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 20.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U);
    EXPECT_GT(f.estimator.ErrorCount(), errors_before);
    EXPECT_TRUE(std::isnan(f.estimator.LastVisualInnovationM()));
    EXPECT_NEAR(f.estimator.LastState().pos_x_m, 0.0F, 0.5F);

    // 2. 注入门限内观测（z=3.0m ≤ 6.0m）→ 正常融合，且不会因野值误推进 state_time_ms
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(2, 3.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    f.estimator.Stop();
    EXPECT_NEAR(f.estimator.LastVisualInnovationM(), 3.0, 0.5);
    EXPECT_GT(f.estimator.LastState().pos_x_m, 1.5F);
}

// 回归用例（2026-12-03 P0-8）：视觉融合把旧目标 state_time_ms 推前至接近 now，
// 随后切换新目标 target_id=2 且首包带 80ms 数传延迟（obs_time < 旧 state_time）。
// 必须先重置滤波器再判乱序，且初始化时强制写入 state_time_ms，绝不锁死在 0 导致
// 新目标后续观测全部因 dt > 10s 被卡尔曼拒收。
TEST(TargetEstimatorFusionTest, TargetSwitchAfterVisualUpdateDoesNotLockStateTimeToZero) {
    TargetEstimatorConfig cfg = MakeFusionConfig();
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();  // target_id = 1
    ASSERT_TRUE(f.WaitGroundUpdates(1));

    // 1. 视觉更新推前旧目标 state_time_ms 至接近当前时刻
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 3.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));

    // 2. 切换新目标 target_id=2，首包带 80ms 传输延迟（obs_time < 旧 state_time）
    const uint64_t now1 = NowMs();
    common::GroundStationTarget target2;
    target2.header.receive_time_ms = now1;
    target2.header.valid_for_ms = 2000;
    target2.header.health = 1;
    target2.ground_station_boot_id = 77;
    target2.update_seq = 10;
    target2.target_id = 2;
    target2.latitude_1e7 = 300000000;
    target2.longitude_1e7 = 1200000000;
    target2.altitude_mm = 100000;
    target2.transport_age_ms = 80;
    target2.validity_flags = 1U;
    ASSERT_TRUE(f.ground
                    .Publish(std::make_shared<const common::GroundStationTarget>(target2))
                    .accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(2));

    // 3. 发送新目标第 2 包（正常递进）：若 state_time_ms 锁死为 0，dt > 10s 会拒收
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    target2.header.receive_time_ms = NowMs();
    target2.update_seq = 11;
    target2.transport_age_ms = 20;
    target2.latitude_1e7 = 300000500;
    ASSERT_TRUE(f.ground
                    .Publish(std::make_shared<const common::GroundStationTarget>(target2))
                    .accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(3))
        << "切换新目标后第 2 包地面站观测必须被正常接收（不得因 state_time_ms=0 永久拒收）";
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const auto state = f.estimator.LastState();
    f.estimator.Stop();
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(state.target_id, 2U);
}

TEST(TargetEstimatorFusionTest, FarObservationPullsWeakerThanNear) {
    // σ_z = z²·σ_d/fxb 随距离平方增长：同样的更新次数下远距观测拉力弱
    auto run_scenario = [](float z_m) {
        FusionFixture f;
        EXPECT_TRUE(f.estimator.Start());
        f.InitByGroundTarget();  // 原点初始化
        for (uint64_t i = 1; i <= 5; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            f.PublishFlight();
            f.PublishVisual(MakeVisual(i, z_m));  // 正前方 z_m → NED north=z
        }
        EXPECT_TRUE(f.WaitVisualUpdates(5));
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        f.estimator.Stop();
        return static_cast<double>(f.estimator.LastState().pos_x_m);
    };
    const double near_north = run_scenario(20.0F);  // σ≈3.1m
    const double far_north = run_scenario(60.0F);   // σ≈28.3m
    // 归一化收敛度：近距显著更接近各自目标点
    EXPECT_GT(near_north / 20.0, 0.3);
    EXPECT_GT(near_north / 20.0, 2.0 * (far_north / 60.0));
}

// ---- P3 速度前馈可用性（2026-10-19）----
// 地面站速度位优先且立即生效；缺失轴回退 KF，需累计足够位置更新。
class VelocityValidityFixture {
public:
    VelocityValidityFixture()
        : estimator(MakeConfig()) {
        estimator.SetGroundTargetInput(ground);
        estimator.SetFlightStateInput(flight);
    }
    ~VelocityValidityFixture() { estimator.Stop(); }

    bool Start() {
        if (!flight.Publish(std::make_shared<const common::FlightStateSnapshot>(
                                MakeHome()))
                 .accepted) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return estimator.Start();
    }

    /// flags 直接写 GroundStationTarget.validity_flags（bit0 高度、
    /// bit1/2/3 速度 N/E/D）。每次位置略变，保证 KF 有位置观测。
    bool PublishTarget(uint32_t sequence, uint32_t flags, float velocity_north,
                       float velocity_east, float velocity_down,
                       uint32_t target_id = 42) {
        auto target = MakeTarget(sequence);
        target.target_id = target_id;
        target.update_seq = sequence;
        target.header.sequence = sequence;
        target.header.receive_time_ms = NowMs();
        target.header.valid_for_ms = 2000;
        target.validity_flags = flags;
        target.velocity_north_mps = velocity_north;
        target.velocity_east_mps = velocity_east;
        target.velocity_down_mps = velocity_down;
        target.latitude_1e7 += static_cast<int32_t>(sequence) * 100;
        if (!ground.Publish(
                std::make_shared<const common::GroundStationTarget>(target))
                 .accepted) {
            return false;
        }
        return WaitUpdates(sequence);
    }

    bool WaitUpdates(uint64_t expected, int timeout_ms = 1000) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (estimator.UpdateCount() >= expected) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }

    common::TargetState Latest() {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        return estimator.LastState();
    }

    common::Topic<common::GroundStationTarget> ground;
    common::Topic<common::FlightStateSnapshot> flight;
    TargetEstimator estimator;

private:
    static TargetEstimatorConfig MakeConfig() {
        TargetEstimatorConfig config;
        config.publish_interval = std::chrono::milliseconds(10);
        return config;
    }
};

TEST(TargetEstimatorVelocityValidityTest, KalmanVelocityRequiresFiveUpdates) {
    VelocityValidityFixture f;
    ASSERT_TRUE(f.Start());
    const uint32_t altitude_only = 1U << 0U;
    for (uint32_t seq = 1; seq <= 4; ++seq) {
        ASSERT_TRUE(f.PublishTarget(seq, altitude_only, 0.f, 0.f, 0.f));
    }
    auto state = f.Latest();
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(state.velocity_valid_mask, 0U);  // 4 次更新，KF 速度尚不可用

    ASSERT_TRUE(f.PublishTarget(5, altitude_only, 0.f, 0.f, 0.f));
    state = f.Latest();
    EXPECT_TRUE(state.valid);
    EXPECT_EQ(state.velocity_valid_mask, common::kVelocityValidAll);
}

TEST(TargetEstimatorVelocityValidityTest, GroundVelocityIsImmediatePerAxis) {
    VelocityValidityFixture f;
    ASSERT_TRUE(f.Start());
    // 仅 D 轴有地面速度位：D 立即可用，N/E 仍等 KF 门限。
    const uint32_t altitude_and_down = (1U << 0U) | (1U << 3U);
    ASSERT_TRUE(f.PublishTarget(1, altitude_and_down, 0.f, 0.f, 2.0f));
    auto state = f.Latest();
    EXPECT_EQ(state.velocity_valid_mask, common::kVelocityValidDown);
    EXPECT_NEAR(state.vel_z_mps, 2.0f, 1e-3f);

    for (uint32_t seq = 2; seq <= 5; ++seq) {
        ASSERT_TRUE(f.PublishTarget(seq, altitude_and_down, 0.f, 0.f, 2.0f));
    }
    state = f.Latest();
    EXPECT_EQ(state.velocity_valid_mask, common::kVelocityValidAll);
}

TEST(TargetEstimatorVelocityValidityTest, TargetResetClearsVelocityValidity) {
    VelocityValidityFixture f;
    ASSERT_TRUE(f.Start());
    const uint32_t altitude_only = 1U << 0U;
    for (uint32_t seq = 1; seq <= 5; ++seq) {
        ASSERT_TRUE(f.PublishTarget(seq, altitude_only, 0.f, 0.f, 0.f));
    }
    EXPECT_EQ(f.Latest().velocity_valid_mask, common::kVelocityValidAll);

    // target_id 变化 → 滤波器重置；新目标重新累计 5 次前不可用。
    ASSERT_TRUE(f.PublishTarget(6, altitude_only, 0.f, 0.f, 0.f, 99));
    const auto state = f.Latest();
    EXPECT_EQ(state.target_id, 99U);
    EXPECT_EQ(state.velocity_valid_mask, 0U);
}

// 回归（P1-03）：
// 1) 即使 10Hz 快照 header.receive_time_ms 新鲜，只要 attitude_time_ms 超过
//    flight_state_max_age_ms，视觉融合必须拒绝（防止僵死姿态反投影）；
// 2) 视觉观测落后于最新快照时，应按 obs_time_ms 从历史快照插值对齐位姿。
TEST(TargetEstimatorFusionTest,
     VisualFusionRejectsStaleAttitudeTimestampAndAlignsPoseToObservationTime) {
    auto cfg = MakeFusionConfig();
    cfg.visual.flight_state_max_age_ms = std::chrono::milliseconds(150);
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.InitByGroundTarget();

    // 1) 快照接收时间新鲜，但 attitude_time_ms 滞后 400ms → 必须拒绝。
    const uint64_t now = NowMs();
    auto stale_att = MakeFlightFull();
    stale_att.header.receive_time_ms = now;
    stale_att.attitude_time_valid = true;
    stale_att.attitude_time_ms = now - 400;
    stale_att.local_position_time_valid = true;
    stale_att.local_position_time_ms = now;
    ASSERT_TRUE(f.flight
                    .Publish(std::make_shared<const common::FlightStateSnapshot>(
                        stale_att))
                    .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    f.PublishVisual(MakeVisual(1, 5.0F, 0.0F, 0.0F, now));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U)
        << "底层 ATTITUDE 时间戳超龄时不得以 10Hz 快照发布时间放行视觉融合";

    // 2) 推入 t0(x=0) 与 t1=t0+100(x=10) 两帧健康快照，再发 obs_time=t0+50、z=5m：
    //    对齐后自机 x≈5.0 → 目标北向应靠近 10.0m（若用最新帧 x=10 则会被拉到 15m）。
    const uint64_t t1 = NowMs();
    const uint64_t t0 = t1 - 100;
    auto snap0 = MakeFlightFull();
    snap0.local_x_m = 0.0F;
    snap0.header.receive_time_ms = t0;
    snap0.attitude_time_valid = true;
    snap0.attitude_time_ms = t0;
    snap0.local_position_time_valid = true;
    snap0.local_position_time_ms = t0;
    auto snap1 = MakeFlightFull();
    snap1.local_x_m = 10.0F;
    snap1.header.receive_time_ms = t1;
    snap1.attitude_time_valid = true;
    snap1.attitude_time_ms = t1;
    snap1.local_position_time_valid = true;
    snap1.local_position_time_ms = t1;
    ASSERT_TRUE(
        f.flight
            .Publish(std::make_shared<const common::FlightStateSnapshot>(snap0))
            .accepted);
    ASSERT_TRUE(
        f.flight
            .Publish(std::make_shared<const common::FlightStateSnapshot>(snap1))
            .accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    // 地面站初始在原点(0,0)，视觉 obs_time=t0+50（落在两帧正中），z=5m → 对齐观测北向=10m。
    f.PublishVisual(MakeVisual(2, 5.0F, 0.0F, 0.0F, t0 + 50));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    EXPECT_NEAR(f.estimator.LastVisualInnovationM(), 10.0, 0.8)
        << "视觉观测应按 obs_time_ms 插值对齐到 x≈5m（观测北向≈10m），而非最新帧 x=10m（15m）";
    f.estimator.Stop();
}

// 2026-12-24：交接门禁使用的视觉创新必须包含高度分量，并且诊断值会过期；
// 只水平接近但高度严重不符的观测应当被拒收，旧成功值不得长期放行。
TEST(TargetEstimatorFusionTest, FreshInnovationIncludesVerticalAndExpires) {
    TargetEstimatorConfig cfg = MakeFusionConfig();
    cfg.visual.max_innovation_m = 6.0;
    cfg.visual.innovation_max_age_ms = std::chrono::milliseconds(300);
    FusionFixture f(cfg);
    ASSERT_TRUE(f.estimator.Start());
    f.PublishFlight();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    // 地面站目标位于原点、高度有效且比本机低 20m → 滤波器垂直状态有效。
    auto target = MakeTarget(1);
    target.latitude_1e7 = 300000000;
    target.longitude_1e7 = 1200000000;
    ASSERT_TRUE(f.ground
                    .Publish(std::make_shared<const common::GroundStationTarget>(
                        target))
                    .accepted);
    ASSERT_TRUE(f.WaitGroundUpdates(1));

    // 水平只偏 0.5m，但高度落在同高（垂直创新约 20m）→ 三维创新超限必须拒收。
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(1, 0.5F, 0.0F, 0.0F));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    EXPECT_EQ(f.estimator.VisualUpdateCount(), 0U);
    EXPECT_TRUE(std::isnan(f.estimator.LastVisualInnovationM()));
    EXPECT_TRUE(std::isnan(f.estimator.FreshVisualInnovationM(NowMs())));

    // 高度与滤波器预测一致（相机 y=-20m → 目标在下方 20m）→ 正常接受。
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    f.PublishFlight();
    f.PublishVisual(MakeVisual(2, 0.5F, 0.0F, -20.0F));
    ASSERT_TRUE(f.WaitVisualUpdates(1));
    const double horizontal = f.estimator.LastVisualInnovationM();
    EXPECT_TRUE(std::isfinite(horizontal));
    const double fresh3d = f.estimator.FreshVisualInnovationM(NowMs());
    ASSERT_TRUE(std::isfinite(fresh3d));
    EXPECT_GE(fresh3d + 1e-6, std::fabs(horizontal));
    // 诊断值超过 innovation_max_age_ms 后必须返回 NaN（不能再放行门禁）。
    EXPECT_TRUE(std::isnan(f.estimator.FreshVisualInnovationM(NowMs() + 400)));
    f.estimator.Stop();
}

}  // namespace
}  // namespace drone::perception
