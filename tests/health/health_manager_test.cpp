#include "health/health_manager.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace {

class SequenceCpuLoadProvider final : public drone::health::ICpuLoadProvider {
public:
    explicit SequenceCpuLoadProvider(std::vector<drone::health::CpuLoadSample> samples)
        : samples_(std::move(samples)) {}

    drone::health::CpuLoadSample Sample() override {
        if (index_ >= samples_.size()) {
            return samples_.back();
        }
        return samples_[index_++];
    }

    void Reset() override { index_ = 0; }

private:
    std::vector<drone::health::CpuLoadSample> samples_;
    std::size_t index_ = 0;
};

std::uint64_t SteadyNowMs() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

bool WaitForSnapshot(drone::common::Topic<drone::common::HealthStatus>::Subscription& subscription,
                     std::uint32_t expected_freshness_bits,
                     std::uint32_t expected_link_bits,
                     std::uint32_t expected_device_bits,
                     std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (const auto message = subscription.TryTake(); message.has_value()) {
            if ((*message)->data_freshness_bits == expected_freshness_bits &&
                (*message)->link_health_bits == expected_link_bits &&
                (*message)->device_health_bits == expected_device_bits) {
                return true;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    return false;
}

}  // namespace

TEST(HealthManagerTest, ProcStatProviderCalculatesCpuLoadFromCounterDelta) {
    const auto path = std::filesystem::temp_directory_path() / "drone_proc_stat_test.txt";
    {
        std::ofstream output(path);
        output << "cpu 100 0 100 800 0 0 0 0 0 0\n";
    }
    drone::health::ProcStatCpuLoadProvider provider(path.string());
    EXPECT_EQ(provider.Sample().status, drone::health::CpuLoadSampleStatus::kWarmup);

    {
        std::ofstream output(path);
        output << "cpu 150 0 150 900 0 0 0 0 0 0\n";
    }
    const auto sample = provider.Sample();
    EXPECT_EQ(sample.status, drone::health::CpuLoadSampleStatus::kValid);
    EXPECT_FLOAT_EQ(sample.load_pct, 50.f);
    std::filesystem::remove(path);
}

TEST(HealthManagerTest, PublishesInjectedCpuLoadAndMarksWarmupUnknown) {
    auto provider = std::make_unique<SequenceCpuLoadProvider>(
        std::vector<drone::health::CpuLoadSample>{
            {drone::health::CpuLoadSampleStatus::kWarmup, 0.f},
            {drone::health::CpuLoadSampleStatus::kValid, 37.5f}});
    drone::health::HealthManager manager(std::move(provider),
                                         std::chrono::milliseconds(10));
    auto subscription = manager.Output().Subscribe(16);
    ASSERT_TRUE(manager.Start());

    bool saw_unknown = false;
    bool saw_valid = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline && !saw_valid) {
        if (const auto message = subscription.TryTake(); message.has_value()) {
            saw_unknown |= std::isnan((*message)->cpu_load_pct);
            saw_valid |= std::fabs((*message)->cpu_load_pct - 37.5f) < 0.01f;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    EXPECT_TRUE(saw_unknown);
    EXPECT_TRUE(saw_valid);
}

TEST(HealthManagerTest, RegistersSourcesAndPublishesHealthySnapshot) {
    drone::health::HealthManager manager;
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kPx4, 500));
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kYolo, 500));

    auto subscription = manager.Output().Subscribe(8);
    manager.ReportData(drone::health::source_names::kPx4, SteadyNowMs());
    manager.ReportData(drone::health::source_names::kYolo, SteadyNowMs());
    ASSERT_TRUE(manager.Start());

    ASSERT_TRUE(WaitForSnapshot(subscription,
                                0,
                                1U << 1U,
                                1U << 1U,
                                std::chrono::milliseconds(300)));
    EXPECT_EQ(manager.ErrorCount(), 0U);
}

TEST(HealthManagerTest, ActiveErrorSetsBitAndNewerDataClearsIt) {
    drone::health::HealthManager manager;
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kCamera, 500));
    auto subscription = manager.Output().Subscribe(16);
    manager.ReportData(drone::health::source_names::kCamera, SteadyNowMs());
    ASSERT_TRUE(manager.Start());

    const auto wait_error_bits = [&](std::uint32_t expected) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(500);
        while (std::chrono::steady_clock::now() < deadline) {
            if (const auto message = subscription.TryTake(); message.has_value()) {
                if ((*message)->error_bits == expected) {
                    return true;
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        return false;
    };

    const std::uint64_t error_time = SteadyNowMs();
    manager.ReportError(drone::health::source_names::kCamera, error_time);
    ASSERT_TRUE(wait_error_bits(drone::health::error_bits::kCamera));

    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    manager.ReportData(drone::health::source_names::kCamera, SteadyNowMs());
    EXPECT_TRUE(wait_error_bits(0));
}

TEST(HealthManagerTest, FirstPacketGraceAvoidsImmediateStartupTimeout) {
    drone::health::HealthManager manager(
        std::unique_ptr<drone::health::ICpuLoadProvider>{},
        std::chrono::milliseconds(1000), std::chrono::milliseconds(200));
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kCamera, 200));
    auto subscription = manager.Output().Subscribe(4);
    ASSERT_TRUE(manager.Start());

    const auto message = subscription.WaitTakeFor(std::chrono::milliseconds(100));
    ASSERT_TRUE(message.has_value());
    EXPECT_EQ((*message)->data_freshness_bits, 0U);
    EXPECT_EQ(manager.TimeoutEventCount(), 0U);
}

TEST(HealthManagerTest, ReportsMissingDataAsTimeoutAndRecovers) {
    drone::health::HealthManager manager(
        std::unique_ptr<drone::health::ICpuLoadProvider>{},
        std::chrono::milliseconds(1000), std::chrono::milliseconds(20));
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kCamera, 20));

    auto subscription = manager.Output().Subscribe(16);
    ASSERT_TRUE(manager.Start());

    ASSERT_TRUE(WaitForSnapshot(subscription,
                                1U << 0U,
                                0,
                                0,
                                std::chrono::milliseconds(500)));
    EXPECT_EQ(manager.TimeoutEventCount(), 1U);

    manager.ReportData(drone::health::source_names::kCamera, SteadyNowMs());
    ASSERT_TRUE(WaitForSnapshot(subscription,
                                0,
                                1U << 0U,
                                0,
                                std::chrono::milliseconds(300)));
}

TEST(HealthManagerTest, RejectsUnknownDuplicateAndRuntimeRegistration) {
    drone::health::HealthManager manager;
    EXPECT_FALSE(manager.RegisterSource("unknown", 100));
    EXPECT_FALSE(manager.RegisterSource(drone::health::source_names::kPx4, 0));
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kPx4, 100));
    EXPECT_FALSE(manager.RegisterSource(drone::health::source_names::kPx4, 100));
    EXPECT_GE(manager.ErrorCount(), 3U);

    ASSERT_TRUE(manager.Start());
    EXPECT_FALSE(manager.RegisterSource(drone::health::source_names::kYolo, 100));
    EXPECT_GE(manager.ErrorCount(), 4U);
}

TEST(HealthManagerTest, RejectsUnregisteredAndFutureReports) {
    drone::health::HealthManager manager;
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kPx4, 100));

    manager.ReportData("unknown", SteadyNowMs());
    manager.ReportData(drone::health::source_names::kPx4, SteadyNowMs() + 1000);
    EXPECT_EQ(manager.ErrorCount(), 2U);
}

TEST(HealthManagerTest, StartStopAndRestartAreIdempotent) {
    drone::health::HealthManager manager;
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kVideo, 100));
    ASSERT_TRUE(manager.Start());
    EXPECT_TRUE(manager.Start());
    EXPECT_TRUE(manager.IsRunning());

    manager.Stop();
    manager.Stop();
    EXPECT_FALSE(manager.IsRunning());

    EXPECT_TRUE(manager.Start());
    EXPECT_TRUE(manager.IsRunning());
    manager.Stop();
}

namespace {

// HealthStatus::enabled_bits 位布局（2026-11-18，65012）：
// bit0~7 = 链路来源，**与 link_health_bits 同号**（bit0 摄像头、bit1 PX4、
// bit2 地面站、bit3 激光测距预留、bit4 图传）；bit8~15 = 设备来源，
// 编号 = 8 + device_health_bits 位号（bit8 解码器、bit9 NPU/YOLO）。
// 产品侧常量在 src/health/health_manager.cpp 的匿名命名空间里，未导出到
// 头文件，这里按协议布局显式定义，防止把设备位误当成 bit0/bit1。
constexpr std::uint32_t kEnabledCameraBit = 1U << 0U;
constexpr std::uint32_t kEnabledPx4Bit = 1U << 1U;
constexpr std::uint32_t kEnabledGroundStationBit = 1U << 2U;
constexpr std::uint32_t kEnabledVideoBit = 1U << 4U;
constexpr std::uint32_t kEnabledDecoderBit = 1U << 8U;
constexpr std::uint32_t kEnabledYoloBit = 1U << 9U;

/// 等待满足谓词的健康快照（跳过周期快照与上报触发的旧快照）。
template <typename Predicate>
bool WaitForHealthSnapshot(
    drone::common::Topic<drone::common::HealthStatus>::Subscription& subscription,
    Predicate predicate, std::chrono::milliseconds timeout,
    drone::common::HealthStatus* snapshot = nullptr) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (const auto message = subscription.TryTake(); message.has_value()) {
            if (predicate(**message)) {
                if (snapshot != nullptr) {
                    *snapshot = **message;
                }
                return true;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    return false;
}

}  // namespace

// 2026-11-18（65012）：enabled_bits 的语义是"该来源**已注册**"，与健康无关。
// 注册 camera（链路）与 video_decoder（设备）后，enabled_bits 必须同时置位
// bit0（链路来源与 link_health_bits 同号）与 bit8（设备来源 = 8 + 位号）；
// 未注册的 YOLO 不得出现 bit9，未注册的地面站/图传也不得出现对应位。
TEST(HealthManagerTest, EnabledBitsMarkRegisteredLinkAndDeviceSources) {
    drone::health::HealthManager manager;
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kCamera, 500));
    ASSERT_TRUE(
        manager.RegisterSource(drone::health::source_names::kVideoDecoder, 500));

    auto subscription = manager.Output().Subscribe(16);
    manager.ReportData(drone::health::source_names::kCamera, SteadyNowMs());
    manager.ReportData(drone::health::source_names::kVideoDecoder, SteadyNowMs());
    ASSERT_TRUE(manager.Start());

    drone::common::HealthStatus snapshot{};
    ASSERT_TRUE(WaitForHealthSnapshot(
        subscription,
        [](const drone::common::HealthStatus& value) {
            // 先等到两源都健康的周期快照：enabled 位不能靠错误位/超时位顺带断言。
            return value.link_health_bits == (1U << 0U) &&
                   value.device_health_bits == (1U << 0U);
        },
        std::chrono::milliseconds(500), &snapshot));

    EXPECT_EQ(snapshot.enabled_bits & kEnabledCameraBit, kEnabledCameraBit)
        << "摄像头已注册：bit0 必须置位";
    EXPECT_EQ(snapshot.enabled_bits & kEnabledDecoderBit, kEnabledDecoderBit)
        << "解码器已注册：设备来源编号 = 8 + device_health_bits 位号，必须置 bit8";
    EXPECT_EQ(snapshot.enabled_bits & kEnabledYoloBit, 0U)
        << "YOLO 未注册：bit9 必须为 0";
    EXPECT_EQ(snapshot.enabled_bits & kEnabledPx4Bit, 0U);
    EXPECT_EQ(snapshot.enabled_bits & kEnabledGroundStationBit, 0U)
        << "地面站未注册：bit2 必须为 0";
    EXPECT_EQ(snapshot.enabled_bits & kEnabledVideoBit, 0U);
    manager.Stop();
}

// 再注册 YOLO 后 enabled_bits 必须出现 bit9；整张位图恰好等于已注册的
// 解码器 bit8 + YOLO bit9，不残留任何链路位。
TEST(HealthManagerTest, EnabledBitsIncludeYoloAfterRegistration) {
    drone::health::HealthManager manager;
    ASSERT_TRUE(
        manager.RegisterSource(drone::health::source_names::kVideoDecoder, 500));
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kYolo, 500));

    auto subscription = manager.Output().Subscribe(16);
    manager.ReportData(drone::health::source_names::kVideoDecoder, SteadyNowMs());
    manager.ReportData(drone::health::source_names::kYolo, SteadyNowMs());
    ASSERT_TRUE(manager.Start());

    drone::common::HealthStatus snapshot{};
    ASSERT_TRUE(WaitForHealthSnapshot(
        subscription,
        [](const drone::common::HealthStatus& value) {
            return value.device_health_bits == ((1U << 0U) | (1U << 1U));
        },
        std::chrono::milliseconds(500), &snapshot));

    EXPECT_EQ(snapshot.enabled_bits & kEnabledYoloBit, kEnabledYoloBit)
        << "注册 YOLO 后 bit9 必须置位";
    EXPECT_EQ(snapshot.enabled_bits, kEnabledDecoderBit | kEnabledYoloBit)
        << "只注册解码器与 YOLO：enabled_bits 不得混入链路位";
    manager.Stop();
}

// 本字段存在的理由（2026-11-18）：同一个 65012 快照里，enabled_bits 回答
// "装了没有"，link/device_health_bits 回答"现在好不好"。摄像头一直不上报
// （超时）、解码器 ReportError（坏了）时，两者必须**同时**出现且**不同**：
//   enabled_bits：bit0、bit8 仍然置位（"装了但坏了"）；
//   link_health_bits：bit0=0；device_health_bits：bit0=0。
// 旧界面把"没启 RKNN、没接双目"显示成红色异常，就是因为没有这层区分。
TEST(HealthManagerTest, EnabledBitsStaySetWhileHealthBitsClearOnTimeoutAndError) {
    // 20ms 源超时 + 20ms 首包宽限：用例内即可进入"已注册但一直不上报"的正式超时。
    drone::health::HealthManager manager(
        std::unique_ptr<drone::health::ICpuLoadProvider>{},
        std::chrono::milliseconds(1000), std::chrono::milliseconds(20));
    ASSERT_TRUE(manager.RegisterSource(drone::health::source_names::kCamera, 20));
    ASSERT_TRUE(
        manager.RegisterSource(drone::health::source_names::kVideoDecoder, 20));

    auto subscription = manager.Output().Subscribe(32);
    ASSERT_TRUE(manager.Start());
    // 解码器走"活动错误"路径；时间必须取单调时钟，才通过"未来时间"校验。
    manager.ReportError(drone::health::source_names::kVideoDecoder, SteadyNowMs());

    drone::common::HealthStatus snapshot{};
    ASSERT_TRUE(WaitForHealthSnapshot(
        subscription,
        [](const drone::common::HealthStatus& value) {
            return value.enabled_bits == (kEnabledCameraBit | kEnabledDecoderBit) &&
                   value.link_health_bits == 0U && value.device_health_bits == 0U &&
                   (value.data_freshness_bits & kEnabledCameraBit) != 0U &&
                   (value.error_bits & drone::health::error_bits::kVideoDecoder) != 0U;
        },
        std::chrono::milliseconds(1000), &snapshot));

    // 关键断言：enabled 位仍亮（装了），健康位为 0（坏了/没数据）。
    EXPECT_EQ(snapshot.enabled_bits & kEnabledCameraBit, kEnabledCameraBit)
        << "摄像头已注册但超时：enabled_bits 的 bit0 仍须置位";
    EXPECT_EQ(snapshot.enabled_bits & kEnabledDecoderBit, kEnabledDecoderBit)
        << "解码器已注册但报错：enabled_bits 的 bit8 仍须置位";
    EXPECT_EQ(snapshot.link_health_bits & (1U << 0U), 0U)
        << "超时的摄像头不得出现在 link_health_bits";
    EXPECT_EQ(snapshot.device_health_bits & (1U << 0U), 0U)
        << "报错的解码器不得出现在 device_health_bits";
    EXPECT_NE(snapshot.data_freshness_bits & (1U << 0U), 0U)
        << "链路超时证据：data_freshness_bits 的 bit0 应置位";
    EXPECT_NE(snapshot.error_bits & drone::health::error_bits::kVideoDecoder, 0U)
        << "设备报错证据：error_bits 的解码器位应置位";
    EXPECT_EQ(snapshot.enabled_bits & kEnabledYoloBit, 0U);
    EXPECT_EQ(snapshot.enabled_bits & kEnabledGroundStationBit, 0U);
    EXPECT_GE(snapshot.timeout_event_count, 1U)
        << "一直不上报应累计超时事件";
    EXPECT_GE(manager.TimeoutEventCount(), 1U);
    manager.Stop();
}
