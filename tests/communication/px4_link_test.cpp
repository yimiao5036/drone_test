#include "communication/px4_link.h"

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "communication/mavlink_handler.h"

namespace px4_link_test_hooks {

// 确定性阻塞钩子：仅在 px4_link_test 定义同名 extern "C" 强符号，覆盖
// px4_link.cpp 的 weak 声明；生产可执行不定义弱符号，路径完全不受影响。
class BlockingHook {
public:
    void Arm() {
        std::lock_guard<std::mutex> lock(mutex_);
        entered_ = false;
        release_ = false;
        armed_.store(true, std::memory_order_release);
    }

    bool WaitUntilEntered(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, timeout, [this] { return entered_; });
    }

    void Release() {
        std::lock_guard<std::mutex> lock(mutex_);
        release_ = true;
        cv_.notify_all();
    }

    void Reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        armed_.store(false, std::memory_order_release);
        entered_ = false;
        release_ = true;
        cv_.notify_all();
    }

    bool EnterAndWaitForRelease() {
        if (!armed_.load(std::memory_order_acquire)) {
            return false;
        }
        std::unique_lock<std::mutex> lock(mutex_);
        if (!armed_.exchange(false, std::memory_order_acq_rel)) {
            return false;
        }
        entered_ = true;
        cv_.notify_all();
        cv_.wait(lock, [this] { return release_; });
        release_ = false;
        entered_ = false;
        return true;
    }

private:
    std::atomic<bool> armed_{false};
    std::mutex mutex_;
    std::condition_variable cv_;
    bool entered_ = false;
    bool release_ = false;
};

inline BlockingHook& CommandWriteHook() {
    static BlockingHook hook;
    return hook;
}

inline BlockingHook& DisconnectPublishHook() {
    static BlockingHook hook;
    return hook;
}

// 记录实际进入 transport 写前钩子的内部命令序号（顺序即发送顺序）。
inline std::mutex& SequenceMutex() {
    static std::mutex mutex;
    return mutex;
}

inline std::vector<uint64_t>& ObservedSequences() {
    static std::vector<uint64_t> sequences;
    return sequences;
}

inline void ResetObservedSequences() {
    std::lock_guard<std::mutex> lock(SequenceMutex());
    ObservedSequences().clear();
}

inline void RecordObservedSequence(uint64_t sequence) {
    std::lock_guard<std::mutex> lock(SequenceMutex());
    ObservedSequences().push_back(sequence);
}

inline std::vector<uint64_t> ObservedSequenceSnapshot() {
    std::lock_guard<std::mutex> lock(SequenceMutex());
    return ObservedSequences();
}

class ScopedHook {
public:
    explicit ScopedHook(BlockingHook& hook) : hook_(hook) { hook_.Reset(); }
    ~ScopedHook() { hook_.Reset(); }
    ScopedHook(const ScopedHook&) = delete;
    ScopedHook& operator=(const ScopedHook&) = delete;

private:
    BlockingHook& hook_;
};

}  // namespace px4_link_test_hooks

// 强符号定义必须位于全局命名空间，才能解析 px4_link.cpp 的 weak 声明。
extern "C" bool DronePx4LinkTestBeforeCommandWrite(uint64_t sequence,
                                                   const uint8_t* /*data*/,
                                                   std::size_t /*size*/) {
    px4_link_test_hooks::RecordObservedSequence(sequence);
    // 被武装时阻塞并注入写失败；未武装时放行真实 transport 写。
    return !px4_link_test_hooks::CommandWriteHook().EnterAndWaitForRelease();
}

extern "C" void DronePx4LinkTestPauseBeforeDisconnectPublish() {
    (void)px4_link_test_hooks::DisconnectPublishHook().EnterAndWaitForRelease();
}

namespace drone::communication {
namespace {

using namespace std::chrono_literals;

class PseudoTerminal final {
public:
    PseudoTerminal() {
        master_fd_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (master_fd_ < 0 || ::grantpt(master_fd_) != 0 || ::unlockpt(master_fd_) != 0) {
            if (master_fd_ >= 0) {
                ::close(master_fd_);
            }
            throw std::runtime_error("创建 PX4 测试伪终端失败");
        }
        const char* name = ::ptsname(master_fd_);
        if (name == nullptr) {
            ::close(master_fd_);
            throw std::runtime_error("读取 PX4 测试伪终端名称失败");
        }
        slave_name_ = name;
    }

    ~PseudoTerminal() {
        if (master_fd_ >= 0) {
            ::close(master_fd_);
        }
    }

    const std::string& SlaveName() const { return slave_name_; }

    /// 关闭主端模拟 USB 串口拔出：从端后续 read/poll 会返回 HUP/EIO。
    void CloseMaster() {
        if (master_fd_ >= 0) {
            ::close(master_fd_);
            master_fd_ = -1;
        }
    }

    bool Write(const std::vector<uint8_t>& data) const {
        std::size_t written = 0;
        while (written < data.size()) {
            pollfd descriptor{};
            descriptor.fd = master_fd_;
            descriptor.events = POLLOUT;
            if (::poll(&descriptor, 1, 100) <= 0) {
                return false;
            }
            const ssize_t count =
                ::write(master_fd_, data.data() + written, data.size() - written);
            if (count <= 0) {
                return false;
            }
            written += static_cast<std::size_t>(count);
        }
        return true;
    }

    /// 收集若干条同 ID 消息。一次 read 可能包含多帧，单条 WaitForMessage 会丢弃
    /// 同批后续帧，参数请求成对发送时必须用本函数。
    bool CollectMessages(uint32_t message_id, std::size_t expected,
                         std::chrono::milliseconds timeout,
                         std::vector<mavlink_message_t>* output) const {
        MavlinkHandler decoder;
        output->clear();
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline && output->size() < expected) {
            pollfd descriptor{};
            descriptor.fd = master_fd_;
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 10) <= 0) {
                continue;
            }

            std::array<uint8_t, 512> buffer{};
            const ssize_t count = ::read(master_fd_, buffer.data(), buffer.size());
            if (count <= 0) {
                continue;
            }
            decoder.Feed(buffer.data(), static_cast<std::size_t>(count),
                         [&](const mavlink_message_t& message) {
                             if (message.msgid == message_id &&
                                 output->size() < expected) {
                                 output->push_back(message);
                             }
                         });
        }
        return output->size() >= expected;
    }

    /// 丢弃当前主端缓冲的全部字节，用于区分断连前后的消息。
    void Drain(std::chrono::milliseconds timeout) const {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            pollfd descriptor{};
            descriptor.fd = master_fd_;
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 10) <= 0) {
                continue;
            }
            std::array<uint8_t, 512> buffer{};
            const ssize_t drained = ::read(master_fd_, buffer.data(), buffer.size());
            (void)drained;
        }
    }

    bool WaitForMessage(uint32_t message_id, std::chrono::milliseconds timeout,
                        mavlink_message_t* output) const {
        MavlinkHandler decoder;
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            pollfd descriptor{};
            descriptor.fd = master_fd_;
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 10) <= 0) {
                continue;
            }

            std::array<uint8_t, 512> buffer{};
            const ssize_t count = ::read(master_fd_, buffer.data(), buffer.size());
            if (count <= 0) {
                continue;
            }

            bool found = false;
            decoder.Feed(buffer.data(), static_cast<std::size_t>(count),
                         [&](const mavlink_message_t& message) {
                             if (!found && message.msgid == message_id) {
                                 found = true;
                                 if (output != nullptr) {
                                     *output = message;
                                 }
                             }
                         });
            if (found) {
                return true;
            }
        }
        return false;
    }

private:
    int master_fd_ = -1;
    std::string slave_name_;
};

Px4LinkConfig MakeConfig(const std::string& device) {
    Px4LinkConfig config;
    config.serial.device = device;
    config.serial.baud_rate = 115200;
    config.serial.read_timeout = 5ms;
    config.serial.write_timeout = 100ms;
    config.onboard_system_id = 1;
    config.onboard_component_id = MAV_COMP_ID_ONBOARD_COMPUTER;
    config.target_system_id = 1;
    config.target_component_id = MAV_COMP_ID_AUTOPILOT1;
    config.mavlink_version = 2;
    config.heartbeat_send_interval = 30ms;
    config.heartbeat_timeout = 100ms;
    config.state_publish_interval = 20ms;
    config.reconnect_interval = 100ms;
    config.command_ack_timeout = 100ms;
    config.setpoint_send_interval = 10ms;
    config.setpoint_timeout = 100ms;
    config.setpoint_queue_capacity = 4;
    return config;
}

std::vector<uint8_t> EncodeCommandAck(MavlinkHandler& encoder, uint16_t command,
                                      uint8_t result) {
    return encoder.Encode(
        [=](mavlink_status_t* status, mavlink_message_t* message) {
            return mavlink_msg_command_ack_pack_status(
                1, MAV_COMP_ID_AUTOPILOT1, status, message, command, result,
                100, 0, 1, MAV_COMP_ID_ONBOARD_COMPUTER);
        });
}

std::vector<uint8_t> EncodePx4Heartbeat(MavlinkHandler& encoder, uint8_t system_id,
                                        uint8_t component_id, bool armed,
                                        uint8_t main_mode, uint8_t sub_mode) {
    const uint8_t base_mode = static_cast<uint8_t>(
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
        (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0));
    const uint32_t custom_mode =
        (static_cast<uint32_t>(main_mode) << 16U) |
        (static_cast<uint32_t>(sub_mode) << 24U);
    return encoder.Encode(
        [=](mavlink_status_t* status, mavlink_message_t* message) {
            return mavlink_msg_heartbeat_pack_status(
                system_id, component_id, status, message,
                MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4, base_mode,
                custom_mode, MAV_STATE_ACTIVE);
        });
}

/// 编码 PARAM_VALUE。param_id 按 MAVLink 约定复制到定长 char[16]，
/// 允许传入正好 16 字节且无 NUL 结尾的参数名。
std::vector<uint8_t> EncodeParamValue(MavlinkHandler& encoder,
                                      const std::string& param_id, float value,
                                      uint16_t param_index = 0) {
    char id[16] = {};
    const std::size_t length =
        param_id.size() < sizeof(id) ? param_id.size() : sizeof(id);
    std::memcpy(id, param_id.data(), length);
    return encoder.Encode(
        [&](mavlink_status_t* status, mavlink_message_t* message) {
            return mavlink_msg_param_value_pack_status(
                1, MAV_COMP_ID_AUTOPILOT1, status, message, id, value,
                MAV_PARAM_TYPE_REAL32, 2, param_index);
        });
}

/// 把已编码的 PARAM_VALUE 追加到待发送字节流。
void AppendParamValue(MavlinkHandler& encoder, std::vector<uint8_t>* output,
                      const std::string& param_id, float value) {
    auto frame = EncodeParamValue(encoder, param_id, value);
    output->insert(output->end(), frame.begin(), frame.end());
}

template <typename Packer>
void AppendEncoded(MavlinkHandler& encoder, std::vector<uint8_t>* output,
                   Packer&& packer) {
    auto frame = encoder.Encode(std::forward<Packer>(packer));
    output->insert(output->end(), frame.begin(), frame.end());
}

bool WaitUntil(const std::function<bool()>& predicate,
               std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) {
            return true;
        }
        std::this_thread::sleep_for(5ms);
    }
    return predicate();
}

TEST(Px4LinkTest, ConfigRejectsInvalidIdentityAndVersion) {
    Px4LinkConfig config;
    config.firmware_version.clear();
    EXPECT_THROW(config.Validate(), std::invalid_argument);

    config.firmware_version = "1.17.0";
    config.onboard_component_id = 0;
    EXPECT_THROW(config.Validate(), std::invalid_argument);

    config.onboard_component_id = MAV_COMP_ID_ONBOARD_COMPUTER;
    config.mavlink_version = 3;
    EXPECT_THROW(config.Validate(), std::invalid_argument);

    config.mavlink_version = 2;
    config.command_queue_capacity = 0;
    EXPECT_THROW(config.Validate(), std::invalid_argument);

    config.command_queue_capacity = 16;
    config.message_interval_requests = {{MAVLINK_MSG_ID_ATTITUDE, 0}};
    EXPECT_THROW(config.Validate(), std::invalid_argument);

    config.message_interval_requests.clear();
    config.parameter_request_interval = 0ms;
    EXPECT_THROW(config.Validate(), std::invalid_argument);

    config.parameter_request_interval = 1000ms;
    config.parameter_timeout = 0ms;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
}

TEST(Px4LinkTest, StartsAndSendsOnboardHeartbeat) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));

    ASSERT_TRUE(link.Start());
    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitForMessage(MAVLINK_MSG_ID_HEARTBEAT, 500ms, &message));
    EXPECT_EQ(message.sysid, 1);
    EXPECT_EQ(message.compid, MAV_COMP_ID_ONBOARD_COMPUTER);

    mavlink_heartbeat_t heartbeat{};
    mavlink_msg_heartbeat_decode(&message, &heartbeat);
    EXPECT_EQ(heartbeat.type, MAV_TYPE_ONBOARD_CONTROLLER);
    EXPECT_EQ(heartbeat.autopilot, MAV_AUTOPILOT_INVALID);

    link.Stop();
    EXPECT_FALSE(link.IsRunning());
}

TEST(Px4LinkTest, Px4HeartbeatConnectsAndPublishesBasicSnapshot) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    auto subscription = link.StateOutput().Subscribe(16);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    bool found_connected_snapshot = false;
    common::FlightStateSnapshot connected_snapshot;
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline) {
        auto message = subscription.WaitTakeFor(50ms);
        if (message && (*message)->connected) {
            connected_snapshot = **message;
            found_connected_snapshot = true;
            break;
        }
    }

    ASSERT_TRUE(found_connected_snapshot);
    EXPECT_TRUE(connected_snapshot.armed);
    EXPECT_EQ(connected_snapshot.base_mode & MAV_MODE_FLAG_SAFETY_ARMED,
              MAV_MODE_FLAG_SAFETY_ARMED);
    EXPECT_EQ(connected_snapshot.flight_mode, 6);
    EXPECT_EQ(connected_snapshot.flight_sub_mode, 0);
    EXPECT_EQ(connected_snapshot.system_status, MAV_STATE_ACTIVE);
    EXPECT_EQ(connected_snapshot.header.source_id, 1);
    EXPECT_EQ(connected_snapshot.header.health, 1);
    EXPECT_GT(link.ReceiveCount(), 0u);

    link.Stop();
}

TEST(Px4LinkTest, HeartbeatTimeoutPublishesDisconnectedState) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 80ms;
    Px4Link link(config);
    auto subscription = link.StateOutput().Subscribe(32);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));
    while (subscription.TryTake()) {
        // 丢弃连接建立前和连接状态的旧快照，只等待本次心跳超时事件。
    }
    ASSERT_TRUE(WaitUntil([&link] { return !link.IsConnected(); }, 500ms));

    bool found_disconnected_snapshot = false;
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline) {
        auto message = subscription.WaitTakeFor(50ms);
        if (message && !(*message)->connected && (*message)->header.sequence > 1) {
            found_disconnected_snapshot = true;
            break;
        }
    }
    EXPECT_TRUE(found_disconnected_snapshot);
    link.Stop();
}

TEST(Px4LinkTest, SerialReadErrorReopensDeviceAndReconnects) {
    // 用符号链接指向 PTY 从端：关闭旧 master 模拟 USB 串口拔出，再把同一个
    // 路径指向新 PTY，验证 Px4Link 关闭旧 fd、按 reconnect_interval 重开并在
    // 新链路心跳到达前保持 disconnected。
    const std::string link_path =
        "/tmp/px4_link_reconnect_" + std::to_string(::getpid());
    struct LinkPathCleanup {
        std::string path;
        ~LinkPathCleanup() { ::unlink(path.c_str()); }
    } cleanup{link_path};
    ::unlink(link_path.c_str());

    PseudoTerminal first;
    ASSERT_EQ(::symlink(first.SlaveName().c_str(), link_path.c_str()), 0);
    auto config = MakeConfig(link_path);
    config.reconnect_interval = 50ms;
    config.heartbeat_timeout = 200ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(first.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    // 旧 PTY master 关闭：读端收到 HUP/EIO，Px4Link 应进入重连并发布断开快照。
    first.CloseMaster();
    ASSERT_TRUE(WaitUntil([&link] { return !link.IsConnected(); }, 1000ms));
    ASSERT_TRUE(WaitUntil([&link] { return !link.LatestState().connected; }, 1000ms));

    PseudoTerminal second;
    ASSERT_EQ(::unlink(link_path.c_str()), 0);
    ASSERT_EQ(::symlink(second.SlaveName().c_str(), link_path.c_str()), 0);

    // 重连成功后才会重新打开新从端；持续发送心跳直到 connected 恢复。
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!link.IsConnected() && std::chrono::steady_clock::now() < deadline) {
        (void)second.Write(EncodePx4Heartbeat(
            px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0));
        std::this_thread::sleep_for(20ms);
    }
    EXPECT_TRUE(link.IsConnected());
    EXPECT_TRUE(link.LatestState().connected);

    link.Stop();
}

TEST(Px4LinkTest, IgnoresHeartbeatFromUnexpectedSystem) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    ASSERT_TRUE(link.Start());

    MavlinkHandler other_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        other_encoder, 2, MAV_COMP_ID_AUTOPILOT1, true, 6, 0)));
    std::this_thread::sleep_for(80ms);

    EXPECT_FALSE(link.IsConnected());
    EXPECT_EQ(link.ReceiveCount(), 0u);
    link.Stop();
}

TEST(Px4LinkTest, TelemetryMessagesPopulateFlightStateSnapshot) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    config.telemetry_timeout = 300ms;
    Px4Link link(config);
    auto subscription = link.StateOutput().Subscribe(64);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0);

    mavlink_extended_sys_state_t extended{};
    extended.landed_state = MAV_LANDED_STATE_ON_GROUND;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_extended_sys_state_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &extended);
    });

    mavlink_gps_raw_int_t gps{};
    gps.fix_type = GPS_FIX_TYPE_3D_FIX;
    gps.satellites_visible = 17;
    gps.eph = 125;   // 1.25m
    gps.epv = 250;   // 2.50m
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_gps_raw_int_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &gps);
    });

    mavlink_global_position_int_t global{};
    global.lat = 311234567;
    global.lon = 1211234567;
    global.alt = 123450;
    global.vx = 120;
    global.vy = -230;
    global.vz = 40;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_global_position_int_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &global);
    });

    mavlink_local_position_ned_t local{};
    local.x = 1.25f;
    local.y = -2.5f;
    local.z = -3.75f;
    local.vx = 4.f;
    local.vy = 5.f;
    local.vz = 6.f;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_local_position_ned_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
    });

    mavlink_attitude_t attitude{};
    attitude.roll = 0.1f;
    attitude.pitch = -0.2f;
    attitude.yaw = 1.3f;
    attitude.rollspeed = 0.11f;
    attitude.pitchspeed = -0.22f;
    attitude.yawspeed = 0.33f;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_attitude_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &attitude);
    });

    mavlink_sys_status_t system_status{};
    system_status.voltage_battery = 12000;
    system_status.current_battery = 123;
    system_status.battery_remaining = 80;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_sys_status_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &system_status);
    });

    mavlink_battery_status_t battery{};
    for (std::size_t index = 0; index < 10; ++index) {
        battery.voltages[index] = std::numeric_limits<uint16_t>::max();
    }
    battery.id = 0;
    battery.voltages[0] = 16000;
    battery.current_battery = 250;
    battery.battery_remaining = 75;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_battery_status_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &battery);
    });

    mavlink_home_position_t home{};
    home.latitude = 312345678;
    home.longitude = 1212345678;
    home.altitude = 100000;
    home.z = -21.5f;  // EKF 局部高度：未锁起飞快照时的退化高度基准
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_home_position_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &home);
    });

    mavlink_gps_global_origin_t origin{};
    origin.latitude = 312300000;
    origin.longitude = 1212300000;
    origin.altitude = 99900;
    origin.time_usec = 123456789;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_gps_global_origin_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &origin);
    });

    mavlink_rc_channels_t rc{};
    rc.chancount = 8;
    rc.rssi = 200;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_rc_channels_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &rc);
    });

    mavlink_autopilot_version_t version{};
    version.flight_sw_version = (1u << 24U) | (17u << 16U) | (0u << 8U);
    version.capabilities = MAV_PROTOCOL_CAPABILITY_MAVLINK2;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_autopilot_version_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &version);
    });

    ASSERT_TRUE(terminal.Write(bytes));

    common::FlightStateSnapshot snapshot;
    bool found = false;
    const auto deadline = std::chrono::steady_clock::now() + 800ms;
    while (std::chrono::steady_clock::now() < deadline) {
        auto message = subscription.WaitTakeFor(50ms);
        if (message && (*message)->connected && (*message)->landed_state_valid &&
            (*message)->global_position_valid && (*message)->local_position_valid &&
            (*message)->attitude_valid && (*message)->battery_valid &&
            (*message)->home_valid && (*message)->rc_state_valid &&
            (*message)->ned_ref_valid && (*message)->autopilot_version_valid) {
            snapshot = **message;
            found = true;
            break;
        }
    }

    ASSERT_TRUE(found);
    EXPECT_TRUE(snapshot.landed);
    EXPECT_TRUE(snapshot.gps_state_valid);
    EXPECT_TRUE(snapshot.gps_fix);
    EXPECT_EQ(snapshot.gps_fix_type, GPS_FIX_TYPE_3D_FIX);
    EXPECT_TRUE(snapshot.gps_satellites_valid);
    EXPECT_EQ(snapshot.gps_satellites_visible, 17);
    EXPECT_TRUE(snapshot.gps_accuracy_valid);
    EXPECT_FLOAT_EQ(snapshot.gps_eph_m, 1.25f);
    EXPECT_FLOAT_EQ(snapshot.gps_epv_m, 2.5f);
    EXPECT_EQ(snapshot.latitude_1e7, global.lat);
    EXPECT_EQ(snapshot.longitude_1e7, global.lon);
    EXPECT_EQ(snapshot.altitude_mm, global.alt);
    EXPECT_FLOAT_EQ(snapshot.local_x_m, local.x);
    EXPECT_FLOAT_EQ(snapshot.local_y_m, local.y);
    EXPECT_FLOAT_EQ(snapshot.local_z_m, local.z);
    EXPECT_FLOAT_EQ(snapshot.vx_mps, local.vx);
    EXPECT_FLOAT_EQ(snapshot.roll_rad, attitude.roll);
    EXPECT_FLOAT_EQ(snapshot.pitch_rad, attitude.pitch);
    EXPECT_FLOAT_EQ(snapshot.yaw_rad, attitude.yaw);
    EXPECT_TRUE(snapshot.attitude_rates_valid);
    EXPECT_FLOAT_EQ(snapshot.roll_rate_radps, attitude.rollspeed);
    EXPECT_FLOAT_EQ(snapshot.pitch_rate_radps, attitude.pitchspeed);
    EXPECT_FLOAT_EQ(snapshot.yaw_rate_radps, attitude.yawspeed);
    EXPECT_FLOAT_EQ(snapshot.battery_voltage_v, 16.f);
    EXPECT_TRUE(snapshot.battery_current_valid);
    EXPECT_FLOAT_EQ(snapshot.battery_current_a, 2.5f);
    EXPECT_TRUE(snapshot.battery_remaining_valid);
    EXPECT_FLOAT_EQ(snapshot.battery_remaining_pct, 75.f);
    EXPECT_EQ(snapshot.home_lat_1e7, home.latitude);
    EXPECT_EQ(snapshot.home_lon_1e7, home.longitude);
    EXPECT_EQ(snapshot.home_altitude_mm, home.altitude);
    // HOME_POSITION.z：未观测到解锁上升沿时的退化高度基准
    EXPECT_TRUE(snapshot.home_local_z_valid);
    EXPECT_FLOAT_EQ(snapshot.home_local_z_m, home.z);
    // 2026-12-03 P0-3：建链首条心跳即为 armed=true（未观测过 disarmed→armed 上升沿），
    // 不得把未知高度锁成起飞快照，基准应退化到 HOME_POSITION.z。
    EXPECT_FALSE(snapshot.takeoff_ref_valid);
    ASSERT_TRUE(common::RelativeAltitudeBaseZ(snapshot).has_value());
    EXPECT_DOUBLE_EQ(*common::RelativeAltitudeBaseZ(snapshot),
                     static_cast<double>(home.z));
    // EKF 投影参考锚点（GPS_GLOBAL_ORIGIN）：值与收到计数
    EXPECT_TRUE(snapshot.ned_ref_valid);
    EXPECT_EQ(snapshot.ned_ref_lat_1e7, origin.latitude);
    EXPECT_EQ(snapshot.ned_ref_lon_1e7, origin.longitude);
    EXPECT_EQ(snapshot.ned_ref_alt_mm, origin.altitude);
    EXPECT_EQ(snapshot.ned_ref_received_count, 1U);
    EXPECT_TRUE(snapshot.rc_connected);
    EXPECT_EQ(snapshot.rc_rssi, 200);
    EXPECT_EQ(snapshot.firmware_major, 1);
    EXPECT_EQ(snapshot.firmware_minor, 17);
    EXPECT_EQ(snapshot.firmware_patch, 0);
    EXPECT_EQ(snapshot.autopilot_capabilities,
              static_cast<uint64_t>(MAV_PROTOCOL_CAPABILITY_MAVLINK2));
    EXPECT_EQ(snapshot.header.frame_id, 3);
    EXPECT_EQ(link.MessageReceiveCount(MAVLINK_MSG_ID_ATTITUDE), 1u);
    EXPECT_EQ(link.MessageReceiveCount(MAVLINK_MSG_ID_BATTERY_STATUS), 1u);
    EXPECT_EQ(link.MessageReceiveCount(0xFFFFFFu), 0u);

    link.Stop();
}

TEST(Px4LinkTest, TelemetryValidityExpiresWithoutDisconnectingHeartbeat) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    config.telemetry_timeout = 60ms;
    Px4Link link(config);
    auto subscription = link.StateOutput().Subscribe(64);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    mavlink_local_position_ned_t local{};
    local.x = 10.f;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_local_position_ned_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
    });
    ASSERT_TRUE(terminal.Write(bytes));

    ASSERT_TRUE(WaitUntil([&] {
        while (auto message = subscription.TryTake()) {
            if ((*message)->local_position_valid) {
                return true;
            }
        }
        return false;
    }, 500ms));

    bool found_expired = false;
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline) {
        auto message = subscription.WaitTakeFor(50ms);
        if (message && (*message)->connected && !(*message)->local_position_valid) {
            found_expired = true;
            break;
        }
    }
    EXPECT_TRUE(found_expired);
    EXPECT_TRUE(link.IsConnected());
    link.Stop();
}

TEST(Px4LinkTest, GpsUnknownSatellitesAndAccuracyStayInvalid) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    auto subscription = link.StateOutput().Subscribe(32);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    mavlink_gps_raw_int_t gps{};
    gps.fix_type = GPS_FIX_TYPE_3D_FIX;
    gps.satellites_visible = UINT8_MAX;   // MAVLink 约定：255=未知
    gps.eph = UINT16_MAX;                 // UINT16_MAX=未知
    gps.epv = UINT16_MAX;
    AppendEncoded(encoder, &bytes, [&](mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_gps_raw_int_encode_status(
            1, MAV_COMP_ID_AUTOPILOT1, status, message, &gps);
    });
    ASSERT_TRUE(terminal.Write(bytes));

    common::FlightStateSnapshot snapshot;
    ASSERT_TRUE(WaitUntil([&] {
        while (auto message = subscription.TryTake()) {
            if ((*message)->gps_state_valid) {
                snapshot = **message;
                return true;
            }
        }
        return false;
    }, 500ms));

    EXPECT_TRUE(snapshot.gps_fix);
    EXPECT_FALSE(snapshot.gps_satellites_valid);
    EXPECT_FALSE(snapshot.gps_accuracy_valid);
    link.Stop();
}

TEST(Px4LinkTest, CanRestartAfterStop) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));

    ASSERT_TRUE(link.Start());
    link.Stop();
    ASSERT_TRUE(link.Start());
    EXPECT_TRUE(link.IsRunning());
    link.Stop();
}

TEST(Px4LinkTest, RejectsCommandWhenLinkIsNotConnected) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    EXPECT_FALSE(link.SendCommand(MAV_CMD_COMPONENT_ARM_DISARM,
                                  1.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f));
    EXPECT_EQ(link.ErrorCount(), 0u);
}

TEST(Px4LinkTest, SendsCommandLongAndMatchesFinalAck) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    auto subscription = link.StateOutput().Subscribe(32);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_COMPONENT_ARM_DISARM,
                                 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f));
    mavlink_message_t command_message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, &command_message));
    mavlink_command_long_t command{};
    mavlink_msg_command_long_decode(&command_message, &command);
    EXPECT_EQ(command.command, MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_EQ(command.target_system, 1);
    EXPECT_EQ(command.target_component, MAV_COMP_ID_AUTOPILOT1);
    EXPECT_FLOAT_EQ(command.param1, 1.f);
    EXPECT_FLOAT_EQ(command.param7, 7.f);

    ASSERT_TRUE(terminal.Write(EncodeCommandAck(
        px4_encoder, MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED)));
    ASSERT_TRUE(WaitUntil([&link] { return link.AckMatchCount() == 1; }, 500ms));

    bool found_ack_snapshot = false;
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline) {
        auto message = subscription.WaitTakeFor(50ms);
        if (message &&
            (*message)->last_ack_command == MAV_CMD_COMPONENT_ARM_DISARM) {
            EXPECT_EQ((*message)->last_ack_result, MAV_RESULT_ACCEPTED);
            EXPECT_GT((*message)->last_ack_time_ms, 0u);
            found_ack_snapshot = true;
            break;
        }
    }
    EXPECT_TRUE(found_ack_snapshot);
    EXPECT_EQ(link.AckTimeoutCount(), 0u);
    link.Stop();
}

TEST(Px4LinkTest, CountsCommandAckTimeoutAndContinuesQueue) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.command_ack_timeout = 50ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));
    ASSERT_TRUE(link.SendCommand(MAV_CMD_REQUEST_MESSAGE,
                                 static_cast<float>(MAVLINK_MSG_ID_HOME_POSITION),
                                 0.f, 0.f, 0.f, 0.f, 0.f, 0.f));
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, nullptr));
    EXPECT_TRUE(WaitUntil([&link] { return link.AckTimeoutCount() == 1; }, 500ms));
    link.Stop();
}

TEST(Px4LinkTest, SendsLocalNedPositionSetpointWithYaw) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 3;
    setpoint.header.valid_for_ms = 200;
    setpoint.type = common::SetpointType::kPosition;
    setpoint.x = 1.5f;
    setpoint.y = -2.5f;
    setpoint.z = -3.f;
    setpoint.yaw_deg = 90.f;
    setpoint.use_yaw = true;
    setpoint.valid = true;
    (void)topic.Emplace(setpoint);

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED, 500ms, &message));
    mavlink_set_position_target_local_ned_t target{};
    mavlink_msg_set_position_target_local_ned_decode(&message, &target);
    EXPECT_EQ(target.coordinate_frame, MAV_FRAME_LOCAL_NED);
    EXPECT_FLOAT_EQ(target.x, setpoint.x);
    EXPECT_FLOAT_EQ(target.y, setpoint.y);
    EXPECT_FLOAT_EQ(target.z, setpoint.z);
    EXPECT_FLOAT_EQ(target.vx, 0.f);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE, 0);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE, 0);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_YAW_IGNORE, 0);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE, 0);
    EXPECT_NEAR(target.yaw, 1.57079632679f, 1e-5f);
    EXPECT_GT(link.SetpointSendCount(), 0u);
    link.Stop();
}

TEST(Px4LinkTest, SendsPositionSetpointWithPerAxisFeedforward) {
    // P3：位置型设定值携带 N/E 速度前馈；位置与速度字段同时有效。
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 3;
    setpoint.header.valid_for_ms = 200;
    setpoint.type = common::SetpointType::kPosition;
    setpoint.x = 1.5f;
    setpoint.y = -2.5f;
    setpoint.z = -3.f;
    setpoint.feedforward_vx_mps = 0.5f;
    setpoint.feedforward_vy_mps = -0.25f;
    setpoint.feedforward_vz_mps = 9.f;  // D 未置位：不得生效
    setpoint.feedforward_valid_mask = static_cast<uint8_t>(
        common::kVelocityValidNorth | common::kVelocityValidEast);
    setpoint.valid = true;
    (void)topic.Emplace(setpoint);

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED, 500ms, &message));
    mavlink_set_position_target_local_ned_t target{};
    mavlink_msg_set_position_target_local_ned_decode(&message, &target);
    EXPECT_EQ(target.coordinate_frame, MAV_FRAME_LOCAL_NED);
    EXPECT_FLOAT_EQ(target.x, 1.5f);
    EXPECT_FLOAT_EQ(target.y, -2.5f);
    EXPECT_FLOAT_EQ(target.z, -3.f);
    EXPECT_FLOAT_EQ(target.vx, 0.5f);
    EXPECT_FLOAT_EQ(target.vy, -0.25f);
    EXPECT_FLOAT_EQ(target.vz, 0.f);  // D 轴被忽略
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE, 0);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE, 0);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_VY_IGNORE, 0);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_VZ_IGNORE, 0);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_AX_IGNORE, 0);
    EXPECT_GT(link.SetpointSendCount(), 0u);
    link.Stop();
}

TEST(Px4LinkTest, PositionFeedforwardMaskIsPerAxis) {
    // 仅 N 轴前馈：VY/VZ 必须保持忽略位。
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 3;
    setpoint.header.valid_for_ms = 200;
    setpoint.type = common::SetpointType::kPosition;
    setpoint.x = 1.f;
    setpoint.feedforward_vx_mps = 0.5f;
    setpoint.feedforward_vy_mps = 9.f;  // E 未置位：不得生效
    setpoint.feedforward_valid_mask = common::kVelocityValidNorth;
    setpoint.valid = true;
    (void)topic.Emplace(setpoint);

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED, 500ms, &message));
    mavlink_set_position_target_local_ned_t target{};
    mavlink_msg_set_position_target_local_ned_decode(&message, &target);
    EXPECT_FLOAT_EQ(target.vx, 0.5f);
    EXPECT_FLOAT_EQ(target.vy, 0.f);
    EXPECT_FLOAT_EQ(target.vz, 0.f);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE, 0);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_VY_IGNORE, 0);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_VZ_IGNORE, 0);
    link.Stop();
}

TEST(Px4LinkTest, SendsLocalNedVelocitySetpointWithYawRate) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 3;
    setpoint.header.valid_for_ms = 200;
    setpoint.type = common::SetpointType::kVelocity;
    setpoint.x = 4.f;
    setpoint.y = 5.f;
    setpoint.z = -1.f;
    setpoint.yaw_rate_dps = 30.f;
    setpoint.use_yaw_rate = true;
    setpoint.valid = true;
    (void)topic.Emplace(setpoint);

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED, 500ms, &message));
    mavlink_set_position_target_local_ned_t target{};
    mavlink_msg_set_position_target_local_ned_decode(&message, &target);
    EXPECT_FLOAT_EQ(target.vx, setpoint.x);
    EXPECT_FLOAT_EQ(target.vy, setpoint.y);
    EXPECT_FLOAT_EQ(target.vz, setpoint.z);
    EXPECT_FLOAT_EQ(target.x, 0.f);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE, 0);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE, 0);
    EXPECT_NE(target.type_mask & POSITION_TARGET_TYPEMASK_YAW_IGNORE, 0);
    EXPECT_EQ(target.type_mask & POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE, 0);
    EXPECT_NEAR(target.yaw_rate, 0.52359877559f, 1e-5f);
    link.Stop();
}

TEST(Px4LinkTest, StopsSendingExpiredSetpoint) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    config.setpoint_send_interval = 10ms;
    config.setpoint_timeout = 50ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 3;
    setpoint.type = common::SetpointType::kVelocity;
    setpoint.valid = true;
    (void)topic.Emplace(setpoint);
    ASSERT_TRUE(WaitUntil([&link] { return link.SetpointSendCount() > 0; }, 500ms));

    std::this_thread::sleep_for(120ms);
    const uint64_t after_expiry = link.SetpointSendCount();
    std::this_thread::sleep_for(80ms);
    EXPECT_EQ(link.SetpointSendCount(), after_expiry);
    link.Stop();
}

TEST(Px4LinkTest, RejectsUnsupportedOrAmbiguousSetpoint) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 2;  // 当前只允许 LOCAL_NED=3
    setpoint.type = common::SetpointType::kVelocity;
    setpoint.valid = true;
    (void)topic.Emplace(setpoint);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(link.SetpointSendCount(), 0u);

    setpoint.header.frame_id = 3;
    setpoint.use_yaw = true;
    setpoint.use_yaw_rate = true;
    (void)topic.Emplace(setpoint);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(link.SetpointSendCount(), 0u);
    link.Stop();
}

TEST(Px4LinkTest, RejectsInvalidFeedforwardSetpoints) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    common::Topic<common::Px4Setpoint> topic;
    link.SetInput(topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::Px4Setpoint setpoint;
    setpoint.header.frame_id = 3;
    setpoint.header.valid_for_ms = 200;
    setpoint.type = common::SetpointType::kPosition;
    setpoint.x = 1.f;
    setpoint.y = 2.f;
    setpoint.z = -3.f;
    setpoint.valid = true;

    // 1) 置位轴非有限 → 结构校验拒绝
    setpoint.feedforward_valid_mask = common::kVelocityValidNorth;
    setpoint.feedforward_vx_mps = std::numeric_limits<float>::quiet_NaN();
    (void)topic.Emplace(setpoint);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(link.SetpointSendCount(), 0u);

    // 2) 未知掩码位 → 拒绝
    setpoint.feedforward_valid_mask = 0x80U;
    setpoint.feedforward_vx_mps = 0.5f;
    (void)topic.Emplace(setpoint);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(link.SetpointSendCount(), 0u);

    // 3) 速度型设定值不得携带前馈掩码 → 拒绝
    setpoint.type = common::SetpointType::kVelocity;
    setpoint.feedforward_valid_mask = common::kVelocityValidNorth;
    (void)topic.Emplace(setpoint);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(link.SetpointSendCount(), 0u);

    link.Stop();
}

TEST(Px4LinkTest, LatestStateReflectsPublishedSnapshot) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    ASSERT_TRUE(link.Start());
    EXPECT_FALSE(link.LatestState().connected);  // 未连接时默认快照

    MavlinkHandler encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0)));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 500ms));
    const auto snapshot = link.LatestState();
    EXPECT_TRUE(snapshot.connected);
    EXPECT_TRUE(snapshot.armed);
    link.Stop();
}

TEST(Px4LinkTest, QueuesSafeTelemetryRequestsAfterFirstHeartbeat) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.one_shot_message_requests = {MAVLINK_MSG_ID_AUTOPILOT_VERSION};
    config.message_interval_requests = {
        {MAVLINK_MSG_ID_ATTITUDE, 100000},
    };
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));

    mavlink_message_t first_message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, &first_message));
    mavlink_command_long_t first{};
    mavlink_msg_command_long_decode(&first_message, &first);
    EXPECT_EQ(first.command, MAV_CMD_REQUEST_MESSAGE);
    EXPECT_FLOAT_EQ(first.param1,
                    static_cast<float>(MAVLINK_MSG_ID_AUTOPILOT_VERSION));
    ASSERT_TRUE(terminal.Write(EncodeCommandAck(
        px4_encoder, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_ACCEPTED)));

    mavlink_message_t second_message{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, &second_message));
    mavlink_command_long_t second{};
    mavlink_msg_command_long_decode(&second_message, &second);
    EXPECT_EQ(second.command, MAV_CMD_SET_MESSAGE_INTERVAL);
    EXPECT_FLOAT_EQ(second.param1, static_cast<float>(MAVLINK_MSG_ID_ATTITUDE));
    EXPECT_FLOAT_EQ(second.param2, 100000.f);
    ASSERT_TRUE(terminal.Write(EncodeCommandAck(
        px4_encoder, MAV_CMD_SET_MESSAGE_INTERVAL, MAV_RESULT_ACCEPTED)));

    EXPECT_TRUE(WaitUntil([&link] { return link.AckMatchCount() == 2; }, 500ms));
    EXPECT_EQ(link.AckTimeoutCount(), 0u);
    link.Stop();
}

TEST(Px4LinkTest, AckStatusReportsLatestMatchedAck) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 -0.7f, NAN, NAN, NAN, NAN, NAN, 0.f));
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, nullptr));
    ASSERT_TRUE(terminal.Write(
        EncodeCommandAck(px4_encoder, MAV_CMD_DO_SET_ACTUATOR,
                         MAV_RESULT_ACCEPTED)));
    ASSERT_TRUE(WaitUntil(
        [&link] { return link.AckStatus().matched_count == 1; }, 500ms));

    const auto ack = link.AckStatus();
    EXPECT_EQ(ack.last_command, MAV_CMD_DO_SET_ACTUATOR);
    EXPECT_EQ(ack.last_result, MAV_RESULT_ACCEPTED);
    EXPECT_GT(ack.last_time_ms, 0u);
    EXPECT_EQ(ack.timeout_count, 0u);
    link.Stop();
}

// 回归（最终评审 Important 1）：187 的 ACK 关联独立于全局 last_*；
// 后续 AUTO.LAND/DO_SET_MODE 等 ACK 不得覆盖 187 专用计数与终态。
TEST(Px4LinkTest, AckStatusRetains187AfterUnrelatedAck) {
    PseudoTerminal terminal;
    Px4Link link(MakeConfig(terminal.SlaveName()));
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 -0.7f, NAN, NAN, NAN, NAN, NAN, 0.f));
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, nullptr));
    ASSERT_TRUE(terminal.Write(
        EncodeCommandAck(px4_encoder, MAV_CMD_DO_SET_ACTUATOR,
                         MAV_RESULT_ACCEPTED)));
    ASSERT_TRUE(WaitUntil(
        [&link] { return link.AckStatus().do_set_actuator_ack_count == 1; },
        500ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_MODE,
                                 1.f, 4.f, 6.f, 0.f, 0.f, 0.f, 0.f));
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, nullptr));
    ASSERT_TRUE(terminal.Write(EncodeCommandAck(
        px4_encoder, MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED)));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.AckStatus().last_command == MAV_CMD_DO_SET_MODE;
    }, 500ms));

    const auto ack = link.AckStatus();
    EXPECT_EQ(ack.do_set_actuator_ack_count, 1u);
    EXPECT_EQ(ack.do_set_actuator_last_result, MAV_RESULT_ACCEPTED);
    EXPECT_GT(ack.do_set_actuator_last_time_ms, 0u);
    EXPECT_EQ(ack.last_command, MAV_CMD_DO_SET_MODE);
    link.Stop();
}

TEST(Px4LinkTest, AckStatusReportsTimeoutCommand) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.command_ack_timeout = 50ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));
    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 -0.7f, NAN, NAN, NAN, NAN, NAN, 0.f));
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, nullptr));
    ASSERT_TRUE(WaitUntil(
        [&link] { return link.AckStatus().timeout_count == 1; }, 500ms));

    const auto ack = link.AckStatus();
    EXPECT_EQ(ack.last_timeout_command, MAV_CMD_DO_SET_ACTUATOR);
    link.Stop();
}

TEST(Px4LinkTest, CancelPendingCommandsDropsQueuedCommand) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.command_ack_timeout = 50ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 -0.7f, NAN, NAN, NAN, NAN, NAN, 0.f));
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, nullptr));
    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 0.f, NAN, NAN, NAN, NAN, NAN, 0.f));
    link.CancelPendingCommands();

    // 第一条在途命令超时后，排队的第二条必须已被清掉，不得发出。
    std::this_thread::sleep_for(150ms);
    EXPECT_EQ(terminal.WaitForMessage(
                  MAVLINK_MSG_ID_COMMAND_LONG, 50ms, nullptr),
              false);
    link.Stop();
}

// 取消发生在“取出一条关键命令、但写 transport 阻塞/失败”的窗口：
// 旧实现会在写失败后无条件 push_front，把已取消命令重新排到队首并在之后发出。
// 这里用 weak 测试钩子确定性阻塞写并注入失败，期间 Cancel 并入队新命令；
// 旧命令必须被丢弃，取消后新入队的命令必须正常发出。
TEST(Px4LinkTest, CancelDuringBlockedCommandWriteDropsOldCommandAndSendsNewOne) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 2000ms;
    config.telemetry_timeout = 2000ms;
    config.command_ack_timeout = 1000ms;
    Px4Link link(config);
    px4_link_test_hooks::ScopedHook hook_guard(
        px4_link_test_hooks::CommandWriteHook());
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    px4_link_test_hooks::CommandWriteHook().Arm();
    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 -0.7f, NAN, NAN, NAN, NAN, NAN, 0.f));
    ASSERT_TRUE(
        px4_link_test_hooks::CommandWriteHook().WaitUntilEntered(500ms))
        << "通信线程应已取出旧命令并停在写 transport 的注入点";

    // 旧命令 A 的写被阻塞；B 入队后随即取消，C 在取消返回后入队。
    ASSERT_TRUE(link.SendCommand(MAV_CMD_COMPONENT_ARM_DISARM,
                                 1.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f));
    link.CancelPendingCommands();
    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_MODE,
                                 1.f, 4.f, 6.f, 0.f, 0.f, 0.f, 0.f));

    // 释放注入点：A 的写按失败返回；通信线程必须按取消水印丢弃 A，不得重新入队。
    px4_link_test_hooks::CommandWriteHook().Release();

    mavlink_message_t sent{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, &sent))
        << "取消后新入队的命令必须仍能发出";
    mavlink_command_long_t command{};
    mavlink_msg_command_long_decode(&sent, &command);
    EXPECT_EQ(command.command, MAV_CMD_DO_SET_MODE)
        << "取消窗口内写失败的旧命令不得被重排到新命令之前";
    EXPECT_FLOAT_EQ(command.param1, 1.f);
    EXPECT_FALSE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 150ms, nullptr))
        << "被取消的旧命令 A/B 不得在取消返回后继续发送";
    link.Stop();
}

// 回归（lead 审查）：SendCommand 不得提前递增 next_command_sequence_ 再被
// EnqueueCommand 二次分配；否则连续入队命令的内部序号会跳号。通过测试钩子
// 记录每次真正进入 transport 写前的命令序号，断言连续为 1、2。
TEST(Px4LinkTest, ConsecutiveCommandsUseSequentialInternalSequenceNumbers) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 2000ms;
    config.telemetry_timeout = 2000ms;
    config.command_ack_timeout = 1000ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));
    px4_link_test_hooks::ResetObservedSequences();

    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_MODE,
                                 1.f, 4.f, 6.f, 0.f, 0.f, 0.f, 0.f));
    mavlink_message_t first{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, &first));
    mavlink_command_long_t first_command{};
    mavlink_msg_command_long_decode(&first, &first_command);
    ASSERT_TRUE(terminal.Write(EncodeCommandAck(
        px4_encoder, first_command.command, MAV_RESULT_ACCEPTED)));
    ASSERT_TRUE(WaitUntil([&link] { return link.AckMatchCount() == 1; }, 500ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_DO_SET_ACTUATOR,
                                 -0.7f, NAN, NAN, NAN, NAN, NAN, 0.f));
    mavlink_message_t second{};
    ASSERT_TRUE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 500ms, &second));
    mavlink_command_long_t second_command{};
    mavlink_msg_command_long_decode(&second, &second_command);
    ASSERT_TRUE(terminal.Write(EncodeCommandAck(
        px4_encoder, second_command.command, MAV_RESULT_ACCEPTED)));
    ASSERT_TRUE(WaitUntil([&link] { return link.AckMatchCount() == 2; }, 500ms));

    const auto sequences = px4_link_test_hooks::ObservedSequenceSnapshot();
    ASSERT_EQ(sequences.size(), 2U);
    EXPECT_EQ(sequences[0], 1U) << "首条外部命令内部序号应为 1";
    EXPECT_EQ(sequences[1], 2U)
        << "第二条外部命令内部序号应为 2（不得因双重递增跳号）";
    link.Stop();
}

// ---------------------------------------------------------------------------
// Task 7：PX4 电池参数读取（BAT_LOW_THR / COM_LOW_BAT_ACT）
// ---------------------------------------------------------------------------

std::vector<std::string> DecodeParamRequestIds(
    const std::vector<mavlink_message_t>& requests) {
    std::vector<std::string> ids;
    for (const auto& message : requests) {
        mavlink_param_request_read_t request{};
        mavlink_msg_param_request_read_decode(&message, &request);
        EXPECT_EQ(request.target_system, 1);
        EXPECT_EQ(request.target_component, MAV_COMP_ID_AUTOPILOT1);
        EXPECT_EQ(request.param_index, -1);
        ids.emplace_back(request.param_id,
                         ::strnlen(request.param_id, sizeof(request.param_id)));
    }
    return ids;
}

TEST(Px4LinkTest, RequestsBatteryParametersAfterHeartbeat) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    config.parameter_request_interval = 200ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    std::vector<mavlink_message_t> requests;
    ASSERT_TRUE(terminal.CollectMessages(
        MAVLINK_MSG_ID_PARAM_REQUEST_READ, 2, 500ms, &requests));
    const auto ids = DecodeParamRequestIds(requests);
    EXPECT_NE(std::find(ids.begin(), ids.end(), "BAT_LOW_THR"), ids.end());
    EXPECT_NE(std::find(ids.begin(), ids.end(), "COM_LOW_BAT_ACT"), ids.end());
    link.Stop();
}

TEST(Px4LinkTest, BatteryParameterValuesUpdateSnapshot) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    auto subscription = link.StateOutput().Subscribe(64);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    // PX4 BAT_LOW_THR 为 norm（0.15=15%）；快照统一换算为百分比。
    AppendParamValue(px4_encoder, &bytes, "BAT_LOW_THR", 0.15f);
    AppendParamValue(px4_encoder, &bytes, "COM_LOW_BAT_ACT", 0.f);
    ASSERT_TRUE(terminal.Write(bytes));

    ASSERT_TRUE(WaitUntil([&] {
        const auto state = link.LatestState();
        return state.battery_low_threshold_valid && state.low_battery_action_valid;
    }, 500ms));

    const auto state = link.LatestState();
    EXPECT_TRUE(state.battery_low_threshold_valid);
    EXPECT_FLOAT_EQ(state.battery_low_threshold_pct, 15.f);
    EXPECT_TRUE(state.low_battery_action_valid);
    EXPECT_EQ(state.low_battery_action, 0u);
    EXPECT_GT(state.battery_parameter_time_ms, 0u);
    // 参数回包属于旁路读取，不得占用命令 ACK 通道或污染 ACK 快照。
    EXPECT_EQ(link.AckMatchCount(), 0u);
    EXPECT_EQ(link.AckTimeoutCount(), 0u);
    EXPECT_EQ(state.last_ack_command, 0);

    common::FlightStateSnapshot snapshot;
    bool found = false;
    while (auto message = subscription.WaitTakeFor(50ms)) {
        if ((*message)->battery_low_threshold_valid &&
            (*message)->low_battery_action_valid) {
            snapshot = **message;
            found = true;
            break;
        }
    }
    ASSERT_TRUE(found);
    EXPECT_FLOAT_EQ(snapshot.battery_low_threshold_pct, 15.f);
    EXPECT_EQ(snapshot.low_battery_action, 0u);
    link.Stop();
}

TEST(Px4LinkTest, BatteryParameterTimeoutKeepsInvalid) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 1000ms;
    config.parameter_request_interval = 20ms;
    config.parameter_timeout = 50ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    std::this_thread::sleep_for(200ms);
    const auto state = link.LatestState();
    EXPECT_TRUE(state.connected);
    EXPECT_FALSE(state.battery_low_threshold_valid);
    EXPECT_FALSE(state.low_battery_action_valid);
    // 超时后保持无效，不得用 0 冒充真实参数值。
    EXPECT_FLOAT_EQ(state.battery_low_threshold_pct, 0.f);
    EXPECT_EQ(state.battery_parameter_time_ms, 0u);
    link.Stop();
}

TEST(Px4LinkTest, UnknownParamValueDoesNotChangeBatteryConfiguration) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    // PX4 BAT_LOW_THR 为 norm（0.15=15%）；快照统一换算为百分比。
    AppendParamValue(px4_encoder, &bytes, "BAT_LOW_THR", 0.15f);
    ASSERT_TRUE(terminal.Write(bytes));
    ASSERT_TRUE(WaitUntil(
        [&] { return link.LatestState().battery_low_threshold_valid; }, 500ms));

    // 16 字节且无 NUL 结尾，前缀与 BAT_LOW_THR 相同：不得误匹配。
    ASSERT_TRUE(terminal.Write(
        EncodeParamValue(px4_encoder, "BAT_LOW_THRESHOL", 99.f)));
    std::this_thread::sleep_for(80ms);

    const auto state = link.LatestState();
    EXPECT_TRUE(state.battery_low_threshold_valid);
    EXPECT_FLOAT_EQ(state.battery_low_threshold_pct, 15.f);
    EXPECT_FALSE(state.low_battery_action_valid);
    EXPECT_EQ(state.last_ack_command, 0);
    link.Stop();
}

TEST(Px4LinkTest, DisconnectClearsBatteryParametersAndReconnectRequestsAgain) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 80ms;
    config.parameter_request_interval = 50ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    AppendParamValue(px4_encoder, &bytes, "BAT_LOW_THR", 0.2f);
    AppendParamValue(px4_encoder, &bytes, "COM_LOW_BAT_ACT", 1.f);
    ASSERT_TRUE(terminal.Write(bytes));
    ASSERT_TRUE(WaitUntil([&] {
        const auto state = link.LatestState();
        return state.battery_low_threshold_valid && state.low_battery_action_valid;
    }, 500ms));

    // 不再发送心跳：心跳超时断连后参数有效性必须清除。
    ASSERT_TRUE(WaitUntil([&link] { return !link.IsConnected(); }, 1000ms));
    ASSERT_TRUE(WaitUntil([&] {
        const auto state = link.LatestState();
        return !state.battery_low_threshold_valid && !state.low_battery_action_valid;
    }, 500ms));
    terminal.Drain(100ms);

    // 重连后重新发起参数请求。
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    std::vector<mavlink_message_t> requests;
    ASSERT_TRUE(terminal.CollectMessages(
        MAVLINK_MSG_ID_PARAM_REQUEST_READ, 2, 500ms, &requests));
    const auto ids = DecodeParamRequestIds(requests);
    EXPECT_NE(std::find(ids.begin(), ids.end(), "BAT_LOW_THR"), ids.end());
    EXPECT_NE(std::find(ids.begin(), ids.end(), "COM_LOW_BAT_ACT"), ids.end());
    link.Stop();
}

TEST(Px4LinkTest, StubBatteryParametersAreInvalidByDefault) {
    Px4LinkStub stub;
    const auto state = stub.LatestState();
    EXPECT_FALSE(state.battery_low_threshold_valid);
    EXPECT_FALSE(state.low_battery_action_valid);
    EXPECT_FLOAT_EQ(state.battery_low_threshold_pct, 0.f);
    EXPECT_EQ(state.low_battery_action, 0u);
    EXPECT_EQ(state.battery_parameter_time_ms, 0u);
}

// UDP 对端配成广播地址且传输层未开 SO_BROADCAST：sendto 必然失败（EACCES），
// 用来构造"命令已出队但写失败"的确定性场景，验证命令不丢、按退避重试（A-02）。
TEST(Px4LinkTest, CommandSendRetriesAndKeepsCommandWhenWriteFails) {
    Px4LinkConfig config;
    config.transport = "udp";
    config.udp.bind_address = "127.0.0.1";
    config.udp.bind_port = static_cast<uint16_t>(30000 + (::getpid() % 10000));
    config.udp.remote_address = "255.255.255.255";
    config.udp.remote_port = 14550;
    config.udp.read_timeout = 5ms;
    config.udp.write_timeout = 20ms;
    config.onboard_system_id = 1;
    config.onboard_component_id = MAV_COMP_ID_ONBOARD_COMPUTER;
    config.target_system_id = 1;
    config.target_component_id = MAV_COMP_ID_AUTOPILOT1;
    config.mavlink_version = 2;
    config.heartbeat_send_interval = 1000ms;
    config.heartbeat_timeout = 3000ms;
    config.state_publish_interval = 20ms;
    config.command_ack_timeout = 100ms;
    config.setpoint_send_interval = 200ms;
    config.parameter_request_interval = 2000ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    // 从本机 socket 发 PX4 心跳，让链路进入 connected（接收方向与发送方向互不影响）。
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(fd, 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(0);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &local.sin_addr), 1);
    ASSERT_EQ(::bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)), 0);
    sockaddr_in peer{};
    peer.sin_family = AF_INET;
    peer.sin_port = htons(config.udp.bind_port);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &peer.sin_addr), 1);

    MavlinkHandler px4_encoder;
    const auto heartbeat =
        EncodePx4Heartbeat(px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    ASSERT_EQ(::sendto(fd, heartbeat.data(), heartbeat.size(), 0,
                       reinterpret_cast<sockaddr*>(&peer), sizeof(peer)),
              static_cast<ssize_t>(heartbeat.size()));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 1000ms));

    ASSERT_TRUE(link.SendCommand(MAV_CMD_COMPONENT_ARM_DISARM, 1.f, 0.f, 0.f, 0.f,
                                 0.f, 0.f, 0.f));
    // 首次尝试失败后命令放回队首；之后每 50ms 退避重试一次。
    std::this_thread::sleep_for(150ms);
    const uint64_t before = link.ErrorCount();
    std::this_thread::sleep_for(300ms);
    const uint64_t after = link.ErrorCount();
    // 旧实现：写出失败即丢弃命令，之后不再有该命令的写失败（窗口内只剩心跳等偶发）。
    EXPECT_GE(after - before, 3u);
    // 命令从未真正写进链路，不得进入在途状态，因此不应产生 ACK 超时。
    EXPECT_EQ(link.AckTimeoutCount(), 0u);

    ::close(fd);
    link.Stop();
}

// A-02 语义修正：命令按语义分三类——关键单次命令（保序重试）、内部遥测请求
// （可重放，写失败直接丢弃）、流式设定值（最新值缓存，不重放旧值）。本测试验证
// 内部遥测请求写失败后不再重试、也不占用关键命令的退避窗口；关键命令仍按
// 50ms 退避重试。
TEST(Px4LinkTest, TelemetryRequestDroppedWithoutRetryWhileCriticalCommandRetries) {
    Px4LinkConfig config;
    config.transport = "udp";
    config.udp.bind_address = "127.0.0.1";
    config.udp.bind_port = static_cast<uint16_t>(31000 + (::getpid() % 10000));
    config.udp.remote_address = "255.255.255.255";
    config.udp.remote_port = 14550;
    config.udp.read_timeout = 5ms;
    config.udp.write_timeout = 20ms;
    config.onboard_system_id = 1;
    config.onboard_component_id = MAV_COMP_ID_ONBOARD_COMPUTER;
    config.target_system_id = 1;
    config.target_component_id = MAV_COMP_ID_AUTOPILOT1;
    config.mavlink_version = 2;
    config.heartbeat_send_interval = 1000ms;
    config.heartbeat_timeout = 3000ms;
    config.state_publish_interval = 20ms;
    config.command_ack_timeout = 100ms;
    config.setpoint_send_interval = 200ms;
    // 拉长电池参数请求周期，避免两条参数直写干扰错误计数；只保留一条内部遥测请求。
    config.parameter_request_interval = 60000ms;
    config.parameter_timeout = 120000ms;
    config.one_shot_message_requests = {0U};
    config.message_interval_requests.clear();

    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(fd, 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(0);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &local.sin_addr), 1);
    ASSERT_EQ(::bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)), 0);
    sockaddr_in peer{};
    peer.sin_family = AF_INET;
    peer.sin_port = htons(config.udp.bind_port);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &peer.sin_addr), 1);

    MavlinkHandler px4_encoder;
    const auto heartbeat =
        EncodePx4Heartbeat(px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    ASSERT_EQ(::sendto(fd, heartbeat.data(), heartbeat.size(), 0,
                       reinterpret_cast<sockaddr*>(&peer), sizeof(peer)),
              static_cast<ssize_t>(heartbeat.size()));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 1000ms));

    // 首轮（遥测请求 + 连接瞬间的电池参数直写）先跑完，再对稳态窗口计数：
    // 新实现窗口内只有心跳失败；旧实现每条遥测请求会再重试约 10 次。
    std::this_thread::sleep_for(150ms);
    const uint64_t before = link.ErrorCount();
    std::this_thread::sleep_for(400ms);
    const uint64_t after = link.ErrorCount();
    EXPECT_LE(after - before, 4u);

    // 关键命令仍按 50ms 退避重试，且不会被遥测请求堵住。
    ASSERT_TRUE(link.SendCommand(MAV_CMD_COMPONENT_ARM_DISARM, 1.f, 0.f, 0.f, 0.f,
                                 0.f, 0.f, 0.f));
    const uint64_t before_command = link.ErrorCount();
    std::this_thread::sleep_for(300ms);
    EXPECT_GE(link.ErrorCount() - before_command, 3u);
    // 写失败的命令未进入在途状态，不产生 ACK 超时。
    EXPECT_EQ(link.AckTimeoutCount(), 0u);

    ::close(fd);
    link.Stop();
}

// R1 验收：ALTITUDE 必须读 altitude_monotonic（纯气压计）作为真气压高度源。
// 室外有 GPS 时 PX4 的 altitude_amsl = -local_pos.z + ref_alt（即 EKF 自己），
// 随 EKF 跳变时 BaroAboveTakeoffM() 绝不能跟着跳变；NaN 的 altitude_monotonic 必须忽略。
TEST(Px4LinkTest, AltitudeUsesMonotonicNotAmslForBaroAgl) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    // 先发一条 altitude_monotonic=NaN 的 ALTITUDE：不得把 baro_altitude_valid 置真。
    std::vector<uint8_t> init_bytes = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    mavlink_altitude_t nan_alt{};
    nan_alt.altitude_monotonic = std::numeric_limits<float>::quiet_NaN();
    nan_alt.altitude_amsl = 300.f;
    nan_alt.altitude_relative = 0.f;
    AppendEncoded(encoder, &init_bytes,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &nan_alt);
                  });
    ASSERT_TRUE(terminal.Write(init_bytes));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));
    std::this_thread::sleep_for(60ms);
    EXPECT_FALSE(link.LatestState().baro_altitude_valid);

    // 解锁并在地面发送有效 ALTITUDE（monotonic=300m, amsl=300m）+ LOCAL_POSITION_NED（z=0）。
    std::vector<uint8_t> takeoff_bytes = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0);
    mavlink_local_position_ned_t local{};
    local.z = 0.f;
    AppendEncoded(encoder, &takeoff_bytes,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_local_position_ned_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
                  });
    mavlink_altitude_t ground_alt{};
    ground_alt.altitude_monotonic = 300.f;
    ground_alt.altitude_amsl = 300.f;
    ground_alt.altitude_relative = 0.f;
    AppendEncoded(encoder, &takeoff_bytes,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &ground_alt);
                  });
    ASSERT_TRUE(terminal.Write(takeoff_bytes));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto state = link.LatestState();
        return state.baro_altitude_valid && state.baro_takeoff_ref_valid;
    }, 500ms));
    EXPECT_FLOAT_EQ(link.LatestState().baro_takeoff_ref_monotonic_m, 300.f);

    // 模拟室外 GPS 垂偏导致 EKF / altitude_amsl 跳变 +20m，而纯气压计 altitude_monotonic 仍在 +5m。
    mavlink_altitude_t jump_alt{};
    jump_alt.altitude_monotonic = 305.f;
    jump_alt.altitude_amsl = 325.f;
    jump_alt.altitude_relative = 25.f;
    std::vector<uint8_t> jump_bytes;
    AppendEncoded(encoder, &jump_bytes,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &jump_alt);
                  });
    ASSERT_TRUE(terminal.Write(jump_bytes));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.LatestState().baro_monotonic_m == 305.f;
    }, 500ms));

    const auto state = link.LatestState();
    const auto baro_agl = common::BaroAboveTakeoffM(state);
    ASSERT_TRUE(baro_agl.has_value());
    EXPECT_DOUBLE_EQ(*baro_agl, 5.0)
        << "altitude_amsl 跳变时 BaroAboveTakeoffM() 必须只跟 altitude_monotonic";
    EXPECT_FLOAT_EQ(state.baro_amsl_m, 325.f)
        << "altitude_amsl 仅作诊断字段保留";
    link.Stop();
}

// R1 验收：STATUSTEXT 独立保留最近一条 WARN 及以上告警，绝不被后续 INFO/NOTICE 覆盖；
// 断连时同步清零。
TEST(Px4LinkTest, WarnStatustextNotOverwrittenByInfoAndClearedOnDisconnect) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 120ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    auto encode_status = [&](uint8_t severity, const char* text) {
        mavlink_statustext_t msg{};
        msg.severity = severity;
        std::strncpy(msg.text, text, sizeof(msg.text) - 1);
        return encoder.Encode(
            [&](mavlink_status_t* status, mavlink_message_t* message) {
                return mavlink_msg_statustext_encode_status(
                    1, MAV_COMP_ID_AUTOPILOT1, status, message, &msg);
            });
    };

    std::vector<uint8_t> bytes = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0);
    auto warn_frame = encode_status(MAV_SEVERITY_WARNING,
                                    "[ekf2] primary EKF changed 0 -> 1");
    bytes.insert(bytes.end(), warn_frame.begin(), warn_frame.end());
    ASSERT_TRUE(terminal.Write(bytes));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.LatestState().warn_statustext_valid;
    }, 500ms));
    const auto after_warn = link.LatestState();
    EXPECT_EQ(after_warn.warn_statustext_severity, MAV_SEVERITY_WARNING);
    EXPECT_EQ(after_warn.warn_statustext_text, "[ekf2] primary EKF changed 0 -> 1");
    EXPECT_GT(after_warn.warn_statustext_time_ms, 0u);

    // 紧跟一条 INFO：普通 statustext_* 会更新，但 warn_statustext_* 必须保持原样。
    ASSERT_TRUE(terminal.Write(
        encode_status(MAV_SEVERITY_INFO, "EKF2 IMU0 is using GPS")));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.LatestState().statustext_text == "EKF2 IMU0 is using GPS";
    }, 500ms));
    const auto after_info = link.LatestState();
    EXPECT_TRUE(after_info.warn_statustext_valid);
    EXPECT_EQ(after_info.warn_statustext_severity, MAV_SEVERITY_WARNING);
    EXPECT_EQ(after_info.warn_statustext_text, "[ekf2] primary EKF changed 0 -> 1");
    EXPECT_EQ(after_info.warn_statustext_time_ms, after_warn.warn_statustext_time_ms);

    // 断连后 warn_statustext_* 必须清零。
    ASSERT_TRUE(WaitUntil([&link] { return !link.IsConnected(); }, 600ms));
    const auto disconnected = link.LatestState();
    EXPECT_FALSE(disconnected.warn_statustext_valid);
    EXPECT_TRUE(disconnected.warn_statustext_text.empty());
    EXPECT_EQ(disconnected.warn_statustext_time_ms, 0u);
    link.Stop();
}

// 回归（E）：心跳超时置断开与快照发布之间用确定性钩子停住通信线程。
// 过渡窗口内 IsConnected() 必须与 LatestState().connected 一致（同为 true 或
// 同为 false，不得出现旧实现的 false/true 矛盾），且窗口内已禁止新命令入队；
// 发布后两者同为断开、告警已清，且无任何命令在窗口期间残留发送。
TEST(Px4LinkTest, DisconnectTransitionKeepsConnectionStateConsistent) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 100ms;
    Px4Link link(config);
    px4_link_test_hooks::ScopedHook hook_guard(
        px4_link_test_hooks::DisconnectPublishHook());
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    std::vector<uint8_t> initial = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0);
    mavlink_statustext_t warn{};
    warn.severity = MAV_SEVERITY_WARNING;
    std::strncpy(warn.text, "[ekf2] primary EKF changed 0 -> 1", sizeof(warn.text) - 1);
    AppendEncoded(encoder, &initial,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_statustext_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &warn);
                  });
    ASSERT_TRUE(terminal.Write(initial));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.IsConnected() &&
               link.LatestState().warn_statustext_valid;
    }, 500ms));

    px4_link_test_hooks::DisconnectPublishHook().Arm();
    ASSERT_TRUE(px4_link_test_hooks::DisconnectPublishHook().WaitUntilEntered(500ms))
        << "心跳超时路径应停在断开快照发布前";

    // 过渡窗口：清理内部状态/撤销命令准入已完成，但断开快照尚未发布。
    const bool connected_during = link.IsConnected();
    const auto snapshot_during = link.LatestState();
    EXPECT_EQ(connected_during, snapshot_during.connected)
        << "断开快照发布前 IsConnected 与 LatestState().connected 不得不一致";
    EXPECT_TRUE(connected_during);
    EXPECT_FALSE(link.SendCommand(MAV_CMD_DO_SET_MODE,
                                  1.f, 4.f, 6.f, 0.f, 0.f, 0.f, 0.f))
        << "断连判定生效后（快照发布前）新命令也不得入队残留";

    px4_link_test_hooks::DisconnectPublishHook().Release();
    ASSERT_TRUE(WaitUntil([&link] { return !link.IsConnected(); }, 500ms));
    const auto disconnected = link.LatestState();
    EXPECT_FALSE(disconnected.connected);
    EXPECT_FALSE(disconnected.warn_statustext_valid);
    EXPECT_TRUE(disconnected.warn_statustext_text.empty());
    EXPECT_FALSE(link.SendCommand(MAV_CMD_DO_SET_MODE,
                                  1.f, 4.f, 6.f, 0.f, 0.f, 0.f, 0.f));
    EXPECT_FALSE(terminal.WaitForMessage(
        MAVLINK_MSG_ID_COMMAND_LONG, 100ms, nullptr))
        << "断连窗口内/之后不得有命令残留发送";
    link.Stop();
}

// R1 验收：LOCAL_POSITION_NED（25 Hz）新鲜有效时，GLOBAL_POSITION_INT（5 Hz）
// 不得覆写局部 NED 速度；无新鲜局部位置时允许回退使用全局速度。
TEST(Px4LinkTest, GlobalPositionDoesNotOverwriteFreshLocalVelocity) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    config.telemetry_timeout = 300ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    // 1) 仅有 GLOBAL_POSITION_INT（无 LOCAL_POSITION_NED）：允许填充速度。
    std::vector<uint8_t> global_only = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    mavlink_global_position_int_t global{};
    global.lat = 311234567;
    global.lon = 1211234567;
    global.alt = 100000;
    global.vx = 120;   // 1.2 m/s
    global.vy = -230;  // -2.3 m/s
    global.vz = 40;    // 0.4 m/s
    AppendEncoded(encoder, &global_only,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_global_position_int_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &global);
                  });
    ASSERT_TRUE(terminal.Write(global_only));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.LatestState().global_position_valid;
    }, 500ms));
    EXPECT_FLOAT_EQ(link.LatestState().vx_mps, 1.2f);
    EXPECT_FLOAT_EQ(link.LatestState().vy_mps, -2.3f);
    EXPECT_FLOAT_EQ(link.LatestState().vz_mps, 0.4f);

    // 2) 收到 LOCAL_POSITION_NED 后紧接着再收到 GLOBAL_POSITION_INT：
    //    速度必须保持 LOCAL_POSITION_NED 的值，不得被 GLOBAL_POSITION_INT 覆写。
    std::vector<uint8_t> mixed;
    mavlink_local_position_ned_t local{};
    local.x = 1.f;
    local.y = 2.f;
    local.z = -3.f;
    local.vx = 4.f;
    local.vy = 5.f;
    local.vz = 6.f;
    AppendEncoded(encoder, &mixed,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_local_position_ned_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
                  });
    global.lat = 311234999;  // 用经度变化确认该帧已处理
    global.vx = 999;
    global.vy = -888;
    global.vz = 777;
    AppendEncoded(encoder, &mixed,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_global_position_int_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &global);
                  });
    ASSERT_TRUE(terminal.Write(mixed));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.local_position_valid && s.latitude_1e7 == 311234999;
    }, 500ms));

    const auto state = link.LatestState();
    EXPECT_FLOAT_EQ(state.vx_mps, 4.f);
    EXPECT_FLOAT_EQ(state.vy_mps, 5.f);
    EXPECT_FLOAT_EQ(state.vz_mps, 6.f);
    link.Stop();
}

// 回归用例（2026-12-03 P0-3）：空中建链/重连收到首条 armed=true 心跳时，不得把空中
// 高度误锁为起飞高度/气压基准；只有观测过 disarmed → armed 上升沿且在地面时才锁定。
TEST(Px4LinkTest, AirborneConnectDoesNotLockTakeoffRefWhileGroundArmingDoes) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    config.telemetry_timeout = 500ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    // 1) 首条心跳直接 armed=true + 空中 15m（模拟空中重连/进程重启）
    std::vector<uint8_t> airborne =
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, /*armed=*/true, 6, 0);
    mavlink_local_position_ned_t local{};
    local.z = -15.f;
    AppendEncoded(encoder, &airborne,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_local_position_ned_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
                  });
    mavlink_altitude_t alt{};
    alt.altitude_monotonic = 315.f;
    alt.altitude_relative = 15.f;
    AppendEncoded(encoder, &airborne,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &alt);
                  });
    ASSERT_TRUE(terminal.Write(airborne));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.connected && s.local_position_valid && s.baro_altitude_valid;
    }, 500ms));
    EXPECT_FALSE(link.LatestState().takeoff_ref_valid)
        << "首条心跳即为 armed 不得把空中 15m 锁为起飞基准";
    EXPECT_FALSE(link.LatestState().baro_takeoff_ref_valid)
        << "首条心跳即为 armed 不得把空中气压锁为起飞基准";

    // 2) 落地 disarmed 后再地面解锁（false → true 上升沿）→ 应正常锁定起飞基准
    std::vector<uint8_t> ground_disarmed =
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, /*armed=*/false, 3, 0);
    local.z = -2.5f;
    AppendEncoded(encoder, &ground_disarmed,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_local_position_ned_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
                  });
    alt.altitude_monotonic = 300.f;
    alt.altitude_relative = 0.f;
    AppendEncoded(encoder, &ground_disarmed,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &alt);
                  });
    ASSERT_TRUE(terminal.Write(ground_disarmed));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return !s.armed && std::fabs(s.local_z_m - (-2.5f)) < 1e-3f;
    }, 500ms));

    const auto arm_bytes =
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, /*armed=*/true, 6, 0);
    ASSERT_TRUE(terminal.Write(arm_bytes));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.takeoff_ref_valid && s.baro_takeoff_ref_valid;
    }, 500ms));
    EXPECT_FLOAT_EQ(link.LatestState().takeoff_ref_local_z_m, -2.5f);
    EXPECT_FLOAT_EQ(link.LatestState().baro_takeoff_ref_monotonic_m, 300.f);
    link.Stop();
}

// 回归用例（2026-12-03 P0-4）：ALTITUDE / ESTIMATOR_STATUS / SYS_STATUS / VIBRATION
// 四路遥测在单路断流超过 telemetry_timeout 后必须失效（valid=false），不得永久滞留。
TEST(Px4LinkTest, ExtendedTelemetryStreamsExpireOnTimeout) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 1500ms;
    config.telemetry_timeout = 120ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    std::vector<uint8_t> init =
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, /*armed=*/false, 3, 0);
    mavlink_altitude_t alt{};
    alt.altitude_monotonic = 260.f;
    AppendEncoded(encoder, &init,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &alt);
                  });
    mavlink_estimator_status_t est{};
    est.flags = 1;
    AppendEncoded(encoder, &init,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_estimator_status_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &est);
                  });
    mavlink_sys_status_t sys{};
    sys.onboard_control_sensors_present = 0x3F;
    sys.onboard_control_sensors_health = 0x3F;
    AppendEncoded(encoder, &init,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_sys_status_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &sys);
                  });
    mavlink_vibration_t vib{};
    vib.vibration_z = 2.f;
    AppendEncoded(encoder, &init,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_vibration_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &vib);
                  });
    ASSERT_TRUE(terminal.Write(init));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.baro_altitude_valid && s.estimator_status_valid &&
               s.sensors_status_valid && s.vibration_valid;
    }, 500ms));

    // 只续发心跳不续发四路遥测，超过 telemetry_timeout(120ms) 后四路 valid 必须全清。
    for (int i = 0; i < 4; ++i) {
        std::this_thread::sleep_for(60ms);
        ASSERT_TRUE(terminal.Write(
            EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    }
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return !s.baro_altitude_valid && !s.estimator_status_valid &&
               !s.sensors_status_valid && !s.vibration_valid;
    }, 500ms));
    EXPECT_TRUE(link.IsConnected());
    link.Stop();
}

// 回归（C）：DISTANCE_SENSOR 停更超过 telemetry_timeout 后 distance_valid 必须失效，
// 保留最后测距值/到达时刻供诊断；重新收到有效测距帧后恢复有效并更新读数。
TEST(Px4LinkTest, DistanceSensorValidityExpiresOnTelemetryTimeoutAndRecovers) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 2000ms;
    config.telemetry_timeout = 120ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    std::vector<uint8_t> initial = EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    mavlink_distance_sensor_t sensor{};
    sensor.time_boot_ms = 1;
    sensor.min_distance = 10;
    sensor.max_distance = 3000;
    sensor.current_distance = 123;  // 1.23 m
    sensor.type = MAV_DISTANCE_SENSOR_RADAR;
    sensor.orientation = MAV_SENSOR_ROTATION_PITCH_270;
    sensor.signal_quality = 90;
    AppendEncoded(encoder, &initial,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_distance_sensor_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &sensor);
                  });
    ASSERT_TRUE(terminal.Write(initial));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto state = link.LatestState();
        return state.connected && state.distance_valid;
    }, 500ms));
    const auto valid_state = link.LatestState();
    EXPECT_NEAR(valid_state.distance_m, 1.23f, 1e-3f);
    EXPECT_TRUE(valid_state.distance_time_valid);
    const uint64_t distance_time_ms = valid_state.distance_time_ms;
    ASSERT_GT(distance_time_ms, 0u);

    // 只续发心跳、不续发 DISTANCE_SENSOR，超过 telemetry_timeout(120ms) 后必须失效。
    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(50ms);
        ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
            encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    }
    ASSERT_TRUE(WaitUntil([&link] {
        return !link.LatestState().distance_valid;
    }, 500ms));
    const auto expired = link.LatestState();
    EXPECT_TRUE(expired.connected);
    EXPECT_FALSE(expired.distance_valid);
    EXPECT_NEAR(expired.distance_m, 1.23f, 1e-3f)
        << "超时仅清 valid，最后测距值保留供诊断";
    EXPECT_EQ(expired.distance_time_ms, distance_time_ms);
    EXPECT_TRUE(expired.distance_time_valid);

    // 重新收到有效帧后恢复有效，并更新读数/到达时刻。
    mavlink_distance_sensor_t renewed{};
    renewed.time_boot_ms = 2;
    renewed.min_distance = 20;
    renewed.max_distance = 4000;
    renewed.current_distance = 250;  // 2.50 m
    renewed.type = MAV_DISTANCE_SENSOR_RADAR;
    renewed.orientation = MAV_SENSOR_ROTATION_PITCH_270;
    renewed.signal_quality = 80;
    std::vector<uint8_t> refresh;
    AppendEncoded(encoder, &refresh,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_distance_sensor_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &renewed);
                  });
    ASSERT_TRUE(terminal.Write(refresh));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto state = link.LatestState();
        return state.distance_valid &&
               std::fabs(state.distance_m - 2.50f) < 1e-3f;
    }, 500ms));
    EXPECT_GT(link.LatestState().distance_time_ms, distance_time_ms);
    link.Stop();
}

// 回归用例（2026-12-03 P1-08 & P1-09）：
// 1) 上锁下降沿（armed true->false）清空起飞基准与气压基准；
// 2) CancelPendingCommands() 后紧接 SendCommand() 绝不能把新入队命令误删；
// 3) target_component 不匹配本机（例如发给 QGC）的 COMMAND_ACK 必须被忽略。
TEST(Px4LinkTest, DisarmClearsTakeoffRefsAndCancelDoesNotDeleteLaterSendCommand) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 1500ms;
    config.command_ack_timeout = 500ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    // 1) 地面建链 → 解锁锁基准 → 上锁下降沿应立刻清空基准。
    std::vector<uint8_t> ground =
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0);
    mavlink_local_position_ned_t local{};
    local.z = -1.0f;
    AppendEncoded(encoder, &ground,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_local_position_ned_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
                  });
    mavlink_altitude_t alt{};
    alt.altitude_monotonic = 250.f;
    alt.altitude_relative = 0.f;
    AppendEncoded(encoder, &ground,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_altitude_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &alt);
                  });
    ASSERT_TRUE(terminal.Write(ground));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.connected && s.local_position_valid && s.baro_altitude_valid;
    }, 500ms));

    ASSERT_TRUE(terminal.Write(
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, true, 6, 0)));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.takeoff_ref_valid && s.baro_takeoff_ref_valid;
    }, 500ms));

    ASSERT_TRUE(terminal.Write(
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return !s.armed && !s.takeoff_ref_valid && !s.baro_takeoff_ref_valid;
    }, 500ms))
        << "上锁下降沿必须清空上一架次起飞基准与气压起飞基准";

    // 2) CancelPendingCommands() 后紧接 SendCommand(176) → 176 必须被真实发出，不被延迟清空误删。
    ASSERT_TRUE(
        link.SendCommand(MAV_CMD_COMPONENT_ARM_DISARM, 1.f, 0.f, 0.f, 0.f, 0.f,
                         0.f, 0.f));
    link.CancelPendingCommands();
    ASSERT_TRUE(
        link.SendCommand(MAV_CMD_DO_SET_MODE, 1.f, 4.f, 6.f, 0.f, 0.f, 0.f, 0.f));

    bool saw_do_set_mode = false;
    const auto cmd_deadline = std::chrono::steady_clock::now() + 1000ms;
    while (std::chrono::steady_clock::now() < cmd_deadline && !saw_do_set_mode) {
        mavlink_message_t sent{};
        if (!terminal.WaitForMessage(MAVLINK_MSG_ID_COMMAND_LONG, 100ms, &sent)) {
            continue;
        }
        mavlink_command_long_t cmd{};
        mavlink_msg_command_long_decode(&sent, &cmd);
        if (cmd.command == MAV_CMD_DO_SET_MODE) {
            saw_do_set_mode = true;
        }
    }
    ASSERT_TRUE(saw_do_set_mode)
        << "CancelPendingCommands() 后新入队的 DO_SET_MODE 不得被通信线程延迟清空误删";

    // 3) 先回一条 target_system=255, target_component=190（发给 QGC）的 176 ACK → 必须忽略；
    //    再回一条 target_system=1, target_component=191（发给本机）的 176 ACK → 正常匹配。
    auto encode_ack = [&](uint8_t tgt_sys, uint8_t tgt_comp) {
        std::vector<uint8_t> bytes;
        mavlink_command_ack_t ack{};
        ack.command = MAV_CMD_DO_SET_MODE;
        ack.result = MAV_RESULT_ACCEPTED;
        ack.target_system = tgt_sys;
        ack.target_component = tgt_comp;
        AppendEncoded(encoder, &bytes,
                      [&](mavlink_status_t* status, mavlink_message_t* message) {
                          return mavlink_msg_command_ack_encode_status(
                              1, MAV_COMP_ID_AUTOPILOT1, status, message, &ack);
                      });
        return bytes;
    };
    const uint64_t matched_before = link.AckMatchCount();
    ASSERT_TRUE(terminal.Write(encode_ack(255, 190)));
    std::this_thread::sleep_for(80ms);
    EXPECT_EQ(link.AckMatchCount(), matched_before)
        << "发往其他系统/组件(255/190)的 COMMAND_ACK 不得误匹配本机在途命令";

    ASSERT_TRUE(terminal.Write(encode_ack(config.onboard_system_id,
                                          config.onboard_component_id)));
    ASSERT_TRUE(WaitUntil([&link, matched_before] {
        return link.AckMatchCount() == matched_before + 1;
    }, 500ms));
    link.Stop();
}

// 回归（2026-12-14 审查 #3）：空中 GPS_GLOBAL_ORIGIN 海拔变化时，起飞瞬间锁定的
// takeoff_ref_local_z_m 必须随锚点坐标系同步平移，使 S12/S13a/围栏/EstimatorGuard
// 共用的 EKF 相对起飞高度保持一致（不得用旧基准把高度算偏 Δ）。
TEST(Px4LinkTest, OriginAltitudeShiftKeepsTakeoffRelativeHeightConsistent) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 2000ms;
    config.telemetry_timeout = 2000ms;
    Px4Link link(config);
    ASSERT_TRUE(link.Start());

    MavlinkHandler encoder;
    // 1) 地面未解锁：起飞点 local_z=-2.5m，EKF 锚点海拔 300.0m。
    std::vector<uint8_t> ground =
        EncodePx4Heartbeat(encoder, 1, MAV_COMP_ID_AUTOPILOT1,
                           /*armed=*/false, 3, 0);
    mavlink_local_position_ned_t local{};
    local.z = -2.5f;
    AppendEncoded(encoder, &ground,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_local_position_ned_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &local);
                  });
    mavlink_gps_global_origin_t origin{};
    origin.latitude = 300000000;
    origin.longitude = 1040000000;
    origin.altitude = 300000;  // mm
    origin.time_usec = 123456789;
    AppendEncoded(encoder, &ground,
                  [&](mavlink_status_t* status, mavlink_message_t* message) {
                      return mavlink_msg_gps_global_origin_encode_status(
                          1, MAV_COMP_ID_AUTOPILOT1, status, message, &origin);
                  });
    ASSERT_TRUE(terminal.Write(ground));
    ASSERT_TRUE(WaitUntil([&link] {
        const auto s = link.LatestState();
        return s.connected && s.local_position_valid && s.ned_ref_valid &&
               !s.armed;
    }, 500ms));

    // 2) 地面解锁上升沿 → 锁定起飞基准 -2.5m。
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        encoder, 1, MAV_COMP_ID_AUTOPILOT1, /*armed=*/true, 6, 0)));
    ASSERT_TRUE(WaitUntil([&link] {
        return link.LatestState().takeoff_ref_valid;
    }, 500ms));
    EXPECT_FLOAT_EQ(link.LatestState().takeoff_ref_local_z_m, -2.5f);

    // 3) 上升到相对起飞点 6m：local_z=-8.5m（旧坐标系），锚点海拔不变。
    {
        std::vector<uint8_t> climb;
        mavlink_local_position_ned_t up{};
        up.z = -8.5f;
        AppendEncoded(encoder, &climb,
                      [&](mavlink_status_t* status,
                          mavlink_message_t* message) {
                          return mavlink_msg_local_position_ned_encode_status(
                              1, MAV_COMP_ID_AUTOPILOT1, status, message, &up);
                      });
        ASSERT_TRUE(terminal.Write(climb));
        ASSERT_TRUE(WaitUntil([&link] {
            return std::fabs(link.LatestState().local_z_m + 8.5f) < 1e-3f;
        }, 500ms));
    }
    {
        const auto s = link.LatestState();
        ASSERT_TRUE(s.local_position_valid);
        const auto ekf_ato = common::EkfAboveTakeoffLockedM(s);
        ASSERT_TRUE(ekf_ato.has_value());
        EXPECT_NEAR(*ekf_ato, 6.0, 1e-3);
    }

    // 4) 飞行中锚点海拔抬升 +5m（300→305m）：同一点 local_z 随之 +5m（-8.5→-3.5）。
    //    takeoff_ref_local_z_m 必须平移为 +2.5m，EKF 相对起飞高度仍为 6m。
    {
        std::vector<uint8_t> shifted;
        mavlink_local_position_ned_t air{};
        air.z = -3.5f;
        AppendEncoded(encoder, &shifted,
                      [&](mavlink_status_t* status,
                          mavlink_message_t* message) {
                          return mavlink_msg_local_position_ned_encode_status(
                              1, MAV_COMP_ID_AUTOPILOT1, status, message, &air);
                      });
        mavlink_gps_global_origin_t moved = origin;
        moved.altitude = 305000;  // +5000 mm
        AppendEncoded(encoder, &shifted,
                      [&](mavlink_status_t* status,
                          mavlink_message_t* message) {
                          return mavlink_msg_gps_global_origin_encode_status(
                              1, MAV_COMP_ID_AUTOPILOT1, status, message, &moved);
                      });
        ASSERT_TRUE(terminal.Write(shifted));
        ASSERT_TRUE(WaitUntil([&link] {
            const auto s = link.LatestState();
            return s.ned_ref_valid && s.ned_ref_alt_mm == 305000 &&
                   std::fabs(s.local_z_m + 3.5f) < 1e-3f;
        }, 500ms));
    }
    {
        const auto s = link.LatestState();
        EXPECT_NEAR(s.takeoff_ref_local_z_m, 2.5f, 1e-3f)
            << "起飞基准必须随 EKF 锚点海拔变化同步平移 +5m";
        const auto base = common::RelativeAltitudeBaseZ(s);
        ASSERT_TRUE(base.has_value());
        EXPECT_NEAR(*base, 2.5, 1e-3);
        const auto ekf_locked = common::EkfAboveTakeoffLockedM(s);
        ASSERT_TRUE(ekf_locked.has_value());
        EXPECT_NEAR(*ekf_locked, 6.0, 1e-3);
        const auto ekf_all = common::EkfAboveTakeoffM(s);
        ASSERT_TRUE(ekf_all.has_value());
        EXPECT_NEAR(*ekf_all, 6.0, 1e-3);
    }
    link.Stop();
}

// ============================================================================
// RTCM3 差分注入：PX4 通信线程按 GPS_RTCM_DATA 分片发送
// ============================================================================

TEST(Px4LinkRtcmTest, InjectsSingleUnfragmentedFrameWhenConnected) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    Px4Link link(config);
    common::Topic<common::RtcmFrame> rtcm_topic;
    link.SetRtcmInput(rtcm_topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::RtcmFrame frame;
    frame.seq_id = 0;
    frame.data.assign(64, 0x5a);
    frame.data[0] = 0xd3;
    ASSERT_TRUE(rtcm_topic.Publish(std::make_shared<const common::RtcmFrame>(frame)).accepted);

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitForMessage(MAVLINK_MSG_ID_GPS_RTCM_DATA, 500ms, &message));
    mavlink_gps_rtcm_data_t decoded{};
    mavlink_msg_gps_rtcm_data_decode(&message, &decoded);
    EXPECT_EQ(message.sysid, 1);
    EXPECT_EQ(message.compid, MAV_COMP_ID_ONBOARD_COMPUTER);
    EXPECT_EQ(decoded.flags & 0x01, 0U);
    EXPECT_EQ((decoded.flags >> 3) & 0x1f, 0U);
    EXPECT_EQ(decoded.len, 64U);
    EXPECT_EQ(std::memcmp(decoded.data, frame.data.data(), 64), 0);
    EXPECT_EQ(link.RtcmInjectedFrameCount(), 1U);
    link.Stop();
}

TEST(Px4LinkRtcmTest, FragmentedFrameSendsAllPartsAndZeroLengthTerminatorForExactMultiple) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 5000ms;
    Px4Link link(config);
    common::Topic<common::RtcmFrame> rtcm_topic;
    link.SetRtcmInput(rtcm_topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    // 360 字节整倍数：两片 180 + 一包 len=0 结束片 = 3 条 GPS_RTCM_DATA
    common::RtcmFrame frame;
    frame.data.resize(360);
    for (std::size_t i = 0; i < frame.data.size(); ++i) {
        frame.data[i] = static_cast<uint8_t>((0x21 + i * 3) & 0xff);
    }
    ASSERT_TRUE(rtcm_topic.Publish(std::make_shared<const common::RtcmFrame>(frame)).accepted);

    std::vector<mavlink_message_t> messages;
    ASSERT_TRUE(terminal.CollectMessages(MAVLINK_MSG_ID_GPS_RTCM_DATA, 3, 800ms, &messages))
        << "应收到 3 条 GPS_RTCM_DATA（两片 180 + 一包 len=0 结束片），实际 " << messages.size();
    ASSERT_EQ(messages.size(), 3U);
    std::vector<uint8_t> reassembled;
    for (std::size_t i = 0; i < messages.size(); ++i) {
        mavlink_gps_rtcm_data_t decoded{};
        mavlink_msg_gps_rtcm_data_decode(&messages[i], &decoded);
        EXPECT_EQ(decoded.flags & 0x01, 1U);
        EXPECT_EQ((decoded.flags >> 1) & 0x03, static_cast<uint8_t>(i));
        EXPECT_EQ((decoded.flags >> 3) & 0x1f, 0U);
        EXPECT_EQ(decoded.len, i < 2 ? 180U : 0U);
        reassembled.insert(reassembled.end(), decoded.data, decoded.data + decoded.len);
    }
    EXPECT_EQ(reassembled, frame.data);
    EXPECT_EQ(link.RtcmInjectedFrameCount(), 1U);
    link.Stop();
}

TEST(Px4LinkRtcmTest, DoesNotInjectWhenPx4NotConnected) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    Px4Link link(config);
    common::Topic<common::RtcmFrame> rtcm_topic;
    link.SetRtcmInput(rtcm_topic);
    ASSERT_TRUE(link.Start());

    common::RtcmFrame frame;
    frame.data.assign(40, 0x33);
    ASSERT_TRUE(rtcm_topic.Publish(std::make_shared<const common::RtcmFrame>(frame)).accepted);
    mavlink_message_t message{};
    EXPECT_FALSE(terminal.WaitForMessage(MAVLINK_MSG_ID_GPS_RTCM_DATA, 200ms, &message));
    EXPECT_EQ(link.RtcmInjectedFrameCount(), 0U);
    link.Stop();
}

TEST(Px4LinkRtcmTest, DropsOversizedFrameAndDoesNotCountIt) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    Px4Link link(config);
    common::Topic<common::RtcmFrame> rtcm_topic;
    link.SetRtcmInput(rtcm_topic);
    ASSERT_TRUE(link.Start());

    MavlinkHandler px4_encoder;
    ASSERT_TRUE(terminal.Write(EncodePx4Heartbeat(
        px4_encoder, 1, MAV_COMP_ID_AUTOPILOT1, false, 3, 0)));
    ASSERT_TRUE(WaitUntil([&link] { return link.IsConnected(); }, 500ms));

    common::RtcmFrame oversized;
    oversized.data.assign(721, 0x44);
    ASSERT_TRUE(rtcm_topic.Publish(std::make_shared<const common::RtcmFrame>(oversized)).accepted);
    mavlink_message_t message{};
    EXPECT_FALSE(terminal.WaitForMessage(MAVLINK_MSG_ID_GPS_RTCM_DATA, 200ms, &message));
    EXPECT_EQ(link.RtcmInjectedFrameCount(), 0U);
    link.Stop();
}

}  // namespace
}  // namespace drone::communication
