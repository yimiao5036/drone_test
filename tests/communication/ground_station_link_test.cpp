#include "communication/ground_station_link.h"

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "communication/mavlink_handler.h"

namespace drone::communication {
namespace {

using namespace std::chrono_literals;

uint64_t MonotonicMs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

class PseudoTerminal final {
public:
    PseudoTerminal() {
        master_fd_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (master_fd_ < 0 || ::grantpt(master_fd_) != 0 ||
            ::unlockpt(master_fd_) != 0) {
            throw std::runtime_error("创建地面站测试伪终端失败");
        }
        const char* name = ::ptsname(master_fd_);
        if (name == nullptr) {
            throw std::runtime_error("读取地面站测试伪终端名称失败");
        }
        slave_name_ = name;
    }

    ~PseudoTerminal() {
        if (master_fd_ >= 0) {
            ::close(master_fd_);
        }
    }

    const std::string& SlaveName() const { return slave_name_; }

    bool Write(const std::vector<uint8_t>& data) const {
        return ::write(master_fd_, data.data(), data.size()) ==
               static_cast<ssize_t>(data.size());
    }

    // 主动关闭主端：从端（链路打开的 /dev/pts/N）随后的读操作会返回错误，
    // 用于模拟串口断线并验证链路的重连状态机。
    void CloseMaster() {
        if (master_fd_ >= 0) {
            ::close(master_fd_);
            master_fd_ = -1;
        }
    }

    bool WaitFor(const std::function<bool(const mavlink_message_t&)>& predicate,
                 std::chrono::milliseconds timeout,
                 mavlink_message_t* output = nullptr) const {
        MavlinkHandler decoder;
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            pollfd descriptor{master_fd_, POLLIN, 0};
            if (::poll(&descriptor, 1, 10) <= 0) {
                continue;
            }
            std::array<uint8_t, 2048> buffer{};
            const ssize_t count = ::read(master_fd_, buffer.data(), buffer.size());
            if (count <= 0) {
                continue;
            }
            bool found = false;
            decoder.Feed(buffer.data(), static_cast<std::size_t>(count),
                         [&](const mavlink_message_t& message) {
                             if (!found && predicate(message)) {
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

GroundStationLinkConfig MakeConfig(
    const std::string& device, uint8_t aircraft_system_id = 1,
    uint8_t aircraft_component_id = kNetCaptureAircraftComponentId,
    std::string aircraft_type = "net_capture", uint8_t aircraft_number = 1,
    std::string callsign = "捕网-01") {
    GroundStationLinkConfig config;
    config.serial.device = device;
    config.serial.baud_rate = 115200;
    config.serial.data_bits = 8;
    config.serial.stop_bits = 1;
    config.serial.parity = 'N';
    config.serial.read_timeout = 5ms;
    config.serial.write_timeout = 100ms;
    config.aircraft_system_id = aircraft_system_id;
    config.aircraft_component_id = aircraft_component_id;
    config.aircraft_type = std::move(aircraft_type);
    config.aircraft_number = aircraft_number;
    config.callsign = std::move(callsign);
    config.ground_system_id = kGroundStationSystemId;
    config.ground_component_id = kGroundStationComponentId;
    config.mavlink_version = 2;
    config.heartbeat_send_interval = 30ms;
    config.heartbeat_timeout = 80ms;
    config.enable_time_sync = true;
    config.time_sync_acquire_interval = 10ms;
    config.time_sync_steady_interval = 20ms;
    config.time_sync_timeout = 80ms;
    config.time_sync_max_rtt = 40ms;
    config.time_sync_max_offset_jump = 20ms;
    config.time_sync_minimum_samples = 3;
    config.time_sync_window_capacity = 5;
    config.attitude_send_interval = 20ms;
    config.local_position_send_interval = 20ms;
    config.global_position_send_interval = 20ms;
    config.gps_send_interval = 20ms;
    config.extended_state_send_interval = 20ms;
    config.system_status_send_interval = 20ms;
    config.battery_send_interval = 20ms;
    config.home_send_interval = 20ms;
    // 既有单测沿用 0ms 节拍（保持历史时序假设）；节拍专项测试单独显式配置。
    config.tx_frame_min_gap = 0ms;
    config.flight_state_queue_capacity = 2;
    return config;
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

std::vector<uint8_t> EncodeGcsHeartbeat(
    uint8_t system_id = kGroundStationSystemId,
    uint8_t component_id = kGroundStationComponentId) {
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([system_id, component_id](mavlink_status_t* status,
                                                    mavlink_message_t* message) {
        return mavlink_msg_heartbeat_pack_status(
            system_id, component_id, status, message, MAV_TYPE_GCS,
            MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    });
}

std::vector<uint8_t> EncodeTimeSyncResponse(
    const mavlink_message_t& request, int64_t offset_ns,
    uint8_t source_system = kGroundStationSystemId,
    uint8_t source_component = kGroundStationComponentId,
    uint8_t target_system = 1,
    uint8_t target_component = kNetCaptureAircraftComponentId) {
    mavlink_timesync_t request_payload{};
    mavlink_msg_timesync_decode(&request, &request_payload);
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([=](mavlink_status_t* status,
                              mavlink_message_t* message) {
        return mavlink_msg_timesync_pack_status(
            source_system, source_component, status, message,
            request_payload.ts1 + offset_ns, request_payload.ts1,
            target_system, target_component);
    });
}

template <typename T>
void WriteLe(std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN>& payload,
             std::size_t offset, T value) {
    std::memcpy(payload.data() + offset, &value, sizeof(T));
}

template <typename T>
T ReadLe(const uint8_t* payload, std::size_t offset) {
    T value{};
    std::memcpy(&value, payload + offset, sizeof(T));
    return value;
}

struct TargetUpdateFixture {
    uint64_t source_time_ms = 0;
    uint32_t boot_id = 42;
    uint32_t update_seq = 1;
    uint32_t target_id = 7;
    uint32_t valid_for_ms = 1000;
    int32_t latitude_1e7 = 231230000;
    int32_t longitude_1e7 = 1131230000;
    int32_t altitude_mm = 120000;
    int16_t velocity_north_cms = 120;
    int16_t velocity_east_cms = -50;
    int16_t velocity_down_cms = 0;
    uint16_t heading_cd = 9000;
    uint16_t horizontal_accuracy_cm = 150;
    uint16_t vertical_accuracy_cm = 250;
    uint16_t flags = 0x007FU;
    uint8_t target_system = 1;
    uint8_t target_component = kNetCaptureAircraftComponentId;
    uint8_t coordinate_frame = kTrackTargetCoordinateFrameWgs84;
    uint8_t protocol_version = kTrackTargetProtocolVersion;
    uint8_t alt_reference = 1;
};

// 65014 MISSION_ASSIGN 测试编码参数；默认是发给本机 1/25 的合法授权。
struct MissionAssignFixture {
    uint8_t protocol_version = kMissionAssignmentProtocolVersion;
    uint32_t assignment_id = 1001;
    uint32_t target_id = 7;
    uint8_t interceptor_type = kNetCaptureAircraftComponentId;
    uint8_t flags = kMissionAssignFlagAuthorized;
    uint32_t valid_for_ms = 5000;
    uint8_t target_system = 1;
    uint8_t target_component = kNetCaptureAircraftComponentId;
    uint8_t frame_length_marker = 1;
};

// protocol_length 用于构造截断短帧：超出该长度的协议字节全部清零，
// MAVLink2 尾部零字节截断后 message.len 会小于 60。
std::vector<uint8_t> EncodeMissionAssign(
    const MissionAssignFixture& assignment, std::size_t protocol_length = 55,
    uint8_t header_system = 1,
    uint8_t header_component = kNetCaptureAircraftComponentId) {
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> payload{};
    WriteLe<uint8_t>(payload, 0, assignment.protocol_version);
    WriteLe<uint32_t>(payload, 1, assignment.assignment_id);
    WriteLe<uint32_t>(payload, 5, assignment.target_id);
    WriteLe<uint8_t>(payload, 9, assignment.interceptor_type);
    WriteLe<uint8_t>(payload, 10, assignment.flags);
    WriteLe<uint32_t>(payload, 11, assignment.valid_for_ms);
    WriteLe<uint8_t>(payload, 50, assignment.target_system);
    WriteLe<uint8_t>(payload, 51, assignment.target_component);
    WriteLe<uint8_t>(payload, 54, assignment.frame_length_marker);
    if (protocol_length < payload.size()) {
        std::fill(payload.begin() + protocol_length, payload.end(), 0);
    }
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([&payload, header_system, header_component](
                              mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message, 0,
            header_system, header_component, kMissionAssignMessageType,
            payload.data());
    });
}

/// 65020 任务指令（主动返航）编码器；header_*/payload_* 分开传，便于构造
/// "帧头匹配但 payload 地址不符"的负例。
struct MissionCommandFixture {
    uint8_t protocol_version = 1;
    uint32_t command_id = 0x0a0b0c0d;
    uint8_t type = 1;
    uint8_t frame_length_marker = 1;
};

std::vector<uint8_t> EncodeMissionCommand(
    const MissionCommandFixture& command, std::size_t protocol_length = 55,
    uint8_t header_system = 1,
    uint8_t header_component = kNetCaptureAircraftComponentId,
    uint8_t payload_system = 1,
    uint8_t payload_component = kNetCaptureAircraftComponentId) {
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> payload{};
    WriteLe<uint8_t>(payload, 0, command.protocol_version);
    WriteLe<uint32_t>(payload, 1, command.command_id);
    WriteLe<uint8_t>(payload, 5, command.type);
    WriteLe<uint8_t>(payload, 50, payload_system);
    WriteLe<uint8_t>(payload, 51, payload_component);
    WriteLe<uint8_t>(payload, 54, command.frame_length_marker);
    if (protocol_length < payload.size()) {
        std::fill(payload.begin() + protocol_length, payload.end(), 0);
    }
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([&payload, header_system, header_component](
                              mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message, 0,
            header_system, header_component, kMissionCommandMessageType,
            payload.data());
    });
}

struct MissionAssignAckMessage {
    mavlink_message_t message{};
    mavlink_v2_extension_t extension{};
};

std::optional<MissionAssignAckMessage> ReadMissionAssignAck(
    PseudoTerminal& terminal) {
    mavlink_message_t ack{};
    if (!terminal.WaitFor(
            [](const mavlink_message_t& message) {
                if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                    return false;
                }
                mavlink_v2_extension_t extension{};
                mavlink_msg_v2_extension_decode(&message, &extension);
                return extension.message_type == kMissionAssignAckMessageType;
            }, 300ms, &ack)) {
        return std::nullopt;
    }
    MissionAssignAckMessage result;
    result.message = ack;
    mavlink_msg_v2_extension_decode(&ack, &result.extension);
    return result;
}

// protocol_length 用于构造截断短帧：超出该长度的协议字节全部清零，
// MAVLink2 尾部零字节截断后 message.len 会小于协议要求的最小帧长。
std::vector<uint8_t> EncodeTrackTargetUpdate(const TargetUpdateFixture& update,
                                             std::size_t protocol_length = 55) {
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> payload{};
    WriteLe<uint64_t>(payload, 0, update.source_time_ms);
    WriteLe<uint32_t>(payload, 8, update.boot_id);
    WriteLe<uint32_t>(payload, 12, update.update_seq);
    WriteLe<uint32_t>(payload, 16, update.target_id);
    WriteLe<uint32_t>(payload, 20, update.valid_for_ms);
    WriteLe<int32_t>(payload, 24, update.latitude_1e7);
    WriteLe<int32_t>(payload, 28, update.longitude_1e7);
    WriteLe<int32_t>(payload, 32, update.altitude_mm);
    WriteLe<int16_t>(payload, 36, update.velocity_north_cms);
    WriteLe<int16_t>(payload, 38, update.velocity_east_cms);
    WriteLe<int16_t>(payload, 40, update.velocity_down_cms);
    WriteLe<uint16_t>(payload, 42, update.heading_cd);
    WriteLe<uint16_t>(payload, 44, update.horizontal_accuracy_cm);
    WriteLe<uint16_t>(payload, 46, update.vertical_accuracy_cm);
    WriteLe<uint16_t>(payload, 48, update.flags);
    WriteLe<uint8_t>(payload, 50, update.target_system);
    WriteLe<uint8_t>(payload, 51, update.target_component);
    WriteLe<uint8_t>(payload, 52, update.coordinate_frame);
    WriteLe<uint8_t>(payload, 53, update.protocol_version);
    WriteLe<uint8_t>(payload, 54, update.alt_reference);
    if (protocol_length < payload.size()) {
        std::fill(payload.begin() + static_cast<std::ptrdiff_t>(protocol_length),
                  payload.end(), 0);
    }
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([&payload, &update](mavlink_status_t* status,
                                              mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message, 0,
            update.target_system, update.target_component,
            kTrackTargetUpdateMessageType, payload.data());
    });
}

// 65018 FENCE_ZONE 测试编码参数；默认是发给本机 1/25 的合法多边形区域。
struct FenceZoneFixture {
    uint8_t protocol_version = kFenceZoneProtocolVersion;
    uint16_t zone_id = 3;
    uint16_t version = 1;
    uint8_t type = 0;
    uint8_t action = 1;
    uint8_t altitude_reference = 1;
    int16_t alt_min_dm = 100;
    int16_t alt_max_dm = 500;
    uint8_t vertex_count = 4;
    int32_t ref_lat_1e7 = 231230000;
    int32_t ref_lon_1e7 = 1131230000;
    uint8_t frame_length_marker = 1;
};

std::vector<uint8_t> EncodeFenceZone(
    const FenceZoneFixture& zone, uint8_t header_system = 1,
    uint8_t header_component = kNetCaptureAircraftComponentId) {
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> payload{};
    WriteLe<uint8_t>(payload, 0, zone.protocol_version);
    WriteLe<uint16_t>(payload, 1, zone.zone_id);
    WriteLe<uint16_t>(payload, 3, zone.version);
    WriteLe<uint8_t>(payload, 5, zone.type);
    WriteLe<uint8_t>(payload, 6, zone.action);
    WriteLe<uint8_t>(payload, 7, zone.altitude_reference);
    WriteLe<int16_t>(payload, 8, zone.alt_min_dm);
    WriteLe<int16_t>(payload, 10, zone.alt_max_dm);
    WriteLe<uint8_t>(payload, 12, zone.vertex_count);
    WriteLe<int32_t>(payload, 13, zone.ref_lat_1e7);
    WriteLe<int32_t>(payload, 17, zone.ref_lon_1e7);
    // 顶点偏移全部取 0：全部落在参考点上，便于断言区域已被接受。
    for (std::size_t index = 0; index < zone.vertex_count; ++index) {
        WriteLe<int16_t>(payload, 21U + index * 4U, 0);
        WriteLe<int16_t>(payload, 23U + index * 4U, 0);
    }
    WriteLe<uint8_t>(payload, 54, zone.frame_length_marker);
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([&payload, header_system, header_component](
                              mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message, 0,
            header_system, header_component, kFenceZoneMessageType,
            payload.data());
    });
}

// 65018/65022 v2 分帧测试编码器：顶点为 int32 厘米偏移，每帧最多 4 个。
// 布局见 include/communication/ground_station_link.h 的
// kFenceZoneFramedProtocolVersion 注释。
struct FenceFrameV2Fixture {
    uint8_t protocol_version = kFenceZoneFramedProtocolVersion;
    uint16_t zone_id = 3;
    uint16_t version = 1;
    uint8_t frame_index = 0;
    uint8_t frame_count = 1;
    uint8_t action = 1;
    uint8_t altitude_reference = 1;
    int16_t alt_min_dm = 100;
    int16_t alt_max_dm = 500;
    uint8_t vertex_count = 4;
    int32_t ref_lat_1e7 = 231230000;
    int32_t ref_lon_1e7 = 1131230000;
    std::array<int32_t, 4> north_cm{};
    std::array<int32_t, 4> east_cm{};
};

std::vector<uint8_t> EncodeFenceFrameV2(
    const FenceFrameV2Fixture& frame, uint8_t header_system = 1,
    uint8_t header_component = kNetCaptureAircraftComponentId) {
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> payload{};
    WriteLe<uint8_t>(payload, 0, frame.protocol_version);
    WriteLe<uint16_t>(payload, 1, frame.zone_id);
    WriteLe<uint16_t>(payload, 3, frame.version);
    WriteLe<uint8_t>(payload, 5, frame.frame_index);
    WriteLe<uint8_t>(payload, 6, frame.frame_count);
    WriteLe<uint8_t>(payload, 7, frame.action);
    WriteLe<uint8_t>(payload, 8, frame.altitude_reference);
    WriteLe<int16_t>(payload, 9, frame.alt_min_dm);
    WriteLe<int16_t>(payload, 11, frame.alt_max_dm);
    WriteLe<uint8_t>(payload, 13, frame.vertex_count);
    WriteLe<int32_t>(payload, 14, frame.ref_lat_1e7);
    WriteLe<int32_t>(payload, 18, frame.ref_lon_1e7);
    const int remaining = std::max(
        0, static_cast<int>(frame.vertex_count) -
               static_cast<int>(frame.frame_index) * 4);
    const int vertices_here = std::min(remaining, 4);
    for (int index = 0; index < vertices_here; ++index) {
        WriteLe<int32_t>(payload, static_cast<std::size_t>(22U + index * 8U),
                         frame.north_cm[static_cast<std::size_t>(index)]);
        WriteLe<int32_t>(payload, static_cast<std::size_t>(26U + index * 8U),
                         frame.east_cm[static_cast<std::size_t>(index)]);
    }
    WriteLe<uint8_t>(payload, 54, 1);
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([&payload, header_system, header_component](
                              mavlink_status_t* status, mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message, 0,
            header_system, header_component, kFenceZoneMessageType,
            payload.data());
    });
}


void EstablishTimeSync(PseudoTerminal& terminal, GroundStationLink& link,
                       int64_t offset_ns = 40LL * 1000LL * 1000LL) {
    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));
    for (int index = 0; index < 3; ++index) {
        mavlink_message_t request{};
        ASSERT_TRUE(terminal.WaitFor(
            [](const mavlink_message_t& message) {
                return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
            }, 300ms, &request));
        ASSERT_TRUE(terminal.Write(EncodeTimeSyncResponse(request, offset_ns)));
    }
    ASSERT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state ==
                   GroundStationTimeSyncState::kSynchronized;
        }, 300ms));
}

std::optional<std::tuple<TrackTargetAckResult, TrackTargetAckReason, uint32_t>>
ReadTrackTargetAck(PseudoTerminal& terminal) {
    mavlink_message_t ack{};
    if (!terminal.WaitFor(
            [](const mavlink_message_t& message) {
                if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                    return false;
                }
                mavlink_v2_extension_t extension{};
                mavlink_msg_v2_extension_decode(&message, &extension);
                return extension.message_type == kTrackTargetAckMessageType;
            }, 300ms, &ack)) {
        return std::nullopt;
    }
    mavlink_v2_extension_t extension{};
    mavlink_msg_v2_extension_decode(&ack, &extension);
    return std::make_tuple(
        static_cast<TrackTargetAckResult>(ReadLe<uint8_t>(extension.payload, 22)),
        static_cast<TrackTargetAckReason>(ReadLe<uint16_t>(extension.payload, 20)),
        ReadLe<uint32_t>(extension.payload, 12));
}

TEST(GroundStationLinkTest, ConfigRejectsInvalidParameters) {
    GroundStationLinkConfig config;
    config.serial.device = "/dev/ttyS6";
    EXPECT_NO_THROW(config.Validate());

    config.mavlink_version = 3;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
    config.mavlink_version = 1;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
    config.enable_time_sync = false;
    EXPECT_NO_THROW(config.Validate());
    config.enable_time_sync = true;
    config.mavlink_version = 2;
    config.flight_state_queue_capacity = 0;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
    config.flight_state_queue_capacity = 2;
    config.aircraft_component_id = 28;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
    config.aircraft_component_id = kNetCaptureAircraftComponentId;
    config.ground_component_id = MAV_COMP_ID_ONBOARD_COMPUTER;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
    config.ground_component_id = kGroundStationComponentId;
    config.time_sync_minimum_samples = 6;
    config.time_sync_window_capacity = 5;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
    config.time_sync_minimum_samples = 3;
    config.time_sync_max_rtt = config.time_sync_timeout;
    EXPECT_THROW(config.Validate(), std::invalid_argument);
}

TEST(GroundStationLinkTest, RequiresFlightStateTopicBeforeStart) {
    PseudoTerminal terminal;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    EXPECT_FALSE(link.Start());
    EXPECT_GT(link.ErrorCount(), 0u);
}

TEST(GroundStationLinkTest, SendsMavlink2HeartbeatWithAircraftIdentity) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName(), 2,
                                      kNetCaptureAircraftComponentId,
                                      "net_capture", 2, "捕网-02"));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& candidate) {
            return candidate.msgid == MAVLINK_MSG_ID_HEARTBEAT;
        }, 300ms, &message));
    EXPECT_EQ(message.magic, MAVLINK_STX);
    EXPECT_EQ(message.sysid, 2);
    EXPECT_EQ(message.compid, kNetCaptureAircraftComponentId);
    mavlink_heartbeat_t heartbeat{};
    mavlink_msg_heartbeat_decode(&message, &heartbeat);
    EXPECT_EQ(heartbeat.type, MAV_TYPE_ONBOARD_CONTROLLER);
    EXPECT_EQ(heartbeat.autopilot, MAV_AUTOPILOT_INVALID);

    link.Stop();
}

TEST(GroundStationLinkTest, SendsRocketHeartbeatWithSameSystemIdAndDifferentComponent) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName(), 1,
                                      kRocketAircraftComponentId,
                                      "rocket", 1, "火箭-01"));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    mavlink_message_t message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& candidate) {
            return candidate.msgid == MAVLINK_MSG_ID_HEARTBEAT;
        }, 300ms, &message));
    EXPECT_EQ(message.sysid, 1);
    EXPECT_EQ(message.compid, kRocketAircraftComponentId);

    link.Stop();
}

TEST(GroundStationLinkTest, EncodesFlightSnapshotAsStandardTelemetry) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    common::FlightStateSnapshot snapshot;
    snapshot.connected = true;
    snapshot.armed = true;
    snapshot.base_mode = MAV_MODE_FLAG_SAFETY_ARMED | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    snapshot.custom_mode = 0x00040000U;
    snapshot.system_status = MAV_STATE_ACTIVE;
    snapshot.landed_state_valid = true;
    snapshot.landed = false;
    snapshot.attitude_valid = true;
    snapshot.roll_rad = 0.1f;
    snapshot.pitch_rad = -0.2f;
    snapshot.yaw_rad = 1.0f;
    snapshot.local_position_valid = true;
    snapshot.local_x_m = 1.f;
    snapshot.local_y_m = 2.f;
    snapshot.local_z_m = -3.f;
    snapshot.vx_mps = 4.f;
    snapshot.vy_mps = 5.f;
    snapshot.vz_mps = -0.5f;
    snapshot.gps_state_valid = true;
    snapshot.gps_fix = true;
    snapshot.gps_fix_type = GPS_FIX_TYPE_3D_FIX;
    snapshot.gps_satellites_valid = true;
    snapshot.gps_satellites_visible = 17;
    snapshot.gps_accuracy_valid = true;
    snapshot.gps_eph_m = 1.25f;
    snapshot.gps_epv_m = 2.5f;
    snapshot.global_position_valid = true;
    snapshot.latitude_1e7 = 231234567;
    snapshot.longitude_1e7 = 1131234567;
    snapshot.altitude_mm = 123400;
    snapshot.home_valid = true;
    snapshot.home_lat_1e7 = 231230000;
    snapshot.home_lon_1e7 = 1131230000;
    snapshot.home_altitude_mm = 120000;
    // 相对高度自 2026-11-04 起改用 EKF 差分（起飞基准 local_z − 当前 local_z），
    // 不再用 MSL − Home（那个会被 GNSS 海拔漂移带偏，见 docs/故障排查手册.md §17.9.1）。
    // 这里 0.4 − (−3.0) = 3.4 m，对应下面 3400 mm 的断言。
    snapshot.takeoff_ref_valid = true;
    snapshot.takeoff_ref_local_z_m = 0.4f;
    snapshot.battery_valid = true;
    snapshot.battery_voltage_v = 15.2f;
    snapshot.battery_current_valid = true;
    snapshot.battery_current_a = 3.4f;
    snapshot.battery_remaining_valid = true;
    snapshot.battery_remaining_pct = 76.f;
    ASSERT_TRUE(flight_state.Publish(
        std::make_shared<const common::FlightStateSnapshot>(snapshot)).accepted);

    mavlink_message_t global_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT;
        }, 500ms, &global_message));
    EXPECT_EQ(global_message.sysid, 1);
    EXPECT_EQ(global_message.compid, kNetCaptureAircraftComponentId);
    mavlink_global_position_int_t global{};
    mavlink_msg_global_position_int_decode(&global_message, &global);
    EXPECT_EQ(global.lat, snapshot.latitude_1e7);
    EXPECT_EQ(global.lon, snapshot.longitude_1e7);
    EXPECT_EQ(global.alt, snapshot.altitude_mm);
    EXPECT_EQ(global.relative_alt, 3400);
    EXPECT_EQ(global.vx, 400);

    mavlink_message_t battery_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_SYS_STATUS;
        }, 500ms, &battery_message));
    EXPECT_EQ(battery_message.sysid, 1);
    EXPECT_EQ(battery_message.compid, kNetCaptureAircraftComponentId);
    mavlink_sys_status_t system_status{};
    mavlink_msg_sys_status_decode(&battery_message, &system_status);
    EXPECT_EQ(system_status.voltage_battery, 15200);
    EXPECT_EQ(system_status.current_battery, 340);
    EXPECT_EQ(system_status.battery_remaining, 76);
    EXPECT_GT(link.SendCount(), 0u);

    mavlink_message_t gps_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_GPS_RAW_INT;
        }, 500ms, &gps_message));
    mavlink_gps_raw_int_t gps{};
    mavlink_msg_gps_raw_int_decode(&gps_message, &gps);
    EXPECT_EQ(gps.fix_type, GPS_FIX_TYPE_3D_FIX);
    EXPECT_EQ(gps.satellites_visible, 17);
    EXPECT_EQ(gps.eph, 125);
    EXPECT_EQ(gps.epv, 250);

    link.Stop();
}

TEST(GroundStationLinkTest, GpsDownlinkKeepsUnknownSatellitesAndAccuracyInvalid) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    common::FlightStateSnapshot snapshot;
    snapshot.connected = true;
    snapshot.gps_state_valid = true;
    snapshot.gps_fix = true;
    snapshot.gps_fix_type = GPS_FIX_TYPE_3D_FIX;
    // 卫星数/精度未知：保持 valid 标志为假
    ASSERT_TRUE(flight_state.Publish(
        std::make_shared<const common::FlightStateSnapshot>(snapshot)).accepted);

    mavlink_message_t gps_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_GPS_RAW_INT;
        }, 500ms, &gps_message));
    mavlink_gps_raw_int_t gps{};
    mavlink_msg_gps_raw_int_decode(&gps_message, &gps);
    EXPECT_EQ(gps.satellites_visible, UINT8_MAX);
    EXPECT_EQ(gps.eph, UINT16_MAX);
    EXPECT_EQ(gps.epv, UINT16_MAX);

    link.Stop();
}

TEST(GroundStationLinkTest, EncodesHealthAndMissionStatusExtensions) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::HealthStatus> health_status;
    common::Topic<common::MissionStatus> mission_status;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    link.SetHealthInput(health_status);
    link.SetMissionStatusInput(mission_status);
    ASSERT_TRUE(link.Start());

    common::HealthStatus health;
    health.header.sequence = 42;
    health.header.receive_time_ms = 123456;
    health.link_health_bits = 0x13;
    health.device_health_bits = 0x03;
    health.data_freshness_bits = 0x04;
    health.error_bits = 0x80;
    health.cpu_load_pct = 12.34f;
    health.timeout_event_count = 7;
    ASSERT_TRUE(health_status.Publish(
        std::make_shared<const common::HealthStatus>(health)).accepted);

    mavlink_message_t health_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kHealthStatusMessageType;
        }, 300ms, &health_message));
    mavlink_v2_extension_t health_extension{};
    mavlink_msg_v2_extension_decode(&health_message, &health_extension);
    EXPECT_EQ(health_message.len, 60);
    EXPECT_EQ(health_message.sysid, 1);
    EXPECT_EQ(health_message.compid, kNetCaptureAircraftComponentId);
    // 65012 保持 v1，版本源与 65013 独立。
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 0), kHealthStatusProtocolVersion);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 1), 42U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 5), 0x13U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 9), 0x03U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 13), 0x04U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 17), 0x80U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 21), 1234U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 25), 7U);
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 31), 0x01U);
    EXPECT_EQ(ReadLe<uint64_t>(health_extension.payload, 32), 123456U);

    health.header.sequence = 43;
    health.cpu_load_pct = std::numeric_limits<float>::quiet_NaN();
    ASSERT_TRUE(health_status.Publish(
        std::make_shared<const common::HealthStatus>(health)).accepted);
    mavlink_message_t invalid_cpu_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kHealthStatusMessageType &&
                   ReadLe<uint32_t>(extension.payload, 1) == 43U;
        }, 300ms, &invalid_cpu_message));
    mavlink_v2_extension_t invalid_cpu_extension{};
    mavlink_msg_v2_extension_decode(&invalid_cpu_message, &invalid_cpu_extension);
    EXPECT_EQ(ReadLe<uint8_t>(invalid_cpu_extension.payload, 31), 0x00U);
    EXPECT_EQ(ReadLe<uint32_t>(invalid_cpu_extension.payload, 21), 0U);

    common::MissionStatus mission;
    mission.header.sequence = 9;
    mission.header.receive_time_ms = 234567;
    mission.state = common::MissionState::kGpsApproach;
    mission.control_source = 2;
    mission.task_phase = 3;
    mission.active_warning_bits = 0x22;
    mission.state_entered_ms = 200000;
    mission.front_distance_m = 12.345f;
    mission.interception_authorized = true;
    mission.power_status_bits = 0x03;
    mission.assignment_id = 1001;
    mission.target_id = 7;
    mission.availability = common::MissionAvailability::kAssigned;
    mission.interceptor_type = kNetCaptureAircraftComponentId;
    ASSERT_TRUE(mission_status.Publish(
        std::make_shared<const common::MissionStatus>(mission)).accepted);

    mavlink_message_t mission_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kMissionStatusMessageType;
        }, 300ms, &mission_message));
    mavlink_v2_extension_t mission_extension{};
    mavlink_msg_v2_extension_decode(&mission_message, &mission_extension);
    EXPECT_EQ(mission_message.len, 60);
    // 65013 升级到 v2：旧字段 offset 0~39 不变，扩展字段复用原保留区。
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 0),
              kMissionStatusProtocolVersion);
    EXPECT_EQ(ReadLe<uint32_t>(mission_extension.payload, 1), 9U);
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 5),
              static_cast<uint8_t>(common::MissionState::kGpsApproach));
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 6), 2U);
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 7), 3U);
    EXPECT_EQ(ReadLe<uint32_t>(mission_extension.payload, 8), 0x22U);
    EXPECT_EQ(ReadLe<uint64_t>(mission_extension.payload, 12), 200000U);
    EXPECT_EQ(ReadLe<int32_t>(mission_extension.payload, 20), 12345);
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 24), 1U);
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 25), 3U);
    EXPECT_EQ(ReadLe<uint64_t>(mission_extension.payload, 32), 234567U);
    EXPECT_EQ(ReadLe<uint32_t>(mission_extension.payload, 40), 1001U);
    EXPECT_EQ(ReadLe<uint32_t>(mission_extension.payload, 44), 7U);
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 48),
              static_cast<uint8_t>(common::MissionAvailability::kAssigned));
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 49),
              kNetCaptureAircraftComponentId);
    EXPECT_EQ(ReadLe<uint8_t>(mission_extension.payload, 54), 1U);

    link.Stop();
}

TEST(GroundStationLinkTest, PublishesMissionAssignmentForMatchingAddress) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto assignment_subscription =
        link.MissionAssignmentOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    MissionAssignFixture assignment;
    ASSERT_TRUE(terminal.Write(EncodeMissionAssign(assignment)));

    auto message = assignment_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(message.has_value());
    const auto& received = **message;
    EXPECT_EQ(received.protocol_version, kMissionAssignmentProtocolVersion);
    EXPECT_EQ(received.assignment_id, assignment.assignment_id);
    EXPECT_EQ(received.target_id, assignment.target_id);
    EXPECT_EQ(received.interceptor_type, assignment.interceptor_type);
    EXPECT_EQ(received.flags, assignment.flags);
    EXPECT_EQ(received.valid_for_ms, assignment.valid_for_ms);
    EXPECT_EQ(received.header.source_id, kGroundStationSystemId);
    EXPECT_EQ(received.header.valid_for_ms, assignment.valid_for_ms);
    EXPECT_GT(received.header.receive_time_ms, 0u);
    EXPECT_EQ(received.received_ms, received.header.receive_time_ms);
    EXPECT_GT(received.header.sequence, 0u);

    // 链路层不自动回 65015；必须由状态机通过 ACK Topic 触发。
    EXPECT_FALSE(ReadMissionAssignAck(terminal).has_value());
    link.Stop();
}

TEST(GroundStationLinkTest, MissionAssignmentHeaderAddressMismatchIsIgnored) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto assignment_subscription =
        link.MissionAssignmentOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    MissionAssignFixture assignment;
    // payload 指向本机 1/25，但 V2_EXTENSION 帧头指向 2/25。
    ASSERT_TRUE(terminal.Write(EncodeMissionAssign(assignment, 55, 2,
                                                   kNetCaptureAircraftComponentId)));

    EXPECT_FALSE(assignment_subscription.WaitTakeFor(100ms).has_value());
    EXPECT_FALSE(ReadMissionAssignAck(terminal).has_value());
    link.Stop();
}

TEST(GroundStationLinkTest, MissionAssignmentPayloadAddressMismatchIsIgnored) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto assignment_subscription =
        link.MissionAssignmentOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    MissionAssignFixture assignment;
    // 帧头指向本机 1/25，但 payload 地址指向 2/25。
    assignment.target_system = 2;
    ASSERT_TRUE(terminal.Write(EncodeMissionAssign(assignment)));

    EXPECT_FALSE(assignment_subscription.WaitTakeFor(100ms).has_value());
    EXPECT_FALSE(ReadMissionAssignAck(terminal).has_value());
    link.Stop();
}

TEST(GroundStationLinkTest, MissionAssignmentPublishesSemanticFieldsUnchanged) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto assignment_subscription =
        link.MissionAssignmentOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    // 地址匹配后，版本/拦截类型/flags/target_id 的语义校验属于状态机；
    // 链路层必须原样发布，不能自行丢弃。
    MissionAssignFixture assignment;
    assignment.protocol_version = 9;
    assignment.target_id = 0;
    assignment.interceptor_type = 99;
    assignment.flags = 0x80;
    ASSERT_TRUE(terminal.Write(EncodeMissionAssign(assignment)));

    auto message = assignment_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(message.has_value());
    EXPECT_EQ((**message).protocol_version, 9U);
    EXPECT_EQ((**message).target_id, 0U);
    EXPECT_EQ((**message).interceptor_type, 99U);
    EXPECT_EQ((**message).flags, 0x80U);
    link.Stop();
}

TEST(GroundStationLinkTest, TruncatedMissionAssignmentIsIgnored) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto assignment_subscription =
        link.MissionAssignmentOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    // 只编码前 12 字节，MAVLink2 截断后 message.len < 60，不得解析或崩溃。
    MissionAssignFixture assignment;
    ASSERT_TRUE(terminal.Write(EncodeMissionAssign(assignment, 12)));

    EXPECT_FALSE(assignment_subscription.WaitTakeFor(100ms).has_value());
    EXPECT_FALSE(ReadMissionAssignAck(terminal).has_value());

    // 畸形短帧之后仍能正常处理合法分配。
    ASSERT_TRUE(terminal.Write(EncodeMissionAssign(assignment)));
    EXPECT_TRUE(assignment_subscription.WaitTakeFor(300ms).has_value());
    link.Stop();
}

TEST(GroundStationLinkTest, SendsMissionAssignmentAckToGroundStation) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::MissionAssignmentAck> ack_input;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    link.SetMissionAssignmentAckInput(ack_input);
    ASSERT_TRUE(link.Start());

    common::MissionAssignmentAck ack;
    ack.assignment_id = 1001;
    ack.target_id = 7;
    ack.result = common::MissionAssignmentResult::kAccepted;
    ack.reason = common::MissionAssignmentReason::kNone;
    ack.mission_state = common::MissionState::kArming;
    ack.availability = common::MissionAvailability::kAssigned;
    ASSERT_TRUE(ack_input.Publish(
        std::make_shared<const common::MissionAssignmentAck>(ack)).accepted);

    const auto sent = ReadMissionAssignAck(terminal);
    ASSERT_TRUE(sent.has_value());
    EXPECT_EQ(sent->message.len, 60);
    EXPECT_EQ(sent->message.sysid, 1);
    EXPECT_EQ(sent->message.compid, kNetCaptureAircraftComponentId);
    EXPECT_EQ(sent->extension.target_system, kGroundStationSystemId);
    EXPECT_EQ(sent->extension.target_component, kGroundStationComponentId);
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 0),
              kMissionAssignmentProtocolVersion);
    EXPECT_EQ(ReadLe<uint32_t>(sent->extension.payload, 1), 1001U);
    EXPECT_EQ(ReadLe<uint32_t>(sent->extension.payload, 5), 7U);
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 9),
              static_cast<uint8_t>(common::MissionAssignmentResult::kAccepted));
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 10),
              static_cast<uint8_t>(common::MissionAssignmentReason::kNone));
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 11),
              static_cast<uint8_t>(common::MissionState::kArming));
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 12),
              static_cast<uint8_t>(common::MissionAvailability::kAssigned));
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 26), 1U);
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 27),
              kNetCaptureAircraftComponentId);
    EXPECT_EQ(ReadLe<uint8_t>(sent->extension.payload, 54), 1U);
    link.Stop();
}

TEST(GroundStationLinkTest, PublishesMissionCommandForMatchingAddress) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto command_subscription = link.MissionCommandOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    MissionCommandFixture command;
    ASSERT_TRUE(terminal.Write(EncodeMissionCommand(command)));

    auto message = command_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(message.has_value());
    const auto& received = **message;
    EXPECT_EQ(received.protocol_version, command.protocol_version);
    EXPECT_EQ(received.command_id, command.command_id);
    EXPECT_EQ(static_cast<uint8_t>(received.type), command.type);
    EXPECT_EQ(received.header.valid_for_ms, 1000u);  // kMissionCommandValidForMs
    EXPECT_EQ(received.header.source_id, kGroundStationSystemId);
    EXPECT_GT(received.header.receive_time_ms, 0u);
    link.Stop();
}

/// 65020 payload[50]/[51] 地址双字段：帧头对本机但 payload 指向别机时必须丢帧
/// （与 65014/65016 一致，且不回 65021）。
TEST(GroundStationLinkTest, MissionCommandPayloadAddressMismatchIsIgnored) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto command_subscription = link.MissionCommandOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    MissionCommandFixture command;
    // 帧头 1/25 正确，payload[50]=2 指向别机。
    ASSERT_TRUE(terminal.Write(EncodeMissionCommand(
        command, 55, 1, kNetCaptureAircraftComponentId, 2,
        kNetCaptureAircraftComponentId)));
    EXPECT_FALSE(command_subscription.WaitTakeFor(200ms).has_value())
        << "payload 地址不匹配的 65020 必须被丢弃";

    // payload[51] component 不符同样丢弃。
    ASSERT_TRUE(terminal.Write(EncodeMissionCommand(
        command, 55, 1, kNetCaptureAircraftComponentId, 1, 26)));
    EXPECT_FALSE(command_subscription.WaitTakeFor(200ms).has_value())
        << "payload component 不匹配的 65020 必须被丢弃";

    // 地址全对的一条仍然正常发布，证明丢帧是地址判定而非链路故障。
    ASSERT_TRUE(terminal.Write(EncodeMissionCommand(command)));
    EXPECT_TRUE(command_subscription.WaitTakeFor(300ms).has_value());
    link.Stop();
}

TEST(GroundStationLinkTest, TracksOnlyConfiguredGcsHeartbeatAndTimeout) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat(254, kGroundStationComponentId)));
    EXPECT_FALSE(WaitUntil([&] { return link.IsConnected(); }, 120ms));

    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));
    EXPECT_TRUE(WaitUntil([&] { return !link.IsConnected(); }, 300ms));
    EXPECT_GT(link.ReceiveCount(), 0u);

    link.Stop();
}

TEST(GroundStationLinkTest, EstablishesTimeSyncAndExpiresWithoutResponses) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));

    constexpr int64_t kGroundClockOffsetNs = 40LL * 1000LL * 1000LL;
    for (int index = 0; index < 3; ++index) {
        mavlink_message_t request{};
        ASSERT_TRUE(terminal.WaitFor(
            [](const mavlink_message_t& message) {
                return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
            }, 300ms, &request));
        mavlink_timesync_t payload{};
        mavlink_msg_timesync_decode(&request, &payload);
        EXPECT_EQ(request.sysid, 1);
        EXPECT_EQ(request.compid, kNetCaptureAircraftComponentId);
        EXPECT_EQ(payload.tc1, 0);
        EXPECT_EQ(payload.target_system, kGroundStationSystemId);
        EXPECT_EQ(payload.target_component, kGroundStationComponentId);
        ASSERT_TRUE(terminal.Write(
            EncodeTimeSyncResponse(request, kGroundClockOffsetNs)));
    }

    ASSERT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state ==
                   GroundStationTimeSyncState::kSynchronized;
        }, 300ms));
    const auto synchronized = link.GetTimeSyncStatus();
    EXPECT_EQ(synchronized.valid_sample_count, 3u);
    EXPECT_EQ(synchronized.response_count, 3u);
    EXPECT_GE(synchronized.request_count, 3u);
    EXPECT_LT(synchronized.round_trip_time_ns, 40ULL * 1000ULL * 1000ULL);
    EXPECT_NEAR(static_cast<double>(synchronized.offset_ns) / 1000000.0,
                40.0, 10.0);

    EXPECT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state !=
                   GroundStationTimeSyncState::kSynchronized;
        }, 300ms));
    link.Stop();
}

TEST(GroundStationLinkTest, OffsetJumpImmediatelyDegradesTimeSync) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 500ms;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));

    constexpr int64_t kInitialOffsetNs = 30LL * 1000LL * 1000LL;
    for (int index = 0; index < 3; ++index) {
        mavlink_message_t request{};
        ASSERT_TRUE(terminal.WaitFor(
            [](const mavlink_message_t& message) {
                return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
            }, 300ms, &request));
        ASSERT_TRUE(terminal.Write(
            EncodeTimeSyncResponse(request, kInitialOffsetNs)));
    }
    ASSERT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state ==
                   GroundStationTimeSyncState::kSynchronized;
        }, 300ms));

    mavlink_message_t jump_request{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
        }, 300ms, &jump_request));
    constexpr int64_t kJumpedOffsetNs = 200LL * 1000LL * 1000LL;
    ASSERT_TRUE(terminal.Write(
        EncodeTimeSyncResponse(jump_request, kJumpedOffsetNs)));

    ASSERT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state ==
                   GroundStationTimeSyncState::kDegraded;
        }, 200ms));
    const auto degraded = link.GetTimeSyncStatus();
    // 2026-12-03 P1-10：被拒收的突变样本不得再塞回窗口，否则会污染随后正常样本导致重同步变慢。
    EXPECT_EQ(degraded.valid_sample_count, 0u);
    EXPECT_GT(degraded.rejected_sample_count, 0u);

    // 验证紧随的 3 个正常样本即可立刻恢复 SYNCHRONIZED（不被已拒脏样本拖慢）。
    for (int index = 0; index < 3; ++index) {
        mavlink_message_t recover_req{};
        ASSERT_TRUE(terminal.WaitFor(
            [](const mavlink_message_t& message) {
                return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
            }, 300ms, &recover_req));
        ASSERT_TRUE(terminal.Write(
            EncodeTimeSyncResponse(recover_req, kInitialOffsetNs)));
    }
    ASSERT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state ==
                   GroundStationTimeSyncState::kSynchronized;
        }, 300ms))
        << "单包偏移突变拒收后，连续 minimum_samples 个正常样本应立即恢复同步";
    link.Stop();
}

TEST(GroundStationLinkTest, IgnoresTimeSyncResponseWithWrongTarget) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));

    mavlink_message_t request{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
        }, 300ms, &request));
    ASSERT_TRUE(terminal.Write(EncodeTimeSyncResponse(
        request, 0, kGroundStationSystemId, kGroundStationComponentId,
        2, kNetCaptureAircraftComponentId)));
    std::this_thread::sleep_for(30ms);

    const auto status = link.GetTimeSyncStatus();
    EXPECT_EQ(status.response_count, 0u);
    EXPECT_GT(status.rejected_sample_count, 0u);
    EXPECT_NE(status.state, GroundStationTimeSyncState::kSynchronized);
    link.Stop();
}

TEST(GroundStationLinkTest, RespondsToAddressedGroundStationTimeSyncRequest) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    constexpr int64_t kGroundRequestTimeNs = 123456789LL;
    MavlinkHandler encoder(MavlinkVersion::kV2);
    const auto request = encoder.Encode([](mavlink_status_t* status,
                                           mavlink_message_t* message) {
        return mavlink_msg_timesync_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message,
            0, kGroundRequestTimeNs, 1, kNetCaptureAircraftComponentId);
    });
    ASSERT_TRUE(terminal.Write(request));

    mavlink_message_t response{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_TIMESYNC) {
                return false;
            }
            mavlink_timesync_t payload{};
            mavlink_msg_timesync_decode(&message, &payload);
            return payload.tc1 != 0 && payload.ts1 == kGroundRequestTimeNs;
        }, 300ms, &response));
    mavlink_timesync_t payload{};
    mavlink_msg_timesync_decode(&response, &payload);
    EXPECT_EQ(payload.target_system, kGroundStationSystemId);
    EXPECT_EQ(payload.target_component, kGroundStationComponentId);
    link.Stop();
}

TEST(GroundStationLinkTest, PublishesTrackTargetUpdateAndSendsAck) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    const int64_t offset_ms = link.GetTimeSyncStatus().offset_ns / 1000000LL;
    TargetUpdateFixture update;
    update.source_time_ms = MonotonicMs() + offset_ms - 100;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));

    auto target = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(target.has_value());
    EXPECT_EQ((**target).ground_station_boot_id, update.boot_id);
    EXPECT_EQ((**target).update_seq, update.update_seq);
    EXPECT_EQ((**target).target_id, update.target_id);
    EXPECT_EQ((**target).latitude_1e7, update.latitude_1e7);
    EXPECT_EQ((**target).longitude_1e7, update.longitude_1e7);
    EXPECT_EQ((**target).altitude_mm, update.altitude_mm);
    EXPECT_EQ((**target).alt_reference, update.alt_reference);
    EXPECT_EQ((**target).protocol_version, kTrackTargetProtocolVersion);
    EXPECT_EQ((**target).validity_flags, update.flags);
    EXPECT_NEAR((**target).velocity_north_mps, 1.20f, 1e-3f);
    EXPECT_NEAR((**target).velocity_east_mps, -0.50f, 1e-3f);
    EXPECT_NEAR((**target).heading_deg, 90.0f, 1e-3f);
    EXPECT_GE((**target).transport_age_ms, 0u);
    EXPECT_LT((**target).header.valid_for_ms, update.valid_for_ms);

    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kAccepted);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kOk);
    EXPECT_GE(std::get<2>(*ack), 0u);
    link.Stop();
}

TEST(GroundStationLinkTest, TrackTargetWrongAddressIsIgnoredWithoutAck) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.target_system = 2;
    update.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));

    EXPECT_FALSE(target_subscription.WaitTakeFor(100ms).has_value());
    EXPECT_FALSE(ReadTrackTargetAck(terminal).has_value());
    link.Stop();
}

TEST(GroundStationLinkTest, TrackTargetRejectsWithoutTimeSync) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));

    TargetUpdateFixture update;
    update.source_time_ms = MonotonicMs();
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));

    EXPECT_FALSE(target_subscription.WaitTakeFor(100ms).has_value());
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kRejectedTimeSyncUnavailable);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kTimeSyncUnavailable);
    link.Stop();
}

TEST(GroundStationLinkTest, TrackTargetRejectsDuplicateSequence) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));
    ASSERT_TRUE(target_subscription.WaitTakeFor(300ms).has_value());
    ASSERT_TRUE(ReadTrackTargetAck(terminal).has_value());

    update.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));
    EXPECT_FALSE(target_subscription.WaitTakeFor(100ms).has_value());
    const auto duplicate_ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(duplicate_ack.has_value());
    EXPECT_EQ(std::get<0>(*duplicate_ack),
              TrackTargetAckResult::kRejectedStaleOrDuplicate);
    EXPECT_EQ(std::get<1>(*duplicate_ack),
              TrackTargetAckReason::kUpdateSequenceStale);
    link.Stop();
}

TEST(GroundStationLinkTest, TrackTargetRejectsInvalidLatitude) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.latitude_1e7 = 910000000;
    update.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));

    EXPECT_FALSE(target_subscription.WaitTakeFor(100ms).has_value());
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kRejectedInvalidField);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kLatitudeOrLongitudeInvalid);
    link.Stop();
}

TEST(GroundStationLinkTest, TrackTargetRejectsExpiredSourceTime) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.valid_for_ms = 500;
    update.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL - 900;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));

    EXPECT_FALSE(target_subscription.WaitTakeFor(100ms).has_value());
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kRejectedStaleOrDuplicate);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kTargetExpired);
    link.Stop();
}

TEST(GroundStationLinkTest, TrackTargetBootChangeClearsTimeSync) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(4);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));
    ASSERT_TRUE(target_subscription.WaitTakeFor(300ms).has_value());
    ASSERT_TRUE(ReadTrackTargetAck(terminal).has_value());

    TargetUpdateFixture restarted = update;
    restarted.boot_id = 43;
    restarted.source_time_ms = MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(restarted)));

    // 检测到 boot 变化必须立即发布会话失效事件（携带新 boot_id，且不是目标数据）。
    auto reset_event = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(reset_event.has_value())
        << "boot 变化必须发布会话失效事件以立即作废旧目标";
    EXPECT_TRUE((*reset_event)->session_reset);
    EXPECT_EQ((*reset_event)->ground_station_boot_id, restarted.boot_id);
    EXPECT_EQ((*reset_event)->target_id, 0u);
    EXPECT_EQ((*reset_event)->update_seq, 0u);
    EXPECT_EQ((*reset_event)->header.valid_for_ms, 0u);
    EXPECT_FALSE(target_subscription.WaitTakeFor(100ms).has_value())
        << "boot 变化被拒绝的 update 本身不得作为普通目标发布";
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kRejectedTimeSyncUnavailable);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kBootIdInvalidOrChanged);
    EXPECT_NE(link.GetTimeSyncStatus().state,
              GroundStationTimeSyncState::kSynchronized);
    link.Stop();
}

// 协议 §6：boot 变化识别不能被“当前时间同步已失效”挡住。即使旧同步样本已超时
// （链接/心跳仍在线），新 boot 的 UPDATE 也应先触发会话失效事件并清序号/同步，
// 而不是仅回 TimeSyncUnavailable、让旧目标继续有效到自然过期。
TEST(GroundStationLinkTest, TrackTargetBootChangeWhileUnsynchronizedStillInvalidatesTarget) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 1000ms;  // 保持连接，仅让时间同步样本超时
    config.time_sync_timeout = 60ms;
    GroundStationLink link(config);
    auto target_subscription = link.TargetOutput().Subscribe(4);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.source_time_ms =
        MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));
    auto first_target = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(first_target.has_value());
    EXPECT_FALSE((*first_target)->session_reset);
    ASSERT_TRUE(ReadTrackTargetAck(terminal).has_value());

    // 不再响应 TIMESYNC，等时间同步状态退出 SYNCHRONIZED（心跳仍在线）。
    ASSERT_TRUE(WaitUntil([&link] {
        return link.GetTimeSyncStatus().state !=
               GroundStationTimeSyncState::kSynchronized;
    }, 500ms));
    ASSERT_TRUE(link.IsConnected());

    TargetUpdateFixture restarted = update;
    restarted.boot_id = 43;
    restarted.update_seq = 1;
    restarted.source_time_ms = MonotonicMs();
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(restarted)));

    auto reset_event = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(reset_event.has_value())
        << "时间同步未就绪时也必须识别 boot 变化并发布会话失效事件";
    EXPECT_TRUE((*reset_event)->session_reset);
    EXPECT_EQ((*reset_event)->ground_station_boot_id, restarted.boot_id);
    EXPECT_EQ((*reset_event)->target_id, 0u);
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kRejectedTimeSyncUnavailable);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kBootIdInvalidOrChanged);
    link.Stop();
}

TEST(GroundStationLinkTest, StopAndRestartAreIdempotent) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    link.Stop();
    link.Stop();
    EXPECT_FALSE(link.IsRunning());
    EXPECT_TRUE(link.Start());
    EXPECT_TRUE(link.IsRunning());
    link.Stop();
}

// A-01：连续串口读错误必须关闭端口并自动重开，而不是永久停在"计数+sleep"。
TEST(GroundStationLinkTest, RecoversSerialLinkAfterReadErrors) {
    const std::string link_path =
        "/tmp/gs_link_reconnect_" + std::to_string(::getpid());
    ::unlink(link_path.c_str());
    PseudoTerminal first;
    ASSERT_EQ(::symlink(first.SlaveName().c_str(), link_path.c_str()), 0);

    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(link_path));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    ASSERT_TRUE(first.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 300ms));

    // 关闭主端：从端读取立即失败，连续错误达阈值后链路应关闭端口并置未连接。
    first.CloseMaster();
    ASSERT_TRUE(WaitUntil([&] { return !link.IsConnected(); }, 1000ms));

    // 换上新的伪终端：重连成功后仍要重新等到地面站心跳才算连接建立。
    PseudoTerminal second;
    ASSERT_EQ(::unlink(link_path.c_str()), 0);
    ASSERT_EQ(::symlink(second.SlaveName().c_str(), link_path.c_str()), 0);
    ASSERT_TRUE(WaitUntil(
        [&] {
            second.Write(EncodeGcsHeartbeat());
            return link.IsConnected();
        }, 3000ms));

    ::unlink(link_path.c_str());
    link.Stop();
}

// 2026-11-11：65018 v2 分帧——5 个顶点拆成 2 帧，最后一帧到达才发布。
TEST(GroundStationLinkTest, FenceZoneFramedAssemblesTwoFrames) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto zone_subscription = link.FenceZoneOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    FenceFrameV2Fixture first;
    first.zone_id = 7;
    first.version = 3;
    first.frame_count = 2;
    first.vertex_count = 5;
    first.north_cm = {0, 1000, 1000, 0};
    first.east_cm = {0, 0, 1000, 1000};

    FenceFrameV2Fixture second = first;
    second.frame_index = 1;  // 最后一帧只带第 5 个顶点
    second.north_cm = {500, 0, 0, 0};
    second.east_cm = {500, 0, 0, 0};

    // 只有首帧：区域不完整，不得发布。
    ASSERT_TRUE(terminal.Write(EncodeFenceFrameV2(first)));
    EXPECT_FALSE(zone_subscription.WaitTakeFor(150ms).has_value());

    ASSERT_TRUE(terminal.Write(EncodeFenceFrameV2(second)));
    auto published = zone_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(published.has_value());
    const auto& zone = **published;
    EXPECT_EQ(zone.protocol_version, kFenceZoneFramedProtocolVersion);
    EXPECT_EQ(zone.zone_id, 7);
    EXPECT_EQ(zone.version, 3);
    EXPECT_EQ(zone.action, common::FenceAction::kReturn);
    ASSERT_EQ(zone.vertices.size(), 5u);
    const double ref_lat = static_cast<double>(231230000) * 1e-7;
    const double ref_lon = static_cast<double>(1131230000) * 1e-7;
    const double lon_scale =
        111320.0 * std::cos(ref_lat * 3.14159265358979323846 / 180.0);
    EXPECT_NEAR(zone.vertices[1].latitude_deg, ref_lat + 10.0 / 111320.0, 1e-9);
    EXPECT_NEAR(zone.vertices[2].longitude_deg, ref_lon + 10.0 / lon_scale, 1e-9);
    EXPECT_NEAR(zone.vertices[3].latitude_deg, ref_lat, 1e-9);
    EXPECT_NEAR(zone.vertices[4].latitude_deg, ref_lat + 5.0 / 111320.0, 1e-9);
    EXPECT_NEAR(zone.vertices[4].longitude_deg, ref_lon + 5.0 / lon_scale, 1e-9);
    link.Stop();
}

// 缺首帧的非 0 帧必须丢弃；补齐首帧后按序拼装才发布。
TEST(GroundStationLinkTest, FenceZoneFramedDropsFrameWithoutFirst) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto zone_subscription = link.FenceZoneOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    FenceFrameV2Fixture first;
    first.zone_id = 8;
    first.frame_count = 2;
    first.vertex_count = 5;
    FenceFrameV2Fixture second = first;
    second.frame_index = 1;
    second.north_cm = {500, 0, 0, 0};
    second.east_cm = {500, 0, 0, 0};

    ASSERT_TRUE(terminal.Write(EncodeFenceFrameV2(second)));
    EXPECT_FALSE(zone_subscription.WaitTakeFor(150ms).has_value());

    ASSERT_TRUE(terminal.Write(EncodeFenceFrameV2(first)));
    EXPECT_FALSE(zone_subscription.WaitTakeFor(150ms).has_value());
    ASSERT_TRUE(terminal.Write(EncodeFenceFrameV2(second)));
    auto published = zone_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(published.has_value());
    EXPECT_EQ((**published).vertices.size(), 5u);
    link.Stop();
}

// 与 Web 地面站编码器逐字节对拍（2026-11-11）：下面两帧 55 字节 payload 由
// tools/web平台 的 EncodeFenceZoneFrames 生成（zone=1/v2、action=1、alt_ref=1、
// alt_min=0、alt_max=30、5 顶点，ref=(23.1205,113.1205)），机载解码后顶点经纬度
// 必须落在 0.001° 网格上——这是跨语言（TS 编码 ↔ C++ 解码）唯一性的回归网。
namespace {
uint8_t HexNibble(char value) {
    return static_cast<uint8_t>(value <= '9' ? value - '0' : value - 'a' + 10);
}
std::vector<uint8_t> HexToBytes(const char* hex) {
    std::vector<uint8_t> bytes;
    const std::size_t length = std::strlen(hex);
    for (std::size_t index = 0; index + 1 < length; index += 2) {
        bytes.push_back(static_cast<uint8_t>(HexNibble(hex[index]) * 16U +
                                             HexNibble(hex[index + 1])));
    }
    return bytes;
}
std::vector<uint8_t> WrapV2Extension(uint16_t message_type,
                                     const std::vector<uint8_t>& payload) {
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> buffer{};
    std::copy(payload.begin(), payload.end(), buffer.begin());
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([&buffer, message_type](mavlink_status_t* status,
                                                  mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            kGroundStationSystemId, kGroundStationComponentId, status, message, 0,
            1, kNetCaptureAircraftComponentId, message_type, buffer.data());
    });
}
}  // namespace

TEST(GroundStationLinkTest, FenceZoneFramedDecodesWebEncoderBytes) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto zone_subscription = link.FenceZoneOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    const std::vector<uint8_t> frame0 = HexToBytes(
        "02010002000002010100002c010588e8c70d88d16c4342eaffff01ecffffbe15000001"
        "ecffffbe150000ff13000042eaffffff13000001");
    const std::vector<uint8_t> frame1 = HexToBytes(
        "02010002000102010100002c010588e8c70d88d16c4300000000000000000000000000"
        "0000000000000000000000000000000000000001");
    ASSERT_EQ(frame0.size(), 55U);
    ASSERT_EQ(frame1.size(), 55U);
    ASSERT_TRUE(terminal.Write(WrapV2Extension(kFenceZoneMessageType, frame0)));
    ASSERT_TRUE(terminal.Write(WrapV2Extension(kFenceZoneMessageType, frame1)));

    auto published = zone_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(published.has_value());
    const auto& zone = **published;
    EXPECT_EQ(zone.protocol_version, kFenceZoneFramedProtocolVersion);
    EXPECT_EQ(zone.action, common::FenceAction::kReturn);
    ASSERT_EQ(zone.vertices.size(), 5u);
    EXPECT_NEAR(zone.vertices[0].latitude_deg, 23.12, 1e-7);
    EXPECT_NEAR(zone.vertices[0].longitude_deg, 113.12, 1e-7);
    EXPECT_NEAR(zone.vertices[2].latitude_deg, 23.121, 1e-7);
    EXPECT_NEAR(zone.vertices[2].longitude_deg, 113.121, 1e-7);
    EXPECT_NEAR(zone.vertices[4].latitude_deg, 23.1205, 1e-7);
    EXPECT_NEAR(zone.vertices[4].longitude_deg, 113.1205, 1e-7);
    link.Stop();
}

// 总帧数与顶点数不自洽（ceil(5/4)=2，却声明 1 帧）必须整帧拒收。
TEST(GroundStationLinkTest, FenceZoneFramedRejectsInconsistentFrameCount) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto zone_subscription = link.FenceZoneOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    FenceFrameV2Fixture bad;
    bad.vertex_count = 5;
    bad.frame_count = 1;  // 应为 2
    ASSERT_TRUE(terminal.Write(EncodeFenceFrameV2(bad)));
    EXPECT_FALSE(zone_subscription.WaitTakeFor(200ms).has_value());
    link.Stop();
}


// A-03：动作码只允许 0/1/2；越界值必须显式拒收整帧，不能静默当返航执行。
TEST(GroundStationLinkTest, FenceZoneRejectsInvalidActionAndAltitudeBand) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto zone_subscription = link.FenceZoneOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    FenceZoneFixture zone;
    zone.action = 3;
    ASSERT_TRUE(terminal.Write(EncodeFenceZone(zone)));
    EXPECT_FALSE(zone_subscription.WaitTakeFor(150ms).has_value());

    // 高度带上下限倒置同样应拒收（alt_max_dm=0 表示不限制，不在此列）。
    zone.action = 1;
    zone.alt_min_dm = 500;
    zone.alt_max_dm = 100;
    ASSERT_TRUE(terminal.Write(EncodeFenceZone(zone)));
    EXPECT_FALSE(zone_subscription.WaitTakeFor(150ms).has_value());

    zone.alt_min_dm = 100;
    zone.alt_max_dm = 500;
    zone.action = 2;
    ASSERT_TRUE(terminal.Write(EncodeFenceZone(zone)));
    auto published = zone_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(published.has_value());
    EXPECT_EQ((**published).action, common::FenceAction::kLand);
    EXPECT_EQ((**published).vertices.size(), 4u);

    link.Stop();
}

// A-05a：65010 允许尾部零字节截断，最小合法总长 59 字节（alt_reference 可缺省为 0）。
TEST(GroundStationLinkTest, TrackTargetAcceptsTruncatedAltReference) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.alt_reference = 0;
    update.source_time_ms =
        MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update)));

    auto target = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(target.has_value());
    EXPECT_EQ((**target).alt_reference, 0);
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kAccepted);
    link.Stop();
}

// A-05b：帧长不足 59 字节（payload 缺 alt_reference 之外的必需字段）必须拒收并回 ACK，
// 原因码为语义明确的 FRAME_LENGTH_INVALID，不得复用 INTERNAL_ERROR(100)。
TEST(GroundStationLinkTest, TrackTargetUpdateRejectsTruncatedFrame) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    auto target_subscription = link.TargetOutput().Subscribe(2);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture update;
    update.source_time_ms =
        MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    // 从 target_component 起截断：payload 只剩 50 字节。
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(update, 50)));

    EXPECT_FALSE(target_subscription.WaitTakeFor(150ms).has_value());
    const auto ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(std::get<0>(*ack), TrackTargetAckResult::kRejectedInvalidField);
    EXPECT_EQ(std::get<1>(*ack), TrackTargetAckReason::kFrameLengthInvalid);
    EXPECT_EQ(static_cast<uint16_t>(TrackTargetAckReason::kFrameLengthInvalid), 18U);
    link.Stop();
}

// A-07：周期遥测发送失败时不能推进正常周期，而应按短退避重试（否则要等一整个周期）。
TEST(GroundStationLinkTest, TelemetrySendFailureRetriesWithBackoff) {
    PseudoTerminal terminal;
    // mavlink 1 下扩展帧恒编码失败，用来构造确定性的周期发送失败。
    auto config = MakeConfig(terminal.SlaveName());
    config.mavlink_version = 1;
    config.enable_time_sync = false;
    config.health_status_send_interval = 5000ms;
    config.mission_status_send_interval = 5000ms;

    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::HealthStatus> health_status;
    common::Topic<common::MissionStatus> mission_status;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    link.SetHealthInput(health_status);
    link.SetMissionStatusInput(mission_status);
    ASSERT_TRUE(link.Start());

    common::HealthStatus health;
    health.header.sequence = 5;
    health.cpu_load_pct = 12.f;
    ASSERT_TRUE(health_status.Publish(
        std::make_shared<const common::HealthStatus>(health)).accepted);
    common::MissionStatus mission;
    mission.header.sequence = 9;
    ASSERT_TRUE(mission_status.Publish(
        std::make_shared<const common::MissionStatus>(mission)).accepted);

    std::this_thread::sleep_for(150ms);
    const uint64_t before = link.ErrorCount();
    std::this_thread::sleep_for(300ms);
    const uint64_t after = link.ErrorCount();
    // 旧实现把 deadline 推到 5s 之后：窗口内只有 1~2 次失败。
    // 新实现按 100ms 退避重试：两路遥测各约 3 次。
    EXPECT_GE(after - before, 4u);
    link.Stop();
}

// A-04：已同步后抖动恶化必须降级（协议 §5 DEGRADED 覆盖 RTT/offset 抖动）。
TEST(GroundStationLinkTest, TimeSyncDegradesWhenJitterExceedsThreshold) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.serial.read_timeout = 1ms;
    config.time_sync_minimum_samples = 5;
    config.time_sync_window_capacity = 5;
    config.time_sync_max_rtt = 200ms;
    config.time_sync_max_offset_jump = 30ms;
    config.time_sync_timeout = 5000ms;
    config.time_sync_acquire_interval = 10ms;
    config.time_sync_steady_interval = 10ms;

    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 200ms));

    // 前 5 个样本用 0 与 -24ms 建立同步（跨度 24ms ≤ 30ms 门限）；
    // 之后 3 个 27ms 样本逐步把中位数推到 27ms，跨度扩大到约 51ms 触发降级，
    // 而逐样本跳跃始终 ≤ 30ms，不会走"offset 突变"分支。
    const std::array<int64_t, 8> offsets_ms{0, 0, 0, 0, -24, 27, 27, 27};
    for (const int64_t offset_ms : offsets_ms) {
        mavlink_message_t request{};
        ASSERT_TRUE(terminal.WaitFor(
            [](const mavlink_message_t& message) {
                return message.msgid == MAVLINK_MSG_ID_TIMESYNC;
            }, 500ms, &request));
        ASSERT_TRUE(terminal.Write(
            EncodeTimeSyncResponse(request, offset_ms * 1000000LL)));
    }

    ASSERT_TRUE(WaitUntil(
        [&] {
            return link.GetTimeSyncStatus().state ==
                   GroundStationTimeSyncState::kDegraded;
        }, 1000ms));
    link.Stop();
}

// A-08：无状态变化时不逐次发布时间同步状态（否则 20ms 采样即 ~50Hz 刷新）。
TEST(GroundStationLinkTest, TimeSyncStatusPublishIsLowFrequency) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    const auto before = link.GetTimeSyncStatus();
    std::this_thread::sleep_for(150ms);
    const auto after = link.GetTimeSyncStatus();
    // 快照只在状态跃迁或 1Hz 到期时刷新，样本年龄应保持不变。
    EXPECT_EQ(before.sample_age_ms, after.sample_age_ms);
    link.Stop();
}

// A-09（2026-11-11 改 v2）：65022 回读用 int32 厘米，±327m 之外的顶点不再被
// 钳制；高度带仍做 int16 量程钳制与 NaN 保护（NaN→0、超量程→int16 上限）。
TEST(GroundStationLinkTest, FenceZoneReportEncodesWideOffsetsAsV2Frames) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::FenceZone> report_input;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    link.SetFenceZoneReportInput(report_input);
    ASSERT_TRUE(link.Start());

    common::FenceZone zone;
    zone.zone_id = 4;
    zone.version = 2;
    zone.action = common::FenceAction::kReturn;
    zone.altitude_reference = 0;
    zone.alt_min_m = std::numeric_limits<double>::quiet_NaN();
    zone.alt_max_m = 1.0e6;
    zone.ref_lat_1e7 = 231230000;
    zone.ref_lon_1e7 = 1131230000;
    zone.vertices.push_back({23.123, 113.123});
    zone.vertices.push_back({23.133, 113.123});  // 约 +1113m，远超 ±327.67m
    zone.vertices.push_back({23.123, 113.133});
    ASSERT_TRUE(report_input.Publish(
        std::make_shared<const common::FenceZone>(zone)).accepted);

    mavlink_message_t report{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kFenceZoneReportMessageType;
        }, 500ms, &report));
    mavlink_v2_extension_t extension{};
    mavlink_msg_v2_extension_decode(&report, &extension);
    EXPECT_EQ(report.len, 60);
    EXPECT_EQ(ReadLe<uint8_t>(extension.payload, 0),
              kFenceZoneFramedProtocolVersion);
    EXPECT_EQ(ReadLe<uint8_t>(extension.payload, 5), 0);  // frame_index
    EXPECT_EQ(ReadLe<uint8_t>(extension.payload, 6), 1);  // frame_count
    EXPECT_EQ(ReadLe<uint8_t>(extension.payload, 13), 3);  // 总顶点数
    // NaN 高度下限按 0 处理；超量程上限仍钳到 int16 最大值。
    EXPECT_EQ(ReadLe<int16_t>(extension.payload, 9), 0);
    EXPECT_EQ(ReadLe<int16_t>(extension.payload, 11),
              std::numeric_limits<int16_t>::max());
    // 顶点 0 落在参考点；顶点 1 北向 +1113m（111320cm）不再被钳制。
    EXPECT_EQ(ReadLe<int32_t>(extension.payload, 22), 0);
    EXPECT_EQ(ReadLe<int32_t>(extension.payload, 26), 0);
    EXPECT_NEAR(ReadLe<int32_t>(extension.payload, 30), 111320, 2);
    EXPECT_EQ(ReadLe<int32_t>(extension.payload, 34), 0);
    // 顶点 2：东向约 +1024m（经度按参考纬度缩放）。
    EXPECT_EQ(ReadLe<int32_t>(extension.payload, 38), 0);
    EXPECT_NEAR(ReadLe<int32_t>(extension.payload, 42), 102400, 800);
    link.Stop();
}

// 顶点数超过协议上限时回读必须显式失败（计告警），不能静默丢弃。
TEST(GroundStationLinkTest, FenceZoneReportRejectsTooManyVertices) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::FenceZone> report_input;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    link.SetFenceZoneReportInput(report_input);
    ASSERT_TRUE(link.Start());

    common::FenceZone zone;
    zone.zone_id = 5;
    zone.version = 1;
    zone.ref_lat_1e7 = 231230000;
    zone.ref_lon_1e7 = 1131230000;
    for (int index = 0; index < 9; ++index) {
        zone.vertices.push_back({23.123 + 0.0001 * index, 113.123});
    }
    ASSERT_TRUE(report_input.Publish(
        std::make_shared<const common::FenceZone>(zone)).accepted);

    EXPECT_FALSE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kFenceZoneReportMessageType;
        }, 300ms));
    link.Stop();
}

// 2026-12-16：65022 多帧回读（5~8 顶点 → 2 帧 × 72B）必须按 fence_report_frame_gap
// 非阻塞错峰下发，避免 HM30 0ms 背靠背连发丢第 2 帧导致地面站永远拼不齐回读。
TEST(GroundStationLinkTest, FenceZoneReportPacesMultiFrameOutput) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.serial.read_timeout = 10ms;
    config.fence_report_frame_gap = 60ms;
    {
        auto invalid = config;
        invalid.fence_report_frame_gap = -1ms;
        EXPECT_THROW(invalid.Validate(), std::invalid_argument);
    }

    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::FenceZone> report_input;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    link.SetFenceZoneReportInput(report_input);
    ASSERT_TRUE(link.Start());

    common::FenceZone zone;
    zone.zone_id = 1;
    zone.version = 10;
    zone.action = common::FenceAction::kReturn;
    zone.altitude_reference = 1;
    zone.alt_min_m = 0.0;
    zone.alt_max_m = 100.0;
    zone.ref_lat_1e7 = 288605000;
    zone.ref_lon_1e7 = 1054955000;
    for (int index = 0; index < 6; ++index) {
        zone.vertices.push_back(
            {28.8605 + 0.0005 * (index % 3), 105.4955 + 0.0005 * (index / 3)});
    }
    ASSERT_TRUE(report_input.Publish(
        std::make_shared<const common::FenceZone>(zone)).accepted);

    const auto is_report = [](const mavlink_message_t& message) {
        if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
            return false;
        }
        mavlink_v2_extension_t extension{};
        mavlink_msg_v2_extension_decode(&message, &extension);
        return extension.message_type == kFenceZoneReportMessageType;
    };

    mavlink_message_t frame0{};
    mavlink_message_t frame1{};
    ASSERT_TRUE(terminal.WaitFor(is_report, 500ms, &frame0));
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_TRUE(terminal.WaitFor(is_report, 500ms, &frame1));
    const auto t1 = std::chrono::steady_clock::now();

    mavlink_v2_extension_t ext0{};
    mavlink_v2_extension_t ext1{};
    mavlink_msg_v2_extension_decode(&frame0, &ext0);
    mavlink_msg_v2_extension_decode(&frame1, &ext1);
    EXPECT_EQ(frame0.len, 60);
    EXPECT_EQ(frame1.len, 60);
    EXPECT_EQ(ReadLe<uint16_t>(ext0.payload, 1), 1);
    EXPECT_EQ(ReadLe<uint16_t>(ext0.payload, 3), 10);
    EXPECT_EQ(ReadLe<uint8_t>(ext0.payload, 5), 0);
    EXPECT_EQ(ReadLe<uint8_t>(ext0.payload, 6), 2);
    EXPECT_EQ(ReadLe<uint8_t>(ext0.payload, 13), 6);
    EXPECT_EQ(ReadLe<uint16_t>(ext1.payload, 1), 1);
    EXPECT_EQ(ReadLe<uint16_t>(ext1.payload, 3), 10);
    EXPECT_EQ(ReadLe<uint8_t>(ext1.payload, 5), 1);
    EXPECT_EQ(ReadLe<uint8_t>(ext1.payload, 6), 2);
    EXPECT_EQ(ReadLe<uint8_t>(ext1.payload, 13), 6);
    // 两帧间隔应显著大于 0ms（设定 60ms，放宽调度抖动断言 >=40ms）。
    EXPECT_GE(std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count(), 40);
    link.Stop();
}

// 2026-12-16：下行最小帧间隔（tx_frame_min_gap）消除 DrainFlightState 5 帧事件
// 0ms 连发与整秒齐发，并确保高优先级回执（65021）不被低优先级遥测饿死。
TEST(GroundStationLinkTest, TxFrameMinGapPacesBurstAndPrioritizesAcks) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.serial.read_timeout = 5ms;
    config.tx_frame_min_gap = 25ms;
    {
        auto invalid = config;
        invalid.tx_frame_min_gap = -1ms;
        EXPECT_THROW(invalid.Validate(), std::invalid_argument);
    }

    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::MissionCommandAck> command_ack;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    link.SetMissionCommandAckInput(command_ack);
    ASSERT_TRUE(link.Start());

    // 先等首帧心跳发出，避免把启动阶段混进本次事件突发测时。
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& m) { return m.msgid == MAVLINK_MSG_ID_HEARTBEAT; },
        500ms));

    // 同时触发 DrainFlightState 5 帧关键变化与 1 条高优先级 65021 回执。
    common::FlightStateSnapshot state;
    state.connected = true;
    state.armed = true;
    state.landed_state_valid = true;
    state.landed = false;
    state.battery_valid = true;
    state.battery_voltage_v = 24.0f;
    state.battery_remaining_valid = true;
    state.battery_remaining_pct = 85.0f;
    state.home_valid = true;
    state.home_lat_1e7 = 288605000;
    state.home_lon_1e7 = 1054955000;
    state.home_altitude_mm = 255000;
    ASSERT_TRUE(flight_state.Publish(
        std::make_shared<const common::FlightStateSnapshot>(state)).accepted);

    common::MissionCommandAck ack;
    ack.command_id = 42;
    ack.type = common::MissionCommandType::kReturnHome;
    ack.result = common::MissionCommandResult::kAccepted;
    ASSERT_TRUE(command_ack.Publish(
        std::make_shared<const common::MissionCommandAck>(ack)).accepted);

    std::vector<std::chrono::steady_clock::time_point> rx_times;
    bool saw_command_ack = false;
    for (int i = 0; i < 4; ++i) {
        mavlink_message_t msg{};
        ASSERT_TRUE(terminal.WaitFor([](const mavlink_message_t&) { return true; },
                                     500ms, &msg));
        rx_times.push_back(std::chrono::steady_clock::now());
        if (msg.msgid == MAVLINK_MSG_ID_V2_EXTENSION) {
            mavlink_v2_extension_t ext{};
            mavlink_msg_v2_extension_decode(&msg, &ext);
            if (ext.message_type == kMissionCommandAckMessageType) {
                saw_command_ack = true;
            }
        }
    }
    EXPECT_TRUE(saw_command_ack);
    const auto span_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             rx_times.back() - rx_times.front())
                             .count();
    // 4 帧（3 个间隔 × 25ms = 75ms）：放宽调度抖动断言 >= 45ms，证实绝非 0ms 背靠背连发。
    EXPECT_GE(span_ms, 45);
    link.Stop();
}

// 2026-11-18（65012）：enabled_bits（已注册位）编码在**原保留区 offset 40~43**，
// 小端 uint32，payload_len 仍固定 60（尾部哨兵 offset 54 保证 MAVLink2 不截尾零）。
// 0x00000301 = bit0（摄像头，链路来源与 link_health_bits 同号）+ bit8（解码器）
// + bit9（YOLO），逐字节断言确认小端布局。
TEST(GroundStationLinkTest, EncodesHealthEnabledBitsInReservedArea) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.health_status_send_interval = 100ms;
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::HealthStatus> health_status;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    link.SetHealthInput(health_status);
    ASSERT_TRUE(link.Start());

    common::HealthStatus health;
    health.header.sequence = 71;
    health.enabled_bits = 0x0301U;  // bit0 + bit8 + bit9
    // 既有健康位一并赋值：验证新字段占用保留区后不影响 offset 5/9 的旧字段。
    health.link_health_bits = 0x01U;
    health.device_health_bits = 0x03U;
    ASSERT_TRUE(health_status.Publish(
        std::make_shared<const common::HealthStatus>(health)).accepted);

    mavlink_message_t health_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kHealthStatusMessageType &&
                   ReadLe<uint32_t>(extension.payload, 1) == 71U;
        }, 800ms, &health_message));
    mavlink_v2_extension_t health_extension{};
    mavlink_msg_v2_extension_decode(&health_message, &health_extension);

    EXPECT_EQ(health_message.len, 60)
        << "65012 仍是固定 60 字节短帧（新增字段只占用原保留区）";
    // offset 40~43 小端 == 0x00000301：低字节 0x01、次字节 0x03。
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 40), 0x01U)
        << "enabled_bits 低字节 = bit0 摄像头";
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 41), 0x03U)
        << "enabled_bits 次字节 = bit8 解码器 + bit9 YOLO";
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 42), 0x00U);
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 43), 0x00U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 40), 0x00000301U)
        << "offset 40..43 小端必须等于 0x00000301";
    EXPECT_EQ(ReadLe<uint8_t>(health_extension.payload, 54), 1U)
        << "长度哨兵必须仍在 offset 54";
    // 旧字段不受影响。
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 5), 0x01U);
    EXPECT_EQ(ReadLe<uint32_t>(health_extension.payload, 9), 0x03U);
    link.Stop();
}

// 2026-11-18（65013）：control_source（offset 6）从本版起填真实来源；
// control_authority（offset 51，原保留区）表示"机载此刻是否真的在控"。
// 两者独立：authority 归零不得把 source 也抹掉（source 是"最后在用的来源"）。
TEST(GroundStationLinkTest, EncodesControlSourceAndAuthorityBytes) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.mission_status_send_interval = 100ms;
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::MissionStatus> mission_status;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    link.SetMissionStatusInput(mission_status);
    ASSERT_TRUE(link.Start());

    common::MissionStatus mission;
    mission.header.sequence = 31;
    mission.control_source = 1;     // 1=视觉链
    mission.control_authority = 1;  // 1=机载持有
    ASSERT_TRUE(mission_status.Publish(
        std::make_shared<const common::MissionStatus>(mission)).accepted);

    mavlink_message_t controlled_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kMissionStatusMessageType &&
                   ReadLe<uint32_t>(extension.payload, 1) == 31U;
        }, 800ms, &controlled_message));
    mavlink_v2_extension_t controlled_extension{};
    mavlink_msg_v2_extension_decode(&controlled_message, &controlled_extension);
    EXPECT_EQ(controlled_message.len, 60)
        << "65013 仍是固定 60 字节短帧（control_authority 占用原保留区 offset 51）";
    EXPECT_EQ(ReadLe<uint8_t>(controlled_extension.payload, 6), 1U)
        << "control_source 必须编码真实来源（1=视觉）";
    EXPECT_EQ(ReadLe<uint8_t>(controlled_extension.payload, 51), 1U)
        << "control_authority 编码在 offset 51（1=机载持有）";

    // 再看"未取得控制权"：只改 authority，source 保持最后真实来源。
    mission.header.sequence = 32;
    mission.control_authority = 0;
    ASSERT_TRUE(mission_status.Publish(
        std::make_shared<const common::MissionStatus>(mission)).accepted);
    mavlink_message_t released_message{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kMissionStatusMessageType &&
                   ReadLe<uint32_t>(extension.payload, 1) == 32U;
        }, 800ms, &released_message));
    mavlink_v2_extension_t released_extension{};
    mavlink_msg_v2_extension_decode(&released_message, &released_extension);
    EXPECT_EQ(ReadLe<uint8_t>(released_extension.payload, 51), 0U)
        << "control_authority=0（未取得）必须原样编码";
    EXPECT_EQ(ReadLe<uint8_t>(released_extension.payload, 6), 1U)
        << "authority 归零不代表来源变 0：control_source 仍应为最后一次真实来源";
    link.Stop();
}

// 2026-12-10（65013）：估计器保护冻结复核子阶段（offset 52）与已用自愈次数（offset 53）
// 占用原保留区，payload_len 仍固定 60；两者变化时必须立即下行（不等周期）。
TEST(GroundStationLinkTest, EncodesEstimatorFreezeStageAndRecoverCountBytes) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.mission_status_send_interval = 5000ms;  // 设长周期以验证事件驱动立即下行
    common::Topic<common::FlightStateSnapshot> flight_state;
    common::Topic<common::MissionStatus> mission_status;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    link.SetMissionStatusInput(mission_status);
    ASSERT_TRUE(link.Start());

    common::MissionStatus mission;
    mission.header.sequence = 41;
    mission.active_warning_bits = 1U << 14U;
    mission.estimator_freeze_stage = 1;   // kVerifying（悬停复核中）
    mission.estimator_recover_count = 0;
    ASSERT_TRUE(mission_status.Publish(
        std::make_shared<const common::MissionStatus>(mission)).accepted);

    mavlink_message_t verifying_msg{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kMissionStatusMessageType &&
                   ReadLe<uint32_t>(extension.payload, 1) == 41U;
        }, 800ms, &verifying_msg));
    mavlink_v2_extension_t verifying_ext{};
    mavlink_msg_v2_extension_decode(&verifying_msg, &verifying_ext);
    EXPECT_EQ(verifying_msg.len, 60);
    EXPECT_EQ(ReadLe<uint8_t>(verifying_ext.payload, 52), 1U);
    EXPECT_EQ(ReadLe<uint8_t>(verifying_ext.payload, 53), 0U);
    EXPECT_EQ(ReadLe<uint8_t>(verifying_ext.payload, 54), 1U);

    // 仅变化 freeze_stage 与 recover_count（active_warning_bits 仍为 bit14），
    // 在 5s 周期内必须立即触发事件下行。
    mission.header.sequence = 42;
    mission.estimator_freeze_stage = 4;   // kPermanentLock（永久锁死）
    mission.estimator_recover_count = 2;  // 已用 2 次自愈额度
    ASSERT_TRUE(mission_status.Publish(
        std::make_shared<const common::MissionStatus>(mission)).accepted);

    mavlink_message_t locked_msg{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            if (message.msgid != MAVLINK_MSG_ID_V2_EXTENSION) {
                return false;
            }
            mavlink_v2_extension_t extension{};
            mavlink_msg_v2_extension_decode(&message, &extension);
            return extension.message_type == kMissionStatusMessageType &&
                   ReadLe<uint32_t>(extension.payload, 1) == 42U;
        }, 800ms, &locked_msg));
    mavlink_v2_extension_t locked_ext{};
    mavlink_msg_v2_extension_decode(&locked_msg, &locked_ext);
    EXPECT_EQ(ReadLe<uint8_t>(locked_ext.payload, 52), 4U);
    EXPECT_EQ(ReadLe<uint8_t>(locked_ext.payload, 53), 2U);
    link.Stop();
}

// 2026-12-10：限频转发 PX4 下视测距雷达 DISTANCE_SENSOR(132)，米→厘米准确转换；
// distance_valid=false 时不伪造 0 m 帧。
TEST(GroundStationLinkTest, ForwardsDistanceSensorReadingToGroundStation) {
    PseudoTerminal terminal;
    auto config = MakeConfig(terminal.SlaveName());
    config.distance_sensor_send_interval = 100ms;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());

    common::FlightStateSnapshot no_radar;
    no_radar.connected = true;
    no_radar.distance_valid = false;
    ASSERT_TRUE(flight_state.Publish(
        std::make_shared<const common::FlightStateSnapshot>(no_radar)).accepted);
    EXPECT_FALSE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR;
        }, 250ms))
        << "未收到有效雷达读数（distance_valid=false）时不得伪造 132 报文";

    common::FlightStateSnapshot with_radar;
    with_radar.connected = true;
    with_radar.distance_valid = true;
    with_radar.distance_m = 0.11f;
    with_radar.distance_min_m = 0.10f;
    with_radar.distance_max_m = 30.0f;
    with_radar.distance_type = MAV_DISTANCE_SENSOR_RADAR;
    with_radar.distance_orientation = MAV_SENSOR_ROTATION_PITCH_270;
    with_radar.distance_signal_quality = 92;
    // 测距到达时刻（与 Px4Link 同一单调时钟）：转发时 time_boot_ms 应沿用该时刻，
    // 不得把旧读数配上当前时间伪装成新鲜帧。
    with_radar.distance_time_valid = true;
    with_radar.distance_time_ms = MonotonicMs() - 500;
    ASSERT_TRUE(flight_state.Publish(
        std::make_shared<const common::FlightStateSnapshot>(with_radar)).accepted);

    mavlink_message_t radar_msg{};
    ASSERT_TRUE(terminal.WaitFor(
        [](const mavlink_message_t& message) {
            return message.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR;
        }, 800ms, &radar_msg));
    mavlink_distance_sensor_t decoded{};
    mavlink_msg_distance_sensor_decode(&radar_msg, &decoded);
    EXPECT_EQ(decoded.current_distance, 11U);
    EXPECT_EQ(decoded.min_distance, 10U);
    EXPECT_EQ(decoded.max_distance, 3000U);
    EXPECT_EQ(decoded.type, MAV_DISTANCE_SENSOR_RADAR);
    EXPECT_EQ(decoded.orientation, MAV_SENSOR_ROTATION_PITCH_270);
    EXPECT_EQ(decoded.signal_quality, 92U);
    EXPECT_EQ(decoded.time_boot_ms,
              static_cast<uint32_t>(with_radar.distance_time_ms));
    link.Stop();
}

// 心跳超时后必须保留上次地面站 boot_id：断链期间地面站重启换了 boot_id，
// 重连首条 65010 必须先发布 session_reset（即使时间同步已被清空），
// 随后同 boot 重连并重新同步后目标可正常恢复接收。
TEST(GroundStationLinkTest,
     HeartbeatTimeoutThenBootChangeStillPublishesSessionReset) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 100ms;
    GroundStationLink link(config);
    auto target_subscription = link.TargetOutput().Subscribe(4);
    link.SetFlightStateInput(flight_state);
    ASSERT_TRUE(link.Start());
    EstablishTimeSync(terminal, link);

    TargetUpdateFixture first;
    first.source_time_ms =
        MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(first)));
    auto first_target = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(first_target.has_value());
    EXPECT_FALSE((*first_target)->session_reset);
    ASSERT_TRUE(ReadTrackTargetAck(terminal).has_value());

    // 不再发送心跳：等待心跳超时（连接与时间同步被清空，但 boot_id 必须保留）。
    ASSERT_TRUE(WaitUntil([&] { return !link.IsConnected(); }, 800ms));
    ASSERT_NE(link.GetTimeSyncStatus().state,
              GroundStationTimeSyncState::kSynchronized);

    // 断链期间地面站重启：boot_id 变化必须先发布会话失效事件。
    TargetUpdateFixture restarted = first;
    restarted.boot_id = 77;
    restarted.update_seq = 1;
    restarted.source_time_ms = MonotonicMs();
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(restarted)));
    auto reset_event = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(reset_event.has_value())
        << "心跳超时后换 boot_id 仍必须发布 session_reset";
    EXPECT_TRUE((*reset_event)->session_reset);
    EXPECT_EQ((*reset_event)->ground_station_boot_id, restarted.boot_id);
    EXPECT_EQ((*reset_event)->target_id, 0u);
    EXPECT_EQ((*reset_event)->update_seq, 0u);
    EXPECT_EQ((*reset_event)->header.valid_for_ms, 0u);
    const auto reset_ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(reset_ack.has_value());
    EXPECT_EQ(std::get<0>(*reset_ack),
              TrackTargetAckResult::kRejectedTimeSyncUnavailable);
    EXPECT_EQ(std::get<1>(*reset_ack),
              TrackTargetAckReason::kBootIdInvalidOrChanged);

    // 同 boot 恢复：重新建立心跳与时间同步后，新 boot 的目标正常接受，不再复位。
    EstablishTimeSync(terminal, link);
    TargetUpdateFixture recovered = restarted;
    recovered.update_seq = 2;
    recovered.source_time_ms =
        MonotonicMs() + link.GetTimeSyncStatus().offset_ns / 1000000LL;
    ASSERT_TRUE(terminal.Write(EncodeTrackTargetUpdate(recovered)));
    auto target = target_subscription.WaitTakeFor(300ms);
    ASSERT_TRUE(target.has_value());
    EXPECT_FALSE((*target)->session_reset);
    EXPECT_EQ((*target)->ground_station_boot_id, recovered.boot_id);
    EXPECT_EQ((*target)->update_seq, recovered.update_seq);
    const auto accepted_ack = ReadTrackTargetAck(terminal);
    ASSERT_TRUE(accepted_ack.has_value());
    EXPECT_EQ(std::get<0>(*accepted_ack), TrackTargetAckResult::kAccepted);
    EXPECT_EQ(std::get<1>(*accepted_ack), TrackTargetAckReason::kOk);
    link.Stop();
}

// Start 失败路径（串口无法打开）必须回滚运行/连接状态且可幂等重试，不留半启动状态。
// 说明：订阅创建之后的失败只可能来自通信线程构造异常（资源耗尽），无法在单测中
// 稳定触发；该分支的清理清单已与 Stop() 对齐，由代码审查/故障注入覆盖。
TEST(GroundStationLinkTest, StartFailureOnUnopenableSerialRollsBackCleanly) {
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(
        MakeConfig("/dev/definitely_missing_gs_link_test_device"));
    link.SetFlightStateInput(flight_state);
    EXPECT_FALSE(link.Start());
    EXPECT_FALSE(link.IsRunning());
    EXPECT_FALSE(link.IsConnected());
    EXPECT_GT(link.ErrorCount(), 0u);
    link.Stop();  // 幂等
    EXPECT_FALSE(link.Start());
    EXPECT_FALSE(link.IsRunning());
    link.Stop();
}

// ============================================================================
// RTK 差分中转：地面站 GPS_RTCM_DATA 分片 → 机载重组（RtcmOutput）
// ============================================================================

std::vector<uint8_t> EncodeGpsRtcmData(uint8_t flags, const uint8_t* data,
                                       uint8_t len,
                                       uint8_t sysid = kGroundStationSystemId,
                                       uint8_t compid = kGroundStationComponentId) {
    std::array<uint8_t, MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN> payload{};
    if (data != nullptr && len > 0) {
        std::memcpy(payload.data(), data, len);
    }
    MavlinkHandler encoder(MavlinkVersion::kV2);
    return encoder.Encode([=, &payload](mavlink_status_t* status,
                                        mavlink_message_t* message) {
        return mavlink_msg_gps_rtcm_data_pack_status(
            sysid, compid, status, message, flags, len, payload.data());
    });
}

// ---- 测试侧独立 RTCM3 构造/CRC 工具（算法与地面站 tools/web平台/server/rtcm3.ts 一致） ----
// 计算 RTCM3 CRC-24Q（多项式 0x1864CFB），独立实现，不复用被测校验函数。
uint32_t TestRtcm3Crc24q(const uint8_t* data, std::size_t len) {
    uint32_t crc = 0;
    for (std::size_t index = 0; index < len; ++index) {
        crc ^= static_cast<uint32_t>(data[index]) << 16;
        for (int bit = 0; bit < 8; ++bit) {
            crc <<= 1;
            if ((crc & 0x1000000U) != 0U) {
                crc ^= 0x1864CFBU;
            }
        }
    }
    return crc & 0xFFFFFFU;
}

// 按当前帧内容重算并写入末尾 3 字节 CRC-24Q（大端）。
void RefreshTestRtcm3Crc(std::vector<uint8_t>& frame) {
    ASSERT_GE(frame.size(), 6U);
    const std::size_t crc_offset = frame.size() - 3;
    const uint32_t crc = TestRtcm3Crc24q(frame.data(), crc_offset);
    frame[crc_offset] = static_cast<uint8_t>((crc >> 16) & 0xFFU);
    frame[crc_offset + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
    frame[crc_offset + 2] = static_cast<uint8_t>(crc & 0xFFU);
}

// 构造合法 RTCM3 帧：0xD3 | 长度高2位 | 长度低8位 | payload | CRC-24Q(大端)。
// payload 前 12 位写入 message_type，其余字节填充 fill；payload_len 至少 2。
std::vector<uint8_t> BuildValidRtcm3Frame(uint16_t message_type,
                                          std::size_t payload_len,
                                          uint8_t fill = 0x00) {
    std::vector<uint8_t> frame(payload_len + 6, fill);
    frame[0] = 0xD3U;
    frame[1] = static_cast<uint8_t>((payload_len >> 8) & 0x03U);
    frame[2] = static_cast<uint8_t>(payload_len & 0xFFU);
    frame[3] = static_cast<uint8_t>((message_type >> 4) & 0xFFU);
    frame[4] = static_cast<uint8_t>(
        (frame[4] & 0x0FU) | ((message_type & 0x0FU) << 4));
    RefreshTestRtcm3Crc(frame);
    return frame;
}

TEST(GroundStationLinkRtcmTest, ReassemblesFragmentedGpsRtcmDataIntoRtcmOutput) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    // 400 字节合法 RTCM3 帧（payload=394B）按 180 字节分 3 片发送，seq=5
    const std::vector<uint8_t> frame = BuildValidRtcm3Frame(1124U, 394U, 0x31);
    ASSERT_EQ(frame.size(), 400U);
    const uint8_t seq = 5;
    const std::size_t pieces[3] = {180, 180, 40};
    for (std::size_t frag = 0; frag < 3; ++frag) {
        const std::size_t offset = frag * 180;
        const uint8_t flags = static_cast<uint8_t>(
            ((seq << 3) | ((frag & 0x03) << 1) | 0x01) & 0xff);
        ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
            flags, frame.data() + offset, static_cast<uint8_t>(pieces[frag]))));
    }

    std::optional<common::RtcmFrame> received;
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline && !received) {
        auto message = rtcm_subscription.WaitTakeFor(50ms);
        if (message) {
            received = **message;
        }
    }
    ASSERT_TRUE(received.has_value());
    EXPECT_EQ(received->seq_id, 5U);
    EXPECT_EQ(received->data.size(), frame.size());
    EXPECT_EQ(std::memcmp(received->data.data(), frame.data(), frame.size()), 0);
    link.Stop();
}

TEST(GroundStationLinkRtcmTest, ReassemblesUnfragmentedFrameAndZeroLengthTerminator) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    const std::vector<uint8_t> small = BuildValidRtcm3Frame(1005U, 54U, 0x90);
    ASSERT_EQ(small.size(), 60U);
    // 未分片（<=180 字节）：flags bit0=0
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>((3 << 3) & 0xf8), small.data(), 60)));
    std::optional<common::RtcmFrame> got_small;
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline && !got_small) {
        auto message = rtcm_subscription.WaitTakeFor(50ms);
        if (message) got_small = **message;
    }
    ASSERT_TRUE(got_small.has_value());
    EXPECT_EQ(got_small->seq_id, 3U);
    EXPECT_EQ(got_small->data.size(), 60U);
    EXPECT_EQ(std::memcmp(got_small->data.data(), small.data(), small.size()), 0);

    // 360 字节整倍数：两片 180 + len=0 结束片（frag_id=2）
    const std::vector<uint8_t> big = BuildValidRtcm3Frame(1124U, 354U, 0x11);
    ASSERT_EQ(big.size(), 360U);
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((7 << 3) | 0x01) & 0xff), big.data(), 180)));
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((7 << 3) | (1 << 1) | 0x01) & 0xff),
        big.data() + 180, 180)));
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((7 << 3) | (2 << 1) | 0x01) & 0xff), nullptr, 0)));
    std::optional<common::RtcmFrame> got_big;
    const auto deadline2 = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < deadline2 && !got_big) {
        auto message = rtcm_subscription.WaitTakeFor(50ms);
        if (message) got_big = **message;
    }
    ASSERT_TRUE(got_big.has_value());
    EXPECT_EQ(got_big->seq_id, 7U);
    EXPECT_EQ(got_big->data.size(), 360U);
    EXPECT_EQ(std::memcmp(got_big->data.data(), big.data(), big.size()), 0);
    link.Stop();
}

TEST(GroundStationLinkRtcmTest, IgnoresGpsRtcmDataFromWrongSourceIdentity) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    std::array<uint8_t, 40> frame{};
    frame.fill(0x5a);
    // 来源不是 255/190（用 1/1），必须被忽略
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(0, frame.data(), 40, 1, 1)));
    EXPECT_FALSE(rtcm_subscription.WaitTakeFor(150ms).has_value());
    link.Stop();
}

TEST(GroundStationLinkRtcmTest, TracksRtcmStatsForSingleFragmentedAndDroppedFrames) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    // 1) 未分片合法 RTCM3 1005 帧（payload=19B，总长 25B）
    const std::vector<uint8_t> frame_1005 = BuildValidRtcm3Frame(1005U, 19U, 0x33);
    ASSERT_EQ(frame_1005.size(), 25U);
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>((1 << 3) & 0xf8), frame_1005.data(), 25)));
    ASSERT_TRUE(rtcm_subscription.WaitTakeFor(500ms).has_value());

    // 2) 分片帧 seq=2 只发 frag=0（180B），随后被单包帧 seq=3 打断 -> 记 1 次缺片丢弃
    std::array<uint8_t, 180> partial{};
    partial.fill(0x22);
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((2 << 3) | 0x01) & 0xff), partial.data(), 180)));
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>((3 << 3) & 0xf8), frame_1005.data(), 25)));
    ASSERT_TRUE(rtcm_subscription.WaitTakeFor(500ms).has_value());

    // 3) 乱序缺片：seq=5 直接来 frag=1（缺 frag=0）-> 再记 1 次缺片丢弃
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((5 << 3) | (1 << 1) | 0x01) & 0xff),
        partial.data(), 40)));

    // 4) 完整 2 片合法 RTCM3 1124 帧（payload=214B，总长 220B，seq=4）
    const std::vector<uint8_t> frame_1124 = BuildValidRtcm3Frame(1124U, 214U, 0x44);
    ASSERT_EQ(frame_1124.size(), 220U);
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((4 << 3) | 0x01) & 0xff), frame_1124.data(), 180)));
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((4 << 3) | (1 << 1) | 0x01) & 0xff),
        frame_1124.data() + 180, 40)));
    auto got_1124 = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got_1124.has_value());
    EXPECT_EQ((*got_1124)->data.size(), 220U);

    const GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.packet_rx_count, 6U);
    EXPECT_EQ(stats.output_count, 3U);
    EXPECT_EQ(stats.single_frame_count, 2U);
    EXPECT_EQ(stats.fragmented_frame_count, 1U);
    EXPECT_EQ(stats.incomplete_count, 2U);
    EXPECT_EQ(stats.too_large_count, 0U);
    EXPECT_EQ(stats.invalid_count, 0U);
    EXPECT_EQ(stats.max_frame_bytes, 220U);
    link.Stop();
}

std::vector<uint8_t> EncodeRtcmChunk65023(uint8_t seq_id, uint8_t frag_index,
                                          uint8_t frag_count,
                                          const uint8_t* data,
                                          uint8_t chunk_len,
                                          uint8_t target_sys = 0,
                                          uint8_t target_comp = 0,
                                          uint8_t src_sys = 255,
                                          uint8_t src_comp = 190) {
    MavlinkHandler encoder;
    std::array<uint8_t, MAVLINK_MSG_V2_EXTENSION_FIELD_PAYLOAD_LEN> payload{};
    payload[0] = seq_id;
    payload[1] = frag_index;
    payload[2] = frag_count;
    payload[3] = chunk_len;
    if (data != nullptr && chunk_len > 0) {
        std::memcpy(payload.data() + kRtcmChunkHeaderBytes, data, chunk_len);
    }
    return encoder.Encode([&](mavlink_status_t* status,
                              mavlink_message_t* message) {
        return mavlink_msg_v2_extension_pack_status(
            src_sys, src_comp, status, message, 0, target_sys, target_comp,
            kRtcmChunkMessageType, payload.data());
    });
}

TEST(GroundStationLinkRtcmTest,
     ReassemblesRtcmChunks65023IncludingTrailingZerosAndWireLimit) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    // 1) 25B 单片合法 RTCM3 1005（payload=19B，广播 0/0）
    const std::vector<uint8_t> small = BuildValidRtcm3Frame(1005U, 19U, 0x00);
    ASSERT_EQ(small.size(), 25U);
    const auto small_wire = EncodeRtcmChunk65023(9, 0, 1, small.data(), 25);
    EXPECT_LE(small_wire.size(), 61U);
    ASSERT_TRUE(terminal.Write(small_wire));

    auto got_small = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got_small.has_value());
    EXPECT_EQ((*got_small)->seq_id, 9U);
    EXPECT_EQ((*got_small)->data.size(), 25U);
    EXPECT_EQ(std::memcmp((*got_small)->data.data(), small.data(), 25), 0);

    // 2) 135B 多片合法 RTCM3 1074（payload=129B，4 片：40+40+40+15；每片线长严格 <= 61B，
    //    且第 0/3 片末尾含 0x00，验证 65023 显式 chunk_len 对 MAVLink2 尾零截断的恢复）
    std::vector<uint8_t> big = BuildValidRtcm3Frame(1074U, 129U, 0x00);
    ASSERT_EQ(big.size(), 135U);
    big[39] = 0x00U;  // frag 0 尾字节 0x00
    // 调整 payload 最后两个字节并重算 CRC，使 CRC 最低字节为 0x00，从而 frag 3 尾字节
    // 也为 0x00；两字节穷举必然能在 65536 种组合内找到（CRC 低字节遍历 0..255）。
    bool found_zero_tail = false;
    for (uint16_t first = 0; first < 256 && !found_zero_tail; ++first) {
        big[130] = static_cast<uint8_t>(first);
        for (uint16_t second = 0; second < 256 && !found_zero_tail; ++second) {
            big[131] = static_cast<uint8_t>(second);
            RefreshTestRtcm3Crc(big);
            found_zero_tail = big[134] == 0x00U;
        }
    }
    ASSERT_TRUE(found_zero_tail);
    EXPECT_EQ(big[39], 0x00U);
    EXPECT_EQ(big[134], 0x00U);

    constexpr std::array<uint8_t, 4> lens = {40, 40, 40, 15};
    std::size_t offset = 0;
    for (uint8_t frag = 0; frag < 4; ++frag) {
        const auto wire = EncodeRtcmChunk65023(10, frag, 4, big.data() + offset,
                                               lens[frag]);
        EXPECT_LE(wire.size(), 61U);
        ASSERT_TRUE(terminal.Write(wire));
        offset += lens[frag];
    }

    auto got_big = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got_big.has_value());
    EXPECT_EQ((*got_big)->seq_id, 10U);
    EXPECT_EQ((*got_big)->data.size(), 135U);
    EXPECT_EQ(std::memcmp((*got_big)->data.data(), big.data(), 135), 0);

    const GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.packet_rx_count, 5U);
    EXPECT_EQ(stats.output_count, 2U);
    EXPECT_EQ(stats.single_frame_count, 1U);
    EXPECT_EQ(stats.fragmented_frame_count, 1U);
    EXPECT_EQ(stats.incomplete_count, 0U);
    EXPECT_EQ(stats.invalid_count, 0U);
    EXPECT_EQ(stats.max_frame_bytes, 135U);
    link.Stop();
}

TEST(GroundStationLinkRtcmTest,
     RtcmChunks65023FiltersTargetAndRecoversFromMissingFragments) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    std::array<uint8_t, 40> part{};
    part.fill(0x5AU);
    const std::vector<uint8_t> valid_frame = BuildValidRtcm3Frame(1005U, 18U, 0x5A);
    ASSERT_EQ(valid_frame.size(), 24U);

    // 1) 发给其他飞机的 65023 应静默忽略（不计入收包）
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(1, 0, 1, part.data(), 20, /*target_sys=*/2, 25)));
    // 2) 非地面站来源应静默忽略
    ASSERT_TRUE(terminal.Write(EncodeRtcmChunk65023(
        2, 0, 1, part.data(), 20, 0, 0, /*src_sys=*/10, 190)));
    // 3) 缺首片（直接来 frag=1/2）应丢弃并计 incomplete
    ASSERT_TRUE(terminal.Write(EncodeRtcmChunk65023(3, 1, 2, part.data(), 20)));
    // 4) seq=4 只发 frag=0/2 后被定向本机(1/25)单包 seq=5 打断 -> 再计 incomplete 并成功发布 seq=5
    ASSERT_TRUE(terminal.Write(EncodeRtcmChunk65023(4, 0, 2, valid_frame.data(), 24)));
    ASSERT_TRUE(terminal.Write(EncodeRtcmChunk65023(
        5, 0, 1, valid_frame.data(), 24, /*target_sys=*/1, /*target_comp=*/25)));

    auto got = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ((*got)->seq_id, 5U);
    EXPECT_EQ((*got)->data.size(), 24U);

    const GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.packet_rx_count, 3U);
    EXPECT_EQ(stats.output_count, 1U);
    EXPECT_EQ(stats.incomplete_count, 2U);
    EXPECT_EQ(stats.invalid_count, 0U);
    link.Stop();
}

// RTCM3 契约：单包 #233 路径必须严格校验同步头、保留位、声明长度、帧长与 CRC-24Q；
// 任何一项非法都计入 invalid_count、不发布（即不转发 PX4），合法帧仍能正常发布。
TEST(GroundStationLinkRtcmTest,
     RejectsGpsRtcmSingleFramesWithInvalidRtcm3StructureOrCrc) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    const std::vector<uint8_t> valid = BuildValidRtcm3Frame(1005U, 19U, 0x11);
    ASSERT_EQ(valid.size(), 25U);
    auto send = [&](uint8_t seq, const std::vector<uint8_t>& frame) {
        const uint8_t flags = static_cast<uint8_t>((seq << 3) & 0xF8);
        return terminal.Write(EncodeGpsRtcmData(
            flags, frame.data(), static_cast<uint8_t>(frame.size())));
    };

    // 1) 帧长不足 6 字节
    const std::vector<uint8_t> too_short = {0xD3, 0x00, 0x02, 0x3E, 0xD0};
    ASSERT_TRUE(send(1, too_short));
    // 2) 同步头错误（CRC 已重算，隔离出仅同步头非法）
    std::vector<uint8_t> bad_preamble = valid;
    bad_preamble[0] = 0xD2U;
    RefreshTestRtcm3Crc(bad_preamble);
    ASSERT_TRUE(send(2, bad_preamble));
    // 3) 帧头保留位非 0（高 6 位必须为 0）
    std::vector<uint8_t> bad_reserved = valid;
    bad_reserved[1] |= 0x04U;
    RefreshTestRtcm3Crc(bad_reserved);
    ASSERT_TRUE(send(3, bad_reserved));
    // 4) payload 长度不足 2 字节（声明长度 1，总长 7 字节且 CRC 合法）
    std::vector<uint8_t> too_small_payload = {0xD3, 0x00, 0x01, 0x00,
                                              0x00, 0x00, 0x00};
    RefreshTestRtcm3Crc(too_small_payload);
    ASSERT_TRUE(send(4, too_small_payload));
    // 5) 帧长与 payload 声明长度不符：多 1 字节 / 少 1 字节
    std::vector<uint8_t> extra = valid;
    extra.push_back(0x00U);
    ASSERT_TRUE(send(5, extra));
    std::vector<uint8_t> truncated = valid;
    truncated.pop_back();
    ASSERT_TRUE(send(6, truncated));
    // 6) CRC-24Q 不匹配：翻转末尾 CRC 字节
    std::vector<uint8_t> bad_crc = valid;
    bad_crc.back() ^= 0xFFU;
    ASSERT_TRUE(send(7, bad_crc));
    // 7) 合法帧：必须发布且内容原样
    ASSERT_TRUE(send(8, valid));
    auto got = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ((*got)->seq_id, 8U);
    EXPECT_EQ((*got)->data.size(), valid.size());
    EXPECT_EQ(std::memcmp((*got)->data.data(), valid.data(), valid.size()), 0);
    EXPECT_FALSE(rtcm_subscription.WaitTakeFor(100ms).has_value());

    const GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.packet_rx_count, 8U);
    EXPECT_EQ(stats.invalid_count, 7U);
    EXPECT_EQ(stats.output_count, 1U);
    EXPECT_EQ(stats.single_frame_count, 1U);
    EXPECT_EQ(stats.fragmented_frame_count, 0U);
    EXPECT_EQ(stats.max_frame_bytes, valid.size());
    link.Stop();
}

// #233 分片重组完成后同样必须通过 RTCM3 CRC-24Q 校验：坏 CRC 帧不得发布。
TEST(GroundStationLinkRtcmTest,
     RejectsFragmentedGpsRtcmFramesWithBadCrcAfterReassembly) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    // 结构与长度合法、仅 CRC 错误的 220B 帧，分 180+40 两片。
    std::vector<uint8_t> bad = BuildValidRtcm3Frame(1124U, 214U, 0x22);
    ASSERT_EQ(bad.size(), 220U);
    bad.back() ^= 0x5AU;
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((6 << 3) | 0x01) & 0xff), bad.data(), 180)));
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((6 << 3) | (1 << 1) | 0x01) & 0xff),
        bad.data() + 180, 40)));

    EXPECT_FALSE(rtcm_subscription.WaitTakeFor(250ms).has_value())
        << "重组完成但 CRC-24Q 错误的 RTCM3 帧不得发布给 PX4";
    const GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.packet_rx_count, 2U);
    EXPECT_EQ(stats.invalid_count, 1U);
    EXPECT_EQ(stats.output_count, 0U);
    EXPECT_EQ(stats.fragmented_frame_count, 0U);
    EXPECT_EQ(stats.max_frame_bytes, 0U);
    link.Stop();
}

// 65023 单片与分片重组路径同样受 RTCM3 契约约束：坏 CRC 不发布，后续合法帧可恢复。
TEST(GroundStationLinkRtcmTest,
     RejectsRtcmChunks65023WithBadCrcSingleAndFragmented) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    GroundStationLink link(MakeConfig(terminal.SlaveName()));
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());

    // 1) 65023 单片坏 CRC（25B）
    std::vector<uint8_t> bad_single = BuildValidRtcm3Frame(1005U, 19U, 0x33);
    ASSERT_EQ(bad_single.size(), 25U);
    bad_single.back() ^= 0xFFU;
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(1, 0, 1, bad_single.data(), 25)));
    // 2) 65023 两片重组后坏 CRC（80B，payload 篡改 1 字节）
    std::vector<uint8_t> bad_frag = BuildValidRtcm3Frame(1124U, 74U, 0x44);
    ASSERT_EQ(bad_frag.size(), 80U);
    bad_frag[10] ^= 0x01U;
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(2, 0, 2, bad_frag.data(), 40)));
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(2, 1, 2, bad_frag.data() + 40, 40)));
    // 3) 随后合法单片必须正常发布（证明拒绝坏帧不是链路停摆）
    const std::vector<uint8_t> good = BuildValidRtcm3Frame(1005U, 19U, 0x33);
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(4, 0, 1, good.data(), 25)));

    auto got = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ((*got)->seq_id, 4U);
    EXPECT_EQ((*got)->data.size(), good.size());
    EXPECT_EQ(std::memcmp((*got)->data.data(), good.data(), good.size()), 0);
    EXPECT_FALSE(rtcm_subscription.WaitTakeFor(100ms).has_value());

    const GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.packet_rx_count, 4U);
    EXPECT_EQ(stats.invalid_count, 2U);
    EXPECT_EQ(stats.output_count, 1U);
    EXPECT_EQ(stats.single_frame_count, 1U);
    EXPECT_EQ(stats.fragmented_frame_count, 0U);
    EXPECT_EQ(stats.max_frame_bytes, good.size());
    link.Stop();
}

// 心跳超时必须清理 #233 与 65023 两套 RTCM 拼装状态：断链前残留的半包在超时后
// 不能与补发分片拼成完整帧，否则会把无效/陈旧差分帧转发给 PX4。
TEST(GroundStationLinkRtcmTest, HeartbeatTimeoutResetsRtcmAssemblyState) {
    PseudoTerminal terminal;
    common::Topic<common::FlightStateSnapshot> flight_state;
    auto config = MakeConfig(terminal.SlaveName());
    config.heartbeat_timeout = 150ms;
    GroundStationLink link(config);
    link.SetFlightStateInput(flight_state);
    auto rtcm_subscription = link.RtcmOutput().Subscribe(8);
    ASSERT_TRUE(link.Start());
    ASSERT_TRUE(terminal.Write(EncodeGcsHeartbeat()));
    ASSERT_TRUE(WaitUntil([&] { return link.IsConnected(); }, 300ms));

    // 1) #233 分片帧：先发 frag0（180B），半包留在拼装缓冲。
    const std::vector<uint8_t> big = BuildValidRtcm3Frame(1124U, 214U, 0x22);
    ASSERT_EQ(big.size(), 220U);
    const uint8_t seq233 = 5;
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((seq233 << 3) | 0x01) & 0xff), big.data(), 180)));
    // 2) 65023 分片：先发 seq=4 的 frag0/2（40B），半包留在 chunk 拼装缓冲。
    const std::vector<uint8_t> framed = BuildValidRtcm3Frame(1005U, 74U, 0x33);
    ASSERT_EQ(framed.size(), 80U);
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(4, 0, 2, framed.data(), 40)));

    // 等待心跳超时：必须清空两条 RTCM 拼装状态。
    ASSERT_TRUE(WaitUntil([&] { return !link.IsConnected(); }, 1000ms));

    // 超时后补发剩余分片：旧半包已被清掉，不得拼成完整帧发布。
    ASSERT_TRUE(terminal.Write(EncodeGpsRtcmData(
        static_cast<uint8_t>(((seq233 << 3) | (1 << 1) | 0x01) & 0xff),
        big.data() + 180, 40)));
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(4, 1, 2, framed.data() + 40, 40)));
    EXPECT_FALSE(rtcm_subscription.WaitTakeFor(250ms).has_value());

    GroundStationRtcmStats stats = link.GetRtcmStats();
    EXPECT_EQ(stats.output_count, 0U);
    EXPECT_EQ(stats.incomplete_count, 2U);
    EXPECT_EQ(stats.invalid_count, 0U);

    // 之后新到一个完整合法帧仍能正常发布，证明拼装状态可恢复。
    const std::vector<uint8_t> good = BuildValidRtcm3Frame(1005U, 19U, 0x44);
    ASSERT_TRUE(terminal.Write(
        EncodeRtcmChunk65023(6, 0, 1, good.data(), 25)));
    auto got = rtcm_subscription.WaitTakeFor(500ms);
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ((*got)->seq_id, 6U);
    EXPECT_EQ(std::memcmp((*got)->data.data(), good.data(), good.size()), 0);
    stats = link.GetRtcmStats();
    EXPECT_EQ(stats.output_count, 1U);
    link.Stop();
}

}  // namespace
}  // namespace drone::communication
