#include "communication/mavlink_handler.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

namespace drone::communication {
namespace {

std::vector<uint8_t> EncodeHeartbeat(MavlinkHandler& handler, uint8_t system_id,
                                     uint32_t custom_mode = 0) {
    return handler.Encode(
        [system_id, custom_mode](mavlink_status_t* status, mavlink_message_t* message) {
            return mavlink_msg_heartbeat_pack_status(
                system_id, MAV_COMP_ID_ONBOARD_COMPUTER, status, message,
                MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0,
                custom_mode, MAV_STATE_ACTIVE);
        });
}

TEST(MavlinkHandlerTest, EncodesAndDecodesMavlink2Heartbeat) {
    MavlinkHandler encoder(MavlinkVersion::kV2);
    MavlinkHandler decoder;
    const auto frame = EncodeHeartbeat(encoder, 42, 0x12345678u);

    ASSERT_FALSE(frame.empty());
    EXPECT_EQ(frame.front(), MAVLINK_STX);

    std::size_t callback_count = 0;
    const auto decoded_count = decoder.Feed(
        frame.data(), frame.size(),
        [&callback_count](const mavlink_message_t& message) {
            ++callback_count;
            EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_HEARTBEAT);
            EXPECT_EQ(message.sysid, 42);
            EXPECT_EQ(message.compid, MAV_COMP_ID_ONBOARD_COMPUTER);

            mavlink_heartbeat_t heartbeat{};
            mavlink_msg_heartbeat_decode(&message, &heartbeat);
            EXPECT_EQ(heartbeat.custom_mode, 0x12345678u);
            EXPECT_EQ(heartbeat.type, MAV_TYPE_ONBOARD_CONTROLLER);
        });

    EXPECT_EQ(decoded_count, 1u);
    EXPECT_EQ(callback_count, 1u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
    EXPECT_EQ(decoder.ReceivedByteCount(), frame.size());
    EXPECT_EQ(decoder.ParseErrorCount(), 0u);
    // Encode 只做编码，不再累加发送统计；发送量由链路层写串口成功后记账。
    EXPECT_EQ(encoder.SentMessageCount(), 0u);
    EXPECT_EQ(encoder.SentByteCount(), 0u);
    encoder.RecordSentFrame(frame.size());
    EXPECT_EQ(encoder.SentMessageCount(), 1u);
    EXPECT_EQ(encoder.SentByteCount(), frame.size());
}

TEST(MavlinkHandlerTest, SupportsMavlink1OutputAndInput) {
    MavlinkHandler encoder(MavlinkVersion::kV1);
    MavlinkHandler decoder;
    const auto frame = EncodeHeartbeat(encoder, 7);

    ASSERT_FALSE(frame.empty());
    EXPECT_EQ(frame.front(), MAVLINK_STX_MAVLINK1);
    EXPECT_EQ(decoder.Feed(frame.data(), frame.size(), nullptr), 1u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
}

TEST(MavlinkHandlerTest, ParsesFrameProvidedInFragments) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    const auto frame = EncodeHeartbeat(encoder, 9);
    const std::size_t split = frame.size() / 2;

    EXPECT_EQ(decoder.Feed(frame.data(), split, nullptr), 0u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 0u);

    uint8_t decoded_system_id = 0;
    EXPECT_EQ(decoder.Feed(
                  frame.data() + split, frame.size() - split,
                  [&decoded_system_id](const mavlink_message_t& message) {
                      decoded_system_id = message.sysid;
                  }),
              1u);
    EXPECT_EQ(decoded_system_id, 9);
}

TEST(MavlinkHandlerTest, ParsesMultipleFramesFromSingleBuffer) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    const auto first = EncodeHeartbeat(encoder, 10, 1);
    const auto second = EncodeHeartbeat(encoder, 10, 2);

    std::vector<uint8_t> combined = first;
    combined.insert(combined.end(), second.begin(), second.end());

    std::vector<uint32_t> custom_modes;
    EXPECT_EQ(decoder.Feed(
                  combined.data(), combined.size(),
                  [&custom_modes](const mavlink_message_t& message) {
                      mavlink_heartbeat_t heartbeat{};
                      mavlink_msg_heartbeat_decode(&message, &heartbeat);
                      custom_modes.push_back(heartbeat.custom_mode);
                  }),
              2u);
    EXPECT_EQ(custom_modes, (std::vector<uint32_t>{1, 2}));
}

TEST(MavlinkHandlerTest, RejectsBadCrcAndRecoversForFollowingFrame) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    auto damaged = EncodeHeartbeat(encoder, 11, 3);
    const auto valid = EncodeHeartbeat(encoder, 11, 4);
    ASSERT_GT(damaged.size(), 12u);
    damaged[10] ^= 0x5Au;  // MAVLink 2 头之后的第一个 payload 字节

    damaged.insert(damaged.end(), valid.begin(), valid.end());
    uint32_t received_custom_mode = 0;
    EXPECT_EQ(decoder.Feed(
                  damaged.data(), damaged.size(),
                  [&received_custom_mode](const mavlink_message_t& message) {
                      mavlink_heartbeat_t heartbeat{};
                      mavlink_msg_heartbeat_decode(&message, &heartbeat);
                      received_custom_mode = heartbeat.custom_mode;
                  }),
              1u);
    EXPECT_EQ(received_custom_mode, 4u);
    EXPECT_EQ(decoder.ParseErrorCount(), 1u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u)
        << "坏 CRC 由 framing 返回码判定，不经过生成库 parse_error/packet_rx_drop_count";
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
}

// 生成库 mavlink_frame_char_buffer 在非法 incompat 标志时调用 _mav_parse_error，
// 但返回码仍是 INCOMPLETE；本次 parse_error 只通过 decoded_status.packet_rx_drop_count
// 导出。该用例锁定 DroppedPacketCount 不再恒 0、ParseErrorCount 不再漏计。
TEST(MavlinkHandlerTest, CountsInvalidIncompatFlagsAsLibraryParseErrors) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    const auto valid = EncodeHeartbeat(encoder, 14, 9);
    // MAVLink2 帧头：STX、len=9、incompat_flags=0x02（未定义位；合法掩码仅 0x01）。
    std::vector<uint8_t> malformed{MAVLINK_STX, 9, 0x02, 0, 0, 1, 1,
                                   static_cast<uint8_t>(MAVLINK_MSG_ID_HEARTBEAT)};
    malformed.insert(malformed.end(), valid.begin(), valid.end());

    std::size_t callbacks = 0;
    EXPECT_EQ(decoder.Feed(malformed.data(), malformed.size(),
                           [&callbacks](const mavlink_message_t&) { ++callbacks; }),
              1u);
    EXPECT_EQ(callbacks, 1u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
    EXPECT_EQ(decoder.ParseErrorCount(), 1u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 1u);

    decoder.Reset();
    EXPECT_EQ(decoder.ParseErrorCount(), 0u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u);
}

// 缺字节帧（payload 少 1 字节但长度字段仍为 9）：生成库无长度校验，
// 由 CRC 兜底判 BAD_CRC；坏帧不得回调，随后合法帧必须能恢复解析。
TEST(MavlinkHandlerTest, CountsMissingByteFrameAsBadCrcAndRecovers) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    const auto valid = EncodeHeartbeat(encoder, 15, 10);
    ASSERT_EQ(valid.size(), 21u);
    std::vector<uint8_t> damaged = valid;
    damaged.erase(damaged.begin() + 10);  // 删除首个 payload 字节，长度字段不改
    damaged.push_back(0x00);              // 补 CRC2 位置，使坏帧完成判定并回到 IDLE
    damaged.insert(damaged.end(), valid.begin(), valid.end());

    std::size_t callbacks = 0;
    uint32_t received_custom_mode = 0;
    EXPECT_EQ(decoder.Feed(
                  damaged.data(), damaged.size(),
                  [&](const mavlink_message_t& message) {
                      ++callbacks;
                      mavlink_heartbeat_t heartbeat{};
                      mavlink_msg_heartbeat_decode(&message, &heartbeat);
                      received_custom_mode = heartbeat.custom_mode;
                  }),
              1u);
    EXPECT_EQ(callbacks, 1u);
    EXPECT_EQ(received_custom_mode, 10u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
    EXPECT_EQ(decoder.ParseErrorCount(), 1u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u)
        << "缺字节最终由坏 CRC 兜底，不计入生成库 parse_error";
}

// 合法半包（仅缺最后 1 字节尚未收完）不是错误：补完字节后正常解码且计数保持 0。
TEST(MavlinkHandlerTest, IncompleteFrameDoesNotCountAsParseError) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    const auto frame = EncodeHeartbeat(encoder, 16, 11);
    ASSERT_GT(frame.size(), 2u);

    EXPECT_EQ(decoder.Feed(frame.data(), frame.size() - 1, nullptr), 0u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 0u);
    EXPECT_EQ(decoder.ParseErrorCount(), 0u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u);

    const uint8_t last_byte = frame.back();
    EXPECT_EQ(decoder.Feed(&last_byte, 1, nullptr), 1u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
    EXPECT_EQ(decoder.ParseErrorCount(), 0u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u);
}

// 非法超长长度帧（len=255 远超 HEARTBEAT 最大长度 9）：本仓库未开启
// MAVLINK_CHECK_MESSAGE_LENGTH，生成库按声明长度吞完 payload 后由 CRC 判 BAD_CRC，
// 解析器必须回到 IDLE 并继续解出后续合法帧，不得越界或永久卡死。
TEST(MavlinkHandlerTest, RejectsOversizedLengthFrameAndRecovers) {
    MavlinkHandler encoder;
    MavlinkHandler decoder;
    const auto valid = EncodeHeartbeat(encoder, 17, 12);
    std::vector<uint8_t> malformed{MAVLINK_STX, 255, 0, 0, 0, 1, 1, 0, 0, 0};
    malformed.resize(malformed.size() + 255 + 2, 0);  // 255 字节 payload + 错误 CRC
    malformed.insert(malformed.end(), valid.begin(), valid.end());

    uint32_t received_custom_mode = 0;
    std::size_t callbacks = 0;
    EXPECT_EQ(decoder.Feed(
                  malformed.data(), malformed.size(),
                  [&](const mavlink_message_t& message) {
                      ++callbacks;
                      mavlink_heartbeat_t heartbeat{};
                      mavlink_msg_heartbeat_decode(&message, &heartbeat);
                      received_custom_mode = heartbeat.custom_mode;
                  }),
              1u);
    EXPECT_EQ(callbacks, 1u);
    EXPECT_EQ(received_custom_mode, 12u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 1u);
    EXPECT_EQ(decoder.ParseErrorCount(), 1u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u);
}

TEST(MavlinkHandlerTest, IndependentInstancesDoNotSharePartialFrames) {
    MavlinkHandler encoder;
    MavlinkHandler first_decoder;
    MavlinkHandler second_decoder;
    const auto frame = EncodeHeartbeat(encoder, 12);
    const std::size_t split = frame.size() / 2;

    EXPECT_EQ(first_decoder.Feed(frame.data(), split, nullptr), 0u);
    EXPECT_EQ(second_decoder.Feed(frame.data() + split, frame.size() - split, nullptr), 0u);
    EXPECT_EQ(first_decoder.ReceivedMessageCount(), 0u);
    EXPECT_EQ(second_decoder.ReceivedMessageCount(), 0u);
}

TEST(MavlinkHandlerTest, ResetClearsParserSequenceAndStatistics) {
    MavlinkHandler encoder(MavlinkVersion::kV1);
    MavlinkHandler decoder(MavlinkVersion::kV1);
    const auto frame = EncodeHeartbeat(encoder, 13);

    ASSERT_EQ(decoder.Feed(frame.data(), frame.size(), nullptr), 1u);
    decoder.Reset();

    EXPECT_EQ(decoder.OutputVersion(), MavlinkVersion::kV1);
    EXPECT_EQ(decoder.ReceivedByteCount(), 0u);
    EXPECT_EQ(decoder.ReceivedMessageCount(), 0u);
    EXPECT_EQ(decoder.SentByteCount(), 0u);
    EXPECT_EQ(decoder.SentMessageCount(), 0u);
    EXPECT_EQ(decoder.ParseErrorCount(), 0u);
    EXPECT_EQ(decoder.DroppedPacketCount(), 0u);
}

TEST(MavlinkHandlerTest, EmptyInputIsIgnored) {
    MavlinkHandler handler;
    EXPECT_EQ(handler.Feed(nullptr, 0, nullptr), 0u);
    EXPECT_EQ(handler.ReceivedByteCount(), 0u);
}

}  // namespace
}  // namespace drone::communication
