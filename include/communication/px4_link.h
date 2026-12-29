/**
 * @file px4_link.h
 * @brief PX4 通信部件接口（IPx4Link）
 *
 * 属于 drone/communication 模块。职责：与 PX4 飞控 MAVLink 双向通信——
 * 接收遥测并维护飞行状态快照（FlightStateSnapshot），发送 PX4 设定值
 * 与 MAVLink 命令并关联 ACK。只有本链路线程可以写飞控串口。
 *
 * 当前实现阶段：
 * - Px4Link 已实现独占串口线程、MAVLink 1/2 心跳、连接超时、版本与飞行遥测快照；
 * - 可靠命令队列、ACK、安全遥测请求和本地 NED 设定值已实现；
 * - 串口连续读错误时关闭端口并按 reconnect_interval 自动重开（UDP 不重连）；
 *   断链期间发布 connected=false 快照，控制器授权链随之停发；
 * - Px4LinkStub 继续保留用于骨架冒烟测试。
 *
 * 数据流：
 *   common::Topic<Px4Setpoint>（飞行控制器）──► IPx4Link ──► PX4 串口
 *   PX4 串口 ──► IPx4Link ──► common::Topic<FlightStateSnapshot>
 * 可替换边界：PX4 版本适配层。
 */
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "common/topic.h"
#include "common/types.h"
#include "communication/communication_transport.h"

namespace drone::communication {

/// 窄命令发送接口：仅暴露 SendCommand 与 ACK 计数，供状态机在
/// enable_control=true 时注入（装配期物理隔离；false 时不注入）。
class IPx4CommandSender {
public:
    virtual ~IPx4CommandSender() = default;

    /// 发送 MAVLink 命令（解锁/起飞/返航等）。
    /// @param mavlink_command MAV_CMD 常量值（实现期用 mavlink 库常量，骨架期传数值）。
    /// @param params 命令参数 param1~param7。
    /// @return 是否成功入队发送。
    virtual bool SendCommand(uint16_t mavlink_command, float param1, float param2,
                             float param3, float param4, float param5,
                             float param6, float param7) = 0;
    /// ACK 匹配成功次数。
    virtual uint64_t AckMatchCount() const = 0;
    /// ACK 超时次数。
    virtual uint64_t AckTimeoutCount() const = 0;
    /// 最近 ACK/超时状态快照（线程安全）。
    virtual common::CommandAckStatus AckStatus() const = 0;
    /// 清空排队与在途命令（故障处置）；返回后不再发送旧命令。
    /// 仅置取消标志，由链路通信线程在下一次循环执行清空；
    /// 已写入串口的命令无法撤回，最迟在下一次读超时后生效。
    virtual void CancelPendingCommands() = 0;
};

/// PX4 通信部件抽象接口。
class IPx4Link : public IPx4CommandSender {
public:
    // ---- 生命周期 ----
    /// 启动通信（打开串口、启动收发线程）。返回是否成功启动。
    virtual bool Start() = 0;
    /// 停止通信并关闭串口；幂等。
    virtual void Stop() = 0;
    /// 是否已启动。
    virtual bool IsRunning() const = 0;
    /// 当前是否收到 PX4 心跳（连接状态）。
    virtual bool IsConnected() const = 0;

    // ---- 输入 ----
    /// 绑定 PX4 设定值输入主题（IFlightController::SetpointOutput()）。
    virtual void SetInput(common::Topic<common::Px4Setpoint>& setpoint) = 0;

    // ---- 输出 ----
    /// 飞行状态快照输出主题：common::FlightStateSnapshot。
    virtual common::Topic<common::FlightStateSnapshot>& StateOutput() = 0;

    /// 最近发布的飞行状态快照拷贝（只读门禁用；未发布过时返回默认快照，
    /// connected=false）。线程安全。
    virtual common::FlightStateSnapshot LatestState() const = 0;

    // ---- 状态查询 ----
    /// 累计发送设定值帧数。
    virtual uint64_t SetpointSendCount() const = 0;
    /// 累计接收消息数。
    virtual uint64_t ReceiveCount() const = 0;
    /// 累计错误次数。
    virtual uint64_t ErrorCount() const = 0;

    /// 绑定 RTCM3 差分帧输入（机载 RTK 注入模块输出）。必须在 Start 前调用。
    /// 注入不参与控制指令队列：仅在已连接 PX4 时于通信线程按 GPS_RTCM_DATA 分片发送。
    virtual void SetRtcmInput(common::Topic<common::RtcmFrame>& rtcm) {
        (void)rtcm;
    }
    virtual uint64_t RtcmInjectedFrameCount() const { return 0; }
};

/// MAV_CMD_SET_MESSAGE_INTERVAL 请求项。
struct MavlinkMessageIntervalRequest {
    uint32_t message_id = 0;
    int32_t interval_us = 0;
};

/// 旧配置省略 px4.one_shot_message_requests 时的兜底：版本 / Home / 原点。
/// 与 config/config.json 的显式值保持一致；新配置应在 JSON 维护，本函数只服务缺省兼容。
inline const std::vector<uint32_t>& DefaultPx4OneShotMessageRequests() {
    static const std::vector<uint32_t> kRequests = {148U, 242U, 49U};
    return kRequests;
}

/// 旧配置省略 px4.message_interval_requests 时的兜底（2026-12-30 生产周期表）。
/// HEARTBEAT(0) 固定 1Hz 且不可设置，禁止加入本表。
inline const std::vector<MavlinkMessageIntervalRequest>&
DefaultPx4MessageIntervalRequests() {
    static const std::vector<MavlinkMessageIntervalRequest> kRequests = {
        {1U, 200000},   {24U, 100000},   {30U, 20000},   {32U, 20000},
        {33U, 100000},  {65U, 100000},   {147U, 1000000}, {245U, 200000},
        {49U, 1000000}, {141U, 100000},  {230U, 200000}, {241U, 1000000},
        {132U, 50000},  {242U, 1000000},
    };
    return kRequests;
}

/// PX4 串口省略键兜底（与地面站串口不同的旧配置生产默认；JSON serial 可覆盖）。
inline SerialPortConfig DefaultPx4SerialConfig() {
    SerialPortConfig config;
    config.device = "/dev/ttyS1";
    config.baud_rate = 921600;
    config.read_timeout = std::chrono::milliseconds(20);
    return config;
}

/// PX4 SITL/网络数传 UDP 省略键兜底（SITL 默认端口；JSON udp 可覆盖）。
inline UdpTransportConfig DefaultPx4UdpConfig() {
    UdpTransportConfig config;
    config.remote_address = "127.0.0.1";
    config.remote_port = 14580;
    return config;
}

/// PX4 MAVLink 链路配置。JSON 可覆盖全部字段；省略键回退本结构体默认值，
/// 解析器（config.cpp）不得另写一套默认。设备名、身份和周期在实现中禁止写死。
struct Px4LinkConfig {
    std::string transport = "serial";  ///< serial 或 udp
    SerialPortConfig serial = DefaultPx4SerialConfig();
    UdpTransportConfig udp = DefaultPx4UdpConfig();
    std::string firmware_version = "1.17.0";  ///< 当前适配目标，用于日志与版本核验
    uint8_t onboard_system_id = 1;
    uint8_t onboard_component_id = 191;  ///< MAV_COMP_ID_ONBOARD_COMPUTER
    uint8_t target_system_id = 1;
    uint8_t target_component_id = 1;     ///< MAV_COMP_ID_AUTOPILOT1
    uint8_t mavlink_version = 2;         ///< 1 或 2
    std::chrono::milliseconds heartbeat_send_interval{1000};
    std::chrono::milliseconds heartbeat_timeout{3000};
    std::chrono::milliseconds telemetry_timeout{2000};
    std::chrono::milliseconds state_publish_interval{100};
    /// 串口连续读错误后关闭端口的重试周期（仅 transport=serial；UDP 不重连）。
    std::chrono::milliseconds reconnect_interval{1000};
    std::chrono::milliseconds command_ack_timeout{1000};
    /// 直接构造 Px4LinkConfig 时的旧配置兜底；经 LoadAppConfig 加载且省略该键
    /// 时由 visual_tracking.control.frequency_hz 派生（生产 30Hz→33ms）。
    std::chrono::milliseconds setpoint_send_interval{40};
    std::chrono::milliseconds setpoint_timeout{500};
    /// 电池参数（BAT_LOW_THR/COM_LOW_BAT_ACT）未读到时按此周期重发请求。
    std::chrono::milliseconds parameter_request_interval{1000};
    /// 连接建立后超过该时长仍无有效电池参数，保持 valid=false 并节流告警。
    std::chrono::milliseconds parameter_timeout{5000};
    std::size_t setpoint_queue_capacity = 4;
    std::size_t command_queue_capacity = 16;
    std::vector<uint32_t> one_shot_message_requests;
    std::vector<MavlinkMessageIntervalRequest> message_interval_requests;

    void Validate() const;
};

/// PX4 真实通信实现：独占串口线程，心跳、版本、飞行遥测与新鲜度快照。
class Px4Link final : public IPx4Link {
public:
    explicit Px4Link(Px4LinkConfig config);
    ~Px4Link() override;

    Px4Link(const Px4Link&) = delete;
    Px4Link& operator=(const Px4Link&) = delete;

    bool Start() override;
    void Stop() override;
    bool IsRunning() const override;
    bool IsConnected() const override;

    void SetInput(common::Topic<common::Px4Setpoint>& setpoint) override;
    common::Topic<common::FlightStateSnapshot>& StateOutput() override;

    bool SendCommand(uint16_t mavlink_command, float param1, float param2,
                     float param3, float param4, float param5,
                     float param6, float param7) override;

    common::FlightStateSnapshot LatestState() const override;

    uint64_t SetpointSendCount() const override;
    uint64_t ReceiveCount() const override;
    uint64_t AckMatchCount() const override;
    uint64_t AckTimeoutCount() const override;
    common::CommandAckStatus AckStatus() const override;
    void CancelPendingCommands() override;
    uint64_t ErrorCount() const override;

    void SetRtcmInput(common::Topic<common::RtcmFrame>& rtcm) override;
    uint64_t RtcmInjectedFrameCount() const override;

    /// 指定 MAVLink message ID 的累计接收数（用于硬件 smoke 诊断）。
    uint64_t MessageReceiveCount(uint32_t message_id) const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

/// 骨架占位实现：生命周期完整，业务方法打印"未实现"节流日志并返回默认值。
class Px4LinkStub final : public IPx4Link {
public:
    Px4LinkStub();
    ~Px4LinkStub() override;

    Px4LinkStub(const Px4LinkStub&) = delete;
    Px4LinkStub& operator=(const Px4LinkStub&) = delete;

    bool Start() override;
    void Stop() override;
    bool IsRunning() const override;
    bool IsConnected() const override;

    void SetInput(common::Topic<common::Px4Setpoint>& setpoint) override;

    common::Topic<common::FlightStateSnapshot>& StateOutput() override;

    bool SendCommand(uint16_t mavlink_command, float param1, float param2,
                     float param3, float param4, float param5,
                     float param6, float param7) override;

    common::FlightStateSnapshot LatestState() const override;

    uint64_t SetpointSendCount() const override;
    uint64_t ReceiveCount() const override;
    uint64_t AckMatchCount() const override;
    uint64_t AckTimeoutCount() const override;
    common::CommandAckStatus AckStatus() const override;
    void CancelPendingCommands() override;
    uint64_t ErrorCount() const override;
    void SetRtcmInput(common::Topic<common::RtcmFrame>& rtcm) override;
    uint64_t RtcmInjectedFrameCount() const override;

private:
    bool running_ = false;
    uint64_t setpoint_send_count_ = 0;
    uint64_t receive_count_ = 0;
    uint64_t ack_match_count_ = 0;
    uint64_t ack_timeout_count_ = 0;
    uint64_t error_count_ = 0;
    common::Topic<common::FlightStateSnapshot> state_output_;
};

}  // namespace drone::communication
