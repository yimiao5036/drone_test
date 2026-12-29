#include "communication/px4_link.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <deque>
#include <exception>
#include <initializer_list>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <spdlog/spdlog.h>

#include "communication/mavlink_handler.h"

#if defined(__GNUC__) || defined(__clang__)
// 单测弱符号注入点（仅 px4_link_test 定义；生产可执行未定义时解析为空，不改变行为）：
// - BeforeCommandWrite：COMMAND_LONG 实际写 transport 前调用，返回 false 注入写失败；
// - PauseBeforeDisconnectPublish：心跳超时路径在发布断开快照前调用，用于确定性验证接口时序。
extern "C" bool DronePx4LinkTestBeforeCommandWrite(uint64_t sequence,
                                                   const uint8_t* data,
                                                   std::size_t size)
    __attribute__((weak));
extern "C" void DronePx4LinkTestPauseBeforeDisconnectPublish() __attribute__((weak));
#define DRONE_PX4_LINK_HAS_TEST_HOOKS 1
#endif

namespace drone::communication {

namespace {

// ============================================================================
// Px4Link —— PX4 MAVLink 链路唯一拥有者（真实实现）。
//
// 职责：
//   - 按 transport 打开 PX4 串口或 SITL UDP，启动一条独占通信线程；
//   - 通过 MavlinkHandler 增量解析 MAVLink 1/2，只处理目标 PX4 身份的消息；
//   - 定期发送机载电脑 HEARTBEAT，维护 connected/armed/mode/system_status；
//   - 解析 PX4 飞行遥测（落地/全局/局部位置、姿态、GPS、电池、Home、RC、固件），
//     按 telemetry_timeout 独立判新，发布 FlightStateSnapshot；
//   - 可靠 COMMAND_LONG 命令队列 + ACK 匹配/超时，以及安全遥测请求；
//   - 本地 NED 位置/速度设定值发送与过期保护；
//   - 串口连续读错误时关闭端口并按 reconnect_interval 自动重开（UDP 不重连）。
// 边界：不实现姿态/机体系/全局设定值。
// 线程模型：WorkerLoop 独占读写 transport，其它线程只能经 Topic/有界队列间接发送。
// ============================================================================

/// 串口连续读错误达到该次数即判定设备/链路丢失，进入重连。
/// 单次 EIO/EINTR 不触发，避免把瞬时错误当成拔线。
constexpr uint32_t kSerialReadErrorReconnectThreshold = 3;
/// 命令发送失败后的重试退避：避免写失败时在同一轮循环里死循环重试同一条命令。
constexpr uint64_t kCommandSendRetryBackoffMs = 50;
// 内部遥测请求写失败被丢弃后的重新排队周期：低频重排，既不堵关键命令，又保证
// 首次建链时 SET_MESSAGE_INTERVAL 偶发丢失后能自愈（否则遥测流永不开启）。
constexpr uint64_t kTelemetryRequestRetryMs = 1000;
// 内部遥测请求队列容量（2026-12-03 P2-3）：**不能**复用
// `px4.command_queue_capacity`。生产配置是 3 条 one_shot + 13 条 interval 请求
// = 16 条，正好等于 command_queue_capacity=16，余量为 0；一旦某条写失败触发
// "整批重排"（telemetry_requests_queued_=false → QueueTelemetryRequests），
// 队列里剩下的请求会先把容量占满，尾部 141/230/241/132 等关键遥测请求被
// EnqueueCommand 静默丢弃（返回值被 (void) 忽略、不计错误），对应的遥测流就
// 再也开不起来。这里给遥测队列独立容量并留足余量。
constexpr std::size_t kTelemetryQueueCapacity = 64;
// 设定值下发速率统计周期（2026-11-02）：0082 实飞 ULG 里 PX4 记录到的位置设定值
// 间隔中位数 0.21s（≈5Hz），与配置的 50ms 不符；需要机载侧自行计数对齐，判断是
// “真的只发了 5Hz”还是“记录抽稀”。
constexpr uint64_t kSetpointStatPeriodMs = 10000;
/// 同一条队首命令连续发送失败上限；超过即丢弃，避免坏链路永久堵住命令队列。
constexpr uint32_t kMaxCommandSendAttempts = 10;
/// 重连失败日志：首次 + 每 10 次，避免设备长期不在时刷屏。
bool ShouldLogReconnectAttempt(uint64_t attempts) {
    return attempts == 1 || attempts % 10 == 0;
}

// 异常日志节流：第 1 次与每满 100 次打印，防止高频刷屏。
bool ShouldLogThrottled(std::uint64_t count) {
    return count == 1 || count % 100 == 0;
}

// 单调时钟毫秒，用于心跳/遥测/ACK/设定值时效判断。
uint64_t MonotonicMs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

// 电池守卫读取的 PX4 参数名（自动分配/起飞门禁使用，见设计文档 §9）。
constexpr char kParamBatteryLowThreshold[] = "BAT_LOW_THR";
constexpr char kParamLowBatteryAction[] = "COM_LOW_BAT_ACT";

// MAVLink param_id 为 char[16]：长度恰为 16 时没有 NUL 结尾，不能直接用 strcmp。
bool ParamIdMatches(const char (&param_id)[16], const char* expected) {
    const std::size_t expected_length = std::strlen(expected);
    if (expected_length > sizeof(param_id)) {
        return false;
    }
    if (std::memcmp(param_id, expected, expected_length) != 0) {
        return false;
    }
    return expected_length == sizeof(param_id) || param_id[expected_length] == '\0';
}

}  // namespace

// PX4 配置校验：传输方式、身份、版本、周期与超时、队列容量与请求 ID 范围。
void Px4LinkConfig::Validate() const {
    if (transport == "serial") {
        serial.Validate();
    } else if (transport == "udp") {
        udp.Validate();
    } else {
        throw std::invalid_argument("PX4 transport 必须是 serial 或 udp");
    }
    if (firmware_version.empty()) {
        throw std::invalid_argument("PX4 固件版本标识不能为空");
    }
    if (onboard_system_id == 0 || onboard_component_id == 0) {
        throw std::invalid_argument("机载电脑 MAVLink system/component ID 不能为 0");
    }
    if (target_system_id == 0 || target_component_id == 0) {
        throw std::invalid_argument("PX4 MAVLink system/component ID 不能为 0");
    }
    if (mavlink_version != 1 && mavlink_version != 2) {
        throw std::invalid_argument("MAVLink 版本必须是 1 或 2");
    }
    if (serial.read_timeout.count() <= 0 ||
        heartbeat_send_interval.count() <= 0 || heartbeat_timeout.count() <= 0 ||
        telemetry_timeout.count() <= 0 || state_publish_interval.count() <= 0 ||
        reconnect_interval.count() <= 0 || command_ack_timeout.count() <= 0 ||
        setpoint_send_interval.count() <= 0 || setpoint_timeout.count() <= 0) {
        throw std::invalid_argument("PX4 链路读取、遥测、命令 ACK、设定值周期与超时必须为正数");
    }
    if (parameter_request_interval.count() <= 0 || parameter_timeout.count() <= 0) {
        throw std::invalid_argument("PX4 参数请求周期与超时必须为正数");
    }
    if (setpoint_queue_capacity == 0 || command_queue_capacity == 0) {
        throw std::invalid_argument("PX4 设定值和命令队列容量必须大于 0");
    }
    for (uint32_t message_id : one_shot_message_requests) {
        if (message_id > 0xFFFFFFU) {
            throw std::invalid_argument("MAVLink 单次请求消息 ID 超出 24 位范围");
        }
    }
    for (const auto& request : message_interval_requests) {
        if (request.message_id > 0xFFFFFFU || request.interval_us <= 0) {
            throw std::invalid_argument("MAVLink 消息频率请求 ID 必须为 24 位且周期必须为正数");
        }
    }
}

// PIMPL：把 Px4Link 的复杂状态与线程封装在 Impl，对外暴露稳定接口。
class Px4Link::Impl final {
public:
    explicit Impl(Px4LinkConfig config)
        : config_(std::move(config)),
          transport_(config_.transport == "serial"
                         ? CreateSerialTransport(config_.serial)
                         : CreateUdpTransport(config_.udp)),
          mavlink_(config_.mavlink_version == 1 ? MavlinkVersion::kV1
                                                : MavlinkVersion::kV2) {
        config_.Validate();
        SPDLOG_INFO("PX4 通信部件创建: firmware={} transport={} onboard={}/{} target={}/{} mavlink={}",
                    config_.firmware_version, transport_->Description(),
                    config_.onboard_system_id, config_.onboard_component_id,
                    config_.target_system_id, config_.target_component_id,
                    config_.mavlink_version);
    }

    ~Impl() {
        Stop();
        SPDLOG_INFO("PX4 通信部件销毁: transport={}", transport_->Description());
    }

    // 启动：打开传输并复位 MAVLink/状态/命令缓存，订阅设定值，启动工作线程。幂等。
    bool Start() {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (running_.load(std::memory_order_acquire)) {
            return true;
        }

        try {
            transport_->Open();
            transport_->Flush();
            mavlink_.Reset();  // 清半包/序号，避免重连后残留污染

            state_ = common::FlightStateSnapshot{};
            {
                std::lock_guard<std::mutex> state_lock(state_mutex_);
                latest_state_snapshot_ = common::FlightStateSnapshot{};
            }
            state_sequence_ = 0;
            last_heartbeat_time_ms_ = 0;
            ResetTelemetryTimes();
            InvalidateBatteryParameters();
            ClearCommands();
            cached_setpoint_.reset();
            next_command_sequence_.store(1, std::memory_order_relaxed);
            telemetry_requests_queued_ = false;
            firmware_version_logged_ = false;
            last_logged_gps_fix_type_.reset();
            reconnect_pending_ = false;
            read_error_streak_ = 0;
            next_reconnect_ms_ = 0;
            reconnect_attempts_ = 0;
            connected_.store(false, std::memory_order_release);

            if (setpoint_topic_ != nullptr) {
                setpoint_subscription_ = setpoint_topic_->Subscribe(
                    config_.setpoint_queue_capacity,
                    common::Topic<common::Px4Setpoint>::OverflowPolicy::kDropOldest);
            }
            if (rtcm_topic_ != nullptr) {
                rtcm_subscription_ = rtcm_topic_->Subscribe(
                    16, common::Topic<common::RtcmFrame>::OverflowPolicy::kDropOldest);
            }
            rtcm_seq_id_ = 0;
            rtcm_injected_frame_count_.store(0, std::memory_order_relaxed);
            rtcm_dropped_count_.store(0, std::memory_order_relaxed);
            rtcm_fragment_sent_count_ = 0;
            rtcm_disconnected_drop_count_ = 0;
            rtcm_send_failure_count_ = 0;

            running_.store(true, std::memory_order_release);
            worker_ = std::thread(&Impl::WorkerLoop, this);
        } catch (const std::exception& error) {
            running_.store(false, std::memory_order_release);
            connected_.store(false, std::memory_order_release);
            setpoint_subscription_.Reset();
            ClearCommands();
            transport_->Close();
            const uint64_t count = error_count_.fetch_add(1, std::memory_order_relaxed) + 1;
            if (ShouldLogThrottled(count)) {
                SPDLOG_ERROR("PX4 通信启动失败: transport={} error={}，累计 {}",
                             transport_->Description(), error.what(), count);
            }
            return false;
        }

        SPDLOG_INFO("PX4 通信启动: transport={}", transport_->Description());
        return true;
    }

    // 停止：清运行标志并等待线程退出，再关闭传输、清命令/设定值缓存。幂等。
    void Stop() {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (!running_.exchange(false, std::memory_order_acq_rel)) {
            return;
        }

        if (worker_.joinable()) {
            worker_.join();
        }
        setpoint_subscription_.Reset();
        rtcm_subscription_.Reset();
        ClearCommands();
        cached_setpoint_.reset();
        transport_->Close();
        connected_.store(false, std::memory_order_release);
        const uint64_t injected =
            rtcm_injected_frame_count_.load(std::memory_order_relaxed);
        const uint64_t dropped =
            rtcm_dropped_count_.load(std::memory_order_relaxed);
        if (injected > 0 || dropped > 0 || rtcm_disconnected_drop_count_ > 0 ||
            rtcm_send_failure_count_ > 0) {
            SPDLOG_INFO(
                "PX4 RTCM 注入汇总: 注入帧={} 发送分片={} 丢弃(超长/空={} 断连跳过={}) 写失败={}",
                injected, rtcm_fragment_sent_count_, dropped,
                rtcm_disconnected_drop_count_, rtcm_send_failure_count_);
        }
        SPDLOG_INFO("PX4 通信停止: transport={}", transport_->Description());
    }

    bool IsRunning() const {
        return running_.load(std::memory_order_acquire);
    }

    // 与 LatestState() 同锁读取同一份已发布快照：连接/断开转换期间不会出现
    // “IsConnected 已 false 而 LatestState().connected 仍 true”的中间状态。
    // 内部命令/发送门禁继续使用 connected_ 原子量，热路径不加此锁。
    bool IsConnected() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return latest_state_snapshot_.connected;
    }

    // 绑定设定值输入。必须在 Start 前调用，运行中不允许改绑。
    void SetInput(common::Topic<common::Px4Setpoint>& setpoint) {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (running_.load(std::memory_order_acquire)) {
            const uint64_t count = error_count_.fetch_add(1, std::memory_order_relaxed) + 1;
            if (ShouldLogThrottled(count)) {
                SPDLOG_ERROR("PX4 设定值 Topic 必须在 Start 前绑定，累计 {}", count);
            }
            return;
        }
        setpoint_topic_ = &setpoint;
    }

    common::Topic<common::FlightStateSnapshot>& StateOutput() {
        return state_output_;
    }

    // 外部命令入口：要求已运行且已连接；成功仅表示入队，不代表 PX4 已接受。
    bool SendCommand(uint16_t command, float param1, float param2, float param3,
                     float param4, float param5, float param6, float param7) {
        if (!running_.load(std::memory_order_acquire) ||
            !connected_.load(std::memory_order_acquire)) {
            return false;
        }
        CommandRequest request;
        request.command = command;
        request.params = {param1, param2, param3, param4, param5, param6, param7};
        request.internal = false;
        return EnqueueCommand(std::move(request));
    }

    // 绑定 RTCM 输入 Topic。必须 Start 前调用；运行中拒绝并计错。
    void SetRtcmInput(common::Topic<common::RtcmFrame>& rtcm) {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (running_.load(std::memory_order_acquire)) {
            error_count_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        rtcm_topic_ = &rtcm;
    }

    uint64_t RtcmInjectedFrameCount() const {
        return rtcm_injected_frame_count_.load(std::memory_order_relaxed);
    }

    // 消费 RTCM 输入队列并在通信线程内发送。只发送已通过地面站校验的完整 RTCM3 帧：
    // 未连接 PX4 时直接丢弃（不缓存旧差分数据，避免重连后灌入过期帧）。
    void DrainRtcmInput() {
        if (rtcm_topic_ == nullptr) {
            return;
        }
        while (auto message = rtcm_subscription_.TryTake()) {
            const common::RtcmFrame& rtcm = **message;
            if (!connected_.load(std::memory_order_acquire)) {
                ++rtcm_disconnected_drop_count_;
                continue;
            }
            (void)SendRtcmFrame(rtcm.data);
        }
    }

    // 将一帧 RTCM3 按 GPS_RTCM_DATA(#233) 规则分片发送（MAVLink 2，身份为机载）。
    // 超过 720 字节直接丢弃并计数；恰好 180 整数倍时补 len=0 结束片。
    bool SendRtcmFrame(const std::vector<uint8_t>& data) {
        const std::size_t len = data.size();
        if (len == 0 || len > 720) {
            const uint64_t dropped =
                rtcm_dropped_count_.fetch_add(1, std::memory_order_relaxed) + 1;
            if (ShouldLogThrottled(dropped)) {
                SPDLOG_WARN("PX4 RTCM 帧长度非法已丢弃: len={}B 上限=720B 累计={}",
                            len, dropped);
            }
            return false;
        }
        const uint8_t seq = rtcm_seq_id_ & 0x1f;
        rtcm_seq_id_ = static_cast<uint8_t>((rtcm_seq_id_ + 1) & 0x1f);
        bool any_sent = false;
        if (len <= 180) {
            any_sent = SendRtcmFragment(static_cast<uint8_t>((seq << 3) & 0xf8),
                                        data.data(), static_cast<uint8_t>(len));
        } else {
            std::size_t frag_id = 0;
            for (std::size_t offset = 0; offset < len;
                 offset += 180, ++frag_id) {
                const std::size_t chunk = std::min<std::size_t>(180, len - offset);
                const uint8_t flags = static_cast<uint8_t>(
                    ((seq << 3) | ((frag_id & 0x03) << 1) | 0x01) & 0xff);
                any_sent |= SendRtcmFragment(flags, data.data() + offset,
                                             static_cast<uint8_t>(chunk));
            }
            if (len % 180 == 0 && frag_id < 4) {
                const uint8_t flags = static_cast<uint8_t>(
                    ((seq << 3) | ((frag_id & 0x03) << 1) | 0x01) & 0xff);
                any_sent |= SendRtcmFragment(flags, nullptr, 0);
            }
        }
        if (any_sent) {
            rtcm_injected_frame_count_.fetch_add(1, std::memory_order_relaxed);
        }
        return any_sent;
    }

    // 发送单个 GPS_RTCM_DATA 分片；data 为 nullptr 时发送 len=0 结束片。
    bool SendRtcmFragment(uint8_t flags, const uint8_t* data, uint8_t len) {
        std::array<uint8_t, 180> payload{};
        if (data != nullptr && len > 0) {
            std::memcpy(payload.data(), data, len);
        }
        const auto frame = mavlink_.Encode(
            [this, flags, len, &payload](mavlink_status_t* status,
                                         mavlink_message_t* message) {
                return mavlink_msg_gps_rtcm_data_pack_status(
                    config_.onboard_system_id, config_.onboard_component_id,
                    status, message, flags, len, payload.data());
            });
        if (frame.empty() || !transport_->Write(frame.data(), frame.size())) {
            error_count_.fetch_add(1, std::memory_order_relaxed);
            const uint64_t count = ++rtcm_send_failure_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("RTCM 注入帧发送失败: flags={} len={} 累计 {}",
                            flags, len, count);
            }
            return false;
        }
        mavlink_.RecordSentFrame(frame.size());
        ++rtcm_fragment_sent_count_;
        return true;
    }

    uint64_t SetpointSendCount() const {
        return setpoint_send_count_.load(std::memory_order_relaxed);
    }

    uint64_t ReceiveCount() const {
        return receive_count_.load(std::memory_order_relaxed);
    }

    uint64_t AckMatchCount() const {
        return ack_match_count_.load(std::memory_order_relaxed);
    }

    uint64_t AckTimeoutCount() const {
        return ack_timeout_count_.load(std::memory_order_relaxed);
    }

    // 最近 ACK/超时状态快照；由通信线程写、其它线程只读，互斥量保护一次结构拷贝。
    common::CommandAckStatus AckStatus() const {
        std::lock_guard<std::mutex> lock(ack_status_mutex_);
        return ack_status_;
    }

    // 取消排队与在途命令（2026-12-03 P1-09）：
    // 立即在 command_mutex_ 内清空所有已排队命令，并记录序号水印 cancel_before_sequence_；
    // 通信线程仅清理 sequence < cancel_before_sequence_ 的在途命令，绝不会误删
    // CancelPendingCommands() 返回后新入队的命令。
    void CancelPendingCommands() {
        std::lock_guard<std::mutex> lock(command_mutex_);
        command_queue_.clear();
        telemetry_command_queue_.clear();
        // 取消水印与序号分配同锁：水印之前的序号必属于取消前已入队/已出队命令，
        // 水印之后分配的序号属于取消返回后的新命令，绝不会被误删。
        cancel_before_sequence_ =
            next_command_sequence_.load(std::memory_order_relaxed);
        // 旧队首可能正处在写失败重排路径：复位连续失败计数与退避，避免污染新命令。
        command_send_attempts_ = 0;
        next_command_send_ms_ = 0;
    }

    uint64_t ErrorCount() const {
        return error_count_.load(std::memory_order_relaxed);
    }

    /// 浮点遥测有限性校验（2026-12-03 P2-3）。见 HandleLocalPosition 的说明。
    static bool AllFinite(std::initializer_list<float> values) {
        for (float value : values) {
            if (!std::isfinite(value)) {
                return false;
            }
        }
        return true;
    }

    /// 非法浮点帧诊断：计入错误数并按"第 1 次 + 每满 100 次"节流告警。
    void LogNonFiniteFrame(const char* message_name) {
        const uint64_t count =
            ++non_finite_frame_count_;
        const uint64_t errors =
            error_count_.fetch_add(1, std::memory_order_relaxed) + 1;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("PX4 遥测帧含 NaN/Inf，已按未收到处理: message={} "
                        "累计非法帧 {} 累计错误 {}",
                        message_name, count, errors);
        }
    }

    uint64_t MessageReceiveCount(uint32_t message_id) const {
        if (message_id >= message_receive_counts_.size()) {
            return 0;
        }
        return message_receive_counts_[message_id].load(std::memory_order_relaxed);
    }

    // 最近发布快照的只读拷贝；未发布过时返回默认快照（connected=false）。
    common::FlightStateSnapshot LatestState() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return latest_state_snapshot_;
    }

private:
    using SetpointSubscription = common::Topic<common::Px4Setpoint>::Subscription;

    // 一条待发送命令：自带递增序号、MAV_CMD、7 参数与是否内部（自动遥测请求）。
    struct CommandRequest {
        uint64_t sequence = 0;
        uint16_t command = 0;
        std::array<float, 7> params{};
        bool internal = false;
    };

    // 在途单条命令及其发送时刻，用于 ACK 超时判断。
    struct InFlightCommand {
        CommandRequest request;
        uint64_t sent_time_ms = 0;
    };

    // 当前缓存并重复发送的设定值与接收时刻，用于过期保护。
    struct CachedSetpoint {
        common::Px4Setpoint value;
        uint64_t accepted_time_ms = 0;
    };

    // 命令入队（有界队列）：外部单次命令进关键队列，内部遥测请求（可重放、
    // 非控制指令）进独立的遥测队列，避免遥测请求挤占关键命令名额或堵住队头。
    bool EnqueueCommand(CommandRequest request) {
        std::lock_guard<std::mutex> lock(command_mutex_);
        // 连接/运行准入与入队、序号分配同锁：ClearCommands 在锁内撤销 connected_ 并清队列，
        // 因此不存在“SendCommand 看到已连接→断连清队列→旧检查结果才入队”的残留窗口。
        if (!running_.load(std::memory_order_acquire) ||
            !connected_.load(std::memory_order_acquire)) {
            return false;
        }
        auto& queue = request.internal ? telemetry_command_queue_ : command_queue_;
        // 关键命令用配置容量（与地面站一致）；内部遥测请求用独立容量，避免
        // "整批重排"把尾部请求挤掉（见 kTelemetryQueueCapacity 说明）。
        const std::size_t capacity =
            request.internal ? kTelemetryQueueCapacity
                             : config_.command_queue_capacity;
        if (queue.size() >= capacity) {
            const uint64_t count = error_count_.fetch_add(1, std::memory_order_relaxed) + 1;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("PX4 命令队列已满: capacity={} command={} internal={}，累计错误 {}",
                            capacity, request.command,
                            request.internal, count);
            }
            return false;
        }
        // 序号分配与入队同锁完成：CancelPendingCommands 在同一把锁内读取
        // next_command_sequence_ 作为取消水印，两者形成全序，不会遗漏已分配旧序号的入队。
        request.sequence =
            next_command_sequence_.fetch_add(1, std::memory_order_relaxed);
        queue.push_back(std::move(request));
        return true;
    }

    // 清空排队与在途命令并撤销连接准入；在心跳断开/Stop/启动异常/重连时调用，
    // 禁止重连后恢复旧命令。connected_ 在 command_mutex_ 内下降，与 EnqueueCommand
    // 的锁内复查配合，确保断连返回后不会再有窗口内入队的命令残留。
    void ClearCommands() {
        std::lock_guard<std::mutex> lock(command_mutex_);
        connected_.store(false, std::memory_order_release);
        command_queue_.clear();
        telemetry_command_queue_.clear();
        cancel_before_sequence_ = 0;
        in_flight_command_.reset();
        // 重试状态一并复位：否则重连后仍会继承上一次链路的退避与失败计数。
        command_send_attempts_ = 0;
        next_command_send_ms_ = 0;
    }

    // 首次建立心跳后，按 JSON 自动排队单次请求与频率请求（internal 命令）。
    void QueueTelemetryRequests() {
        for (uint32_t message_id : config_.one_shot_message_requests) {
            CommandRequest request;
            request.command = MAV_CMD_REQUEST_MESSAGE;
            request.params[0] = static_cast<float>(message_id);
            request.internal = true;
            (void)EnqueueCommand(std::move(request));
        }
        for (const auto& interval : config_.message_interval_requests) {
            CommandRequest request;
            request.command = MAV_CMD_SET_MESSAGE_INTERVAL;
            request.params[0] = static_cast<float>(interval.message_id);
            request.params[1] = static_cast<float>(interval.interval_us);
            request.internal = true;
            (void)EnqueueCommand(std::move(request));
        }
        if (!config_.one_shot_message_requests.empty() ||
            !config_.message_interval_requests.empty()) {
            SPDLOG_INFO("PX4 遥测请求已入队: one_shot={} intervals={}",
                        config_.one_shot_message_requests.size(),
                        config_.message_interval_requests.size());
        }
    }

    /// 串口读错误达到阈值：立即置断开、清命令/遥测，关闭 fd，并按
    /// reconnect_interval 重开。该函数只由 WorkerLoop 调用；UDP 不重连。
    void EnterSerialReconnect(const char* reason, uint64_t now_ms) {
        if (config_.transport != "serial" || reconnect_pending_) {
            return;
        }
        reconnect_pending_ = true;
        reconnect_attempts_ = 0;
        read_error_streak_ = 0;
        connected_.store(false, std::memory_order_release);
        state_.connected = false;
        telemetry_requests_queued_ = false;
        ClearCommands();
        cached_setpoint_.reset();
        InvalidateVolatileState();
        next_reconnect_ms_ = now_ms + static_cast<uint64_t>(
                                          config_.reconnect_interval.count());
        try {
            transport_->Close();
        } catch (const std::exception& error) {
            SPDLOG_WARN("PX4 串口关闭失败（继续重连）: {}", error.what());
        }
        SPDLOG_WARN("PX4 串口链路中断，关闭端口准备重连: reason={} device={} "
                    "interval_ms={}",
                    reason, config_.serial.device,
                    config_.reconnect_interval.count());
        // 立即发布断开快照，FlightController 授权链随之撤权停发。
        PublishState(now_ms);
    }

    /// 按 reconnect_interval 尝试重开串口；成功后重置解析器/遥测并等待心跳，
    /// 失败只记录节流 WARN，工作线程保持运行。
    void TrySerialReconnect(uint64_t now_ms) {
        if (!reconnect_pending_ || config_.transport != "serial" ||
            now_ms < next_reconnect_ms_) {
            return;
        }
        ++reconnect_attempts_;
        try {
            transport_->Open();
            transport_->Flush();
            mavlink_.Reset();
            state_ = common::FlightStateSnapshot{};
            last_heartbeat_time_ms_ = 0;
            heartbeat_seen_ = false;
            takeoff_ref_pending_ = false;
            baro_ref_pending_ = false;
            ResetTelemetryTimes();
            InvalidateBatteryParameters();
            ClearCommands();
            cached_setpoint_.reset();
            telemetry_requests_queued_ = false;
            firmware_version_logged_ = false;
            rc_link_present_ = false;
            connected_.store(false, std::memory_order_release);
            reconnect_pending_ = false;
            read_error_streak_ = 0;
            SPDLOG_INFO("PX4 串口重连成功: device={} attempts={}，等待心跳",
                        config_.serial.device, reconnect_attempts_);
            // 重置后的快照必须是断开态；收到新心跳后才重新 connected。
            PublishState(now_ms);
        } catch (const std::exception& error) {
            try {
                transport_->Close();
            } catch (...) {
            }
            next_reconnect_ms_ = now_ms + static_cast<uint64_t>(
                                              config_.reconnect_interval.count());
            if (ShouldLogReconnectAttempt(reconnect_attempts_)) {
                SPDLOG_WARN("PX4 串口重连失败: device={} attempts={} error={}"
                            "（下次 {} ms 后重试）",
                            config_.serial.device, reconnect_attempts_, error.what(),
                            config_.reconnect_interval.count());
            }
        }
    }

    // 通信线程主循环：读传输 → 解析 MAVLink → 消费设定值 → 检查心跳/命令超时 →
    // 发送下一条命令与到期的心跳/设定值/状态快照。
    void WorkerLoop() {
        auto next_heartbeat = std::chrono::steady_clock::now();
        auto next_state_publish = next_heartbeat;
        auto next_setpoint_send = next_heartbeat;
        // 固定相位推进：发送时刻由上一截止时刻累加周期决定，而不是“本次
        // 发送完成时刻 + 周期”。后者会把循环/阻塞读取的抖动永久累积进
        // 周期，33ms 目标常退化为 40ms（25Hz）。若已经落后超过一个周期，
        // 则从当前时刻重新起算，不连发补偿帧。
        const auto advance_deadline = [](auto& deadline, const auto period,
                                         const auto now) {
            deadline += period;
            if (deadline <= now) {
                deadline = now + period;
            }
        };
        last_setpoint_stat_ms_ = MonotonicMs();
        std::array<uint8_t, 512> read_buffer{};

        while (running_.load(std::memory_order_acquire)) {
            const uint64_t loop_now_ms = MonotonicMs();
            if (reconnect_pending_) {
                TrySerialReconnect(loop_now_ms);
                // 重连期间不读旧 fd、不发心跳/setpoint；短暂睡眠避免空转。
                const auto wait = std::min(config_.reconnect_interval,
                                           std::chrono::milliseconds(100));
                std::this_thread::sleep_for(wait);
                continue;
            }

            const std::ptrdiff_t count = transport_->Read(read_buffer.data(), read_buffer.size());
            if (count > 0) {
                read_error_streak_ = 0;
                mavlink_.Feed(
                    read_buffer.data(), static_cast<std::size_t>(count),
                    [this](const mavlink_message_t& message) { HandleMessage(message); });
            } else if (count < 0) {
                error_count_.fetch_add(1, std::memory_order_relaxed);
                if (config_.transport == "serial" &&
                    ++read_error_streak_ >= kSerialReadErrorReconnectThreshold) {
                    EnterSerialReconnect("连续串口读取错误", loop_now_ms);
                    continue;
                }
                // 串口持续异常时避免通信线程无等待自旋；UDP 仍只按读超时退避。
                const auto retry_delay = config_.transport == "serial"
                                             ? config_.serial.read_timeout
                                             : config_.udp.read_timeout;
                std::this_thread::sleep_for(retry_delay);
            } else {
                read_error_streak_ = 0;
            }

            const auto now = std::chrono::steady_clock::now();
            const uint64_t now_ms = MonotonicMs();
            DrainSetpointInput(now_ms);   // 消费控制器新设定值
            DrainRtcmInput();             // 消费 RTCM3 差分帧并注入 PX4
            CheckHeartbeatTimeout(now_ms); // 心跳超时断连
            SendParameterRequestsIfDue(now_ms);  // 重试未读到的电池参数
            CheckCommandTimeout(now_ms);   // 在途命令 ACK 超时
            // 外部取消请求（2026-12-03 P1-09）：仅撤掉水印之前的在途命令，
            // 绝不影响 CancelPendingCommands() 之后新入队的命令。
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                if (in_flight_command_ &&
                    in_flight_command_->request.sequence <
                        cancel_before_sequence_) {
                    in_flight_command_.reset();
                }
            }
            SendNextCommand(now_ms);       // 发送下一条排队命令
            // 遥测请求写失败被丢弃后低频重排（不影响关键命令队列与退避）。
            if (connected_.load(std::memory_order_acquire) &&
                !telemetry_requests_queued_ && now_ms >= next_telemetry_retry_ms_) {
                telemetry_requests_queued_ = true;
                next_telemetry_retry_ms_ = now_ms + kTelemetryRequestRetryMs;
                QueueTelemetryRequests();
            }

            if (now >= next_setpoint_send) {
                SendSetpointIfDue(now_ms);
                advance_deadline(next_setpoint_send,
                                 config_.setpoint_send_interval, now);
            }
            if (now_ms - last_setpoint_stat_ms_ >= kSetpointStatPeriodMs) {
                ReportSetpointRate(now_ms);
            }
            if (now >= next_heartbeat) {
                SendHeartbeat();
                advance_deadline(next_heartbeat,
                                 config_.heartbeat_send_interval, now);
            }
            if (now >= next_state_publish) {
                PublishState(now_ms);
                advance_deadline(next_state_publish,
                                 config_.state_publish_interval, now);
            }
        }

        if (connected_.exchange(false, std::memory_order_acq_rel)) {
            SPDLOG_INFO("PX4 通信线程停止，连接状态置为断开");
        }
        state_.connected = false;
        InvalidateVolatileState();
        cached_setpoint_.reset();
        PublishState(MonotonicMs());
    }

    // 设定值结构合法性：必须有效、本地 NED(frame_id=3)、位置/速度类型、数值有限，
    // 且不能同时启用 yaw 与 yaw_rate。
    bool IsSetpointStructurallyValid(const common::Px4Setpoint& setpoint) const {
        if (!setpoint.valid || setpoint.header.frame_id != 3 ||
            (setpoint.type != common::SetpointType::kPosition &&
             setpoint.type != common::SetpointType::kVelocity) ||
            !std::isfinite(setpoint.x) || !std::isfinite(setpoint.y) ||
            !std::isfinite(setpoint.z) ||
            (setpoint.use_yaw && !std::isfinite(setpoint.yaw_deg)) ||
            (setpoint.use_yaw_rate && !std::isfinite(setpoint.yaw_rate_dps)) ||
            (setpoint.use_yaw && setpoint.use_yaw_rate)) {
            return false;
        }
        // 位置前馈（P3）：只允许位置型；掩码合法且置位轴有限。
        // 掩码为 0 时（所有旧生产者）不改变任何既有接受条件。
        const uint8_t ff_mask = setpoint.feedforward_valid_mask;
        if ((ff_mask & static_cast<uint8_t>(~common::kVelocityValidAll)) != 0) {
            return false;
        }
        if (ff_mask != 0) {
            if (setpoint.type != common::SetpointType::kPosition) {
                return false;
            }
            if ((ff_mask & common::kVelocityValidNorth) != 0 &&
                !std::isfinite(setpoint.feedforward_vx_mps)) {
                return false;
            }
            if ((ff_mask & common::kVelocityValidEast) != 0 &&
                !std::isfinite(setpoint.feedforward_vy_mps)) {
                return false;
            }
            if ((ff_mask & common::kVelocityValidDown) != 0 &&
                !std::isfinite(setpoint.feedforward_vz_mps)) {
                return false;
            }
        }
        return true;
    }

    // 设定值最大生存期 = min(配置超时, 头部自带有效期)，头部未给则用配置上限。
    uint64_t SetpointMaxAgeMs(const common::Px4Setpoint& setpoint) const {
        const uint64_t configured =
            static_cast<uint64_t>(config_.setpoint_timeout.count());
        if (setpoint.header.valid_for_ms == 0) {
            return configured;
        }
        return std::min(configured, setpoint.header.valid_for_ms);
    }

    // 判断缓存设定值是否仍在有效期；无头部时间则用接收时刻。
    bool IsSetpointFresh(const CachedSetpoint& cached, uint64_t now_ms) const {
        const uint64_t timestamp = cached.value.header.receive_time_ms != 0
                                       ? cached.value.header.receive_time_ms
                                       : cached.accepted_time_ms;
        return now_ms >= timestamp &&
               now_ms - timestamp <= SetpointMaxAgeMs(cached.value);
    }

    // 设定值拒绝统计与节流警告。
    void RejectSetpoint(const char* reason) {
        const uint64_t count =
            setpoint_reject_count_.fetch_add(1, std::memory_order_relaxed) + 1;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("PX4 设定值拒绝: reason={}，累计 {}", reason, count);
        }
    }

    // 消费设定值队列：无效即清缓存停发；结构非法/已过期则拒绝并清缓存。
    void DrainSetpointInput(uint64_t now_ms) {
        while (auto message = setpoint_subscription_.TryTake()) {
            const common::Px4Setpoint& setpoint = **message;
            if (!setpoint.valid) {
                cached_setpoint_.reset();
                continue;
            }
            if (!IsSetpointStructurallyValid(setpoint)) {
                RejectSetpoint("类型、坐标系、数值或 yaw 选择非法");
                cached_setpoint_.reset();
                continue;
            }

            CachedSetpoint candidate{setpoint, now_ms};
            if (!IsSetpointFresh(candidate, now_ms)) {
                RejectSetpoint("收到时已过期或时间戳在未来");
                cached_setpoint_.reset();
                continue;
            }
            cached_setpoint_ = std::move(candidate);
        }
    }

    // 依据设定值类型构造严格的目标 type mask：始终忽略加速度，位置型忽略速度、
    // 速度型忽略位置，未启用的 yaw/yaw_rate 置忽略位。
    uint16_t BuildSetpointTypeMask(const common::Px4Setpoint& setpoint) const {
        uint16_t mask = POSITION_TARGET_TYPEMASK_AX_IGNORE |
                        POSITION_TARGET_TYPEMASK_AY_IGNORE |
                        POSITION_TARGET_TYPEMASK_AZ_IGNORE;
        if (setpoint.type == common::SetpointType::kPosition) {
            // P3：位置始终有效；速度轴按前馈掩码逐轴放行。
            // 掩码为 0 时三个 IGNORE 全置位，与旧行为逐位一致。
            const uint8_t ff_mask = setpoint.feedforward_valid_mask;
            if ((ff_mask & common::kVelocityValidNorth) == 0) {
                mask |= POSITION_TARGET_TYPEMASK_VX_IGNORE;
            }
            if ((ff_mask & common::kVelocityValidEast) == 0) {
                mask |= POSITION_TARGET_TYPEMASK_VY_IGNORE;
            }
            if ((ff_mask & common::kVelocityValidDown) == 0) {
                mask |= POSITION_TARGET_TYPEMASK_VZ_IGNORE;
            }
        } else {
            mask |= POSITION_TARGET_TYPEMASK_X_IGNORE |
                    POSITION_TARGET_TYPEMASK_Y_IGNORE |
                    POSITION_TARGET_TYPEMASK_Z_IGNORE;
        }
        if (!setpoint.use_yaw) {
            mask |= POSITION_TARGET_TYPEMASK_YAW_IGNORE;
        }
        if (!setpoint.use_yaw_rate) {
            mask |= POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;
        }
        return mask;
    }

    // 按周期重复发送当前缓存设定值；过期则停止并清缓存。只在心跳连接期间发送。
    // 每 kSetpointStatPeriodMs 汇总一次设定值实际下发速率（只读计数，热路径无锁）。
    // 空闲静默抑制：地面待命连续无下发（sent==0 且拒绝/错误无新增）时，只打一次归零收口，
    // 避免待命期每 10 s 重复打印大量 "本次=0 速率=0.0Hz"。
    void ReportSetpointRate(uint64_t now_ms) {
        const uint64_t total = setpoint_send_count_.load(std::memory_order_relaxed);
        const uint64_t rejects =
            setpoint_reject_count_.load(std::memory_order_relaxed);
        const uint64_t errors = error_count_.load(std::memory_order_relaxed);
        const uint64_t window = now_ms - last_setpoint_stat_ms_;
        const uint64_t sent = total - last_setpoint_stat_count_;
        const bool activity = sent > 0 ||
                              rejects != last_setpoint_stat_rejects_ ||
                              errors != last_setpoint_stat_errors_;
        last_setpoint_stat_ms_ = now_ms;
        last_setpoint_stat_count_ = total;
        last_setpoint_stat_rejects_ = rejects;
        last_setpoint_stat_errors_ = errors;
        if (!activity && !last_setpoint_stat_active_) {
            return;
        }
        last_setpoint_stat_active_ = activity;
        const double rate = window > 0 ? static_cast<double>(sent) * 1000.0 /
                                            static_cast<double>(window)
                                      : 0.0;
        SPDLOG_INFO(
            "PX4 设定值下发统计: 窗口={}ms 本次={} 速率={:.1f}Hz 累计={} 拒绝={} "
            "写错误={}",
            window, sent, rate, total, rejects, errors);
    }

    void SendSetpointIfDue(uint64_t now_ms) {
        if (!connected_.load(std::memory_order_acquire) || !cached_setpoint_) {
            return;
        }
        if (!IsSetpointFresh(*cached_setpoint_, now_ms)) {
            RejectSetpoint("缓存设定值已过期，停止发送");
            cached_setpoint_.reset();
            return;
        }

        const common::Px4Setpoint& setpoint = cached_setpoint_->value;
        const bool position = setpoint.type == common::SetpointType::kPosition;
        constexpr float kDegreesToRadians = 0.01745329251994329577f;
        const float yaw = setpoint.use_yaw ? setpoint.yaw_deg * kDegreesToRadians : 0.f;
        const float yaw_rate = setpoint.use_yaw_rate
                                   ? setpoint.yaw_rate_dps * kDegreesToRadians
                                   : 0.f;
        const uint16_t type_mask = BuildSetpointTypeMask(setpoint);
        // 位置+速度前馈（P3）：位置型按掩码逐轴填速度字段；未置位轴写 0
        //（type mask 同时忽略该轴）。速度型仍用 x/y/z 作为速度。
        const uint8_t ff_mask = setpoint.feedforward_valid_mask;
        const float position_x = position ? setpoint.x : 0.f;
        const float position_y = position ? setpoint.y : 0.f;
        const float position_z = position ? setpoint.z : 0.f;
        const float velocity_x = position
            ? (((ff_mask & common::kVelocityValidNorth) != 0)
                   ? setpoint.feedforward_vx_mps
                   : 0.f)
            : setpoint.x;
        const float velocity_y = position
            ? (((ff_mask & common::kVelocityValidEast) != 0)
                   ? setpoint.feedforward_vy_mps
                   : 0.f)
            : setpoint.y;
        const float velocity_z = position
            ? (((ff_mask & common::kVelocityValidDown) != 0)
                   ? setpoint.feedforward_vz_mps
                   : 0.f)
            : setpoint.z;
        const auto frame = mavlink_.Encode(
            [this, now_ms, type_mask, position_x, position_y, position_z,
             velocity_x, velocity_y, velocity_z, yaw, yaw_rate](
                mavlink_status_t* status, mavlink_message_t* message) {
                return mavlink_msg_set_position_target_local_ned_pack_status(
                    config_.onboard_system_id, config_.onboard_component_id,
                    status, message, static_cast<uint32_t>(now_ms),
                    config_.target_system_id, config_.target_component_id,
                    MAV_FRAME_LOCAL_NED, type_mask,
                    position_x, position_y, position_z,
                    velocity_x, velocity_y, velocity_z,
                    0.f, 0.f, 0.f, yaw, yaw_rate);
            });
        if (frame.empty() || !transport_->Write(frame.data(), frame.size())) {
            error_count_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        mavlink_.RecordSentFrame(frame.size());
        setpoint_send_count_.fetch_add(1, std::memory_order_relaxed);
    }

    // 分发 PX4 消息：先按目标二元身份过滤，再按 msgid 路由到各解码处理器。
    void HandleMessage(const mavlink_message_t& message) {
        if (message.sysid != config_.target_system_id ||
            message.compid != config_.target_component_id) {
            return;
        }

        receive_count_.fetch_add(1, std::memory_order_relaxed);
        if (message.msgid < message_receive_counts_.size()) {
            message_receive_counts_[message.msgid].fetch_add(1, std::memory_order_relaxed);
        }
        const uint64_t now_ms = MonotonicMs();
        switch (message.msgid) {
            case MAVLINK_MSG_ID_HEARTBEAT:
                HandleHeartbeat(message, now_ms);
                break;
            case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
                HandleExtendedSystemState(message, now_ms);
                break;
            case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
                HandleGlobalPosition(message, now_ms);
                break;
            case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
                HandleLocalPosition(message, now_ms);
                break;
            case MAVLINK_MSG_ID_ATTITUDE:
                HandleAttitude(message, now_ms);
                break;
            case MAVLINK_MSG_ID_GPS_RAW_INT:
                HandleGps(message, now_ms);
                break;
            case MAVLINK_MSG_ID_SYS_STATUS:
                HandleSystemStatus(message, now_ms);
                break;
            case MAVLINK_MSG_ID_BATTERY_STATUS:
                HandleBatteryStatus(message, now_ms);
                break;
            case MAVLINK_MSG_ID_HOME_POSITION:
                HandleHomePosition(message);
                break;
            case MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN:
                HandleGpsGlobalOrigin(message);
                break;
            case MAVLINK_MSG_ID_RC_CHANNELS:
                HandleRcChannels(message, now_ms);
                break;
            case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                HandleAutopilotVersion(message);
                break;
            case MAVLINK_MSG_ID_COMMAND_ACK:
                HandleCommandAck(message, now_ms);
                break;
            case MAVLINK_MSG_ID_PARAM_VALUE:
                HandleParamValue(message, now_ms);
                break;
            // ---- 估计器与传感器健康（2026-11-17，降落与估计器保护 P1）----
            case MAVLINK_MSG_ID_ALTITUDE:
                HandleAltitude(message, now_ms);
                break;
            case MAVLINK_MSG_ID_ESTIMATOR_STATUS:
                HandleEstimatorStatus(message, now_ms);
                break;
            case MAVLINK_MSG_ID_VIBRATION:
                HandleVibration(message, now_ms);
                break;
            case MAVLINK_MSG_ID_STATUSTEXT:
                HandleStatustext(message, now_ms);
                break;
            case MAVLINK_MSG_ID_DISTANCE_SENSOR:
                HandleDistanceSensor(message, now_ms);
                break;
            default:
                break;
        }
    }

    // 心跳处理：仅接受 PX4 autopilot；解析 armed/mode/system_status，
    // 首次连接时排队安全遥测请求。custom_mode 高位为 main/sub mode。
    void HandleHeartbeat(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_heartbeat_t heartbeat{};
        mavlink_msg_heartbeat_decode(&message, &heartbeat);
        if (heartbeat.autopilot != MAV_AUTOPILOT_PX4) {
            return;
        }

        last_heartbeat_time_ms_ = now_ms;
        state_.connected = true;
        // 解锁上升沿抓取起飞基准（2026-11-04；2026-12-03 P0-3 修复空中重连误锁）：
        // 只有在已观测过前置心跳（heartbeat_seen_）且 armed 由 false→true 跃变时，
        // 才视为地面解锁上升沿；空中串口重连/进程重启收到的首条心跳即使 armed=true，
        // 也不得把空中高度锁成 0 m 基准（此时由 HOME_POSITION.z 退化兜底）。
        const bool was_heartbeat_seen = heartbeat_seen_;
        const bool was_armed = state_.armed;
        heartbeat_seen_ = true;
        state_.armed =
            (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        if (state_.armed && !was_armed && was_heartbeat_seen) {
            state_.takeoff_ref_valid = false;
            takeoff_ref_pending_ = true;
            // 气压基准可能比解锁晚到（ALTITUDE 5Hz）：允许在解锁后一小段时间内补抓，
            // 由 HandleAltitude 用"仍在地面附近"约束——绝不空中补抓，否则基准本身
            // 就是当时高度，气压 AGL 恒为 0，交叉校验会变成假阴性。
            state_.baro_takeoff_ref_valid = false;
            baro_ref_pending_ = true;
            CaptureTakeoffReference();
        } else if (!state_.armed && was_armed) {
            // 2026-12-03 P1-08：连续架次上锁下降沿清空上一架次起飞基准与补抓挂起标志，
            // 避免地面待机或下一架次解锁前继续沿用上一架次基准。
            state_.takeoff_ref_valid = false;
            state_.baro_takeoff_ref_valid = false;
            takeoff_ref_pending_ = false;
            baro_ref_pending_ = false;
        }
        state_.base_mode = heartbeat.base_mode;
        state_.custom_mode = heartbeat.custom_mode;
        state_.flight_mode = static_cast<uint8_t>((heartbeat.custom_mode >> 16U) & 0xFFU);
        state_.flight_sub_mode = static_cast<uint8_t>((heartbeat.custom_mode >> 24U) & 0xFFU);
        state_.system_status = heartbeat.system_status;

        // 先置连接原子标志再发布快照：IsConnected()/LatestState() 均读同一份快照；
        // connected_ 先就绪可保证调用方看到 IsConnected()==true 后立即 SendCommand 不会被误拒。
        if (!connected_.exchange(true, std::memory_order_acq_rel)) {
            // 连接起点用于 parameter_timeout 判据；断连时由
            // InvalidateBatteryParameters() 清零。
            connected_since_ms_ = now_ms;
            SPDLOG_INFO("PX4 心跳已连接: source={}/{} mode={}/{} armed={}",
                        message.sysid, message.compid, state_.flight_mode,
                        state_.flight_sub_mode, state_.armed);
            if (!telemetry_requests_queued_) {
                telemetry_requests_queued_ = true;
                next_telemetry_retry_ms_ = now_ms + kTelemetryRequestRetryMs;
                QueueTelemetryRequests();
            }
        }
        PublishState(now_ms);
    }

    // 落地状态：仅当非 UNDEFINED 才算有效。
    void HandleExtendedSystemState(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_extended_sys_state_t extended{};
        mavlink_msg_extended_sys_state_decode(&message, &extended);
        state_.landed_state_valid =
            extended.landed_state != MAV_LANDED_STATE_UNDEFINED;
        state_.landed = extended.landed_state == MAV_LANDED_STATE_ON_GROUND;
        last_landed_time_ms_ = now_ms;
    }

    // 全局位置：经纬度 1e7，速度 cm/s → m/s。
    // LOCAL_POSITION_NED（25 Hz）有效且新鲜时不覆写局部 NED 速度，避免两路
    // 不同步速度交替覆盖影响 EstimatorGuard 的速度补偿跳变判据。
    void HandleGlobalPosition(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_global_position_int_t position{};
        mavlink_msg_global_position_int_decode(&message, &position);
        state_.latitude_1e7 = position.lat;
        state_.longitude_1e7 = position.lon;
        state_.altitude_mm = position.alt;
        if (!IsTelemetryFresh(last_local_position_time_ms_, now_ms)) {
            state_.vx_mps = static_cast<float>(position.vx) / 100.f;
            state_.vy_mps = static_cast<float>(position.vy) / 100.f;
            state_.vz_mps = static_cast<float>(position.vz) / 100.f;
        }
        state_.global_position_valid = true;
        last_global_position_time_ms_ = now_ms;
    }

    // 局部 NED 位置与速度（m / m/s）。
    void HandleLocalPosition(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_local_position_ned_t position{};
        mavlink_msg_local_position_ned_decode(&message, &position);
        // 2026-12-03 P2-3：MAVLink 的 float 字段可能是 NaN/Inf（EKF 发散、结构体
        // 未填充、链路位错）。此前无校验直接写入快照并置 local_position_valid=true，
        // NaN 会一路传染——控制器把它做成设定值 → PX4 整帧拒收 → 停发；估计器
        // 差分跳变判据也会被 NaN 短路。非法帧按"未收到"处理：不写字段、不置有效位、
        // 不推进时间戳，让既有的超龄判据自然接管。
        if (!AllFinite({position.x, position.y, position.z, position.vx,
                        position.vy, position.vz})) {
            LogNonFiniteFrame("LOCAL_POSITION_NED");
            return;
        }
        state_.local_x_m = position.x;
        state_.local_y_m = position.y;
        state_.local_z_m = position.z;
        state_.vx_mps = position.vx;
        state_.vy_mps = position.vy;
        state_.vz_mps = position.vz;
        state_.local_position_valid = true;
        last_local_position_time_ms_ = now_ms;
        // 单独记录到达时刻：EstimatorGuard 的跳变判据要按"帧间隔"折算允许位移，
        // 只靠 PublishState 的发布时刻会把 25Hz 的同一帧比较两次。
        state_.local_position_time_valid = true;
        state_.local_position_time_ms = now_ms;
        // 解锁时若尚无局部位置，这里补抓（基准只能取解锁后第一帧，不能延后）。
        CaptureTakeoffReference();
    }

    // 抓取起飞基准（解锁上升沿或其后第一帧局部位置）。
    // 只取一次：pending 在成功写入后清零；若 PX4 已明确报空中（!landed），拒绝锁基准。
    void CaptureTakeoffReference() {
        if (!takeoff_ref_pending_ || !state_.local_position_valid) {
            return;
        }
        if (state_.landed_state_valid && !state_.landed) {
            takeoff_ref_pending_ = false;
            baro_ref_pending_ = false;
            SPDLOG_WARN("放弃锁定起飞高度基准：飞控已处于空中（!landed），避免误把空中高度锁为 0m");
            return;
        }
        state_.takeoff_ref_local_z_m = state_.local_z_m;
        state_.takeoff_ref_valid = true;
        takeoff_ref_pending_ = false;
        SPDLOG_INFO("起飞高度基准已锁定: local_z={:.2f}m（相对高度=EKF 差分）",
                    static_cast<double>(state_.takeoff_ref_local_z_m));
        // 同一时刻锁纯气压基准：ALTITUDE.altitude_monotonic 来自 vehicle_air_data.baro_alt_meter，
        // 真正独立于 EKF local_z，两者相减即真"气压 AGL"，用于交叉校验 EKF 是否拉偏/重置。
        if (baro_ref_pending_ && state_.baro_altitude_valid) {
            state_.baro_takeoff_ref_monotonic_m = state_.baro_monotonic_m;
            state_.baro_takeoff_ref_valid = true;
            baro_ref_pending_ = false;
            SPDLOG_INFO("起飞气压基准已锁定: monotonic={:.2f}m（用于 EKF 高度交叉校验）",
                        static_cast<double>(state_.baro_takeoff_ref_monotonic_m));
        }
    }

    // EKF 投影参考锚点（GPS_GLOBAL_ORIGIN，内容为 LOCAL_POSITION_NED.ref_*）。
    // 该消息为变化触发式（PX4 仅在锚点变化 >1.1cm 或收到请求时发送一条），
    // 无周期新鲜度语义：valid 在连接期间保持，收到计数用于判读锚点稳定性。
    void HandleGpsGlobalOrigin(const mavlink_message_t& message) {
        mavlink_gps_global_origin_t origin{};
        mavlink_msg_gps_global_origin_decode(&message, &origin);
        // (0,0) 视为未初始化锚点（与 Home 同口径的显式防护）。
        if (origin.latitude == 0 && origin.longitude == 0) {
            return;
        }
        // 2026-12-14 高度基准统一：LOCAL_POSITION_NED.z 是相对 EKF 锚点海拔的 NED 高度
        // （z = ref_alt - point_alt），锚点海拔每抬升 Δ，同一点的 local_z 就增加 Δ。
        // 起飞瞬间锁定的 takeoff_ref_local_z_m 属于旧锚点坐标系，必须随锚点海拔变化
        // 同步平移 +Δ，否则空中 GPS_GLOBAL_ORIGIN 重设后 RelativeAltitudeBaseZ /
        // EkfAboveTakeoffLockedM 会把 EKF 相对起飞高度算偏 Δ，连带 S13a、围栏高度、
        // FlightController 钳制与 EstimatorGuard 交叉校验使用不一致的基准。
        if (state_.ned_ref_valid && state_.takeoff_ref_valid) {
            const int64_t delta_alt_mm =
                static_cast<int64_t>(origin.altitude) -
                static_cast<int64_t>(state_.ned_ref_alt_mm);
            state_.takeoff_ref_local_z_m +=
                static_cast<float>(static_cast<double>(delta_alt_mm) * 1e-3);
        }
        state_.ned_ref_lat_1e7 = origin.latitude;
        state_.ned_ref_lon_1e7 = origin.longitude;
        state_.ned_ref_alt_mm = origin.altitude;
        state_.ned_ref_valid = true;
        ++state_.ned_ref_received_count;
    }

    // 姿态欧拉角（弧度）。
    void HandleAttitude(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_attitude_t attitude{};
        mavlink_msg_attitude_decode(&message, &attitude);
        // 2026-12-03 P2-3：同 HandleLocalPosition，非法姿态帧按"未收到"处理，
        // 否则 NaN 会被当成有效姿态驱动视觉伺服的机体系旋转与视场判定。
        // 2026-12-29：角速率与欧拉角一起校验；非有限时整帧丢弃，避免把 NaN
        // 传入延迟预测的自运动补偿。
        if (!AllFinite({attitude.roll, attitude.pitch, attitude.yaw,
                        attitude.rollspeed, attitude.pitchspeed,
                        attitude.yawspeed})) {
            LogNonFiniteFrame("ATTITUDE");
            return;
        }
        state_.roll_rad = attitude.roll;
        state_.pitch_rad = attitude.pitch;
        state_.yaw_rad = attitude.yaw;
        state_.roll_rate_radps = attitude.rollspeed;
        state_.pitch_rate_radps = attitude.pitchspeed;
        state_.yaw_rate_radps = attitude.yawspeed;
        state_.attitude_rates_valid = true;
        state_.attitude_valid = true;
        state_.attitude_time_valid = true;
        state_.attitude_time_ms = now_ms;
        last_attitude_time_ms_ = now_ms;
    }

    static const char* GpsFixTypeName(uint8_t fix_type) {
        switch (fix_type) {
            case 0: return "无GPS";
            case 1: return "无定位";
            case 2: return "2D定位";
            case 3: return "3D定位";
            case 4: return "DGPS";
            case 5: return "RTK浮点";
            case 6: return "RTK固定";
            case 7: return "静态基站";
            case 8: return "PPP";
            default: return "未知";
        }
    }

    // GPS：记录 fix_type 与是否达到 3D fix；fix_type 变化时记一条状态日志（便于外场确认 RTK Float/Fixed）。
    void HandleGps(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_gps_raw_int_t gps{};
        mavlink_msg_gps_raw_int_decode(&message, &gps);
        state_.gps_state_valid = true;
        state_.gps_fix_type = gps.fix_type;
        state_.gps_fix = gps.fix_type >= GPS_FIX_TYPE_3D_FIX;
        // MAVLink 约定：satellites_visible=255、eph/epv=UINT16_MAX 表示未知，
        // 不伪装成有效数值；eph/epv 单位 cm，换算为米。
        state_.gps_satellites_valid =
            gps.satellites_visible != std::numeric_limits<uint8_t>::max();
        if (state_.gps_satellites_valid) {
            state_.gps_satellites_visible = gps.satellites_visible;
        }
        state_.gps_accuracy_valid =
            gps.eph != std::numeric_limits<uint16_t>::max() &&
            gps.epv != std::numeric_limits<uint16_t>::max();
        if (state_.gps_accuracy_valid) {
            state_.gps_eph_m = static_cast<float>(gps.eph) / 100.f;
            state_.gps_epv_m = static_cast<float>(gps.epv) / 100.f;
        }
        if (!last_logged_gps_fix_type_.has_value() ||
            *last_logged_gps_fix_type_ != gps.fix_type) {
            const std::string prev_text =
                last_logged_gps_fix_type_.has_value()
                    ? fmt::format("{}({})", *last_logged_gps_fix_type_,
                                  GpsFixTypeName(*last_logged_gps_fix_type_))
                    : std::string("--");
            SPDLOG_INFO(
                "PX4 GPS定位状态变化: {} -> {}({}) 卫星={} eph={:.2f}m epv={:.2f}m",
                prev_text, gps.fix_type, GpsFixTypeName(gps.fix_type),
                state_.gps_satellites_valid
                    ? std::to_string(state_.gps_satellites_visible)
                    : std::string("--"),
                state_.gps_accuracy_valid ? state_.gps_eph_m : -1.f,
                state_.gps_accuracy_valid ? state_.gps_epv_m : -1.f);
            last_logged_gps_fix_type_ = gps.fix_type;
        }
        last_gps_time_ms_ = now_ms;
    }

    // 系统状态：总压 mV→V、电流 cA→A、剩余 %；无效值（UINT16_MAX/-1）保持标志为假。
    void HandleSystemStatus(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_sys_status_t status{};
        mavlink_msg_sys_status_decode(&message, &status);
        if (status.voltage_battery != std::numeric_limits<uint16_t>::max()) {
            state_.battery_voltage_v =
                static_cast<float>(status.voltage_battery) / 1000.f;
            state_.battery_valid = true;
            last_battery_time_ms_ = now_ms;
        }
        state_.battery_current_valid = status.current_battery >= 0;
        if (state_.battery_current_valid) {
            state_.battery_current_a =
                static_cast<float>(status.current_battery) / 100.f;
        }
        state_.battery_remaining_valid = status.battery_remaining >= 0;
        if (state_.battery_remaining_valid) {
            state_.battery_remaining_pct =
                static_cast<float>(status.battery_remaining);
        }
        // 板载传感器健康位：GYRO/ACCEL/MAG/AHRS 任一不健康都是估计器不可信的
        // 直接证据（2026-11-17 罗盘 #1 失效就属这条，当时我们只看电池）。
        state_.sensors_status_valid = true;
        state_.sensors_present = status.onboard_control_sensors_present;
        state_.sensors_health = status.onboard_control_sensors_health;
        state_.sensors_enabled = status.onboard_control_sensors_enabled;
        last_sensors_status_time_ms_ = now_ms;
    }

    // 气压高度（ALTITUDE，141）：与 EKF local_z 不同源，用于交叉校验。
    // PX4 v1.17 `ALTITUDE.hpp` 中 altitude_monotonic = vehicle_air_data.baro_alt_meter
    // 才是真正独立于 EKF 的纯气压计高度（altitude_amsl 在室外有 GPS 时是 EKF 自身，
    // 仅作诊断日志保留）。
    void HandleAltitude(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_altitude_t altitude{};
        mavlink_msg_altitude_decode(&message, &altitude);
        if (!std::isfinite(altitude.altitude_monotonic)) {
            return;
        }
        state_.baro_altitude_valid = true;
        last_altitude_time_ms_ = now_ms;
        state_.baro_monotonic_m = altitude.altitude_monotonic;
        if (std::isfinite(altitude.altitude_amsl)) {
            state_.baro_amsl_m = altitude.altitude_amsl;
        }
        state_.baro_local_up_m = altitude.altitude_local;
        state_.baro_relative_m = altitude.altitude_relative;
        // bottom_clearance 由 EKF 的地形估计给出：装雷达后才可靠，负值表示无测量。
        state_.baro_bottom_clearance_m = altitude.bottom_clearance;
        // 补抓气压起飞基准（2026-12-03 P1-08）：要求仍处于 armed 且未明确离地，
        // 同时 PX4 相对高度在 5m 以内；若已明确离地则放弃挂起，绝不在空中补抓。
        if (baro_ref_pending_) {
            if (!state_.armed || (state_.landed_state_valid && !state_.landed)) {
                baro_ref_pending_ = false;
            } else if (std::isfinite(altitude.altitude_relative) &&
                       std::fabs(altitude.altitude_relative) <= 5.f) {
                state_.baro_takeoff_ref_monotonic_m = altitude.altitude_monotonic;
                state_.baro_takeoff_ref_valid = true;
                baro_ref_pending_ = false;
                SPDLOG_INFO("起飞气压基准已补抓: monotonic={:.2f}m relative={:.2f}m",
                            static_cast<double>(state_.baro_takeoff_ref_monotonic_m),
                            static_cast<double>(altitude.altitude_relative));
            }
        }
    }

    // 估计器状态（ESTIMATOR_STATUS，230）：原始值全部透出，极性判断留给
    // EstimatorGuard（不同 MAVLink 方言的 flags 位语义不同，见 estimator_guard.h）。
    void HandleEstimatorStatus(const mavlink_message_t& message,
                               uint64_t now_ms) {
        mavlink_estimator_status_t status{};
        mavlink_msg_estimator_status_decode(&message, &status);
        state_.estimator_status_valid = true;
        state_.estimator_flags = status.flags;
        state_.estimator_vel_ratio = status.vel_ratio;
        state_.estimator_pos_horiz_ratio = status.pos_horiz_ratio;
        state_.estimator_pos_vert_ratio = status.pos_vert_ratio;
        state_.estimator_mag_ratio = status.mag_ratio;
        state_.estimator_hagl_ratio = status.hagl_ratio;
        state_.estimator_pos_horiz_accuracy_m = status.pos_horiz_accuracy;
        state_.estimator_pos_vert_accuracy_m = status.pos_vert_accuracy;
        state_.estimator_status_time_ms = now_ms;
        last_estimator_status_time_ms_ = now_ms;
    }

    // 振动（VIBRATION，241）：本次事故的根因之一是 Z 轴振动与削波，仅透出不告警。
    void HandleVibration(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_vibration_t vibration{};
        mavlink_msg_vibration_decode(&message, &vibration);
        state_.vibration_valid = true;
        last_vibration_time_ms_ = now_ms;
        state_.vibration_x = vibration.vibration_x;
        state_.vibration_y = vibration.vibration_y;
        state_.vibration_z = vibration.vibration_z;
        state_.vibration_clipping_0 = vibration.clipping_0;
        state_.vibration_clipping_1 = vibration.clipping_1;
        state_.vibration_clipping_2 = vibration.clipping_2;
    }

    // PX4 文本告警（STATUSTEXT，253）：`Arming denied: ...`、EKF 故障等只走这条。
    // 落盘节流：同一文本 10s 内只打一条；INFO 及以下只计数丢弃。
    void HandleStatustext(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_statustext_t status{};
        mavlink_msg_statustext_decode(&message, &status);
        char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1] = {};
        mavlink_msg_statustext_get_text(&message, text);
        if (text[0] == '\0') {
            return;
        }
        state_.statustext_valid = true;
        state_.statustext_severity = status.severity;
        state_.statustext_text.assign(text, strnlen(text, sizeof(text)));
        state_.statustext_time_ms = now_ms;

        // INFO/NOTICE 不覆盖 warn_statustext_*，也不落盘（PX4 会周期刷
        // "EKF2 IMU0 is using GPS" 之类）。
        if (status.severity > MAV_SEVERITY_WARNING) {
            return;
        }
        state_.warn_statustext_valid = true;
        state_.warn_statustext_severity = status.severity;
        state_.warn_statustext_text = state_.statustext_text;
        state_.warn_statustext_time_ms = now_ms;
        constexpr uint64_t kSameTextIntervalMs = 10000;
        if (state_.statustext_text == last_statustext_log_text_ &&
            now_ms - last_statustext_log_ms_ < kSameTextIntervalMs) {
            ++statustext_suppressed_;
            return;
        }
        last_statustext_log_text_ = state_.statustext_text;
        last_statustext_log_ms_ = now_ms;
        const uint32_t suppressed = statustext_suppressed_;
        statustext_suppressed_ = 0;
        const std::string suffix = suppressed != 0
                                       ? " (抑制 " + std::to_string(suppressed) +
                                             " 条同文本)"
                                       : std::string();
        if (status.severity <= MAV_SEVERITY_CRITICAL) {
            SPDLOG_ERROR("PX4 文本告警: severity={} text={}{}", status.severity,
                         state_.statustext_text, suffix);
        } else {
            SPDLOG_WARN("PX4 文本告警: severity={} text={}{}", status.severity,
                        state_.statustext_text, suffix);
        }
    }

    // 测距传感器（DISTANCE_SENSOR，132）：P5 雷达（2026-11-18 起进入单一高度出口）。
    // 除既有字段外补 `signal_quality` 与到达时刻：高度出口要判"质量 + 时效"，
    // 且**超量程时 PX4 的 TFmini 驱动干脆不再发布本消息**（`TFMINI.cpp` 里
    // `distance_m<0` 直接 `-EAGAIN`），所以"没新数据"本身就是超量程的主要表现。
    void HandleDistanceSensor(const mavlink_message_t& message,
                              uint64_t now_ms) {
        mavlink_distance_sensor_t sensor{};
        mavlink_msg_distance_sensor_decode(&message, &sensor);
        // 多路测距实例时只保留下视那一路：已有下视读数后，其它朝向不再覆盖
        // （P5 只用向下测距，高度出口也会按 orientation 再判一次）。
        if (state_.distance_time_valid &&
            state_.distance_orientation == common::kDistanceOrientationDownward &&
            sensor.orientation != common::kDistanceOrientationDownward) {
            return;
        }
        state_.distance_min_m = static_cast<float>(sensor.min_distance) / 100.f;
        state_.distance_max_m = static_cast<float>(sensor.max_distance) / 100.f;
        state_.distance_type = sensor.type;
        state_.distance_orientation = sensor.orientation;
        // UINT16_MAX / 0 都表示"本帧无有效测量"，不是 0 米。
        state_.distance_valid =
            sensor.current_distance != std::numeric_limits<uint16_t>::max() &&
            sensor.current_distance != 0;
        state_.distance_m = static_cast<float>(sensor.current_distance) / 100.f;
        // 编码见 types.h：0=未知（驱动没有质量指标）、1=invalid、2~100=质量百分比。
        state_.distance_signal_quality = sensor.signal_quality;
        state_.distance_time_valid = true;
        state_.distance_time_ms = now_ms;
    }

    // 电池状态：累加各电芯电压求总压，仅处理动力电池 id=0。
    void HandleBatteryStatus(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_battery_status_t battery{};
        mavlink_msg_battery_status_decode(&message, &battery);
        if (battery.id != 0) {
            return;  // V1 仅使用动力电池 0，避免多电池状态互相覆盖。
        }

        uint32_t voltage_mv = 0;
        for (std::size_t index = 0; index < 10; ++index) {
            const uint16_t cell_voltage = battery.voltages[index];
            if (cell_voltage != std::numeric_limits<uint16_t>::max()) {
                voltage_mv += cell_voltage;
            }
        }
        for (std::size_t index = 0; index < 4; ++index) {
            const uint16_t cell_voltage = battery.voltages_ext[index];
            if (cell_voltage > 0) {
                voltage_mv += cell_voltage;
            }
        }
        if (voltage_mv > 0) {
            state_.battery_voltage_v = static_cast<float>(voltage_mv) / 1000.f;
            state_.battery_valid = true;
            last_battery_time_ms_ = now_ms;
        }
        state_.battery_current_valid = battery.current_battery >= 0;
        if (state_.battery_current_valid) {
            state_.battery_current_a =
                static_cast<float>(battery.current_battery) / 100.f;
        }
        state_.battery_remaining_valid = battery.battery_remaining >= 0;
        if (state_.battery_remaining_valid) {
            state_.battery_remaining_pct =
                static_cast<float>(battery.battery_remaining);
        }
    }

    // Home 点：经纬度 1e7、MSL 高度与 EKF 局部高度（NED z）；到达后保持有效直到断连。
    // home.z 作为 `common::RelativeAltitudeBaseZ` 在未锁起飞快照（地面待命/空中重连）
    // 时的退化基准；解锁起飞后基准锁定为 `takeoff_ref_local_z_m`，避免空中 Home 刷新拉偏相对高度。
    void HandleHomePosition(const mavlink_message_t& message) {
        mavlink_home_position_t home{};
        mavlink_msg_home_position_decode(&message, &home);
        // 2026-12-03 P2-3：`home.z` 是 float（其余为整型不可能非法）。它同时是
        // `RelativeAltitudeBaseZ` 的退化基准，NaN 会让整套相对高度计算失效。
        if (!AllFinite({home.z})) {
            LogNonFiniteFrame("HOME_POSITION");
            return;
        }
        state_.home_lat_1e7 = home.latitude;
        state_.home_lon_1e7 = home.longitude;
        state_.home_altitude_mm = home.altitude;
        state_.home_local_z_m = home.z;
        state_.home_local_z_valid = true;
        state_.home_valid = true;
    }

    // RC 通道：记录 RSSI 与链路有效性；不自动等同于人工接管。
    void HandleRcChannels(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_rc_channels_t rc{};
        mavlink_msg_rc_channels_decode(&message, &rc);
        state_.rc_rssi = rc.rssi;
        state_.rc_state_valid = true;
        rc_link_present_ = rc.chancount > 0 &&
                           (rc.rssi == std::numeric_limits<uint8_t>::max() || rc.rssi > 0);
        state_.rc_connected = rc_link_present_;
        last_rc_time_ms_ = now_ms;
    }

    // 固件版本与能力：从 flight_sw_version 主/次/补丁；与配置比对并在不一致时告警。
    void HandleAutopilotVersion(const mavlink_message_t& message) {
        mavlink_autopilot_version_t version{};
        mavlink_msg_autopilot_version_decode(&message, &version);
        state_.flight_sw_version = version.flight_sw_version;
        state_.firmware_major =
            static_cast<uint8_t>((version.flight_sw_version >> 24U) & 0xFFU);
        state_.firmware_minor =
            static_cast<uint8_t>((version.flight_sw_version >> 16U) & 0xFFU);
        state_.firmware_patch =
            static_cast<uint8_t>((version.flight_sw_version >> 8U) & 0xFFU);
        state_.autopilot_capabilities = version.capabilities;
        state_.autopilot_version_valid = true;

        if (!firmware_version_logged_) {
            firmware_version_logged_ = true;
            const std::string reported =
                std::to_string(state_.firmware_major) + "." +
                std::to_string(state_.firmware_minor) + "." +
                std::to_string(state_.firmware_patch);
            SPDLOG_INFO("PX4 固件版本上报: reported={} configured={} capabilities={}",
                        reported, config_.firmware_version,
                        state_.autopilot_capabilities);
            if (reported != config_.firmware_version) {
                SPDLOG_WARN("PX4 固件版本与配置不一致: reported={} configured={}",
                            reported, config_.firmware_version);
            }
        }
    }

    // 命令 ACK：更新快照最近 ACK；匹配在途命令时按结果决定保持/收起。
    // IN_PROGRESS 刷新超时；ACCEPTED/拒绝则结束该条在途命令。
    void HandleCommandAck(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_command_ack_t ack{};
        mavlink_msg_command_ack_decode(&message, &ack);
        // 2026-12-03 P1-09：过滤明确发往其他系统/组件（如 QGC）的 COMMAND_ACK，
        // target_system/component 为 0（广播/未填）时按兼容口径放行。
        if ((ack.target_system != 0 &&
             ack.target_system != config_.onboard_system_id) ||
            (ack.target_component != 0 &&
             ack.target_component != config_.onboard_component_id)) {
            return;
        }
        state_.last_ack_command = ack.command;
        state_.last_ack_result = ack.result;
        state_.last_ack_time_ms = now_ms;

        if (!in_flight_command_ ||
            in_flight_command_->request.command != ack.command) {
            return;
        }

        ack_match_count_.fetch_add(1, std::memory_order_relaxed);
        {
            // 快照与匹配计数同口径：先更新计数再发布快照。
            std::lock_guard<std::mutex> lock(ack_status_mutex_);
            ack_status_.matched_count =
                ack_match_count_.load(std::memory_order_relaxed);
            ack_status_.last_command = ack.command;
            ack_status_.last_result = ack.result;
            ack_status_.last_time_ms = now_ms;
            // 187 专用关联：捕网执行器的复位等待可能跨 S12~S14，同期
            // AUTO.LAND/DISARM 的 ACK 会覆盖全局 last_*，这里独立累计。
            if (ack.command == MAV_CMD_DO_SET_ACTUATOR) {
                ++ack_status_.do_set_actuator_ack_count;
                ack_status_.do_set_actuator_last_result = ack.result;
                ack_status_.do_set_actuator_last_time_ms = now_ms;
            }
        }
        const bool in_progress = ack.result == MAV_RESULT_IN_PROGRESS;
        if (ack.result == MAV_RESULT_ACCEPTED || in_progress) {
            SPDLOG_INFO("PX4 命令 ACK: sequence={} command={} result={} internal={} progress={}",
                        in_flight_command_->request.sequence, ack.command, ack.result,
                        in_flight_command_->request.internal, ack.progress);
        } else {
            SPDLOG_WARN("PX4 命令被拒绝/失败: sequence={} command={} result={} internal={} progress={}",
                        in_flight_command_->request.sequence, ack.command, ack.result,
                        in_flight_command_->request.internal, ack.progress);
        }
        if (in_progress) {
            in_flight_command_->sent_time_ms = now_ms;
        } else {
            in_flight_command_.reset();
        }
        PublishState(now_ms);
    }

    // PX4 参数回包：仅按名称匹配 BAT_LOW_THR / COM_LOW_BAT_ACT，其它参数忽略。
    // 参数属于静态配置而非遥测流：收到即更新数值/有效位/时间，并立即发布快照，
    // 让状态机尽快看到；不参与 telemetry_timeout，只在断连/Stop 时失效。
    void HandleParamValue(const mavlink_message_t& message, uint64_t now_ms) {
        mavlink_param_value_t parameter{};
        mavlink_msg_param_value_decode(&message, &parameter);
        if (!std::isfinite(parameter.param_value)) {
            return;  // 非法数值不伪造有效值。
        }

        bool matched = false;
        if (ParamIdMatches(parameter.param_id, kParamBatteryLowThreshold)) {
            // PX4 BAT_LOW_THR 为归一化比例（module.yaml：unit=norm，默认 0.15=15%），
            // 机载快照统一为百分比，避免与 battery_remaining_pct(0~100) 混用。
            state_.battery_low_threshold_pct = parameter.param_value * 100.0f;
            state_.battery_low_threshold_valid = true;
            matched = true;
        } else if (ParamIdMatches(parameter.param_id, kParamLowBatteryAction)) {
            // PX4 以 float 返回枚举，四舍五入并夹紧到 uint8 范围。
            const long rounded = std::lround(parameter.param_value);
            state_.low_battery_action =
                static_cast<uint8_t>(std::clamp(rounded, 0L, 255L));
            state_.low_battery_action_valid = true;
            matched = true;
        }
        if (!matched) {
            return;
        }

        state_.battery_parameter_time_ms = now_ms;
        if (!parameter_read_logged_ && state_.battery_low_threshold_valid &&
            state_.low_battery_action_valid) {
            parameter_read_logged_ = true;
            SPDLOG_INFO("PX4 电池参数读取完成: BAT_LOW_THR={:.1f}% COM_LOW_BAT_ACT={}",
                        state_.battery_low_threshold_pct,
                        state_.low_battery_action);
        }
        PublishState(now_ms);
    }

    // 在途命令 ACK 超时：丢弃当前命令并继续队列。
    void CheckCommandTimeout(uint64_t now_ms) {
        if (!in_flight_command_ || now_ms < in_flight_command_->sent_time_ms) {
            return;
        }
        const uint64_t timeout_ms =
            static_cast<uint64_t>(config_.command_ack_timeout.count());
        if (now_ms - in_flight_command_->sent_time_ms <= timeout_ms) {
            return;
        }

        const auto timed_out = in_flight_command_->request;
        in_flight_command_.reset();
        const uint64_t count =
            ack_timeout_count_.fetch_add(1, std::memory_order_relaxed) + 1;
        {
            std::lock_guard<std::mutex> lock(ack_status_mutex_);
            ack_status_.timeout_count =
                ack_timeout_count_.load(std::memory_order_relaxed);
            ack_status_.last_timeout_command = timed_out.command;
            // 187 专用超时计数：执行器只据此判故障，不受其它命令超时影响。
            if (timed_out.command == MAV_CMD_DO_SET_ACTUATOR) {
                ++ack_status_.do_set_actuator_timeout_count;
            }
        }
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("PX4 命令 ACK 超时: sequence={} command={} internal={} timeout_ms={}，累计 {}",
                        timed_out.sequence, timed_out.command, timed_out.internal,
                        config_.command_ack_timeout.count(), count);
        }
    }

    // 发送路径按语义分三类，失败处理各不相同：
    // - 关键单次命令（internal=false，ARM/DISARM/LAND/DO_SET_ACTUATOR 等）：
    //   保序、写失败放回队首并按 50ms 退避重试，连续失败达上限才丢弃（丢弃打 ERROR）；
    // - 内部遥测请求（internal=true，REQUEST_MESSAGE/SET_MESSAGE_INTERVAL）：
    //   可重放且非控制指令，写失败直接丢弃、不重试、不占退避窗口，避免堵住队头
    //   延迟关键命令；下次建链会自动重新排队；
    // - 流式设定值不走本队列：它是最新值缓存（cached_setpoint_），写失败只跳过本
    //   周期，下一周期发送最新值，绝不重放旧值。
    // 只有写成功才置 in_flight 并开始 ACK 超时计时。
    void SendNextCommand(uint64_t now_ms) {
        if (in_flight_command_ || !connected_.load(std::memory_order_acquire)) {
            return;
        }

        CommandRequest request;
        bool telemetry = false;
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            // 出队前按取消水印丢弃旧命令（两队列均按分配顺序递增入队，队首最旧）。
            while (!command_queue_.empty() &&
                   command_queue_.front().sequence < cancel_before_sequence_) {
                command_queue_.pop_front();
                command_send_attempts_ = 0;
            }
            while (!telemetry_command_queue_.empty() &&
                   telemetry_command_queue_.front().sequence <
                       cancel_before_sequence_) {
                telemetry_command_queue_.pop_front();
            }
            if (!command_queue_.empty()) {
                // 关键命令优先；退避窗口未到时不抢占遥测队列，保持关键命令队头语义。
                if (now_ms < next_command_send_ms_) {
                    return;
                }
                request = std::move(command_queue_.front());
                command_queue_.pop_front();
            } else if (!telemetry_command_queue_.empty()) {
                request = std::move(telemetry_command_queue_.front());
                telemetry_command_queue_.pop_front();
                telemetry = true;
            } else {
                command_send_attempts_ = 0;
                return;
            }
        }

        const uint16_t command = request.command;
        const auto frame = mavlink_.Encode(
            [this, &request](mavlink_status_t* status, mavlink_message_t* message) {
                return mavlink_msg_command_long_pack_status(
                    config_.onboard_system_id, config_.onboard_component_id,
                    status, message, config_.target_system_id,
                    config_.target_component_id, request.command, 0,
                    request.params[0], request.params[1], request.params[2],
                    request.params[3], request.params[4], request.params[5],
                    request.params[6]);
            });
        bool write_ok = false;
        if (!frame.empty()) {
            bool hook_allows_write = true;
#if defined(DRONE_PX4_LINK_HAS_TEST_HOOKS)
            if (DronePx4LinkTestBeforeCommandWrite != nullptr) {
                hook_allows_write = DronePx4LinkTestBeforeCommandWrite(
                    request.sequence, frame.data(), frame.size());
            }
#endif
            if (hook_allows_write) {
                write_ok = transport_->Write(frame.data(), frame.size());
            }
        }
        if (!write_ok) {
            error_count_.fetch_add(1, std::memory_order_relaxed);
            if (telemetry) {
                // 内部遥测请求直接丢弃：不重试、不设置退避，避免队头阻塞关键命令；
                // 标记待重新排队，由 WorkerLoop 以 kTelemetryRequestRetryMs 低频重排，
                // 保证 SET_MESSAGE_INTERVAL 偶发丢失后遥测流仍能自愈。
                telemetry_requests_queued_ = false;
                next_telemetry_retry_ms_ = now_ms + kTelemetryRequestRetryMs;
                const uint64_t drop_count = ++telemetry_drop_count_;
                if (ShouldLogThrottled(drop_count)) {
                    SPDLOG_WARN("PX4 遥测请求发送失败，已丢弃（{} ms 后重排）: command={} 累计 {}",
                                kTelemetryRequestRetryMs, command, drop_count);
                }
                return;
            }
            bool canceled = false;
            bool dropped = false;
            uint32_t attempts = 0;
            uint64_t failure_count = 0;
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                failure_count = ++command_send_failure_count_;
                canceled = request.sequence < cancel_before_sequence_;
                if (canceled) {
                    // 写失败期间发生取消：旧命令绝不重新入队，也不得留下失败计数/退避。
                    command_send_attempts_ = 0;
                    next_command_send_ms_ = 0;
                } else {
                    attempts = ++command_send_attempts_;
                    dropped = attempts >= kMaxCommandSendAttempts;
                    if (dropped) {
                        // 丢弃后复位尝试计数，后续命令不再被这条坏命令阻塞。
                        command_send_attempts_ = 0;
                    } else {
                        // 保序重试：仍有效的旧命令放回队首，后续命令不得越过它。
                        command_queue_.push_front(std::move(request));
                    }
                    next_command_send_ms_ = now_ms + kCommandSendRetryBackoffMs;
                }
            }
            if (canceled) {
                if (ShouldLogThrottled(failure_count)) {
                    SPDLOG_WARN("PX4 关键命令发送失败且已被取消，不再重排: command={} "
                                "累计失败 {}",
                                command, failure_count);
                }
                return;
            }
            if (dropped) {
                SPDLOG_ERROR("PX4 关键命令发送连续失败，已达上限丢弃: command={} "
                             "attempts={} 累计失败 {}",
                             command, attempts, failure_count);
            } else if (ShouldLogThrottled(failure_count)) {
                SPDLOG_WARN("PX4 关键命令发送失败，已放回队首重试: command={} attempts={} "
                            "backoff_ms={} 累计 {}",
                            command, attempts, kCommandSendRetryBackoffMs,
                            failure_count);
            }
            return;
        }

        mavlink_.RecordSentFrame(frame.size());
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            if (!telemetry) {
                command_send_attempts_ = 0;
            }
        }
        in_flight_command_ = InFlightCommand{std::move(request), now_ms};
    }

    // 遥测新鲜度：距最后接收不超过 telemetry_timeout 且时间戳非 0/不超前。
    bool IsTelemetryFresh(uint64_t timestamp_ms, uint64_t now_ms) const {
        if (timestamp_ms == 0 || now_ms < timestamp_ms) {
            return false;
        }
        return now_ms - timestamp_ms <=
               static_cast<uint64_t>(config_.telemetry_timeout.count());
    }

    // 按各自接收时间刷新各遥测的 valid 标志；超时清除 valid，保留最后数值供排查。
    void RefreshTelemetryValidity(uint64_t now_ms) {
        state_.landed_state_valid =
            state_.landed_state_valid && IsTelemetryFresh(last_landed_time_ms_, now_ms);
        state_.global_position_valid =
            IsTelemetryFresh(last_global_position_time_ms_, now_ms);
        state_.local_position_valid =
            IsTelemetryFresh(last_local_position_time_ms_, now_ms);
        state_.attitude_valid = IsTelemetryFresh(last_attitude_time_ms_, now_ms);
        state_.gps_state_valid = IsTelemetryFresh(last_gps_time_ms_, now_ms);
        state_.gps_fix = state_.gps_state_valid &&
                         state_.gps_fix_type >= GPS_FIX_TYPE_3D_FIX;
        if (!state_.gps_state_valid) {
            state_.gps_satellites_valid = false;
            state_.gps_accuracy_valid = false;
        }
        state_.battery_valid = IsTelemetryFresh(last_battery_time_ms_, now_ms);
        if (!state_.battery_valid) {
            state_.battery_current_valid = false;
            state_.battery_remaining_valid = false;
        }
        state_.rc_state_valid = IsTelemetryFresh(last_rc_time_ms_, now_ms);
        state_.rc_connected = state_.rc_state_valid && rc_link_present_;
        // 2026-12-03 P0-4 修复：四路估计器/传感器/气压/振动遥测按 telemetry_timeout
        // 统一刷新，防止单路流中断后 valid 永久为 true（气压冻死误触 L1、旧故障位滞留等）。
        state_.baro_altitude_valid =
            IsTelemetryFresh(last_altitude_time_ms_, now_ms);
        state_.estimator_status_valid =
            IsTelemetryFresh(last_estimator_status_time_ms_, now_ms);
        state_.sensors_status_valid =
            IsTelemetryFresh(last_sensors_status_time_ms_, now_ms);
        state_.vibration_valid =
            IsTelemetryFresh(last_vibration_time_ms_, now_ms);
        // DISTANCE_SENSOR 停更后 distance_valid 必须随 telemetry_timeout 失效，
        // 避免 GroundStationLink 把最后一帧旧距离配当前时间继续下传；
        // 最后数值/到达时刻保留供排查，只有收到新的有效测量帧才重新置 true。
        state_.distance_valid = state_.distance_valid &&
                                state_.distance_time_valid &&
                                IsTelemetryFresh(state_.distance_time_ms, now_ms);
    }

    // 断连/Stop 时统一失效全部易变遥测与 Home。
    void InvalidateVolatileState() {
        ResetTelemetryTimes();
        state_.landed_state_valid = false;
        state_.global_position_valid = false;
        state_.local_position_valid = false;
        state_.attitude_valid = false;
        state_.gps_state_valid = false;
        state_.gps_fix = false;
        state_.gps_satellites_valid = false;
        state_.gps_accuracy_valid = false;
        last_logged_gps_fix_type_.reset();
        state_.battery_valid = false;
        state_.battery_current_valid = false;
        state_.battery_remaining_valid = false;
        state_.rc_state_valid = false;
        state_.rc_connected = false;
        state_.home_valid = false;
        state_.home_local_z_valid = false;
        state_.home_local_z_m = 0.f;
        state_.ned_ref_valid = false;
        state_.ned_ref_received_count = 0;
        // 起飞基准同属易变状态：断连后重新解锁必须重新抓取（否则沿途 local_z
        // 已被 EKF 重置，旧基准会给出错误相对高度）。
        state_.takeoff_ref_valid = false;
        state_.takeoff_ref_local_z_m = 0.f;
        takeoff_ref_pending_ = false;
        // 估计器/传感器健康相关的易变状态：断连后一律失效，重连必须重新观测。
        // 注意 baro_* 与最后值保留只为排查，valid=false 时上层不得使用。
        state_.local_position_time_valid = false;
        state_.local_position_time_ms = 0;
        state_.attitude_time_valid = false;
        state_.attitude_time_ms = 0;
        state_.attitude_rates_valid = false;
        state_.estimator_status_valid = false;
        state_.sensors_status_valid = false;
        state_.baro_altitude_valid = false;
        state_.baro_takeoff_ref_valid = false;
        state_.vibration_valid = false;
        state_.statustext_valid = false;
        state_.statustext_severity = 0;
        state_.statustext_text.clear();
        state_.statustext_time_ms = 0;
        state_.warn_statustext_valid = false;
        state_.warn_statustext_severity = 0;
        state_.warn_statustext_text.clear();
        state_.warn_statustext_time_ms = 0;
        state_.distance_valid = false;
        state_.distance_time_valid = false;
        state_.distance_time_ms = 0;
        heartbeat_seen_ = false;
        last_statustext_log_text_.clear();
        last_statustext_log_ms_ = 0;
        statustext_suppressed_ = 0;
        baro_ref_pending_ = false;
        rc_link_present_ = false;
        InvalidateBatteryParameters();
    }

    // 电池参数属于静态配置而非遥测流：断连/Stop 时直接失效并清请求簿记，
    // 重连后由 WorkerLoop 重新发送 PARAM_REQUEST_READ。保留最后数值仅供排查
    // （valid=false 时上层不得使用，也不参与 telemetry_timeout）。
    void InvalidateBatteryParameters() {
        state_.battery_low_threshold_valid = false;
        state_.low_battery_action_valid = false;
        state_.battery_parameter_time_ms = 0;
        last_parameter_request_ms_ = 0;
        connected_since_ms_ = 0;
        parameter_read_logged_ = false;
        parameter_timeout_count_ = 0;
    }

    // 清空各遥测接收时间，使后续新鲜度判断立即失效。
    void ResetTelemetryTimes() {
        last_landed_time_ms_ = 0;
        last_global_position_time_ms_ = 0;
        last_local_position_time_ms_ = 0;
        last_attitude_time_ms_ = 0;
        last_gps_time_ms_ = 0;
        last_battery_time_ms_ = 0;
        last_rc_time_ms_ = 0;
        last_altitude_time_ms_ = 0;
        last_estimator_status_time_ms_ = 0;
        last_sensors_status_time_ms_ = 0;
        last_vibration_time_ms_ = 0;
    }

    // 心跳超时：置断开、清命令与易变遥测，并发布最终快照。
    void CheckHeartbeatTimeout(uint64_t now_ms) {
        if (!connected_.load(std::memory_order_acquire) || last_heartbeat_time_ms_ == 0) {
            return;
        }
        const uint64_t timeout_ms = static_cast<uint64_t>(config_.heartbeat_timeout.count());
        if (now_ms - last_heartbeat_time_ms_ <= timeout_ms) {
            return;
        }

        connected_.store(false, std::memory_order_release);
        state_.connected = false;
        telemetry_requests_queued_ = false;
        ClearCommands();
        InvalidateVolatileState();
        SPDLOG_WARN("PX4 心跳超时: source={}/{} timeout_ms={}",
                    config_.target_system_id, config_.target_component_id,
                    config_.heartbeat_timeout.count());
#if defined(DRONE_PX4_LINK_HAS_TEST_HOOKS)
        if (DronePx4LinkTestPauseBeforeDisconnectPublish != nullptr) {
            DronePx4LinkTestPauseBeforeDisconnectPublish();
        }
#endif
        PublishState(now_ms);
    }

    // 发送一条 PARAM_REQUEST_READ（param_index=-1，按名称读取）。参数请求是静态
    // 读取，直接写 transport，不进入 COMMAND_LONG 命令队列，避免占用 ACK 通道。
    // 仅由通信线程调用。
    bool SendParamRequestRead(const char* param_id) {
        // 生成库按 char[16] 整块复制，必须提供定长缓冲，避免读取字符串字面量越界。
        char param_id_buffer[16] = {};
        std::strncpy(param_id_buffer, param_id, sizeof(param_id_buffer));
        const auto frame = mavlink_.Encode(
            [this, &param_id_buffer](mavlink_status_t* status, mavlink_message_t* message) {
                return mavlink_msg_param_request_read_pack_status(
                    config_.onboard_system_id, config_.onboard_component_id,
                    status, message, config_.target_system_id,
                    config_.target_component_id, param_id_buffer, -1);
            });
        if (frame.empty() || !transport_->Write(frame.data(), frame.size())) {
            error_count_.fetch_add(1, std::memory_order_relaxed);
            // 参数读取属于"可重放内部请求"：不入命令队列、失败不重试，由下一次
            // parameter_request_interval 自然重排；补一条节流日志让失败可见，避免静默。
            const uint64_t failure_count = ++parameter_send_failure_count_;
            if (ShouldLogThrottled(failure_count)) {
                SPDLOG_WARN("PX4 参数读取请求发送失败（{} ms 后自然重排）: param={} 累计 {}",
                            config_.parameter_request_interval.count(), param_id,
                            failure_count);
            }
            return false;
        }
        mavlink_.RecordSentFrame(frame.size());
        return true;
    }

    // 连接期间按 parameter_request_interval 重发缺失的电池参数请求；两个参数都
    // 有效后停止请求，避免周期性刷屏。超过 parameter_timeout 仍缺失时保持
    // valid=false（不得用 0 冒充真实阈值），并按首次 + 每 100 次节流 WARN。
    void SendParameterRequestsIfDue(uint64_t now_ms) {
        if (!connected_.load(std::memory_order_acquire)) {
            return;
        }
        const bool need_threshold = !state_.battery_low_threshold_valid;
        const bool need_action = !state_.low_battery_action_valid;
        if (!need_threshold && !need_action) {
            return;
        }

        const uint64_t interval_ms =
            static_cast<uint64_t>(config_.parameter_request_interval.count());
        if (last_parameter_request_ms_ != 0 && now_ms >= last_parameter_request_ms_ &&
            now_ms - last_parameter_request_ms_ < interval_ms) {
            return;
        }
        last_parameter_request_ms_ = now_ms;
        if (need_threshold) {
            (void)SendParamRequestRead(kParamBatteryLowThreshold);
        }
        if (need_action) {
            (void)SendParamRequestRead(kParamLowBatteryAction);
        }

        const uint64_t timeout_ms =
            static_cast<uint64_t>(config_.parameter_timeout.count());
        if (connected_since_ms_ != 0 && now_ms >= connected_since_ms_ &&
            now_ms - connected_since_ms_ > timeout_ms) {
            const uint64_t count = ++parameter_timeout_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("PX4 电池参数读取超时: BAT_LOW_THR_valid={} "
                            "COM_LOW_BAT_ACT_valid={} timeout_ms={}，累计 {}",
                            state_.battery_low_threshold_valid,
                            state_.low_battery_action_valid, timeout_ms, count);
            }
        }
    }

    // 周期发送机载电脑 HEARTBEAT，声明本链路为 onboard computer。
    void SendHeartbeat() {
        const auto frame = mavlink_.Encode(
            [this](mavlink_status_t* status, mavlink_message_t* message) {
                return mavlink_msg_heartbeat_pack_status(
                    config_.onboard_system_id, config_.onboard_component_id,
                    status, message, MAV_TYPE_ONBOARD_CONTROLLER,
                    MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
            });
        if (frame.empty() || !transport_->Write(frame.data(), frame.size())) {
            error_count_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        mavlink_.RecordSentFrame(frame.size());
    }

    // 发布飞行状态快照：先刷新 valid，再填充快照头（序列号/时间/源/健康/坐标）。
    void PublishState(uint64_t now_ms) {
        RefreshTelemetryValidity(now_ms);
        common::FlightStateSnapshot snapshot = state_;
        // connected 取自 state_：IsConnected() 与 LatestState() 读取同一份已发布快照，
        // 不存在两个接口在断开/重连中间态互相矛盾的窗口。
        snapshot.connected = state_.connected;
        snapshot.header.sequence = ++state_sequence_;
        snapshot.header.source_time_ms = 0;
        snapshot.header.receive_time_ms = now_ms;
        snapshot.header.valid_for_ms =
            static_cast<uint64_t>(config_.heartbeat_timeout.count());
        snapshot.header.source_id = config_.target_system_id;
        snapshot.header.health = snapshot.connected ? 1 : 3;
        snapshot.header.frame_id =
            (snapshot.local_position_valid || snapshot.global_position_valid) ? 3 : 0;
        {
            // 供 LatestState() 只读门禁查询：锁粒度为一次结构拷贝。
            std::lock_guard<std::mutex> lock(state_mutex_);
            latest_state_snapshot_ = snapshot;
        }
        (void)state_output_.Publish(
            std::make_shared<const common::FlightStateSnapshot>(std::move(snapshot)));
    }

    Px4LinkConfig config_;
    std::unique_ptr<ICommunicationTransport> transport_;
    MavlinkHandler mavlink_;

    mutable std::mutex lifecycle_mutex_;
    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};

    common::Topic<common::Px4Setpoint>* setpoint_topic_ = nullptr;
    SetpointSubscription setpoint_subscription_;
    // RTCM3 差分输入（地面站/机载注入模块 → PX4 GPS_RTCM_DATA）。
    using RtcmSubscription = common::Topic<common::RtcmFrame>::Subscription;
    common::Topic<common::RtcmFrame>* rtcm_topic_ = nullptr;
    RtcmSubscription rtcm_subscription_;
    uint8_t rtcm_seq_id_ = 0;
    std::atomic<uint64_t> rtcm_injected_frame_count_{0};
    std::atomic<uint64_t> rtcm_dropped_count_{0};
    uint64_t rtcm_fragment_sent_count_ = 0;
    uint64_t rtcm_disconnected_drop_count_ = 0;
    uint64_t rtcm_send_failure_count_ = 0;
    common::Topic<common::FlightStateSnapshot> state_output_;
    common::FlightStateSnapshot state_;
    mutable std::mutex state_mutex_;
    common::FlightStateSnapshot latest_state_snapshot_;
    uint64_t state_sequence_ = 0;
    uint64_t last_heartbeat_time_ms_ = 0;
    uint64_t last_landed_time_ms_ = 0;
    uint64_t last_global_position_time_ms_ = 0;
    uint64_t last_local_position_time_ms_ = 0;
    uint64_t last_attitude_time_ms_ = 0;
    uint64_t last_gps_time_ms_ = 0;
    uint64_t last_battery_time_ms_ = 0;
    uint64_t last_rc_time_ms_ = 0;
    uint64_t last_altitude_time_ms_ = 0;
    uint64_t last_estimator_status_time_ms_ = 0;
    uint64_t last_sensors_status_time_ms_ = 0;
    uint64_t last_vibration_time_ms_ = 0;
    bool heartbeat_seen_ = false;
    bool rc_link_present_ = false;
    /// 解锁上升沿已置位、等待第一帧局部位置来锁定起飞基准（见 CaptureTakeoffReference）。
    bool takeoff_ref_pending_ = false;
    bool firmware_version_logged_ = false;
    std::optional<uint8_t> last_logged_gps_fix_type_;
    bool telemetry_requests_queued_ = false;

    // STATUSTEXT 落盘节流（仅通信线程访问）：同文本 10s 内只打一条，
    // 期间被抑制的条数在下一条里带出（PX4 会周期刷同一条 EKF 告警）。
    std::string last_statustext_log_text_;
    uint64_t last_statustext_log_ms_ = 0;
    uint32_t statustext_suppressed_ = 0;
    /// 气压起飞基准待补抓（解锁上升沿置位，HandleAltitude 在地面附近补抓）。
    bool baro_ref_pending_ = false;

    // 电池参数请求簿记（仅通信线程访问）：上次请求时刻、连接起点、是否已打印
    // 成功日志、超时告警节流计数。
    uint64_t last_parameter_request_ms_ = 0;
    uint64_t connected_since_ms_ = 0;
    uint64_t parameter_timeout_count_ = 0;
    uint64_t parameter_send_failure_count_ = 0;
    bool parameter_read_logged_ = false;

    // 串口重连（仅 WorkerLoop 访问）：读错误连续计数、待重连标志与重试时刻。
    bool reconnect_pending_ = false;
    uint32_t read_error_streak_ = 0;
    uint64_t next_reconnect_ms_ = 0;
    uint64_t reconnect_attempts_ = 0;

    std::mutex command_mutex_;
    std::deque<CommandRequest> command_queue_;            // 关键单次命令（保序重试）
    std::deque<CommandRequest> telemetry_command_queue_;  // 内部遥测请求（可丢弃）
    std::optional<InFlightCommand> in_flight_command_;
    // 命令发送失败重试：退避截止时刻、队首命令连续失败次数与累计失败计数。
    uint64_t next_command_send_ms_ = 0;
    uint32_t command_send_attempts_ = 0;
    uint64_t command_send_failure_count_ = 0;
    uint64_t telemetry_drop_count_ = 0;
    // 内部遥测请求被丢弃后的重新排队时刻（仅通信线程访问）。
    uint64_t next_telemetry_retry_ms_ = 0;
    std::atomic<uint64_t> next_command_sequence_{1};
    mutable std::mutex ack_status_mutex_;
    common::CommandAckStatus ack_status_;
    uint64_t cancel_before_sequence_ = 0;  ///< P1-09：command_mutex_ 保护的取消序号水印
    std::optional<CachedSetpoint> cached_setpoint_;

    std::atomic<uint64_t> setpoint_send_count_{0};
    // 设定值速率统计（仅通信线程访问，非原子）。
    uint64_t last_setpoint_stat_ms_ = 0;
    uint64_t last_setpoint_stat_count_ = 0;
    uint64_t last_setpoint_stat_rejects_ = 0;
    uint64_t last_setpoint_stat_errors_ = 0;
    bool last_setpoint_stat_active_ = true;  ///< 启动后首窗打印一次，连续全 0 后静默
    std::atomic<uint64_t> receive_count_{0};
    std::atomic<uint64_t> ack_match_count_{0};
    std::atomic<uint64_t> ack_timeout_count_{0};
    std::atomic<uint64_t> error_count_{0};
    uint64_t non_finite_frame_count_ = 0;  ///< 含 NaN/Inf 的浮点遥测帧计数（诊断）
    std::atomic<uint64_t> setpoint_reject_count_{0};
    std::array<std::atomic<uint64_t>, 256> message_receive_counts_{};
};

Px4Link::Px4Link(Px4LinkConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

Px4Link::~Px4Link() = default;

bool Px4Link::Start() { return impl_->Start(); }
void Px4Link::Stop() { impl_->Stop(); }
bool Px4Link::IsRunning() const { return impl_->IsRunning(); }
bool Px4Link::IsConnected() const { return impl_->IsConnected(); }
void Px4Link::SetInput(common::Topic<common::Px4Setpoint>& setpoint) {
    impl_->SetInput(setpoint);
}
common::Topic<common::FlightStateSnapshot>& Px4Link::StateOutput() {
    return impl_->StateOutput();
}
bool Px4Link::SendCommand(uint16_t command, float param1, float param2,
                          float param3, float param4, float param5,
                          float param6, float param7) {
    return impl_->SendCommand(command, param1, param2, param3, param4,
                              param5, param6, param7);
}
uint64_t Px4Link::SetpointSendCount() const { return impl_->SetpointSendCount(); }
uint64_t Px4Link::ReceiveCount() const { return impl_->ReceiveCount(); }
uint64_t Px4Link::AckMatchCount() const { return impl_->AckMatchCount(); }
uint64_t Px4Link::AckTimeoutCount() const { return impl_->AckTimeoutCount(); }
common::CommandAckStatus Px4Link::AckStatus() const { return impl_->AckStatus(); }
void Px4Link::CancelPendingCommands() { impl_->CancelPendingCommands(); }
uint64_t Px4Link::ErrorCount() const { return impl_->ErrorCount(); }
void Px4Link::SetRtcmInput(common::Topic<common::RtcmFrame>& rtcm) {
    impl_->SetRtcmInput(rtcm);
}
uint64_t Px4Link::RtcmInjectedFrameCount() const {
    return impl_->RtcmInjectedFrameCount();
}
common::FlightStateSnapshot Px4Link::LatestState() const {
    return impl_->LatestState();
}
uint64_t Px4Link::MessageReceiveCount(uint32_t message_id) const {
    return impl_->MessageReceiveCount(message_id);
}

Px4LinkStub::Px4LinkStub() {
    SPDLOG_INFO("PX4 通信部件骨架创建");
}

Px4LinkStub::~Px4LinkStub() {
    SPDLOG_INFO("PX4 通信部件骨架销毁");
}

bool Px4LinkStub::Start() {
    running_ = true;
    SPDLOG_INFO("PX4 通信部件骨架启动");
    return true;
}

void Px4LinkStub::Stop() {
    if (!running_) {
        return;
    }
    running_ = false;
    SPDLOG_INFO("PX4 通信部件骨架停止");
}

bool Px4LinkStub::IsRunning() const {
    return running_;
}

bool Px4LinkStub::IsConnected() const {
    return false;
}

void Px4LinkStub::SetInput(common::Topic<common::Px4Setpoint>&) {}

common::Topic<common::FlightStateSnapshot>& Px4LinkStub::StateOutput() {
    return state_output_;
}

bool Px4LinkStub::SendCommand(uint16_t, float, float, float, float, float, float, float) {
    ++error_count_;
    if (ShouldLogThrottled(error_count_)) {
        SPDLOG_WARN("PX4 通信部件 SendCommand 未实现（骨架占位），累计调用 {}", error_count_);
    }
    return false;
}

uint64_t Px4LinkStub::SetpointSendCount() const { return setpoint_send_count_; }
uint64_t Px4LinkStub::ReceiveCount() const { return receive_count_; }
uint64_t Px4LinkStub::AckMatchCount() const { return ack_match_count_; }
uint64_t Px4LinkStub::AckTimeoutCount() const { return ack_timeout_count_; }
common::CommandAckStatus Px4LinkStub::AckStatus() const { return {}; }
void Px4LinkStub::CancelPendingCommands() {}
uint64_t Px4LinkStub::ErrorCount() const { return error_count_; }
void Px4LinkStub::SetRtcmInput(common::Topic<common::RtcmFrame>&) {}
uint64_t Px4LinkStub::RtcmInjectedFrameCount() const { return 0; }

common::FlightStateSnapshot Px4LinkStub::LatestState() const {
    return common::FlightStateSnapshot{};
}

}  // namespace drone::communication
