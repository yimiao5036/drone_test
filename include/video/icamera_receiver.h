/**
 * @file icamera_receiver.h
 * @brief 摄像头接收部件抽象接口（ICameraReceiver）
 *
 * 属于 drone/video 模块。当前唯一实现为 USB UVC MJPEG 双目相机接收器
 * （UvcCameraReceiver）；网络摄像头/RTSP 输入链路已移除。
 *
 * 数据流：USB UVC /dev/videoN ──► ICameraReceiver ──► common::Topic<EncodedFrame>
 *         ──► IVideoDecoder
 */
#pragma once

#include <cstdint>

#include "common/topic.h"
#include "common/types.h"

namespace drone::video {

/// 摄像头接收部件抽象接口（便于测试注入与后续替换采集实现）。
class ICameraReceiver {
public:
    virtual ~ICameraReceiver() = default;

    // ---- 生命周期 ----
    /// 启动接收（打开设备、开始采集码流）。返回是否成功启动。
    virtual bool Start() = 0;
    /// 停止接收并释放设备；幂等，可重复调用。
    virtual void Stop() = 0;
    /// 是否已启动（Start 成功且未 Stop）。
    virtual bool IsRunning() const = 0;

    // ---- 状态查询 ----
    /// 当前是否已建立连接/采集到有效帧。
    virtual bool IsConnected() const = 0;
    /// 累计建连次数（断流重连计数）。
    virtual std::uint64_t ConnectCount() const = 0;
    /// 累计接收字节数。
    virtual std::uint64_t ReceivedBytes() const = 0;
    /// 累计错误次数。
    virtual std::uint64_t ErrorCount() const = 0;

    // ---- 输出 ----
    /// 码流输出主题：编码帧（common::EncodedFrame）。
    /// 消费者（IVideoDecoder）通过 Subscribe 绑定。
    virtual common::Topic<common::EncodedFrame>& StreamOutput() = 0;
};

}  // namespace drone::video
