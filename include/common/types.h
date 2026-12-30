/**
 * @file types.h
 * @brief 模块间公共消息类型与 Topic 名称常量
 *
 * 属于 drone/common 模块。所有跨模块传递的数据类型集中在此定义，
 * 各部件接口（ICameraReceiver、IVideoDecoder 等）只依赖本文件中的类型，
 * 保证并行开发时数据接口一致。
 *
 * 与 docs/数据接口文档.md、docs/archive/早期设计/通信与数据定义.md 对应：
 * - 数据接口文档：代码级契约（本文件类型 + 接口签名 + Topic 一览）
 * - 通信与数据定义：物理链路与字段语义
 *
 * 字段语义约定：
 * - 时间戳统一使用单调时钟毫秒（receive_time_ms / valid_until_ms）。
 * - 无效数值使用 NaN（float 距离、精度等）；无效标志用布尔或位标志显式表达。
 * - frame_id 坐标系编码：0=未知 1=WGS84 经纬度 2=机体(前右下) 3=局部NED 4=局部ENU。
 * - 消息以 shared_ptr<const T> 经 Topic 分发，结构体内不持有大块像素数据
 *   （视频帧使用 video::FrameHandle，见 include/video/video_frame.h）。
 */
#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace drone::common {

/// 通用消息头。所有内部控制相关消息必须包含。
struct MessageHeader {
    uint64_t sequence = 0;         ///< 来源内单调递增序号
    uint64_t source_time_ms = 0;   ///< 设备或地面站产生数据的时间；不可用时为 0
    uint64_t receive_time_ms = 0;  ///< 算力板收到数据的单调时钟时间
    uint64_t valid_for_ms = 0;     ///< 数据允许使用的最长时间（超时判断用 receive_time_ms）
    uint8_t source_id = 0;         ///< 数据来源标识
    uint8_t health = 0;            ///< 来源健康与数据质量（0=未知 1=良好 2=降级 3=故障）
    uint8_t frame_id = 0;          ///< 坐标系标识（空间数据），编码见文件头注释
};

/// 视频编码类型（码流块语义）。
enum class VideoCodec : uint8_t {
    kUnknown = 0,  ///< 未知编码
    kH264,         ///< H.264 / AVC
    kH265,         ///< H.265 / HEVC
    kMjpeg,        ///< MJPEG（USB UVC 双目相机，一帧一个访问单元）
};

/// H.265/H.264/MJPEG 码流块（摄像头采集 → 视频解码器）。
/// 骨架期使用字节容器；大数据零拷贝优化在实现期按性能实测决定。
/// MJPEG 语义：一帧=一个访问单元、is_key_frame=true、parameter_sets 为空。
struct EncodedFrame {
    MessageHeader header;
    VideoCodec codec = VideoCodec::kUnknown;  ///< 编码类型
    uint32_t stream_sequence = 0;  ///< 码流序号（解码侧用于乱序/丢包检测）
    uint64_t capture_time_ms = 0;  ///< 摄像头时间；不可用时为 0（不得伪造）
    bool is_key_frame = false;     ///< 是否关键帧（I 帧）
    /// 流级参数集（H.264 SPS/PPS 或 H.265 VPS/SPS/PPS，annexb 或 avcC/hvcC
    /// 原始字节）。RTSP/容器流的参数集在流级（SDP/容器头）而非逐帧码流中，
    /// 由 CameraReceiver 在连接建立后单独发布一条仅含参数集的消息（data 为空）；
    /// 裸码流无独立参数集时留空，解码器从关键帧内嵌参数集解析。
    std::vector<uint8_t> parameter_sets;
    std::vector<uint8_t> data;     ///< 码流字节（一个可送入解码器的访问单元，含帧边界）
};

/// 检测结果（YOLO → 感知融合 / 目标估计）。
struct DetectionResult {
    MessageHeader header;
    uint64_t frame_sequence = 0;  ///< 对应图像帧序号
    uint32_t class_id = 0;        ///< 类别：0=无人机 1=障碍物（后续按模型扩展）
    float confidence = 0.f;       ///< 检测置信度 [0,1]
    float bbox_x = 0.f;           ///< 像素坐标框左上角 x
    float bbox_y = 0.f;           ///< 像素坐标框左上角 y
    float bbox_w = 0.f;           ///< 像素坐标框宽
    float bbox_h = 0.f;           ///< 像素坐标框高
    float center_pixel_x = 0.f;   ///< 目标中心像素 x
    float center_pixel_y = 0.f;   ///< 目标中心像素 y
    uint32_t track_id = 0;        ///< 跟踪器目标编号；0=未跟踪（V1 可选）
    float inference_time_ms = 0.f;///< 推理耗时
};

/// 帧级观测中的单个检测框（像素坐标，供多目标追踪关联与主目标锁定使用）。
struct VisualDetectionBox {
    uint32_t class_id = 0;   ///< 类别：0=无人机
    float confidence = 0.f;  ///< 检测置信度 [0,1]
    float x1 = 0.f;          ///< 左上角 x（像素）
    float y1 = 0.f;          ///< 左上角 y（像素）
    float x2 = 0.f;          ///< 右下角 x（像素）
    float y2 = 0.f;          ///< 右下角 y（像素）
};

/// 帧级视觉观测（YOLO → 视觉目标追踪与稳定性判定）。
/// YoloDetector 对每一个成功完成推理的帧发布且仅发布一条：
/// - 本帧检测到目标：detected=true，detections 包含本帧全部检测框，单目标字段保留置信度最高者以向后兼容；
/// - 本帧没有目标：detected=false，detections 为空，单目标几何字段无效。
/// 这是视觉链路的帧级节拍。解码帧会被实时队列丢弃（YOLO输入队列容量为1），
/// 因此不能拿解码帧序号判断“本帧推理完成”，只有本消息能表达“该帧确实推理完成且结果为空”。
struct VisualTargetObservation {
    MessageHeader header;
    uint64_t frame_sequence = 0;  ///< 对应已完成推理的图像帧序号
    bool detected = false;        ///< 本帧是否检测到目标；false时后续几何字段无效
    uint32_t class_id = 0;        ///< 类别：0=无人机
    float confidence = 0.f;       ///< 最高置信度候选的置信度 [0,1]
    float bbox_x = 0.f;           ///< 像素坐标框左上角 x
    float bbox_y = 0.f;           ///< 像素坐标框左上角 y
    float bbox_w = 0.f;           ///< 像素坐标框宽
    float bbox_h = 0.f;           ///< 像素坐标框高
    float center_pixel_x = 0.f;   ///< 目标中心像素 x
    float center_pixel_y = 0.f;   ///< 目标中心像素 y
    uint32_t candidate_count = 0; ///< 本帧过滤后候选目标数（用于观测多目标出现）
    uint32_t frame_width = 0;     ///< 图像有效宽，供归一化和后续标定使用
    uint32_t frame_height = 0;    ///< 图像有效高
    float inference_time_ms = 0.f;///< 本帧推理耗时
    float luma_mean = 0.f;        ///< 画面 Y 通道采样均值 [0,255]（诊断曝光）
    float overexposed_pct = 0.f;  ///< 高亮饱和像素占比（Y>245，[0,100]%）
    float e2e_latency_ms = 0.f;   ///< 视觉端到端延迟（ingress→推理完成，ms）
    std::vector<VisualDetectionBox> detections;  ///< 本帧全部检测框（空帧为空，供 TargetTracker 关联）
};

/// 单目标视觉稳定性状态。当前仅影子发布，不驱动飞行控制。
enum class VisualTargetState : uint8_t {
    kSearching = 0,  ///< 尚无稳定检测（从未检测到或短时丢失后未重新确认）
    kAcquiring = 1,  ///< 连续检测但未达锁定门限
    kLocked = 2,     ///< 连续稳定检测，可用于后续视觉跟踪门禁
    kLost = 3,       ///< 连续丢失或观测超时
};

/// 单目标视觉稳定性状态（视觉稳定性判定 → 状态机/诊断影子消费者）。
struct VisualTargetStatus {
    MessageHeader header;
    VisualTargetState state = VisualTargetState::kSearching;
    uint64_t frame_sequence = 0;        ///< 最近一次观测对应的图像帧序号
    uint64_t last_seen_ms = 0;          ///< 最近一次有效检测的单调时钟时间；从未检测为0
    /// 最近一次实测观测的图像采集/源时间（单调时钟毫秒；Coast 期间不伪造推进）。
    /// 与 last_seen_ms/header.receive_time_ms（monitor 处理到达时刻）分开，供时延补偿使用。
    uint64_t capture_time_ms = 0;
    float e2e_latency_ms = 0.f;         ///< 最近一次实测观测 ingress→推理完成延迟（ms）
    int consecutive_detected_frames = 0;///< 连续检测到目标的帧数
    int consecutive_missed_frames = 0;  ///< 连续未检测到目标的帧数
    float confidence = 0.f;             ///< 平滑后置信度
    float center_pixel_x = 0.f;         ///< 平滑后目标中心像素 x
    float center_pixel_y = 0.f;         ///< 平滑后目标中心像素 y
    uint32_t frame_width = 0;           ///< 最近观测的图像宽
    uint32_t frame_height = 0;          ///< 最近观测的图像高
    bool valid = false;                 ///< 是否处于可用锁定状态
    bool is_predicted = false;          ///< true = Coast 预测态（本帧未实测，由卡尔曼外推）
    int32_t track_id = -1;              ///< 主目标追踪轨道 ID；未跟踪时为 -1
    float velocity_pixel_x = 0.f;       ///< 卡尔曼估计的目标中心像素速度 vx（像素/帧）
    float velocity_pixel_y = 0.f;       ///< 卡尔曼估计的目标中心像素速度 vy（像素/帧）
    float bbox_w = 0.f;                 ///< 平滑后目标框宽（像素，供图传稳框叠加）
    float bbox_h = 0.f;                 ///< 平滑后目标框高（像素，供图传稳框叠加）
    /// 主目标本次实测匹配到的原始检测框（左目像素坐标，与双目测距输入同源）。
    /// 仅在主目标本帧有真实检测匹配（非预测）时有效，用于把测距绑定到同一目标；
    /// 预测/丢失期间必须为 false，避免把平滑外推框当作本帧实测框参与匹配。
    bool raw_match_valid = false;
    float raw_bbox_x = 0.f;             ///< 实测原始框左上角 x（像素）
    float raw_bbox_y = 0.f;             ///< 实测原始框左上角 y（像素）
    float raw_bbox_w = 0.f;             ///< 实测原始框宽（像素）
    float raw_bbox_h = 0.f;             ///< 实测原始框高（像素）
    uint64_t observation_frame_sequence = 0;  ///< 最近一次完成推理的帧序号（含 Coast 空帧；frame_sequence 仅实测推进）
    uint64_t last_observation_ms = 0;         ///< 最近一次视觉观测到达时刻（链路存活时间；Coast 期间继续推进）
    uint32_t class_id = 0;                    ///< 主目标类别 ID（透传给图传叠加，不再硬编码 0）
    float inference_frame_stride = 1.f;       ///< 推理帧步长（每次推理跨越的解码帧数，用于图传稳框换算速度单位）
};

/// 双目测距目标距离（StereoRanger → 视觉跟踪影子距离通道）。
/// 对应设计 docs/superpowers/specs/2026-09-23-双目测距v1.0-design.md。
/// 主目标模式下 track_id 由 VisualTargetStatus 透传（OC-SORT 轨道号）；Top-K 兼容
/// 模式保留检测框自身 track_id（默认 0）。valid=false 时距离字段为 NaN 不可用，
/// 方位字段（左目框、中心）照常有效。
struct StereoTargetDistance {
    MessageHeader header;
    uint64_t frame_sequence = 0;    ///< 左目帧序号
    uint32_t class_id = 0;          ///< 类别：0=无人机
    uint32_t track_id = 0;          ///< 主目标模式为 OC-SORT track_id，Top-K 为检测框值
    float forward_distance_m = std::numeric_limits<float>::quiet_NaN();  ///< 前向距离Z（米，单帧原始测量）
    float slant_range_m = std::numeric_limits<float>::quiet_NaN();       ///< 斜距R（米）
    float disparity_px = std::numeric_limits<float>::quiet_NaN();  ///< 归一化视差折算左目像素视差
    float confidence = 0.f;         ///< 左右目置信度取小；未匹配时为左目置信度
    bool valid = false;             ///< 匹配成功且在有效域内（disparity≥最小视差且距离在域内）
    float center_pixel_x_mid = 0.f; ///< 双目中心x中值；未匹配时为左目中心x
    // 目标在基准相机系（SBS 右半=物理左目校正域：x 右 / y 下 / z 前）的三维
    // 位置（米，单帧原始测量）；z 分量即 forward_distance_m。valid=false 时不可用。
    // 供视觉观测 → 局部 NED 转换（TargetEstimator 视觉融合）使用。
    float camera_x_m = std::numeric_limits<float>::quiet_NaN();
    float camera_y_m = std::numeric_limits<float>::quiet_NaN();
    float bbox_x = 0.f;             ///< 左目框（像素）
    float bbox_y = 0.f;
    float bbox_w = 0.f;
    float bbox_h = 0.f;
    /// 双目质量元数据（2026-12-24，供主目标门禁与诊断消费；valid=false 时不可用）。
    /// 近端簇视差 IQR（px，越小越集中）；cluster_points=近端簇点数；clipped=视差
    /// 顶到搜索上限（距离可能更近）。用于识别天空/背景杂波造成的假近距。
    float disparity_iqr_px = std::numeric_limits<float>::quiet_NaN();
    int32_t cluster_points = 0;
    bool clipped = false;
    /// 逐帧测距诊断（2026-12-28）：valid=false 时也填充，仅供诊断/CSV 使用，
    /// 不得作为控制或交接依据。stereo_reject_reason 取值同 StereoRejectReason：
    /// 0=kNone 1=kBoxInvalid 2=kBoxTooSmall 3=kInsufficientPoints
    /// 4=kInvalidDisparity 5=kSizeDistanceInconsistent。
    uint8_t stereo_reject_reason = 0;
    uint16_t roi_width_px = 0;      ///< 校正域 ROI 宽（px）
    uint16_t roi_height_px = 0;     ///< 校正域 ROI 高（px）
    int32_t keypoints_in_roi = 0;   ///< 落在腐蚀后 ROI 内的关键点总数
    int32_t valid_points_in_roi = 0;  ///< 通过当前匹配门限的 ROI 内点数
    float raw_z_m = std::numeric_limits<float>::quiet_NaN();  ///< 原始前向距离（m，与forward_distance_m相同）
    /// 绑定期预测复用标记（2026-12-29）：COASTING 帧复用上一帧有效测距时置 true，
    /// 仅供诊断与避免重复融合；不是新测量，不得刷新帧去重或计数为有效新观测。
    bool is_predicted_reuse = false;
};

/// 光流结果（光流估计 → 感知融合）。
struct OpticalFlowResult {
    MessageHeader header;
    uint64_t frame_sequence = 0;      ///< 当前帧序号
    uint64_t ref_frame_sequence = 0;  ///< 参考（上一）帧序号
    float flow_x = 0.f;               ///< 平均像素位移 x
    float flow_y = 0.f;               ///< 平均像素位移 y
    float quality = 0.f;              ///< 质量 [0,1]；低纹理/强压缩/运动模糊/光照异常时降低
    bool valid = false;               ///< 本次估计是否有效
};

/// 距离样本预留类型。当前产品已取消独立单点激光雷达，计划由双目摄像头深度模块输出；
/// 不得自动解释为任意视觉目标的距离。
struct LaserRangeSample {
    MessageHeader header;
    float distance_m = 0.f;         ///< 有效距离（米）；无效时 valid=false
    bool valid = false;             ///< 距离是否有效
    uint8_t quality = 0;            ///< 信号质量 [0,255]
    uint8_t error_code = 0;         ///< 厂商错误码；0=无错误
    float update_hz = 0.f;          ///< 当前更新频率
    uint64_t consecutive_error_count = 0;  ///< 连续异常计数
};

/// 地面站目标状态（地面站 → 状态机/目标估计）。动态目标引导用，
/// 不得按静态航点永久保存。
struct GroundStationTarget {
    MessageHeader header;
    uint32_t ground_station_boot_id = 0;
    uint32_t update_seq = 0;
    uint32_t target_id = 0;
    int32_t latitude_1e7 = 0;     ///< WGS-84 纬度 ×1e7
    int32_t longitude_1e7 = 0;    ///< WGS-84 经度 ×1e7
    int32_t altitude_mm = 0;      ///< 高度（毫米），基准见 alt_reference
    uint8_t alt_reference = 0;    ///< 0=未知 1=MSL 2=AGL 3=WGS84 椭球
    uint8_t protocol_version = 0; ///< TRACK_TARGET_UPDATE协议版本
    uint64_t transport_age_ms = 0;///< 基于TIMESYNC扣除得到的传输年龄
    float velocity_north_mps = 0.f;
    float velocity_east_mps = 0.f;
    float velocity_down_mps = 0.f;
    float heading_deg = 0.f;      ///< 相对真北；无效为 NaN
    float horizontal_accuracy_m = 0.f;  ///< 水平定位精度
    float vertical_accuracy_m = 0.f;    ///< 垂直定位精度
    /// 可选字段有效标志：bit0=altitude bit1=vN bit2=vE bit3=vD
    /// bit4=heading bit5=horizontal_accuracy bit6=vertical_accuracy
    uint32_t validity_flags = 0;
    /// 非目标数据：true 表示地面站会话失效事件（boot_id 变化触发），仅携带
    /// ground_station_boot_id 用于通知下游立即清旧目标/重置滤波；不是可跟踪目标，
    /// 不得当作新目标、引导或显示（target_id/update_seq/valid_for_ms 均为 0）。
    bool session_reset = false;
};

/// 任务状态（状态机，S0~S16，见 docs/状态机设计.md）。
enum class MissionState : uint8_t {
    kBoot = 0,          ///< S0 进程启动和基础资源初始化
    kSelfCheck,         ///< S1 检查飞控、地面站、摄像头、雷达、模型和配置
    kReady,             ///< S2 等待地面站下发任务
    kArming,            ///< S3 请求 PX4 解锁并验证
    kTakeoff,           ///< S4 起飞到任务高度
    kGpsApproach,       ///< S5 按地面站目标位置远距离位置引导
    kVisualHandover,    ///< S6 验证视觉稳定性并切换位置→速度控制
    kVisualTracking,    ///< S7 视觉/光流/飞行状态速度与方向跟踪
    kObstacleHold,      ///< S8 前方危险减速、刹停并悬停
    kInterceptReady,    ///< S9 检查锁定、执行机构和可选授权
    kInterceptExecuting,///< S10 调用抽象拦截接口并等待结果
    kPostIntercept,     ///< S11 评估目标与系统状态；V1 默认返航
    kReturnHome,        ///< S12 返回 PX4 上报的 Home 点
    kLanding,           ///< S13 降落并确认落地
    kDisarmed,          ///< S14 确认上锁，任务结束
    kManualOverride,    ///< S15 遥控器人工接管
    kFailsafe,          ///< S16 降级执行；完全失效依赖 PX4 保护
    kCount,
};

/// PX4 飞行状态快照（PX4 通信 → 状态机/控制/感知融合）。
/// 状态机使用不可变快照，避免一次决策读取到不同时间的零散字段。
struct FlightStateSnapshot {
    MessageHeader header;
    bool connected = false;       ///< PX4 心跳与连接状态
    bool armed = false;
    bool landed = false;          ///< 仅 landed_state_valid=true 时可使用
    bool landed_state_valid = false;
    uint8_t base_mode = 0;        ///< MAVLink HEARTBEAT.base_mode
    uint32_t custom_mode = 0;     ///< PX4 HEARTBEAT.custom_mode 原始值
    uint8_t flight_mode = 0;      ///< PX4 1.17.0 custom main mode
    uint8_t flight_sub_mode = 0;  ///< PX4 1.17.0 custom sub mode
    uint8_t system_status = 0;    ///< MAV_STATE
    bool gps_state_valid = false;
    bool gps_fix = false;
    uint8_t gps_fix_type = 0;     ///< MAVLink GPS_FIX_TYPE
    uint8_t gps_satellites_visible = 0;  ///< 可见卫星数（gps_satellites_valid=true 时有效）
    bool gps_satellites_valid = false;
    float gps_eph_m = 0.f;        ///< 水平定位精度（米，gps_accuracy_valid=true 时有效）
    float gps_epv_m = 0.f;        ///< 垂直定位精度（米，同上）
    bool gps_accuracy_valid = false;
    bool global_position_valid = false;
    int32_t latitude_1e7 = 0;     ///< 全局位置 WGS-84 ×1e7
    int32_t longitude_1e7 = 0;
    int32_t altitude_mm = 0;      ///< MSL 高度（毫米）
    bool local_position_valid = false;
    float local_x_m = 0.f;        ///< 局部 NED 位置
    float local_y_m = 0.f;
    float local_z_m = 0.f;
    float vx_mps = 0.f;           ///< 速度（与局部位置同坐标系）
    float vy_mps = 0.f;
    float vz_mps = 0.f;
    bool attitude_valid = false;
    float roll_rad = 0.f;         ///< 姿态（机体欧拉角）
    float pitch_rad = 0.f;
    float yaw_rad = 0.f;
    /// 机体角速度（ATTITUDE.rollspeed/pitchspeed/yawspeed，rad/s，机体系 FRD）；
    /// 与姿态同帧到达，用于视觉延迟期间的自运动补偿；任一轴非有限时整帧丢弃。
    bool attitude_rates_valid = false;
    float roll_rate_radps = 0.f;
    float pitch_rate_radps = 0.f;
    float yaw_rate_radps = 0.f;
    float baro_alt_m = 0.f;       ///< 气压高度及其参考
    bool home_valid = false;
    int32_t home_lat_1e7 = 0;
    int32_t home_lon_1e7 = 0;
    int32_t home_altitude_mm = 0;
    /// 起飞基准（2026-11-04）：解锁瞬间（HEARTBEAT.armed 上升沿）抓取的 EKF 局部
    /// 高度 local_z。机载相对高度一律用 `takeoff_ref_local_z_m − local_z_m` 差分，
    /// **不再用** `MSL − HOME_POSITION.alt`：后者是 GNSS 绝对海拔，0083/0084 现场
    /// 25 分钟内从 341.775m 漂到 248.159m（窗口 38.81m），把“相对 Home 高度”整体
    /// 抬高 18~21m，导致起飞 4.83m 就被围栏高度上限判越界并中止返航。
    /// valid=false（未解锁过 / 断连后失效 / 解锁时无局部位置）表示基准不可用，
    /// 此时围栏只判水平越界，不下发相对高度语义。
    bool takeoff_ref_valid = false;
    float takeoff_ref_local_z_m = 0.f;
    /// Home 点的 EKF 局部高度（MAVLink HOME_POSITION.z，NED，向下为正）。
    /// 2026-12-03 实飞（0012）确认：EKF2_HGT_REF=0（气压定高）飞行时，local_z
    /// 保持平滑准确，但 PX4 空中仍会随 GNSS/Home 更新把 HOME_POSITION.z 拉偏
    /// 6~7.5m，若优先用 home_local_z_m 会导致落地后 REL 仍报 5.8~6.1m、S13a
    /// 无法达交段高度。因此 `RelativeAltitudeBaseZ()` 起飞后**优先取解锁瞬间锁定
    /// 的 `takeoff_ref_local_z_m`**，`home_local_z_m` 仅作未解锁（地面）或空中重连
    /// 时的退化基准；真正的 EKF z 跳变由 `EstimatorGuard`（>0.50m L2）拦截进 HOLD。
    /// 取基准统一走 `RelativeAltitudeBaseZ()`，不要在别处各写一遍。
    bool home_local_z_valid = false;
    float home_local_z_m = 0.f;
    /// EKF 投影参考锚点（MAVLink GPS_GLOBAL_ORIGIN = LOCAL_POSITION_NED.ref_* 的
    /// MAVLink 出口）：局部坐标系的 WGS84 锚，与持续刷新的 Home 不同源。该消息为
    /// 变化触发式（锚点变化 >1.1cm 才发），`ned_ref_received_count` 用于判读锚点
    /// 稳定性（稳定则全程 ≈1 条）——Home 漂移处置方案裁决的现场观测依据。
    bool ned_ref_valid = false;
    int32_t ned_ref_lat_1e7 = 0;
    int32_t ned_ref_lon_1e7 = 0;
    int32_t ned_ref_alt_mm = 0;
    uint64_t ned_ref_received_count = 0;
    bool battery_valid = false;         ///< 电压有效且数据新鲜
    float battery_voltage_v = 0.f;      ///< 动力电池电压
    bool battery_current_valid = false;
    float battery_current_a = 0.f;      ///< 动力电池电流
    bool battery_remaining_valid = false;
    float battery_remaining_pct = 0.f;  ///< 剩余电量百分比
    /// PX4 电池保护参数（PARAM_REQUEST_READ/PARAM_VALUE 读取，静态配置、非遥测流）：
    /// 断连或 Stop 立即失效；连接期间读取成功后保持，不参与 telemetry_timeout。
    bool battery_low_threshold_valid = false;
    float battery_low_threshold_pct = 0.f;  ///< PX4 BAT_LOW_THR（百分比）
    bool low_battery_action_valid = false;
    uint8_t low_battery_action = 0;         ///< PX4 COM_LOW_BAT_ACT 枚举值（四舍五入）
    uint64_t battery_parameter_time_ms = 0; ///< 最近一次参数回包的单调时钟毫秒
    bool rc_state_valid = false;
    bool rc_connected = false;          ///< 遥控器链路在线，不等于人工接管
    uint8_t rc_rssi = 0;                ///< MAVLink RC_CHANNELS.rssi
    bool manual_override_active = false;///< 后续按模式开关/控制权规则判断
    bool autopilot_version_valid = false;
    uint32_t flight_sw_version = 0;      ///< AUTOPILOT_VERSION 原始版本编码
    uint8_t firmware_major = 0;
    uint8_t firmware_minor = 0;
    uint8_t firmware_patch = 0;
    uint64_t autopilot_capabilities = 0;
    uint16_t last_ack_command = 0;      ///< 最近 MAVLink 命令 ACK 对应的命令
    uint8_t last_ack_result = 0;        ///< 最近 ACK 结果
    uint64_t last_ack_time_ms = 0;

    // ---- 估计器与传感器健康（2026-11-17，降落与估计器保护 P1）------------------
    // 背景：2026-11-17 10:24 现场 EKF 全状态重置（delta_z≈9m）+ fs_bad_acc_vertical
    // 导致 AUTO.LAND 中翻滚。当时机载对这些量**零可见性**：既看不到 EKF 重置，也
    // 看不到 PX4 的 "Arming denied: ..." 原因。以下字段把 PX4 的估计器/传感器/
    // 气压/振动/文本告警透出来，供 EstimatorGuard 判据与事后排查使用。
    // 全部是新增字段，不改变既有语义，现有消费方（围栏/健康/地面站）无需改动。
    bool local_position_time_valid = false;  ///< LOCAL_POSITION_NED 已有到达时间
    uint64_t local_position_time_ms = 0;     ///< 最近一帧 LOCAL_POSITION_NED 单调时钟
    bool attitude_time_valid = false;        ///< ATTITUDE 已有到达时间（2026-12-03 P1-03）
    uint64_t attitude_time_ms = 0;           ///< 最近一帧 ATTITUDE 单调时钟
    bool estimator_status_valid = false;     ///< ESTIMATOR_STATUS(230) 已收到
    uint16_t estimator_flags = 0;            ///< ESTIMATOR_STATUS.flags，退化位见 MAV_ESTIMATOR_STATUS_FLAGS
    float estimator_vel_ratio = 0.f;         ///< 归一化新息检验比：>1 表示该路不可信
    float estimator_pos_horiz_ratio = 0.f;
    float estimator_pos_vert_ratio = 0.f;
    float estimator_mag_ratio = 0.f;
    float estimator_hagl_ratio = 0.f;
    float estimator_pos_horiz_accuracy_m = 0.f;
    float estimator_pos_vert_accuracy_m = 0.f;
    uint64_t estimator_status_time_ms = 0;
    /// SYS_STATUS 的板载传感器健康位（MAV_SYS_STATUS_SENSOR_*）：
    /// present/health/enabled 三个位图，health 位清零即为该传感器不健康。
    bool sensors_status_valid = false;
    uint32_t sensors_present = 0;
    uint32_t sensors_health = 0;
    uint32_t sensors_enabled = 0;
    /// 气压高度（ALTITUDE，141）：与 EKF local_z 不同源，用于交叉校验。
    /// PX4 v1.17 `ALTITUDE.hpp` 在室外有 GPS 时 `altitude_amsl = -local_pos.z + ref_alt`
    /// （即 EKF 自身）；真正的纯气压计高度是 `altitude_monotonic = air_data.baro_alt_meter`。
    /// 起飞时抓取的 `baro_takeoff_ref_monotonic_m` 与 `baro_monotonic_m` 相减即真“气压 AGL”
    /// （见 BaroAboveTakeoffM）；`baro_amsl_m` 仅作诊断/日志，不得用于交叉校验。
    bool baro_altitude_valid = false;
    float baro_monotonic_m = 0.f;            ///< ALTITUDE.altitude_monotonic（纯气压计高度）
    float baro_amsl_m = 0.f;                 ///< ALTITUDE.altitude_amsl（仅诊断/日志）
    float baro_local_up_m = 0.f;             ///< ALTITUDE.altitude_local（本地坐标，向上为正）
    float baro_relative_m = 0.f;             ///< ALTITUDE.altitude_relative（相对 Home，向上为正）
    float baro_bottom_clearance_m = -1.f;    ///< 融合离地高度，<0 表示无测量（装雷达后才可靠）
    bool baro_takeoff_ref_valid = false;     ///< 起飞时抓取的纯气压基准（altitude_monotonic）
    float baro_takeoff_ref_monotonic_m = 0.f;
    /// 振动（VIBRATION，241）：本次事故的根因之一是 Z 轴振动 5.24 m/s² 与削波。
    bool vibration_valid = false;
    float vibration_x = 0.f;
    float vibration_y = 0.f;
    float vibration_z = 0.f;
    uint32_t vibration_clipping_0 = 0;
    uint32_t vibration_clipping_1 = 0;
    uint32_t vibration_clipping_2 = 0;
    /// PX4 文本告警（STATUSTEXT，253）：`Arming denied: ...` 与 EKF 告警只走这条。
    bool statustext_valid = false;
    uint8_t statustext_severity = 0;         ///< MAV_SEVERITY（0 最严重）
    std::string statustext_text;             ///< 最近一条任意等级文本（截断到 63 字节）
    uint64_t statustext_time_ms = 0;
    /// 最近一条高危告警文本（severity <= MAV_SEVERITY_WARNING），绝不被后续
    /// INFO/NOTICE 覆盖；断连时清零。EstimatorGuard 判据必须消费本组字段。
    bool warn_statustext_valid = false;
    uint8_t warn_statustext_severity = 0;    ///< MAV_SEVERITY（<= 4）
    std::string warn_statustext_text;        ///< 最近一条 WARN 及以上文本
    uint64_t warn_statustext_time_ms = 0;
    /// 测距传感器（DISTANCE_SENSOR，132）：P5 雷达，2026-11-18 起参与单一高度出口。
    ///
    /// `signal_quality` 的编码必须按 PX4 出口实现读，不能按 MAVLink 文档想当然
    /// （`src/modules/mavlink/streams/DISTANCE_SENSOR.hpp`）：
    /// 驱动 `signal_quality < 0`（多数驱动没有质量指标，SITL 的 gz 雷达也是）
    /// → MAVLink **0 = 未知**；驱动 `== 0`（驱动明确判无效）→ MAVLink **1 = invalid**；
    /// 其余 2~100 原样透传。故"0"是"没有质量指标"，**不能当质量差处理**。
    bool distance_valid = false;
    float distance_m = 0.f;
    float distance_min_m = 0.f;
    float distance_max_m = 0.f;
    uint8_t distance_type = 0;
    uint8_t distance_orientation = 0;        ///< MAV_SENSOR_ORIENTATION，向下为 ROTATION_PITCH_270(25)
    uint8_t distance_signal_quality = 0;     ///< 0=未知、1=invalid、2~100=质量百分比
    bool distance_time_valid = false;        ///< DISTANCE_SENSOR 已有到达时间
    uint64_t distance_time_ms = 0;           ///< 最近一帧 DISTANCE_SENSOR 单调时钟（时效判据）
};

/// 相对起飞点高度基准（NED z，向下为正），供围栏判据、S12/S13、飞控钳制、65011 下传共用：
/// 1. 优先解锁瞬间抓取的 `takeoff_ref_local_z_m`——避免空中 PX4 刷新 `HOME_POSITION`
///    把 `home_local_z_m` 拉偏 6~7.5m（2026-12-03 实飞 0012）导致 REL 虚高与 S13a 不交段；
///    `Px4Link` 在 `GPS_GLOBAL_ORIGIN` 海拔变化时已同步平移该值（2026-12-14），
///    因此锚点重设后仍与当前 `local_z_m` 同坐标系；
///    真正的 EKF z 重置跳变由 `EstimatorGuard`（>0.50m L2）直接切 HOLD 保护；
/// 2. 未解锁（地面待命）或空中重连尚未锁起飞快照时，退化到 `HOME_POSITION.z`；
/// 3. 都不可用返回 nullopt——调用方按“只判水平、不下发相对高度”处理。
inline std::optional<double> RelativeAltitudeBaseZ(
    const FlightStateSnapshot& state) {
    if (state.takeoff_ref_valid) {
        return static_cast<double>(state.takeoff_ref_local_z_m);
    }
    if (state.home_local_z_valid) {
        return static_cast<double>(state.home_local_z_m);
    }
    return std::nullopt;
}

/// 气压 AGL（相对起飞点，向上为正）：`ALTITUDE.altitude_monotonic` 减去起飞时抓取的纯气压基准。
/// 用途：与 EKF 相对高度交叉校验，**不被 EKF 坐标重置平移**——PX4 v1.17 的 `altitude_monotonic`
/// 直接取自 `vehicle_air_data.baro_alt_meter`（而 `altitude_amsl` 在有 GPS 时即 EKF 自身）。
/// 数据缺失返回 nullopt，调用方按"不做交叉校验"处理，不得退化成"用 EKF 高度当气压"。
inline std::optional<double> BaroAboveTakeoffM(const FlightStateSnapshot& state) {
    if (!state.baro_altitude_valid || !state.baro_takeoff_ref_valid) {
        return std::nullopt;
    }
    return static_cast<double>(state.baro_monotonic_m) -
           static_cast<double>(state.baro_takeoff_ref_monotonic_m);
}

// ---- 单一高度出口（2026-11-18 P5 雷达接入，设计 §7/§11.5）--------------------
// 为什么要有这一层：2026-11-17 事故的决定性因素是"高度量混淆"——EKF z 被重置
// 9 m，而气压是平滑的。装雷达后低空多了一个**不经 EKF** 的物理量（离地距离），
// 但判断"现在用哪个高度"必须只有一处，否则 S13a 交段判据、保护 1 交叉校验、
// 落地确认会各算一套，彼此矛盾。所有使用方一律经 `AboveTakeoffM()` 取高度。

/// 高度来源：单一高度出口的退化链。
enum class HeightSource : uint8_t {
    kNone = 0,
    kRadar = 1,  ///< 测距雷达 AGL（低空唯一不经 EKF 的量，最可信）
    kBaro = 2,   ///< 保留编号：2026-12-14 起不再由 AboveTakeoffM() 产出；气压仅交叉校验/诊断
    kEkf = 3,    ///< EKF 局部高度差分（基准 − local_z）
};

inline const char* HeightSourceText(HeightSource source) {
    switch (source) {
        case HeightSource::kRadar:
            return "雷达AGL";
        case HeightSource::kBaro:
            return "气压AGL";
        case HeightSource::kEkf:
            return "EKF差分";
        case HeightSource::kNone:
            break;
    }
    return "无";
}

/// 雷达被判"无有效测量"的原因（只用于日志与排查，不参与控制）。
enum class RadarRejectReason : uint8_t {
    kNone = 0,
    kDisabled,          ///< radar.enabled=false（回滚开关）
    kNoData,            ///< 从未收到 DISTANCE_SENSOR（未装雷达 / 驱动没起来）
    kStale,             ///< 超过 radar.stale_ms 未更新（超量程时驱动干脆不再发布）
    kNoMeasurement,     ///< 本帧明确无测量（current_distance=0 或 UINT16_MAX）
    kOutOfRange,        ///< 不在 [min_distance, max_distance] 内
    kSignalInvalid,     ///< signal_quality=1（MAVLink：invalid signal）
    kQualityLow,        ///< signal_quality 在 2~100 之间但低于门槛
    kWrongOrientation,  ///< 不是向下安装
};

inline const char* RadarRejectReasonText(RadarRejectReason reason) {
    switch (reason) {
        case RadarRejectReason::kDisabled:
            return "雷达未启用";
        case RadarRejectReason::kNoData:
            return "未收到测距数据";
        case RadarRejectReason::kStale:
            return "测距数据过期";
        case RadarRejectReason::kNoMeasurement:
            return "本帧无有效测量";
        case RadarRejectReason::kOutOfRange:
            return "超出量程";
        case RadarRejectReason::kSignalInvalid:
            return "信号无效";
        case RadarRejectReason::kQualityLow:
            return "信号质量低于门槛";
        case RadarRejectReason::kWrongOrientation:
            return "不是向下安装";
        case RadarRejectReason::kNone:
            break;
    }
    return "可用";
}

/// 向下安装的 MAV_SENSOR_ORIENTATION（ROTATION_PITCH_270=25）；P5 只用向下测距。
constexpr uint8_t kDistanceOrientationDownward = 25;
/// signal_quality==1 表示驱动明确判无效（编码见 `FlightStateSnapshot` 里的说明）。
constexpr uint8_t kDistanceSignalQualityInvalid = 1;

/// 雷达可用性判据（`radar` 节）。**机载必须自己再判一遍**，不能只信驱动的 valid 位
/// ——设计 §7 明确要求：signal_quality 达阈值、量程内、时效 ≤ stale_ms；任一不满足
/// 即"无测量"，退到下一路高度源，**绝不填 0 或 max_distance**。
struct RadarGateParams {
    bool enabled = false;             ///< radar.enabled=false 时高度出口完全保持 P5 之前的行为
    uint8_t min_signal_quality = 30;  ///< 0=不做质量判据；quality==0（未知）不受该值约束
    uint64_t stale_ms = 200;          ///< 数据时效上限
};

/// 雷达链路"活着"：收到过数据且距上次到达 ≤ `alive_ms`。**不判读数是否在量程内**。
///
/// 为什么起飞前门禁用这个而不是 `RadarAglM()`：落在地上的下视测距**必然在盲区**
/// （TFmini-S 最小 0.4 m，装机后离地 0.1~0.2 m；PX4 会把读数钳到 min 或直接不发）。
/// 拿"读数量程有效"当起飞门禁，等于任何时刻都拒绝起飞。起飞前只该回答
/// "雷达接上了没有、驱动在不在报数"，这与 PX4 自己的 `distanceSensorChecks`
/// 口径一致（它判的是 topic 是否存在 + 时间戳 1 s 内，不判数值）。
inline bool RadarAlive(const FlightStateSnapshot& state, uint64_t now_ms,
                       uint64_t alive_ms) {
    if (!state.distance_time_valid) {
        return false;
    }
    const uint64_t age_ms =
        now_ms >= state.distance_time_ms ? now_ms - state.distance_time_ms : 0;
    return age_ms <= alive_ms;
}

/// 雷达 AGL（离地高度，向上为正）。不可用返回 nullopt，`reason` 给出原因。
/// 调用方 **不得** 用 0 或 max_distance 代替失败——那正是"超量程当落地"的成因。
inline std::optional<double> RadarAglM(const FlightStateSnapshot& state, uint64_t now_ms,
                                       const RadarGateParams& gate,
                                       RadarRejectReason* reason = nullptr) {
    auto reject = [reason](RadarRejectReason value) -> std::optional<double> {
        if (reason != nullptr) {
            *reason = value;
        }
        return std::nullopt;
    };
    if (reason != nullptr) {
        *reason = RadarRejectReason::kNone;
    }
    if (!gate.enabled) {
        return reject(RadarRejectReason::kDisabled);
    }
    if (!state.distance_time_valid) {
        return reject(RadarRejectReason::kNoData);
    }
    // 时间戳只往前比：时钟未初始化的一拍（now < 到达时刻）不吃负差值。
    const uint64_t age_ms =
        now_ms >= state.distance_time_ms ? now_ms - state.distance_time_ms : 0;
    if (age_ms > gate.stale_ms) {
        return reject(RadarRejectReason::kStale);
    }
    if (!state.distance_valid) {
        return reject(RadarRejectReason::kNoMeasurement);
    }
    if (state.distance_orientation != kDistanceOrientationDownward) {
        return reject(RadarRejectReason::kWrongOrientation);
    }
    // 量程：PX4 把驱动的 min/max 原样透传（cm→m）。max<=0 视为驱动没给量程，跳过。
    if (state.distance_max_m > 0.f && (state.distance_m <= state.distance_min_m ||
                                       state.distance_m >= state.distance_max_m)) {
        return reject(RadarRejectReason::kOutOfRange);
    }
    if (state.distance_signal_quality == kDistanceSignalQualityInvalid) {
        return reject(RadarRejectReason::kSignalInvalid);
    }
    // quality==0 是"驱动没有质量指标"（TFmini 与 SITL 的 gz 雷达都是），不是差；
    // 只有 2~100 的实测质量才受门槛约束，否则不给质量的雷达永远被判无效。
    if (gate.min_signal_quality > 0 &&
        state.distance_signal_quality > kDistanceSignalQualityInvalid &&
        state.distance_signal_quality < gate.min_signal_quality) {
        return reject(RadarRejectReason::kQualityLow);
    }
    return static_cast<double>(state.distance_m);
}

/// EKF 相对起飞点高度（向上为正）：`RelativeAltitudeBaseZ() − local_z`。
inline std::optional<double> EkfAboveTakeoffM(const FlightStateSnapshot& state) {
    if (!state.local_position_valid) {
        return std::nullopt;
    }
    const auto base_z = RelativeAltitudeBaseZ(state);
    if (!base_z.has_value()) {
        return std::nullopt;
    }
    return *base_z - static_cast<double>(state.local_z_m);
}

/// 估计器保护交叉校验专用 EKF 相对起飞高度（向上为正，2026-12-02 实飞日志 0006 修复）：
/// 优先使用解锁起飞瞬间与 `baro_takeoff_ref_monotonic_m` 同刻锁定的 `takeoff_ref_local_z_m`，
/// 避免空中 PX4 重设 `HOME_POSITION` 平移 `home_local_z_m` 从而掩盖真实 EKF 垂向漂移；
/// `takeoff_ref_local_z_m` 已由 `Px4Link` 随 `GPS_GLOBAL_ORIGIN` 海拔变化同步平移（2026-12-14）。
/// 未锁起飞基准时（如空中重连或单测仅填 `home_local_z_m`）回退 `home_local_z_m`。
inline std::optional<double> EkfAboveTakeoffLockedM(
    const FlightStateSnapshot& state) {
    if (!state.local_position_valid) {
        return std::nullopt;
    }
    if (state.takeoff_ref_valid) {
        return static_cast<double>(state.takeoff_ref_local_z_m) -
               static_cast<double>(state.local_z_m);
    }
    if (state.home_local_z_valid) {
        return static_cast<double>(state.home_local_z_m) -
               static_cast<double>(state.local_z_m);
    }
    return std::nullopt;
}

/// 单一高度出口的结果。
struct AboveTakeoffHeight {
    double agl_m = 0.0;  ///< 向上为正
    HeightSource source = HeightSource::kNone;
    RadarRejectReason radar_reject = RadarRejectReason::kNone;  ///< 雷达为何没被用上
};

/// **单一高度出口**：有效雷达 AGL → EKF 差分退级。
/// 裸气压 AGL（BaroAboveTakeoffM）只作独立交叉校验/诊断，不再进入位置闭环决策：
/// 气压计与乘机气流耦合、剧烈机动时动压误差大；即使加海绵，经 IMU 融合的 EKF
/// 也更平滑，更适合作为雷达失效时的高度来源。两路都不成立返回 nullopt，调用方按
/// "高度不可用"处理（**不得退化成 0**）。
///
/// 两条必须说清的口径：
/// 1. **`gate.enabled=false` 时只用 EKF 差分**（气压只做交叉校验，不当决策源）——
///    这是 P5 之前的行为，回滚开关必须保证它与装雷达前逐位一致，所以这里
///    **先于**气压返回，不能偷偷改成"baro 优先"。
/// 2. 口径差异：雷达是"离地"，EKF 是"离起飞点"。地形起伏处两者本来就有差，
///    交叉校验门限要给地形差留余量（默认 2.0 m 的来历见 `landing.radar_height_mismatch_m`）。
///
/// `ekf_fallback`：调用方若已有自己的 EKF 差分（例如降落段用 `HomeLocalNed()`
/// 兜底算出的 base_z），传进来即可，避免两处基准不一致。
inline std::optional<AboveTakeoffHeight> AboveTakeoffM(
    const FlightStateSnapshot& state, uint64_t now_ms,
    const RadarGateParams& gate, std::optional<double> ekf_fallback = std::nullopt) {
    AboveTakeoffHeight height;
    const std::optional<double> ekf_alt =
        ekf_fallback.has_value() ? ekf_fallback : EkfAboveTakeoffM(state);
    if (!gate.enabled) {
        // P5 之前的行为：决策高度 = EKF 差分。气压不参与选择（只做交叉校验）。
        height.radar_reject = RadarRejectReason::kDisabled;
        if (ekf_alt.has_value()) {
            height.agl_m = *ekf_alt;
            height.source = HeightSource::kEkf;
            return height;
        }
        return std::nullopt;
    }
    RadarRejectReason radar_reject = RadarRejectReason::kNone;
    if (const auto radar = RadarAglM(state, now_ms, gate, &radar_reject);
        radar.has_value()) {
        height.agl_m = *radar;
        height.source = HeightSource::kRadar;
        return height;
    }
    height.radar_reject = radar_reject;
    // 2026-12-14 退化链收口：雷达不可用直接回 EKF，裸气压不得进入位置闭环。
    if (ekf_alt.has_value()) {
        height.agl_m = *ekf_alt;
        height.source = HeightSource::kEkf;
        return height;
    }
    return std::nullopt;
}

/// 控制意图类型（状态机/策略 → 飞行控制）。
enum class ControlIntentType : uint8_t {
    kNone = 0,
    kPositionGuide,     ///< 位置引导意图
    kVelocityHeading,   ///< 速度与航向意图
    kBrakeHover,        ///< 刹停/悬停意图
    kTakeoff,           ///< 起飞意图
    kLand,              ///< 降落意图
    kRtl,               ///< 返航意图
    kManualOverride,    ///< 禁止自动输出/人工接管意图
};

/// 逐轴速度有效位（TargetState / ControlIntent / Px4Setpoint 共用）。
/// 位号约定：bit0=N、bit1=E、bit2=D；与 GroundStationTarget.validity_flags
/// 的 bit1/2/3（vN/vE/vD）不同，估计器内负责显式映射。
constexpr uint8_t kVelocityValidNorth = 1u << 0;
constexpr uint8_t kVelocityValidEast = 1u << 1;
constexpr uint8_t kVelocityValidDown = 1u << 2;
constexpr uint8_t kVelocityValidAll =
    kVelocityValidNorth | kVelocityValidEast | kVelocityValidDown;

/// 控制意图（状态机/策略 → 飞行控制器）。
/// 生成状态、优先级、有效期、坐标系、限制条件和产生原因齐备；
/// PX4 通信线程发送前再次检查控制权和有效期。
struct ControlIntent {
    MessageHeader header;
    ControlIntentType type = ControlIntentType::kNone;
    uint8_t priority = 0;        ///< 优先级，数值越大越优先
    uint8_t control_source = 0;  ///< 0=位置 1=视觉 2=安全 3=遥控器 4=PX4 保护
    float target_x = 0.f;        ///< 目标位置或速度分量（坐标系见 frame_id）
    float target_y = 0.f;
    float target_z = 0.f;
    float yaw_deg = 0.f;         ///< 绝对航向（度，NED；位置式航向通道）
    float yaw_rate_dps = 0.f;    ///< 偏航角速度指令（度/秒；速率式航向通道，
                                 ///< 2026-09-23 视觉跟踪移植新增，默认 0=不使用）
    /// 偏航角速度通道是否有效（2026-12-30 新增）。历史约定用 `yaw_rate_dps != 0`
    /// 判“是否指定角速度”，无法表达“显式保持角速度 0（对准后保持航向）”，
    /// 故新增显式有效位。true：按 yaw_rate_dps（可为 0）控制角速度；
    /// false：兼容旧约定，yaw_rate_dps != 0 仍视为有效。与 yaw_valid 互斥，
    /// 同置时 FlightController 按既有优先级裁决（yaw_valid 优先）。
    bool yaw_rate_valid = false;
    /// 航向角通道是否有效（2026-10-29 返航机头朝飞行方向）。历史约定用
    /// `yaw_deg != 0` 判“是否指定航向”，无法表达正北 0°，故新增显式有效位。
    /// false：不指定航向，PX4 保持原机头平移；true：按 yaw_deg 控制机头。
    bool yaw_valid = false;
    float max_speed_mps = 0.f;   ///< 速度限制；0=不限制
    /// 位置型意图的速度前馈（局部 NED，m/s；2026-10-19 P3）。
    float feedforward_vx_mps = 0.f;
    float feedforward_vy_mps = 0.f;
    float feedforward_vz_mps = 0.f;
    /// 前馈逐轴有效位（kVelocityValid*）；0=无前馈。仅 kPositionGuide 使用。
    uint8_t feedforward_valid_mask = 0;
    uint32_t reason_code = 0;    ///< 产生原因编码（见 docs/数据接口文档.md 附录）
    uint64_t valid_until_ms = 0; ///< 有效期截止（单调时钟）
};

/// ControlIntent::reason_code 高位标志（低位段沿用 docs/数据接口文档.md §3.5
/// 枚举：0~7 规划语义、100+ 视觉跟踪影子段，高位为标志位段）：
/// bit31 = 状态机显式请求控制权。FlightController 授权链必要条件之一——
/// 仅当最新通过入口门禁的意图携带该位时才允许 IDLE→ACTIVE；进入 IDLE 时
/// 锁存清零，回 ACTIVE 必须重新显式请求。状态机侧置位在阶段四 Task 7 落地。
constexpr uint32_t kControlIntentReasonRequestControl = 1u << 31;
/// bit30 = 空中 Offboard 恢复预授权（估计器悬停复核自愈返航专用）。
/// FlightController 仅在 PX4 已解锁且处于 AUTO.LOITER(HOLD 4/3) 时才放行
/// 空中 kBootstrap 预发悬停流，绝不抢占任何手动接管模式。
constexpr uint32_t kControlIntentReasonOffboardReentry = 1u << 30;

/// PX4 设定值类型（飞行控制器 → PX4 通信）。
enum class SetpointType : uint8_t {
    kNone = 0,
    kPosition,  ///< 位置设定值（m）
    kVelocity,  ///< 速度设定值（m/s）
    kAttitude,  ///< 姿态设定值
};

/// PX4 设定值（飞行控制器 → PX4 通信线程 → 飞控）。
struct Px4Setpoint {
    MessageHeader header;
    SetpointType type = SetpointType::kNone;
    float x = 0.f;         ///< 位置或速度分量
    float y = 0.f;
    float z = 0.f;
    /// 位置型设定值的速度前馈（局部 NED，m/s；2026-10-19 P3）。
    float feedforward_vx_mps = 0.f;
    float feedforward_vy_mps = 0.f;
    float feedforward_vz_mps = 0.f;
    /// 前馈逐轴有效位（kVelocityValid*）；0=无前馈。速度型必须为 0。
    uint8_t feedforward_valid_mask = 0;
    float yaw_deg = 0.f;       ///< 目标航向；仅 use_yaw=true 时使用
    float yaw_rate_dps = 0.f;  ///< 目标航向角速度；仅 use_yaw_rate=true 时使用
    bool use_yaw = false;      ///< 是否启用航向角控制
    bool use_yaw_rate = false; ///< 是否启用航向角速度控制；不得与 use_yaw 同时为 true
    bool valid = false;        ///< false 时停止发送；刹停/悬停必须生成有效零速度或位置保持值
};

/// PX4 命令 ACK 状态快照（命令窄接口 → 状态机/执行器）。
/// matched_count/timeout_count 单调递增；last_* 为最近一次匹配 ACK/超时。
/// do_set_actuator_* 为 MAV_CMD_DO_SET_ACTUATOR(187) 专用关联字段：捕网复位
/// 等待横跨 S12~S14，期间可能插入 AUTO.LAND(176)/DISARM(400) 的 ACK；若只看
/// 全局 last_*，同一决策拍内后到的 ACK 会覆盖 187，执行器将静默挂死。
/// 执行器必须用本节字段判断 187 的推进/故障；全局字段保留给通用诊断。
struct CommandAckStatus {
    uint64_t matched_count = 0;
    uint64_t timeout_count = 0;
    uint16_t last_command = 0;
    uint8_t last_result = 0;
    uint64_t last_time_ms = 0;
    uint16_t last_timeout_command = 0;
    /// MAV_CMD_DO_SET_ACTUATOR(187) 专用最近终态：避免 176/400 等 ACK 覆盖。
    uint64_t do_set_actuator_ack_count = 0;
    uint8_t do_set_actuator_last_result = 0;
    uint64_t do_set_actuator_last_time_ms = 0;
    uint64_t do_set_actuator_timeout_count = 0;
};

/// 健康状态（健康管理 → 状态机/地面站回传）。
struct HealthStatus {
    MessageHeader header;
    /// 链路健康位：bit0=双目摄像头 bit1=PX4 bit2=地面站电台 bit3=预留（原激光雷达）bit4=图传；1=已注册且健康
    uint32_t link_health_bits = 0;
    /// 设备健康位：bit0=解码器 bit1=NPU/YOLO bit2~3=预留（取消独立电源管理）；1=已注册且健康
    uint32_t device_health_bits = 0;
    /// 数据新鲜度位：与 link_health_bits 同序，0=新鲜 1=超时
    uint32_t data_freshness_bits = 0;
    /// 活动错误位：bit0摄像头 bit1解码器 bit2YOLO bit3PX4 bit4地面站 bit5图传 bit6~7预留
    uint32_t error_bits = 0;
    /// 已注册位（2026-11-18 新增，65012）：回答"这个来源装了没有"，与 health 位分开。
    /// 位布局：bit0~7 = 链路来源，**与 `link_health_bits` 同号**（bit0 摄像头、
    /// bit1 PX4、bit2 地面站、bit3 激光测距预留、bit4 图传）；bit8~15 = 设备来源，
    /// 编号 = 8 + `device_health_bits` 的位号（bit8 解码器、bit9 NPU/YOLO、
    /// bit10/bit11 电源预留）。
    /// 为什么必须分开：health 位的语义是「**已注册且健康**」，位为 0 有两种含义——
    /// 没跑（仿真/未装配）与坏了。旧界面把"没启 RKNN、没接双目"显示成红色"异常"，
    /// 现场会误判成设备故障（2026-11-18 实机截图核对时发现）。
    uint32_t enabled_bits = 0;
    float cpu_load_pct = std::numeric_limits<float>::quiet_NaN();  ///< 算力板负载；无有效采样时为NaN
    uint32_t timeout_event_count = 0;  ///< 累计进入超时状态的事件次数
};

/// 任务分配的可用状态（65013 v2 回传与 65015 回执共用）。
/// 0~5 与地面站协议一致；只有 ready 表示可被调度。
enum class MissionAvailability : uint8_t {
    kUnavailable = 0,  ///< 未就绪/故障/状态不确定
    kReady = 1,        ///< S2，未执行任务，可分配
    kAssigned = 2,     ///< 已接受分配，S3/S4
    kEngaged = 3,      ///< S5~S10 任务中
    kReturning = 4,    ///< S11~S13 返航/降落
    kTerminal = 5,     ///< S14/S16 或空中任务已结束
};

/// 65015 任务分配回执结果。
enum class MissionAssignmentResult : uint8_t {
    kAccepted = 0,
    kRejected = 1,
    kCancelledOrAborted = 2,
};

/// 65015 任务分配回执原因码（与设计规格 §5.4 一致）。
enum class MissionAssignmentReason : uint8_t {
    kNone = 0,
    kInvalidMessage = 1,
    kUnsupportedVersion = 2,
    kUnsupportedInterceptorType = 3,
    kNotReady = 4,
    kAlreadyAssigned = 5,
    kPreflightFailed = 6,
    kControlDisabled = 7,
    kModeTimeout = 8,
    kArmTimeout = 9,
    kBootstrapTimeout = 10,
    kTakeoffTimeout = 11,
    kCancelledByGcs = 12,
    kTargetWaitTimeout = 13,
    kTargetLost = 14,
    kBatteryLow = 15,
    kBatteryTelemetryInvalid = 16,
    kBatteryConfigUnknown = 17,
    kPx4Disconnected = 18,
    kMissionFault = 19,
    kInternalError = 20,
    kZoneMismatch = 21,  ///< 机载围栏区域版本与分配声明不一致（v3，2026-10-29）
    kFenceViolation = 22,  ///< 围栏越界触发的中止/降落（return/land 动作，2026-10-30）
    /// 起飞前门禁：关键传感器（陀螺/加速度计/磁罗盘/AHRS）健康位持续掉线
    /// （2026-11-18 H 项）。只在受理 65014 时使用；`present` 置位但 `health`
    /// 清零达 `preflight_gate.sensor_health_hold` 才拒。
    kSensorUnhealthy = 23,
    /// 起飞前门禁：振动超过 `preflight_gate.vibration_block_mps2`
    /// （2026-11-18 H 项）。**默认不启用**（维护者裁决振动只告警），
    /// 只有把阻断阈值配成 >0 时才会出现该 reason。
    kVibrationHigh = 24,
    /// 起飞前门禁：雷达不报数（2026-11-18 P5）。仅在
    /// `radar.preflight_required=true` 时出现：`DISTANCE_SENSOR` 超过
    /// `radar.stale_ms` 未更新或从未收到（**不判量程**——地面上就在盲区）。
    /// **注意**这里不用 `SYS_STATUS.LASER_POSITION`——本版 PX4 不填那个位。
    kRadarUnavailable = 25,
};

/// 任务分配（地面站 65014 → 状态机）。
/// valid_for_ms 只约束起飞开始，不约束空中任务时长；目标位置仍由 65010 提供。
struct MissionAssignment {
    MessageHeader header;
    uint8_t protocol_version = 1;  ///< 分配协议版本，当前固定 1
    uint32_t assignment_id = 0;    ///< 地面站生成的分配编号
    uint32_t target_id = 0;        ///< 指定目标编号；0 非法
    uint8_t interceptor_type = 0;  ///< 25=捕网 26=火箭 27=干扰，必须等于本机 component
    uint8_t flags = 0;             ///< bit0=授权自动起飞 bit1=取消当前分配
    uint32_t valid_for_ms = 0;     ///< 分配有效期（毫秒）
    /// 65014 v3 扩展（2026-10-29 多边形围栏）：分配时地面站声明的区域编号/版本。
    /// 与机载缓存不一致时按 kZoneMismatch 拒绝（起飞前必须确认同一份围栏）。
    uint16_t zone_id = 0;
    uint16_t zone_version = 0;
    uint64_t received_ms = 0;      ///< 本机收到消息的单调时钟时间
};

/// 任务分配回执（状态机 → 地面站 65015）。
struct MissionAssignmentAck {
    MessageHeader header;
    uint32_t assignment_id = 0;
    uint32_t target_id = 0;
    MissionAssignmentResult result = MissionAssignmentResult::kRejected;
    MissionAssignmentReason reason = MissionAssignmentReason::kNone;
    MissionState mission_state = MissionState::kBoot;
    MissionAvailability availability = MissionAvailability::kUnavailable;
};

/// 任务与拦截状态回传（状态机 → 地面站）。
struct MissionStatus {
    MessageHeader header;
    MissionState state = MissionState::kBoot;  ///< 当前任务状态
    uint64_t state_entered_ms = 0;             ///< 进入当前状态的时间
    /// **当前在用的控制来源**（2026-11-18 起填真实值，与 `ControlIntent` 同号）：
    /// 0=位置 1=视觉 2=安全 3=遥控器 4=PX4 保护。取"最近一次发布意图"的来源；
    /// 从未发过意图时为 0。**它不代表"我们此刻在不在控"**——那看 `control_authority`。
    /// （2026-11-18 之前恒发 0，注释写"影子阶段"，该说法已废弃；旧固件仍恒为 0。）
    uint8_t control_source = 0;
    /// 控制权归属（2026-11-18，65013 新增）：0=未取得 1=机载持有。
    /// 判据 = 命令接口已注入（控制运行的装配事实）+ 未被估计器降级/PX4 接管
    /// + 最近一次意图仍在有效期内。旧地面站忽略该字节即可（payload 长度不变）。
    uint8_t control_authority = 0;
    uint8_t task_phase = 0;                    ///< 任务阶段（实现期定义；当前等于 MissionState 数值）
    uint32_t active_warning_bits = 0;          ///< 激活的告警位
    float front_distance_m = std::numeric_limits<float>::quiet_NaN();  ///< 前向障碍距离；无效为 NaN
    bool interception_authorized = false;      ///< 拦截授权
    uint8_t power_status_bits = 0;             ///< 兼容保留；当前电量统一使用PX4动力电池状态
    /// 65013 v2 扩展字段（2026-10-22，多机任务分配）：无分配时 id 为 0。
    uint32_t assignment_id = 0;                ///< 当前分配编号
    uint32_t target_id = 0;                    ///< 当前目标编号
    MissionAvailability availability = MissionAvailability::kUnavailable;  ///< 可用状态
    uint8_t interceptor_type = 0;              ///< 25=捕网 26=火箭 27=干扰；未知为 0
    /// 65013 v3 扩展字段（2026-10-29，多边形围栏）：未装载区域时 id/version 为 0。
    uint16_t zone_id = 0;                      ///< 当前生效围栏区域编号
    uint16_t zone_version = 0;                 ///< 当前生效围栏区域版本
    uint8_t fence_state = 0;                   ///< 见 FenceState；0=正常
    /// 65013 估计器保护自愈扩展（2026-12-10，占用原保留区 offset 52~53，帧长仍 60）：
    /// 0=正常(kNone) 1=悬停复核中(kVerifying) 2=复核通过待65020返航(kReadyForCommand)
    /// 3=重进Offboard中(kReenteringOffboard) 4=永久锁死HOLD(kPermanentLock)。
    uint8_t estimator_freeze_stage = 0;
    /// 本架次已消耗的自愈返航次数（0~255；默认上限 2）。
    uint8_t estimator_recover_count = 0;
};

/// 围栏区域类型（65018 下发）。
enum class FenceZoneType : uint8_t {
    kPolygon = 0,  ///< 多边形（当前唯一支持类型）
};

/// 围栏越界动作（地面站定义，机载执行）。
/// 越界判定成立后由状态机执行对应中止动作，与电池守卫共用中止入口。
enum class FenceAction : uint8_t {
    kHold = 0,    ///< 原地悬停（不返航、不降落，等人工）
    kReturn = 1,  ///< 中止任务并返航 Home（默认）
    kLand = 2,    ///< 原地降落
};

/// 围栏几何状态（65019 回传，供地面站显示）。
enum class FenceState : uint8_t {
    kNormal = 0,      ///< 在区域内（含高度带内）
    kNearBoundary = 1,///< 在区域内但接近边界（告警）
    kViolated = 2,    ///< 已越界（判定成立，按 action 处置）
    kNoZone = 3,      ///< 未装载区域（围栏未启用或缓存缺失）
    kZoneInvalid = 4, ///< 区域数据非法（顶点不足/版本冲突）
};

/// 围栏多边形顶点（WGS84，65018 线格式与 zone.json 缓存共用）。
struct FenceVertex {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
};

/// 围栏区域（地面站 65018 → 状态机；机载缓存为 config/zone.json）。
/// 顶点为 WGS84 经纬度，机载按当前 EKF 锚点转换为局部 NED 后做几何判定。
struct FenceZone {
    MessageHeader header;
    uint8_t protocol_version = 1;    ///< 区域协议版本，当前固定 1
    uint16_t zone_id = 0;            ///< 区域编号（0=非法）
    uint16_t version = 0;            ///< 区域内容版本；内容变更即递增
    FenceZoneType type = FenceZoneType::kPolygon;
    FenceAction action = FenceAction::kReturn;  ///< 越界动作
    uint8_t altitude_reference = 0;  ///< 0=AMSL 绝对高度 1=Home 相对高度
    double alt_min_m = 0.0;          ///< 高度带下限（m）
    double alt_max_m = 0.0;          ///< 高度带上限（m）；0=未限制，用配置默认
    std::vector<FenceVertex> vertices;  ///< 多边形顶点（WGS84，≥3 个）
    uint64_t received_ms = 0;        ///< 本机收到的单调时钟时间
    /// 顶点量化参考点（1e7 度）。机载原样保存并随 65022 回传，使地面站能与
    /// 自己下发的定义逐字节比对，避免"反投影再投影"带来的漂移。
    int32_t ref_lat_1e7 = 0;
    int32_t ref_lon_1e7 = 0;
};

/// 局部 NED 二维点（围栏几何用）。
struct Vec2Ned {
    double north_m = 0.0;
    double east_m = 0.0;
};

/// 已转换为局部 NED 的围栏多边形快照（状态机 → 飞行控制器钳制）。
/// 顶点顺序不限自交（不做凸性检查）；坐标系原点与位置意图一致（局部 NED）。
struct FencePolygonNed {
    uint16_t zone_id = 0;
    uint16_t version = 0;
    FenceAction action = FenceAction::kHold;
    /// 高度带基准（与 FenceZone::altitude_reference 同义，2026-11-04 起下传）：
    /// 0=AMSL 绝对海拔，1=相对起飞点（EKF 差分）。钳制方按此选基准，不能默认按 -z。
    uint8_t altitude_reference = 0;
    double alt_min_m = 0.0;  ///< 高度下限（m），基准见 altitude_reference
    double alt_max_m = 0.0;  ///< 高度上限（m）；0=不限制，基准见 altitude_reference
    std::vector<Vec2Ned> vertices;
    bool valid() const { return vertices.size() >= 3; }
};

/// 机载围栏多边形只读来源（状态机实现，飞行控制器注入消费）。
/// 供飞行控制器把位置意图钳制到区域内；返回空/无效快照时回退圆形围栏。
class IFencePolygonSource {
public:
    virtual ~IFencePolygonSource() = default;
    /// 线程安全：可被控制周期线程与决策线程并发调用。
    virtual FencePolygonNed LatestFencePolygon() const = 0;
};

/// 围栏状态回传（状态机 → 地面站 65019）。
struct FenceStatus {
    MessageHeader header;
    uint16_t zone_id = 0;
    uint16_t version = 0;
    FenceState state = FenceState::kNoZone;
    double distance_to_boundary_m = 0.0;  ///< 距最近边界距离；区域内为正，区域外为负
    uint32_t violation_duration_ms = 0;   ///< 连续越界持续时长；0=未越界
    double local_north_m = 0.0;           ///< 飞机当前局部 NED 位置
    double local_east_m = 0.0;
    double local_down_m = 0.0;
    bool action_pending = false;          ///< 越界动作是否待执行（已中止任务）
};

/// 地面站捕网发射指令（65016，地面站 → 指定飞机；台架/测试用）。
/// 只在 `actuator.gcs_fire_enabled=true` 且“已落地 + 未解锁”时执行，
/// 与 `interception.enabled` 的自动拦截发射互斥（见 GcsNetFire）。
struct NetFireCommand {
    MessageHeader header;
    uint8_t protocol_version = 1;   ///< 发射协议版本，当前固定 1
    uint32_t command_id = 0;        ///< 地面站生成的指令编号；65017 原样带回
    uint8_t flags = 0;              ///< bit0=确认发射（必须置位）
    uint64_t received_ms = 0;       ///< 本机收到消息的单调时钟时间
};

/// 65017 捕网发射回执结果。
enum class NetFireResult : uint8_t {
    kAccepted = 0,   ///< 已入队，执行器开始触发/复位时序
    kCompleted = 1,  ///< 触发-复位周期完成，执行器回到待机
    kRejected = 2,   ///< 未执行，具体原因见 reason
};

/// 65017 捕网发射回执原因码。
enum class NetFireReason : uint8_t {
    kNone = 0,
    kInvalidMessage = 1,        ///< 帧长/字段非法
    kUnsupportedVersion = 2,    ///< 协议版本不支持
    kConfirmationMissing = 3,   ///< flags 未置确认位
    kDuplicateCommand = 4,      ///< 同一 command_id 已处理（回执重放）
    kCommandStale = 5,          ///< 指令在队列中滞留过久
    kDisabled = 6,              ///< actuator.gcs_fire_enabled=false
    kFlightStateStale = 7,      ///< 无新鲜飞行状态，无法确认落地/未解锁
    kArmed = 8,                 ///< 已解锁，拒绝发射
    kNotLanded = 9,             ///< 未落地，拒绝发射
    kActuatorUnavailable = 10,  ///< 未注入命令接口 / 执行器未创建
    kActuatorFaulted = 11,      ///< 执行器终态故障
    kActuatorBusy = 12,         ///< 执行器未回到 Ready
    kCooldown = 13,             ///< 距上一次成功触发的间隔小于冷却时间
    kNoRemainingShots = 14,     ///< 发数已耗尽（单发为 1）
    kSendFailed = 15,           ///< 触发命令入队失败
    kInternalError = 100,
};

/// 地面站捕网发射回执（飞机 → 地面站 65017）。
struct NetFireAck {
    MessageHeader header;
    uint32_t command_id = 0;
    NetFireResult result = NetFireResult::kRejected;
    NetFireReason reason = NetFireReason::kNone;
    /// 执行器状态快照：0=Ready 1=Busy（触发/复位时序中） 2=Faulted。
    uint8_t actuator_state = 0;
};

/// 地面站任务指令类型（65020 MISSION_COMMAND）。
/// 与 65014 的区别：65014 是“分配任务”，65020 是“对飞机下发的即时指令”。
enum class MissionCommandType : uint8_t {
    kReturnHome = 1,  ///< 主动返航：中止当前任务并返回 Home
    /// 重置任务状态（2026-11-04）：任务结束（S14 DISARMED）后清空本次任务的
    /// 中止/越界锁存与分配状态并回到 S2 READY，使其可再次接受任务分配。
    /// 只在落地且上锁时受理（否则 reason=kNotOnGround）；无此指令时现场只能
    /// 重启机载程序才能重新接任务。
    kResetState = 2,
    /// 整机关机（2026-12-14）：有序停止机载程序、刷新日志并关闭香橙派操作系统
    /// （poweroff）。飞控在线时必须未解锁且已落地；飞控未连接或 S16 故障态
    /// 允许执行，便于现场安全断电前关机。
    kShutdownHost = 3,
    /// 重启机载程序（2026-12-14）：仅重启 drone_control 进程（香橙派系统与
    /// MediaMTX 不重启）。有序停机刷新日志后以约定退出码退出，由 systemd
    /// 自动拉起干净的新进程。准入与 kShutdownHost 相同。
    kRestartApp = 4,
};

/// 机载程序生命周期动作请求（65020 type=3/4 受理后由装配层交 main.cpp 执行）。
enum class HostLifecycleAction : uint8_t {
    kNone = 0,         ///< 无待执行动作
    kShutdownHost = 1, ///< 有序停机并关闭香橙派操作系统（poweroff）
    kRestartApp = 2,   ///< 有序停机并以 kAppRestartExitCode 退出，由 systemd 拉起
};

/// 机载程序请求重启时的约定进程退出码（对应 BSD EX_TEMPFAIL）。
/// systemd 服务配置 Restart=on-failure 时，正常停止/关机返回 0（不拉起），
/// 重启程序返回本非零退出码（自动拉起全新干净进程，无需进程内 execv 或 sudo）。
inline constexpr int kAppRestartExitCode = 75;

/// 65021 任务指令回执结果。
enum class MissionCommandResult : uint8_t {
    kAccepted = 0,   ///< 已受理，已开始执行（如已切到 S12 返航）
    kCompleted = 1,  ///< 指令目标状态已达成（如本来就在返航/降落）
    kRejected = 2,   ///< 未执行，原因见 reason
};

/// 65021 任务指令回执原因码。
enum class MissionCommandReason : uint8_t {
    kNone = 0,
    kInvalidMessage = 1,       ///< 帧长/字段非法
    kUnsupportedVersion = 2,   ///< 协议版本不支持
    kUnsupportedCommand = 3,   ///< 指令类型不支持
    kDuplicateCommand = 4,     ///< 同一 command_id 已处理（回执重放，不重复执行）
    kNotAirborne = 5,          ///< 不在可执行的空中任务状态（未起飞/已落地/故障）
    kAlreadyReturning = 6,     ///< 已在返航或降落流程
    kMissionFault = 7,         ///< 执行器故障等任务级故障，交 PX4/人工处置
    /// 需落地并上锁后才能重置（2026-11-04，仅 kResetState 使用）：空中/解锁
    /// 状态下拒绝重置，避免把进行中的任务状态清掉造成控制意图断裂。
    kNotOnGround = 8,
    /// 飞控遥测不可用（2026-11-17 P4b，仅 kResetState 使用）：重置的准入改为
    /// "飞控事实"（connected/armed/landed）后，没有遥测就无法判定能否重启飞控，
    /// 只能拒绝。**不要**与 kNotOnGround 混用——地面站据此提示"等链路"。
    kTelemetryStale = 9,
    kInternalError = 20,
};

/// 地面站任务指令（65020，地面站 → 指定飞机）。
/// 只对指定飞机点对点发送；机载按状态判定，空中任务态才会真正中止返航。
struct MissionCommand {
    MessageHeader header;
    uint8_t protocol_version = 1;   ///< 指令协议版本，当前固定 1
    uint32_t command_id = 0;        ///< 地面站生成的指令编号；65021 原样带回
    MissionCommandType type = MissionCommandType::kReturnHome;  ///< 指令类型
    uint64_t received_ms = 0;       ///< 本机收到消息的单调时钟时间
};

/// 任务指令回执（飞机 → 地面站 65021）。
struct MissionCommandAck {
    MessageHeader header;
    uint8_t protocol_version = 1;
    uint32_t command_id = 0;                                   ///< 回执对应指令
    MissionCommandType type = MissionCommandType::kReturnHome; ///< 回执对应类型
    MissionCommandResult result = MissionCommandResult::kRejected;
    MissionCommandReason reason = MissionCommandReason::kNone;
    MissionState mission_state = MissionState::kBoot;  ///< 处理后的任务状态
};

/// RTCM3 差分数据帧（地面站 → 机载 → PX4 GPS_RTCM_DATA 注入）。
/// 仅承载已通过 CRC-24Q 校验的完整 RTCM3 帧，只用于改善 GNSS 定位质量，
/// 不参与任何飞行控制或任务决策。
struct RtcmFrame {
    MessageHeader header;
    uint32_t seq_id = 0;          ///< 对应 GPS_RTCM_DATA 的 seq_id（0..31）
    std::vector<uint8_t> data;    ///< 完整 RTCM3 帧（含 0xD3 帧头与 3 字节 CRC）
};

/// 目标估计状态（感知融合/目标估计 → 状态机与控制）。
struct TargetState {
    MessageHeader header;
    uint32_t target_id = 0;
    float pos_x_m = 0.f;       ///< 目标位置（坐标系见 frame_id）
    float pos_y_m = 0.f;
    float pos_z_m = 0.f;       ///< 垂直状态无效时为NaN
    float vel_x_mps = 0.f;     ///< 目标速度
    float vel_y_mps = 0.f;
    float vel_z_mps = 0.f;     ///< 垂直状态无效时为NaN
    /// 逐轴速度可用位（kVelocityValid*）；0=不可用于前馈。目标过期时清零。
    uint8_t velocity_valid_mask = 0;
    float confidence = 0.f;    ///< 估计置信度 [0,1]
    uint64_t last_observed_ms = 0;  ///< 最近有效观测时间
    bool valid = false;        ///< 水平估计是否新鲜有效；需要三维的消费者还必须检查Z/VZ有限
};

/// Topic 名称常量。全工程统一引用，禁止字符串散落。
/// 队列容量与满队列策略见 docs/数据接口文档.md §5。
namespace topics {
inline constexpr char kCameraStream[] = "camera_stream";      ///< EncodedFrame
inline constexpr char kDecodedFrame[] = "decoded_frame";      ///< video::FrameHandle
inline constexpr char kDecodedFrameLeft[] = "decoded_frame_left";    ///< video::FrameHandle（双目拆分左目=SBS右半=物理左目=测距基准图）
inline constexpr char kDecodedFrameRight[] = "decoded_frame_right";  ///< video::FrameHandle（双目拆分右目=SBS左半=物理右目=测距辅助图）
inline constexpr char kDetection[] = "detection";             ///< DetectionResult（基准图检测框）
inline constexpr char kStereoTargetDistance[] = "stereo_target_distance";  ///< StereoTargetDistance
inline constexpr char kVisualTarget[] = "visual_target";      ///< VisualTargetObservation
inline constexpr char kVisualTargetStatus[] = "visual_target_status";  ///< VisualTargetStatus
inline constexpr char kOpticalFlow[] = "optical_flow";        ///< OpticalFlowResult
inline constexpr char kLaserRange[] = "laser_range";          ///< LaserRangeSample
inline constexpr char kFusedTarget[] = "fused_target";        ///< TargetState（融合输出）
inline constexpr char kEstimatedTarget[] = "estimated_target";///< TargetState（估计输出）
inline constexpr char kGroundTarget[] = "ground_target";      ///< GroundStationTarget
inline constexpr char kFlightState[] = "flight_state";        ///< FlightStateSnapshot
inline constexpr char kControlIntent[] = "control_intent";    ///< ControlIntent
inline constexpr char kPx4Setpoint[] = "px4_setpoint";        ///< Px4Setpoint
inline constexpr char kMissionStatus[] = "mission_status";    ///< MissionStatus
inline constexpr char kMissionAssignment[] = "mission_assignment";        ///< MissionAssignment（65014）
inline constexpr char kMissionAssignmentAck[] = "mission_assignment_ack"; ///< MissionAssignmentAck（65015）
inline constexpr char kNetFireCommand[] = "net_fire_command";             ///< NetFireCommand（65016）
inline constexpr char kNetFireAck[] = "net_fire_ack";                     ///< NetFireAck（65017）
inline constexpr char kFenceZone[] = "fence_zone";                        ///< FenceZone（65018/缓存）
inline constexpr char kFenceStatus[] = "fence_status";
/// 围栏区域回读（状态机 → 地面站链接，编码为 65022）。
inline constexpr char kFenceZoneReport[] = "fence_zone_report";                    ///< FenceStatus（65019）
inline constexpr char kMissionCommand[] = "mission_command";              ///< MissionCommand（65020）
inline constexpr char kMissionCommandAck[] = "mission_command_ack";       ///< MissionCommandAck（65021）
inline constexpr char kRtcmFrame[] = "rtcm_frame";                        ///< RtcmFrame（RTK 差分数据）
inline constexpr char kHealthStatus[] = "health_status";      ///< HealthStatus
inline constexpr char kAnnotatedFrame[] = "annotated_frame";  ///< video::FrameHandle
}  // namespace topics

}  // namespace drone::common
