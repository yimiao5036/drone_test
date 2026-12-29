#include "application/drone_application.h"

#include <algorithm>
#include <chrono>
#include <exception>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>

#include <spdlog/spdlog.h>

#include "communication/ground_station_link.h"
#include "communication/px4_link.h"
#include "control/flight_controller.h"
#include "control/visual_control_law.h"
#include "control/visual_tracking_shadow.h"
#include "perception/detection_backend.h"
#include "perception/primary_target_range_binder.h"
#include "perception/stereo_ranger.h"
#include "perception/target_estimator.h"
#include "perception/visual_target_monitor.h"
#include "perception/yolo_detector.h"
#include "state_machine/gcs_net_fire.h"
#include "state_machine/mission_state_machine.h"
#include "video/camera_receiver.h"
#include "video/frame_compositor.h"
#include "video/stereo_frame_splitter.h"
#include "video/uvc_camera_receiver.h"
#include "video/video_decoder.h"
#include "video_transmission/video_sender.h"

namespace drone::application {

// ============================================================================
// DroneApplication —— 正式进程的组件所有者与装配根。
//
// 负责根据 AppConfig 创建组件、在启动前完成 Topic 接线，并按数据依赖顺序
// 启动/停止各模块。main.cpp 不承载业务装配逻辑，只负责配置、日志、信号和等待。
// **运行模式**（`runtime.enable_control`，定义见 docs/运行模式与模块状态定义.md）：
// - true = 控制运行：BindTopics 门禁分支完成 SetPx4LinkSource + Px4Link::SetInput
//   (SetpointOutput) + 状态机 SetCommandSender 三项接线（见函数内注释）；
// - false = 只读运行：上述三项都不做，FlightController 跑门禁链但保持 IDLE，
//   Px4Setpoint 无消费者。仅用于地面排查。
// 本类是全工程**唯一**允许读 enable_control 的地方（另一处是 LoadAppConfig 校验）；
// 功能模块不得据它分支。
// ============================================================================

DroneApplication::DroneApplication(config::AppConfig config)
    : config_(std::move(config)) {
    BuildComponents();
    BindTopics();
    SPDLOG_INFO("主程序集成创建: video={} px4={} ground_station={} target_estimator={} control={} camera_source={} stereo_split={} stereo_ranging={}",
                config_.runtime.enable_video, config_.runtime.enable_px4,
                config_.runtime.enable_ground_station,
                config_.runtime.enable_target_estimator,
                config_.runtime.enable_control, config_.video_source.camera_source,
                config_.video_source.stereo_split,
                config_.runtime.enable_stereo_ranging);
}

DroneApplication::~DroneApplication() {
    Stop();
    SPDLOG_INFO("主程序集成销毁");
}

// 根据 runtime 开关创建组件。这里只负责所有权，不在此处启动线程或连接设备。
void DroneApplication::BuildComponents() {
    if (config_.runtime.enable_video) {
        // 输入源二选一：UVC 双目（USB）与 RTSP 单目共用 ICameraReceiver 接口，
        // 下游解码/健康/启停接线对具体类型无感。
        if (config_.video_source.camera_source == "uvc") {
            camera_ = std::make_unique<video::UvcCameraReceiver>(config_.uvc_camera);
        } else {
            camera_ = std::make_unique<video::CameraReceiver>(config_.camera);
        }
        decoder_ = std::make_unique<video::VideoDecoder>(config_.decoder);
        if (config_.video_source.stereo_split) {
            stereo_splitter_ =
                std::make_unique<video::StereoFrameSplitter>(config_.stereo_splitter);
        }
        detector_ = std::make_unique<perception::YoloDetector>(config_.yolo);
        // 双目测距 v2（观测）：配置校验已保证 stereo_split 与视觉跟踪就位。
        // 只在基准图（左目）跑检测，无右目检测实例；测距组件不注册健康源。
        // 构造期加载预置校正矩阵，失败抛异常（启用测距时属配置错误）。
        if (config_.runtime.enable_stereo_ranging) {
            stereo_ranger_ = std::make_unique<perception::StereoRanger>(
                config_.stereo_ranger, config_.stereo_rectify);
        }
        auto compositor_config = config_.compositor;
        compositor_config.bound_distance_stale_ms = static_cast<std::uint64_t>(
            std::max<std::int64_t>(
                0, config_.visual_tracking.control.distance_stale_ms));
        compositor_ =
            std::make_unique<video::FrameCompositor>(compositor_config);
        video_sender_ =
            std::make_unique<video_transmission::VideoSender>(config_.video_sender);
    }

    // 视觉稳定性判定只消费YOLO帧级观测，属**观测**输出：不产生控制意图。
    if (config_.runtime.enable_visual_monitor && detector_ != nullptr) {
        visual_monitor_ = std::make_unique<perception::VisualTargetMonitor>(
            config_.visual_monitor);
    }
    // 主目标视觉-测距绑定：必须在双目测距与视觉稳定性均装配时创建。
    // 下游（状态机/S7、目标估计器视觉融合、跟踪影子）只消费绑定后的距离，
    // 原始 StereoRanger 输出仅供绑定器与诊断记录使用。
    if (stereo_ranger_ != nullptr && visual_monitor_ != nullptr) {
        perception::PrimaryTargetRangeBinderConfig binder_config;
        const auto stale_ms =
            config_.visual_tracking.control.distance_stale_ms;
        binder_config.reuse_stale = std::chrono::milliseconds(stale_ms);
        binder_config.retention = std::chrono::milliseconds(
            std::max<std::int64_t>(1000, stale_ms * 2));
        range_binder_ =
            std::make_unique<perception::PrimaryTargetRangeBinder>(binder_config);
    }

    // 视觉跟踪控制律影子：消费视觉稳定性状态（+ PX4 姿态，可选）发布影子
    // ControlIntent；kControlIntent 无消费者，不产生真实控制输出。
    if (config_.runtime.enable_visual_tracking && visual_monitor_ != nullptr) {
        visual_tracking_shadow_ = std::make_unique<control::VisualTrackingShadow>(
            config_.visual_tracking, config_.visual_tracking_shadow);
    }

    if (config_.runtime.enable_px4) {
        px4_link_ = std::make_unique<communication::Px4Link>(config_.px4);
    }
    if (config_.runtime.enable_ground_station) {
        ground_station_link_ = std::make_unique<communication::GroundStationLink>(
            config_.ground_station);
    }

    // 第一阶段目标估计器只消费地面站单目标和PX4 Home，以局部NED线性卡尔曼
    // 发布影子TargetState；不创建控制器、不产生ControlIntent或Px4Setpoint。
    if (config_.runtime.enable_target_estimator && px4_link_ != nullptr &&
        ground_station_link_ != nullptr) {
        target_estimator_ = std::make_unique<perception::TargetEstimator>(
            config_.target_estimator);
    }

    // 健康管理器独立于具体数据链路；只注册实际创建的生产模块。
    health_manager_ = std::make_unique<health::HealthManager>(
        std::unique_ptr<health::ICpuLoadProvider>{}, config_.health.cpu_sample_period,
        config_.health.startup_grace_period);
    RegisterHealthSources();

    // 任务状态机只在PX4状态源与地面站目标源同时存在时创建。
    // 意图有效期与 FlightController 的 controller.intent_timeout 同源注入，
    // 保证状态机 valid_until_ms 与控制器超龄门禁一致；交接判据阈值来自
    // handover 节；visual_tracking 整节注入（相机内参供视线角换算，
    // 控制律参数/阈值供 S7 视觉伺服），不在此写死；actuator 节（捕网执行器，
    // Task 10）同源注入——是否发得出命令由命令接口是否注入决定
    // （只在控制运行的装配分支注入，见下方 BindTopics 门禁分支）。
    if (px4_link_ != nullptr && ground_station_link_ != nullptr) {
        state_machine::MissionStateMachineConfig state_machine_config;
        state_machine_config.intent_valid_for = config_.controller.intent_timeout;
        state_machine_config.handover = config_.handover;
        state_machine_config.tracking = config_.visual_tracking;
        state_machine_config.visual_stale = std::chrono::milliseconds(
            config_.visual_tracking.control.visual_stale_ms);
        state_machine_config.distance_stale = std::chrono::milliseconds(
            config_.visual_tracking.control.distance_stale_ms);
        state_machine_config.actuator = config_.actuator;
        state_machine_config.interception = config_.interception;
        state_machine_config.return_home = config_.return_home;
        // 多边形围栏（fence 节）整节同源注入：enabled/zone_cache_path/越界深度容差/
        // 贴边保持/默认围栏参数等全部由 config.json 透传给状态机（2026-12-03 P0-2 修复）。
        state_machine_config.fence = config_.fence;
        // 降落两段（landing 节，2026-11-25 重构）整节同源注入。是否真走 S13a 由
        // `landing.enabled` 与命令接口是否注入共同决定；S13b 绝不主动发 DISARM。
        state_machine_config.landing = config_.landing;
        // 估计器保护（estimator_guard 节，2026-11-25 重构）整节同源注入：L1/L2 可升级
        // 两级保护，命中后置 65013 bit14、切 AUTO.LOITER(4/3) HOLD 悬停、停发意图并
        // 冻结任务；只在命令接口已注入（控制运行）时处置，只读运行只告警不冻结。
        state_machine_config.estimator_guard = config_.estimator_guard;
        // 重置动作（mission 节，2026-11-17 P4b）整节同源注入：65020 type=2 受理后
        // "清状态 + 重启 PX4" 的超时/重试/最小间隔都来自 JSON。`reset_reboot_px4=false`
        // 是回滚开关（旧语义：只清状态直接回 S2）。
        state_machine_config.mission = config_.mission;
        // 起飞前门禁（preflight_gate 节，2026-11-18 H 项）整节同源注入：传感器健康
        // 是硬门禁（受理 65014 时拒绝），振动默认只告警（block=0）。判据全部取自
        // P1 已订阅的遥测（SYS_STATUS 健康位 + VIBRATION），不新增链路。
        state_machine_config.preflight_gate = config_.preflight_gate;
        // 测距雷达（radar 节，2026-11-18 P5）整节同源注入：`AboveTakeoffM()` 的
        // 判据参数（质量门槛/时效）与预检门禁共用同一份配置，避免两处各写一套。
        // 硬件未到位时 enabled=false，高度出口行为与 P5 之前逐位一致。
        state_machine_config.radar = config_.radar;
        // 自动起飞时序整节同源注入；本机拦截功能类别取地面站身份
        // aircraft_component_id（65014 的 interceptor_type 必须与之相等）。
        state_machine_config.takeoff = config_.takeoff;
        // 接近段速度律（approach 节）同源注入：S5 速率上限与预测提前量。
        state_machine_config.approach = config_.approach;
        // 控制间距与到点半径同源：standoff = arrival_radius − 0.1（不另配一份）。
        // 到点半径已由 handover.Validate 保证为正；这里再兜底一个最小正值。
        const double derived_standoff =
            config_.handover.arrival_radius_m - 0.1;
        state_machine_config.approach.speed_law.standoff_m =
            derived_standoff > 0.1 ? derived_standoff : 0.1;
        // 速度上限单一来源：控制器 / PX4 / 速度律共用 controller.max_speed_mps。
        state_machine_config.max_speed_mps = config_.controller.max_speed_mps;
        state_machine_config.expected_interceptor_type =
            config_.ground_station.aircraft_component_id;
        // 拦截剖面：由本机功能类别（component ID）在装配期映射，控制回路不查
        // 身份。25=捕网 / 27=干扰（与捕网共用视觉律，参数各配）/ 26=撞击
        // （预留：工厂 fail-fast，避免撞击机静默套用捕网“保持距离”律）。
        switch (config_.ground_station.aircraft_component_id) {
            case communication::kNetCaptureAircraftComponentId:
                state_machine_config.visual_profile =
                    control::VisualProfile::kNetCapture;
                break;
            case communication::kJammerAircraftComponentId:
                state_machine_config.visual_profile =
                    control::VisualProfile::kJammer;
                break;
            case communication::kRocketAircraftComponentId:
                state_machine_config.visual_profile =
                    control::VisualProfile::kImpact;
                break;
            default:
                throw std::invalid_argument(
                    "地面站身份 component 不在已定义的拦截剖面内（期望 25/26/27）");
        }
        SPDLOG_INFO("拦截剖面: {}（component={}）",
                    control::VisualProfileName(state_machine_config.visual_profile),
                    config_.ground_station.aircraft_component_id);
        mission_state_machine_ =
            std::make_unique<state_machine::MissionStateMachine>(state_machine_config);
    }

    // 地面站直控发射服务（G4-4）：只在 gcs_fire_enabled=true 时装配，与自动拦截
    // 链互斥（配置加载期 fail-fast）。它不接任务状态机，只消费 65016 指令、
    // 门禁通过后占用捕网执行器，并把 65017 回执交回地面站链路。
    if (config_.actuator.gcs_fire_enabled &&
        px4_link_ != nullptr && ground_station_link_ != nullptr) {
        gcs_net_fire_ = std::make_unique<state_machine::GcsNetFire>(
            config_.actuator, px4_link_.get());
        SPDLOG_WARN(
            "地面站直控发射已装配（actuator.gcs_fire_enabled=true）：65016 → 捕网执行器，"
            "仍要求落地且未解锁");
    }

    // 飞行控制器（正式实现）：状态机装配即创建，创建与运行模式无关——
    // 只读运行时周期线程照样跑门禁链与限幅流水线，只是不注入 PX4 快照源
    // （SetPx4LinkSource），授权链恒不通过、保持 IDLE，SetpointOutput 无消费者；
    // 控制运行的绑定见 BindTopics 门禁分支。
    if (mission_state_machine_ != nullptr) {
        // bootstrap 停流兜底时长由 takeoff 节注入（局部副本，不回写配置成员）：
        // 状态机 S3 的模式/解锁超时是权威，控制器只负责防卡死兜底。
        config::FlightControllerConfig flight_controller_config = config_.controller;
        flight_controller_config.bootstrap_timeout = config_.takeoff.bootstrap_timeout;
        flight_controller_ =
            std::make_unique<control::FlightController>(flight_controller_config);
        control_assembly_.flight_controller_created = true;
        control_assembly_.controller_bootstrap_timeout =
            flight_controller_config.bootstrap_timeout;
    }
}

// 注册运行期健康源。阈值全部来自 AppConfig，禁止在装配层写死业务超时。
void DroneApplication::RegisterHealthSources() {
    const auto register_source = [this](const char* name,
                                         std::chrono::milliseconds max_age) {
        if (!health_manager_->RegisterSource(name,
                                             static_cast<std::uint64_t>(max_age.count()))) {
            SPDLOG_ERROR("主程序健康源注册失败: {}", name);
        }
    };

    if (camera_ != nullptr) {
        register_source(health::source_names::kCamera, config_.health.camera_max_age);
    }
    if (decoder_ != nullptr) {
        register_source(health::source_names::kVideoDecoder,
                       config_.health.decoder_max_age);
    }
    if (detector_ != nullptr) {
        register_source(health::source_names::kYolo, config_.health.yolo_max_age);
    }
    if (video_sender_ != nullptr) {
        register_source(health::source_names::kVideo, config_.health.video_max_age);
    }
    if (px4_link_ != nullptr) {
        register_source(health::source_names::kPx4, config_.health.px4_max_age);
    }
    if (ground_station_link_ != nullptr) {
        register_source(health::source_names::kGroundStation,
                       config_.health.ground_station_max_age);
    }
}

// 在所有组件 Start 前完成 Topic 接线；生产者/消费者的启动顺序由 Start 控制。
void DroneApplication::BindTopics() {
    if (config_.runtime.enable_video) {
        decoder_->SetInput(camera_->StreamOutput());
        if (stereo_splitter_ != nullptr) {
            // 双目拆分链路：YOLO/叠加改消费拆分后左目（与 RTSP 解码帧同为
            // 1280×720 NV12，下游无差异）；右目默认仅统计，启用双目测距时
            // 接右目检测器。
            stereo_splitter_->SetInput(decoder_->FrameOutput());
            detector_->SetInput(stereo_splitter_->LeftOutput());
            compositor_->SetDecodedInput(stereo_splitter_->LeftOutput());
            if (stereo_ranger_ != nullptr) {
                // v2 稀疏匹配：检测只在基准图（左目）跑；测距组件消费左目检测框
                // 与左右目原始帧（基准=SBS右半=左目输出，辅助=SBS左半=右目输出）。
                stereo_ranger_->SetDetectionInput(detector_->DetectionOutput());
                stereo_ranger_->SetLeftFrameInput(stereo_splitter_->LeftOutput());
                stereo_ranger_->SetRightFrameInput(stereo_splitter_->RightOutput());
                // 距离输出经主目标绑定器后再接视觉跟踪影子；未装配绑定器时保留
                // 原始直连（影子，无真实控制），不允许空指针解引用。
                if (visual_tracking_shadow_ != nullptr) {
                    if (range_binder_ != nullptr) {
                        visual_tracking_shadow_->SetDistanceInput(
                            range_binder_->BoundDistanceOutput());
                    } else {
                        visual_tracking_shadow_->SetDistanceInput(
                            stereo_ranger_->DistanceOutput());
                    }
                }
            }
        } else {
            detector_->SetInput(decoder_->FrameOutput());
            compositor_->SetDecodedInput(decoder_->FrameOutput());
        }
        if (visual_monitor_ == nullptr) {
            compositor_->SetDetectionInput(detector_->DetectionOutput());
        }
        video_sender_->SetInput(compositor_->AnnotatedOutput());
    }

    if (visual_monitor_ != nullptr && detector_ != nullptr) {
        visual_monitor_->SetInput(detector_->ObservationOutput());
    }
    if (visual_monitor_ != nullptr && compositor_ != nullptr) {
        compositor_->SetVisualStatusInput(visual_monitor_->StatusOutput());
    }
    if (stereo_ranger_ != nullptr && visual_monitor_ != nullptr) {
        // 2026-12-29 新设计：双目只服务 OC-SORT 当前锁定主目标，按同帧原始检测框
        // 过滤后再测距；不得再按 YOLO raw confidence 选 Top-K 让高分背景挤掉主目标。
        stereo_ranger_->SetPrimaryTargetInput(visual_monitor_->StatusOutput());
    }
    if (range_binder_ != nullptr) {
        range_binder_->SetVisualInput(visual_monitor_->StatusOutput());
        range_binder_->SetDistanceInput(stereo_ranger_->DistanceOutput());
        if (compositor_ != nullptr) {
            compositor_->SetBoundDistanceInput(
                range_binder_->BoundDistanceOutput());
        }
    }

    if (visual_tracking_shadow_ != nullptr && visual_monitor_ != nullptr) {
        visual_tracking_shadow_->SetVisualInput(visual_monitor_->StatusOutput());
        if (px4_link_ != nullptr) {
            visual_tracking_shadow_->SetFlightInput(px4_link_->StateOutput());
        }
    }

    if (ground_station_link_ != nullptr && px4_link_ != nullptr) {
        ground_station_link_->SetFlightStateInput(px4_link_->StateOutput());
        // RTK 差分中转（地面站 → 香橙派重组 → PX4 GPS_RTCM_DATA）：只改善 GNSS 定位，
        // 不属于控制能力，不按 enable_control 分支；仅在两条链路都装配时绑定。
        px4_link_->SetRtcmInput(ground_station_link_->RtcmOutput());
    }

    if (ground_station_link_ != nullptr && health_manager_ != nullptr) {
        ground_station_link_->SetHealthInput(health_manager_->Output());
    }

    if (target_estimator_ != nullptr && ground_station_link_ != nullptr &&
        px4_link_ != nullptr) {
        target_estimator_->SetGroundTargetInput(
            ground_station_link_->TargetOutput());
        target_estimator_->SetFlightStateInput(px4_link_->StateOutput());
        // 视觉融合（影子）：双目距离 → 局部NED 观测接入同一滤波器；
        // 开关关闭或未装配测距时不接线，估计器行为与第一阶段一致。
        if (config_.runtime.enable_visual_position_fusion &&
            stereo_ranger_ != nullptr) {
            if (range_binder_ != nullptr) {
                target_estimator_->SetVisualDistanceInput(
                    range_binder_->BoundDistanceOutput());
            } else {
                target_estimator_->SetVisualDistanceInput(
                    stereo_ranger_->DistanceOutput());
            }
        }
    }

    if (mission_state_machine_ != nullptr && ground_station_link_ != nullptr &&
        px4_link_ != nullptr && health_manager_ != nullptr) {
        mission_state_machine_->SetInputs(ground_station_link_->TargetOutput(),
                                          px4_link_->StateOutput(),
                                          health_manager_->Output());
        ground_station_link_->SetMissionStatusInput(
            mission_state_machine_->StatusOutput());
    }

    // 多边形围栏（2026-10-29）：65018 区域 → 状态机（机载自治执行）；状态机
    // 65019 状态 → 地面站链路；状态机同时作为 FlightController 的只读多边形源
    // （位置意图钳制）。区域缓存 config/zone.json 由状态机启动时装载。
    if (mission_state_machine_ != nullptr && ground_station_link_ != nullptr) {
        mission_state_machine_->SetFenceInput(
            ground_station_link_->FenceZoneOutput());
        ground_station_link_->SetFenceStatusInput(
            mission_state_machine_->FenceStatusOutput());
        // 65022 区域回读：机载当前生效区域 → 地面站（比对 + 重连后恢复图层）。
        ground_station_link_->SetFenceZoneReportInput(
            mission_state_machine_->FenceZoneReportOutput());
        if (flight_controller_ != nullptr) {
            flight_controller_->SetFencePolygonSource(
                mission_state_machine_.get());
        }
    }

    // 人工任务指令（2026-10-29）：65020 返航/重置/关机/重启 → 状态机；65021 回执 → 地面站。
    // 与 65014 分工：65014 分配任务，65020 对飞机下发即时指令。
    // 机载生命周期回调与 enable_control 无关：只读地面排查同样需要远程重启程序/整机关机。
    if (mission_state_machine_ != nullptr && ground_station_link_ != nullptr) {
        mission_state_machine_->SetMissionCommandInput(
            ground_station_link_->MissionCommandOutput());
        ground_station_link_->SetMissionCommandAckInput(
            mission_state_machine_->MissionCommandAckOutput());
        mission_state_machine_->SetHostLifecycleCallback(
            [this](common::HostLifecycleAction action) {
                auto expected = common::HostLifecycleAction::kNone;
                pending_host_lifecycle_action_.compare_exchange_strong(
                    expected, action, std::memory_order_acq_rel);
            });
        control_assembly_.host_lifecycle_callback_bound = true;
    }

    // 多机任务分配：65014 解析结果 → 状态机；65015 回执 → 地面站链路。
    // 分配输入/回执与运行模式无关：只读运行时状态机仍接收 65014，
    // 预检回 control_disabled，地面站可据此获知不可调度。
    if (mission_state_machine_ != nullptr && ground_station_link_ != nullptr) {
        mission_state_machine_->SetAssignmentInput(
            ground_station_link_->MissionAssignmentOutput());
        ground_station_link_->SetMissionAssignmentAckInput(
            mission_state_machine_->AssignmentAckOutput());
        control_assembly_.assignment_input_bound = true;
        control_assembly_.assignment_ack_bound = true;
    }

    // 地面站直控发射接线（G4-4）：65016 指令 → GcsNetFire → 捕网执行器；
    // 65017 回执 → 地面站链路。只在启用直控发射时接线，未装配时 65016 由链路
    // 丢弃并记日志（不会触发任何动作）。
    if (gcs_net_fire_ != nullptr && ground_station_link_ != nullptr &&
        px4_link_ != nullptr) {
        gcs_net_fire_->SetFlightStateInput(px4_link_->StateOutput());
        gcs_net_fire_->SetCommandInput(
            ground_station_link_->NetFireCommandOutput());
        ground_station_link_->SetNetFireAckInput(gcs_net_fire_->AckOutput());
    }
    if (ground_station_link_ != nullptr) {
        // 未装配 GcsNetFire（gcs_fire_enabled=false，生产默认）时告知链路层：
        // 65016 仍会解码发布，但无人消费，需要打一条节流 WARN 便于现场判读。
        ground_station_link_->SetNetFireConsumerPresent(gcs_net_fire_ != nullptr);
    }

    // S5 位置引导输入：估计器/视觉稳定性/双目测距三者必须作为一组同时装配，
    // 缺一不绑定（状态机不发布 S5 意图，不会假装执行自动任务）。
    if (mission_state_machine_ != nullptr && target_estimator_ != nullptr &&
        visual_monitor_ != nullptr && stereo_ranger_ != nullptr) {
        auto& bound_distance =
            range_binder_ != nullptr
                ? range_binder_->BoundDistanceOutput()
                : stereo_ranger_->DistanceOutput();
        mission_state_machine_->SetEstimationInputs(
            target_estimator_->EstimatedOutput(), visual_monitor_->StatusOutput(),
            bound_distance);
        control_assembly_.estimation_inputs_bound = true;
    }

    // 交接判据的创新门限读取估计器最近一次视觉创新（只读诊断接口）。
    // 未装配估计器时不注入：交接判据不评估（保持 GPS_APPROACH）。
    if (mission_state_machine_ != nullptr && target_estimator_ != nullptr) {
        mission_state_machine_->SetEstimationDiagnostics(target_estimator_.get());
    }

    // 飞行控制器接线（阶段四装配门禁）。意图输入纪律：只接
    // MissionStateMachine::IntentOutput()——VisualTrackingShadow 的观测意图不带
    // 授权请求位（common::kControlIntentReasonRequestControl，reason_code bit31），
    // 若接入控制器会每拍清锁存压死授权门禁，故观测输出永不接 FlightController。
    if (flight_controller_ != nullptr && mission_state_machine_ != nullptr) {
        flight_controller_->SetInput(mission_state_machine_->IntentOutput());
        control_assembly_.intent_input_bound = true;
    }

    // 运行模式门禁（全工程唯一读 enable_control 的地方之一）：
    // 控制运行 → 把控制输出接到 PX4 链路并注入授权数据源；
    // 只读运行 → 保持物理隔离：不绑定 Px4Setpoint、不注入快照源与命令接口，
    // 控制器留在 IDLE。定义见 docs/运行模式与模块状态定义.md。
    if (config_.runtime.enable_control && flight_controller_ != nullptr &&
        px4_link_ != nullptr) {
        flight_controller_->SetPx4LinkSource(px4_link_.get());
        px4_link_->SetInput(flight_controller_->SetpointOutput());
        // 同一分支内注入 PX4 命令窄接口：它是"能不能发命令"的唯一事实依据，
        // 功能模块（如 S13 两段降落）只判断 command_sender_ 是否注入，
        // 不再回头判断 enable_control。
        mission_state_machine_->SetCommandSender(px4_link_.get());
        control_assembly_.command_sender_injected = true;
        control_assembly_.px4_snapshot_source_injected = true;
        control_assembly_.setpoint_bound_to_px4 = true;
        SPDLOG_WARN("正式控制输出已启用（控制运行）：FlightController 已绑定 Px4Setpoint");
    } else if (!config_.runtime.enable_control) {
        SPDLOG_INFO(
            "控制输出已禁用（只读运行）：不绑定 Px4Setpoint、不注入 PX4 快照源与"
            "命令接口，仅供地面排查");
    }
}

// 启动独立模块。单个模块失败时记录降级并继续尝试其他模块；只要有一个模块
// 成功启动就返回 true，避免视频、遥测等相互独立的数据链路被连带阻断。
bool DroneApplication::Start() {
    if (running_) {
        return true;
    }
    pending_host_lifecycle_action_.store(common::HostLifecycleAction::kNone,
                                         std::memory_order_release);

    bool any_started = false;
    bool degraded = false;

    // 视觉稳定性判定是YOLO帧级观测的消费者，必须先于检测器启动；
    // 它只是影子状态，失败不影响视频链路本身。
    if (visual_monitor_ != nullptr) {
        if (!visual_monitor_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序视觉稳定性判定启动失败，视觉影子状态不可用");
        } else {
            any_started = true;
        }
    }

    // 主目标测距绑定器位于视觉/双目生产者与下游消费者之间；先于消费者启动，
    // 使首批状态/距离进入绑定流程后再供状态机与跟踪影子使用。
    if (range_binder_ != nullptr) {
        if (!range_binder_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序主目标测距绑定启动失败，视觉距离链路不可用");
        } else {
            any_started = true;
        }
    }

    // 视觉跟踪影子是视觉稳定性状态的消费者，紧随其启动；纯影子输出，
    // 失败不影响任何数据链路。
    if (visual_tracking_shadow_ != nullptr) {
        if (!visual_tracking_shadow_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序视觉跟踪影子启动失败，控制律影子观察不可用");
        } else {
            any_started = true;
        }
    }

    // 双目测距是左右检测结果的消费者，必须先于检测器启动；纯影子，失败不阻断。
    if (stereo_ranger_ != nullptr) {
        if (!stereo_ranger_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序双目测距启动失败，距离通道影子不可用");
        } else {
            any_started = true;
        }
    }

    if (video_sender_ != nullptr) {
        if (video_sender_->Start()) {
            any_started = true;
        } else {
            degraded = true;
            SPDLOG_ERROR("主程序图传发送启动失败，视频链路降级");
        }
        if (!compositor_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序叠加器启动失败，视频链路降级");
        } else {
            any_started = true;
        }
        try {
            if (!detector_->Start()) {
                degraded = true;
                SPDLOG_ERROR("主程序YOLO启动失败，检测链路降级");
            } else {
                any_started = true;
            }
        } catch (const std::exception& error) {
            degraded = true;
            SPDLOG_ERROR("主程序YOLO启动异常: {}", error.what());
        }
        // 拆分器是解码器的消费者、YOLO/叠加的生产者：在二者之后、解码器之前启动。
        if (stereo_splitter_ != nullptr) {
            if (!stereo_splitter_->Start()) {
                degraded = true;
                SPDLOG_ERROR("主程序双目拆分器启动失败，视频链路降级");
            } else {
                any_started = true;
            }
        }
        if (!decoder_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序视频解码启动失败，视频链路降级");
        } else {
            any_started = true;
        }
        if (!camera_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序摄像头接收启动失败，视频链路降级");
        } else {
            any_started = true;
        }
    }

    // 影子目标估计器必须先于地面站/PX4生产者启动，避免漏掉首个Home或目标。
    if (target_estimator_ != nullptr) {
        if (!target_estimator_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序目标估计器启动失败，TargetState影子输出不可用");
        } else {
            any_started = true;
        }
    }

    // 飞行控制器是状态机意图的消费者，必须先于状态机启动；影子/正式语义由
    // 装配期 enable_control 门禁决定（见 BindTopics），失败不阻断其他链路。
    if (flight_controller_ != nullptr) {
        if (!flight_controller_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序飞行控制器启动失败，控制链路不可用");
        } else {
            any_started = true;
        }
    }

    if (mission_state_machine_ != nullptr) {
        if (!mission_state_machine_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序任务状态机启动失败，任务状态回传降级");
        } else {
            any_started = true;
        }
    }

    // 直控发射服务消费 PX4 飞行状态与地面站指令，启动顺序在两者之前即可
    // （订阅不依赖生产者先启动）；失败不阻断其他链路。
    if (gcs_net_fire_ != nullptr) {
        if (!gcs_net_fire_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序直控发射服务启动失败，捕网远程点火不可用");
        } else {
            any_started = true;
        }
    }

    // 地面站是PX4状态消费者，必须先于PX4生产者启动。
    if (ground_station_link_ != nullptr) {
        if (!ground_station_link_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序地面站链路启动失败，地面站遥测下行不可用");
        } else {
            any_started = true;
        }
    }

    if (health_manager_ != nullptr) {
        if (!health_manager_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序健康管理启动失败，健康状态汇总不可用");
        } else {
            StartHealthReporter();
        }
    }

    if (px4_link_ != nullptr) {
        if (!px4_link_->Start()) {
            degraded = true;
            SPDLOG_ERROR("主程序PX4链路启动失败，飞行状态保持不可用，控制未启用");
        } else {
            any_started = true;
        }
    }

    running_ = any_started;
    if (!any_started) {
        StopHealthReporter();
        if (health_manager_ != nullptr) {
            health_manager_->Stop();
        }
        SPDLOG_ERROR("主程序没有任何模块成功启动");
        return false;
    }
    SPDLOG_INFO("主程序启动完成: degraded={}", degraded);
    return true;
}

void DroneApplication::StartHealthReporter() {
    if (health_report_running_.exchange(true)) {
        return;
    }
    health_report_thread_ = std::thread([this] { HealthReportLoop(); });
}

void DroneApplication::StopHealthReporter() {
    if (!health_report_running_.exchange(false)) {
        return;
    }
    if (health_report_thread_.joinable()) {
        health_report_thread_.join();
    }
}

void DroneApplication::HealthReportLoop() {
    std::uint64_t last_camera_bytes = 0;
    std::uint64_t last_decoder_frames = 0;
    std::uint64_t last_yolo_frames = 0;
    std::uint64_t last_video_frames = 0;
    std::uint64_t last_camera_errors = 0;
    std::uint64_t last_decoder_errors = 0;
    std::uint64_t last_yolo_errors = 0;
    std::uint64_t last_video_errors = 0;
    std::uint64_t last_px4_errors = 0;
    std::uint64_t last_ground_station_errors = 0;

    const auto now_ms = [] {
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
    };

    while (health_report_running_.load()) {
        const std::uint64_t timestamp_ms = now_ms();
        const auto report_if_changed = [this, timestamp_ms](const char* source,
                                                             std::uint64_t value,
                                                             std::uint64_t& last) {
            if (value != last) {
                last = value;
                health_manager_->ReportData(source, timestamp_ms);
            }
        };
        const auto report_error_increase = [this, timestamp_ms](
                                               const char* source,
                                               std::uint64_t value,
                                               std::uint64_t& last) {
            if (value > last) {
                health_manager_->ReportError(source, timestamp_ms);
            }
            last = value;
        };

        if (camera_ != nullptr) {
            report_if_changed(health::source_names::kCamera,
                              camera_->ReceivedBytes(), last_camera_bytes);
            report_error_increase(health::source_names::kCamera,
                                  camera_->ErrorCount(), last_camera_errors);
        }
        if (decoder_ != nullptr) {
            report_if_changed(health::source_names::kVideoDecoder,
                              decoder_->DecodedFrameCount(), last_decoder_frames);
            report_error_increase(health::source_names::kVideoDecoder,
                                  decoder_->ErrorCount(), last_decoder_errors);
        }
        if (detector_ != nullptr) {
            report_if_changed(health::source_names::kYolo,
                              detector_->ProcessedFrameCount(), last_yolo_frames);
            report_error_increase(health::source_names::kYolo,
                                  detector_->ErrorCount(), last_yolo_errors);
        }
        if (video_sender_ != nullptr) {
            report_if_changed(health::source_names::kVideo,
                              video_sender_->SentFrameCount(), last_video_frames);
            report_error_increase(health::source_names::kVideo,
                                  video_sender_->ErrorCount(), last_video_errors);
        }
        if (px4_link_ != nullptr) {
            // PX4健康只接受已通过目标身份校验的心跳连接，不以任意接收包计数代替。
            if (px4_link_->IsConnected()) {
                health_manager_->ReportData(health::source_names::kPx4, timestamp_ms);
            }
            report_error_increase(health::source_names::kPx4,
                                  px4_link_->ErrorCount(), last_px4_errors);
        }
        if (ground_station_link_ != nullptr) {
            // 地面站健康只接受255/190 GCS心跳建立后的连接状态，过滤任意/错误来源消息。
            if (ground_station_link_->IsConnected()) {
                health_manager_->ReportData(health::source_names::kGroundStation,
                                            timestamp_ms);
            }
            report_error_increase(health::source_names::kGroundStation,
                                  ground_station_link_->ErrorCount(),
                                  last_ground_station_errors);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

// 停止顺序与数据流相反：先停止状态生产者，再停止消费者，最后关闭视频链路。
// Stop 幂等，析构阶段可以安全重复调用。
void DroneApplication::Stop() {
    if (!running_) {
        return;
    }

    SPDLOG_INFO("主程序开始停止");
    // 2026-12-03 P1-11：先停所有控制/决策消费者（飞行控制器、任务状态机、直控发射、
    // 视觉跟踪影子），再停视频/双目/视觉/健康生产者，最后停地面站与 PX4 遥测生产者：
    // 1) 杜绝空中停机窗口内视频/视觉/健康先断引发状态机误判视觉断流刹车；
    // 2) 仍严格保证 PX4 链路最后停止，停机窗口内不会产生遥测陈旧误触发（2026-11-02 P1）。
    if (flight_controller_ != nullptr) {
        flight_controller_->Stop();
    }
    if (mission_state_machine_ != nullptr) {
        mission_state_machine_->Stop();
    }
    if (gcs_net_fire_ != nullptr) {
        gcs_net_fire_->Stop();
    }
    if (visual_tracking_shadow_ != nullptr) {
        visual_tracking_shadow_->Stop();
    }

    if (camera_ != nullptr) {
        camera_->Stop();
        decoder_->Stop();
        if (stereo_splitter_ != nullptr) {
            stereo_splitter_->Stop();
        }
        detector_->Stop();
        compositor_->Stop();
        video_sender_->Stop();
    }

    // 检测生产者已停止，再停止测距消费者。
    if (stereo_ranger_ != nullptr) {
        stereo_ranger_->Stop();
    }

    // 视频生产者已停止，再停止其观测消费者。
    if (visual_monitor_ != nullptr) {
        visual_monitor_->Stop();
    }
    if (range_binder_ != nullptr) {
        range_binder_->Stop();
    }

    StopHealthReporter();
    if (health_manager_ != nullptr) {
        health_manager_->Stop();
    }

    if (target_estimator_ != nullptr) {
        target_estimator_->Stop();
    }
    if (ground_station_link_ != nullptr) {
        ground_station_link_->Stop();
    }
    // PX4 链路最后停止：它是遥测生产者，状态机/控制器/健康上报都已退出后
    // 再关闭，停机窗口内不会再产生“遥测陈旧”推导出的中止（P1，2026-11-02）。
    if (px4_link_ != nullptr) {
        px4_link_->Stop();
    }

    running_ = false;
    SPDLOG_INFO("主程序停止完成");
}

bool DroneApplication::IsRunning() const {
    return running_;
}

common::HostLifecycleAction
DroneApplication::PendingHostLifecycleAction() const {
    return pending_host_lifecycle_action_.load(std::memory_order_acquire);
}

VideoPipelineLatencySnapshot DroneApplication::VideoLatencySnapshot() const {
    VideoPipelineLatencySnapshot snapshot;
    if (decoder_ != nullptr) {
        snapshot.input_codec = decoder_->ActiveCodec();
        snapshot.hardware_decoder = decoder_->IsHardwareDecoder();
        snapshot.encoded_frame_count = decoder_->EncodedFrameCount();
        snapshot.encoded_bytes = decoder_->EncodedBytes();
        snapshot.key_frame_count = decoder_->KeyFrameCount();
        snapshot.hardware_transfer_buffer_build_count =
            decoder_->HardwareTransferBufferBuildCount();
        snapshot.rga_dma_transfer_count = decoder_->RgaDmaTransferCount();
        snapshot.rga_dma_fallback_count = decoder_->RgaDmaFallbackCount();
        snapshot.decode_queue = decoder_->InputQueueLatency();
        snapshot.decode = decoder_->DecodeLatency();
        snapshot.ingress_to_decoded = decoder_->IngressToDecodedLatency();
        snapshot.packet_prepare = decoder_->PacketPrepareLatency();
        snapshot.send_packet = decoder_->SendPacketLatency();
        snapshot.receive_frame = decoder_->ReceiveFrameLatency();
        snapshot.hardware_transfer_prepare =
            decoder_->HardwareTransferPrepareLatency();
        snapshot.hardware_transfer = decoder_->HardwareTransferLatency();
        snapshot.rga_dma_transfer = decoder_->RgaDmaTransferLatency();
        snapshot.frame_copy = decoder_->FrameCopyLatency();
    }
    if (detector_ != nullptr) {
        snapshot.yolo_queue = detector_->InputQueueLatency();
        snapshot.yolo_inference = detector_->InferenceLatency();
        snapshot.ingress_to_inference = detector_->IngressToInferenceLatency();
        const auto backend = detector_->BackendLatencySnapshot();
        snapshot.yolo_preprocess_total = backend.preprocess_total;
        snapshot.yolo_rga_resize_color = backend.rga_resize_color;
        snapshot.yolo_letterbox_copy = backend.letterbox_copy;
        snapshot.yolo_npu_run = backend.npu_run;
        snapshot.yolo_npu_internal_run = backend.npu_internal_run;
        snapshot.yolo_npu_wall_overhead = backend.npu_wall_overhead;
        snapshot.yolo_npu_perf_query = backend.npu_perf_query;
        snapshot.yolo_output_layout = backend.output_layout;
        snapshot.yolo_postprocess = backend.postprocess;
    }
    if (compositor_ != nullptr) {
        snapshot.compositor_queue = compositor_->InputQueueLatency();
        snapshot.compositor = compositor_->ComposeLatency();
        snapshot.ingress_to_annotated = compositor_->IngressToAnnotatedLatency();
    }
    if (video_sender_ != nullptr) {
        snapshot.sender_queue = video_sender_->InputQueueLatency();
        snapshot.frame_prepare = video_sender_->FramePrepareLatency();
        snapshot.encode_and_push = video_sender_->EncodeAndPushLatency();
        snapshot.packet_write = video_sender_->PacketWriteLatency();
        snapshot.ingress_to_rtsp = video_sender_->IngressToRtspLatency();
    }
    return snapshot;
}

}  // namespace drone::application
