/**
 * @file mission_state_machine.h
 * @brief 任务状态机部件接口（IMissionStateMachine）
 *
 * 属于 drone/state_machine 模块。职责：消费地面站目标、飞行状态与健康快照，
 * 按任务状态机（S0~S16，见 docs/状态机设计.md）决策，输出控制意图
 * （ControlIntent）与任务状态回传（MissionStatus）。
 *
 * 当前正式实现处于安全影子阶段：只验证 GroundStationTarget 能进入任务链路并
 * 发布 MissionStatus，不连接 PX4 控制输出。阶段四起可通过 SetEstimationInputs
 * 绑定估计/视觉/测距输入：绑定后 S5（GPS_APPROACH）发布 kPositionGuide
 * 控制意图（reason_code 带 bit31 控制权请求位）；绑定估计器诊断接口后，
 * 交接判据（S5→S6→S7 进入/退出迟滞，handover 配置节）开始工作；未绑定时
 * 保持原影子行为（停在 S5）。S6 驻留期续发进入时刻冻结的最后位置目标，
 * S7（VISUAL_TRACKING）由内部视觉伺服协作者（复用 TrackingControlLaw）
 * 发布 control_source=1 的视觉意图；视觉状态断流/测距失效/连续丢失等退出
 * 迟滞之外另有热备份年龄核对（节流 WARN，不退出 S7）。
 *
 * 数据流：
 *   common::Topic<GroundStationTarget> ─┐
 *   common::Topic<FlightStateSnapshot> ─┤
 *   common::Topic<HealthStatus> ────────┤
 *   common::Topic<TargetState> ─────────┼──► IMissionStateMachine ──┬─► common::Topic<ControlIntent>
 *   common::Topic<VisualTargetStatus> ──┤   （后三者经              └─► common::Topic<MissionStatus>
 *   common::Topic<StereoTargetDistance> ┘      SetEstimationInputs；
 *   估计器诊断（LastVisualInnovationM）经 SetEstimationDiagnostics）
 * 可替换边界：不依赖具体设备。
 */
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>

#include "common/topic.h"
#include "common/types.h"
#include "config/config.h"
#include "control/tracking_config.h"
#include "control/visual_control_law.h"
#include "state_machine/estimator_guard.h"

namespace drone::communication {
class IPx4CommandSender;
}

namespace drone::perception {
class ITargetEstimator;
}

namespace drone::state_machine {

/// MissionStateMachine 配置（阶段四新增）。全部字段可选，缺席回退默认值。
struct MissionStateMachineConfig {
    /// 自动起飞时序（takeoff 配置节同源注入，2026-10-22）。S3 解锁/Offboard、
    /// S4 爬升、目标等待/丢失与电池防抖的阈值全部取自此节；构造期
    /// `TakeoffConfig::Validate()` 兜底（程序化构造非法值 fail-fast）。
    config::TakeoffConfig takeoff;
    /// S5/S6 接近段相位策略（approach 配置节同源注入，2026-11-02）：
    /// 速率上限、目标速度余量与预测提前量；构造期 `ApproachConfig::Validate()`
    /// 兜底。
    config::ApproachConfig approach;
    /// 机体水平速度上限（`controller.max_speed_mps` 同源注入）。这是速度律
    /// `speed_cap` 的唯一来源，不在 `approach.speed_law` 里重复配置。
    double max_speed_mps = 10.0;
    /// 本机拦截功能类别（地面站链路 `ground_station.aircraft_component_id`
    /// 同源注入）：65014 的 `interceptor_type` 必须等于该值，25=捕网、26=火箭、
    /// 27=干扰（2026-11-11 占位）。装配层未显式设置时保持捕网默认值。
    uint8_t expected_interceptor_type = 25;
    /// 控制意图有效期（valid_for_ms 与 valid_until_ms 基准）。必须与
    /// FlightController 的 controller.intent_timeout 对齐，由装配层从同一来源传入。
    std::chrono::milliseconds intent_valid_for{300};
    /// 交接缝迟滞参数（handover 配置节同源注入）。关系校验（exit > lock 等）
    /// 由配置加载期 `HandoverConfig::Validate` 强制；本结构不重复校验。
    config::HandoverConfig handover;
    /// 视觉跟踪控制律全量配置（visual_tracking 节整节同源注入）：
    /// `tracking.camera` 供视线角与视场半角换算（S6 进入判据）、
    /// S7 视觉伺服经工厂按 visual_profile 构造控制律（阈值与增益同源）。
    /// 分辨率与内参绑定，换档位必须重新标定（见 control/tracking_config.h）。
    control::TrackingConfig tracking;
    /// 拦截剖面（2026-11-11）：装配层由本机功能类别映射后注入，决定 S7 视觉
    /// 控制律实现。默认 kNetCapture；kJammer 与捕网共用实现（参数各配），
    /// kImpact 预留（工厂 fail-fast）。本字段不参与寻址，只决定控制律形态。
    control::VisualProfile visual_profile = control::VisualProfile::kNetCapture;
    /// 视觉稳定性状态超龄阈值（visual_tracking.control.visual_stale_ms 同源）。
    /// VisualTargetStatus 头不设置 valid_for_ms，新鲜度按 receive_time + 该阈值判定。
    std::chrono::milliseconds visual_stale{200};
    /// 双目测距超龄阈值（visual_tracking.control.distance_stale_ms 同源）。
    std::chrono::milliseconds distance_stale{500};
    /// 捕网执行器配置（actuator 配置节同源注入，阶段四 Task 10）：状态机只
    /// 通过 IInterceptionDevice 通用接口每拍 `Update()` 并观察状态，S10 发起
    /// 一次拦截动作；触发 ACK 后的保持/复位/稳定时序由设备按配置自行推进。
    /// 当前 `type=single_pwm`（kPulse）发送归一化 -0.7/0.0，PWM 映射在
    /// PX4/QGC 侧配置；干扰（kHold）/撞击（kNone）实现后续接入。
    /// 构造期对其实施 `Validate()` 兜底（程序化构造的非法 Set/归一化值
    /// fail-fast；参照 FlightController 构造期 period 防御先例）。
    config::ActuatorConfig actuator;
    /// S9/S10 入口判据与授权（interception 配置节，2026-10-19）。默认关闭，
    /// 需实机射程/授权策略验证后开启。
    config::InterceptionConfig interception;
    /// 拦截后返航（S11~S14，return_home 配置节）：单发发射结束→算力板位置
    /// 返航→AUTO.LAND→DISARM。默认启用；测试可关闭以隔离捕网执行器语义。
    config::ReturnHomeConfig return_home;
    /// 降落两段（landing 配置节，2026-11-25 重构）：
    /// S13a 机载受控下降到 `descend_target_ag_m`（低空档 <=3.5m 切 0.3m/s 慢降）→
    /// S13b 交 PX4 AUTO.LAND 触地（机载绝不主动发 DISARM，等 PX4 COM_DISARM_LAND 上锁）。
    /// 构造期 `LandingConfig::Validate()` 兜底（程序化构造非法值 fail-fast）。
    config::LandingConfig landing;
    /// 估计器保护（estimator_guard 配置节，2026-11-25 重构）：
    /// 每拍把最新飞行快照与雷达门禁参数喂给 `EstimatorGuard`（L0 观测 / L1 可疑 /
    /// L2 硬故障）：L1 仅首次记录 WARN（只告警、不抢控制，仍继续评估 L2）；
    /// 只有 L2 命中才锁存→ 置 65013 bit14、切 `AUTO.LOITER(4/3)`（HOLD 悬停，
    /// 校验 ACK/模式）、停发一切控制意图并冻结任务推进（不自动返航/降落/上锁）。
    /// `enabled=false` 是唯一回滚开关。
    config::EstimatorGuardConfig estimator_guard;
    /// 重置动作（mission 配置节，2026-11-17 降落与估计器保护 P4b）：
    /// 65020 `type=2` 受理后"清任务状态 + 重启 PX4"（发 246 param1=1 → S1 SELF_CHECK
    /// 等飞控回来）。`reset_reboot_px4=false` 回滚成 `2026-11-04` 的旧语义（只清状态）。
    config::MissionConfig mission;
    /// 起飞前门禁（preflight_gate 配置节，2026-11-18 H 项）：受理 65014 前校验
    /// **SYS_STATUS 关键传感器健康位**（陀螺|加速度计|磁罗盘|AHRS，持续掉线 →
    /// `kSensorUnhealthy`）与**振动指标**（默认只告警；`vibration_block_mps2>0`
    /// 才拒绝 → `kVibrationHigh`）。语义与"为什么振动不硬卡"见 `PreflightGateConfig`。
    config::PreflightGateConfig preflight_gate;
    /// 测距雷达（radar 配置节，2026-11-18 P5 软件侧）：`common::AboveTakeoffM()`
    /// 是唯一取高度出口（雷达 AGL → EKF 差分；裸气压仅交叉校验/诊断），S13a 交段判据与
    /// S13b 落地确认都走它；`preflight_required=true` 时受理 65014 前还要求
    /// `DISTANCE_SENSOR` 有新鲜有效读数（`kRadarUnavailable`）。
    /// `enabled=false` 是回滚开关：高度出口行为与 P5 之前逐位一致（硬件未到时默认）。
    config::RadarConfig radar;
    /// 多边形围栏（fence 配置节，2026-10-29）：机载自治围栏——区域缓存装载、
    /// 越界判定与中止、位置意图钳制。默认关闭（回退 Home 圆形围栏）。
    config::FenceConfig fence;
    /// 测试钩子开关（默认关闭）：只有显式置位后 `ForceStateForTest` 才生效。
    /// **生产装配（`DroneApplication`）必须保持默认 false** —— 该入口可强推到
    /// 拦截状态（S9/S10），在 `enable_control=true` 装配下会经命令窄接口发出
    /// 捕网触发命令（动作不可逆）。单测与 SITL 验收工具显式开启。
    bool test_hooks_enabled = false;
};

/// 任务状态机部件抽象接口。
class IMissionStateMachine {
public:
    virtual ~IMissionStateMachine() = default;

    // ---- 生命周期 ----
    /// 启动状态机（启动决策线程）。返回是否成功启动。
    virtual bool Start() = 0;
    /// 停止状态机；幂等。
    virtual void Stop() = 0;
    /// 是否已启动。
    virtual bool IsRunning() const = 0;

    // ---- 输入 ----
    /// 绑定地面站目标、飞行状态与健康快照输入主题。
    virtual void SetInputs(common::Topic<common::GroundStationTarget>& ground_target,
                           common::Topic<common::FlightStateSnapshot>& flight,
                           common::Topic<common::HealthStatus>& health) = 0;
    /// 绑定估计/视觉/测距输入（阶段四正式化；未绑定时 S5 不出意图、保持现有影子行为）。
    /// 三个主题必须作为一组同时绑定；必须在 Start 前调用。
    virtual void SetEstimationInputs(
        common::Topic<common::TargetState>& estimated,
        common::Topic<common::VisualTargetStatus>& visual_status,
        common::Topic<common::StereoTargetDistance>& distance) = 0;
    /// 注入 PX4 命令窄接口（仅 enable_control=true 装配期调用）。
    virtual void SetCommandSender(communication::IPx4CommandSender* sender) = 0;
    /// 绑定任务分配输入主题（65014，GroundStationLink 解析后发布）。
    /// 必须在 Start 前调用；未绑定时状态机不处理分配（保持原有影子行为）。
    virtual void SetAssignmentInput(
        common::Topic<common::MissionAssignment>& assignment) = 0;
    /// 绑定围栏区域输入主题（65018，GroundStationLink 解析后发布；2026-10-29）。
    /// 必须在 Start 前调用；未绑定时机载只使用本地缓存（config/zone.json）。
    virtual void SetFenceInput(common::Topic<common::FenceZone>& zone) = 0;
    /// 绑定地面站任务指令输入主题（65020，GroundStationLink 解析后发布；2026-10-29）。
    /// 必须在 Start 前调用；未绑定时不处理任何任务指令（保持原有行为）。
    virtual void SetMissionCommandInput(
        common::Topic<common::MissionCommand>& command) = 0;
    /// 注入目标估计器诊断接口：交接判据的创新门限读取
    /// `ITargetEstimator::LastVisualInnovationM()`（最近一次视觉观测与卡尔曼预测的
    /// 水平距离）。必须在 Start 前调用；未注入时交接判据不评估（保持 S5 影子行为，
    /// 创新门限无法核验时不放行交接）。
    virtual void SetEstimationDiagnostics(
        const perception::ITargetEstimator* estimator) = 0;

    // ---- 输出 ----
    /// 控制意图输出主题：common::ControlIntent（供 IFlightController 消费）。
    virtual common::Topic<common::ControlIntent>& IntentOutput() = 0;
    /// 任务状态回传输出主题：common::MissionStatus（供地面站回传）。
    virtual common::Topic<common::MissionStatus>& StatusOutput() = 0;
    /// 任务分配回执输出主题：common::MissionAssignmentAck（65015，供
    /// GroundStationLink 发往地面站）。每次处理 65014（含重复 id 重发）
    /// 发布一条；未绑定时仍可订阅。
    virtual common::Topic<common::MissionAssignmentAck>& AssignmentAckOutput() = 0;
    /// 围栏状态输出主题：common::FenceStatus（65019，供 GroundStationLink 回传；
    /// 2026-10-29）。按 fence.status_period 周期发布，地面站据此绘制区域与越界。
    virtual common::Topic<common::FenceStatus>& FenceStatusOutput() = 0;
    /// 65022 区域回读输出：机载当前生效的区域（地面站比对用）。
    virtual common::Topic<common::FenceZone>& FenceZoneReportOutput() = 0;
    /// 任务指令回执输出主题：common::MissionCommandAck（65021，供 GroundStationLink
    /// 发往地面站；2026-10-29）。每条 65020 回一条（含拒绝与重复）。
    virtual common::Topic<common::MissionCommandAck>& MissionCommandAckOutput() = 0;

    // ---- 状态查询 ----
    /// 当前任务状态（S0~S16，见 common::MissionState）。
    virtual common::MissionState CurrentState() const = 0;
    /// 累计状态转移次数。
    virtual uint64_t TransitionCount() const = 0;
    /// 累计错误次数。
    virtual uint64_t ErrorCount() const = 0;
};

/// 正式任务状态机实现。
///
/// 默认保持安全影子语义；调用 SetEstimationInputs 绑定估计/视觉/测距输入后，
/// S5（GPS_APPROACH）开始发布 kPositionGuide 控制意图（带 bit31 控制权请求位）；
/// 再经 SetEstimationDiagnostics 注入估计器诊断后，交接判据
/// （handover 配置节：LOCKED 连续帧/测距/视场余量/创新门限 + S6 超时 + S7 退出迟滞）
/// 生效。S6 驻留期续发冻结的最后位置目标（设计 §2.1），S7 由内部视觉伺服
/// 协作者（TrackingControlLaw）发布 control_source=1 的速度航向意图
/// （输出已是局部 NED）。是否真正输出控制由 FlightController 授权链与
/// enable_control 装配门禁决定。
/// 阶段四 Task 10：注入命令窄接口后，进入 S10（INTERCEPT_EXECUTING）发一次
/// 捕网触发命令（MAV_CMD_DO_SET_ACTUATOR）；触发 ACK 后的保持/复位/稳定时序
/// 由执行器自身按 `actuator.reset_delay/reset_settle` 推进（Task 5）。
/// 2026-10-19：S9/S10 入口判据由 `interception` 配置节提供（默认
/// disabled=false；锁定帧/测距窗口/Offboard+armed/命令接口就绪），自动授权后
/// 进入 S10；S11~S14 单发返航闭环——S10 触发入队 → S11 记录（不判命中）→
/// S12 算力板位置返航 Home → S13 AUTO.LAND → S14 DISARMED；正常返航不使用
/// PX4 自动 RTL。执行器 ACK 超时/非 ACCEPTED/PX4 断连/入队超时 → S16
/// FAILSAFE（bit4 告警、取消待发命令、停发意图，不重试/不补发复位）。
class MissionStateMachine final : public IMissionStateMachine,
                                  public common::IFencePolygonSource {
public:
    explicit MissionStateMachine(MissionStateMachineConfig config = {});
    ~MissionStateMachine() override;

    MissionStateMachine(const MissionStateMachine&) = delete;
    MissionStateMachine& operator=(const MissionStateMachine&) = delete;

    bool Start() override;
    void Stop() override;
    bool IsRunning() const override;

    void SetInputs(common::Topic<common::GroundStationTarget>& ground_target,
                   common::Topic<common::FlightStateSnapshot>& flight,
                   common::Topic<common::HealthStatus>& health) override;
    void SetEstimationInputs(
        common::Topic<common::TargetState>& estimated,
        common::Topic<common::VisualTargetStatus>& visual_status,
        common::Topic<common::StereoTargetDistance>& distance) override;
    void SetCommandSender(communication::IPx4CommandSender* sender) override;
    void SetAssignmentInput(
        common::Topic<common::MissionAssignment>& assignment) override;
    void SetEstimationDiagnostics(
        const perception::ITargetEstimator* estimator) override;
    void SetFenceInput(common::Topic<common::FenceZone>& zone) override;
    void SetMissionCommandInput(
        common::Topic<common::MissionCommand>& command) override;

    /// 围栏多边形只读快照（供 FlightController 钳制位置意图；线程安全）。
    common::FencePolygonNed LatestFencePolygon() const override;

    common::Topic<common::ControlIntent>& IntentOutput() override;
    common::Topic<common::MissionStatus>& StatusOutput() override;
    common::Topic<common::MissionAssignmentAck>& AssignmentAckOutput() override;
    common::Topic<common::FenceStatus>& FenceStatusOutput() override;
    common::Topic<common::FenceZone>& FenceZoneReportOutput() override;
    common::Topic<common::MissionCommandAck>& MissionCommandAckOutput() override;

    common::MissionState CurrentState() const override;
    uint64_t TransitionCount() const override;
    uint64_t ErrorCount() const override;

    /// L2 严重故障冻结是否已锁存（测试/SITL 断言用，不参与控制决策）。
    /// 仅 L2 命中且**已注入命令接口**时为 true；L1 可疑只告警、只读运行不冻结，
    /// 因此这里保持 false。锁存后只有「重置任务状态」（65020 type=2）或程序重启能清除。
    ///
    /// 非虚接口：只给具体实现与测试用，不扩张 `IMissionStateMachine` 契约。
    bool EstimatorDegraded() const;

    /// 当前估计器预警/故障级别（kOk / L1 kHeightWarning 仅告警 / L2 kFault；测试/SITL 断言用）。
    EstimatorSeverity EstimatorGuardSeverity() const;

    /// PX4 重启等待是否进行中（P4b，2026-11-17；测试/SITL 断言用，不参与控制决策）。
    /// 65020 `type=2` 受理后在 S1 SELF_CHECK 等飞控回来期间为 true：这段时间本机
    /// **不发任何控制意图与命令**（246 重发除外），只维护 65013。
    bool Px4RebootPending() const;

    /// 机载生命周期动作回调（65020 type=3 整机关机 / type=4 重启机载程序）。
    /// 必须在 Start 前注入；未注入时状态机拒绝受理 type=3/4（回 kInternalError，
    /// 绝不假受理）。非虚接口，不扩张 IMissionStateMachine 契约。
    using HostLifecycleCallback = std::function<void(common::HostLifecycleAction)>;
    void SetHostLifecycleCallback(HostLifecycleCallback callback);

    /// 最近受理的机载生命周期动作请求（未受理时为 kNone；原子可读，供测试与排查）。
    common::HostLifecycleAction PendingHostLifecycleAction() const;

    /// 最近一拍 S7 距离通道 PID 的三项分解（2026-12-04；SITL 整定/排查用，
    /// 不参与控制决策）。`valid=false` 表示本拍没进距离通道（无测距、降级、
    /// 刹车或不在 S7），此时各字段是上一次的值，不得据此判断闭环行为。
    ///
    /// 为什么放在状态机上而不是控制律上：S7 的 `TrackingControlLaw` 由状态机独占，
    /// 外部（`px4_link_smoke` 整定装置）只能拿到 `ControlIntent`——而"误差/P/I/D
    /// 各是多少"是调参的唯一依据，必须能从外部读到。非虚接口，不扩张
    /// `IMissionStateMachine` 契约。
    const control::PidTerms& LastVisualDistancePidTerms() const;

    // ---- 测试入口（生产装配不可达） ----
    /// 强制提交一次状态迁移（单测/SITL 验收入口；Start 后调用，由决策线程消费
    /// 触发/完成动作）。与生产路径共用 TransitionTo 统一迁移挂点（判定语义见
    /// MaybeExecuteInterception/EvaluateInterceptionCompletion），用于验证拦截
    /// 序列 S9/S10/S11 的进入/离开动作。
    /// S9/S10 生产入口已由 `interception` 配置节提供（默认关闭），本入口仍用于
    /// 自动授权之外的场景与测试注入。
    ///
    /// **风险与门控**：强推到 S9/S10 会让状态机在 `enable_control=true` 装配下
    /// 经命令窄接口发出**捕网触发命令（动作不可逆）**。因此本函数要求构造配置
    /// `MissionStateMachineConfig::test_hooks_enabled=true`；默认 false（生产装配
    /// 语义：`DroneApplication` 不置位）时**直接拒绝并记 ERROR，不产生任何迁移**。
    /// 线程语义：后台工作线程运行时，迁移会自动投递到决策线程执行并同步等待完成
    /// （保留"返回即已生效"的同步语义，同时避免测试线程与决策线程并发访问状态机）。
    void ForceStateForTest(common::MissionState state);

    /// **SITL 专用钩子**：预置一份「已接受」的任务分配（等价于 S2 收到 65014
    /// 并接受后的状态），用于验证依赖 `accepted_assignment_` 的下游链路
    /// （最典型是中止时补发的 65015 aborted）。
    ///
    /// 机载 SITL 工具的起飞由工具直接驱动 PX4，不经过 S2 的分配入口；没有本钩子
    /// 就无法在仿真里覆盖「65014 已接受 + 65020 主动返航 → 65015 回执」这条组合。
    ///
    /// **风险与门控**：与 `ForceStateForTest` 同样要求
    /// `MissionStateMachineConfig::test_hooks_enabled=true`（生产装配不置位），
    /// 否则记 ERROR 并拒绝，不改变任何状态。
    /// 线程语义：后台工作线程运行时，预置动作同样在决策线程上同步执行。
    void SeedAcceptedAssignmentForTest(const common::MissionAssignment& assignment);

    /// 可注入单调时钟源（仅测试入口使用；返回单调递增毫秒，未注入时走 steady_clock）。
    using ClockSource = std::function<uint64_t()>;

    /// 注入单调时钟（Start/StartManualForTest 前调用；要求 `test_hooks_enabled=true`）。
    void SetClockForTest(ClockSource clock);

    /// 无线程单步测试启动：完成与 Start() 完全一致的订阅、围栏加载、架次复位与
    /// BOOT→SELF_CHECK 初始化，但不启动后台工作线程，供 `StepOnceForTest` 按虚拟
    /// 时钟以 0ms 驱动整机状态机。要求 `test_hooks_enabled=true`。
    bool StartManualForTest(uint64_t initial_now_ms);

    /// 在无线程单步模式下推进一拍（DrainInputs + Evaluate），虚拟时钟同步置为 now_ms。
    /// 要求 `test_hooks_enabled=true` 且已调用 `StartManualForTest`。
    void StepOnceForTest(uint64_t now_ms);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

/// 骨架占位实现：生命周期完整，业务方法返回默认值。
class MissionStateMachineStub final : public IMissionStateMachine {
public:
    MissionStateMachineStub();
    ~MissionStateMachineStub() override;

    MissionStateMachineStub(const MissionStateMachineStub&) = delete;
    MissionStateMachineStub& operator=(const MissionStateMachineStub&) = delete;

    bool Start() override;
    void Stop() override;
    bool IsRunning() const override;

    void SetInputs(common::Topic<common::GroundStationTarget>& ground_target,
                   common::Topic<common::FlightStateSnapshot>& flight,
                   common::Topic<common::HealthStatus>& health) override;
    void SetEstimationInputs(
        common::Topic<common::TargetState>& estimated,
        common::Topic<common::VisualTargetStatus>& visual_status,
        common::Topic<common::StereoTargetDistance>& distance) override;
    void SetCommandSender(communication::IPx4CommandSender* sender) override;
    void SetAssignmentInput(
        common::Topic<common::MissionAssignment>& assignment) override;
    void SetEstimationDiagnostics(
        const perception::ITargetEstimator* estimator) override;
    void SetFenceInput(common::Topic<common::FenceZone>& zone) override;
    void SetMissionCommandInput(
        common::Topic<common::MissionCommand>& command) override;

    common::Topic<common::ControlIntent>& IntentOutput() override;
    common::Topic<common::MissionStatus>& StatusOutput() override;
    common::Topic<common::MissionAssignmentAck>& AssignmentAckOutput() override;
    common::Topic<common::FenceStatus>& FenceStatusOutput() override;
    common::Topic<common::FenceZone>& FenceZoneReportOutput() override;
    common::Topic<common::MissionCommandAck>& MissionCommandAckOutput() override;

    common::MissionState CurrentState() const override;
    uint64_t TransitionCount() const override;
    uint64_t ErrorCount() const override;

private:
    bool running_ = false;
    common::MissionState state_ = common::MissionState::kBoot;
    uint64_t transition_count_ = 0;
    uint64_t error_count_ = 0;
    common::Topic<common::ControlIntent> intent_output_;
    common::Topic<common::MissionStatus> status_output_;
    common::Topic<common::FenceStatus> fence_status_output_;
    common::Topic<common::FenceZone> fence_zone_report_output_;
    common::Topic<common::MissionCommandAck> mission_command_ack_output_;
    common::Topic<common::MissionAssignmentAck> assignment_ack_output_;
};

}  // namespace drone::state_machine
