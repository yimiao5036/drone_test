/**
 * @file flight_controller.cpp
 * @brief IFlightController 骨架占位实现 + FlightController 正式实现
 *
 * 骨架期仅保证生命周期可运行与装配验证；业务逻辑（控制意图 → PX4
 * 设定值转换、控制算法）在实现期接入。
 *
 * FlightController（阶段四控制接入 Task 3~6）：固定周期线程消费
 * ControlIntent，门禁链（有限性/超龄/控制权）通过后经限幅流水线
 * （速度幅值钳制 → slew 加速度限幅）与无扰衔接发布 Px4Setpoint。
 * 控制权三态（Task 5）：每拍核验 PX4 快照（connected+armed+Offboard 6/0）
 * 与状态机显式请求位（reason_code bit31）；失效立即停发（valid=false）
 * 转 IDLE；意图超龄转 COAST 刹车保持，coast_timeout 超时转 IDLE 停发；
 * 位置式意图经 Home 相对围栏钳制。
 * 自动起飞预授权（Task 6，spec §8）：IDLE 下收到未超龄的 kTakeoff 意图
 * （bit31）且 PX4 地面/未解锁/local/attitude/home 条件满足时进入 kBootstrap，
 * 每拍发布起飞原点位置保持流；armed+Offboard(6/0) 后转 ACTIVE；条件失效/
 * 意图撤销/超过 bootstrap_timeout 只回 IDLE 停流，绝不进入 COAST。
 */
#include "control/flight_controller.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include <spdlog/spdlog.h>

#include "communication/px4_link.h"
#include "config/config.h"
#include "control/fence_geometry.h"
#include "control/rate_limiter.h"
#include "control/staleness_checker.h"

namespace drone::control {
namespace {

using Clock = std::chrono::steady_clock;

/// 已定义控制来源上限（common::ControlIntent::control_source 注释：
/// 0=位置 1=视觉 2=安全 3=遥控器 4=PX4 保护）；超出按安全语义降级。
constexpr uint8_t kMaxDefinedControlSource = 4;

/// PX4 1.17.0 模式编码：Offboard = custom main mode 6 / sub mode 0；
/// AUTO.LOITER(HOLD) = custom main mode 4 / sub mode 3（空中 Offboard 恢复唯一准入态）。
constexpr uint8_t kPx4MainModeAuto = 4;
constexpr uint8_t kPx4SubModeAutoLoiter = 3;
constexpr uint8_t kPx4MainModeOffboard = 6;
constexpr uint8_t kPx4SubModeOffboard = 0;

/// 控制权状态名（日志用）。
const char* AuthorityName(ControlAuthority authority) {
    switch (authority) {
        case ControlAuthority::kIdle:
            return "IDLE";
        case ControlAuthority::kBootstrap:
            return "BOOTSTRAP";
        case ControlAuthority::kActive:
            return "ACTIVE";
        case ControlAuthority::kCoast:
            return "COAST";
    }
    return "UNKNOWN";
}

/// 返回当前进程单调时钟毫秒，用于超龄判定与输出时间戳。
uint64_t MonotonicMs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now().time_since_epoch())
            .count());
}

/// 拒绝/异常日志节流规则：第1次与每满100次打印一次，避免周期线程刷屏。
bool ShouldLogThrottled(uint64_t count) {
    return count == 1 || count % 100 == 0;
}

/// 位置引导点"机身超前后前移"的死区（m，冻结值不进配置）：
/// 只吸收 PX4 惯性滞后造成的真实领先，避免位置噪声让引导点逐拍抖动。
constexpr double kGuideCatchUpDeadbandM = 0.05;
/// 引导点剩余段最短长度（m）：段太短时几乎已贴目标，前移无意义且会放大除法误差。
constexpr double kGuideCatchUpMinSpanM = 0.10;
/// 局部坐标系单拍跳变重锚定阈值（2026-12-23 分层架构修复）：
/// 当 PX4 EKF2 发生高度/水平重置导致 `LOCAL_POSITION_NED` 单拍大幅跳变时，
/// 控制器立即重锚定引导点并抑制重置前旧基准意图与前馈，避免旧坐标把飞机下压砸地。
constexpr double kLocalPosJumpZThresholdM = 2.0;
constexpr double kLocalPosJumpXyThresholdM = 3.0;
constexpr double kLocalPosJumpMarginM = 0.5;
constexpr double kLocalPosJumpMaxVzMps = 6.0;
constexpr double kLocalPosJumpMaxVxyMps = 15.0;

/// 意图字段有限性检查：数值通道全部 std::isfinite，NaN/Inf 直接拒绝。
/// 注意：位置前馈字段刻意不在此检查——前馈是可选增强项，坏值应在
/// PublishPosition 中逐轴丢弃并继续发布位置，不能让整条位置意图被拒。
bool IsFiniteIntent(const common::ControlIntent& intent) {
    return std::isfinite(intent.target_x) && std::isfinite(intent.target_y) &&
           std::isfinite(intent.target_z) && std::isfinite(intent.yaw_deg) &&
           std::isfinite(intent.yaw_rate_dps) &&
           std::isfinite(intent.max_speed_mps);
}

}  // namespace

// 数据流：ControlIntent Topic → 控制算法 → Px4Setpoint Topic。
// Stub 仅暴露生命周期与主题接口，用于装配验证；真实控制算法在实现期接入。

FlightControllerStub::FlightControllerStub() {
    SPDLOG_INFO("飞行控制器部件骨架创建");
}

FlightControllerStub::~FlightControllerStub() {
    SPDLOG_INFO("飞行控制器部件骨架销毁");
}

// 启动：骨架无真实后端，仅置位运行标志（幂等语义由调用方 Start 前置判断保证）。
bool FlightControllerStub::Start() {
    running_ = true;
    SPDLOG_INFO("飞行控制器部件骨架启动");
    return true;
}

// 停止：幂等，仅在已启动时置位，未启动直接返回。
void FlightControllerStub::Stop() {
    if (!running_) {
        return;
    }
    running_ = false;
    SPDLOG_INFO("飞行控制器部件骨架停止");
}

bool FlightControllerStub::IsRunning() const {
    return running_;
}

// 骨架期忽略输入绑定；实现期保存订阅并启动控制周期。
void FlightControllerStub::SetInput(common::Topic<common::ControlIntent>& /*intent*/) {
}

// 骨架期无围栏钳制：忽略多边形来源注入。
void FlightControllerStub::SetFencePolygonSource(
    const common::IFencePolygonSource* /*source*/) {
}

common::Topic<common::Px4Setpoint>& FlightControllerStub::SetpointOutput() {
    return setpoint_output_;
}

uint64_t FlightControllerStub::SetpointCount() const {
    return setpoint_count_;
}

uint64_t FlightControllerStub::ErrorCount() const {
    return error_count_;
}

// =============================================================================
// FlightController —— 正式实现（骨架阶段）
//
// 线程模型：单周期线程按 config.period 执行 Tick()；意图经 Topic 有界订阅
// 队列传入，Tick 开头排干只留最新。诊断计数用原子量，跨线程只读安全。
// 日志纪律：控制周期热路径不打日志；拒绝事件节流（第1次与每满100次）。
// =============================================================================

class FlightController::Impl {
public:
    explicit Impl(const config::FlightControllerConfig& config) : config_(config) {
        // 配置在 LoadAppConfig 加载期已 Validate() 校验（fail-fast）；
        // 此处不调用 drone::config::Validate()（避免 drone_control_core →
        // drone_config 链接依赖反转），但对周期做本地防御：period<=0 会让
        // Run() 的 sleep_until 立即返回、周期线程退化为忙等空转。
        if (config_.period.count() <= 0) {
            throw std::invalid_argument("controller.period_ms 必须为正");
        }
        // bootstrap 超时是防卡死兜底：非正值会让原点保持流永不超时。
        if (config_.bootstrap_timeout.count() <= 0) {
            throw std::invalid_argument("controller.bootstrap_timeout_ms 必须为正");
        }
    }

    ~Impl() { Stop(); }

    bool Start() {
        bool expected = false;
        if (!running_.compare_exchange_strong(expected, true)) {
            return true;  // 幂等：已启动直接成功
        }
        // 新线程首拍重新按标称 period 保守起步，不继承上次停止前的 tick 基准
        // （重启时 now_ms 可能已过去很久，按实测会直接落到上限）。
        tick_clock_initialized_ = false;
        last_tick_ms_ = 0;
        tick_dt_s_ = 0.0;
        worker_ = std::thread([this] { Run(); });
        SPDLOG_INFO("飞行控制器启动: period={}ms intent_timeout={}ms coast_timeout={}ms "
                    "bootstrap_timeout={}ms feedforward={} speed_cap={:.2f} "
                    "ff_cap={:.2f} guide={:.2f} vz_guide={:.2f}m/s",
                    config_.period.count(), config_.intent_timeout.count(),
                    config_.coast_timeout.count(),
                    config_.bootstrap_timeout.count(),
                    config_.enable_position_velocity_feedforward ? "on" : "off",
                    config_.max_speed_mps, config_.max_feedforward_mps,
                    config_.position_guide_speed_mps,
                    config_.position_guide_vz_mps);
        return true;
    }

    void Stop() {
        if (!running_.exchange(false)) {
            return;  // 幂等：未启动直接返回
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        SPDLOG_INFO("飞行控制器停止: setpoint_count={} rejected_intent_count={}",
                    setpoint_count_.load(), rejected_intent_count_.load());
    }

    bool IsRunning() const { return running_.load(); }

    void SetInput(common::Topic<common::ControlIntent>& intent) {
        // 队列有界、优先最新：周期线程排干时只保留最后一条意图。
        intent_subscription_ = intent.Subscribe(kIntentQueueCapacity);
    }

    common::Topic<common::Px4Setpoint>& SetpointOutput() { return setpoint_output_; }

    uint64_t SetpointCount() const { return setpoint_count_.load(); }
    uint64_t ErrorCount() const { return error_count_.load(); }
    uint64_t RejectedIntentCount() const { return rejected_intent_count_.load(); }
    uint64_t ClampedCount() const { return clamped_count_.load(); }

    uint64_t FenceClampedCount() const { return fence_clamped_count_.load(); }
    uint64_t FeedforwardDroppedCount() const {
        return feedforward_dropped_count_.load();
    }
    uint64_t LocalPositionJumpReanchorCount() const {
        return local_pos_jump_reanchor_count_.load();
    }

    ControlAuthority Authority() const {
        return authority_.load(std::memory_order_acquire);
    }

    void SetPx4LinkSource(const communication::IPx4Link* link) {
        // 控制权门禁与 Home 围栏的只读快照源；只允许装配期（Start 前）注入。
        px4_link_ = link;
    }

    /// 注入多边形围栏只读来源（状态机实现）。原子指针：决策线程写、控制
    /// 周期线程读；只在装配期（Start 前）注入一次，运行期不再改。
    void SetFencePolygonSource(const common::IFencePolygonSource* source) {
        fence_source_.store(source, std::memory_order_release);
    }

    /// 测试入口：强制控制权状态。授权链每拍重估，门禁不通时下一拍即撤到
    /// IDLE——单测维持 ACTIVE 须配合 MockPx4Link 快照与意图请求位。
    void TestForceAuthority(ControlAuthority authority) {
        authority_.store(authority, std::memory_order_release);
    }

    /// 测试入口：以指定时间戳同步执行一拍。须在未 Start 状态调用；
    /// 运行时守卫：Start 后调用与周期线程并发访问 Tick 内部无锁状态，
    /// 直接忽略并节流 WARN。
    void TestTick(uint64_t now_ms) {
        if (running_.load(std::memory_order_acquire)) {
            const uint64_t count = ++error_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("飞行控制器 TestTick 在运行状态被调用，已忽略（须先 Stop） 累计={}",
                            count);
            }
            return;
        }
        Tick(now_ms);
    }

private:
    /// 意图订阅队列容量：周期消费，4 条足够吸收突发，溢出丢旧保新。
    static constexpr std::size_t kIntentQueueCapacity = 4;
    /// 实测 tick 间隔上限（秒）：异常停摆时防止 slew/位置引导一次推进过大；
    /// 正常调度下 33ms 周期远低于该上限。
    static constexpr double kMaxMeasuredDtS = 0.2;

    /// 实测/保守 tick 间隔（秒）：首拍取标称 period（now=0 时 0），时钟回退或
    /// 同拍为 0（冻结输出），正常间隔按 now_ms 实测并钳制到 kMaxMeasuredDtS。
    double UpdateMeasuredTickDtSeconds(uint64_t now_ms) {
        const double nominal_s =
            static_cast<double>(config_.period.count()) / 1000.0;
        if (!tick_clock_initialized_) {
            tick_clock_initialized_ = true;
            last_tick_ms_ = now_ms;
            return now_ms == 0 ? 0.0 : std::min(nominal_s, kMaxMeasuredDtS);
        }
        if (now_ms <= last_tick_ms_) {
            last_tick_ms_ = now_ms;
            return 0.0;  // 时钟回退/同拍：冻结输出，下一拍按回退后基准恢复
        }
        const double measured_s =
            static_cast<double>(now_ms - last_tick_ms_) / 1000.0;
        last_tick_ms_ = now_ms;
        return std::min(measured_s, kMaxMeasuredDtS);
    }

    /// 固定周期线程：每 period 执行一次 Tick()。
    void Run() {
        auto next = Clock::now();
        while (running_.load(std::memory_order_acquire)) {
            next += config_.period;
            Tick(MonotonicMs());
            // Tick 超时停摆后钳制下一拍起点：不连发补偿拍（追赶无意义，
            // 上游意图只留最新，限幅器以固定 dt 推进）。
            if (next < Clock::now()) {
                next = Clock::now();
            }
            std::this_thread::sleep_until(next);
        }
    }

    void Tick(uint64_t now_ms) {
        // 本拍 slew/位置引导的 dt 取实测 tick 间隔：首拍按标称 period 保守起步，
        // 时钟回退或同拍为 0（冻结输出），异常停摆钳制到 kMaxMeasuredDtS。
        tick_dt_s_ = UpdateMeasuredTickDtSeconds(now_ms);
        // 1) 排干意图队列，只留最新（入口门禁在排干时执行，拒绝即计数；
        //    最新通过门禁的意图同步刷新"状态机显式请求"锁存）
        DrainIntents(now_ms);
        // 2) 自动起飞预授权（Task 6，spec §8）：先于常规授权门禁处理。
        //    kTakeoff 意图由状态机 S3/S4 每拍重发；bootstrap 失败只回 IDLE，
        //    不得走 COAST（COAST 是已获授权后的意图超龄刹车语义）。
        ResetBootstrapAttempt(now_ms);
        const ControlAuthority authority =
            authority_.load(std::memory_order_acquire);
        if (authority == ControlAuthority::kBootstrap) {
            HandleBootstrapTick(now_ms);
            return;
        }
        if (authority == ControlAuthority::kIdle &&
            BootstrapEntryGateOpen(now_ms)) {
            EnterBootstrap(now_ms);
            PublishBootstrapHold(now_ms);  // 进入当拍即建立合法流，不留空档
            return;                        // 本拍不走 ACTIVE 门禁
        }
        // 3) 控制权门禁：PX4 快照（connected+armed+Offboard 6/0）+
        //    状态机显式请求位，每拍核验（非一次性）
        const bool gate = AuthorityGateOpen();
        switch (authority) {
            case ControlAuthority::kIdle:
                // IDLE→ACTIVE 须授权链全通且持有新鲜请求位意图：请求锁存
                // 不随时间过期，陈旧请求不得事后激活授权（评审 fix round 2）。
                if (!gate || !FreshIntentAvailable(now_ms)) {
                    return;  // IDLE 停发：不发布任何 setpoint
                }
                TransitionTo(ControlAuthority::kActive, "授权链全通");
                break;
            case ControlAuthority::kBootstrap:
                return;  // 已在上方分流处理（防御，不可达）
            case ControlAuthority::kActive:
                if (!gate) {
                    // 控制权失效（心跳断/非 Offboard/未 armed/请求撤销）：
                    // 立即停发并转 IDLE——离开即撤，不做迟滞（模式抖动不抖动）
                    TransitionTo(ControlAuthority::kIdle, "授权链断开");
                    PublishInvalidStop(now_ms);
                    return;
                }
                break;
            case ControlAuthority::kCoast:
                if (!gate) {
                    TransitionTo(ControlAuthority::kIdle, "COAST 中授权链断开");
                    PublishInvalidStop(now_ms);
                    return;
                }
                if (static_cast<int64_t>(now_ms) -
                        static_cast<int64_t>(coast_since_ms_) >
                    config_.coast_timeout.count()) {
                    TransitionTo(ControlAuthority::kIdle, "COAST 超时");
                    PublishInvalidStop(now_ms);
                    return;
                }
                if (!FreshIntentAvailable(now_ms)) {
                    PublishBrake(now_ms);  // COAST 刹车保持
                    return;
                }
                TransitionTo(ControlAuthority::kActive, "意图恢复");
                break;
        }
        // ACTIVE 路径：意图缺失或持有期超龄 → 转 COAST 刹车保持
        if (!latest_intent_.has_value()) {
            EnterCoast(now_ms, "无意图");
            PublishBrake(now_ms);
            return;
        }
        // ① 持有期再超龄（意图在消费间隔内过期）→ 拒绝并转 COAST 刹车。
        //    转入 COAST 后走 kCoast 分支不再经过此处，拒绝计数仅本拍 +1。
        if (IntentStale(*latest_intent_, now_ms)) {
            RejectIntent("意图持有期超龄");
            EnterCoast(now_ms, "意图持有期超龄");
            PublishBrake(now_ms);
            return;
        }
        PublishFromIntent(*latest_intent_, now_ms);
    }

    /// 授权链（本控制器侧部分）：快照源已注入 + PX4 connected+armed+
    /// Offboard(6/0) + 状态机显式请求位。门禁判据只取 LatestState() 快照的
    /// connected 字段（断开方向有滞后窗口：链路侧先清原子标志后发布快照，
    /// 不得与 IsConnected() 交叉推理）。
    bool AuthorityGateOpen() const {
        if (px4_link_ == nullptr) {
            return false;  // 未注入（影子模式/未装配）：永不授权
        }
        const auto state = px4_link_->LatestState();
        const bool offboard = state.connected && state.armed &&
                              state.flight_mode == kPx4MainModeOffboard &&
                              state.flight_sub_mode == kPx4SubModeOffboard;
        return offboard && state_machine_requested_;
    }

    // ---- 自动起飞预授权（Task 6，spec §8） ----

    /// 判断是否为"空中 Offboard 恢复预授权"意图：
    /// 仅 kPositionGuide 且同时置位 bit31(RequestControl) + bit30(OffboardReentry)。
    static bool IsOffboardReentryIntent(const common::ControlIntent& intent) {
        return intent.type == common::ControlIntentType::kPositionGuide &&
               (intent.reason_code &
                common::kControlIntentReasonRequestControl) != 0 &&
               (intent.reason_code &
                common::kControlIntentReasonOffboardReentry) != 0;
    }

    /// 起飞/恢复请求窗口复位：IDLE 下最新意图已不是新鲜的 kTakeoff 或空中恢复意图
    /// → 清零窗口起点，下一轮请求重新计时。
    void ResetBootstrapAttempt(uint64_t now_ms) {
        if (authority_.load(std::memory_order_acquire) !=
            ControlAuthority::kIdle) {
            return;
        }
        if (bootstrap_started_ms_ != 0 &&
            (!latest_intent_.has_value() ||
             (latest_intent_->type != common::ControlIntentType::kTakeoff &&
              !IsOffboardReentryIntent(*latest_intent_)) ||
             IntentStale(*latest_intent_, now_ms))) {
            bootstrap_started_ms_ = 0;
            bootstrap_airborne_ = false;
        }
    }

    /// bootstrap 超时兜底：以本轮起飞请求首次进入 kBootstrap 的时刻为起点；
    /// 时钟回退用有符号差值（差值为负不判超时）。
    bool BootstrapTimedOut(uint64_t now_ms) const {
        return bootstrap_started_ms_ != 0 &&
               static_cast<int64_t>(now_ms) -
                       static_cast<int64_t>(bootstrap_started_ms_) >
                   config_.bootstrap_timeout.count();
    }

    /// bootstrap 进入门禁（spec §8.2 + 2026-12-10 空中 HOLD→Offboard 自愈返航）：
    /// - 地面起飞路径：kTakeoff + bit31 + !armed + landed + 本地位置/姿态/Home 有效；
    /// - 空中恢复路径：kPositionGuide + bit31|bit30 + armed + 飞控正处于 AUTO.LOITER(4/3)
    ///   + 本地位置/姿态有效（绝不从任何手动接管模式抢控）。
    bool BootstrapEntryGateOpen(uint64_t now_ms) const {
        if (px4_link_ == nullptr) {
            return false;  // 影子运行/未装配：永无 bootstrap 流
        }
        if (!latest_intent_.has_value()) {
            return false;
        }
        const auto& intent = *latest_intent_;
        if ((intent.reason_code & common::kControlIntentReasonRequestControl) ==
            0) {
            return false;
        }
        if (IntentStale(intent, now_ms)) {
            return false;
        }
        if (BootstrapTimedOut(now_ms)) {
            return false;  // 同一轮请求只给一个兜底窗口
        }
        const auto state = px4_link_->LatestState();
        if (IsOffboardReentryIntent(intent)) {
            const bool in_hold =
                state.flight_mode == kPx4MainModeAuto &&
                state.flight_sub_mode == kPx4SubModeAutoLoiter;
            return state.connected && state.armed && in_hold &&
                   state.local_position_valid && state.attitude_valid;
        }
        if (intent.type != common::ControlIntentType::kTakeoff) {
            return false;
        }
        return state.connected && state.landed_state_valid && state.landed &&
               !state.armed && state.local_position_valid &&
               state.attitude_valid && state.home_valid;
    }

    /// 进入 kBootstrap：记录保持点（最新意图 target，局部 NED）与航向；
    /// 窗口起点只在首次进入时记录（失败重试不续期）。
    void EnterBootstrap(uint64_t now_ms) {
        const auto& intent = *latest_intent_;
        bootstrap_airborne_ = IsOffboardReentryIntent(intent);
        bootstrap_origin_x_ = intent.target_x;
        bootstrap_origin_y_ = intent.target_y;
        bootstrap_origin_z_ = intent.target_z;
        bootstrap_origin_yaw_valid_ = intent.yaw_valid;
        bootstrap_origin_yaw_deg_ = intent.yaw_deg;
        if (bootstrap_started_ms_ == 0) {
            bootstrap_started_ms_ = now_ms;
        }
        TransitionTo(ControlAuthority::kBootstrap,
                     bootstrap_airborne_ ? "空中恢复 Offboard 预授权门禁全通"
                                         : "起飞预授权门禁全通");
    }

    /// kBootstrap 每拍处理：失败收口优先（只回 IDLE，不进入 COAST）；
    /// armed+Offboard(6/0) 转 ACTIVE，但本拍仍发布原点保持，避免空档。
    void HandleBootstrapTick(uint64_t now_ms) {
        if (const char* reason = BootstrapFailureReason(now_ms)) {
            bootstrap_airborne_ = false;
            TransitionTo(ControlAuthority::kIdle, reason);
            PublishInvalidStop(now_ms);
            return;
        }
        const auto state = px4_link_->LatestState();
        const bool armed_offboard =
            state.connected && state.armed &&
            state.flight_mode == kPx4MainModeOffboard &&
            state.flight_sub_mode == kPx4SubModeOffboard;
        if (armed_offboard) {
            // 移交 ACTIVE：本拍继续发布原点保持（valid=true），下一拍起走
            // ACTIVE 门禁与正常发布路径。
            bootstrap_airborne_ = false;
            TransitionTo(ControlAuthority::kActive,
                         "armed+Offboard，bootstrap 完成");
        }
        PublishBootstrapHold(now_ms);
    }

    /// kBootstrap 保持条件核验：返回失效原因串，全部满足返回 nullptr。
    const char* BootstrapFailureReason(uint64_t now_ms) const {
        if (px4_link_ == nullptr) {
            return "PX4 快照源缺失";
        }
        if (!latest_intent_.has_value()) {
            return bootstrap_airborne_ ? "空中恢复意图缺失" : "起飞意图缺失";
        }
        const auto& intent = *latest_intent_;
        if ((intent.reason_code & common::kControlIntentReasonRequestControl) ==
            0) {
            return "状态机撤销控制权请求";
        }
        if (IntentStale(intent, now_ms)) {
            return bootstrap_airborne_ ? "空中恢复意图超龄" : "起飞意图超龄";
        }
        if (BootstrapTimedOut(now_ms)) {
            return "bootstrap 超时";
        }
        const auto state = px4_link_->LatestState();
        if (!state.connected) {
            return "PX4 链路断开";
        }
        if (bootstrap_airborne_) {
            if (!IsOffboardReentryIntent(intent)) {
                return "意图不再是空中 Offboard 恢复请求";
            }
            if (!state.armed) {
                return "空中恢复期间已上锁";
            }
            const bool in_hold =
                state.flight_mode == kPx4MainModeAuto &&
                state.flight_sub_mode == kPx4SubModeAutoLoiter;
            const bool in_offboard =
                state.flight_mode == kPx4MainModeOffboard &&
                state.flight_sub_mode == kPx4SubModeOffboard;
            if (!in_hold && !in_offboard) {
                return "空中恢复期间飞控离开 HOLD/Offboard（可能人工接管）";
            }
            if (!state.local_position_valid) {
                return "本地位置无效";
            }
            if (!state.attitude_valid) {
                return "姿态无效";
            }
            return nullptr;
        }
        if (intent.type != common::ControlIntentType::kTakeoff) {
            return "意图类型不再是 kTakeoff";
        }
        if (state.armed) {
            const bool offboard =
                state.flight_mode == kPx4MainModeOffboard &&
                state.flight_sub_mode == kPx4SubModeOffboard;
            return offboard ? nullptr : "已 armed 但未进入 Offboard";
        }
        if (!state.landed_state_valid || !state.landed) {
            return "落地状态失效";
        }
        if (!state.local_position_valid) {
            return "本地位置无效";
        }
        if (!state.attitude_valid) {
            return "姿态无效";
        }
        if (!state.home_valid) {
            return "Home 无效";
        }
        return nullptr;
    }

    /// 发布原点保持设定值（kBootstrap 每拍）：位置式、valid=true、坐标
    /// frame_id 由 Publish 统一填 3（局部 NED），不带速度前馈；航向保持
    /// 进入 bootstrap 时的意图航向（显式 yaw_valid 可表达正北 0°；兼容旧
    /// 约定 yaw_deg!=0 即指定航向）。
    void PublishBootstrapHold(uint64_t now_ms) {
        common::Px4Setpoint setpoint;
        setpoint.type = common::SetpointType::kPosition;
        setpoint.x = bootstrap_origin_x_;
        setpoint.y = bootstrap_origin_y_;
        setpoint.z = bootstrap_origin_z_;
        setpoint.use_yaw =
            bootstrap_origin_yaw_valid_ || bootstrap_origin_yaw_deg_ != 0.f;
        setpoint.yaw_deg = bootstrap_origin_yaw_deg_;
        setpoint.valid = true;
        last_source_ = 0;  // 位置链，与状态机起飞/空中恢复保持一致
        last_type_ = bootstrap_airborne_
                         ? common::ControlIntentType::kPositionGuide
                         : common::ControlIntentType::kTakeoff;
        last_output_ = setpoint;
        Publish(std::move(setpoint), now_ms);
    }

    /// 控制权迁移：WARN 级状态变化日志；进入 IDLE 时清零"状态机显式请求"
    /// 锁存——回 ACTIVE 必须重新满足授权链（含显式请求），防模式抖动抖动。
    void TransitionTo(ControlAuthority next, const char* reason) {
        const ControlAuthority previous =
            authority_.load(std::memory_order_acquire);
        if (previous == next) {
            return;
        }
        authority_.store(next, std::memory_order_release);
        if (next == ControlAuthority::kIdle) {
            state_machine_requested_ = false;
            prev_local_pos_valid_ = false;
            prev_local_pos_time_ms_ = 0;
            ekf_jump_hold_active_ = false;
        }
        SPDLOG_WARN("飞行控制器控制权迁移: {} -> {} ({})", AuthorityName(previous),
                    AuthorityName(next), reason);
    }

    /// 意图超龄判定（valid_until 截止 + receive_time 年龄超 intent_timeout）。
    bool IntentStale(const common::ControlIntent& intent, uint64_t now_ms) const {
        return now_ms >= intent.valid_until_ms ||
               StalenessChecker::IsStale(
                   static_cast<int64_t>(intent.header.receive_time_ms),
                   static_cast<int64_t>(now_ms), config_.intent_timeout.count());
    }

    /// COAST 恢复判据：存在未超龄意图。
    bool FreshIntentAvailable(uint64_t now_ms) const {
        return latest_intent_.has_value() && !IntentStale(*latest_intent_, now_ms);
    }

    /// 进入 COAST：记录刹车保持起点（重复进入不刷新计时——超时以首次进入为准）。
    void EnterCoast(uint64_t now_ms, const char* reason) {
        if (authority_.load(std::memory_order_acquire) !=
            ControlAuthority::kCoast) {
            coast_since_ms_ = now_ms;
        }
        TransitionTo(ControlAuthority::kCoast, reason);
    }

    /// 排干意图队列，只保留通过入口门禁的最新一条。
    void DrainIntents(uint64_t now_ms) {
        while (auto message = intent_subscription_.TryTake()) {
            common::ControlIntent intent = **message;
            // 控制器是意图的接收边界：上游未打戳时补 receive_time_ms，
            // 保证超龄判定有可信取样时间。
            if (intent.header.receive_time_ms == 0) {
                intent.header.receive_time_ms = now_ms;
            }
            // ③ 有限性（NaN/Inf 意图字段直接拒绝）
            if (!IsFiniteIntent(intent)) {
                RejectIntent("意图字段非有限(NaN/Inf)");
                continue;
            }
            // ① 超龄（含到达即超龄）
            if (now_ms >= intent.valid_until_ms ||
                StalenessChecker::IsStale(
                    static_cast<int64_t>(intent.header.receive_time_ms),
                    static_cast<int64_t>(now_ms), config_.intent_timeout.count())) {
                RejectIntent("意图超龄");
                continue;
            }
            // 状态机显式请求锁存：跟随最新通过入口门禁的意图（约定：
            // reason_code bit31，见 common::kControlIntentReasonRequestControl；
            // 被拒绝的意图不刷新锁存）。
            state_machine_requested_ =
                (intent.reason_code & common::kControlIntentReasonRequestControl) !=
                0;
            latest_intent_ = std::move(intent);
        }
    }

    /// 拒绝计数 + 节流日志（第1次与每满100次）。
    void RejectIntent(const char* reason) {
        const uint64_t count = ++rejected_intent_count_;
        if (ShouldLogThrottled(count)) {
            SPDLOG_WARN("飞行控制器拒绝意图({}): 累计={}", reason, count);
        }
    }

    /// ACTIVE 态下的判丢/悬停刹车意图（如 S7 短期 LOST）：
    /// - 上一拍为速度式输出时，按 max_accel_mps2 经 slew 平滑减速至 0，避免高速追击
    ///   瞬态丢目标时单拍硬跳零引发剧烈抬头与超限加速度（2026-12-07 SITL G3 实测定位）；
    /// - 上一拍非速度式（位置/首拍）时直接输出零速并复位 slew。
    /// 注：COAST 意图超龄紧急兜底仍直接走 PublishBrake 立即归零。
    void PublishBrakeHover(const common::ControlIntent& intent, uint64_t now_ms) {
        const bool from_velocity =
            last_output_.type == common::SetpointType::kVelocity;
        if (!from_velocity) {
            last_source_ = intent.control_source;
            last_type_ = intent.type;
            PublishBrake(now_ms);
            return;
        }
        if (intent.control_source != last_source_ || intent.type != last_type_) {
            vx_slew_ = SlewRateLimiter(config_.max_accel_mps2, last_output_.x);
            vy_slew_ = SlewRateLimiter(config_.max_accel_mps2, last_output_.y);
            vz_slew_ = SlewRateLimiter(config_.max_accel_mps2, last_output_.z);
        }
        const double dt_s = tick_dt_s_;
        common::Px4Setpoint setpoint;
        setpoint.type = common::SetpointType::kVelocity;
        setpoint.x = static_cast<float>(vx_slew_.Limit(0.0, dt_s));
        setpoint.y = static_cast<float>(vy_slew_.Limit(0.0, dt_s));
        setpoint.z = static_cast<float>(vz_slew_.Limit(0.0, dt_s));
        setpoint.valid = true;
        guide_valid_ = false;  // 刹车后位置引导点失效，恢复时从实际位置起步
        last_source_ = intent.control_source;
        last_type_ = intent.type;
        last_output_ = setpoint;
        Publish(std::move(setpoint), now_ms);
    }

    /// 发布零速刹停设定值：速度三分量为 0、valid=true（用于 COAST 紧急刹车）。
    /// 刹车后 slew 状态归零，保证恢复跟踪后指令从零渐变
    /// （SlewRateLimiter::Reset 语义，S6 首条指令突变抑制）。
    void PublishBrake(uint64_t now_ms) {
        common::Px4Setpoint setpoint;
        setpoint.type = common::SetpointType::kVelocity;
        setpoint.x = 0.f;
        setpoint.y = 0.f;
        setpoint.z = 0.f;
        setpoint.valid = true;
        vx_slew_.Reset(0.0);
        vy_slew_.Reset(0.0);
        vz_slew_.Reset(0.0);
        guide_valid_ = false;  // 刹车后位置引导点失效，恢复时从实际位置起步
        ekf_jump_hold_active_ = false;
        last_output_ = setpoint;  // 零速也是速度式输出，供无扰衔接起点判定
        Publish(std::move(setpoint), now_ms);
    }

    /// 发布停发设定值：valid=false（Px4Link 收到后立即停止向 PX4 发送）。
    /// 用于控制权失效/COAST 超时转 IDLE。衔接状态归零：恢复授权后
    /// 速度式输出从 0 斜坡起步（last_output_ 非速度式 → 从 0 起步路径）。
    void PublishInvalidStop(uint64_t now_ms) {
        common::Px4Setpoint setpoint;
        setpoint.type = common::SetpointType::kNone;
        setpoint.valid = false;
        vx_slew_.Reset(0.0);
        vy_slew_.Reset(0.0);
        vz_slew_.Reset(0.0);
        guide_valid_ = false;  // 位置引导点失效：下次恢复从实际位置重新起步
        ekf_jump_hold_active_ = false;
        last_output_ = setpoint;
        Publish(std::move(setpoint), now_ms);
    }

    /// 限幅流水线入口：未知来源安全降级 → 按类型分发。
    void PublishFromIntent(const common::ControlIntent& intent, uint64_t now_ms) {
        // 未定义 control_source（>4）：节流 WARN + 按 kSafety(2) 语义降级——
        // 只允许刹停类意图生效，其余抑制输出（不崩溃不直通）。
        if (intent.control_source > kMaxDefinedControlSource) {
            const uint64_t count = ++error_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("飞行控制器收到未定义控制来源: source={} 按安全语义降级 累计={}",
                            intent.control_source, count);
            }
            if (intent.type != common::ControlIntentType::kBrakeHover) {
                return;
            }
        }
        switch (intent.type) {
            case common::ControlIntentType::kVelocityHeading:
                PublishVelocity(intent, now_ms);
                return;
            case common::ControlIntentType::kBrakeHover:
                PublishBrakeHover(intent, now_ms);
                return;
            case common::ControlIntentType::kPositionGuide:
            case common::ControlIntentType::kTakeoff:
                // ACTIVE 下的起飞意图与位置引导同语义：S3 用 kTakeoff 建立
                // bootstrap 流，S4 继续用 kTakeoff 逐拍抬高目标；控制器在
                // armed+Offboard 后按位置设定值发布，不能落入 unsupported。
                PublishPosition(intent, now_ms);
                return;
            default: {
                // 降落/返航/人工接管等类型暂不支持，拒绝计数。
                const uint64_t count = ++error_count_;
                if (ShouldLogThrottled(count)) {
                    SPDLOG_WARN("飞行控制器暂不支持的意图类型: type={} 累计={}",
                                static_cast<int>(intent.type), count);
                }
                return;
            }
        }
    }

    /// 速度上限取小：意图相位上限（>0 且有限）与控制器硬上限。
    /// 2026-11-02（P0-2）：相位策略由状态机下发（ControlIntent.max_speed_mps），
    /// 控制器只做执行与兜底；意图未填时保持历史上的“只受硬上限约束”语义。
    static double IntentSpeedCap(const common::ControlIntent& intent,
                                 double hard_cap) {
        const double requested = static_cast<double>(intent.max_speed_mps);
        if (!std::isfinite(requested) || requested <= 0.0) {
            return hard_cap;
        }
        return std::min(hard_cap, requested);
    }

    struct VelocityAltitudeWindow {
        bool valid = false;
        bool conflicting = false;
        bool has_ceiling = false;  ///< 有高度上限（限制 vz<0 上升）
        bool has_floor = false;    ///< 有高度下限（限制 vz>0 下降）
        double z_ceiling_min = 0.0;  ///< 局部 NED z 允许最小值（上限约束）
        double z_floor_max = 0.0;    ///< 局部 NED z 允许最大值（下限约束）
    };

    /// 速度模式独立高度安全窗（2026-12-24）：取相对起飞点兜底包线与配置区域
    /// 高度带中更严格者，均预留 margin。坐标统一为局部 NED z（向下为正）。
    VelocityAltitudeWindow ComputeVelocityAltitudeWindow(
        const common::FlightStateSnapshot& state) const {
        VelocityAltitudeWindow window;
        if (!config_.velocity_altitude_guard_enabled ||
            !state.local_position_valid) {
            return window;
        }
        const double margin = config_.velocity_altitude_margin_m;
        auto tighten_ceiling = [&](double z) {
            if (!window.has_ceiling || z > window.z_ceiling_min) {
                window.z_ceiling_min = z;
                window.has_ceiling = true;
            }
        };
        auto tighten_floor = [&](double z) {
            if (!window.has_floor || z < window.z_floor_max) {
                window.z_floor_max = z;
                window.has_floor = true;
            }
        };
        // 兜底：相对起飞点/Home 的独立速度模式高度带（即使无围栏也生效）。
        if (const auto base = common::RelativeAltitudeBaseZ(state);
            base.has_value()) {
            tighten_ceiling(*base -
                            config_.velocity_altitude_max_above_takeoff_m +
                            margin);
            tighten_floor(*base -
                          config_.velocity_altitude_min_above_takeoff_m -
                          margin);
        }
        // 配置区域高度带：只在其高度基准可用时收紧，绝不把无效基准当 0。
        const common::IFencePolygonSource* const fence_source =
            fence_source_.load(std::memory_order_acquire);
        const common::FencePolygonNed zone =
            fence_source != nullptr ? fence_source->LatestFencePolygon()
                                    : common::FencePolygonNed{};
        if (zone.valid()) {
            if (zone.altitude_reference == 0U) {
                if (state.ned_ref_valid) {
                    const double base_amsl =
                        static_cast<double>(state.ned_ref_alt_mm) * 1e-3;
                    if (zone.alt_max_m > 0.0) {
                        tighten_ceiling(base_amsl - zone.alt_max_m + margin);
                    }
                    if (zone.alt_min_m > 0.0) {
                        tighten_floor(base_amsl - zone.alt_min_m - margin);
                    }
                }
            } else if (const auto base = common::RelativeAltitudeBaseZ(state);
                       base.has_value()) {
                if (zone.alt_max_m > 0.0) {
                    tighten_ceiling(*base - zone.alt_max_m + margin);
                }
                if (zone.alt_min_m > 0.0) {
                    tighten_floor(*base - zone.alt_min_m - margin);
                }
            }
        }
        window.valid = window.has_ceiling || window.has_floor;
        if (window.has_ceiling && window.has_floor &&
            window.z_ceiling_min > window.z_floor_max) {
            // 兜底带与区域带相互冲突（配置异常）：不猜哪条正确，速度模式
            // 垂直指令直接归零，避免在矛盾约束下继续爬升/下降。
            window.conflicting = true;
        }
        return window;
    }

    /// 对期望速度/限幅后速度做运动学制动包线钳制（保守降额 + 响应延迟）：
    /// |v|·t_lag + v²/(2·a_eff) <= 到边界可用距离。
    /// 安全失效兜底：开启高度包线但无法获取有效局部位置时，垂直速度保守归零
    /// （禁止在 EKF 高度丢失瞬间盲爬/盲降）；有局部位置但缺少高度上限基准时
    /// 禁止继续向上爬升（vz < 0 归零）。
    double ApplyVelocityAltitudeLimit(
        double vz_ned_mps, const common::FlightStateSnapshot& state) const {
        if (!config_.velocity_altitude_guard_enabled) {
            return vz_ned_mps;
        }
        if (!state.local_position_valid) {
            return 0.0;
        }
        const VelocityAltitudeWindow window =
            ComputeVelocityAltitudeWindow(state);
        if (!window.valid) {
            // 有局部位置但缺少起飞/Home/围栏高度基准：保守禁止上升（vz<0 归零）。
            return std::max(0.0, vz_ned_mps);
        }
        if (window.conflicting) {
            return 0.0;
        }
        const double a_eff = std::max(
            1e-3, config_.max_accel_mps2 * config_.velocity_altitude_brake_fraction);
        const double t_lag = config_.velocity_altitude_response_lag_s;
        auto braking_speed = [&](double distance_m) {
            if (!(distance_m > 0.0)) {
                return 0.0;
            }
            const double lag_term = a_eff * t_lag;
            return std::max(
                0.0, -lag_term +
                         std::sqrt(lag_term * lag_term +
                                   2.0 * a_eff * distance_m));
        };
        const double up_allow_mps =
            window.has_ceiling
                ? braking_speed(static_cast<double>(state.local_z_m) -
                                window.z_ceiling_min)
                : std::numeric_limits<double>::infinity();
        const double down_allow_mps =
            window.has_floor
                ? braking_speed(window.z_floor_max -
                                static_cast<double>(state.local_z_m))
                : std::numeric_limits<double>::infinity();
        // NED 下 vz<0 为上升；分别限制上升与下降，不改变反方向权限。
        return Clamp(vz_ned_mps, -up_allow_mps, down_allow_mps);
    }

    /// 速度式限幅流水线（热路径零分配，限幅器为成员跨周期保持状态）：
    /// 速度幅值等比钳制 → 无扰衔接（来源/类型变化时斜坡起点=上一周期实际
    /// 输出）→ SlewRateLimiter 加速度限幅。
    void PublishVelocity(const common::ControlIntent& intent, uint64_t now_ms) {
        double vx = intent.target_x, vy = intent.target_y, vz = intent.target_z;
        const common::FlightStateSnapshot flight_state =
            px4_link_ != nullptr ? px4_link_->LatestState()
                                 : common::FlightStateSnapshot{};
        bool altitude_guard_clamped = false;
        // ① 速度幅值限幅（等比钳制，方向不变）。
        // 2026-11-02（P0-2）：速度上限 = min(控制器硬上限, 意图相位上限)。
        // 状态机按任务相位（S7 伺服 / S12 返航）填 max_speed_mps，控制器只执行；
        // 意图未填（0/非有限）时回退硬上限，保持历史语义。
        const double speed_cap = IntentSpeedCap(intent, config_.max_speed_mps);
        const double speed = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (speed > speed_cap) {
            const double scale = speed_cap / speed;
            vx *= scale;
            vy *= scale;
            vz *= scale;
            const uint64_t count = ++clamped_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN("飞行控制器速度幅值限幅: |v|={:.2f} > max={:.2f} 累计={}",
                            speed, speed_cap, count);
            }
        }
        // ①b 速度模式独立高度安全包线（2026-12-24）：对期望值先钳制，限幅后
        // 再在输出端复核并回写 slew 状态，防止运动学滞后/上游错误持续爬升。
        {
            const double guarded =
                ApplyVelocityAltitudeLimit(vz, flight_state);
            if (std::fabs(guarded - vz) > 1e-9) {
                vz = guarded;
                altitude_guard_clamped = true;
            }
        }
        // ② 无扰衔接：来源/类型变化时斜坡起点=上一周期实际输出；上一输出
        //    非速度式（位置/首拍）时量纲不同，从 0 起步（防止位置值被当成
        //    速度初值引发跳变）。
        if (intent.control_source != last_source_ || intent.type != last_type_) {
            const bool from_velocity =
                last_output_.type == common::SetpointType::kVelocity;
            vx_slew_ = SlewRateLimiter(config_.max_accel_mps2,
                                       from_velocity ? last_output_.x : 0.0);
            vy_slew_ = SlewRateLimiter(config_.max_accel_mps2,
                                       from_velocity ? last_output_.y : 0.0);
            vz_slew_ = SlewRateLimiter(config_.max_accel_mps2,
                                       from_velocity ? last_output_.z : 0.0);
        }
        // ③ slew 加速度限幅：使用本拍实测 tick 间隔；时钟回退/同拍 dt=0
        //    时 SlewRateLimiter 冻结输出，保持上一值。
        const double dt_s = tick_dt_s_;
        common::Px4Setpoint setpoint;
        setpoint.type = common::SetpointType::kVelocity;
        setpoint.x = static_cast<float>(vx_slew_.Limit(vx, dt_s));
        setpoint.y = static_cast<float>(vy_slew_.Limit(vy, dt_s));
        double setpoint_vz = vz_slew_.Limit(vz, dt_s);
        {
            const double guarded =
                ApplyVelocityAltitudeLimit(setpoint_vz, flight_state);
            if (std::fabs(guarded - setpoint_vz) > 1e-9) {
                setpoint_vz = guarded;
                vz_slew_.Reset(setpoint_vz);
                altitude_guard_clamped = true;
            }
        }
        if (altitude_guard_clamped) {
            const uint64_t count = ++clamped_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "飞行控制器速度模式高度包线钳制: vz_cmd={:.2f}->{:.2f}m/s "
                    "local_z={:.2f}m 累计={}",
                    static_cast<double>(intent.target_z),
                    setpoint_vz, static_cast<double>(flight_state.local_z_m),
                    count);
            }
        }
        setpoint.z = static_cast<float>(setpoint_vz);
        // 航向通道透传（2026-12-03 P1-12：显式裁决 yaw 与 yaw_rate 互斥，
        // 避免两者同时为 true 被 Px4Link::IsSetpointStructurallyValid 整帧拒发；
        // 2026-12-30：显式有效位表达 yaw=0° 与 yaw_rate=0 保持，兼容历史
        // “数值非零即有效”约定）。
        setpoint.use_yaw = intent.yaw_valid || intent.yaw_deg != 0.f;
        setpoint.yaw_deg = intent.yaw_deg;
        setpoint.use_yaw_rate =
            intent.yaw_rate_valid || intent.yaw_rate_dps != 0.f;
        setpoint.yaw_rate_dps = intent.yaw_rate_dps;
        if (setpoint.use_yaw && setpoint.use_yaw_rate) {
            if (intent.yaw_valid) {
                setpoint.use_yaw_rate = false;
                setpoint.yaw_rate_dps = 0.f;
            } else {
                setpoint.use_yaw = false;
                setpoint.yaw_deg = 0.f;
            }
            const uint64_t count = ++clamped_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "飞行控制器速度意图航向通道冲突（yaw 与 yaw_rate 同置），已按优先级裁决 累计={}",
                    count);
            }
        }
        setpoint.valid = true;
        last_source_ = intent.control_source;
        last_type_ = intent.type;
        last_output_ = setpoint;  // 仅 type/x/y/z 参与衔接判定，header 由 Publish 填充
        Publish(std::move(setpoint), now_ms);
    }

    /// 位置式（S5 远端引导）：透传位置目标，不做 slew——位置阶跃由 PX4
    /// 内部位置控制器平滑，本控制器只管速度式连续性。P3（2026-10-19）起，
    /// 开关打开时可携带逐轴速度前馈；前馈只做有限性降级与幅值钳制，不做
    /// slew、不参与位置围栏（PX4 geofence 兜底）。完整联调测试归 Task 7。
    ///
    /// Home 相对围栏（Task 5）：意图目标为局部 NED，项目坐标约定局部 NED
    /// 原点即 PX4 Home（docs/数据接口文档.md、include/perception/目标估计器.md），
    /// 故目标值本身即 Home 相对量；`home_valid=false` 时该约定无基准，
    /// 位置式意图拒绝输出（无基准不可围栏）。
    ///
    /// 注意（2026-10-16 结论）：该约定是近似——PX4 局部帧原点实为 EKF 锚点，
    /// Home 是另一点，两者相差 H（地面阶段 Home 贴住飞机故 H≤1~2m；解锁/起飞后
    /// Home 冻结，H = 起飞时刻飞机的局部坐标，位置意图与围栏随之偏移 H）。
    /// 影响与处置见 include/control/flight_controller.md「Home 漂移对控制的
    /// 影响」一节。
    /// 检测 PX4 `LOCAL_POSITION_NED` 单拍大幅跳变（疑似 EKF 高度/水平基准重置）：
    /// 命中时立即把位置引导点重锚定到当前位置，并标记 `ekf_jump_hold_active_` 以阻止
    /// 跳变前生成的旧基准意图继续下发给 PX4。
    void ObserveLocalPositionJump(const common::FlightStateSnapshot& state) {
        if (!state.local_position_valid || !state.local_position_time_valid ||
            state.local_position_time_ms == 0) {
            return;
        }
        const double cur_x = static_cast<double>(state.local_x_m);
        const double cur_y = static_cast<double>(state.local_y_m);
        const double cur_z = static_cast<double>(state.local_z_m);
        const double cur_vx = std::isfinite(state.vx_mps)
                                  ? static_cast<double>(state.vx_mps)
                                  : 0.0;
        const double cur_vy = std::isfinite(state.vy_mps)
                                  ? static_cast<double>(state.vy_mps)
                                  : 0.0;
        const double cur_vz = std::isfinite(state.vz_mps)
                                  ? static_cast<double>(state.vz_mps)
                                  : 0.0;
        if (prev_local_pos_valid_ &&
            state.local_position_time_ms > prev_local_pos_time_ms_) {
            const double dt_s =
                static_cast<double>(state.local_position_time_ms -
                                    prev_local_pos_time_ms_) /
                1000.0;
            if (dt_s > 0.0 && dt_s <= 2.0) {
                const double dz = std::fabs(cur_z - prev_local_z_);
                const double vz =
                    std::min(std::fabs(prev_local_vz_), kLocalPosJumpMaxVzMps);
                const bool z_jumped =
                    dz > kLocalPosJumpZThresholdM &&
                    dz > vz * dt_s + kLocalPosJumpMarginM;
                const double dxy =
                    std::hypot(cur_x - prev_local_x_, cur_y - prev_local_y_);
                const double vxy = std::min(
                    std::hypot(prev_local_vx_, prev_local_vy_),
                    kLocalPosJumpMaxVxyMps);
                const bool xy_jumped =
                    dxy > kLocalPosJumpXyThresholdM &&
                    dxy > vxy * dt_s + kLocalPosJumpMarginM;
                if (z_jumped || xy_jumped) {
                    guide_x_ = cur_x;
                    guide_y_ = cur_y;
                    guide_z_ = cur_z;
                    guide_valid_ = true;
                    ekf_jump_hold_active_ = true;
                    ekf_jump_local_time_ms_ = state.local_position_time_ms;
                    if (latest_intent_.has_value()) {
                        ekf_jump_intent_seq_ = latest_intent_->header.sequence;
                        ekf_jump_intent_stamp_ms_ =
                            latest_intent_->header.receive_time_ms;
                    } else {
                        ekf_jump_intent_seq_ = 0;
                        ekf_jump_intent_stamp_ms_ = 0;
                    }
                    const uint64_t count = ++local_pos_jump_reanchor_count_;
                    if (ShouldLogThrottled(count)) {
                        SPDLOG_WARN(
                            "飞行控制器检测到局部坐标基准跳变（疑似EKF重置），已重锚定引导点并暂停旧基准意图: "
                            "dz={:.2f}m dxy={:.2f}m dt={:.3f}s 新位置=({:.2f},{:.2f},{:.2f}) 累计={}",
                            dz, dxy, dt_s, cur_x, cur_y, cur_z, count);
                    }
                }
            }
        }
        prev_local_pos_valid_ = true;
        prev_local_pos_time_ms_ = state.local_position_time_ms;
        prev_local_x_ = cur_x;
        prev_local_y_ = cur_y;
        prev_local_z_ = cur_z;
        prev_local_vx_ = cur_vx;
        prev_local_vy_ = cur_vy;
        prev_local_vz_ = cur_vz;
    }

    void PublishPosition(const common::ControlIntent& intent, uint64_t now_ms) {
        const auto state = px4_link_ != nullptr
                               ? px4_link_->LatestState()
                               : common::FlightStateSnapshot{};
        if (!state.home_valid) {
            RejectIntent("位置意图无 Home 基准(home_valid=false)，拒绝");
            return;
        }
        ObserveLocalPositionJump(state);
        double target_x = intent.target_x;
        double target_y = intent.target_y;
        double target_z = intent.target_z;
        bool ekf_jump_hold_this_tick = false;
        if (ekf_jump_hold_active_) {
            const bool intent_predates_jump =
                (intent.header.source_time_ms > 0 &&
                 intent.header.source_time_ms < ekf_jump_local_time_ms_) ||
                (intent.header.sequence == ekf_jump_intent_seq_ &&
                 intent.header.receive_time_ms == ekf_jump_intent_stamp_ms_);
            if (intent_predates_jump && state.local_position_valid) {
                target_x = static_cast<double>(state.local_x_m);
                target_y = static_cast<double>(state.local_y_m);
                target_z = static_cast<double>(state.local_z_m);
                guide_x_ = target_x;
                guide_y_ = target_y;
                guide_z_ = target_z;
                guide_valid_ = true;
                ekf_jump_hold_this_tick = true;
            } else {
                ekf_jump_hold_active_ = false;
            }
        }
        // 多边形围栏（2026-10-29）：围栏只有一种——地面站划定的多边形。
        // 圆形兜底围栏（max_radius_m/max_altitude_m）已随维护者裁决删除：
        // 区域无效（顶点 < 3）或未注入时不做水平/高度钳制，此时由状态机
        // 的围栏守卫（无区域→kNoZone、无动作）与 PX4 侧参数作为最后防线。
        const common::IFencePolygonSource* const fence_source =
            fence_source_.load(std::memory_order_acquire);
        const common::FencePolygonNed zone =
            fence_source != nullptr ? fence_source->LatestFencePolygon()
                                    : common::FencePolygonNed{};
        const bool zone_active = zone.valid();
        // 本拍位置目标是否被围栏搬动过（水平或高度）。搬动时必须同时清空速度
        // 前馈：位置被钳到边界内、前馈却仍指向区域外，两者打架会让飞机在边界
        // 反复冲出/拉回（2026-11-11 现场：目标跑出围栏后 own 在边界 ±7m 摆动，
        // 日志伴随 `前馈水平幅值钳制 |v|=10`；设计语义是"贴边悬停"）。
        bool fence_target_clamped = false;
        if (zone_active) {
            const common::Vec2Ned point{target_x, target_y};
            const common::Vec2Ned clamped =
                fence::ClampIntoPolygon(zone.vertices, point, config_.fence_margin_m);
            const double moved = std::hypot(clamped.north_m - target_x,
                                            clamped.east_m - target_y);
            if (moved > 1e-6) {
                target_x = clamped.north_m;
                target_y = clamped.east_m;
                fence_target_clamped = true;
                ++clamped_count_;
                const uint64_t count = ++fence_clamped_count_;
                if (ShouldLogThrottled(count)) {
                    SPDLOG_WARN(
                        "飞行控制器围栏多边形钳制: zone={}/{} 位移={:.2f}m "
                        "本拍速度前馈已清零 累计={}",
                        zone.zone_id, zone.version, moved, count);
                }
            }
        }
        // 高度：NED z 向下为正。区域高度带的上限**与状态机围栏判据同口径**
        // （2026-11-04，见 docs/故障排查手册.md §17.9.1）：
        // - altitude_reference=1（相对起飞点）：h = 起飞基准 local_z − target_z；
        //   基准不可用（未解锁过/断连失效）时不钳制，与围栏“只判水平”一致。
        // - altitude_reference=0（AMSL）：h = EKF 锚点高度 − target_z；无锚点时
        //   退回旧近似 h = −target_z（历史行为，仅兜底）。
        // **不能直接用 −target_z 当“相对高度”**：EKF 原点(锚点)与地面可差十几米
        // （0084 现场地面 local_z≈−21.4m），直接比较会把 S4 的 2m 目标算成 23.4m，
        // 钳到上限后设定值落到地面以下，表现为“起飞爬升超时→AUTO.LAND”。
        // 只有多边形自带高度带上限时才钳制：圆形围栏已随 2026-10-29 裁决删除，
        // 高度保护统一由地面站区域高度带承担（无区域/无上限则不额外钳制）。
        if (zone_active && (zone.alt_max_m > 0.0 ||
                            (zone.altitude_reference == 0U &&
                             zone.alt_min_m > 0.0))) {
            double base_z = 0.0;
            bool altitude_known = true;
            if (zone.altitude_reference == 0U) {
                // 2026-12-03 P1-12：AMSL 基准无 ned_ref_valid 时不再退化为 base_z=0，
                // 避免把海拔高度带误当相对地面高度导致严重误钳制。
                if (state.ned_ref_valid) {
                    base_z = static_cast<double>(state.ned_ref_alt_mm) * 1e-3;
                } else {
                    altitude_known = false;
                }
            } else if (const auto takeoff_base = common::RelativeAltitudeBaseZ(state);
                       takeoff_base.has_value() && state.local_position_valid) {
                base_z = *takeoff_base;
            } else {
                altitude_known = false;
            }
            if (altitude_known) {
                const double altitude_m = base_z - target_z;
                if (zone.alt_max_m > 0.0 && altitude_m > zone.alt_max_m) {
                    target_z = base_z - zone.alt_max_m;
                    // 高度同样属于围栏：垂直前馈也要清空，避免"钳在高度带内、
                    // 前馈继续往上顶"的同类对抗。
                    fence_target_clamped = true;
                    ++clamped_count_;
                    const uint64_t count = ++fence_clamped_count_;
                    if (ShouldLogThrottled(count)) {
                        SPDLOG_WARN(
                            "飞行控制器围栏高度钳制: h={:.2f} > 区域上限={:.2f} "
                            "基准={} 本拍速度前馈已清零 累计={}",
                            altitude_m, zone.alt_max_m,
                            zone.altitude_reference == 0U ? "AMSL" : "起飞点", count);
                    }
                } else if (zone.altitude_reference == 0U &&
                           zone.alt_min_m > 0.0 &&
                           altitude_m < zone.alt_min_m) {
                    // 2026-12-03 P1-12：AMSL 高度带下限钳制（相对起飞点仍不钳下限以保障起降）。
                    target_z = base_z - zone.alt_min_m;
                    fence_target_clamped = true;
                    ++clamped_count_;
                    const uint64_t count = ++fence_clamped_count_;
                    if (ShouldLogThrottled(count)) {
                        SPDLOG_WARN(
                            "飞行控制器围栏高度下限钳制: h={:.2f} < 区域下限={:.2f} "
                            "基准=AMSL 本拍速度前馈已清零 累计={}",
                            altitude_m, zone.alt_min_m, count);
                    }
                }
            }
        }
        // ---- 位置引导限速（2026-11-02，P0-2）----
        // 仅当意图携带相位上限（max_speed_mps>0）时启用：引导点从当前实际
        // 位置按 min(相位上限, 控制器硬上限) 逐拍推进到目标，避免目标点阶跃
        // 时 PX4 用自己的 MPC_XY_VEL_MAX 冲过去（0082 实测 8 m/s）。
        // 终端减速：静态航点接近目标时按 v=√(2·a·d) 收敛，防过冲；
        // 2026-12-03 P0-11：若意图携带有效速度前馈（如 S5 动态前瞻点 / S4 爬升斜坡），
        // 上游已按速度律生成前瞻目标，仅保留硬速限 cap 防止目标跳变，不再叠加静态
        // √(2·a·d) 减速曲线以免引导点滞后于速度前馈引发位置环与前馈对抗。
        // **不变量（2026-12-10 追加）**：引导点是**前置点**，沿航迹方向永远不得落在
        // 机身背后。P0-11 把终端减速交给上游后，cap 可能比机身实际速度掉得更快，
        // 机身靠惯性超到引导点前方；此时设定值落在机头后方，PX4 位置环会为"追回身后
        // 的点"倒飞（实飞 0022：在距 Home 2.7m 处以 0.25m/s 刹停后，被倒拉 1.4m 并
        // 停顿 3 秒）。因此下方先做一次沿航线的"追赶"，再按本拍速率推进。
        if (std::isfinite(intent.max_speed_mps) && intent.max_speed_mps > 0.f) {
            const double cap =
                IntentSpeedCap(intent, config_.position_guide_speed_mps);
            const double dt_s = tick_dt_s_;
            const uint32_t guide_reason = intent.reason_code & 0xFFU;
            const bool ff_active =
                config_.enable_position_velocity_feedforward &&
                !fence_target_clamped && !ekf_jump_hold_this_tick;
            const bool has_horiz_ff =
                ff_active &&
                ((intent.feedforward_valid_mask &
                  (common::kVelocityValidNorth | common::kVelocityValidEast)) !=
                 0);
            const bool has_vert_ff =
                ff_active &&
                ((intent.feedforward_valid_mask & common::kVelocityValidDown) !=
                 0);
            // 引导点初始化：首拍 / 来源/类型/原因码变化 / 间隔过大（刹停后恢复）时
            // 从 PX4 当前实际位置起步；无有效局部位置时直通目标并保持
            // guide_valid_=false，待下一拍有有效位置时立即重新锚定。
            if (!guide_valid_ ||
                intent.control_source != last_guide_source_ ||
                intent.type != last_guide_type_ ||
                guide_reason != last_guide_reason_ ||
                now_ms <= last_guide_ms_ ||
                now_ms - last_guide_ms_ >
                    static_cast<uint64_t>(config_.coast_timeout.count())) {
                if (state.local_position_valid) {
                    guide_x_ = static_cast<double>(state.local_x_m);
                    guide_y_ = static_cast<double>(state.local_y_m);
                    guide_z_ = static_cast<double>(state.local_z_m);
                    guide_valid_ = true;
                    SPDLOG_INFO(
                        "位置引导限速启动: cap={:.2f}m/s vz_cap={:.2f}m/s "
                        "reason={} 起点=({:.2f},{:.2f},{:.2f}) "
                        "目标=({:.2f},{:.2f},{:.2f})",
                        cap, std::min(cap, config_.position_guide_vz_mps),
                        guide_reason, guide_x_, guide_y_, guide_z_, target_x,
                        target_y, target_z);
                } else {
                    guide_x_ = target_x;
                    guide_y_ = target_y;
                    guide_z_ = target_z;
                    guide_valid_ = false;
                }
            }
            // 引导点追赶（水平 XY：2026-12-10；垂直 Z 对称补齐：2026-12-17）：
            // 机身沿航迹/垂向已越过引导点时，先把引导点沿 guide→target 方向前移到
            // 机身投影位置（并钳制在 [guide, target] 线段内），随后再按本拍速率推进。
            // 三条约束保证不改变限速语义：
            //   1) 水平只沿原航线前移、不做横向平移；垂直沿 Z 轴单向前移；
            //   2) 投影抵达或超出 target（机身贴近或小幅过冲目标）时直接贴齐 target，
            //      绝不越过目标，也不把引导点遗留在机身背后/头顶倒拽（如实飞 0022 水平倒拉、
            //      实飞 0035 S13a 降落时 guide_z_ 滞留高空反拉上升 1.4m）；
            //   3) 前移量不超过机身自身超前量，本拍推进步长仍受限速与制动曲线严格约束。
            if (state.local_position_valid) {
                const double catch_x = target_x - guide_x_;
                const double catch_y = target_y - guide_y_;
                const double catch_span = std::hypot(catch_x, catch_y);
                if (catch_span > kGuideCatchUpMinSpanM) {
                    const double ux = catch_x / catch_span;
                    const double uy = catch_y / catch_span;
                    const double ahead =
                        (static_cast<double>(state.local_x_m) - guide_x_) * ux +
                        (static_cast<double>(state.local_y_m) - guide_y_) * uy;
                    if (ahead > kGuideCatchUpDeadbandM) {
                        const double advance = std::min(ahead, catch_span);
                        if (advance >= catch_span) {
                            // 机身已抵达或越过目标：直接贴齐目标点，消除浮点尾差。
                            guide_x_ = target_x;
                            guide_y_ = target_y;
                        } else {
                            guide_x_ += ux * advance;
                            guide_y_ += uy * advance;
                        }
                        const uint64_t count = ++guide_catch_up_count_;
                        if (ShouldLogThrottled(count)) {
                            SPDLOG_WARN(
                                "位置引导点前移(机身已超过引导点): reason={} "
                                "前移={:.2f}m 剩余={:.2f}m 累计={}",
                                guide_reason, advance, catch_span - advance,
                                count);
                        }
                    }
                }
                const double catch_z = target_z - guide_z_;
                const double catch_z_span = std::fabs(catch_z);
                if (catch_z_span > kGuideCatchUpMinSpanM) {
                    const double uz = catch_z > 0.0 ? 1.0 : -1.0;
                    const double ahead_z =
                        (static_cast<double>(state.local_z_m) - guide_z_) * uz;
                    if (ahead_z > kGuideCatchUpDeadbandM) {
                        const double advance_z =
                            std::min(ahead_z, catch_z_span);
                        if (advance_z >= catch_z_span) {
                            // 机身已抵达或越过垂直目标：直接贴齐 target_z，消除浮点尾差。
                            guide_z_ = target_z;
                        } else {
                            guide_z_ += uz * advance_z;
                        }
                        const uint64_t count = ++guide_z_catch_up_count_;
                        if (ShouldLogThrottled(count)) {
                            SPDLOG_WARN(
                                "垂直位置引导点前移(机身已超过引导点): reason={} "
                                "前移={:.2f}m 剩余={:.2f}m 累计={}",
                                guide_reason, advance_z,
                                catch_z_span - advance_z, count);
                        }
                    }
                }
            }
            const double dx = target_x - guide_x_;
            const double dy = target_y - guide_y_;
            const double dz = target_z - guide_z_;
            const double horiz = std::hypot(dx, dy);
            const double horiz_rate =
                has_horiz_ff
                    ? cap
                    : std::min(cap,
                               std::sqrt(2.0 * config_.max_accel_mps2 * horiz));
            const double horiz_step = horiz_rate * dt_s;
            if (horiz <= horiz_step || horiz < 1e-6) {
                guide_x_ = target_x;
                guide_y_ = target_y;
            } else {
                guide_x_ += dx / horiz * horiz_step;
                guide_y_ += dy / horiz * horiz_step;
            }
            // 2026-12-03 P1-12：凹多边形内两点连线可能穿出围栏，推进引导点后再次钳回界内。
            if (zone_active) {
                const common::Vec2Ned clamped_guide = fence::ClampIntoPolygon(
                    zone.vertices, common::Vec2Ned{guide_x_, guide_y_},
                    config_.fence_margin_m);
                if (std::hypot(clamped_guide.north_m - guide_x_,
                               clamped_guide.east_m - guide_y_) > 1e-6) {
                    guide_x_ = clamped_guide.north_m;
                    guide_y_ = clamped_guide.east_m;
                    fence_target_clamped = true;
                }
            }
            const double vz_cap =
                std::min(cap, config_.position_guide_vz_mps);
            const double vz_rate =
                has_vert_ff
                    ? vz_cap
                    : std::min(vz_cap,
                               std::sqrt(2.0 * config_.max_accel_mps2 *
                                         std::fabs(dz)));
            const double vz_step = vz_rate * dt_s;
            if (std::fabs(dz) <= vz_step) {
                guide_z_ = target_z;
            } else {
                guide_z_ += dz > 0.0 ? vz_step : -vz_step;
            }
            target_x = guide_x_;
            target_y = guide_y_;
            target_z = guide_z_;
            last_guide_source_ = intent.control_source;
            last_guide_type_ = intent.type;
            last_guide_reason_ = guide_reason;
            last_guide_ms_ = now_ms;
        } else {
            guide_valid_ = false;  // 无限速语义：位置直通（历史行为）
        }

        // ---- 位置速度前馈（P3）：可选增强，开关关闭时完全忽略 ----
        // 围栏钳制过的这一拍不转发任何前馈（ff_mask=0）：位置目标已被拉回
        // 边界，前馈若仍按状态机给出的方向/幅值下发，PX4 的位置环与速度前馈
        // 会互相顶着，把"贴边悬停"变成边界来回冲（见上方 fence_target_clamped）。
        float ff_vx = 0.f;
        float ff_vy = 0.f;
        float ff_vz = 0.f;
        uint8_t ff_mask = 0;
        if (config_.enable_position_velocity_feedforward &&
            !fence_target_clamped && !ekf_jump_hold_this_tick) {
            ff_mask = intent.feedforward_valid_mask & common::kVelocityValidAll;
            if ((intent.feedforward_valid_mask & ~common::kVelocityValidAll) != 0) {
                const uint64_t count = ++feedforward_dropped_count_;
                if (ShouldLogThrottled(count)) {
                    SPDLOG_WARN(
                        "飞行控制器前馈掩码含未知位: mask=0x{:02x} 累计={}",
                        intent.feedforward_valid_mask, count);
                }
            }
            // 逐轴有限性降级：坏轴只丢该轴，位置照常发布。
            const auto take_axis = [&](uint8_t bit, float value, float& out) {
                if ((ff_mask & bit) == 0) {
                    out = 0.f;
                    return;
                }
                if (!std::isfinite(value)) {
                    ff_mask = static_cast<uint8_t>(ff_mask & ~bit);
                    out = 0.f;
                    const uint64_t count = ++feedforward_dropped_count_;
                    if (ShouldLogThrottled(count)) {
                        SPDLOG_WARN(
                            "飞行控制器前馈轴非有限已丢弃: bit=0x{:02x} 累计={}",
                            bit, count);
                    }
                    return;
                }
                out = value;
            };
            take_axis(common::kVelocityValidNorth, intent.feedforward_vx_mps, ff_vx);
            take_axis(common::kVelocityValidEast, intent.feedforward_vy_mps, ff_vy);
            take_axis(common::kVelocityValidDown, intent.feedforward_vz_mps, ff_vz);
            // 位置引导意图携带相位限速（max_speed_mps>0）时，前馈也必须受同一
            // 允许速度约束：水平模长不超过 min(max_feedforward_mps,
            // IntentSpeedCap(...))，垂直分量另受 position_guide_vz_mps 限制，
            // 防止前馈幅值绕过位置引导限速（2026-12-28 S5 预测性围栏限速回归）。
            const double speed_cap =
                std::isfinite(intent.max_speed_mps) && intent.max_speed_mps > 0.f
                    ? IntentSpeedCap(intent, config_.position_guide_speed_mps)
                    : std::numeric_limits<double>::infinity();
            const double max_ff_horizontal =
                std::min(config_.max_feedforward_mps, speed_cap);
            // 水平模长独立钳制（方向不变）；垂直分量保号钳制。
            // 浮点比较留 1e-4 余量（2026-11-12）：状态机的速度律指令上限与
            // 控制器上限同为 10.0，float 转换误差会让 hypot 得到 10.0000001，
            // 旧实现据此每拍触发钳制并刷 `|v|=10.00 > max=10.00` 日志，
            // 把同节的围栏钳制日志挤出节流窗口。
            constexpr double kClampEps = 1e-4;
            const double horizontal =
                std::hypot(static_cast<double>(ff_vx), static_cast<double>(ff_vy));
            if (horizontal > max_ff_horizontal + kClampEps) {
                const double scale = max_ff_horizontal / horizontal;
                ff_vx = static_cast<float>(ff_vx * scale);
                ff_vy = static_cast<float>(ff_vy * scale);
                const uint64_t count = ++clamped_count_;
                if (ShouldLogThrottled(count)) {
                    SPDLOG_WARN(
                        "飞行控制器前馈水平幅值钳制: |v|={:.2f} > max={:.2f} 累计={}",
                        horizontal, max_ff_horizontal, count);
                }
            }
            // 2026-12-03 P1-12：垂直前馈上限取 min(max_feedforward_mps, position_guide_vz_mps)，
            // 避免生产高水平前馈上限（10 m/s）放任垂直前馈超速爬升/急降；
            // 位置引导相位限速生效时进一步收紧到同一 IntentSpeedCap。
            const double max_ff_vz =
                std::min(std::min(config_.max_feedforward_mps,
                                  config_.position_guide_vz_mps),
                         speed_cap);
            const double ff_vz_before_clamp = static_cast<double>(ff_vz);
            if ((ff_mask & common::kVelocityValidDown) != 0 &&
                std::fabs(ff_vz_before_clamp) > max_ff_vz + kClampEps) {
                ff_vz = ff_vz_before_clamp > 0.0
                            ? static_cast<float>(max_ff_vz)
                            : static_cast<float>(-max_ff_vz);
                const uint64_t count = ++clamped_count_;
                if (ShouldLogThrottled(count)) {
                    SPDLOG_WARN(
                        "飞行控制器前馈垂直分量钳制: |vz|={:.2f} > max={:.2f} 累计={}",
                        std::fabs(ff_vz_before_clamp), max_ff_vz, count);
                }
            }
        }
        common::Px4Setpoint setpoint;
        setpoint.type = common::SetpointType::kPosition;
        setpoint.x = static_cast<float>(target_x);
        setpoint.y = static_cast<float>(target_y);
        setpoint.z = static_cast<float>(target_z);
        setpoint.feedforward_vx_mps = ff_vx;
        setpoint.feedforward_vy_mps = ff_vy;
        setpoint.feedforward_vz_mps = ff_vz;
        setpoint.feedforward_valid_mask = ff_mask;
        // 航向通道透传（2026-12-03 P1-12：显式裁决 yaw 与 yaw_rate 互斥，
        // 避免两者同置导致 Px4Link 整帧拒发设定值）。
        // 2026-10-29：显式 yaw_valid 优先（可表达正北 0°），兼容历史
        // "yaw_deg != 0 即指定航向"的约定（视觉/S6 冻结等旧路径仍按旧值填）。
        // 2026-12-30：速率通道同样支持显式 yaw_rate_valid（可表达 0 保持）。
        setpoint.use_yaw = intent.yaw_valid || intent.yaw_deg != 0.f;
        setpoint.yaw_deg = intent.yaw_deg;
        setpoint.use_yaw_rate =
            intent.yaw_rate_valid || intent.yaw_rate_dps != 0.f;
        setpoint.yaw_rate_dps = intent.yaw_rate_dps;
        if (setpoint.use_yaw && setpoint.use_yaw_rate) {
            if (intent.yaw_valid) {
                setpoint.use_yaw_rate = false;
                setpoint.yaw_rate_dps = 0.f;
            } else {
                setpoint.use_yaw = false;
                setpoint.yaw_deg = 0.f;
            }
            const uint64_t count = ++clamped_count_;
            if (ShouldLogThrottled(count)) {
                SPDLOG_WARN(
                    "飞行控制器位置意图航向通道冲突（yaw 与 yaw_rate 同置），已按优先级裁决 累计={}",
                    count);
            }
        }
        setpoint.valid = true;
        last_source_ = intent.control_source;
        last_type_ = intent.type;
        last_output_ = setpoint;
        Publish(std::move(setpoint), now_ms);
    }

    void Publish(common::Px4Setpoint setpoint, uint64_t now_ms) {
        setpoint.header.sequence = ++setpoint_sequence_;
        setpoint.header.receive_time_ms = now_ms;
        // 2026-12-03 P0-11：设定值有效期对齐 intent_timeout（至少 2 拍），
        // 避免 period_ms=50 时 2*period=100ms 截断 px4.setpoint_timeout_ms(500ms)
        // 导致轻微调度抖动即丢 Offboard 设定值。
        setpoint.header.valid_for_ms = static_cast<uint64_t>(
            std::max<int64_t>(config_.intent_timeout.count(),
                              config_.period.count() * 2));
        // 坐标系契约：本控制器输出的位置/速度设定值统一为局部 NED
        // （frame_id=3，编码见 include/common/types.h）。Px4Link 的
        // IsSetpointStructurallyValid 强制核验该值——缺失会使全部设定值被
        // 静默拒绝（stage4 门禁实现期代码核对发现：控制器 → Px4Link 全链零发送；
        // 回归网见 tests/control/flight_controller_link_contract_test.cpp）。
        setpoint.header.frame_id = 3;
        (void)setpoint_output_.Publish(
            std::make_shared<const common::Px4Setpoint>(std::move(setpoint)));
        ++setpoint_count_;
        last_output_ms_ = now_ms;
    }

    const config::FlightControllerConfig config_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    common::Topic<common::ControlIntent>::Subscription intent_subscription_;
    common::Topic<common::Px4Setpoint> setpoint_output_;
    const communication::IPx4Link* px4_link_ = nullptr;  // 只读门禁源（快照/围栏）
    /// 多边形围栏只读来源（2026-10-29）：决策线程写一次、控制周期线程读。
    std::atomic<const common::IFencePolygonSource*> fence_source_{nullptr};

    // 以下仅周期线程访问（诊断接口经原子量暴露）。
    std::optional<common::ControlIntent> latest_intent_;
    /// 位置引导限速状态（2026-11-02 P0-2，仅周期线程）：引导点从实际位置
    /// 按相位上限逐拍推进，替代位置目标直通。
    double guide_x_ = 0.0;
    double guide_y_ = 0.0;
    double guide_z_ = 0.0;
    bool guide_valid_ = false;
    uint8_t last_guide_source_ = 0;
    common::ControlIntentType last_guide_type_ = common::ControlIntentType::kNone;
    uint32_t last_guide_reason_ = 0;
    uint64_t last_guide_ms_ = 0;
    /// 引导点"机身超前后前移"累计次数（仅周期线程写，节流日志用）。
    uint64_t guide_catch_up_count_ = 0;
    uint64_t guide_z_catch_up_count_ = 0;
    /// 局部坐标跳变（疑似 EKF 重置）检测与旧基准意图抑制状态（仅周期线程写）。
    bool prev_local_pos_valid_ = false;
    uint64_t prev_local_pos_time_ms_ = 0;
    double prev_local_x_ = 0.0;
    double prev_local_y_ = 0.0;
    double prev_local_z_ = 0.0;
    double prev_local_vx_ = 0.0;
    double prev_local_vy_ = 0.0;
    double prev_local_vz_ = 0.0;
    bool ekf_jump_hold_active_ = false;
    uint64_t ekf_jump_local_time_ms_ = 0;
    uint64_t ekf_jump_intent_seq_ = 0;
    uint64_t ekf_jump_intent_stamp_ms_ = 0;
    uint64_t setpoint_sequence_ = 0;
    bool state_machine_requested_ = false;  ///< 状态机显式请求锁存（reason_code bit31）
    uint64_t coast_since_ms_ = 0;           ///< 本次 COAST 进入时刻
    // bootstrap（Task 6 + 2026-12-10 空中 HOLD→Offboard 恢复）：窗口起点 0=当前无请求。
    uint64_t bootstrap_started_ms_ = 0;
    bool bootstrap_airborne_ = false;
    float bootstrap_origin_x_ = 0.f;
    float bootstrap_origin_y_ = 0.f;
    float bootstrap_origin_z_ = 0.f;
    bool bootstrap_origin_yaw_valid_ = false;
    float bootstrap_origin_yaw_deg_ = 0.f;
    std::atomic<ControlAuthority> authority_{ControlAuthority::kIdle};
    std::atomic<uint64_t> setpoint_count_{0};
    std::atomic<uint64_t> rejected_intent_count_{0};
    std::atomic<uint64_t> error_count_{0};
    std::atomic<uint64_t> clamped_count_{0};
    /// 围栏钳制独立计数（2026-11-12）：与 clamped_count_ 同步递增，但只统计
    /// 位置目标被多边形水平/高度钳制，供现场确认钳制是否真的在生效。
    std::atomic<uint64_t> fence_clamped_count_{0};
    std::atomic<uint64_t> feedforward_dropped_count_{0};
    std::atomic<uint64_t> local_pos_jump_reanchor_count_{0};

    // 限幅流水线状态（仅周期线程访问；成员声明在 config_ 之后，
    // 保证初始化顺序正确）。slew 初值 0：天然实现首条指令突变抑制（S6）。
    SlewRateLimiter vx_slew_{config_.max_accel_mps2};
    SlewRateLimiter vy_slew_{config_.max_accel_mps2};
    SlewRateLimiter vz_slew_{config_.max_accel_mps2};
    uint8_t last_source_ = 0;  ///< 上一拍意图控制来源（无扰衔接判定）
    common::ControlIntentType last_type_ = common::ControlIntentType::kNone;
    common::Px4Setpoint last_output_{};   ///< 上一拍实际输出（衔接斜坡起点）
    uint64_t last_output_ms_ = 0;         ///< 上一拍输出时刻（诊断/时间一致性）
    bool tick_clock_initialized_ = false; ///< 首拍标称 dt 只使用一次
    uint64_t last_tick_ms_ = 0;           ///< 上一拍 Tick 时刻（实测 dt 基准）
    double tick_dt_s_ = 0.0;              ///< 本拍实测/保守 dt（秒）
};

FlightController::FlightController(const config::FlightControllerConfig& config)
    : impl_(std::make_unique<Impl>(config)) {
    SPDLOG_INFO("飞行控制器创建（默认 IDLE 不发布设定值；限幅流水线+控制权三态+Home 围栏已接入）");
}

FlightController::~FlightController() = default;

bool FlightController::Start() { return impl_->Start(); }

void FlightController::Stop() { impl_->Stop(); }

bool FlightController::IsRunning() const { return impl_->IsRunning(); }

void FlightController::SetInput(common::Topic<common::ControlIntent>& intent) {
    impl_->SetInput(intent);
}

void FlightController::SetFencePolygonSource(const common::IFencePolygonSource* source) {
    impl_->SetFencePolygonSource(source);
}

common::Topic<common::Px4Setpoint>& FlightController::SetpointOutput() {
    return impl_->SetpointOutput();
}

uint64_t FlightController::SetpointCount() const { return impl_->SetpointCount(); }

uint64_t FlightController::ErrorCount() const { return impl_->ErrorCount(); }

ControlAuthority FlightController::Authority() const { return impl_->Authority(); }

uint64_t FlightController::RejectedIntentCount() const {
    return impl_->RejectedIntentCount();
}

uint64_t FlightController::ClampedCount() const { return impl_->ClampedCount(); }

uint64_t FlightController::FenceClampedCount() const {
    return impl_->FenceClampedCount();
}

uint64_t FlightController::FeedforwardDroppedCount() const {
    return impl_->FeedforwardDroppedCount();
}

uint64_t FlightController::LocalPositionJumpReanchorCount() const {
    return impl_->LocalPositionJumpReanchorCount();
}

void FlightController::SetPx4LinkSource(const communication::IPx4Link* link) {
    impl_->SetPx4LinkSource(link);
}

void FlightController::TestForceAuthority(ControlAuthority authority) {
    impl_->TestForceAuthority(authority);
}

void FlightController::TestTick(uint64_t now_ms) { impl_->TestTick(now_ms); }

}  // namespace drone::control
