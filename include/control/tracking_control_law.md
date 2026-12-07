# 视觉跟踪控制律（tracking_control_law + visual_tracking_shadow）

> 对应实现：`include/control/`、`src/control/`（tracking_config / tracking_types /
> line_of_sight / pid_controller / rate_limiter / staleness_checker /
> frame_transform / tracking_control_law / visual_tracking_shadow）
> 规格：`docs/物理追踪思路.md`；移植设计：`docs/superpowers/specs/2026-09-23-视觉跟踪控制律移植-design.md`
> 来源：自 `visual_track_control/` 独立子库移植（2026-09-23，原库冻结存档、
> 保持独立构建，不再演进）；网关（mavlink_command_gateway）未移植，通信由 Px4Link 承担

## 1. 功能职责

**TrackingControlLaw**（纯算法，单线程调用）：每个控制周期消费
`ControlSnapshot`（视觉追踪样本 + 目标距离 + 自机姿态），输出限幅后的
`ControlOutput`（NED 速度 + 航向指令）：

- ①超龄判定：姿态缺失/过期或视觉超龄 → 降级保持（§7.1/§9.2）；
- ②判丢（!tracked）→ 零速刹车并清积分/限幅器（§6.4）；
- ③Coast（is_predicted）→ 清距离积分防饱和（§6.4）；
- ④像素坐标 → 视线角：**内参针孔式 `atan((px−c)/f)`**，再随当前姿态旋到
  局部 NED，取**真实俯仰角 α**与**相对自机航向的方位角 β_rel**（§4.1/§5.1）；
- ⑤水平航向：速率式 β_rel→PI→yaw_rate_dps / 位置式 纯 P（§4.2）；
- ⑥垂直统一速度支路：α→PI→vz（§5.2，小误差自然映射小速度）；
- ⑦距离通道：Δd→PID→vx；无距离按配置降级（§6.2/§6.3）；
- ⑧机体系→NED 随航向旋转输出（§2.3）。

**VisualTrackingShadow**（观测适配层组件）：20Hz（配置）固定节拍组装快照
驱动控制律，把输出映射为 `ControlIntent` 发布 `kControlIntent`。**纯观测：
kControlIntent 当前无消费者，不产生真实控制输出。**

**第二调用点（阶段四 Task 9）**：`MissionStateMachine` 的 S7 视觉伺服协作者
**经 `IVisualControlLaw` 接口**持有控制律（2026-11-11 起；当前实现仍为
`TrackingControlLaw`，配置来自 `visual_tracking` 节同源注入），
在 10Hz 决策周期内组装快照并调用 `Update`（控制律按实际时钟差推算 dt，
配置频率仅作首拍兜底），输出映射为状态机 `ControlIntent`（`control_source=1`
带 bit31，接 `FlightController`——正式控制链）。观测组件与状态机的意图输出是两个
独立 Topic，互不干扰；观测组件保留供观察（见 `visual_tracking_shadow.h` 并存说明）。
接口与剖面选择见 [`visual_control_law.md`](visual_control_law.md)。

不做什么：不接 Px4Link；不做多目标选举；不做 NED 空间转换（属
TargetEstimator 融合阶段）。距离通道仅在注入 `StereoTargetDistance` 且该帧
有效时启用；未注入/无效时 distance_valid 恒 false，走配置的
`no_distance_action` 支路。生产装配当前尚未调用 `SetEstimationInputs`
（视觉/测距输入未接线），S7 不发布视觉意图；SITL 验收工具会注入三路输入。

## 2. 接口与数据流

```text
Topic<VisualTargetStatus> ─┐
                           ├─► VisualTrackingShadow ──► Topic<ControlIntent>(kControlIntent)
Topic<FlightStateSnapshot>─┘   （S7 跟随状态机 10Hz 决策拍；观测组件按 shadow.frequency_hz 独立节拍）
```

- **状态映射**：`VisualTargetStatus.state==kLocked` → tracked=true，其余 false；透传 `is_predicted` 与 `last_observation_ms`（链路存活时间）。Coast 期间若 `observation_time_ms > 0`，要求链路存活（`<= visual_stale_ms`）且纯预测不超 `max(visual_stale_ms, 800ms)` 兜底上限，既保留 P1-01 防 YOLO 卡死底线，又避免合法 Coast 被 200ms 实测阈值提前截胡（2026-12-07 修复；状态机 S7 `EvaluateVisualTrackingExit` 同口径）。
- 虚拟姿态：姿态缺失/超龄（PX4 未连接或未上电；2026-10-10 起现场 PX4 已到位，
  正常应走真实姿态）时，`shadow.virtual_attitude_when_absent`（默认 true）以零姿态
  继续计算仅供观察（首次进入 INFO 标注）；false 保持真实语义（每拍降级保持）。
- ControlIntent 映射：kVelocityHeading→target_x/y/z=NED 速度 + 速率式
  `yaw_rate_dps`（types.h 新增字段）/位置式 `yaw_deg`；kBrakeHover→kBrakeHover；
  kDegradedHold→kNone。reason_code 观测段（避开骨架 0-7）：
  **100=正常跟踪 101=Coast 102=判丢刹车 103=姿态超龄 104=视觉超龄
  105=持续无距离退出**。

## 3. 关键实现点

- **内参式角度换算（移植核心修复）**：原库以 FOV+画面中心为基准；2026-09-23
  标定实测主点偏中心（左目 cx=620.7、cy=532.1 @1280×720，cy 偏差约 9.7°），
  改为 `PixelToAngle(f_px, c_px)` 内参式，偏移自主点量起。camera 组默认值
  即左目标定实测；**内参只对 1280×720 档有效，换档必须重新标定**。
  畸变不参与（中心区域 <0.5°；由测距 v1.0 立体校正承担）。
- **两个角度通道都走 NED（2026-12-04）**：β_cam/α_cam 只用于构造视线方向，
  旋到局部 NED 后分别取真实俯仰角与相对方位角。航向通道此前用 β_cam，
  横滚会把高度偏差混进方位（详见 §7.4）。水平姿态下 β_rel 与 β_cam 恒等，
  既有整定参数/回归用例不受影响。
- **拆 target_tracker 依赖**：原库 ControlSnapshot.track 内嵌 TrackResult，
  移植后换自有精简 `VisualTrackSample`（tracked/is_predicted/center_x/y）。
- **配置**：`config.json` 的 `visual_tracking` 段（control/camera/heading/
  vertical/distance/accel_limit/shadow 七组，全部可选、缺席用默认值），
  解析在 config.cpp（含枚举串映射），跨字段校验在
  `TrackingConfig::Validate()`（主点必须在画面内、PID 非负、滤波系数∈[0,1) 等）。
  开关 `runtime.enable_visual_tracking`（依赖 enable_visual_monitor + enable_video）。
- **节拍线程**：固定周期 sleep_until，严重滞后（>500ms）重置节拍基准防追帧
  空转；视觉与姿态订阅容量 1 + kDropOldest，每拍排空取最新；**距离订阅容量 8 +
  kDropOldest**（2026-11-30），仅用 `valid && receive_time_ms > 0` 更新最近有效距离缓存，
  摘要同步按 `distance_stale_ms` 判定有效性——避免同一节拍多框或偶发单帧 `valid=false`
  （如双目帧未配）把距今 `< distance_stale_ms` 的新鲜有效距离立即顶成无效，持续失距仍由
  `distance_stale_ms` 统一收口。
- **后退速度前置限幅（2026-11-30）**：距离 PID 因前进/后退上限不对称（默认 `+3.0 / -1.0 m/s`），
  `vx_raw` 在进入 `vx_limiter_.Limit()` 前先钳制到 `[-retreat_velocity_limit_mps, +approach_velocity_limit_mps]`
  （无距离降级支路 `kSlowApproach`/`kExit` 出口亦防御性限幅），防止近距负向 PID 超过后退上限把
  限幅器内部状态拉过 `-1.0 m/s` 并在瞬态失距时越界输出。
- **PID 积分分离反向回卷（2026-12-07 修复）**：当 `|error| > integral_separation_error` 时，仅冻结同向积分累积；若误差与已有积分反号，允许积分向零回卷并在过零处止步，消除反向大阶跃时旧积分锁死对抗 P 项的问题。
- **像素速度外推/前馈警示（2026-12-07 审查）**：`prediction_lead_frames` 与 `velocity_feedforward_gain` 当前默认 `0.0` 关闭；相机固连机体下的像素速度是相对表观光流（`ω_target - ω_self`），在未接入自机 IMU 角速率补偿与真实帧间隔 `dt` 前禁止在实机/SITL 中开启。
- **装配**：DroneApplication 在 visual_monitor 之后创建/启动/停止；
  姿态输入可选（px4_link 存在才接）。

## 4. 日志行为

| 等级 | 场景 |
|------|------|
| INFO | 观测组件启动/停止、虚拟姿态启用（一次）、控制律状态切换（刹车进出/降级切换）、节流摘要（默认 10s：模式/速度/yaw_rate/coast/虚拟姿态） |
| ERROR | 观测组件启动失败（视觉输入未接线） |

热路径（每拍/每消息）零日志。

## 5. 测试方式

`tests/control/`（CMake 统一注册，链接 drone_control_core）：

- 移植用例：pid/rate_limiter/staleness/frame_transform/tracking_control_law
  （26 例，超龄/刹车/Coast/航向两式/垂直/距离降级/非对称前后限幅防饱和/NED 旋转）；
- 新增（2026-12-04，4 例）：`HeadingIsDecoupledFromBodyRoll`（横滚 20°+仰角 10°
  → yaw_rate=0）、`HeadingUsesAzimuthRelativeToCurrentYaw`（真方位−航向）、
  `HeadingIntegralRemovesConstantRateOffset`、`VerticalIntegralRemovesConstantDescentOffset`
  （理想一阶被控对象 + 匀速目标，验证 PI 把稳态偏差压到 0）；
- 新增：line_of_sight 内参式（含标定实测量值：cy=532 处 α=0、画面中心
  360 → α≈−9.68°）；tracking_config Validate 边界；visual_tracking_shadow
  （12 例：未接线启动失败、虚拟姿态两态、仅 kLocked 输出、kLost→刹车、
  超龄→kNone+降级码、reason_code/控制源字段、偶发单帧 valid=false 保持新鲜有效距离）。

```bash
ctest --test-dir build -R 'ControlLaw|PixelToAngle|VisualTrackingShadow|TrackingConfig' --output-on-failure
```

## 6. 排查/修改要点

| 现象 | 排查方向 |
|------|----------|
| 摘要日志行为（2026-10-12 起） | 无目标/无输入时窗口内容与上次完全相同 ⇒ 不打印；离散状态（模式/有效/coast/虚拟姿态/距离有效性）变化立即打印一次，首拍必打印（`docs/故障排查手册.md` 第 19 节） |
| 摘要一直是"降级保持" | 看 reason：姿态超龄（PX4 未连接/未上电，且虚拟姿态被关）/视觉超龄（monitor 没发布或视频链路没跑）；虚拟姿态开关在 `visual_tracking.shadow.virtual_attitude_when_absent` |
| 垂直角方向反了/量值不对 | 确认 camera 组 cy_px 是标定值 532.07 而非 360；主点假设错误的典型症状就是垂直方向固定偏约 9.7° |
| 换了分辨率档位后角度错 | 内参只对 1280×720 有效，换档重新标定并更新 camera 组 |
| 观测 kControlIntent 没人消费 | 观测 Topic 无消费者（2026-10-13 阶段四 Task 9 起正式路径 = 状态机 S7 `MissionStateMachine::IntentOutput` → `FlightController`）；观测组件保留供观察，靠摘要日志核对行为 |
| 增益/PID 整定 | 已整定（2026-10-14，见下节）；调整时只改 config.json，不动代码，改后必须用 `--sitl-stage4-tune` 复跑验证 |

## 7. 参数整定记录（2026-10-14，SITL 整定完成）

**环境与工具**：WSL2 Ubuntu 24.04 + PX4 v1.17.0 SITL（环境前置条件见
`tools/px4_link_smoke.md` §2.2）；整定平台 `--sitl-stage4-tune`（S7 长驻留 +
分通道阶跃换位），逐拍 CSV + `tools/tune_report.py` 指标判定（指标定义与验收值见
`tools/tune_report.md`）。整定顺序：heading(P) → vertical(P) → distance(PID)。

**终值**（已回填 `config/config.json`，`config/px4_sitl.json` 同值）：

| 参数 | 占位值 | 终值 | 第 5 轮实测（达标） |
|---|---|---|---|
| heading.gain | 1.0 | **0.9** | ±2/±4m 阶跃：收敛 2.0~3.8s（上限 4s）、变号 ≤1、稳态 ≤0.12°、指令 ≤21.4dps |
| vertical.vz_gain | 0.1 | **0.1**（保持） | +1/+3m 阶跃：收敛 3.7~6.0s（上限 8s）、变号 0、稳态 ≤0.17°、vz ≤1.5m/s |
| distance kp/ki/kd | 0.5/0.05/0.1 | **保持** | ±2.5/±5m 阶跃：零过冲、收敛 1.5~5.8s（上限 8s）、稳态 ≤0.13m、vx 无振荡、设定值 ≤2.0 |

**证据**：`tools/tune_evidence/stage4_tune_20261014_r5.csv`（6049 行逐拍数据），
复跑命令：

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 600 \
  --sitl-stage4-tune --tune-script full --tune-csv /tmp/tune.csv
python3 tools/tune_report.py /tmp/tune.csv    # 期望"全部指标达标"
```

**整定过程关键发现**（供后续复整定参考）：

1. **姿态-几何耦合**：偏航机动/追赶加速的俯仰瞬态（SITL 实测峰值 4.7°）会经相机
   外参几何直接注入 α/β（"相机固连机体"的固有耦合，非缺陷）。vz_gain=0.2 时该
   耦合可在 1m 悬停下压 0.7m 触发安全回收——**垂直增益上限由该耦合约束，
   vz_gain=0.1 是实测安全侧**；S5 位置引导是 3D 的（会把机体拉向目标高度），
   不能靠抬高起飞高度获得垂直余量。
2. **heading.gain**：0.8 在一段 ±4m 回摆收敛 4.24s（判定限 4s）边际超标；
   0.9 全段 3.8s 内收敛且稳态/变号/指令纪律均达标。
3. **距离 PID 占位值即可用**：0.5/0.05/0.1 在 d=10m 射程零过冲、无积分极限环；
   微分支路（kd=0.1 + 低通 0.2）配合 slew 2m/s² 提供阻尼。
4. **遗留**：`d_exp_m` 已于 2026-11-11 由 10m 调整为 6.0m，并于 2026-11-30 调整为 4.0m
   （与 S9 射程窗口 2~8m 对齐）；PID 增益基于 10m 闭环特性整定，需按 4m 复跑本整定场景复核零过冲。

## 7.1 距离通道参数修正（2026-12-03，P2 审计后续）

审计复核发现：上面 2026-10-14 的 `0.5 / 0.05 / 0.1` 是在 **`d_exp_m = 10 m`** 下整定的，
但保持距离 2026-11-30 已改为 **4.0 m**，误差域随之变成 `d ∈ [0.40, 7.95]` → `e ∈ [−3.60, +3.95]`。
在这套新误差域下暴露出三处参数失配（都不是代码缺陷，是整定基准漂移后没复算）：

| # | 现象 | 原值 | 终值 |
|---|---|---|---|
| ① | 积分项满幅只有 `0.05 × 2.0 = **0.10 m/s**`，仅为接近上限 3.0 的 3.3 %——积分等于不存在，`ki`/`integral_limit` 两个键失去实际意义 | `ki=0.05`、`integral_limit=2.0` | `ki=**0.4**`、`integral_limit=**3.0**` → 满幅 **1.20 m/s**（≈ P 满幅的 30 %） |
| ② | `derivative_filter_coef=0.2` 意味着新值权重 0.8，几乎不滤波；10 Hz 拍对 30 Hz 稀疏测距做差分，1 m 距离跳变即产生 `de/dt=−10` → D 项 **−1.0 m/s** 冲击 | `0.2` | **`0.6`**（新值权重 0.4，等效约 2 拍滞后），`kd=0.1` 保持 |
| ③ | `approach_velocity_limit_mps=3.0` 在测距有效域内**不可达**：纯 P+I 最大 `0.5×3.95 + 0.1 = 2.08 m/s`，只有 D 项同向才勉强摸到 | `3.0` | **`10.0`**（与 `controller.max_speed_mps` 同值，作硬顶） |
| ④ | **末端收敛偏慢**（仿真主观感受"3 m/s 上限反应慢"）：P 增益才是实际瓶颈 | `kp=0.5` | `kp=**1.0**` + `accel_limit.ax_mps2` `2.0→**3.0**`（见 §7.2） |

`kp` 的取值由纯 P 的制动自限性判据决定：

```
v = kp·e  ⇒  v²/(2·ax) ≤ e  ⟺  kp²·e ≤ 2·ax
原值 kp=0.5, ax=2.0  ⇒  0.25 × 3.946 = 0.99 ≤ 4.0    ✓（余量 4 倍，但慢）
现值 kp=1.0, ax=3.0  ⇒  1.00 × 3.946 = 3.95 ≤ 6.0    ✓（余量 52%）
若只提 kp 不提 ax（kp=1.0, ax=2.0）⇒ 3.95 ≤ 4.0      ⚠ 余量仅 1.4%，实测极易超调
```

这条判据已写成回归断言
`ConfigTest.VisualDistancePidRespectsBrakingEnvelopeAndIntegralAuthority`，
同时守住"积分满幅 ≥ P 满幅 25 %"和"接近上限 ≥ P+I 满幅"两条，防止后续随手调参。

**关于 ③ 的取舍（必须写清楚，避免误读成"现在能跑 10 m/s 接近"）**：

- 上限 `10.0` 是**硬顶**，不是目标速度。当前 `kp=0.5` 下 P 满幅只有 `1.98 m/s`，
  加减速限幅 `ax=2.0 m/s²` 后实际巡航约 **2.0 m/s**——上限提高**不改变实际接近速度**。
- 真正跑到 10 m/s 需要 `kp ≈ 2.5`，但制动距离 `10²/(2×2) = **25 m**`，
  远超双目有效域 7.95 m 与保持距离 4 m，**物理上不可能刹住**，因此不做。
- 副作用：`max_output_limit=10.0` 后，`PidController` 的条件积分（anti-windup）
  在实际工况下**永不触发**（输出永远到不了 10 m/s）。积分仍被 `integral_limit=3.0`
  硬钳位在 `±(ki·3.0)=±0.6 m/s`，不会发散；但若将来把 `ki` 再调大，需重新评估这一点。

**待办**：本次只改参数、未复跑 `--sitl-stage4-tune`。按 §7 的既定流程，
`d_exp_m` 从 10 m 改到 4 m 后本来就欠一次整定复跑，这组新增益同样需要在
4 m 目标下用 `tools/tune_report.py` 确认零过冲与收敛时间达标，之后才能上实机。

## 7.2 「输出上限截到 10 之后还是慢」——上限不是瓶颈，P 增益才是

2026-12-03 维护者反馈：仿真里接近段以 3 m/s 左右封顶，感觉反应慢，要求把输出上限放到 10。
把上限放到 10 是**必要但不充分**的，原因如下（这是实测与代码都能对上的链条）：

**① 限速链上真正卡住速度的是 P 项，不是上限。**

```
v = kp·e + ki·∫e + kd·de/dt
e ∈ [−3.60, +3.95]（d ∈ [0.40, 7.95]，d_exp = 4.0）
kp=0.5 时 P 满幅 = 0.5 × 3.95 = 1.98 m/s
```

所以旧上限 3.0 只在「积分饱和 + 目标快速远离」的少数拍才被撞到；**把上限改成 10
之后，普通接近段仍然只出 ~2 m/s**——上限不是瓶颈。

**② 末端收敛时间由 `1/kp` 决定，与上限无关。**

纯 P 闭环 `de/dt = −kp·e` 是一阶衰减，时间常数 `τ = 1/kp`：

| kp | τ | 从 e=3.95m 收敛到 e=0.2m 的耗时 |
|---|---|---|
| 0.5 | 2.0 s | **6.0 s** |
| 1.0 | 1.0 s | **3.0 s** |

这就是"慢"的来源，也让 `ax` 必须跟着提——`kp` 翻倍意味着同样误差下速度翻倍，
制动距离平方增长。

**③ 因此本次（同步调整，缺一不可）：**

| 键 | 原值 | 新值 | 理由 |
|---|---|---|---|
| `distance.kp` | 0.5 | **1.0** | 末端收敛 6.0s → 3.0s |
| `distance.ki` | 0.2 | **0.4** | 积分满幅须跟上新 P 满幅（0.4×3.0=1.2 m/s ≈ 30%） |
| `accel_limit.ax_mps2` | 2.0 | **3.0** | 保住制动包络余量到 52%；3.0 = `controller.max_accel_mps2`，再高也会被控制器限幅，无意义 |
| `distance.approach_velocity_limit_mps` | 3.0 | **10.0** | 维护者要求；作硬顶 |

新稳态满幅：P 3.95 + I 1.20 = **5.15 m/s** < 上限 10.0，上限仍不参与常规工况。

**④ 如果还想更快，下一步不该继续拧 kp，而应加制动包络。**

`kp` 再往上提会突破 `kp²·e_max ≤ 2·ax`（`ax` 已被控制器的 3.0 封顶），届时接近段
会在保持距离内刹不住。正确做法是给距离通道加一条**随剩余误差收缩的速度包络**：

```
v_cmd = min(kp·e + ki·∫e + kd·de/dt, √(2·ax·max(0, e)))
```

- 远端 `e=3.95 m` 时包络允许 `√(2×3×3.95) = 4.87 m/s`，比现在的 P 项更快；
- 近端包络自动收缩到 0，**物理上不可能冲过保持距离**；
- 这样 `kp` 可以设到 2.0 甚至更高，由包络兜底，不再受 `kp²·e_max` 约束。

`approach_speed_law.cpp` 里的 `BrakingSpeed()` 就是这条曲线的现成实现，
S5 已经用它跑通了实机，直接用同一套数学不会引入新风险。属于代码改动（约 30 行 + 用例），
本次未做，留作下一步。

## 2026-12-03 P1-07 修复（降级恢复猛冲 / 无距离闪烁 / 非对称抗饱和）

- **降级即复位**：`FinishAndLog` 在模式切到 `kDegradedHold` 时调用
  `ResetInternalControllers()`（PID 全清 + 航向/垂直/前向速率限幅器全清）。
  原实现只在「判丢刹车」入口复位，姿态/视觉超龄降级恢复后会用降级前的
  积分与限幅器状态**猛冲**。
- **无距离闪烁清微分**：距离通道不可用分支由 `distance_pid_.ResetIntegral()`
  改为 `distance_pid_.Reset()`（连微分历史一起清）。原实现保留
  `prev_error_`，闪烁恢复瞬间 `(e − e_prev)/dt` 产生 D 项尖峰。
- **非对称 anti-windup**：`PidParams` 新增 `min_output_limit` / `max_output_limit`；
  `BuildDistancePidParams` 按 `retreat_velocity_limit_mps` 与
  `approach_velocity_limit_mps` 分别设定。原实现把对称限幅取两者较大值
  （前 3 / 后 1 m/s 时取 3），后退段在 `[-3,-1]` 区间**不触发** anti-windup，
  积分持续卷绕。
- 回归用例：`StaleDegradationResetsPidAndLimiters`、
  `PidControllerTest.AsymmetricLimitsTriggerAntiWindupAtNegativeBound`。


## 7.2 S7 测距失效退出门限收紧到 1000 ms（2026-12-04）

**改动**：`handover.distance_lost_ms` 3000 → **1000**（`config.handover.distance_lost_ms` 代码默认值同步）。

**动机**：目标跑出双目量程（`disp_min_px=8` → `z_max = 63.5665/8 = 7.95 m`）后，距离通道的
两层判据会串成一段"空转"：

```text
t=0          超出量程 → latest_distance_->valid=false
t=0~500ms    仍用 last_valid_distance_（含 P2 的最近有效窗口），按最后有效距离给 ≈3.95 m/s
t=500ms      distance_stale_ms(500) 到点 → no_distance_action=slow_approach → 定速 0.5 m/s
t=500~3000ms 定速 0.5 m/s 爬行   ← 旧值下这 2.5 s 基本没在追
t=3000ms     distance_lost_ms 到点 → 退出 S7 回 S5，S5 的 ApproachSpeedLaw 才能用 10 m/s
```

收紧到 1000 ms 后，爬行段缩到 0.5 s，目标甩出量程约 1 s 就交回 S5 用接近速度律追。

**为什么不是更短（比如 500 ms）**：`handover.distance_lost_ms` 必须与
`visual_tracking.control.distance_stale_ms`（500 ms）保持**至少 2 倍层级余量**。
两者语义不同——前者是"这一帧距离不新鲜了（切定速）"，后者是"测距彻底不可用（放弃 S7）"。
若两者相等或倒挂，刚判超龄就立刻退 S7，层间没有缓冲，目标在量程边缘抖动时
S7↔S5 会反复切换；而 S5 是估计引导（精度低于视觉末段伺服），频繁切回反而更差。

该约束已写成断言：`ConfigTest.VisualDistancePidRespectsBrakingEnvelopeAndIntegralAuthority`
的第 ④ 条（`distance_lost_ms ≥ 2 × distance_stale_ms`）。

**代价**：S7 驻留时间上限从 3 s 降到 1 s，对"目标在 8 m 边缘进进出出"的场景更敏感。
若实机出现 S7↔S5 抖动，按 `docs/故障排查手册.md` §19.2 查，优先调回
`distance_lost_ms=2000` 而不是去掉这条判据。

## 7.2 SITL 数据驱动的两处修复（2026-12-04）

整定装置 `--sitl-stage4-tune --tune-script full` 加了两组新 CSV 列
（`pid_valid,distance_error_m,pid_p_mps,pid_i_mps,pid_d_mps,pid_integral,pid_raw_mps,pid_saturated`），
由 `PidController::LastTerms()` → `ControlOutput::distance_pid_terms` →
`MissionStateMachine::LastVisualDistancePidTerms()` 透传到 CSV。
**调参必须先看这组数**，只看 `intent_vx` 分不清是 P 不够、I 顶着还是 D 在抖。

### 7.2.1 积分分离（`integral_separation_m`）

**数据（第一次跑，kp=1.0、无限幅改动）**：

| t | e (m) | P (m/s) | I (m/s) | ∫e | raw | vx |
|---|---|---|---|---|---|---|
| 32.0 s | +8.73 | +8.73 | +0.35 | +0.87 | +9.08 | +0.30 |
| 32.6 s | +8.03 | +8.03 | **+1.20** | **+3.00** | +9.16 | +2.10 |
| 35.6 s | +3.11 | +3.11 | **+1.20** | +3.00 | +4.12 | +4.12 |
| 37.5 s | −0.69 | −0.69 | **+1.14** | +2.85 | +0.25 | +0.25 |
| 38.1 s | −1.48 | −1.48 | **+0.80** | +2.00 | −0.76 | −0.76 |

**1.2 s 内积分就打满 ∫e=3.00 并锁死**，之后过冲到 e=−1.48 时 I 仍在 **+0.80**
（占此时 P 的 54%）反向拖慢恢复。全程 `pid_saturated=0`——**条件积分（anti-windup）
根本没被触发**，因为它只在"输出饱和"时生效，而上限是 10 m/s、raw 只有 9.1。

**修复**：新增 `PidParams::integral_separation_error`，`|error|` 超过门限时**冻结**
积分累积（已积累的保留）。生产/SITL 设 `integral_separation_m = 1.0`。
这是抗饱和的第三道防线：条件积分管"输出饱和"，积分限幅管"绝对上界"，
积分分离管"大误差阶段不该积分"。

### 7.2.2 制动包络（速度上限随剩余误差收缩）

```cpp
envelope = √(2·ax·|Δd|)        // 可用制动距离就是剩余误差本身
forward_cap  = min(approach_velocity_limit_mps, envelope)
retreat_cap  = min(retreat_velocity_limit_mps, envelope)
```

与 P 增益是**两条独立防线**：P 靠增益线性收缩，包络给物理可达上界。
只当 `|Δd| > 2·ax`（即 >6 m）时包络才低于 P 项，所以**生产误差域（≤3.95 m）内它不改变既有行为**；
它治的是 SITL 装置"在 18.6 m 就进 S7"的远距起点，以及任何未来的远距瞬态。

### 7.2.3 视线俯仰角去姿态耦合（垂直通道）

**数据（第二次跑，已加积分分离/包络，垂直通道仍压地触发安全回收）**：

| t | up_self | α_cam | vz 指令 |
|---|---|---|---|
| 35.5 s | 1.24 m | −0.8° | −0.09 |
| 36.1 s | 1.25 m | **+6.0°** | **+0.60** |
| 36.7 s | 0.85 m | **+6.9°** | **+0.69** |
| 37.3 s | 0.48 m | +3.5° | +0.35 |

真实高度误差在这些时刻只有 ±0.25 m，但 α_cam 却在 1 s 内从 −0.8° 跳到 +6.9°：
**减速时俯仰回正，相机光轴跟着抬起，目标落在画面下方 → 被误判成"目标在下方"→ 下压**。
纯 P(α_cam) 无法区分"目标真在下方"与"机体抬头"。

**修复**：把视线方向从相机系用当前姿态旋到局部 NED，再取真实俯仰角（下正，符号不变）：

```
相机系(右/下/前) → 机体 FRD:  (bx,by,bz) = (cam_z, cam_x, cam_y)，取单位前向 ⇒ (1, tanβ, tanα)
机体 → NED:                   R = Rz(yaw)·Ry(pitch)·Rx(roll)（与 perception::VisualCameraToLocalNed 同一约定）
α_ned = atan2(d_ned, hypot(n_ned, e_ned))
```

航向通道仍用**机体系**相对方位角 β（它本来就是相对量，换成 NED 绝对方位角会破坏相对转角的语义）。

**修复后**：`dwell_static` + `step_lateral` 全程高度 **0.98~1.02 m**、vz 噪声 ±0.02 m/s；
`step_vertical` 的 1→2→1→4 m 阶跃全部到位（tune_report 垂直通道 **0 项 FAIL**，此前是压地回收）。

**注意（2026-12-04 更正）**：当时"航向通道仍用机体系相对方位角 β"的取舍是错的
——相对量并不等于可以保留横滚污染。2026-12-04 已改为 NED 相对方位角，见 §7.4。

### 7.2.4 效果汇总（同一套脚本，三次跑对比）

| 指标 | 首次（kp=1.0 无修复） | 加分离+包络 | +α 解耦（最终） | 门槛 |
|---|---|---|---|---|
| 距离过冲 | **1.59 m** | 1.59 m（未变，垂直先回收） | **0.35~0.39 m** | ≤0.30 m |
| 距离收敛 | — | — | 2.30~3.45 s | ≤8 s |
| 距离稳态误差 | — | — | 0.02~0.04 m | ≤0.3 m |
| 垂直通道 | 压地 0.29 m → 安全回收 | 同左 | **全部 PASS** | — |
| 航向通道 | — | — | 2 项边际 FAIL（4.02/4.80 s、变号 2） | ≤4 s / ≤1 |

**剩余问题（均与本次改动无关或未收敛）**：

1. 距离零过冲差 0.05~0.09 m 未达标 → 下一轮可试 `integral_separation_m` 1.0→0.5，
   或 `derivative_filter_coef` 0.6→0.75；不要再动 `kp`（已贴制动包络上沿）。
2. 航向 2 项边际 FAIL：`heading.gain` 本次未改（仍 0.9），属既有边际，需单独整定。
   2026-12-04 复核：这是纯 P 的**结构性**时间常数（τ=1/0.9=1.11 s，21.8° 阶跃
   按 `τ·ln(β0/0.5)` 预测 4.19 s，实测 4.02 s）。PI 治的是匀速静差、不改善阶跃
   收敛；要收掉它应提 `gain`（见 §7.4）。
3. `target_expiry`（目标过期 → 停发 → PX4 退出 Offboard）阶段超时：状态机在目标过期后
   进了 **S12 返航**并持续发位置意图，PX4 因此留在 Offboard。这与本次改动无关
   （`distance_lost_ms` 恢复 3000 后现象不变），是**脚本前提与 S12 语义的冲突**，
   需要维护者裁决：是脚本应当接受"S12 返航"（改为检查返航意图而不是停发），
   还是状态机在目标过期时不该进 S12。

## 7.3 终段过冲的定位与"无法靠调参解决"的结论（2026-12-04 第 3~5 轮）

### 7.3.1 逐拍数据把锅从 PID 上摘掉

`step_range` 最差段落（第 4 轮，min=9.63 m，门槛 9.70）：

| t | range | e | P | I | D | **下发 vx** |
|---|---|---|---|---|---|---|
| 268.0 | 12.02 | +2.03 | +2.03 | −0.02 | −0.05 | +1.96 |
| 268.8 | 10.84 | +0.84 | +0.84 | +0.00 | −0.16 | +0.68 |
| 269.3 | 10.08 | +0.16 | +0.16 | +0.04 | −0.16 | **+0.04** |
| 269.4 | 9.98 | +0.01 | +0.01 | +0.04 | −0.09 | −0.04 |
| 269.8 | 9.66 | −0.39 | −0.39 | +0.02 | −0.11 | **−0.48** |
| 270.0 | **9.63** | −0.44 | −0.44 | +0.00 | −0.05 | −0.49 |

**e→0 时 PID 输出已经压到 +0.04 m/s，但飞机仍以约 0.75 m/s 惯性前冲 0.45 m**，
直到 e 变负、靠 P 反向拉才刹住。这是 **PX4 速度跟踪滞后（约 0.5 s）**，不是控制律缺陷。
三轮调参对照也印证：`ki` 0.4→0.25 只把 9.61 改善到 9.67（+6 cm），积分项此时只有 ±0.04。

### 7.3.2 试过但不奏效：把滞后塞进制动包络

尝试过 `v ≤ −ax·t_lag + √((ax·t_lag)² + 2·ax·|Δd|)`（`velocity_lag_s=0.5`）。**结果更差**：
过冲 9.61/9.62/9.62（未改善），且垂直收敛 8.10 s、航向 4.30 s 均变慢。

原因：`kp=1.0` 时 P 项在 `|e| ≤ 3 m` 内本来就低于任何包络（e=1.0 时 P=1.0，含滞后包络=1.37），
**包络根本绑不上**。该键保留（默认 `0.0` = 退化为纯运动学 `√(2·ax·|Δd|)`），仅在未来
把 `kp` 提到 1.2 以上、P 项超过包络时才会生效。

### 7.3.3 结论与两条真正可行的路径

**终段 0.35~0.39 m 过冲无法通过调整 `kp/ki/kd/限幅/包络` 消除**——控制律在 e→0 时已经
给出正确指令，余量全在执行机构滞后。要收掉它只有两条路，都需要单独一轮：

1. **D 项提前量（调参）**：把 `kd` 提到 0.4 量级，使 `D = −kd·(接近速度)` 在 2 m/s 时
   给出 −0.8 m/s 的提前制动。**风险**：SITL/生产的阶跃段与野值会让 `de/dt` 瞬时到 30~50 m/s，
   必须同时对 `de/dt` 做限幅（例如 `|de/dt| ≤ 5 m/s`）才能用，否则阶跃瞬间输出会被打满。
2. **喂入实测接近速度（改代码）**：`ControlSnapshot.velocity_x_mps` 目前**从未被填充**
   （保留字段）。填进去后按「实测合速度 + 剩余距离」计算显式刹车指令（与 S5
   `ApproachSpeedLaw::GuardedBrakingSpeed` 同一思路），可在指令层面补掉滞后。

判定线不变（`tune_report.py` 的 `DIST_OVERSHOOT_MARGIN_M=0.3`）。当前实测 0.35~0.39 m
属**已知不达标**，上实机前必须收掉或由维护者重新裁决该阈值（注意：生产 `d_exp=4 m`，
同样 0.3 m 的固定余量占保持距离 7.5%，比 d_exp=10 m 时严格得多，不能直接沿用）。

## 7.4 角度通道去横滚耦合 + PI（2026-12-04）

### 7.4.1 航向误差角：相机系 β → NED 相对方位角

相机固连机体，像素横向偏移里混着高度方向的投影。目标真方位 ψ、真仰角 θ、
机体横滚 φ（俯仰/航向取 0）时：

```text
β_cam = atan(d_y/d_x) = −atan(sinφ·tanθ)      ← 旧实现直接把它当航向误差
```

| 横滚 φ（θ=10°） | β_cam | 4 m 处瞄准偏差 |
|---|---|---|
| 10° | 1.75° | 0.12 m |
| 20° | 3.45° | 0.24 m |
| 30° | 5.04° | 0.35 m |

旧实现在目标真方位 0 时也要转 `0.9×β_cam`（20° 横滚 → 3.1 dps），闭环停在
β_cam=0，于是**真方位残差 = atan(tanφ·tanθ)**（20°: 3.67°、30°: 5.81°），
比表里还大一点。修法与 α 完全同一套旋转：取视线在 NED 下的方位角减当前航向。

**为什么整定场景测不出**：装置把主目标固定在 `up=1.0 m`、与悬停同高
（`px4_link_smoke.cpp` 的 `kTuneBaseTargetUpM`），`step_lateral` 只激励 β、
`step_vertical` 只激励 α，`sinφ·tanθ≈0`，且两通道从不交叉激励——横滚再大
也乘不出误差。回归用例：`HeadingIsDecoupledFromBodyRoll`
（roll=20°、仰角 10°、真方位 0 → yaw_rate=0、vz=−10°）。

### 7.4.2 两个角度通道 P → PI

速率型输出要求"非零角速率 ⇒ 非零角度"，纯 P 跟匀速目标必然留固定偏差：

| 通道 | 纯 P 稳态偏差 | 量级 |
|---|---|---|
| 航向 | β_ss = ω/gain | 10 dps（4 m 处 0.7 m/s）→ 11.1° |
| 垂直 | α_ss = v_down/gain | 下降 1 m/s → 10°（下缘只剩 +10.56°） |

改成 `PidController`（P+I，速率型输出），配置键：

| 键 | 值 | 含义 |
|---|---|---|
| `heading.integral_gain` | 0.25 | dps per 度·秒 |
| `heading.integral_limit` | 120 | ∫β dt 钳位（度·秒），积分项满幅 30 dps |
| `vertical.integral_gain` | 0.05 | m/s per 度·秒 |
| `vertical.integral_limit` | 40 | ∫α dt 钳位，积分项满幅 2.0 m/s |

省略这两个键 = 0 = 纯 P（既有配置/回滚路径行为逐值不变，`ConfigTest` 已锁）。
闭环阻尼：航向 ζ≈0.9（ωn=√ki=0.5 rad/s），垂直 4 m 处 ζ≈0.85（10 m 处 ≈0.54，
整定装置是 10 m，SITL 复跑时注意过冲）。**变化率限幅在 PID 之后**，条件积分
看不到 slew 饱和，靠 `integral_limit` 兜底（slew 走完 30 dps 只需 0.5 s）。

用例：`HeadingIntegralRemovesConstantRateOffset`、
`VerticalIntegralRemovesConstantDescentOffset`（理想一阶对象 + 匀速目标
200 拍，末拍偏差 <0.3° / <0.1 m）。

### 7.4.3 已知边界与未完成

1. **降级即复位**（P1-07）会抹掉刚学到的积分：视觉超龄 200 ms 再恢复，匀速目标
   的偏差会重新出现约一个积分时间常数（航向 ≈ kp/ki = 3.6 s）。是否对
   `kVisionStale` 保留角度积分，等实机遮挡数据裁决；当前保守地全复位。
2. **PI 不改善阶跃收敛**：阶跃时间由 τ=1/gain=1.11 s 决定（21.8° 阶跃按
   `τ·ln(β0/0.5)` 预测 4.19 s，实测 4.02 s）。要收掉 tune_report 的航向边际
   FAIL 应提 `gain`（0.9→1.5~2；延迟 0.3 s 时相位裕度 75°→56°，仍安全），
   需 SITL A/B。
3. **整定剧本缺斜坡段**：现有 `step_lateral` 是阶跃并在每级保持，目标停住后
   纯 P 也收敛到 β=0，**测不出 7.4.2 的收益**。需新增 `ramp_lateral` /
   `ramp_vertical`（目标 0.7~1.0 m/s 匀速横移/下降，末 2 s 量稳态偏差；
   纯 P 预期 8~16°，PI 预期 <1°）后才能出 SITL 证据，上实机前必须补。
