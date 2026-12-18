# PX4 1.17.0 SITL 分级测试

## 1. 目标与安全边界

在真实 Pixhawk 拆桨测试前，通过 PX4 SITL 验证 `Px4Link` 的 UDP 通信和
`SET_POSITION_TARGET_LOCAL_NED` 编码。

当前只开放第 1 阶段：

```text
UDP 连接 → 心跳/遥测 → 持续发送零 NED 速度 → 不切 Offboard → 不解锁
```

程序强制要求 `transport=udp` 才接受 `--sitl-zero-velocity`，因此该参数无法误用于香橙派
`/dev/ttyS1` 真实串口。

## 2. 配置

使用 `config/px4_sitl.json`：

```json
"transport": "udp",
"udp": {
    "bind_address": "127.0.0.1",
    "bind_port": 14540,
    "remote_address": "127.0.0.1",
    "remote_port": 14580
}
```

常规硬件配置 `config/config.json` 保持 `transport="serial"`，两者禁止混用。

## 3. 启动 PX4 SITL

在 PX4-Autopilot v1.17.0 仓库中启动适合当前机型的仿真目标。多旋翼初测可使用官方 x500：

```bash
make px4_sitl gz_x500
```

等待 PX4 shell 和仿真器稳定。若本机没有该仿真环境，先按 PX4 1.17 官方文档安装依赖，
不要改用真实飞控代替此阶段。

在 PX4 shell 中检查：

```text
mavlink status
```

应存在向 UDP 14540 发送的 Onboard/API 链路。若端口不是 14540/14580，以实际 status 为准修改
`config/px4_sitl.json`，不得猜测。

## 4. 第 0 阶段：只读 UDP 链路

另开终端，在本工程执行：

```bash
cmake -S . -B build
cmake --build build --target px4_link_smoke -j$(nproc)
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 10
```

期望：

- HEARTBEAT PASS；
- 固件版本/遥测可接收；
- ACK 无超时；
- 退出码 0。

### 4.1 第 0 阶段实测结果（2026-08-27）

```text
时长：10 秒
总接收：2665
ACK：10，超时 0
链路错误：0
版本/落地/全局位置/局部位置/姿态/GPS/电池/Home：PASS
RC：未收到（SITL 未注入 RC）
```

UDP 14540/14580、PX4 1.17.0 版本和完整仿真遥测均验证成功，第 0 阶段通过。

## 5. 第 1 阶段：零速度流，不切模式

确认第 0 阶段通过后执行：

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 10 \
  --sitl-zero-velocity
```

程序行为：

- 以 10Hz 发布 `Px4Setpoint` 零 NED 速度；
- `Px4Link` 以配置的 20Hz 发送 `SET_POSITION_TARGET_LOCAL_NED`；
- frame=`MAV_FRAME_LOCAL_NED`；
- 位置/加速度/yaw/yaw rate 全部 ignore，仅 vx/vy/vz 生效；
- 不发送模式命令，不解锁；
- 结束前发布 `valid=false` 并停止设定值流。

最终应出现：

```text
[PASS] SITL 零速度设定值已发送
设定值发送数: 约 180~200（连接建立时间会造成少量差异）
结果: 基础 PX4 链路通过
```

### 5.1 第 1 阶段应用侧实测结果（2026-08-27）

```text
时长：10 秒
SET_POSITION_TARGET_LOCAL_NED 发送：172 条
模式：4/3 AUTO/LOITER，全程未变化
armed：false
接收目标消息：2600
ACK：10，超时 0
链路错误：0
```

应用侧已通过；还需完成下面的 PX4 内部 topic 确认，才算第 1 阶段完整通过。

## 6. PX4 侧确认

测试运行期间在 PX4 shell 中检查：

```text
mavlink status
listener trajectory_setpoint 1
```

预期 `trajectory_setpoint` 速度为零或接近零。若当前 PX4 版本的内部 topic 名称不同，以
PX4 shell `listener`/`uorb top` 实际输出为准并记录，不凭记忆修改代码。

飞行模式应保持原模式，不能因为第 1 阶段自动进入 Offboard。

## 7. 验收与后续阶段

第 1 阶段验收条件：

- UDP 心跳稳定；
- `SetpointSendCount > 0`；
- PX4 侧确认收到零速度 target；
- 未切换 Offboard；
- 未解锁；
- 停止后设定值不再增长；
- 无链路错误。

第 1 阶段 PX4 侧已确认新鲜 `offboard_control_mode`：`velocity=true`，其余控制层级均 false。
`trajectory_setpoint` 被当前 AUTO/LOITER 发布器覆盖，读取到的是任务轨迹；这不影响 MAVLink
输入类型确认，数值将在进入 Offboard 后由该模式消费时验证。

## 7. 第 2 阶段：切换 Offboard，但保持 disarmed

第 1 阶段通过后执行：

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 15 \
  --sitl-offboard-disarmed
```

程序先持续发送零 NED 速度至少 2 秒，再通过 `MAV_CMD_DO_SET_MODE` 请求 PX4 main mode 6
（OFFBOARD）。安全门禁：仅 UDP 可用，程序不发送 ARM 命令，并持续检查 `armed=false`。

验收：

- 模式从 `4/3` 变为 `6/0`；
- 最终报告 `PX4 已进入 Offboard=PASS`；
- 全程 `armed=否`；
- `trajectory_setpoint.velocity=[0,0,0]`；
- ACK 无超时、链路无错误。

### 7.1 第 2 阶段实测结果（2026-08-27）

PX4 内部确认：

```text
offboard_control_mode: velocity=true，其余控制层级=false
trajectory_setpoint:
  position=[nan,nan,nan]
  velocity=[0,0,0]
  acceleration=[nan,nan,nan]
  yaw/yawspeed=nan
```

50 秒应用结果：

```text
模式：4/3 → 6/0 OFFBOARD
MAV_CMD_DO_SET_MODE ACK：command=176 result=0
设定值：876 条
armed：全程 false
总接收：12871
ACK：11，超时 0
链路错误：0
```

第 2 阶段完整通过。

## 8. 第 3A 阶段：SITL 解锁，始终零速度

第 2 阶段通过后执行：

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 20 \
  --sitl-arm-zero-velocity
```

程序顺序：

1. 零 NED 速度预发送至少 2 秒；
2. 请求并确认 OFFBOARD 6/0；
3. 仅在 connected、landed、local position、attitude 均有效时发送 ARM；
4. 以 heartbeat `armed=true` 确认解锁，不以 ACK 代替状态；
5. 全程持续零速度，不发送位置/非零速度/起飞；
6. 记录解锁期间三维最大位移，并保持 armed 5 秒；
7. 5 秒到期立即发送 DISARM，必须早于 PX4 `COM_DISARM_PRFLT` 自动上锁；
8. 继续零速度，等待 DISARM ACK accepted 和真实 `armed=false`；
9. 确认上锁后停止设定值和链路。

安全门禁：该参数只允许 `transport=udp`，最短时长 10 秒，不能与其他 SITL 阶段参数共用。
串口配置会在启动前被拒绝。

验收报告必须全部 PASS：

```text
Offboard 模式请求已入队
PX4 已进入 Offboard
ARM 请求已入队
PX4 已确认 armed
armed 零速度保持 5 秒
主动 DISARM 前未被自动上锁
DISARM 请求已入队
PX4 已确认 disarmed
```

如果 SITL 从上次测试遗留在 OFFBOARD，本轮仍必须重新发送 mode 命令并获得本轮
`command=176 result=ACCEPTED` 后才 ARM，禁止仅凭初始 mode=6 跳过顺序。ARM/DISARM 报告会分别
显示 ACK received、ACK accepted 和真实 armed 状态。

首次成功解锁实测中，PX4 在约 10 秒后执行 `Disarmed by auto preflight disarming`，这是
未起飞时的预解锁自动上锁保护。程序已改为 armed 5 秒后主动 DISARM，避免把自动上锁误判为
本程序的 DISARM 效果。

如果 ARM 被拒绝，检查 `command=400` ACK 和 PX4 preflight 日志，不得使用 force arm 绕过检查。

### 8.1 第 3A 阶段实测结果（2026-08-28）

```text
Offboard/ARM/DISARM ACK：全部 received + accepted
真实 armed：确认
零速度 armed 保持：5 秒
主动 DISARM 前自动上锁：未发生
真实 disarmed：确认
设定值：146 条
最大三维位移：0.025746 m
总接收：2297
ACK：13，超时 0
链路错误：0
```

PX4 shell：

```text
Armed by external command
Disarmed by external command
```

第 3A 完整通过。测试结束后 `Connection to mission computer lost` 是测试程序正常停止链路后的
预期告警。

## 9. 第 3B 阶段：SITL 相对起飞 1m、悬停和降落

第 3A 通过后执行：

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 30 \
  --sitl-takeoff-land
```

固定流程和边界：

1. 零 NED 速度预发送至少 2 秒；
2. 本轮 Offboard ACK accepted 后 ARM，并以 heartbeat 确认 armed；
3. 第一次 armed 且 local position 有效时锁定起点，不使用固定原点；
4. 位置目标固定为 `[start_x, start_y, start_z-1m]`，即 NED 向上 1m；
5. 高度误差不超过 0.15m、水平漂移不超过 0.30m、垂速不超过 0.30m/s 时开始计时；
6. 连续稳定悬停 3 秒后停止 Offboard setpoint，并请求 PX4 `AUTO.LAND`（4/6）；
7. AUTO.LAND ACK accepted 且 `landed=true` 后主动 DISARM，确认 `armed=false`；
8. 超时或安全限制触发时也优先请求 AUTO.LAND，禁止空中直接 DISARM。

硬安全门禁：

- 仅允许 UDP；串口配置启动前拒绝；
- 与其他 SITL 阶段参数互斥；
- 最短时长 20 秒，建议 30 秒；
- 起飞高度不可通过命令行扩大，固定 1m；
- 最大允许相对高度 1.30m；
- 最大允许水平漂移 0.50m；
- armed 飞行期间连接、Offboard、本地位置或姿态失效会触发安全回收；
- 未确认 landed 时不会发送 DISARM；
- 不使用 force arm，不发送水平运动目标。

验收报告必须全部 PASS：

```text
相对起飞目标已建立
达到相对 1m 高度
目标高度稳定悬停 3 秒
AUTO.LAND 请求已入队/ACK accepted
PX4 已确认 landed
飞行未触发高度/漂移安全回收
主动 DISARM 前未被自动上锁
DISARM ACK accepted
PX4 已确认 disarmed
```

PX4 shell 预期：

```text
Armed by external command
... AUTO LAND ...
Disarmed by external command
```

### 9.1 第 3B 阶段实测结果（2026-08-28）

```text
最大相对高度：0.975826 m
最大水平漂移：0.0639602 m
解锁期间最大三维位移：0.976025 m
设定值：231 条
总接收：4897
ACK：14，超时 0
链路错误：0
```

全部阶段验收 PASS，真实模式切换为 AUTO.LAND 4/6。PX4 shell：

```text
Armed by external command
Takeoff detected
Landing detected
Disarmed by external command
```

第 3B 完整通过。

## 10. 第 3C 阶段：SITL 受限水平运动和返回

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 40 \
  --sitl-horizontal-motion
```

固定流程：

1. 沿用第 3B 的零速度预发送、Offboard、ARM 和相对起飞 1m；
2. 在目标高度连续稳定悬停 3 秒；
3. 切换本地 NED 速度目标 `[vx,vy,vz]=[0.5,0,0]m/s`，固定持续 2 秒；
4. 切换零速度，水平速度与垂速均不超过 0.20m/s 并连续稳定 1 秒后判定制动完成；
5. 切回位置目标 `[start_x,start_y,start_z-1m]` 返回起飞点上方；
6. 水平误差不超过 0.20m、高度误差不超过 0.15m、速度不超过 0.20m/s，连续稳定 2 秒；
7. 请求 AUTO.LAND 4/6，确认 landed 后主动 DISARM。

硬限制：北向速度和运动时间不可配置扩大；**制动完成**北向位移须在 0.70~1.30m（速度命令
结束瞬间的位移仅作加速响应诊断，不作为最终位移验收）；全程最大
北向位移 1.50m、东西向偏差 0.30m，运动开始后相对高度必须保持 0.65~1.30m。连接、
Offboard、位置、姿态或限制异常均优先 AUTO.LAND，未 landed 禁止 DISARM。

验收新增：

```text
北向 0.5m/s 运动已开始
北向运动持续 2 秒
零速度制动完成
已返回起飞点上方
速度命令结束北向位移: ...
制动完成北向位移: ...
最大北向位移: ...
最大东西向偏差: ...
```

### 10.1 第 3C 阶段实测结果（2026-08-28）

```text
速度命令结束北向位移：0.582914 m
制动完成北向位移：1.02714 m
最大北向位移：1.02865 m
最大东西向偏差：0.0695659 m
最大相对高度：1.00696 m
设定值：391，接收：6701，ACK：14，超时：0，链路错误：0
```

全部验收 PASS。仿真视觉上运动短促，是由于 2 秒速度脉冲以及位置→阶跃速度→零速度→返回
位置的连续切换；实际位移约 1.03m。该阶段用于验证控制链路和边界，不代表最终任务轨迹的
平滑策略；生产控制需增加加速度/jerk 限制或速度斜坡。

## 11. 第 3D 阶段：SITL Offboard setpoint 丢失保护

运行前在 PX4 shell 记录实际参数，不得猜测：

```text
param show COM_OF_LOSS_T
param show COM_OBL_RC_ACT
```

本工具从发布 `valid=false` 起最多等待 10 秒退出 Offboard；测量值还包含机载端最多约 0.5 秒
setpoint 缓存清除时间。若实际 `COM_OF_LOSS_T` 接近或超过 9 秒，先不要运行，需调整测试等待
上限而不是修改飞控安全参数。

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 35 \
  --sitl-offboard-loss
```

固定流程：起飞至 1m 并稳定 3 秒，发布 `valid=false` 且停止刷新 setpoint；保持 MAVLink
HEARTBEAT 和遥测链路，确认 PX4 在 10 秒内从 6/0 退出并稳定 1 秒，记录反应时间和保护模式。
随后程序统一请求 AUTO.LAND 4/6，确认 landed 后主动 DISARM。这样只切断控制设定值，不切断
整个机载电脑 UDP 链路，可单独验证 Offboard loss。

硬门禁：仅 UDP、与其他阶段互斥、最短 25 秒；停止请求后只容许通信线程竞态额外发送不超过
2 条缓存 setpoint；连接/位置/姿态/高度/漂移异常仍触发 AUTO.LAND；未 landed 禁止 DISARM。

验收新增：

```text
已主动停止 Offboard setpoint
PX4 已退出 Offboard
退出 Offboard 后模式稳定 1 秒
停止后设定值发送已停止
Offboard 丢失反应时间: ... ms，保护模式: main/sub
```

### 11.1 第 3D 阶段实测结果（2026-08-28）

```text
停止 setpoint 后额外发送：0 条
退出 Offboard 反应时间：1270 ms
观测保护模式：4/5
最大相对高度：0.968808 m
最大水平漂移：0.0514454 m
设定值：224，接收：5155，ACK：14，超时：0，链路错误：0
```

PX4 成功退出 6/0 并稳定 1 秒，随后程序统一切 AUTO.LAND 4/6、landed、主动 DISARM，全部
验收 PASS。实测参数：

```text
COM_OF_LOSS_T = 1.0000
COM_OBL_RC_ACT = 0
```

1270ms 比配置的1秒多约270ms，包含 commander切换、HEARTBEAT上报和应用采样延迟，符合预期。
PX4 1.17.0 源码确认：`COM_OBL_RC_ACT=0`定义为Position mode，custom 4/5定义为AUTO/RTL。
`fromOffboardLossActParam()`先请求FallbackPosCtrl/POSCTL；`checkModeFallback()`在POSCTL不可用时
依次降级到ALTCTL、STAB，对`manual_control_signal_lost`执行人工控制丢失回退，最后若目标模式
仍不可运行则强制AUTO_RTL。本次没有人工控制输入，因此4/5 AUTO/RTL是PX4的确定性安全降级，
不是`COM_OBL_RC_ACT`未生效。

任何阶段未通过都不得进入真实 Pixhawk 控制测试。

## 12. 第 4 阶段：FlightController 执行层门禁（G2）

第 3D 通过后执行（`--config config/px4_sitl.json` 必须使用 UDP 配置）：

```bash
./build/px4_link_smoke \
  --config config/px4_sitl.json \
  --duration 90 \
  --sitl-stage4-controller
```

与第 0~3D 的区别：工具不再直接发布 `Px4Setpoint`，而是装配真实 `FlightController`
（`controller` 配置节，字段/默认值与 `config/config.h` 同源，本工具只解析不链接
drone_config），把脚本化 `ControlIntent`（每 100ms，带 `reason_code` bit31 控制权
请求位）交给控制器门禁链与限幅流水线，再经 `Px4Link` 下发；验收只取 PX4 遥测与
控制器公开诊断计数器。

固定流程：

1. 连接建立后注入零速度引导流（≥2 秒且 ≥20 条，见下）→ 请求 `DO_SET_MODE` 6/0 →
   本轮 ACK accepted 且真实 6/0 → 在 landed + 位置/姿态有效条件下 ARM；
2. 确认 armed 后控制器授权链全通转 ACTIVE，工具停止引导流并确认控制器接管供流；
3. 位置引导意图起飞至相对起飞 1m（起点锁定同 3B，不使用固定原点），稳定悬停 3 秒；
4. 零速度意图保持 3 秒，最大水平漂移 < 0.10m；
5. 北向 2m/s 阶跃意图：爬升斜率 ≤ `max_accel_mps2`×1.2（300ms 窗口），
   稳态速度 = min(2, `max_speed_mps`) ±0.25m/s；
6. 停止发布意图（超龄注入）→ 控制器转 COAST 零速刹车，速度过零时间 < `coast_timeout_ms`；
7. 持续停发 → 控制器转 IDLE 停发（`valid=false`）→ PX4 在 2.2s 内退出 Offboard
   （COM_OF_LOSS_T 1.0s + HEARTBEAT 1Hz 相位 ≤1s + 余量；2026-10-14 前为 1.3s，
   实测该测法受心跳相位支配随机失败，八月基准 1270ms 与当日 1999ms 同为相位样本）；
8. 立即请求 AUTO.LAND 4/6 → 确认 landed → 主动 DISARM。

进入 Offboard 的次序说明（引导流）：PX4 要求进入 Offboard 前已有 setpoint 流（第 3A
纪律），而控制器授权链要求 armed + Offboard(6/0) 才发布，二者构成死锁。工具在接管前
直接向控制器输出主题注入零速度引导流（控制器 IDLE 不发布，无冲突），控制器 ACTIVE
接管后即停注（停注后 `SetpointSendCount` 继续增长证明控制器供流）。生产侧“谁负责
ARM/进入 Offboard”仍未接线（状态机命令接口当前仅捕网执行器），属后续任务；
本阶段实跑时顺带记录 PX4 是否接受“无预流直接切 Offboard”，作为生产接管次序的输入。

硬门禁：仅 UDP、与其他阶段参数互斥、最短 60 秒；相对高度 ≤1.30m；阶跃前水平漂移
≤0.50m；阶跃/停发段北向 ≤6.0m、东西 ≤1.0m、高度 ≥0.50m；连接/位置/姿态失效或
非预期退出 Offboard 一律触发 AUTO.LAND 回收；未确认 landed 禁止 DISARM；不使用
force arm。无 SITL 环境时，10 秒连接超时即中止脚本并 FAIL（退出码 3）——负对照。

验收报告必须全部 PASS：

```text
引导零速度流已注入(≥20 条)
Offboard 模式请求/ACK accepted/PX4 已进入 Offboard(6/0)
ARM 请求/ACK accepted/PX4 已确认 armed
控制器已接管设定值流(授权链全通)
相对起飞目标已建立 / 达到相对 1m 高度 / 目标高度稳定悬停 3 秒
位置引导意图未被控制拒绝(含 Home 基准)
零速意图 3 秒最大漂移 < 0.10m
阶跃设定值爬升斜率受限(≤max_accel×1.2，发布侧) / 阶跃稳态速度=min(2, max_speed)
停发后 COAST 零速刹车已触发 / 速度过零时间 ≤ 2000ms(指数收敛物理下限)
控制器已转 IDLE 停发 / PX4 已在 2.2s 内退出 Offboard(含 1Hz 心跳相位)
停发后设定值发送已停止(≤2 条)
AUTO.LAND 请求/ACK accepted/PX4 已确认 landed
主动 DISARM 前未被自动上锁 / DISARM ACK accepted 且已确认 disarmed
飞行未触发高度/漂移安全回收 / 控制器无异常计数
实测时延: COAST→速度过零 ... ms，IDLE→PX4 退出 Offboard ... ms，退出模式 main/sub
控制器诊断: setpoint=... rejected=... clamped=... error=... 引导注入=... 条
```

### 12.1 第 4 阶段实跑状态（2026-10-14，WSL2 SITL 通过）

**G2 已通过**（PX4 v1.17.0 + Gazebo Harmonic 8.15，WSL2 Ubuntu 24.04，报告全 PASS）：

```text
零速最大漂移：0.0733 m（上限 0.1）
阶跃设定值斜率(发布侧)：2.007 m/s²（上限 2.4；slew 限幅端到端生效）
阶跃稳态速度：1.827 m/s（期望 2，遥测侧）
COAST→速度过零：1500 ms（上限 2000）
COAST→IDLE：972 ms；IDLE→PX4 退出 Offboard：1593 ms（上限 2200），退出模式 4/5
停发后额外发送 0 条；包线：最大相对高度 0.968 m、水平漂移 0.049 m、北向 4.60 m
控制器诊断：setpoint=368 rejected=1 clamped=0 error=0
```

**同日的判据修正**（门禁工具测量缺陷，控制器/PX4 行为经 ulog 地面真值复核均正确）：
阶跃斜率改测发布侧设定值（原遥测差分受成簇/抖动影响测出 4.63 m/s² 伪值，ulog 真值
设定值 2.12、实机 1.77）；速度过零上限由 coast_timeout(1s) 改为 2000ms（PX4 速度环
指数收敛 τ≈0.45s，从 2m/s 到 ≤0.1m/s 物理下限 ≈1.4s）；退出 Offboard 上限由 1.3s
改为 2.2s（COM_OF_LOSS_T 1.0s + HEARTBEAT 1Hz 相位 ≤1s + 余量，原上限按此测法
随机失败）。详见 `tools/probes/px4_link_smoke.md` §2.1。

## 8. 常见问题

| 现象 | 排查 |
|---|---|
| UDP bind 14540 失败 | QGC/MAVSDK/旧进程占用，执行 `ss -lunp | grep 14540` |
| 一直 connected=否 | 检查 SITL `mavlink status` 的远端端口 |
| 有心跳但发送数为 0 | 是否遗漏 SITL 阶段参数，或配置误用 serial |
| Offboard 请求被拒绝 | 设定值预发送不足、local position 无效、模式命令 ACK 非 accepted |
| PX4 没有 target | remote_port 错误、type mask/消息未到，抓取 `mavlink status` |
| 程序拒绝启动 | 安全保护检测到 `--sitl-zero-velocity` 配合了非 UDP 配置 |
| stage4 引导阶段超时 | 引导流未达 ≥2 秒/≥20 条、Offboard ACK 非 accepted、未真实 6/0；查控制器 WARN 迁移日志 |
| stage4 起飞阶段超时 | 位置引导意图被拒（Home 基准缺失）或位置遥测无效；报告打印 rejected 计数 |
| stage4 停发后未退出 Offboard | 对照 `controller.coast_timeout_ms` 与 PX4 `COM_OF_LOSS_T`；报告打印 IDLE→退出实测时延 |
| stage4-feedforward 从错误位置起飞/滞后为负 | 未重启干净 SITL：目标为 Home 相对绝对坐标，上一轮降落点残留会让自机从目标前方起飞；每次运行前重启 PX4 SITL |
| stage4-feedforward 前馈样本为 0 | 未加 `--feedforward`（Controller 开关默认关闭），或目标地面站速度位未置位；查注入 rig 的 `SetTargetVelocityNed` |
| stage4-feedforward 前馈值存在但滞后不降 | 核对 PX4 `MPC_XY_VEL_MAX`（SITL 前置 2.0）与 `MPC_XY_P`；用 `tools/analysis/feedforward_report.py` 复核最后 5s 窗口 |
| stage4-return 一直不进 S9 | 确认使用 `config/px4_sitl_return.json`（`interception.enabled=true`），并查 LOCKED 连续帧、测距 2~12m 窗口、Offboard/armed/命令接口就绪；生产默认关闭 |
| stage4-return 在 S13 触发“安全回收/高度越界” | 工具应在状态机接管返航后忽略降落段最低高度包线；确认 `state_machine_managed_return_` 置位且状态已到 S12/S13 |
| stage4-return 未到 S14 | 查 AUTO.LAND/DISARM 是否发出/ACK、PX4 landed/armed；重启干净 SITL（目标为绝对坐标） |
