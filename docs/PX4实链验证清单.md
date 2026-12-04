# PX4 实链验证清单（真机，全程只读）

> 用途：PX4 已到位（2026-10-10：装机体 + GPS，可出 Home）后的实链验证，逐条打勾并记录日志。
> 定位：主任务《主程序集成与数据链路实施计划》阶段四的前置验证；§7 收录阶段四
> 控制接入门禁（G2/G3 已实跑通过；G4 串口台架自动部分与 G4-4 机载侧已于
> 2026-10-21 实跑；G4-2 于 2026-10-28 由遥控器飞行确认、G4-3/G4-5 于
> 2026-10-28 台架校准与实跑通过；G5 线下清单）与
> `enable_control` 打开前置清单（**2026-10-30 已打开＝控制运行**，清单保留作追溯）。
> **§0~§6 为只读段**：不绑定 `Px4Setpoint`、不发 ARM/模式切换/起飞/降落，
> 做该段时须用 **只读运行**（`enable_control=false`；2026-10-30 起仓库默认为控制运行，
> 用 `false` 副本或临时改回）。§7 G4 台架会在拆桨/固定/RC 接管条件下输出控制（台架工具），
> 不属于只读段。
> **现场条件：室内（2026-10-10）与室外（2026-10-15）只读验证均已完成；2026-10-19
> 地面会话（0041/0043）完成方案 C 板上核对**——Home 漂移仅诊断、锚点 `收1` 恒定、
> 目标链 0041 1→1800 / 0043 1→700（后端 5Hz 持续发送）；GS 心跳/时间同步在 0041
> 两次中断、0043 窗口未复现（见 §6、§4）。
> 室内可能拿不到 GPS fix / Home，见 §4：**室内无 Home 不是通信问题**，不要按串口故障排查。

## 0. 前置检查（上电前，一次性）

| # | 项 | 命令/期望 | 结论 |
|---|---|---|---|
| 1 | 接线：香橙派 UART6 ↔ PX4 TELEM，**`uart6-m1`**（与排针一致） | 见 `docs/部署与打包.md` §9.2 | |
| 2 | 权限：当前用户在 `dialout` 组 | `groups \| grep dialout` | |
| 3 | 串口未被系统控制台占用 | `sudo lsof /dev/ttyS1`；`systemctl status serial-getty@ttyS1` | |
| 4 | 配置：`px4.serial.device=/dev/ttyS1`、**921600**（2026-11-17 起，原 115200；PX4 侧对应串口须同步）、`firmware_version` 与实际一致 | `config/config.json` | |
| 5 | 硬件安全：**拆螺旋桨**、TTL 电平兼容、共地 | 见 `tools/px4_link_smoke.md` §4.3 | |
| 6 | PX4 上电（USB 或电池），GPS 天线接好 | PX4 指示灯正常 | |

## 1. 第 1 步：纯链路冒烟（独立于主程序，推荐先做）

```bash
./build/px4_link_smoke --duration 30
echo "退出码=$?"
```

判读（完整列表见 `tools/px4_link_smoke.md` §5）：

| 项 | 期望 |
|---|---|
| `[PASS] PX4 HEARTBEAT` | 心跳建立 |
| `[PASS] 测试结束时心跳仍连接` | 链路稳定 |
| `[PASS] 遥测请求 COMMAND_ACK` | 主动请求被接受 |
| `[PASS] AUTOPILOT_VERSION 收到` | 固件版本可读 |
| 其他遥测（ATTITUDE 等） | 缺项只记 WARN，不判基础链路失败 |

不通过 → `tools/px4_link_smoke.md` §7 排查要点 + `docs/故障排查手册.md` 第 10 节。

## 2. 第 2 步：主程序实链（只读，逐条对照启动日志与摘要）

```bash
./build/drone_control
```

| # | 项 | 期望日志/现象 | 室内可达 |
|---|---|---|---|
| 1 | 串口打开 | `串口打开成功: device=/dev/ttyS1 baud=921600` | ✅ |
| 2 | 链路启动 | `PX4 通信启动: transport=serial:/dev/ttyS1@921600` | ✅ |
| 3 | 心跳 | `PX4 心跳已连接: source=1/1 mode=… armed=…` | ✅ |
| 4 | 固件版本 | `PX4 固件版本上报: reported=1.17.0`（与配置一致） | ✅ |
| 5 | 遥测快照 | 地面站下行有真实姿态/电池；`FlightStateSnapshot` 计数增长 | ✅（GPS 项除外） |
| 6 | 健康 | 无 `健康数据源超时: px4` | ✅ |
| 7 | 状态机 | `SELF_CHECK → READY`（需 GPS fix + Home 有效） | ⛔ 需室外 |
| 8 | TargetEstimator | `UpdateCount()` 增长、出有效 NED 观测状态（需 Home） | ⛔ 需室外 |
| 9 | 安全 | 日志无 ARM/模式/setpoint；`PX4 命令 ACK` 全部 `internal=true` | ✅ 必查 |

## 3. 安全红线（每次运行都确认）

- 螺旋桨已拆；
- 程序可见的主动内容只有 HEARTBEAT 与 `REQUEST_MESSAGE`/`SET_MESSAGE_INTERVAL`
  （日志中不应出现任何 setpoint、ARM、模式切换）；
- 异常时先 Ctrl+C（逆序停机），再按 §5 处置；不要在带桨状态下反复试。

## 4. 室内 / 室外判定（关键：别把无 Home 误判成通信问题）

```text
先看这一行是否出现：
  PX4 心跳已连接: source=1/1 …
  ├─ 出现 ⇒ 串口与 MAVLink 通信正常（链路层已通）
  │        若此时状态机仍停 SELF_CHECK / TargetEstimator 一直等待 EKF 锚点：
  │        → 看 GPS fix 与锚点流 #49（室内属预期，不是通信问题）
  └─ 不出现 ⇒ 才是通信问题 → 故障排查手册第 10 节
```

| 现象 | 结论 | 动作 |
|---|---|---|
| 有心跳、无 GPS fix/Home（室内） | **预期** | 记录"室内限制"，Home 相关项留室外 |
| 有心跳、有 GPS fix、Home 不成立 | 查 GPS 质量/解锁状态/Home 设置条件 | 地面站核对 GPS 状态 |
| 无心跳 | 通信问题 | 接线/波特率/PX4 端口（`px4_link_smoke` §7） |
| 心跳断续 | 干扰/线缆/供电 | 查时序与线缆 |

**室外补齐项（2026-10-15 完成 ✅）**：`SELF_CHECK → READY`（15:01:42 两会话独立复现）、
`TargetEstimator` 出 NED 观测状态（目标 UPDATE → 估计器接受观测 → `READY→GPS_APPROACH`）、
地面站显示 Home —— 结论已回填 §6 表与 `docs/开发进度.md`。

**室外观察要点（2026-10-13 增补；2026-10-15 室外实测；2026-10-19 方案 C 核对）**：

- **Home 漂移对照（QGC vs 机载日志）**：✅ **坐实为 PX4/GPS 侧行为**。2026-10-15 室外
  实测机载日志（gps_fix 3/DGPS、卫星 21~29、eph 0.58~0.87m 良好收星）下 Home 持续变化：
  楼旁 12 分钟水平包络 ~20m×5m、高度包络 22m（230.8~253.2m 平滑往复）；换开阔高点后
  依旧（2 分钟 13m 高度包络、8×9m 水平）。**维护者现场确认 QGC 同源数据亦同步漂移**。
  结论：PX4 disarmed 期间持续以当前位置刷新 Home + GNSS/EKF 静止游走的组合行为，
  机载代码无责。**方案 B（迟滞阈值）裁决输入**：游走为米级（10~20m 包络），迟滞阈值
  只能滤厘米级微调、对此无效；可选方向为重置换基准不清滤波状态（机载侧）或 armed
  后冻结 Home 的窗口化估计（待维护者裁决）。驻留期每 2s 一次 Home 变化使目标估计器
  反复重置，速度估计无法累积——**重置换基准不清状态的方向优先级最高**。
- **高度通道收敛性**：❌ 室外稳定 fix 下未收敛（平滑大幅往复，形态偏气压计漂移 +
  GNSS 高度解噪声混合），影响目标估计 D 轴基准，与 Home 漂移一并归入上述裁决。
- **25Hz 姿态/局部位置链路余量**：✅ 实测无 `健康数据源超时: px4`、无丢包告警
  （ground_station 一次 13s 超时为切换位置时地面站设备重启，属预期）。
- **Web 地图修复回归**：⏳ 坐标链路已验证（(0,0) 修复生效，风机在真实位置）；
  发现地图初始视野硬编码上海街道级导致异地"看不到飞机点"，已修复为
  中国全境默认 + 首次收坐标自动适配（web 平台提交 `12af944`），待下次现场复核。
- **2026-10-19 地面会话（0041，方案 C 核对）**：Home 漂移持续（4 分钟水平约 16m、
  高度约 6m），锚点 15:59:05 到达后 `收1` 恒定；无 Home 触发的估计器重置，目标
  NED 在 1→1800 条观测中稳定。16:02:26 时间同步 `SYNCHRONIZED→DEGRADED`、16:02:45
  心跳超时（3000ms）各触发一次估计器 `previous_state_expired` 重置，均自动恢复
  → **GS 心跳/时间同步问题再次复现**；GS 侧心跳诊断已加入（`GS_HB_DIAG_LOG` /
  `/api/health`），待下次实链定位。本会话 YOLO 无检测，
  双目未进入测距，10-15 的 0% 有效问题未复现。
- **2026-10-19 地面会话（0043，后端持续发送复核）**：锚点 16:39:22 首次到达后
  `收1` 恒定，Home 继续漂移但仅诊断；后端持续发送名义 5Hz，目标 UPDATE 1→700
  （每 100 条约 20.6~21.5s，实测 ≈4.8Hz），**无目标过期、无估计器重置**；本窗口
  GS 心跳/时间同步正常（无超时）。双目仍未检测到目标（累计观测 133），未进入测距。

## 5. 异常处置（指向，不在此重复）

| 现象 | 去处 |
|---|---|
| 串口打不开/被占用 | `docs/故障排查手册.md` 第 10.1/10.2 节 |
| 打开但无心跳 | 同上 10.3 + `tools/px4_link_smoke.md` §7 |
| 心跳超时告警 | `docs/故障排查手册.md` 第 14 节 |
| 状态机停留自检 | `docs/故障排查手册.md` 第 13 节 + §4 判定表 |
| 目标估计等待 EKF 锚点 | `docs/故障排查手册.md` 第 12 节 |

## 6. 结果记录（回填用）

| 日期 | 环境 | 冒烟 | 串口 | 心跳 | 固件 | 遥测 | 状态机 | NED 观测 | 备注 |
|---|---|---|---|---|---|---|---|---|---|
| 2026-10-10 | 室内 | 未跑（直接跑主程序） | ✅ | ✅ | ✅ | ✅ | ⛔ 待室外 | ⛔ 待室外 | 日志 `0028_20261010_155340.log`；心跳 `source=1/1 mode=4/3 armed=false`；一条 512 请求被拒（result=2）——与 AUTOPILOT_VERSION 成功对照，应为 HOME_POSITION(242) 因无 Home 被拒，属室内预期 |
| 2026-10-15 | 室外（楼旁/开阔高点） | 未跑（直接跑主程序） | ✅ | ✅ | ✅ | ✅ | ✅ `SELF_CHECK→READY`（15:01:42，两会话独立复现） | ✅ 目标 UPDATE（ACK ACCEPTED rtt 97ms）→ 估计器接受观测出 NED（N=-49.11 E=19.85 D=150.18）→ `READY→GPS_APPROACH` | 日志 `0034_20261015_144015.log` 及 15:00 会话；GPS 3D fix→3D DGPS，卫星 21~29 颗 eph 0.58~0.87m；**Home 漂移对照达成**（QGC 同源亦游走，坐实 PX4/GNSS 侧行为，详见 §4）；双目测距有效占比仍 0%（待排查，按 11.1）；ground_station 心跳一次 13s 超时=设备重启属预期；TIMESYNC rtt 77~126ms |
| 2026-10-19 | 地面（GPS 3D/DGPS） | 未跑（直接跑主程序） | ✅ | ✅ | ✅ | ✅ | ✅ `SELF_CHECK→READY`（15:59:03） | ✅ 目标 UPDATE→估计器 NED（N=-22.70 E=-6.70 D=-36.98，1→1800 条）→ `READY→GPS_APPROACH` | 日志 `0041_20261019_155833.log`；**方案 C 板上核对通过**：Home 漂移仅诊断、锚点 `收1` 恒定、无 Home 重置；16:02:26 时间同步 DEGRADED、16:02:45 心跳超时各触发一次估计器重置后自动恢复；双目本会话无检测（0% 不可判读）；安全：无 ARM/模式/setpoint |
| 2026-10-19（0043） | 地面（GPS 3D/DGPS） | 未跑（直接跑主程序） | ✅ | ✅ | ✅ | ✅ | ✅ `SELF_CHECK→READY`（16:39:22） | ✅ 目标 UPDATE→估计器 NED（N=-32.03 E=2.67 D=-19.70，1→700 条）→ `GPS_APPROACH` | 日志 `0043_20261019_163836.log`；后端持续发送生效：名义 5Hz，实测 ≈4.8Hz（每 100 条约 20.6~21.5s），无目标过期/估计器重置；锚点 `收1` 恒定、Home 漂移仅诊断；本窗口 GS 心跳正常；双目因无检测未测；安全：无控制输出 |

## 7. 阶段四控制接入门禁（2026-10-14 建立）

本节收录阶段四控制接入路径（设计稿
`docs/superpowers/specs/2026-10-13-阶段四控制接入路径-design.md`，实现 T1~T12）
的门禁执行清单。**SITL 门禁（G1~G3）与实机分离**：不接真实 PX4，UDP 连 PX4 SITL。

### 7.1 SITL 门禁实跑（线下执行项）

| 门禁 | 命令（构建目录内） | 通过标准 | 状态 |
|---|---|---|---|
| G1 回归 | 第 0~3D 分阶段原样复跑（`--sitl-zero-velocity` … `--sitl-offboard-loss`） | 全部 PASS（退出码 0） | ✅ 2026-10-14（WSL2，七级全 PASS） |
| G2 执行层 | `./px4_link_smoke --config config/px4_sitl.json --duration 90 --sitl-stage4-controller` | 报告全 PASS（零速漂移/阶跃斜率/停发刹车/退出时延/降落上锁） | ✅ 2026-10-14（WSL2，全 PASS；实测值回填 `tools/PX4_SITL分级测试.md` §12.1）。**2026-10-22 新 ACK 时序回归 PASS**：零速漂移 0.0507m、斜率 2m/s²、稳态 1.87575m/s、COAST 过零 1600ms、IDLE→退出 Offboard 1799ms；证据 `tools/sitl_evidence/stage4_controller_20261022.log` |
| G3 全链 | `./px4_link_smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-mission` | 报告全 PASS（迁移序列 S5→S6→S7→回退、交接连续、备份接管、围栏钳制、模式停发 ≤200ms） | ✅ 2026-10-14（WSL2，全 PASS；环境前置条件见 `tools/px4_link_smoke.md` §2.2）。**2026-10-22 新 ACK 时序回归 PASS**：迁移 0→1→2→5→6→7→5、交接缝 201ms、切非 Offboard 停发 21ms；证据 `tools/sitl_evidence/stage4_mission_20261022.log`。**2026-10-28 复测 PASS（干净起始）**：迁移 `0→1→2→5→6→7→5`、报告结论「stage4-mission 全链门禁通过」。同日另一次复跑（上一段 SITL 会话未 `stop` 直接接续）出现悬停窗口/包线假失败（相对高度 1.347m、`[FAIL] 飞行未触发高度/漂移安全回收`），`stop` 后复跑即 PASS；**场景之间必须 `stop`**，判为会话卫生问题而非回归；证据 `tools/sitl_evidence/g5_prep_20261028/` |
| P3 前馈专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 90 --sitl-stage4-feedforward [--feedforward]` | 前馈到达 PX4、S5 稳态滞后 A/B、包线/回收链安全 | ✅ 2026-10-19（WSL2）：FF off 滞后均值 1.391m / p95 1.492m；FF on 0.321m / 0.400m，p95 降低 73.2%；G3 以 FF=false 同步复跑全 PASS |
| S11~S14 返航专项（非门禁） | `./px4_link_smoke --config config/px4_sitl_return.json --duration 120 --sitl-stage4-return` | S9/S10 入口→发射→S12 返航 Home→S13 AUTO.LAND→S14 DISARM；包线/回收链安全 | ✅ 2026-10-19（WSL2 全 PASS）：状态机迁移 11 次/错误 0；最大相对高度 4.99m、北向 28.93m；S12 起始射程约 11.6m；证据 `tools/return_evidence/stage4_return_20261019.csv`。**2026-10-21 新 ACK 时序复跑 PASS**：187 触发 ACK 24ms → 保持 1.585s → 复位 → 复位 ACK 10ms；迁移 11 次/错误 0，无 S16；证据 `tools/return_evidence/stage4_return_20261021.csv`。**2026-10-22 报告自动断言 PASS**：触发/复位 ACK accepted，间隔 1596ms（reset_delay 1500ms，容差 500ms），无超时/多余；证据 `tools/return_evidence/stage4_return_20261022.csv`、`stage4_return_20261022_ack.log`。**2026-10-28 复测 PASS（干净起始，2 次）**：迁移 11 次/错误 0、187 触发与复位 ACK accepted、间隔 1607ms（与 10-22 的 1596ms 一致）。同日一次复跑（上一段会话未 `stop` 直接接续）未进入 S9/S10：逐拍日志显示 S7 启动后回退 S5、`射程=16.1185` 恒定在 `interception.max_range_m=8.0` 窗口外故不发 187，迁移 9 次；干净起始复跑即 PASS，判为**会话卫生问题、非代码回退**；证据 `tools/sitl_evidence/g5_prep_20261028/`（含失败用例与判读 README） |
| 65020 主动返航专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-command` | S7 锁定后下发 65020 → 65021 `result=0`；不经 S9/S10；S12 位置设定值带 `USE_YAW` 且指向 Home；S12→S13→S14 | ✅ 2026-10-28（WSL2 全 PASS）：`command_id=1` → 65021 `result=0 reason=0 state=12`；返航航向样本 276 个（指向 Home）、迁移 8 次/错误 0；`65015 cancelled_by_gcs` 本场景按设计不发（无 65014 分配时 `PublishTakeoffAbortAck` 直接返回，该路径由单测覆盖）；证据 `tools/sitl_evidence/command_fence_20261028/` |
| 65018 围栏专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-fence` | 注入方形区域 → 65019 上报 `VIOLATED`；位置设定值被钳在区域半径内；S12→S13→S14 | ✅ 2026-10-28（WSL2 全 PASS）：区域 `zone=21/1` 半径 20m、注入时局部 N=22.31m，65019 `VIOLATED` 距边界 −3.88m 持续 901ms；最大设定值模长 18.98m ≤ 20m；迁移 8 次/错误 0；证据同上目录 |
| 65014+65020 中止回执专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-command-assigned` | 预置「已接受分配」后下发 65020 → 65021 `result=0` **且 65015 `reason=12 cancelled_by_gcs` 必发**；S12→S13→S14；不经 S9/S10 | ✅ 2026-10-28（WSL2 全 PASS）：`command_id=1`，65021 接受=是、65015 cancelled=是，迁移 8 次/错误 0；证据 `tools/sitl_evidence/command_fence_20261028/stage4_command_assigned_20261028_pass.log` |
| 65018 land 降落专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-land` | 注入 action=land 区域 → 65019 `VIOLATED` 后**直接进 S13**（不得经过 S12）→ S14 上锁 | ✅ 2026-10-28（WSL2 PASS）：首次越界 `距边界=-3.97m`，状态机 `7→13→14` 无 S12 停留，迁移 7 次/错误 0；证据 `tools/sitl_evidence/command_fence_20261028/stage4_fence_land_20261028_pass.log` |
| 65018 高度带专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-altitude` | 水平距边界 76m（在区内）+ 相对高度 1.0m 低于下界 2m → 65019 `VIOLATED` → S12→S13→S14 | ✅ 2026-10-28（WSL2 PASS）：首次越界 `距边界=76.38m`、`高度=1.04m<2m`，爬升 5.02m 后顺利完成返航，迁移 8 次/错误 0；证据 `tools/sitl_evidence/command_fence_20261028/stage4_fence_altitude_20261028_pass.log` |
| 65018 hold 保持专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-hold` | 注入 action=hold 区域 → 65019 `VIOLATED` 后**观察窗内不中止**、设定点停在区内且不追目标；随后 65020 收尾走 S12→S13→S14 | ✅ 2026-10-28（WSL2 全 PASS）：观察窗 2500ms 内 `state=7`，hold 区内设定点 38 帧、离目标最近 21.03m、最大设定值模长 18.97m；诊断偏差 6.88m（控制器按 margin 回拉，属正常）；证据同目录 |

SITL 门禁运行环境（2026-10-14 建立）：本机 WSL2 Ubuntu 24.04（`~/PX4-Autopilot`
v1.17.0 + Gazebo Harmonic 8.15 + `~/drone_test` 构建）；启动命令与前置条件见
`tools/px4_link_smoke.md` §2.2 末节。仿真机（192.168.31.209，v1.18-beta 主线 +
老 CPU 达不到实时）已弃用——EKF2 卡假位置/无航向参考系算力不足所致。

判读与排查见 `tools/px4_link_smoke.md` §2.1/§2.2/§7；失败处置纪律：G2 起任一级出现
非预期位移、非预期 armed、PX4 failsafe 触发，按缺陷处理（systematic-debugging），
禁止调参掩盖。

### 7.2 `enable_control` 打开前置清单（缺一不可，设计 §6）

| # | 条件 | 证据位置 | 状态 |
|---|---|---|---|
| 1 | G0~G4 全部通过 | 本文件 §7.1/§7.3 + `docs/开发进度.md` | ✅ 2026-10-28（G0 单测 604/604；G1~G3 SITL 全 PASS；G4-1~G4-5 全绿） |
| 2 | 双目测距卷尺级精度验收 + fxB 绝对精度对齐 | 独立测试工程结论回填 | 🟡 调试期非阻塞（**2026-10-29 维护者裁决**：双目现在可用，不需要很高精度）。现状：室外 <8m 近距有效占比 99.2%（2026-10-20）；卷尺级/fxB 对齐未做，误差会让 S7 的 `d_exp=6m` 实际落在 5~7m 量级、S9 射程判据同量级偏差。**转正式打靶前必须复核** |
| 3 | 控制律参数整定完成（非占位值：heading.gain / vertical.vz_gain / distance PID） | SITL/回放整定记录 | ✅ 2026-10-14（SITL `--sitl-stage4-tune` 五轮整定，全指标达标；终值 heading.gain=0.9、vz_gain=0.1、distance 0.5/0.05/0.1；记录与证据见 `include/control/tracking_control_law.md` §7 + `tools/tune_evidence/`；`d_exp` 已于 2026-11-11 定为 6.0m，调参后需按 6m 复跑零过冲） |
| 4 | 相机安装外参标定（消除全 0 准直假设，`target_estimator.visual.mount_*`） | 标定参数入库 | 🟡 调试期非阻塞（**2026-10-29 维护者裁决**：双目非固定安装、正在调试，平视向前即满足）。当前 `mount_*` 全 0 = 光轴与机体 +X 重合；双目架改动后若出现系统性左右偏，再补标定 |
| 5 | 围栏参数按试飞场地冻结（`controller.max_radius_m/max_altitude_m`） | **改为场次操作** | 🟡 已由地面站接管（2026-10-29 维护者裁决）：每场起飞前在 Web「共享区域」划多边形 → `65018` 下发 → 机载 `config/zone.json` 缓存并自治执行；**同日傍晚圆形兜底围栏（100m/30m）已按维护者要求删除**，围栏只有多边形一种，无区域时不做几何钳制（靠 65019 `no_zone` 观测 + PX4 侧参数兜底），`fence.enabled` 默认改为开启 |
| 6 | 室外实链只读验证通过（状态机越自检、NED 观测正常） | 本文件 §4/§6 回填 | ✅ 2026-10-15（SELF_CHECK→READY 两会话复现；目标 UPDATE→估计器出 NED→GPS_APPROACH；Home 漂移对照坐实 PX4/GNSS 侧行为；链路余量无超时。双目 0% 已于 2026-10-20 定位为超出 ≈7.95m 量程，<8m 近距有效占比 99.2%；卷尺级精度仍待验收。Web 地图视野修复待复核） |

> **2026-10-19 补测（0041/0043）**：方案 C 板上核对通过（Home 漂移仅诊断、锚点 `收1`
> 恒定、无 Home 重置）；0041 中 GS 心跳/时间同步两次中断复现（16:02:26 / 16:02:45），
> 均自动恢复；0043 目标流窗口（约 2.5 分钟）未再出现心跳超时（后端持续发送 5Hz 稳定）；
> GS 侧心跳诊断已加入，待更长驻留定位；双目因无检测未复现 0%。详见 §4/§6 与
> `docs/方案C锚点基准实施清单.md` §8。

回滚通道：把 `config/config.json` 的 `enable_control` 改回 `false` 重启即 **只读运行**
（只采日志、不下发控制；定义见 [`运行模式与模块状态定义.md`](运行模式与模块状态定义.md)）。
2026-10-30 起仓库默认已置 `true`（控制运行，现场实测期由维护者打开）；`interception.enabled`、
`actuator.gcs_fire_enabled` 保持 `false`。

### 7.3 G4/G5 线下执行清单（拆桨台架 / 室外飞行）

| 序 | 项 | 环境 | 通过标准 | 状态 |
|---|---|---|---|---|
| G4-1 | ARM/Offboard 流程（真实 PX4 + 机体，卸桨） | 台架 | 模式/上锁序列与 SITL 一致，电机仅怠速级响应 | ✅ 2026-10-21（自动序列通过；现场确认电机仅怠速） |
| G4-2 | 电机输出方向（位置/速度意图小量激励） | 台架 | 方向正确、无反转 | ✅ 2026-10-28（维护者确认：**遥控器成功飞行**，电机转向/位置正确、无反转；2026-10-21 台架四向设定值方向全部正确）。判读方法见 `tools/px4_link_smoke.md` §2.5 |
| G4-3 | 捕网 PWM 行程/方向与 ACK/保持时序（DO_SET_ACTUATOR 触发/复位） | 台架 | 机构到位、方向正确；PX4 侧通道/功能/映射已确认（2026-10-21：MAIN5 = `Peripheral via Actuator Set 1`，`PWM_MAIN_MIN5=1000` / `PWM_MAIN_MAX5=2000` / `PWM_MAIN_DIS5=1500`、`Rev Range=off`（2026-10-28 实测校准）；机载 `net_channel=1`，只发归一化 -0.7/0.0）；**时序**：187 触发 ACK accepted → 保持 `reset_delay`（**2026-10-23 冻结 1.5s**）→ 自动发复位行程 → 复位 ACK accepted → `reset_settle` 后回 Ready；ACK 超时/断连时执行器进入故障（日志 ERROR、状态机 S16/bit4、取消待发命令、不补发复位） | ✅ 2026-10-23 机制与参数冻结（维护者裁决：舵机式机构、纯 PWM 驱动，行程由归一化量→PWM 映射决定，无需专项台架；发射方向与机头一致，有效射程 = 双目测距极限 ≤8m，`interception.max_range_m=8.0`）。**实物发射有效性**转为 G5 前实机观察项，不阻塞控制门禁；自动模式仍不得触发（`interception.enabled=false`）。**2026-10-28 拆桨台架实测**：MAIN5 参数 `Minimum=1000 / Maximum=2000 / Disarmed=1500 / Rev Range=off`，地面站发 65016 后 `actuator_outputs` 实测 **1500→1150（保持 1.5s）→1500µs**、舵机行程到位；此前误配 `Minimum=1500 / Maximum=1150`（顺序反且非 1000/2000）时待机落 **1325**、触发只到 **1448**（约 15% 行程），机构不动 |
| G4-5 | 地面站直控捕网发射（65016/65017）：本地副本 `gcs_fire_enabled=true` 启动正式程序，用 `tools/net_fire_tester.py` 发 65016 | 台架（**拆桨**） | 落地且未解锁时回 65017 `ACCEPTED→COMPLETED`；解锁/未落地/无确认位分别回 `ARMED`/`NOT_LANDED`/`CONFIRMATION_MISSING`；同一 `command_id` 重发只受理一次；舵机行程正常 | ✅ 2026-10-28 拆桨台架实跑通过：地面站发 65016（落地、未解锁）→ 65017 `ACCEPTED` → 187 触发 `norm=-0.70` → 保持 1.5s → 复位 `norm=0.00` → `COMPLETED`；`actuator_outputs` 实测 1500→1150→1500、舵机到位。负向用例（`ARMED`/`NOT_LANDED`/`CONFIRMATION_MISSING`/`DUPLICATE`/`NO_REMAINING_SHOTS`/`FLIGHT_STATE_STALE`）待补录。**证据日志 `0068_20261028_144754.log`**：65016 收帧 14:48:23.114 → 187 触发 ACK 14:48:23.141（27ms）→ 复位入队 14:48:24.651 → 复位 ACK 14:48:24.664 → `发射周期完成` 14:48:24.671（保持 1.510s）；会话 `accepted=1 rejected=0`，同日志 `飞行控制器停止: setpoint_count=0 rejected_intent_count=0` 证明全程零飞行控制输出（观测） |
| G4-4 | 断链失控保护（拔串口/停 setpoint） | 台架 | 停发/上锁符合预期（机载侧：停意图/关串口/心跳停止/刷盘；PX4 failsafe 归飞控配置） | ✅ 2026-10-21 机载侧：停 setpoint 分支（COAST/IDLE、退出 Offboard 1972ms、DISARM）+ 拔串口分支（停意图/关串口/心跳停止/刷盘/退出码4）；PX4 failsafe 不在机载软件判定范围 |
| G5-1 | 室外飞行科目（低空低速、RC 兜底） | 室外 | 科目与前置条件见 **§7.5**（P1~P7 前置 + G5-1a~1i 科目；a~d+f+g 全绿即通过） | 🟡 2026-10-28 清单冻结；**实机已飞多个场次**（10-28 遥控 / 10-30 自动起飞 / 11-17 完整架次），尚无全绿判定记录 |

**G4 串口台架入口（2026-10-20 落地）**：

```bash
# 拆桨、机体固定、遥控器可随时接管；PX4 已落地且未解锁
./build/px4_link_smoke --config config/config.json --duration 60 \
  --bench-stage4-controller --bench-ack-props-off
echo "退出码=$?"
```

- 仅允许 `serial`；`--bench-ack-props-off` 缺失时启动前拒绝；
- 预检要求 `landed=是`、`armed=否`、局部位置/姿态有效且 **RC_CHANNELS 在线**；
  RC 流缺失时超时拒绝，不能只靠命令行确认绕过；
- PX4 默认 `COM_DISARM_PRFLT=10s`（解锁后未起飞自动上锁）。台架序列已压缩到
  解锁后约 7.5s；若需更长时间人工观察方向，先在 QGC 临时调到 ≥30s，测后恢复；
- 自动流程覆盖 G4-1/2/4 的序列、ACK、四向设定值方向、停发 Offboard 退出与
  DISARM；G4-1 电机怠速已人工确认；G4-2 电机/机体实际方向已于 2026-10-28
  由遥控器成功飞行确认（转向/位置正确、无反转）；
- G4-3 捕网执行器**不自动触发**：PX4 侧对应关系已确认（2026-10-21：MAIN5 =
  `Peripheral via Actuator Set 1`，`PWM_MAIN_MIN5=1000` / `PWM_MAIN_MAX5=2000` /
  `PWM_MAIN_DIS5=1500`、`Rev Range=off`（2026-10-28 实测校准：`0.0→1500µs`、
  `-0.7→1150µs`）；机载
  `net_channel=1`，只发归一化 -0.7/0.0）；2026-10-23 维护者确认该机构为
  **舵机式、纯 PWM 驱动**，行程由归一化量→PWM 映射决定、发射方向与机头一致，
  机制层面无需专项台架；人工首次触发时仍须核对 **ACK/保持时序**——触发 ACK
  accepted 后保持 `reset_delay`（说明书 1~2s，**已冻结 1500ms**）再自动复位；断连/
  ACK 超时应看到执行器故障日志与状态机 S16（bit4），且不再补发复位；
- 安全：预检必须 landed+disarmed；离地硬判据为 `landed=false` 持续 1s 且本地
  上升 >0.25m；本地位置漂移只作诊断（GNSS/EKF 游走可达米级）；
- 详细步骤、报告字段与退出码见 `tools/px4_link_smoke.md` §2.5。

**2026-10-21 台架尝试记录**：

- 第一次：预检 landed/未解锁/位置姿态通过，但全程 `rc=否`、`global=否`
  （`home` 在 1s 后有效）；零速引导与 Offboard ACK accepted，ARM 请求已入队
  但 PX4 未 armed，25s 后引导超时。处置：G4 预检强制 **RC_CHANNELS 在线**，
  ARM ACK 拒绝时立即打印 result 并中止；报告新增 RC/Home/global/local 与
  最近 ACK 诊断。
- 第二次（RC/global 已正常，ARM ACK accepted、真实 armed）：控制器未接管，
  解锁约 10s 后 PX4 `COM_DISARM_PRFLT` 自动上锁。根因是台架脚本在接管前
  只注入引导 setpoint，没有发布带 bit31 请求位的 `ControlIntent`，控制器
  授权链无法转 ACTIVE。已修复：预检通过即发布零速请求意图；同时把台架序列
  压缩到解锁后约 7.5s，并在工具/文档提示 `COM_DISARM_PRFLT` 默认 10s。
- 第三次（2026-10-21，修复后）：**自动部分通过**——RC/Home/global/local
  有效，ARM ACK accepted、真实 armed、控制器接管；零速漂移 0.1157m（≤0.15），
  四向设定值方向全部正确；COAST/IDLE 触发，IDLE→PX4 退出 Offboard 1972ms
  （≤2200ms），停发后额外发送 0 条；落地状态 DISARM 确认。最大上升/水平位移
  1.02m/0.98m 为本地位置诊断（landed 始终为是，现场确认未离地）。
  **人工确认**：G4-1 电机仅怠速 ✅。
- **G4-4 拔串口分支（2026-10-21，机载侧）✅**：四向脉冲完成后拔串口，工具
  检测到心跳断开后停意图、关闭串口/心跳、刷盘并以退出码 4 退出；没有尝试
  AUTO.LAND/DISARM。**按维护者裁决，PX4 是独立系统，其 `COM_OF_LOSS_T`/
  `COM_OBL_RC_ACT`、退出 Offboard/上锁行为由飞控自身负责，不属于机载软件
  门禁；需要时用 QGC 连接飞控另行核对，不阻塞本项目。**
- **G4-2 已闭环（2026-10-28）**：维护者以遥控器成功飞行确认电机转向/位置
  正确、无反转（台架四向设定值方向 2026-10-21 已全部正确）。
- **其余未完成**：捕网**实物发射有效性**观察（G4-3 机制/参数/时序已于
  2026-10-23 冻结，不再是门禁）。
  默认 `COM_DISARM_PRFLT=10s` 下解锁→DISARM 约 9s，余量仅约 1s，后续台架
  建议先临时调到 ≥30s。**生产 Px4Link 已实现串口断链自动重连（2026-10-21）**：
  连续读错误后关闭端口/置 disconnected、清命令与遥测、按 `reconnect_interval`
  重开；重连期间控制器授权链停发，重连成功后等待新心跳，进程不退出。该行为
  与台架工具“断链退出码 4”不同，需分别验证。

### 7.4 多机任务分配与自动起飞门禁（2026-10-22 建立）

设计/协议见 `docs/superpowers/specs/2026-10-22-多机任务分配与自动起飞-design.md`。
机载已实现 65014/65015/65013 v2、`MissionAssignmentTracker`、S2→S3→S4→S5、
`FlightController::kBootstrap` 与电池守卫。**SITL 专项 2026-10-22 已实跑**；
台架（拆桨）与 G5 仍未执行。

**SITL 专项**（255/190 模拟地面站，定向发送 65014，不依赖 RC）：

| # | 场景 | 通过标准 | 状态 |
|---:|---|---|---|
| 1 | 正常自动起飞 | S2→S3→S4→S5；PX4 模式 6/0、armed、高度/位置达标；65015 accepted、65013 availability 依次 assigned/engaged | ✅ 2026-10-22 |
| 2 | 无分配 | 不起飞、不发 176/400 | ✅ 2026-10-22 |
| 3 | 地址错误/类型不匹配 | 静默忽略、不回 65015；类型不匹配回 rejected | ✅ 2026-10-22 |
| 4 | 176 超时/ACK 拒绝、400 超时/ACK 拒绝 | 中止、保持地面/上锁、65015 aborted | ✅ 2026-10-22（176 超时、400 超时、400 ACK 拒绝、PX4 GCS 丢失外部失效；176 ACK 拒绝无法单点注入，单测覆盖） |
| 5 | bootstrap 超时 | 控制器停流回 IDLE、状态机中止 | ⚠️ 结构性不可达：配置校验要求 `bootstrap_timeout > lead+mode+arm`，S3 模式/解锁超时总是先触发；S3 中止后控制器 BOOTSTRAP→IDLE 已在 4a/4b 观测 |
| 6 | 起飞前取消 / 起飞后取消 | 前者回 READY；后者 S12→S13→S14 | ✅ 2026-10-22（起飞前取消补齐 DISARM 竞态） |
| 7 | 目标等待超时 / 目标丢失超时 | 目标失效期间**原地保持**（65013 bit5、PX4 不退出 Offboard），10s 看门狗 → 65015 aborted → S12 由机载位置返航（不再由 PX4 RTL 抢先） | ✅ 2026-10-22 新语义复跑：7b 保持 10009ms→`target_lost`→S12 爬 5m→返航→S13/S14；7a 保持 10009ms→`target_wait_timeout`→S12；保持期间无 COAST、PX4 无 RTL；证据 `tools/sitl_evidence/assignment_hold_20261022/` |
| 8 | 低电 / 电池遥测失效 | S12，不走 PX4 RTL；遥测失效立即中止 | ✅ 2026-10-22（修复 BAT_LOW_THR 量纲） |
| 9 | 中止后清理 | 无残留 setpoint、无重试、无重复 ARM | ✅ 2026-10-22 |
| 10 | 回归 | G2/G3/stage4-return 仍 PASS | ✅ 2026-10-22（stage4-return 工具侧已修 S5 入口）。**保持改造后复跑**：G3 迁移 0→1→2→5→6→7→5、S5 引导 `reason=7`、交接缝 201ms；stage4-return 187 间隔 1609ms、迁移 11 次/错误 0；证据 `tools/sitl_evidence/assignment_hold_20261022/regression_*` |

**证据**：`tools/sitl_evidence/assignment_20261022/`（场景→日志映射、运行步骤、
发现与修复见该目录 `README.md`）。

**2026-10-22 设计决策：S5 目标失效原地保持（替代“停发交 PX4”）**：专项实跑
发现，目标丢失后机载停发意图 → 控制器 COAST/IDLE → PX4 在 `COM_OF_LOSS_T`
（1s）后按失效兜底回落 Position；SITL 无 RC，`NAV_RCL_ACT=2`（Return）使其
升级为 **AUTO.RTL**——10s 看门狗到点时 PX4 已接管，S12 只能让位 S13，机载
5m 位置返航没有执行。决策：S5 目标失效期间改发**原地保持**位置意图（目标=
PX4 当前局部位置、无前馈、10Hz、原因码 9、65013 bit5；累计上限
`takeoff.target_hold_max_ms` 默认 60s），使 PX4 全程留在 Offboard，看门狗
到点后由 S12 接管返航。**2026-10-22 同日按新语义复跑通过**（7a/7b：保持
10009ms、期间无 COAST、PX4 无 RTL、S12 机载 5m 返航后 S13/S14；证据
`tools/sitl_evidence/assignment_hold_20261022/`）。单测覆盖保持目标/无前馈/
10Hz 续流、3 拍恢复迟滞、只读运行不保持、局部位置无效回落、累计上限两条回执路径
与“引导期间不因累计中止”。

**本次 SITL 发现（已修复）**：

- `BAT_LOW_THR` 为 PX4 norm（0.15=15%），机载原按百分比直接比较，低电守卫
  永不触发；`Px4Link` 现读取时 ×100，单测与 SITL（15.0%/50.0%）复核；
- 400 ACK 已 accepted 但 armed 位未刷新时地面取消，原逻辑不发 DISARM；现按
  “armed 或本轮 ACK accepted”补发一次；
- S12 进入时 PX4 已自行 RTL 落地/上锁、模式又恢复 Offboard 时原逻辑会卡到
  返航超时；现先判 `landed && !armed` 直接 S13→S14；
- Task 5 关闭“65010 单独 S2→S5”后，注入了命令接口的 stage4-tune/feedforward/
  return 工具无法进入 S5；工具在自身起飞后以测试钩子显式进入 S5（仅工具装配）。

**待决策（设计层）**：S5 目标看门狗（10s）晚于 PX4 Offboard 丢失兜底
（`intent_timeout 300ms` + `coast_timeout 1000ms` + `COM_OF_LOSS_T 1s`），
目标缺失/丢失时实际由 PX4 RTL 接管，S12 的“机载位置返航”无法执行。若现场
要求必须由 S12 返航，需缩短看门狗或在估计失效时保持位置保持意图；本次未改设计。

**台架（拆桨）**：PX4 `BAT_LOW_THR`/`COM_LOW_BAT_ACT` 读取成功/失败；
176/400 命令与实际状态；`kBootstrap` 原点保持流；中止停流、DISARM；**无 RC
自动流程**；65015/65013 v2 扩展字段。拆桨与机体固定要求同 §7.3。

**G5 室外飞行**：单机低高度，先自动起飞/悬停，再验证分配目标与返航；有人持 RC
作为测试保险，但 RC 不是软件门禁；证据归档。

验收工具（不接入正式程序）：

```bash
# SITL 全流程（WSL2；一次干净启动）：
python3 tools/sitl_pty_bridge.py          # 终端1：PTY 桥，保持运行
bash tools/sitl_restart.sh                # 终端2：PX4 SITL + GCS 心跳 + 机载
python3 tools/assignment_sitl.py --connection /tmp/gcs_test \
  --aircraft-system 1 --aircraft-component 25 \
  --assignment-id 1 --target-id 7 --interceptor-type 25 \
  --send-target --target-latitude <Home+20m 纬度> --target-longitude <Home 经度> \
  --target-altitude-m 2.0 --duration 45

# 取消 / 不授权（负向）
python3 tools/assignment_sitl.py --assignment-id 1 --cancel
python3 tools/assignment_sitl.py --assignment-id 1 --no-grant
# 定时取消（起飞前/后）：800ms 或 15000ms 后切 flags.bit1
python3 tools/assignment_sitl.py ... --cancel-after-ms 15000
# 目标丢失：先发 65010，15s 后停止
python3 tools/assignment_sitl.py ... --send-target --stop-target-after-ms 15000
```

`sitl_restart.sh` 启动的机载使用 `config/px4_sitl_assignment.json`
（`enable_control=true`，SITL 专用配置；地面站走 PTY）。`sitl_gcs.py` 以 255/190
提供 PX4 GCS 心跳并打印 Home。直连串口设备时 `--connection` 直接传设备路径
（pymavlink 默认 115200；不使用 `serial:` 前缀，该写法在 2.4.50 会被当作 UDP）。

台架/实机经 HM30 时沿用地面站链路连接串（如
`--connection udpout:192.168.144.12:19856`），仍须拆桨并满足 §7.3 安全要求。
切回只读运行（`enable_control=false`）时 65014 应回 `rejected/control_disabled`，
可用于先验证回执链路而不产生任何控制输出。

### 7.5 G5 复飞科目清单（2026-10-28 冻结，2026-11-19 按实飞记录重排）

G5 原定是**第一次真机室外飞行**，已于 2026-10-28（遥控）/ 10-30（自动起飞场次）/
11-17（完整架次）实际执行，**「首飞」不再是待办**。本节保留为**科目与判定线**，
按新保护（P2 两段降落、P3+P6'+P7' 估计器三级处置、P8' 中止降落）**复飞**时逐条打勾。
目标不是打靶，而是回答三个问题：机载能不能安全地把飞机带上天、能不能听懂地面站指令、
出问题时能不能自己回来。

> **「覆盖」一列是依据仓库日志（`0078_20261030_105811.log`、`log_61_2026-11-17…ulg`）
> 推断的，未经现场逐条确认**——打勾前请先核对当次证据；不确定就按"未覆盖"重新做一遍，
> 成本远低于漏项。


**前置条件（缺一不飞）**

| # | 项 | 要求 |
|---:|---|---|
| P1 | 机体与动力 | 桨已装、电机转向按 G4-2 结论、电池固定牢、机架无松动 |
| P2 | 配置 | `config/config.json`：`enable_control=true`（2026-10-30 起为仓库默认，切回只读运行改回 `false`）；`interception.enabled=false`；`actuator.gcs_fire_enabled=false`；`fence.enabled=true` |
| P3 | 围栏 | 地面站先划区并用 65018 下发，机载 `65019 fence_state=normal`；`config/zone.json` 已落盘；区域水平半径 ≥ 预期机动 3 倍、高度带覆盖飞行高度（建议 [0, 15m] Home 相对） |
| P4 | PX4 | `SDLOG_MODE=2`（启动即记到关机）；`COM_DISARM_PRFLT` 默认 10s；PX4 自带栅栏不启用（由机载多边形围栏接管） |
| P5 | 环境 | 净空半径 ≥50m、无人群/电线；风速 ≤5 m/s、无降水；GPS `fix=3D` 且卫星 ≥12、`eph ≤1.0m` |
| P6 | 兜底 | 遥控器全程手持：模式开关可切 Position/Stabilized，Kill 开关可用；地面站与机载链路心跳正常 |
| P7 | 证据 | 机载日志（`build/logs/`）、PX4 ulog、地面站事件日志三方时间对齐；每科目单独归档到 `tools/sitl_evidence/g5_<日期>/` |

**A. 必做科目**（判定线：**a + b + c + d + f + g 全绿**即「复飞通过」；能起飞、能听懂指令、能自己回来、能守区域）

| 序 | 科目 | 操作要点 | 通过标准 | 覆盖（推断，待现场确认） |
|---|---|---|---|---|
| G5-1a | 地面自检 + 围栏缓存 | 上电启动正式程序（默认配置或 `--config`）；**再重启一次进程** | `65013` 连接正常；`65019` 的 `zone_id/version` 与地面站一致、`fence_state=normal`；重启后日志出现「围栏区域缓存已装载」且 `zone_id/version` 不变 | 🟡 每次上电都过，**重启加载那条要专门看一次** |
| G5-1b | RC 手动起降（不接机载控制） | 遥控器手动起飞、悬停 30s、手动降落 | 姿态稳定、无异常振荡；地面站遥测连续 | ✅ 2026-10-28 维护者确认（机体已由遥控器正常飞过） |
| G5-1c | 自动起飞 | 发 65014（`assignment_sitl.py` 同款流程或地面站界面） | `S2→S3→S4→S5`；PX4 `6/0`、armed；高度到 `takeoff.height_m=2.0` 并稳定 5s；`65015 accepted`；`65013 availability=engaged` | 🟡 部分：10-30 场次被围栏高度带中止（已修）；11-17 完整架次用的是**旧保护** |
| G5-1d | 悬停保持 + 目标缺失中止 | 起飞后**不发 65010** | 目标失效期 `65013` bit5 置位、PX4 不退出 Offboard；10s 后 `65015 aborted` → S12 爬升到 5m → 返航 → S13 `AUTO.LAND` → S14 上锁 | ❌ 未见记录，需复飞 |
| G5-1f | 主动返航（65020） | 引导途中点地面站「主动返航」 | `65021 result=0`；`65015 reason=12 cancelled_by_gcs`；S12 返航段**机头朝飞行方向**；S13→S14 | 🟡 部分：11-17 口令链与 S12 成立，**落地段以翻滚收场**（正是 P2/P3/P8' 要补的） |
| G5-1g | 围栏越界（动作 hold / return **各一次**） | 地面站把区域改小到机体现处区域外，下发 65018 | `65019 VIOLATED` 后按动作执行：hold=原地保持不中止；return=S12 返航；**都不得进入 PX4 自身 failsafe** | ❌ 只触发过"高度带下限"（10-30，已修），两种水平动作都未验 |

**B. 可另场次**（不阻塞判定线，建议同场次做完）

| 序 | 科目 | 操作要点 | 通过标准 | 覆盖 |
|---|---|---|---|---|
| G5-1e | 目标引导 | 持续推 65010（目标距 Home 15~25m、高度 2m） | 朝目标点直线飞行（设定值=目标点）、无来回摆动；地面站可见轨迹 | 🟡 11-17 有引导任务，**轨迹质量需从日志复核** |
| G5-1h | 遥控接管与中止 | 飞行中遥控切 Position 人工接管；随后 Kill 或正常降落 | 机载 `ManualOverride` 后**停止争控**（不再发 setpoint）；人工完全接管；`65013 control_authority=0`、`control_source` 停在最后一次我们自己发意图的来源 | ❌ 11-17 飞手切 STABILIZED 时我方已 IDLE，**未覆盖本项语义** |
| G5-1i | 断链兜底 | 拔地面站电台（机载↔PX4 保持） | 机载继续飞（`enable_control` 下不依赖地面站）；看门狗行为不变；重连后 65013/65019 恢复 | ❌ 需复飞 |

**⚠️ 停机红线**：**G5-1h 任一时刻不通过 → 立即停飞整改**（"机载不争控"是飞手能救命的唯一保证）。

**复飞清单（只列还缺的，按建议顺序）**

1. **a** 地面自检 + **重启进程**验证围栏缓存加载（成本最低，先做）；
2. **c** 自动起飞全流程（含 `PAYLOAD`/高度稳定/65015 accepted）——用新保护重跑一遍；
3. **d** 目标缺失中止（不发 65010，等 10s 看是否 S12→S13→S14）；
4. **g** 围栏越界 **hold** 与 **return** 各一次（动作切换用 65018 下发，勿改机载配置）；
5. **f** 引导途中 65020 主动返航 → S12（机头朝飞）→ S13a 降至 1.2m → S13b `AUTO.LAND` → S14；
6. **h** 遥控接管（**红线项**：接管后机载必须立即停发 setpoint）；
7. **i** 拔电台断链兜底；
8. **e** 目标引导轨迹复核（可用 11-17 日志替代，不必专飞）。

**本次复飞必须额外看的 4 项（2026-11-25 重构新保护，详见 [`降落与估计器保护重构方案-2026-11-25.md`](降落与估计器保护重构方案-2026-11-25.md) §5）**

1. 启动日志 `估计器保护配置: 启用（L1/L2 统一置 bit14、切 AUTO.LOITER(HOLD 4/3)+核对ACK…）` 与 `降落两段配置: … 低速档=0.30m/s@<=3.5m … S13b 不主动发 DISARM` 与 `config.json` 一致；
2. 核对 PX4 飞控参数：`EKF2_HGT_REF=1`、`SYS_HAS_NUM_DIST=1`、`EKF2_RNG_CTRL=1`、`EKF2_RNG_A_HMAX=5.0`、`COM_OBL_RC_ACT=5`（Hold）、`COM_DISARM_LAND=2.0`；
3. **全程不应出现** `估计器降级` WARN，且机载日志中「真气压 AGL（`altitude_monotonic`）vs EKF 相对高度」差值稳定在 `< 1.5 m`；若真触发 L1/L2，确认 65013 bit14 置位且飞控切入 `AUTO.LOITER(4/3)` HOLD（不再切 POSCTL、不再有界爬升）；
4. S13a 降至 `≤3.5 m` 切 `0.3 m/s` 慢降 → `1.2 m` 经雷达 AGL 交 `AUTO.LAND` → 触地 2 s 后由 PX4 `COM_DISARM_LAND` 自主上锁（机载 S13b 全程 0 次主动 `DISARM`）→ S14 收口。

**G5-2（另立，不在本次复飞范围）**：视觉跟踪与拦截——双目锁定、S7 伺服到 `d_exp=4m`、
S9 射程窗口、187 发射。需 `interception.enabled=true` + `interception_device` 真机装配。
`d_exp_m=4.0` 与 `interception.max_range_m=8.0` 已落在同一窗口（2026-11-30 由 6.0 调整为 4.0），
再单独立清单。

**安全红线**（与 §7.3 一致，复飞同样适用）：无桨不测；地面站看不到信号不起飞；
RC 不在手不起飞；围栏未生效不起飞；第一场次必须低空（≤5m）且有人在旁可随时接管。

**记录模板**（每科目一行，归档到 `tools/sitl_evidence/g5_<日期>/README.md`）：

```text
| 科目 | 时间 | 结果 | 关键证据（日志行/数值） | 备注 |
| G5-1c 自动起飞 | 14:32:10 | PASS | S2→S3→S4→S5、65015 accepted、高度 2.02m | 风 3m/s |
```
