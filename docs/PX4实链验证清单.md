# PX4 实链验证清单（真机，只读段 + 控制门禁）

> 用途：PX4（装机体 + GPS，可出 Home）到位后的实链验证，逐条打勾并记录日志。
> 最后更新：2026-12-30。现行口径：`EstimatorGuard` 纯观测（2026-12-23 起），
> S13 分层降落（7m→5m 线性减速、5m 交 `AUTO.LAND`），PX4 串口 921600 8N1，
> 遥测流表与节拍以 `config/config.json` 为唯一入口；测试基线见 [`README.md`](README.md)。
> **§0~§6 为只读段**：不绑定 `Px4Setpoint`、不发 ARM/模式切换/起飞/降落；做该段时用
> **只读运行**（`runtime.enable_control=false`；2026-10-30 起仓库默认为控制运行，
> 用 `--config` 指向只读副本，勿改入库配置）。§7 G4 台架会在拆桨/固定/RC 接管条件下输出控制（台架工具），
> 不属于只读段。现场条件：室内（2026-10-10）与室外（2026-10-15）只读验证均已完成；
> **室内无 GPS fix / Home 不是通信问题**，不要按串口故障排查（见 §4）。

## 0. 前置检查（上电前，一次性）

| # | 项 | 命令/期望 | 结论 |
|---|---|---|---|
| 1 | 接线：香橙派 UART6 ↔ PX4 TELEM，**`uart6-m1`**（与排针一致） | 见 [`部署与打包.md`](部署与打包.md) §9.2 | |
| 2 | 权限：当前用户在 `dialout` 组 | `groups \| grep dialout` | |
| 3 | 串口未被系统控制台占用 | `sudo lsof /dev/ttyS1`；`systemctl status serial-getty@ttyS1` | |
| 4 | 配置：`px4.serial.device=/dev/ttyS1`、**921600 8N1**、`read_timeout_ms=5`、`firmware_version=1.17.0`；PX4 侧对应串口同步 921600、`MAV_0_RATE=0`（自动） | `config/config.json` | |
| 5 | 遥测流表：`px4.message_interval_requests`（ATTITUDE/LOCAL_POSITION_NED 50Hz=20ms 等）与 `one_shot_message_requests` 只在 `config/config.json` 改，改完重启 | `config/config.json`；启动日志 `fingerprint=` 应变化 | |
| 6 | 硬件安全：**拆螺旋桨**、TTL 电平兼容、共地 | 见 `tools/probes/px4_link_smoke.md` §4.3 | |
| 7 | PX4 上电（USB 或电池），GPS 天线接好 | PX4 指示灯正常 | |

## 1. 第 1 步：纯链路冒烟（独立于主程序，推荐先做）

```bash
./build/px4_link_smoke --duration 30
echo "退出码=$?"
```

判读（完整列表见 `tools/probes/px4_link_smoke.md` §5）：

| 项 | 期望 |
|---|---|
| `[PASS] PX4 HEARTBEAT` | 心跳建立 |
| `[PASS] 测试结束时心跳仍连接` | 链路稳定 |
| `[PASS] 遥测请求 COMMAND_ACK` | 主动请求被接受 |
| `[PASS] AUTOPILOT_VERSION 收到` | 固件版本可读 |
| 其他遥测（ATTITUDE 等） | 缺项只记 WARN，不判基础链路失败 |

不通过 → `tools/probes/px4_link_smoke.md` §7 排查要点 + [`故障排查手册.md`](故障排查手册.md) 第 10 节。

## 2. 第 2 步：主程序实链（只读副本，逐条对照启动日志与摘要）

用只读副本启动（复制 `config/config.json` 后把 `runtime.enable_control` 改为 `false`；不要改入库配置）：

```bash
./build/drone_control --config /path/to/readonly-config.json
```

| # | 项 | 期望日志/现象 | 室内可达 |
|---|---|---|---|
| 1 | 配置加载 | `正式主程序加载配置: path=… fingerprint=<16位hex> leaf_keys=… sources=…` | ✅ |
| 2 | 串口打开 | `串口打开成功: device=/dev/ttyS1 baud=921600` | ✅ |
| 3 | 链路启动 | `PX4 通信启动: transport=serial:/dev/ttyS1@921600` | ✅ |
| 4 | 心跳 | `PX4 心跳已连接: source=1/1 mode=… armed=…` | ✅ |
| 5 | 固件版本 | `PX4 固件版本上报: reported=1.17.0`（与配置一致） | ✅ |
| 6 | 遥测快照 | 地面站下行有真实姿态/电池；`FlightStateSnapshot` 计数增长（目标 50Hz/20ms 节拍）；ATTITUDE/LOCAL_POSITION_NED 实际 50Hz 需用 PX4 `mavlink status streams` 核对（§0 第 5 项与 §4） | ✅（GPS 项除外） |
| 7 | 健康 | 无 `健康数据源超时: px4` | ✅ |
| 8 | 状态机 | `SELF_CHECK → READY`（需 GPS fix + Home 有效） | ⛔ 需室外 |
| 9 | TargetEstimator | `UpdateCount()` 增长、出有效 NED 观测状态（需 Home） | ⛔ 需室外 |
| 10 | 安全 | 日志无 ARM/模式/setpoint；`PX4 命令 ACK` 全部 `internal=true` | ✅ 必查 |

## 3. 安全红线（每次运行都确认）

- 螺旋桨已拆；
- 只读段程序可见的主动内容只有 HEARTBEAT 与 `REQUEST_MESSAGE`/`SET_MESSAGE_INTERVAL`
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

**室外已补齐（2026-10-15）**：`SELF_CHECK → READY`（15:01:42 两会话独立复现）、
`TargetEstimator` 出 NED 观测（目标 UPDATE → 估计器接受 → `READY→GPS_APPROACH`）、地面站显示 Home；
结论已回填 §6 与 [`开发进度.md`](开发进度.md)。

**已坐实的现场结论（保留，后续复飞仍适用）**：

- **Home 漂移 = PX4/GNSS 侧行为**：2026-10-15 室外 GPS 3D/DGPS、21~29 颗卫星下 Home 仍持续变化
  （楼旁 12 分钟水平包络 ~20m×5m、高度包络 22m），**维护者现场确认 QGC 同源数据同步漂移**，机载无责。
  2026-10-16 方案 C 落地后目标估计器改用 EKF 锚点（`GPS_GLOBAL_ORIGIN #49`）换算基准，
  Home 变化只记诊断、不再重置滤波器；2026-10-19 板上核对（0041/0043）：锚点 `收1` 恒定、无 Home 触发重置，
  目标 NED 在 1→1800 / 1→700 条观测中稳定（后端名义 5Hz、实测 ≈4.8Hz）。
- **高度通道**：2026-10-15 室外稳定固定下 EKF 高度曾平滑大幅往复（形态偏气压漂移 + GNSS 高度噪声混合），
  与 Home 漂移同一议题；现行高度出口为 雷达 AGL → EKF 差分（裸气压仅交叉校验/诊断）。
- **链路余量**：2026-10-15 25Hz 遥测时代实测无 `健康数据源超时: px4`、无丢包告警（该次 ground_station
  一次 13s 超时为地面站设备重启，属预期）。**2026-12-30 起 ATTITUDE/LOCAL_POSITION_NED 提至 50Hz（20ms）、
  FlightState 快照 20ms**：显式请求流约 7.9kB/s（含 setpoint 约 9.9kB/s），921600 线路理论 ≈92.2kB/s；但 PX4 默认 onboard 流可能占用带宽、
  非 const-rate 流可能被整体套 `rate_mult`——实链必须用 PX4 shell `mavlink status streams` 核对各流
  actual rate 与 rate multiplier（期望 ATTITUDE/LOCAL_POSITION_NED ≈50Hz 且串口不饱和）。
- **GS 心跳/时间同步偶发中断**（2026-10-19 0041 两次：16:02:26 `SYNCHRONIZED→DEGRADED`、16:02:45 心跳超时
  3000ms，各触发一次估计器 `previous_state_expired` 重置后自动恢复；0043 窗口约 2.5 分钟未复现）；
  GS 侧诊断（`GS_HB_DIAG_LOG`、`/api/health`）已加，待更长驻留定位。双目 0% 有效已于 2026-10-20 定位为
  超出 ≈7.95m 量程（<8m 近距有效占比 99.2%）；卷尺级精度仍待验收。

## 5. 异常处置（指向，不在此重复）

| 现象 | 去处 |
|---|---|
| 串口打不开/被占用 | [`故障排查手册.md`](故障排查手册.md) 第 10.1/10.2 节 |
| 打开但无心跳 | 同上 10.3 + `tools/probes/px4_link_smoke.md` §7 |
| 心跳超时告警 | [`故障排查手册.md`](故障排查手册.md) 第 14 节 |
| 状态机停留自检 | [`故障排查手册.md`](故障排查手册.md) 第 13 节 + §4 判定表 |
| 目标估计等待 EKF 锚点 | [`故障排查手册.md`](故障排查手册.md) 第 12 节 |

## 6. 结果记录（回填用）

| 日期 | 环境 | 冒烟 | 串口/心跳 | 固件/遥测 | 状态机 | NED 观测 | 备注 |
|---|---|---|---|---|---|---|---|
| 2026-10-10 | 室内 | 未跑（直接主程序） | ✅ | ✅ | ⛔ 待室外 | ⛔ 待室外 | 日志 `0028_20261010_155340.log`；心跳 `source=1/1 mode=4/3 armed=false`；一条 512 请求被拒（result=2）与 AUTOPILOT_VERSION 成功对照，应为 HOME_POSITION(242) 因无 Home 被拒，属室内预期 |
| 2026-10-15 | 室外（楼旁/开阔高点） | 未跑（直接主程序） | ✅ | ✅ | ✅ `SELF_CHECK→READY`（15:01:42，两会话复现） | ✅ 目标 UPDATE（ACK accepted rtt 97ms）→ 估计器 NED（N=-49.11 E=19.85 D=150.18）→ `READY→GPS_APPROACH` | 日志 `0034_20261015_144015.log` 及 15:00 会话；GPS 3D→3D DGPS；**Home 漂移对照达成**（QGC 同源亦游走，详见 §4）；双目有效占比 0%（后定位超量程）；TIMESYNC rtt 77~126ms |
| 2026-10-19 | 地面（GPS 3D/DGPS） | 未跑（直接主程序） | ✅ | ✅ | ✅ `SELF_CHECK→READY`（15:59:03） | ✅ 目标 UPDATE→NED（N=-22.70 E=-6.70 D=-36.98，1→1800 条）→ `GPS_APPROACH` | 日志 `0041_20261019_155833.log`；**方案 C 板上核对通过**：Home 漂移仅诊断、锚点 `收1` 恒定、无 Home 重置；16:02:26/16:02:45 GS 心跳与时间同步各中断一次、触发重置后自动恢复；双目无检测；安全：无 ARM/模式/setpoint |
| 2026-10-19（0043） | 地面（GPS 3D/DGPS） | 未跑（直接主程序） | ✅ | ✅ | ✅ `SELF_CHECK→READY`（16:39:22） | ✅ 目标 UPDATE→NED（N=-32.03 E=2.67 D=-19.70，1→700 条）→ `GPS_APPROACH` | 日志 `0043_20261019_163836.log`；后端持续发送生效：名义 5Hz、实测 ≈4.8Hz，无目标过期/估计器重置；锚点恒定、Home 漂移仅诊断；GS 心跳正常；双目无检测；安全：无控制输出 |

## 7. 阶段四控制接入门禁（2026-10-14 建立）

本节收录阶段四控制接入路径（T1~T12）的门禁清单。**SITL 门禁（G1~G3）与实机分离**：不接真实 PX4，UDP 连 PX4 SITL。

### 7.1 SITL 门禁实跑（线下执行项）

| 门禁 | 命令（构建目录内） | 通过标准 | 状态 |
|---|---|---|---|
| G1 回归 | 第 0~3D 分阶段原样复跑（`--sitl-zero-velocity` … `--sitl-offboard-loss`） | 全部 PASS（退出码 0） | ✅ 2026-10-14（WSL2，七级全 PASS） |
| G2 执行层 | `./px4_link_smoke --config config/px4_sitl.json --duration 90 --sitl-stage4-controller` | 报告全 PASS（零速漂移/阶跃斜率/停发刹车/退出时延/降落上锁） | ✅ 2026-10-14 全 PASS；2026-10-22 新 ACK 时序回归 PASS：零速漂移 0.0507m、斜率 2m/s²、稳态 1.87575m/s、COAST 过零 1600ms、IDLE→退出 Offboard 1799ms（证据 `tools/evidence/sitl/stage4_controller_20261022.log`） |
| G3 全链 | `./px4_link_smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-mission` | 报告全 PASS（迁移序列 S5→S6→S7→回退、交接连续、备份接管、围栏钳制、模式停发 ≤200ms） | ✅ 2026-10-14 全 PASS；2026-10-22/10-28 复测 PASS：迁移 `0→1→2→5→6→7→5`、交接缝 201ms、切非 Offboard 停发 21ms。**场景之间必须 `stop`**，否则出现悬停窗口/包线假失败（会话卫生，非回归）；证据 `tools/evidence/sitl/g5_prep_20261028/` |
| P3 前馈专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 90 --sitl-stage4-feedforward [--feedforward]` | 前馈到达 PX4、S5 稳态滞后 A/B、包线/回收链安全 | ✅ 2026-10-19：FF off 滞后均值 1.391m / p95 1.492m；FF on 0.321m / 0.400m，p95 降低 73.2%；G3 以 FF=false 同步复跑全 PASS |
| S11~S14 返航专项（非门禁） | `./px4_link_smoke --config config/px4_sitl_return.json --duration 120 --sitl-stage4-return` | S9/S10 入口→发射→S12 返航 Home→S13 分层降落→S14 收口；包线/回收链安全 | ✅ 2026-10-19/10-21/10-22/10-28 全 PASS：迁移 11 次/错误 0；187 触发与复位 ACK accepted，间隔 1596~1607ms（reset_delay 1500ms）；证据 `tools/evidence/return/`、`tools/evidence/sitl/g5_prep_20261028/` |
| 65020 主动返航专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-command` | S7 锁定后 65020 → 65021 `result=0`；不经 S9/S10；S12 带 `USE_YAW` 指向 Home；S12→S13→S14 | ✅ 2026-10-28 全 PASS：`65021 result=0 reason=0 state=12`；返航航向 276 样本指向 Home；迁移 8 次/错误 0；证据 `tools/evidence/sitl/command_fence_20261028/` |
| 65018 围栏专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-fence` | 注入方形区域 → 65019 `VIOLATED`；设定值钳在区域内；S12→S13→S14 | ✅ 2026-10-28 全 PASS：`zone=21/1` 半径 20m，65019 `VIOLATED` 持续 901ms；最大设定值模长 18.98m ≤20m；迁移 8 次/错误 0；证据同上目录 |
| 65014+65020 中止回执专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-command-assigned` | 已接受分配后 65020 → 65021 `result=0` **且 65015 `reason=12 cancelled_by_gcs` 必发**；S12→S13→S14；不经 S9/S10 | ✅ 2026-10-28 全 PASS：65021 接受=是、65015 cancelled=是，迁移 8 次/错误 0；证据 `tools/evidence/sitl/command_fence_20261028/stage4_command_assigned_20261028_pass.log` |
| 65018 land 降落专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-land` | 注入 action=land 区域 → 65019 `VIOLATED` 后直接进 S13（不经 S12）→ S14 上锁 | ✅ 2026-10-28 PASS：首次越界 `距边界=-3.97m`，状态机 `7→13→14`、迁移 7 次/错误 0；证据 `.../stage4_fence_land_20261028_pass.log` |
| 65018 高度带专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-altitude` | 水平距边界 76m（区内）+ 相对高度 1.0m 低于下界 2m → 65019 `VIOLATED` → S12→S13→S14 | ✅ 2026-10-28 PASS：首次越界 `距边界=76.38m`、`高度=1.04m<2m`，爬升 5.02m 后返航，迁移 8 次/错误 0；证据 `.../stage4_fence_altitude_20261028_pass.log` |
| 65018 hold 保持专项（非门禁） | `./px4_link_smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-hold` | 注入 action=hold 区域 → 65019 `VIOLATED` 后观察窗内不中止、设定点停区内且不追目标；随后 65020 收尾走 S12→S13→S14 | ✅ 2026-10-28 全 PASS：观察窗 2500ms 内 `state=7`，hold 区内设定点 38 帧、离目标最近 21.03m、最大设定值模长 18.97m（诊断偏差 6.88m 为控制器按 margin 回拉）；证据同目录 |

SITL 门禁运行环境：本机 WSL2 Ubuntu 24.04（`~/PX4-Autopilot` v1.17.0 + Gazebo Harmonic 8.15 + `~/drone_test` 构建）；
启动命令与前置条件见 `tools/probes/px4_link_smoke.md` §2.2。仿真机（192.168.31.209，v1.18-beta 主线 + 老 CPU 不实时）
已弃用——EKF2 卡假位置/无航向参考系算力不足所致。

判读与排查见 `tools/probes/px4_link_smoke.md` §2.1/§2.2/§7；失败处置纪律：G2 起任一级出现非预期位移、
非预期 armed、PX4 failsafe 触发，按缺陷处理，禁止调参掩盖。

### 7.2 `enable_control` 打开前置清单（缺一不可，设计 §6）

| # | 条件 | 证据位置 | 状态 |
|---|---|---|---|
| 1 | G0~G4 全部通过 | 本文件 §7.1/§7.3 + [`开发进度.md`](开发进度.md) | ✅ 2026-10-28（G1~G3 SITL 全 PASS；G4-1~G4-5 全绿） |
| 2 | 双目测距卷尺级精度验收 + fxB 绝对精度对齐 | 独立测试工程结论回填 | 🟡 调试期非阻塞（**2026-10-29 维护者裁决**：双目现在可用，不需要很高精度）。现状：室外 <8m 近距有效占比 99.2%（2026-10-20）；卷尺级/fxB 对齐未做。当前 S7 `d_exp_m=2.0`、S9 窗口 `[2.0, 8.0]m`，误差会影响近距交会与射程判据，**转正式打靶前必须复核** |
| 3 | 控制律参数整定完成（非占位值：heading.gain / vertical.vz_gain / distance PID / 限幅） | SITL/回放整定记录 + 闭环仿真 | ✅ 2026-10-14 SITL `--sitl-stage4-tune` 五轮整定；2026-12-30 闭环仿真整定（`visual_response_simulation_test` 10 项：6→2m 过冲、垂直丢锁与横向 settle 改善）后当前生产：`heading.gain=1.2`（0.9→1.2）、`vertical.vz_gain=0.1`、`distance` PID **1.8/0.25/0.1**（Ki/积分限幅保持 0.25/6.0，2026-12-18 近距三轴整定 Kp 1.0→1.8）、`velocity_lag_s=0.2`（0→0.2）、`accel_limit.ax_mps2=3.0`、`az_mps2=3.0`（1.5→3.0）、`d_exp_m=2.0`（2026-12-17 由 4.0 调整为 2.0，与 S5 standoff 2.0m 对齐） |
| 4 | 相机安装外参（`target_estimator.visual.mount_*`） | 标定参数入库 | 🟡 调试期非阻塞（2026-10-29 裁决：双目非固定安装、平视向前即可）。当前 `mount_x_m=0`、`mount_y_m=-0.030`、`mount_z_m=-0.035`（左目光心相对飞控/IMU，机体系前/右/下，单位 m；基线约 0.060m）、`mount_*_deg` 保持 0；双目架改动后若出现系统性左右偏，再补标定 |
| 5 | 围栏参数按试飞场地冻结 | **改为场次操作** | 🟡 已由地面站接管：每场起飞前 Web「共享区域」划多边形 → `65018` 下发 → 机载 `config/zone.json` 缓存并自治执行；`fence.enabled=true` 默认开启，无缓存且未收到 65018 时按 `fence.default_*`（100m 半边长/高度带 0~30m）以 Home 为中心生成默认方形区域并落盘；围栏只有多边形一种 |
| 6 | 室外实链只读验证通过（状态机越自检、NED 观测正常） | 本文件 §4/§6 回填 | ✅ 2026-10-15（SELF_CHECK→READY 两会话复现；目标 UPDATE→估计器出 NED→GPS_APPROACH；Home 漂移对照坐实 PX4/GNSS 侧行为；链路无超时。双目 0% 已于 2026-10-20 定位为超出 ≈7.95m 量程，<8m 近距有效占比 99.2%；卷尺级精度仍待验收） |

> 2026-10-19 补测（0041/0043）：方案 C 板上核对通过（Home 漂移仅诊断、锚点 `收1` 恒定、无 Home 重置）；
> 0041 中 GS 心跳/时间同步两次中断复现后均自动恢复；0043 目标流窗口未再出现心跳超时。

回滚通道：把 `config/config.json` 的 `runtime.enable_control` 改回 `false` 重启即 **只读运行**
（定义见 [`运行模式与模块状态定义.md`](运行模式与模块状态定义.md)）。2026-10-30 起仓库默认 `true`；
两个发射闸门 `interception.enabled`、`actuator.gcs_fire_enabled` 保持 `false`。

### 7.3 G4/G5 线下执行清单（拆桨台架 / 室外飞行）

| 序 | 项 | 环境 | 通过标准 | 状态 |
|---|---|---|---|---|
| G4-1 | ARM/Offboard 流程（真实 PX4 + 机体，卸桨） | 台架 | 模式/上锁序列与 SITL 一致，电机仅怠速级响应 | ✅ 2026-10-21（自动序列通过；现场确认电机仅怠速） |
| G4-2 | 电机输出方向（位置/速度意图小量激励） | 台架 | 方向正确、无反转 | ✅ 2026-10-28（维护者确认：**遥控器成功飞行**，电机转向/位置正确、无反转；2026-10-21 台架四向设定值方向全部正确）。判读方法见 `tools/probes/px4_link_smoke.md` §2.5 |
| G4-3 | 捕网 PWM 行程/方向与 ACK/保持时序（DO_SET_ACTUATOR 触发/复位） | 台架 | 机构到位、方向正确；PX4 通道/功能/映射已确认：MAIN5 = `Peripheral via Actuator Set 1`，`PWM_MAIN_MIN5=1000` / `PWM_MAIN_MAX5=2000` / `PWM_MAIN_DIS5=1500`、Rev Range=off（2026-10-28 实测校准）；机载 `net_channel=1`，只发归一化 -0.7/0.0；触发 ACK accepted → 保持 `reset_delay`（**2026-10-23 冻结 1.5s**）→ 自动发复位行程 → 复位 ACK accepted → 回 Ready；ACK 超时/断连时执行器进入故障（日志 ERROR、状态机 S16/bit4、取消待发命令、不补发复位） | ✅ 2026-10-23 机制与参数冻结（舵机式机构、纯 PWM 驱动；发射方向与机头一致，有效射程 = 双目测距极限 ≤8m，`interception.max_range_m=8.0`）。**实物发射有效性**转为 G5 前实机观察项，不阻塞控制门禁；自动模式仍不得触发（`interception.enabled=false`）。**2026-10-28 拆桨台架实测**：`actuator_outputs` 1500→1150（保持 1.5s）→1500µs、舵机到位 |
| G4-5 | 地面站直控捕网发射（65016/65017）：本地副本 `gcs_fire_enabled=true` 启动程序，用 `tools/sitl/net_fire_tester.py` 发 65016 | 台架（**拆桨**） | 落地且未解锁回 65017 `ACCEPTED→COMPLETED`；解锁/未落地/无确认位分别回 `ARMED`/`NOT_LANDED`/`CONFIRMATION_MISSING`；同一 `command_id` 重发只受理一次；舵机行程正常 | ✅ 2026-10-28 拆桨台架实跑通过：65016 → 65017 `ACCEPTED` → 187 触发 `norm=-0.70` → 保持 1.5s → 复位 `norm=0.00` → `COMPLETED`；`actuator_outputs` 1500→1150→1500、舵机到位；同日志 `setpoint_count=0`（只读运行零飞行控制输出）。负向用例（ARMED/NOT_LANDED/CONFIRMATION_MISSING/DUPLICATE/NO_REMAINING_SHOTS/FLIGHT_STATE_STALE）待补录；证据日志 `0068_20261028_144754.log` |
| G4-4 | 断链失控保护（拔串口/停 setpoint） | 台架 | 停发/上锁符合预期（机载侧：停意图/关串口/心跳停止/刷盘；PX4 failsafe 归飞控配置） | ✅ 2026-10-21 机载侧：停 setpoint 分支（COAST/IDLE、退出 Offboard 1972ms、DISARM）+ 拔串口分支（停意图/关串口/心跳停止/刷盘/退出码 4）；PX4 failsafe 不属于机载软件判定范围 |
| G5-1 | 室外飞行科目（低空低速、RC 兜底） | 室外 | 科目与前置条件见 **§7.5**（P1~P7 前置 + G5-1a~1i 科目；a+b+c+d+f+g 全绿即通过） | 🟡 2026-10-28 清单冻结；**实机已飞多个场次**（10-28 遥控 / 10-30 自动起飞 / 11-17 完整架次），尚无全绿判定记录 |

**G4 串口台架入口（2026-10-20 落地）**：

```bash
# 拆桨、机体固定、遥控器可随时接管；PX4 已落地且未解锁
./build/px4_link_smoke --config config/config.json --duration 60 \
  --bench-stage4-controller --bench-ack-props-off
echo "退出码=$?"
```

- 仅允许 `serial`；`--bench-ack-props-off` 缺失时启动前拒绝；
- 预检要求 `landed=是`、`armed=否`、局部位置/姿态有效且 **RC_CHANNELS 在线**（RC 流缺失时超时拒绝，不能只靠命令行确认绕过）；
- PX4 默认 `COM_DISARM_PRFLT=10s`（解锁后未起飞自动上锁），台架序列已压缩到解锁后约 7.5s；需更长人工观察时先在 QGC 临时调到 ≥30s，测后恢复；
- 自动流程覆盖 G4-1/2/4 的序列、ACK、四向设定值方向、停发 Offboard 退出与 DISARM；G4-1 电机怠速已人工确认，G4-2 机体实际方向已由遥控器飞行确认；
- G4-3 捕网执行器**不自动触发**：MAIN5 映射/行程已确认（`0.0→1500µs`、`-0.7→1150µs`）；人工首次触发仍须核对 ACK/保持时序，断连/ACK 超时应看到执行器故障日志与 S16（bit4）；
- 安全：预检必须 landed+disarmed；离地硬判据为 `landed=false` 持续 1s 且本地上升 >0.25m；本地位置漂移只作诊断；
- 详细步骤、报告字段与退出码见 `tools/probes/px4_link_smoke.md` §2.5。

**台架执行经验（2026-10-21 起）**：

- 预检强制 **RC_CHANNELS 在线**；ARM ACK 拒绝时立即打印 result 并中止；解锁后未接管会被 `COM_DISARM_PRFLT` 10s 自动上锁，台架脚本已压缩到解锁后约 7.5s 并提示把 `COM_DISARM_PRFLT` 临时调大。
- 2026-10-21（修复后）自动部分通过：零速漂移 0.1157m（≤0.15）、四向设定值方向全部正确、COAST/IDLE 触发、IDLE→退出 Offboard 1972ms（≤2200ms）、停发后额外发送 0 条、落地 DISARM 确认；G4-1 电机仅怠速 ✅。G4-4 拔串口分支：心跳断开后停意图、关串口/心跳、刷盘、退出码 4；没有尝试 AUTO.LAND/DISARM（PX4 是独立系统，其 `COM_OF_LOSS_T`/`COM_OBL_RC_ACT`、退出 Offboard/上锁由飞控自身负责，需要时用 QGC 另行核对，不阻塞门禁）。
- 生产 `Px4Link` 已实现串口断链自动重连（2026-10-21）：连续读错误后关闭端口/置 disconnected、清命令与遥测、按 `reconnect_interval` 重开；重连期间控制器授权链停发，成功后等待新心跳，进程不退出。该行为与台架工具“断链退出码 4”不同，需分别验证。

### 7.4 多机任务分配与自动起飞门禁（2026-10-22 建立）

协议与状态机口径见 [`地面站目标位置与时间同步协议.md`](地面站目标位置与时间同步协议.md) 与 [`状态机设计.md`](状态机设计.md)。
机载已实现 65014/65015/65013 v2、`MissionAssignmentTracker`、S2→S3→S4→S5、
`FlightController::kBootstrap` 与电池守卫。**SITL 专项 2026-10-22 已实跑**；台架（拆桨）与 G5 仍未执行。

**SITL 专项**（255/190 模拟地面站，定向发送 65014，不依赖 RC）：

| # | 场景 | 通过标准 | 状态 |
|---:|---|---|---|
| 1 | 正常自动起飞 | S2→S3→S4→S5；PX4 模式 6/0、armed、高度/位置达标；65015 accepted、65013 availability 依次 assigned/engaged | ✅ 2026-10-22 |
| 2 | 无分配 | 不起飞、不发 176/400 | ✅ 2026-10-22 |
| 3 | 地址错误/类型不匹配 | 静默忽略、不回 65015；类型不匹配回 rejected | ✅ 2026-10-22 |
| 4 | 176 超时/ACK 拒绝、400 超时/ACK 拒绝 | 中止、保持地面/上锁、65015 aborted | ✅ 2026-10-22（176 超时、400 超时、400 ACK 拒绝、PX4 GCS 丢失外部失效；176 ACK 拒绝无法单点注入，单测覆盖） |
| 5 | bootstrap 超时 | 控制器停流回 IDLE、状态机中止 | ⚠️ 结构性不可达：配置校验要求 `bootstrap_timeout > lead+mode+arm`，S3 模式/解锁超时总先触发；S3 中止后控制器 BOOTSTRAP→IDLE 已在 4a/4b 观测 |
| 6 | 起飞前取消 / 起飞后取消 | 前者回 READY；后者 S12→S13→S14 | ✅ 2026-10-22（起飞前取消补齐 DISARM 竞态） |
| 7 | 目标等待超时 / 目标丢失超时 | 目标失效期间**原地保持**（65013 bit5、PX4 不退出 Offboard），10s 看门狗 → 65015 aborted → S12 由机载位置返航（不再由 PX4 RTL 抢先） | ✅ 2026-10-22 新语义复跑：7b 保持 10009ms→`target_lost`→S12 爬 5m→返航→S13/S14；7a 保持 10009ms→`target_wait_timeout`→S12；保持期间无 COAST、PX4 无 RTL；证据 `tools/evidence/sitl/assignment_hold_20261022/` |
| 8 | 低电 / 电池遥测失效 | S12，不走 PX4 RTL；遥测失效立即中止 | ✅ 2026-10-22（修复 BAT_LOW_THR 量纲） |
| 9 | 中止后清理 | 无残留 setpoint、无重试、无重复 ARM | ✅ 2026-10-22 |
| 10 | 回归 | G2/G3/stage4-return 仍 PASS | ✅ 2026-10-22（G3 迁移 0→1→2→5→6→7→5、交接缝 201ms；stage4-return 187 间隔 1609ms、迁移 11 次/错误 0；证据 `tools/evidence/sitl/assignment_hold_20261022/regression_*`） |

**证据**：`tools/evidence/sitl/assignment_20261022/`（场景→日志映射、运行步骤、发现与修复见该目录 `README.md`）。

**S5 目标失效原地保持（2026-10-22 设计决策，已落地）**：专项实跑发现目标丢失后机载停发意图 → 控制器
COAST/IDLE → PX4 在 `COM_OF_LOSS_T`（1s）后按失效兜底回落 Position，SITL 无 RC、`NAV_RCL_ACT=2`（Return）
使其升级为 **AUTO.RTL**，10s 看门狗到点时 PX4 已接管，S12 无法执行。现改为：S5 目标失效期间保持
**原地保持**位置意图（目标=PX4 当前局部位置、无前馈、10Hz、原因码 9、65013 bit5；累计上限
`takeoff.target_hold_max_ms` 默认 60s），使 PX4 全程留在 Offboard，看门狗到点后由 S12 接管返航；
同日按新语义复跑通过（7a/7b 保持 10009ms、期间无 COAST、PX4 无 RTL、S12 机载 5m 返航后 S13/S14；
证据 `tools/evidence/sitl/assignment_hold_20261022/`）。单测覆盖保持目标/无前馈/10Hz 续流、3 拍恢复迟滞、
只读运行不保持、局部位置无效回落、累计上限两条回执路径与“引导期间不因累计中止”。

**本次 SITL 发现（已修复）**：`BAT_LOW_THR` 为 PX4 norm（0.15=15%），机载原按百分比直接比较导致低电守卫永不触发，
`Px4Link` 现读取时 ×100（单测与 SITL 15.0%/50.0% 复核）；400 ACK 已 accepted 但 armed 位未刷新时地面取消，
现按“armed 或本轮 ACK accepted”补发一次 DISARM；S12 进入时 PX4 已自行 RTL 落地/上锁、模式又恢复 Offboard 时
原逻辑会卡到返航超时，现先判 `landed && !armed` 直接 S13→S14；关闭“65010 单独 S2→S5”后
stage4-tune/feedforward/return 工具在自身起飞后以测试钩子显式进入 S5（仅工具装配）。

**台架（拆桨）**：PX4 `BAT_LOW_THR`/`COM_LOW_BAT_ACT` 读取成功/失败；176/400 命令与实际状态；
`kBootstrap` 原点保持流；中止停流、DISARM；**无 RC 自动流程**；65015/65013 v2 扩展字段。拆桨与机体固定要求同 §7.3。

**G5 室外飞行**：单机低高度，先自动起飞/悬停，再验证分配目标与返航；有人持 RC 作为测试保险，但 RC 不是软件门禁；证据归档。

验收工具（不接入正式程序）：

```bash
# SITL 全流程（WSL2；一次干净启动）：
python3 tools/sitl/sitl_pty_bridge.py          # 终端1：PTY 桥，保持运行
bash tools/sitl/sitl_restart.sh                # 终端2：PX4 SITL + GCS 心跳 + 机载
python3 tools/sitl/assignment_sitl.py --connection /tmp/gcs_test \
  --aircraft-system 1 --aircraft-component 25 \
  --assignment-id 1 --target-id 7 --interceptor-type 25 \
  --send-target --target-latitude <Home+20m 纬度> --target-longitude <Home 经度> \
  --target-altitude-m 2.0 --duration 45

# 取消 / 不授权（负向）
python3 tools/sitl/assignment_sitl.py --assignment-id 1 --cancel
python3 tools/sitl/assignment_sitl.py --assignment-id 1 --no-grant
# 定时取消（起飞前/后）：800ms 或 15000ms 后切 flags.bit1
python3 tools/sitl/assignment_sitl.py ... --cancel-after-ms 15000
# 目标丢失：先发 65010，15s 后停止
python3 tools/sitl/assignment_sitl.py ... --send-target --stop-target-after-ms 15000
```

`sitl_restart.sh` 启动的机载使用 `config/px4_sitl_assignment.json`（`enable_control=true`，SITL 专用配置；地面站走 PTY）。
`sitl_gcs.py` 以 255/190 提供 PX4 GCS 心跳并打印 Home。直连串口设备时 `--connection` 直接传设备路径
（pymavlink 默认 115200；不使用 `serial:` 前缀，该写法在 2.4.50 会被当作 UDP）。
台架/实机经 HM30 时沿用地面站链路连接串（如 `--connection udpout:192.168.144.12:19856`），仍须拆桨并满足 §7.3 安全要求。
切回只读运行（`enable_control=false`）时 65014 应回 `rejected/control_disabled`，可用于先验证回执链路而不产生任何控制输出。

### 7.5 G5 复飞科目清单（2026-10-28 冻结，2026-11-19 按实飞记录重排）

G5 原定是**第一次真机室外飞行**，已于 2026-10-28（遥控）/ 10-30（自动起飞场次）/ 11-17（完整架次）实际执行，
**「首飞」不再是待办**。本节保留为**科目与判定线**，按新保护（S13 分层降落、EstimatorGuard 纯观测、S13b 不主动 DISARM）
**复飞**时逐条打勾。目标不是打靶，而是回答三个问题：机载能不能安全地把飞机带上天、能不能听懂地面站指令、出问题时能不能自己回来。

> **「覆盖」一列依据仓库日志（`0078_20261030_105811.log`、`log_61_2026-11-17…ulg`）推断，未经现场逐条确认**——
> 打勾前先核对当次证据；不确定就按"未覆盖"重新做一遍，成本远低于漏项。

**前置条件（缺一不飞）**

| # | 项 | 要求 |
|---:|---|---|
| P1 | 机体与动力 | 桨已装、电机转向按 G4-2 结论、电池固定牢、机架无松动 |
| P2 | 配置 | `config/config.json`：`runtime.enable_control=true`（2026-10-30 起仓库默认）；`interception.enabled=false`；`actuator.gcs_fire_enabled=false`；`fence.enabled=true`；`radar.enabled=true` 且 `preflight_required=true`；启动后核对 `fingerprint=` 与 `landing`/`radar`/`estimator_guard` 启动日志 |
| P3 | 围栏 | 地面站先划区并用 65018 下发，机载 `65019 fence_state=normal`；`config/zone.json` 已落盘；区域水平半径 ≥ 预期机动 3 倍、高度带覆盖飞行高度（建议 [0, 15m] Home 相对） |
| P4 | PX4 | `SDLOG_MODE=2`（启动即记到关机）；`COM_DISARM_PRFLT` 默认 10s；`COM_DISARM_LAND=2.0`；`SYS_HAS_NUM_DIST=1`、`EKF2_RNG_CTRL=1`、`EKF2_RNG_A_HMAX=5.0`、`EKF2_HGT_REF` 保持现场基线（不得为 2）、`COM_OBL_RC_ACT=5`（Hold）；PX4 自带栅栏不启用（由机载多边形围栏接管） |
| P5 | 环境 | 净空半径 ≥50m、无人群/电线；风速 ≤5 m/s、无降水；GPS `fix=3D` 且卫星 ≥12、`eph ≤1.0m` |
| P6 | 兜底 | 遥控器全程手持：模式开关可切 Position/Stabilized，Kill 开关可用；地面站与机载链路心跳正常 |
| P7 | 证据 | 机载日志（`build/logs/`）、PX4 ulog、地面站事件日志三方时间对齐；每科目单独归档到 `tools/evidence/sitl/g5_<日期>/` |

**A. 必做科目**（判定线：**a + b + c + d + f + g 全绿**即「复飞通过」；能起飞、能听懂指令、能自己回来、能守区域）

| 序 | 科目 | 操作要点 | 通过标准 | 覆盖（推断，待现场确认） |
|---|---|---|---|---|
| G5-1a | 地面自检 + 围栏缓存 | 上电启动正式程序（默认配置或 `--config`）；**再重启一次进程** | `65013` 连接正常；`65019` 的 `zone_id/version` 与地面站一致、`fence_state=normal`；重启后日志出现「围栏区域缓存已装载」且 `zone_id/version` 不变 | 🟡 每次上电都过，**重启加载那条要专门看一次** |
| G5-1b | RC 手动起降（不接机载控制） | 遥控器手动起飞、悬停 30s、手动降落 | 姿态稳定、无异常振荡；地面站遥测连续 | ✅ 2026-10-28 维护者确认（机体已由遥控器正常飞过） |
| G5-1c | 自动起飞 | 发 65014（`assignment_sitl.py` 同款流程或地面站界面） | `S2→S3→S4→S5`；PX4 `6/0`、armed；高度到 `takeoff.height_m=2.0` 并稳定 5s；`65015 accepted`；`65013 availability=engaged` | 🟡 部分：10-30 场次被围栏高度带中止（已修）；11-17 完整架次用的是**旧保护** |
| G5-1d | 悬停保持 + 目标缺失中止 | 起飞后**不发 65010** | 目标失效期 `65013` bit5 置位、PX4 不退出 Offboard；10s 后 `65015 aborted` → S12 爬升到 5m → 返航 → S13a 分层下降到 5.0m 交 `AUTO.LAND` → S14 上锁 | ❌ 未见记录，需复飞 |
| G5-1f | 主动返航（65020） | 引导途中点地面站「主动返航」 | `65021 result=0`；`65015 reason=12 cancelled_by_gcs`；S12 返航段**机头朝飞行方向**；S13→S14 | 🟡 部分：11-17 口令链与 S12 成立，**落地段以翻滚收场**（正是新降落保护要补的） |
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
5. **f** 引导途中 65020 主动返航 → S12（机头朝飞）→ S13a 7m→5m 线性减速至 0.25m/s → 5.0m 交 `AUTO.LAND` → PX4 `COM_DISARM_LAND=2.0s` 自锁 → S14；
6. **h** 遥控接管（**红线项**：接管后机载必须立即停发 setpoint）；
7. **i** 拔电台断链兜底；
8. **e** 目标引导轨迹复核（可用 11-17 日志替代，不必专飞）。

**本次复飞必须额外看的 4 项（2026-12-23 重构后的现行口径）**

1. 启动日志与 `config/config.json` 一致：`正式主程序加载配置: … fingerprint=… leaf_keys=…`；
   `估计器保护配置: 关闭（estimator_guard.enabled=false，分层架构默认不干预底层）…`
   （或显式开启后的 `纯观测（已下线主动切HOLD与任务冻结，仅记录观测日志，交由PX4底层保护）…`）；
   `降落两段配置: 启用（S13a 机载下降 → S13b 交 PX4 AUTO.LAND）（descend_target=5.00m 主降速=1.00m/s 低速档=0.25m/s@<=7.0m 交段容差=0.15m/垂速0.30m/s/水平0.40m 保持=200ms 超时=120000ms，S13b 不主动发 DISARM）`；
   `测距雷达: 启用（高度出口优先用雷达 AGL）… 预检门禁=硬判（受理 65014 前要求雷达在报数）`。
2. 核对 PX4 飞控参数：`EKF2_HGT_REF` 保持现场基线（不得为 2）、`SYS_HAS_NUM_DIST=1`、`EKF2_RNG_CTRL=1`、
   `EKF2_RNG_A_HMAX=5.0`、`COM_OBL_RC_ACT=5`（Hold）、`COM_DISARM_LAND=2.0`；
3. **EstimatorGuard 纯观测**：全程不应出现 `估计器降级`；若出现 `估计器异常观测 [L1可疑预警]` / `[L2异常事件]`
   只作观测记录（**不置 65013 bit14、不切 HOLD、不冻结任务**，保护由 PX4 原生处理）；
   「真气压 AGL（`altitude_monotonic`）vs EKF 相对高度」差值作为诊断对照（建议 < 1.5 m）。
4. **S13a 分层降落**：`>5m` 时 7.0m→5.0m 线性减速 1.0→0.25m/s；到 ≤5.0m 且垂速 ≤0.3m/s、水平偏差 ≤0.40m
   保持 200ms 后交 `AUTO.LAND`；触地后由 PX4 `COM_DISARM_LAND=2.0s` 自主上锁 → S14 收口（机载 S13b 全程 0 次主动 `DISARM`）。
   雷达锁定/释放门限为墙钟 **500ms/500ms**、下降意图不可用门限 **1000ms**（不随控制频率变化）。

**G5-2（另立，不在本次复飞范围）**：视觉跟踪与拦截——双目锁定、S7 伺服到 `d_exp=2.0m`、S9 射程窗口 `[2.0, 8.0]m`、187 发射。
需 `interception.enabled=true` + `interception_device` 真机装配；`d_exp_m=2.0`（与 S5 standoff 2.0m 对齐）与
`interception.max_range_m=8.0` 同窗口，另立清单。S7 目标状态由 `RelativeTargetEstimator` 提供（S5/S6 预跑、
S7 每拍更新；旧控制端 EMA/预测、`handover.s7_range_dropout_bridge_ms` 微桥接与双目时序滤波已删除）；
`range_valid=false` 时控制律冻结 `vx/vz` 保留航向；判定顺序为姿态/视觉流超龄 → 未锁定零速刹车 →
已锁定且视觉流新鲜时 `position_valid=false`：预测帧（`visual_predicted=true`）输出有效零速
`BrakeHover`（`degraded_reason=none`），非预测帧才降级保持；`visual_stream_stale` 视觉降级；退出口径不变
（视觉 stale、测距失效 1000ms、连续 LOST、伺服未启动）。现场核对
`_visual.csv` 的 `estimate_position_valid/measurement_age_ms/range_age_ms/forward_range_m` 与 `dist_valid/dist_m`。

**安全红线**（与 §7.3 一致，复飞同样适用）：无桨不测；地面站看不到信号不起飞；RC 不在手不起飞；围栏未生效不起飞；
第一场次必须低空（≤5m）且有人在旁可随时接管。

**记录模板**（每科目一行，归档到 `tools/evidence/sitl/g5_<日期>/README.md`）：

```text
| 科目 | 时间 | 结果 | 关键证据（日志行/数值） | 备注 |
| G5-1c 自动起飞 | 14:32:10 | PASS | S2→S3→S4→S5、65015 accepted、高度 2.02m | 风 3m/s |
```
