# SITL 验收装置（tools/sitl/sitl_harness.sh）

> 更新：2026-12-17（新增 §4.3 `track3d` 3D 可见目标跟踪演示）。适用环境：Windows 主机 WSL2 的 **Ubuntu 24.04**（唯一构建环境）。

## 1. 功能职责

**做什么**：在 WSL2 内一键起停 PX4 SITL 验收环境，把「仿真飞控 + 机载地面站串口 +
地面站心跳 + 生产程序 `drone_control`」装配起来，供两类验收使用：

- `tools/sitl/assignment_sitl.py`：多机任务分配（65014/65015/65013 v2）与自动起飞
  场景（S2→S5、取消、目标等待/丢失、低电等），见
  [`docs/PX4实链验证清单.md`](../../docs/PX4实链验证清单.md) §7.4；
- `build/px4_link_smoke`：G1~G3 与 S11~S14 分级场景，见
  [`px4_link_smoke.md`](../probes/px4_link_smoke.md)、[`PX4_SITL分级测试.md`](../probes/PX4_SITL分级测试.md)；
- Web 地面站（`tools/web平台`，跑在 Windows）：`webgcs` 子命令把 `/tmp/gcs_test`
  桥成 TCP，让 Web 端用「TCP 客户端」链路做真实界面联调（65011/65012/65013 回传、
  65020 返航/重置、65018 围栏下发），机载代码不改。

**不做什么**：

- 只面向 **PX4 SITL（gz_x500 仿真）**，不连接、不探测任何真实飞控/串口/网口；
- 不替代判据：装置只负责起停与日志落盘，PASS/FAIL 由 `px4_link_smoke` 报告、
  `assignment_sitl.py` 的 65015/65013 回执与机载日志判定；
- 不修改仓库配置：生产 `config/config.json` 保持 `enable_control=false`；SITL 用
  独立的 `config/px4_sitl_assignment.json`（显式 `enable_control=true`）。

## 2. 组成与数据流

| 文件 | 作用 |
|---|---|
| `tools/sitl/sitl_harness.sh` | 本装置入口（子命令 `stack`/`app`/`smoke`/`webgcs`/`stop`/`status`） |
| `tools/sitl/sitl_pty_bridge.py` | 双 PTY 桥：`/tmp/gcs_app`（机载串口）↔ `/tmp/gcs_test`（验收工具） |
| `tools/sitl/sitl_gcs.py` | PX4 GCS 链路（UDP 14550）255/190 心跳，并打印 Home/模式；**PX4 解锁前置只认这条链路**，`webgcs` 下也保留运行 |
| `tools/sitl/sitl_web_gcs.py` | 把 `/tmp/gcs_test` 桥到 TCP（默认 5761），供 Windows 上的 Web 地面站接入（2026-11-04） |
| `tools/sitl/sitl_track3d.sh` | 仅仿真的一键 3D 可见目标跟踪演示（`SITL_GUI=1` 默认开窗口；2026-12-17） |
| `tools/sitl/track3d_target_bridge.py` | 接收 `px4_link_smoke --tune-script track3d` 的目标真值 UDP，在 Gazebo 中生成/移动红色目标机并自动取景；只写 Gazebo，不向 PX4 发控制 |
| `tools/sitl/track3d_capture.py` | 调用 Gazebo GUI 内置 `/gui/screenshot`（ASCII 暂存目录）把当前 3D 窗口另存为 PNG |
| `config/px4_sitl_assignment.json` | SITL 验收配置：PX4 走 UDP、地面站串口=`/tmp/gcs_app`、`enable_control=true` |
| `tools/sitl/sitl_restart.sh` | 兼容入口（等价 `sitl_harness.sh stack`），保留给既有证据 README 的复现步骤 |

```text
assignment_sitl.py --connection /tmp/gcs_test
  → sitl_pty_bridge.py（PTY 双向转发）
  → /tmp/gcs_app → GroundStationLink（机载串口链路，65010/65013/65014/65015）
drone_control 的 Px4Link
  → UDP 127.0.0.1:14540（本地）/14580（PX4）→ PX4 SITL
sitl_gcs.py → UDP 14550 回发 MAV_TYPE_GCS 心跳（PX4 无 RC 时解锁前置条件）
sitl_web_gcs.py → TCP 5761（只桥机载地面站链路，与上一行是两条独立通道）
```

## 3. 前置条件

1. WSL2 **Ubuntu 24.04**；`~/PX4-Autopilot` 已构建（存在
   `build/px4_sitl_default/bin/px4`），Gazebo Harmonic 8.15 可用；
2. `python3 -c "import pymavlink"` 可用；`tmux` 已安装；
3. 本仓库已构建：`cmake -S . -B build && cmake --build build -j$(nproc)`
   （需要 `build/drone_control` 与 `build/px4_link_smoke`）；
4. 无需真实硬件；SITL 参数由装置在启动后设置（`COM_LOW_BAT_ACT=0`、
   `BAT_LOW_THR=0.15`、`SIM_BAT_MIN_PCT=50`、`SIM_BAT_DRAIN=0`、`COM_OBL_RC_ACT=5`（Offboard 丢失切 HOLD）、`COM_DISARM_LAND=2.0`（触地 2s 自主上锁）；`stack` 设
   `MPC_XY_VEL_MAX=10.0` 供接近速度律验收（与 `controller.max_speed_mps=10` 同源），
   `smoke` 另设 `MPC_XY_VEL_MAX=2.0`）。
5. **想看 3D（可选）**：需要 WSLg（`/mnt/wslg` 存在、`$DISPLAY` 有值，Windows 11 +
   WSL2 默认自带；缺了先 `wsl --update`），然后
   `SITL_GUI=1 bash tools/sitl/sitl_harness.sh stack` —— Gazebo 窗口会直接出现在 Windows
   桌面。默认 `HEADLESS=1` 无窗口。注意 GUI 会拉低仿真实时率（画面卡顿、起飞更慢），
   自动化时序断言（`height_timeout=15000ms` 等）仍建议无界面跑。

## 4. 命令

```bash
# 起完整环境（PX4+桥+GCS+生产程序），等待机载进入 READY 并打印 Home
bash tools/sitl/sitl_harness.sh stack

# 仅重启生产程序（PX4/桥/GCS 保持）——换配置或重跑场景时用，省去 40s 起飞等待
bash tools/sitl/sitl_harness.sh app [--config config/px4_sitl_assignment.json]

# 起 PX4+GCS 后运行 px4_link_smoke 场景（配置可换）
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-mission
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl_return.json --duration 120 --sitl-stage4-return
# 65020 主动返航 / 65018 围栏（2026-10-28 起，非门禁，用 px4_sitl.json 即可）
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-command
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 120 --sitl-stage4-fence
# 65014 已接受 + 65020（验证 65015 中止回执）/ 65018 action=hold（越界保持后再由 65020 收尾）
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-command-assigned
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-hold
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-land
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 150 --sitl-stage4-fence-altitude
# 65020 type=2 重置并重启飞控（2026-11-17 P4b，非门禁）：S14 后注入重置，验
# 65021 accepted(state=S1) → 65013 回 S2 READY（SITL 的 PX4 恒拒绝 246 的降级回退）
# → 再注入一条验幂等 completed
bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl_assignment.json --duration 150 --sitl-stage4-reset

# 查看状态 / 停止
bash tools/sitl/sitl_harness.sh status
bash tools/sitl/sitl_harness.sh stop
```

> `--sitl-stage4-reset` 要求机载 `mission.reset_reboot_px4=true`（默认），会看到
> S1→S2 的降级回退；SITL 的 PX4 未编 `CONFIG_BOARDCTL_RESET`，对 246 恒回 DENIED，
> 因此本场景只验「受理 → S1 → 回退 S2 → 幂等」，真重启后的恢复段需真机台架实测。

### 4.1 接 Web 地面站（`webgcs`，2026-11-04）

Web 地面站（`tools/web平台`）跑在 Windows 上，打不开 WSL 里的 PTY；`webgcs` 用
`tools/sitl/sitl_web_gcs.py` 把验收端点 `/tmp/gcs_test` 桥成 TCP，让 Web 服务端用
「TCP 客户端」链路接进来。**机载代码与 `serial.device` 都不改**。

```bash
bash tools/sitl/sitl_harness.sh stack                 # 先起环境（PX4+桥+机载+PX4 侧 GCS 心跳）
bash tools/sitl/sitl_harness.sh webgcs                # 桥到 TCP 5761；sitl_gcs.py 保持运行
bash tools/sitl/sitl_harness.sh webgcs --port 5762    # 换端口
```

然后在 Web 端「连接设备」选 **TCP 客户端**：地址 `127.0.0.1`（WSL2 本地转发不通时
用 `hostname -I` 打印的地址），端口 `5761`。连上后应看到 65011/65012/65013 回传，
可在界面上点「主动返航」「重置状态」，或在「共享区域」里保存并下发 65018。

> - **两条链路互不重叠（2026-11-05 修正）**：PX4 的解锁前置只检查它自己那条 MAVLink
>   （SITL 为 UDP 14550）上是否收到 `MAV_TYPE_GCS` 心跳；Web 的心跳走
>   `/tmp/gcs_app → /tmp/gcs_test` 的机载链路，**到不了 PX4**。所以 `webgcs` 不再停
>   `sitl_gcs.py`，没在跑会自动补启；否则 commander 报
>   `Preflight Fail: No connection to the GCS` 并拒绝解锁。
> - 想用 **QGC** 承担这个角色：让 QGC 连 UDP 14550，并停掉 `sitl_gcs.py`
>   （14550 只能被一个进程占用，QGC 自己会发 255/190 心跳）。两者二选一即可。
> - Web 端地面站身份必须是 `255/190`，机载是 `1/25`；不一致时 65010~65022 会被
>   地址校验丢掉（表现为"链路 online 但看不到任务状态"）。
> - 桥的日志在 `$LOG_DIR/webgcs.log`，`stop` 会一并清理该会话与进程。

> **场景之间必须 `stop` 并等待数秒**（2026-10-28 复现）：`smoke` 跑完会留下 SITL 进程与
> 会话状态，紧接着再起下一段会带着上一段的初值起飞，表现为悬停窗口不达标
> （相对高度 1.35m）、`[FAIL] 飞行未触发高度/漂移安全回收`，或视觉交接段 S7 启动后回退 S5
> 导致 `[FAIL] S9/S10 进入`。这些是假失败，`stop` 后干净起始复跑即为 PASS；
> 证据与判读见 `tools/evidence/sitl/g5_prep_20261028/README.md`。

环境变量（可选）：`PX4_DIR`（默认 `$HOME/PX4-Autopilot`）、`REPO`（默认脚本上两级
目录）、`LOG_DIR`（默认 `/tmp/sitl_harness`）、`SITL_GUI=1`（拉起 Gazebo 3D 图形界面，
WSLg 下窗口直接出现在 Windows 桌面；默认 0 无界面）、`PX4_GZ_MODEL`（gz 机体名，
默认 `x500`）、`SITL_LIDAR=1`（雷达机体，等价 `PX4_GZ_MODEL=x500_lidar_down`，见 §4.2）。

> `stack` 启动前会把 `build/config/zone.json` 移到 `$LOG_DIR` 备份：测试用例会把
> 泸州测试区写进该缓存，与 SITL 的苏黎世 Home 冲突时会开机即判 `距边界=-8342817m`
> 并瞬间中止任务（现象是 `围栏越界中止` + 65015 `FENCE_VIOLATION`）。

验收工具用法（装置就绪后另开终端）：

```bash
# 场景 7b：正常起飞 → 20s 后停止 65010 → 保持 10s → S12 返航降落
python3 tools/sitl/assignment_sitl.py --connection /tmp/gcs_test \
  --aircraft-system 1 --aircraft-component 25 \
  --assignment-id 2 --target-id 7 --interceptor-type 25 \
  --send-target --target-latitude <Home+20m 纬度> --target-longitude <Home 经度> \
  --target-altitude-m 2.0 --stop-target-after-ms 20000 --duration 75

# 场景 7a：不发 65010（从未获得目标）→ 保持 10s → S12 返航降落
python3 tools/sitl/assignment_sitl.py --connection /tmp/gcs_test \
  --aircraft-system 1 --aircraft-component 25 \
  --assignment-id 3 --target-id 7 --interceptor-type 25 --duration 45
```

### 4.2 雷达模型（`SITL_LIDAR=1`，P5 雷达接入，2026-11-18）

用 PX4 自带的下视激光雷达机体 `gz_x500_lidar_down`（ROMFS airframe
`4016_gz_x500_lidar_down`，仿真模型 `x500_lidar_down` = x500 + LW20 `gpu_lidar`，
量程 0.1~100 m、朝下）跑现有验收装置，验证「雷达 → PX4 → MAVLink
`DISTANCE_SENSOR(132)` → 机载」这条数据链路。

```bash
# 等价写法，二选一（同时给出时以 PX4_GZ_MODEL 为准）
SITL_LIDAR=1 bash tools/sitl/sitl_harness.sh stack
PX4_GZ_MODEL=x500_lidar_down bash tools/sitl/sitl_harness.sh stack
SITL_LIDAR=1 bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 60
```

**默认仍是 `gz_x500`**：不设这两个变量时，脚本执行的命令与设置的参数与 P5 之前
完全一致（`set_lidar_params()` 内部按 `SITL_LIDAR_MODEL=0` 直接 return）。

机体名的来路（PX4 既有机制，本脚本只给目标名）：`make px4_sitl gz_<模型>`（目标由
`src/modules/simulation/gz_bridge/CMakeLists.txt:97~110` 从 `airframes/*_gz_*` 剥离
`.*_gz_` 前缀生成）→ px4 按 `airframes/[0-9]+_gz_<模型>` 反查 `SYS_AUTOSTART=4016`
（`ROMFS/px4fmu_common/init.d-posix/rcS:56`）→ `MODEL_NAME=${PX4_SIM_MODEL#*gz_}`
交给 gz spawn（`px4-rc.gzsim:108~110`）。`Tools/simulation/gz/models/x500_lidar_down`
已存在，**不需要改 PX4 任何文件**；机体名写错时装置会先报
`PX4 里没有机体 gz_<名>`，不必等 make 的 `No rule to make target`。

雷达机体下装置自动设置 4 个 PX4 参数（`param set`，名称/默认值/范围都在 PX4 源码里
核对过；「文件:行号」指本机 `/root/PX4-Autopilot`，2026-11-18）：

| 参数 | 设成 | 源码默认 | 取值范围 | 定义位置 | 为什么 |
|---|---|---|---|---|---|
| `SYS_HAS_NUM_DIST` | `1` | 0 | 0~4 | `src/lib/systemlib/system_params.c:241` | 不设 >0 时 commander 的 `distanceSensorChecks` 直接 return（`distanceSensorChecks.cpp:40~42`），缺测距也不会在 ARM 时被拒 |
| `EKF2_RNG_CTRL` | `1` | 1 | 0/1/2 | `src/modules/ekf2/params_range_finder.yaml:5` | 条件融合；**不用 2**（2=始终融合，设计稿明确"先别上 2"） |
| `EKF2_HGT_REF` | `1` | 1 | 0~3 | `src/modules/ekf2/module.yaml:87` | **1 是 GPS 不是 Baro**（0=Baro、2=Range sensor）；保持默认即保证雷达不作主基准 |
| `EKF2_RNG_A_HMAX` | `5.0` | 5.0 | 1.0~**10.0** m | `src/modules/ekf2/params_range_finder.yaml:75` | 条件模式下超过该高度停融；2026-11-25 重构方案 §3.2 面向 8 m 级雷达设为 `5.0 m`，使 `0.7×5.0 = 3.5 m` 与 `landing.descend_slow_zone_m=3.5` 精确对齐 |

> - 参数改完**不需要重启 PX4**：`param set` 触发 `parameter_update`，EKF2 在 `Run()`
>   里 `updateParams()` 重读（`src/modules/ekf2/EKF2.cpp:445~451`）。
> - **故意没设** `EKF2_RNG_A_VMAX`（默认 1.0 m/s）：条件模式下水平速度超过它也不融合，
>   所以跑水平机动场景时雷达融合会时断时续——那是预期，不是链路故障。
> - `SIM_GZ_EN_LIDAR` 默认 1（`src/modules/simulation/gz_bridge/parameters.c:52`），
>   gz_bridge 本来就在发布 `distance_sensor`，无需设置。

**验收看什么**（`px4_link_smoke` 报告里新增的 INFO 行）：

```text
[INFO] DISTANCE_SENSOR(132 测距) 收到 N 条      # 雷达机体应 N>0；默认机体应 N==0
[INFO] DISTANCE_SENSOR 最近一帧: distance=… m orientation=25（25=ROTATION_PITCH_270 向下）
[INFO] SYS_STATUS sensors_present=0x……（bit8=0x100 LASER_POSITION: 未置位）
```

- 这三条**只是 INFO、不参与 PASS/FAIL**：等 `radar.enabled` 打开后再升级成硬判据，
  否则默认配置（`radar.enabled=false`）+ 默认无雷达机体会让既有基线凭空多一条 FAIL。
- `sensors_present` 的 bit8（`MAV_SYS_STATUS_SENSOR_LASER_POSITION`，`0x100`）**本版
  PX4 恒为 0**：`src/modules/mavlink/streams/SYS_STATUS.hpp:144~159` 的
  `fillOutComponent()` 列表里没有 `health_component_t::distance_sensor`。所以
  "PX4 有没有把测距当回事"只能看两件事：`SYS_HAS_NUM_DIST=1` 时缺测距是否拒绝解锁，
  以及 `DISTANCE_SENSOR` 本身是否新鲜有效——**不要拿这个位做门禁**。
- `DISTANCE_SENSOR.signal_quality` 是「无质量指标=0（未知）」而不是「质量差」：
  gz_bridge 发布的驱动质量走 PX4 出口映射（驱动 `<0` → MAVLink 0，驱动 `==0` → 1
  即 invalid），机载 `radar.min_signal_quality` 别把 0 判成不合格。

### 4.3 生产同源 3D 近距目标跟踪演示（`track3d`，2026-12-18，方案 A，仅演示）

**用途**：回答“目标机长什么样、在哪、我方有没有跟着动”。复用 §4 的 SITL 装置与
`px4_link_smoke --sitl-stage4-tune --tune-script track3d`，不改生产配置、生产程序、
状态机或控制律。属于验收/展示工具，不替代 G2/G3，也不是实机视觉算法验证。
**2026-12-18 起 3D 演示改用 `config/px4_sitl_track3d.json`：直接继承生产
`config.json`，仅覆盖 SITL 的 PX4 UDP 与关闭实物雷达/门禁；原整定配置
`config/px4_sitl.json`（d_exp=10m、积分0.25/0.05）只留给整定/门禁场景，不再用于 3D。**

**方案 A 的数据流**（真值注入视觉几何 + 真实 PX4/状态机/控制闭环 + Gazebo 展示）：

```text
build/px4_link_smoke（工具内：真实 MissionStateMachine + FlightController + Px4Link）
  ├─ 注入地面站目标 10Hz / 模拟 VisualTargetStatus 20Hz / StereoTargetDistance 20Hz
  │     └─ 几何来自同一目标真值（非相机像素、非 YOLO、非双目真实匹配）
  ├─ UDP 127.0.0.1:47635（ASCII：N E Up，m，Home 相对）→ track3d_target_bridge.py
  │     └─ Gazebo /world/default/create + set_pose：红色机身/黄色旋翼靶机 track3d_target
  │        另生成地面参照 track3d_reference_field（8m深海军蓝/浅灰蓝棋盘格 + 绿/青灯柱）
  │        GUI 模式下另调 /gui/move_to/pose：侧上方俯视总览相机随两机中点自动取景
  └─ PX4 SITL 真实飞行 → CSV（20Hz）逐拍记录目标真值、我方遥测、真实斜距等
```

**配置与距离（与生产同源）**：演示专用 `config/px4_sitl_track3d.json` 直接继承
生产 `config.json`；仅把 `px4.transport` 改 UDP、关实物雷达及其门禁。
`handover.arrival_radius_m=2.1m` 经生产同一装配公式推导 S5
`approach.speed_law.standoff_m=2.0m`；S7 `d_exp_m=2.0m`；heading
`Kp/Ki=0.9/0.0`、vertical `0.1/0.0`、distance `1.8/0.25/0.1` 全继承生产
（`kp=1.8` 为 2026-12-18 近距三轴整定后生产值；整定运行产物留在本地、不入库）。
工具加载后校验 `|standoff−d_exp|≤0.02m`，不一致直接拒绝开跑。harness 对
`track3d` 把 PX4 `MPC_XY_VEL_MAX` 设为10（同 `controller.max_speed_mps`），
不再沿用整定场景的2m/s。

**先真实接近再交接**：目标初始 N=10m、E=+0.8m、Up=1.0m（仅用于起始观察，水平距约10m）。
工具不再在10m提前注入视觉；必须先由 **S5 按生产 standoff=2.0m 收口到
`arrival_radius=2.1m` 内**，才注入 `SEARCHING 500ms→LOCKED`，经 S6 交给 S7。
进入 S7 后目标先悬停2s，再**同时**做三个方向机动36s（幅度/角速度按近距2m与相机
视场设计；旧的±3m横移在2m处会形成>50°视线角并出画幅，不能作为有效视觉跟踪）：

- **东西 E**：`E=0.8·cos(2πτ/12)`，在 ±0.8m 间对称往返（总摆幅1.6m，12s周期，峰值约0.42m/s）；
- **南北 N**：`N=10+0.42τ+0.78·(1-cos(2πτ/12))`，12s节奏变速推进
  （瞬时前向约0.01~0.83m/s，近停后前冲，净推进15.12m，始终前进不倒退）；
- **垂直 Up**：`Up=1.0+0.35·(1-cos(2πτ/6))`，在 1.0~1.7m 间升降
  （6s周期，峰值约0.37m/s）。

三轴合速度约 **0.38~0.93m/s**，余弦相位使起止位置/速度平滑；36s为东西3、南北
推进节奏3、垂直6个完整周期；随后停稳观察6s。演示结束工具注入 65020 主动返航，
由状态机走 S12→S13 两段降落→S14 上锁。**仅在 S7 跟踪段之后主动返航，不改任何
控制律/交接参数或生产配置。**

**一键运行（WSL2 Ubuntu 24.04，仓库根目录）**：

```bash
cmake --build build -j$(nproc) --target px4_link_smoke   # 改了工具后先重建
bash tools/sitl/sitl_track3d.sh                         # 默认 SITL_GUI=1，WSLg 弹 Gazebo 3D 窗口；跑完自动关闭
# 可选：无界面回归（不弹窗），或指定纯 ASCII 输出目录 / 延长墙钟
SITL_GUI=0 SITL_TRACK3D_OUT_DIR=/tmp/sitl_harness/track3d_headless bash tools/sitl/sitl_track3d.sh
SITL_TRACK3D_DURATION=180 SITL_TRACK3D_OUT_DIR=/tmp/sitl_harness/my_track3d bash tools/sitl/sitl_track3d.sh
# 调试时想保留窗口（默认不保留）；看完务必手动 stop
SITL_TRACK3D_KEEP_RUNNING=1 bash tools/sitl/sitl_track3d.sh
bash tools/sitl/sitl_harness.sh stop
```

`sitl_track3d.sh` 等价于调用
`sitl_harness.sh smoke --config config/px4_sitl_track3d.json --duration 150 --sitl-stage4-tune --tune-script track3d --tune-csv <OUT_DIR>/track3d_tune.csv`；
harness 检测到 `track3d` 会自动在 tmux 会话 `track3d_bridge` 启动桥接。该入口默认
`LOG_DIR=$OUT_DIR/logs`（每次输出隔离，避免旧 `px4.log`/旧 Gazebo 干扰）；外部显式给
`LOG_DIR` 时以外部为准。`SITL_TRACK3D_PORT` 默认 47635、`SITL_TRACK3D_TRACE_CSV`
默认 `$OUT_DIR/gazebo_pose.csv`。**脚本默认在演示结束/失败/被 Ctrl+C 或关闭会话时
自动执行清理**：停 PX4/Gazebo GUI/GCS/桥并等待确认进程退出（3D 窗口关闭，不再持续
占用 CPU/GPU）；日志会打印退出码与“已确认 PX4 / Gazebo / 目标机桥全部退出”。
只有显式设 `SITL_TRACK3D_KEEP_RUNNING=1` 才保留现场。

**3D 窗口里看什么、怎么看**：

- **红色/黄色四旋翼=目标机**：红色机身、黄色四个旋翼盘与机头；尺寸比 x500 略大便于
  辨认。**灰黑小四旋翼=我方 x500**（PX4 自带模型），下方灰影是地面投影。目标初始在
  约10m外供 S5 接近观察；进入 S7 后两机相距约2m，在总览画面中相邻并上下错开可见。
- **地面参照物**：`track3d_reference_field` 提供 8m 棋盘格（深海军蓝/浅灰蓝交替）+
  两列灯柱（西侧绿色、东侧青色，每8m一根、高2.8m）。相机随两机移动时棋盘格/灯柱
  会明显向后流并随高度变化产生视差，不再是一整块同色地面；大块基本几何刻意控制为
  56个 visual，避免 WSLg 软件渲染被上百个小格拖慢。全部蓝绿中性色，不与红黄靶机混淆。
- **只看到一架飞机？** 默认 PX4/Gazebo 相机贴近我方机尾，远距目标或机动中常不在画面。
  用 `SITL_GUI=1` 启动时桥接会自动调用 Gazebo 总览相机：从两机连线东南上方俯视
  并随中点移动，窗口里应同时出现红/黄靶机、灰色 x500 与棋盘格/灯柱。看不到时可先确认
  `$OUT_DIR/logs/track3d_bridge.log` 有“已回读到目标机模型/总览相机已就位”，或
  `gazebo_pose.csv` 的 `target_model_seen=1, own_model_seen=1`。桥以 pose/info 回读
  认定模型生成成功（create 应答偶发超时但模型其实已建好），并排空UDP到最新真值；
  你手动拖动过相机后桥接每 0.25s 会重新取景。无界面 `SITL_GUI=0` 不启动取景，
  仅用于控制/状态机链回归，不是 3D 证据来源。
- **近距多方向追踪效果**：东西±0.8m往返、南北近停到前冲（约0.01~0.83m/s）、
  1.0~1.7m升降**同时连续变化**，合速度约0.38~0.93m/s；目标三轴在2m近距的角摆幅
  清晰可见，且全程留在相机1280×720画幅内。我方 x500 真实跟随北向约15.5m、
  东西摆幅约1.48m、升降约0.81m，航向约−38°~+28°；S7 前向距离均值约2.02m、
  标准差约0.46m、范围约1.13~2.79m（生产 d_exp=2m 的真实闭环响应，不粉饰波动）。
- **数据/图**：实时看 `$OUT_DIR/track3d_tune.csv`、`gazebo_pose.csv` 与工具每秒摘要；
  `python3 tools/analysis/track3d_report.py <csv> --out <png>` 现生成中文**六联图**：
  ①三维轨迹 ②距离环前向距离/真实三维斜距/生产 d_exp=2.0m ③东西向+我方航向
  ④南北推进 ⑤高度跟随 ⑥目标合速度/垂直与北向速度变化。
- **留 3D 截图**：运行中另开 WSL 终端执行
  `python3 tools/sitl/track3d_capture.py --out /tmp/track3d_3d.png`。它走 Gazebo GUI
  内置 `/gui/screenshot`，不是屏幕抓取；服务把请求字符串当**已存在目录**并自动用
  ISO 时间戳命名，故脚本固定用 ASCII 暂存 `/tmp/sitl_harness/track3d_shots` 再复制。
  **不要**把带 `.png` 的完整文件路径或中文路径直接发给 `/gui/screenshot`：前者会被
  当目录名创建失败，后者在 GUI 提示中可能显示为乱码。
- **结束与资源**：默认自动清理（见上）；若设了 `SITL_TRACK3D_KEEP_RUNNING=1` 或异常
  残留，执行 `bash tools/sitl/sitl_harness.sh stop` 停止 PX4/GCS/桥并关闭 3D 窗口。
  证据录制通常约1~1.5s/帧抽帧并升速播放（不是实时高帧率屏幕录像，具体见各证据
  README）；重录期间 Gazebo 相机服务偶发超时不影响已保存帧/飞控闭环与位姿回读。

**结果与边界**：2026-12-18 生产同源近距版最终 WSLg GUI 实跑工具/脚本退出码0/0，全部
判据 PASS，自动清理确认无残留进程；S5 真实收口到**2.0007m**才交接，S7 前向距离
均值**2.0239m**、std0.4633m、范围1.1287~2.7855m，真实三维斜距均值2.0543m；
  目标全程在画幅内（x350~1021px/y409~642px）；运行生成的日志、CSV、位姿回读和
  截图/动图只保存在 `SITL_TRACK3D_OUT_DIR`（默认 `/tmp/sitl_harness/track3d_latest`）
  供现场查看，不提交仓库。
这是**方案 A**：验证生产同源参数下注入几何驱动的真实飞控/状态机/控制闭环及3D展示；目标机
是静态可视化模型，Gazebo 相机画面**没有**接入 YOLO/双目，不能据此宣称真实小目标
检测、双目测距或空中跟踪精度已验收。上真机前仍需按既有 PX4 实链清单执行。

## 5. 日志与判读

| 日志 | 内容 |
|---|---|
| `/tmp/sitl_harness/px4.log` | PX4 控制台（`home set`、模式、failsafe/RTL 痕迹） |
| `/tmp/sitl_harness/gcs.log` | GCS 心跳与 Home/模式打印（取目标纬度用 Home+20m） |
| `/tmp/sitl_harness/bridge.log` | 桥启动信息（PTY 名与链接） |
| `/tmp/sitl_harness/app.log` | `drone_control` 终端输出（stdout 副本） |
| `build/logs/00xx_*.log` | 机载正式日志（spdlog，**主要证据**；`stack` 结束会打印路径） |
| `/tmp/sitl_harness/smoke_<时间戳>.log` | `px4_link_smoke` 报告 |

判读要点：

- **任务分配**：65015 `ACCEPTED` → 65013 `availability` `ASSIGNED`→`ENGAGED`；
  中止时 65015 `CANCELLED_OR_ABORTED` 带 `reason`（`target_lost` 等）。
- **S5 目标保持**：机载日志 `S5 目标失效，进入原地保持 ... reason=9` →
  `S5 原地保持结束 ... held_ms=...`；保持期间不应出现
  `飞行控制器控制权迁移: ACTIVE -> COAST`（说明 setpoint 流未断）。
- **返航归属**：S12 由机载执行时日志为 `返航爬升完成（相对 Home 5.0m）` →
  `到达 Home 附近，进入降落`；若出现 `返航中 PX4 已离开 Offboard` 或 px4.log
  有 RTL/failsafe，则是 PX4 接管（当前设计下不应发生在 S5 目标保持场景）。
- **运行产物处理**：仿真日志、CSV、截图、GIF、临时覆盖配置只留在本地输出目录，
  **不要用 `git add -f` 提交入库**；`tools/evidence/sitl/track3d_*/` 与
  `tools/evidence/sitl/pid_tune_*/` 已被 `.gitignore` 排除。仓库只记录可复现的
  工具、配置、必要结论与验证边界（历史已入库证据不追溯改动）。

## 6. 排查要点

| 现象 | 定位 |
|---|---|
| `PX4 SITL 启动失败` | 看 `$LOG_DIR/px4.log` 尾部；确认 `~/PX4-Autopilot` 已构建、Gazebo 可用、无残留 `gz sim`（先 `stop`） |
| `drone_control 未进入 READY` | 看 `$LOG_DIR/app.log` 与机载日志：PX4 心跳/UDP 端口占用、`ground_station.serial.device` 是否 `/tmp/gcs_app`、桥是否先于 app 启动 |
| 65014 无 65015 回执 | 地址双字段是否 `1/25`、地面站来源是否 `255/190`；`enable_control=true` 且命令接口已注入 |
| PX4 拒绝解锁 / `Preflight Fail: No connection to the GCS` | 14550 上有没有 255/190 心跳：`pgrep -af sitl_gcs`、`tail $LOG_DIR/gcs.log`；用 QGC 时确认 `sitl_gcs.py` 已停（端口冲突反而两边都收不到）；再查 `COM_LOW_BAT_ACT=0`；S5 引导速度受 `MPC_XY_VEL_MAX` 约束（`stack` 设 10.0，`smoke` 设 2.0） |
| 手工清理进程时 shell 自杀 | 不要用 `pkill -f "gz sim"`（会匹配到自己的命令行）；用括号转义 `pkill -f "[g]z sim"`（本装置已按此处理）。**注意**：若同一条命令里既有 `harness stop` 又出现 `gz sim`/`sitl_pty_bridge`/`sitl_gcs` 字样，括号转义仍会命中，导致 shell 被 SIGTERM；杀桥请改用 `tmux kill-session -t bridge` |
| 围栏恒越界 / 65014 恒被拒 21 | `config/zone.json` 是运行时缓存：换场地或换 SITL 前删除 `config/zone.json` 与 `build/config/zone.json`（旧坐标区域与当前 Home 相距过远会恒越界；机载启动无缓存时会生成 Home 中心 100m 默认区域 1/1，地面站需声明 1/1 或 `--zone-id 0` 不声明） |
| 场景间状态残留 | 用 `stack`/`smoke` 干净重启；`app` 只重启机载，PX4 侧位置/模式状态保留 |

## 7. 安全边界

- 仅用于 WSL2 内的 PX4 SITL；**禁止**把本装置或 `config/px4_sitl_assignment.json`
  用于真实机体（该配置 `enable_control=true`，会向飞控发控制指令）；
- 真实台架/实机流程见 [`docs/PX4实链验证清单.md`](../../docs/PX4实链验证清单.md)
  §7.3（拆桨、RC 兜底、预检要求），与 SITL 装置不是同一条路径。
