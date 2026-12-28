# PX4 串口冒烟与 SITL 分级控制测试（px4_link_smoke）

> 对应实现：`tools/probes/px4_link_smoke.cpp`
> 使用模块：`SerialPort`、`MavlinkHandler`、`Px4Link`、`FlightStateSnapshot`、
> `FlightController`（stage4/stage4-mission/bench-stage4）、`MissionStateMachine` +
> `TargetEstimator`（stage4-mission）

## 1. 功能职责

该程序用于分级验证真实 Pixhawk/PX4 串口基础链路和 PX4 SITL UDP 控制链路；stage 0~3D
不依赖视频、YOLO、图传、状态机和控制器，stage4（`--sitl-stage4-controller`）装配真实
`FlightController` 验证执行层全链（G2 门禁），stage4-mission
（`--sitl-stage4-mission`）装配状态机全链验证 S5→S6→S7→回退→停发（G3 门禁，
另补验 G2 表列的围栏钳制与切模式停发），两者均不依赖视频/相机链路。
**G4 串口台架（`--bench-stage4-controller`，2026-10-20）**在真实 PX4 串口上装配同一
`FlightController`，只覆盖零速引导、Offboard/ARM、零速保持、四向小量速度脉冲与停发
失控保护，不执行起飞/降落/返航；详见 §2.5。

测试内容：

- 严格加载 JSON 中的机载电脑身份、PX4 目标身份、固件版本和串口参数；
- 打开 `/dev/ttyS1`，启动真实 `Px4Link`；
- 发送标准机载电脑 HEARTBEAT；
- 接收 PX4 HEARTBEAT 和已配置输出的遥测；
- 每秒打印一次状态摘要，连接/armed/模式变化时立即打印；
- 到期或 Ctrl+C 后停止并输出 PASS/WARN/FAIL 验收报告；
- 根据基础链路结果返回进程退出码；
- stage4：装配 `ControlIntent → FlightController → Px4Setpoint → Px4Link` 全链，
  按脚本化意图序列验收零速漂移、速度阶跃、停发刹车与 Offboard 退出时延；
- stage4-mission：装配 `MissionStateMachine → FlightController → Px4Link` 全链并注入
  地面站目标/模拟视觉观测/模拟测距，验收迁移序列（S5→S6→S7→回退→停发）、交接处
  输出连续与卡尔曼备份接管，另含围栏钳制与切非 Offboard 停发时延补验。

安全边界：不带阶段参数时，程序不绑定 `Px4Setpoint`，不会发送解锁、模式切换、起飞、
降落或 Offboard 控制；主动内容仅为 HEARTBEAT 和遥测请求。stage4-mission 会在 SITL 中
真实起飞（相对 1m）、水平引导至注入目标点并在该点降落上锁（全程 armed 包线内），
不得在真实飞机上运行。所有 `--sitl-*` 控制阶段参数强制要求
`transport=udp` 且互斥，串口配置会在启动前拒绝。`--sitl-takeoff-land` 固定相对起飞 1m，
不可通过命令行扩大，确认 landed 前禁止 DISARM。stage4 的意图/边界同样固定，不可经命令行放大。
**G4 台架模式相反：只允许 `transport=serial`，必须显式给出 `--bench-ack-props-off`，
且启动预检要求 PX4 已落地、未解锁；不会发送起飞/降落/返航指令。**

## 2. 构建与运行

香橙派仓库目录中执行：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target px4_link_smoke -j6
./build/px4_link_smoke --config config/config.json --duration 30
echo "退出码=$?"
```

构建目标会把 `config/` 复制到 `build/config/`，因此也可直接执行：

```bash
./build/px4_link_smoke --duration 30
```

参数：

| 参数 | 说明 |
|---|---|
| `--config <路径>` | 显式指定 JSON；缺省按“可执行文件旁 config → 当前目录 config”查找 |
| `--duration <秒>` | 测试时长，范围 1~3600，默认 30 秒；解锁零速度最短 10 秒，起飞降落最短 20 秒 |
| `--sitl-zero-velocity` | 仅 UDP，零 NED 速度，不切模式、不解锁 |
| `--sitl-offboard-disarmed` | 仅 UDP，零速度后进入 Offboard，全程不解锁 |
| `--sitl-arm-zero-velocity` | 仅 UDP，ARM 后零速度保持 5 秒，再主动 DISARM |
| `--sitl-takeoff-land` | 仅 UDP，相对起飞 1m、稳定悬停 3 秒、AUTO.LAND、确认 landed 后主动 DISARM |
| `--sitl-horizontal-motion` | 仅 UDP，起飞 1m 后北向 0.5m/s×2 秒、零速度制动、返回起点、降落上锁；最短 30 秒 |
| `--sitl-offboard-loss` | 仅 UDP，起飞 1m 后停止 setpoint、验证 PX4 退出 Offboard，再 AUTO.LAND 回收；最短 25 秒 |
| `--sitl-stage4-controller` | 仅 UDP，装配真实 `FlightController` + 意图脚本（G2 执行层门禁）；最短 60 秒 |
| `--sitl-stage4-mission` | 仅 UDP，装配状态机全链 + 注入模拟数据（G3 全链门禁，含 G2 补验两项）；最短 60 秒 |
| `--sitl-stage4-reset` | 仅 UDP，**非门禁**：S14 后注入 65020 `type=2` 重置并重启飞控，验收受理→S1→回退 S2→幂等；SITL 的 PX4 恒拒绝 246，恢复段不可覆盖；最短 90 秒（建议 150） |
| `--bench-stage4-controller` | **仅串口**，G4 拆桨台架：零速引导 → Offboard → ARM → 零速保持 → 四向 0.20m/s 脉冲 → 停发验证；不发送起飞/降落/返航；最短 45 秒（未给 `--duration` 时默认 60 秒） |
| `--bench-ack-props-off` | 台架安全确认：已拆桨、机体固定、遥控器可随时接管；缺省时台架模式拒绝启动 |
| `--selftest` | 离线自检工具纯逻辑（G3 意图分类、G4 台架脚本/诊断阈值等），不读配置、不触 SITL/硬件；已纳入 `ctest`（`px4_link_smoke_selftest`） |
| `--help` | 显示帮助 |

### 2.1 stage4 执行层门禁脚本（`--sitl-stage4-controller`）

装配与数据流：工具创建 `Topic<ControlIntent>`、真实 `FlightController`（配置节
`controller`，字段与默认值同源 `config/config.h`）并接线
`ControlIntent → FlightController → Px4Setpoint → Px4Link`。工具扮演“状态机 + 地面站”
角色发布脚本化意图（每 100ms 一条，带 `reason_code` bit31 控制权请求位、
`valid_until_ms = now+500ms`），控制器授权链要求 `connected + armed + Offboard(6/0)`。

**进入 Offboard 的引导流**：PX4 要求进入 Offboard 前已存在 setpoint 流（stage3A 纪律），
而控制器授权链要求 armed + Offboard 才发布——先有鸡还是先有蛋。工具因此在接管前直接向
控制器输出主题注入零速度引导流（控制器 IDLE 期间不发布，无冲突），满足“≥2 秒且 ≥20 条”
后请求 Offboard；ARM 确认 armed、控制器授权链全通转 ACTIVE 后停止注入，由控制器供流
（停注后 `SetpointSendCount` 继续增长即证明接管成功）。该引导顺序说明进入 Offboard 的
生产接管次序仍待后续任务（状态机侧的 ARM/模式命令）落地。

脚本序列与验收断言（报告逐条 PASS/FAIL，实测值一并打印）：

| 段 | 内容 | 验收断言 |
|---|---|---|
| 0 | 引导零速度流 → Offboard(6/0) → ARM | Offboard/ARM 的 ACK accepted + 真实模式/armed；控制器接管后链路发送持续增长 |
| 1 | 位置引导意图（`control_source=0`）起飞至相对 1m 并稳定悬停 3 秒 | 高度误差 ≤0.15m、水平漂移 ≤0.30m、垂速 ≤0.30m/s；该段位置意图零拒绝（含 Home 基准） |
| 2 | 零速度意图保持 3 秒（`control_source=1`） | 最大水平漂移 < 0.10m |
| 3 | 北向 2m/s 阶跃意图保持 2.5 秒 | **设定值**爬升斜率 ≤ max_accel_mps2×1.2（发布侧样本、300ms 时间窗差分，2026-10-14 起由遥测差分改为发布侧——遥测成簇/抖动曾测出 4.63 m/s² 伪值，ulog 地面真值：设定值 2.12、实机 1.77）；稳态速度 = min(2, max_speed_mps) ±0.25m/s（遥测侧） |
| 4 | 停止发布意图（超龄注入） | 控制器转 COAST 零速刹车；速度过零（≤0.10m/s）时间 ≤ 2000ms（PX4 速度环指数收敛物理下限 ≈1.4s + 遥测量化余量；早前以 coast_timeout=1000ms 为上限物理不可达，2026-10-14 ulog 复核修正） |
| 5 | 持续停发 | 控制器转 IDLE 停发（`valid=false`），PX4 在 2.2s 内退出 Offboard（COM_OF_LOSS_T 1.0s + HEARTBEAT 1Hz 相位 ≤1s + 余量；早前 1.3s 上限按此测法随机失败）；停发后额外发送 ≤2 条 |
| 6 | AUTO.LAND → landed → 主动 DISARM | ACK accepted + 真实 landed/armed 状态；未落地禁止 DISARM |

硬包线（armed 期间越界即安全回收 AUTO.LAND）：相对高度 ≤1.30m；阶跃前水平漂移 ≤0.50m；
阶跃/停发段北向 ≤6.0m、东西 ≤1.0m、高度 ≥0.50m；连接/位置/姿态失效同样触发回收。
非预期的 Offboard 退出（非步骤 5）计入失败。

退出码沿用第 5 节；无 SITL 时在 10 秒连接超时后中止脚本并报告 FAIL（退出码 3），不得误报 PASS。

### 2.2 stage4-mission 全链门禁脚本（`--sitl-stage4-mission`，G3）

**运行环境前置条件（2026-10-14 实跑建立，缺一即失败）**：

1. **机体朝北出生**：gz 世界为 ENU，模型默认 yaw=0 朝东；必须
   `HEADLESS=1 PX4_GZ_MODEL_POSE=0,0,0,0,0,1.5708 make px4_sitl gz_x500`
   启动（gz yaw=+90° ⇒ PX4 航向 0° 朝北，映射经 gz set_pose 活体实验标定）。
   否则目标不在相机前向，视觉注入自检（`cam_z ≤ 0.1` 拒绝）会中止脚本。
2. **干净会话**：注入目标为 Home 相对绝对坐标（主目标北向 40m），车辆必须位于
   Home 原点附近——上一次运行会在降落点残留，复用会话会“出生在目标身后”直接
   中止。每次跑 G3 前重启 SITL（tmux 会话与 gz 进程都清掉）。
3. **PX4 巡航限速 2m/s**：S5 位置引导透传目标点，接近速度由 PX4
   `MPC_XY_VEL_MAX`（默认 12m/s）决定，全速 6 秒即冲过 40m 目标导致几何退化；
   开跑前 `param set MPC_XY_VEL_MAX 2.0`（SITL 参数持久化，重启不失，须复核）。
   该行为同时是生产事实：远端引导段接近速度上限由 PX4 参数而非
   `controller.max_speed_mps` 决定，现场围栏外接近速度规划需注意。
4. **GCS 心跳在场**：无 GCS 心跳时 commander 拒绝解锁（Preflight Fail: No
   connection to the GCS）；无 QGC 时可用 pymavlink 在 14550 端口 1Hz 回发
   MAV_TYPE_GCS 心跳（注意必须先 `recv` 学习对端地址，否则发不出去）。

装配与数据流：工具装配 **正式 `MissionStateMachine`**（唯一意图生产者）+
`FlightController` + `Px4Link`，并扮演**地面站/视觉监视器/双目测距**三路生产者注入
模拟数据（生产装配同构，仅上游换为注入）：

```text
注入地面站目标(10Hz, WGS-84) → TargetEstimator(真实卡尔曼 + 视觉融合) → TargetState ─┐
注入 VisualTargetStatus(20Hz, 像素) ──────────────────────────────────────────────┼→ MissionStateMachine
注入 StereoTargetDistance(20Hz, 相机系坐标) ─────────────────────────────────────┘   （S5 位置引导 /
Px4Link 真实遥测 → FlightStateSnapshot（导航门禁/Home/伺服姿态/估计器输入）            交接判据/S7 伺服/
                                                                                     热备份核对）
  → ControlIntent → FlightController（门禁/限幅/无扰衔接）→ Px4Setpoint → Px4Link → PX4
```

配置与几何注入约定（2026-10-13 落地）：

- 配置经 `LoadAppConfig` **同源加载**（`controller`/`handover`/`visual_tracking`/
  `target_estimator`/`actuator` 整节；缺席节用默认值），`fxb_m_px` 从双目校正矩阵
  同源读取；启动打印状态机阈值与注入几何；
- **装配期注入几何自检**（开跑前 fail-fast）：相机系反变换
  （`NedToCameraFrame` ↔ `perception::VisualCameraToLocalNed`）与地理反解
  （`OffsetToGeodetic` ↔ `perception::GeodeticToLocalNed`）必须互逆（阈值
  1e-6m / 0.01m），否则拒绝开跑——注入观测与卡尔曼航迹必须落在同一点，否则
  创新门限会误拒交接；
- 注入目标/观测的几何：探针目标北向 150m（> 默认区域半边长 100m）、主目标
  北向 40m、目标高度 +1m（与悬停同高）；视觉像素与测距由"目标 NED − 自身 NED"
  经真实姿态/安装外参反变换生成（俯仰/偏航变化下仍一致）；
- 注入目标高度基准 = Home（`alt_reference=1`，WGS-84 反解与 `GeodeticToLocalNed`
  同式，发布前正向回验 ≤0.05m）；目标有效期 2s、10Hz 刷新；
- 注入测距**不模拟** `StereoRanger` 最小视差有效域（z_max≈12.7m）：G3 验状态机
  判据与迁移序列，测距有效域/精度归实拍与独立测试工程；
- 短期/持续 LOST 期间**测距保持有效**（模拟"测距仍跟踪、跟踪器判丢"），使 S7
  退出由 LOST 迟滞路径唯一决定（测距失效路径由单测覆盖）；
- 交接缝判据按**跨缝测量**而非 S6 驻留期取样：`enter_s6_lock_frames` 门限 + 20Hz 注入使 S6
  只驻留 1 决策拍，按 S6 标签取间隔样本恒为 0（行为正确的系统会被误判 FAIL）——
  改为"末条 S5 位置意图 → 首条 S7 速度意图 < `intent_timeout` 且窗口内未跌入
  COAST"，与设计 §2.5"交接点不得出现意图超龄→刹车→再起步"等价；S6 冻结续发的
  深层语义（逐拍滚动续期、超时封顶）由单测覆盖，工具侧只记录"是否观察到 S6 标签
  的冻结续发意图"与"伺服接管前（S5 引导 + 交接缝）相邻意图最大间隔"作诊断打印——
  交接缝判据 FAIL 时可据此区分"意图链真断档"（最大间隔 ≥ 有效期，含冻结续发缺口）
  与"仅 S5→S7 过渡耗时偏长"（间隔仍小于有效期）；
- 交接缝所引用的 `intent_timeout` 与状态机意图有效期**同源**（`controller.intent_timeout`
  经 `LoadAppConfig` 注入，报告打印实测值），`valid_for_ms` 一致的 500ms 常量仅用于
  工具自身引导意图（工具是接管前的意图生产者）；
- **意图分类纪律（2026-10-14 终审 Critical 防复发）**：工具按 reason 低位段 +
  意图类型分类状态机意图（`ClassifyMissionIntent` 纯函数）——位置引导 7（S5/S6 与
  S7 过渡）、视觉伺服 100、判丢刹车 102；**只排除工具自身引导意图（低字节 0）**。
  不得写成"只认低字节 7"（那会把 S7 伺服/刹车意图整体丢弃，`servo_intent_seen_`
  永假、交接判据永不计算、脚本在交接段超时中止）。该分类由 `--selftest` 离线断言
  （8 条用例，含 servo/brake 通过过滤与工具引导被排除），并已纳入 `ctest`。

脚本序列与验收断言（报告逐条 PASS/FAIL，实测值一并打印）：

| 段 | 内容 | 验收断言 |
|---|---|---|
| 0 | 引导零速度流 → Offboard(6/0) → ARM → 工具引导意图接管 | 同 stage4 引导段；控制器接管后链路发送持续增长 |
| 1 | **[G2 补验]** 命令 AUTO.LOITER（切非 Offboard） | 首个非 Offboard 快照 → 控制器转 IDLE 实测 ≤200ms；停发后设定值额外发送 ≤2 条 |
| 2 | 引导流重入 Offboard 并重新接管 | Offboard ACK accepted + 真实 6/0 + 控制器回 ACTIVE |
| 3 | 工具位置引导意图起飞至相对 1m、稳定悬停 | 高度误差 ≤0.15m、水平漂移 ≤0.30m、垂速 ≤0.30m/s |
| 4 | **[G2 补验]** 注入围栏外目标（150m） | `ClampedCount` 增长 ≥1 且控制器输出位置设定值水平模长 ≤ 围栏半边长+0.5m（默认区域 100m；圆形兜底围栏已删除） |
| 5 | 换注入近距目标（40m）→ 状态机接管意图流 | 出现 `reason` 低位=7 的位置引导意图（工具停止注入）；状态=S5 |
| 6 | 注入 SEARCHING→LOCKED 帧 + 测距 | 迁移序列 S5→S6→S7；**交接缝无意图超龄**（末条 S5 位置意图 → 首条 S7 速度意图间隔 < `intent_timeout`，且交接窗口内控制器未跌入 COAST）；出现 `control_source=1` 速度意图 |
| 7 | 短期 LOST（10 帧 < `exit_lost_frames`） | 状态保持 S7；出现零速刹车意图（reason 低位 102） |
| 8 | 持续 LOST（达 `exit_lost_frames`）→ 回退 | 状态回 S5；位置引导意图恢复（卡尔曼备份接管）；控制权全程不中断（ACTIVE） |
| 9 | 交接/回退全程输出连续性 | 速度式设定值隐含加速度 ≤ `max_accel_mps2`×1.5（含位置式→速度式段首"从 0 起步"核验） |
| 10 | 停止注入目标（过期） | 告警位 bit1 置位 + 意图停发（> `intent_timeout` 无新意图）→ COAST 零速刹车 → IDLE → PX4 ≤2.2s 退出 Offboard（COM_OF_LOSS_T 1.0s + HEARTBEAT 1Hz 相位 ≤1s + 余量，2026-10-14 由 1.3s 修正）；停发后额外发送 ≤2 条 |
| 11 | AUTO.LAND → landed → 主动 DISARM | 同 stage4 收尾（未落地禁止空中 DISARM） |

硬包线（armed 期间越界即安全回收 AUTO.LAND）：相对高度 0.50~1.30m（下限只对升空后
生效）、北向 ≤ 主目标北向+6m、东西 ≤2m、水平半径 ≤ 围栏半边长+0.5m（默认区域 100m）；连接/位置/
姿态失效同样触发回收；非预期退出 Offboard（非步骤 1/10）计失败。

退出码沿用第 5 节；无 SITL 时在 10 秒连接超时后中止脚本并报告 FAIL（退出码 3），
不得误报 PASS（无数据判定项不得空过：连续性要求速度样本非空、控制器异常计数要求
已 armed）。

**SITL 实跑已于 2026-10-14 在本机 WSL2 完成并通过**（环境搭建与门禁结果见
`docs/PX4实链验证清单.md` §7.1）；负对照（无 SITL → 退出码 3、21 条 FAIL、
0 条 PASS）与注入几何自检（相机系互逆 0m、地理反解 1.7e-10m）在任务内完成。

### 2.3 stage4-tune 控制律整定场景（`--sitl-stage4-tune`）

装配与 G3 同构（`MissionStateMachine` + `FlightController` + `Px4Link` + 注入构件
`Stage4InjectionRig`），剧本面向**控制律参数整定**（`visual_tracking.heading.gain` /
`vertical.vz_gain` / `distance.kp/ki/kd`）：

```text
起飞悬停（相对 1m，与门禁同） → 注入主目标（北向 40m、up=1m）→ S5 位置引导接近至
≤20m（--tune-approach-until-m；注意 S5 为 3D 引导，接近段会把机体拉向目标高度）
→ SEARCHING 500ms → LOCKED → S7 长驻留（--tune-static-dwell-s，默认 25s）
→ 横向阶跃 E: 0→+2→0→+4→0→−2→0→−4→0（航向通道）
→ 距离阶跃 N: 40→42.5→40→45→40→37.5→40→35→40（距离 PID 通道；幅值上限 5m——
  机体以 d_exp=10m 尾随，远跳追赶后目标回跳时几何余量最小，更大幅值会跌破
  换位前向余量校验）
→ 垂直阶跃 up: 1→2→1→4→1（垂直通道）
→ 停视觉注入 → 断流回退 S5 → 停目标 → 过期停发链 → AUTO.LAND → DISARM
```

- **S5 进入方式（2026-10-22 起）**：本工具注入了命令窄接口（S10/S13/S14），
  而生产语义在 Task 5 后禁止“65010 单独把 S2 推到 S5”。因此工具在自身起飞悬停
  完成后用测试钩子 `ForceStateForTest(kGpsApproach)` 显式进入 S5
  （`test_hooks_enabled=true`，仅工具装配；G3/stage4-controller 不变）。无活动
  分配时 S5 目标过滤不生效，目标看门狗按新鲜估计正常续命。
- 阶跃段每段驻留 `--tune-dwell-s`（默认 15s）；换位经 `SetTargetNed` 同步移动
  地面站目标与视觉/测距注入点（卡尔曼热备份不发散），换位合法性校验：围栏内
  （≤max_radius−10m）且换位后预算 cam_z ≥2m；
- 逐拍（20Hz）落 CSV：注入像素/视线角/距离真值、意图与设定值（发布侧）、自机
  遥测 NED/yaw、phase/目标列天然分段；指标分析用 `tools/analysis/tune_report.py`
  （指标定义与验收值见 `tools/analysis/tune_report.md`）；
- `--tune-script static|heading|distance|vertical|full`（默认 full）按通道裁剪
  剧本；硬包线（armed 越界即 AUTO.LAND 回收）：相对高度 0.3~6.0m（垂直阶跃会爬升
  至 ~4m，故高于 G3 的 1.3m）、水平半径 ≤90m；环境前置条件与 G3 完全相同
  （§2.2 末节：朝北出生/干净会话/MPC_XY_VEL_MAX=2/GCS 心跳）；
- **姿态-几何耦合**：偏航机动/追赶的俯仰瞬态会经相机外参直接注入视线角（相机
  固连机体的固有耦合）。垂直通道的增益上限由该耦合约束——2026-10-14 实测
  vz_gain=0.2 时可在 1m 悬停下压 0.7m 触发安全回收，**0.1 为实测安全侧**；
  整定垂直增益时留意此现象，勿归因于垂直通道振荡；
- **配置前置**：`config/px4_sitl.json` 必须带完整 `visual_tracking` 节——缺席时
  落到头文件默认值（distance PID=0/0/0，距离通道不工作），整定结果无效；
- 退出码沿用第 5 节：剧本走通（含回退与过期停发链）且 CSV 可写、无中断/安全回收
  → 0，否则 3。

### 2.3.1 stage4-feedforward P3 前馈专项（`--sitl-stage4-feedforward`，非门禁）

装配与 G3 同构，剧本只跑 **S5 位置引导 + 匀速运动目标**（不注入视觉，不进
S6/S7），用于验证 P3 位置+速度前馈：

```text
起飞悬停 1m → 注入地面站目标（起点北向 15m、up=1m，速度 1.0m/s 北向，
速度位 N/E/D 置位）→ 状态机 S5 位置引导跟踪 25s → 停目标 → 过期停发链
→ AUTO.LAND → DISARM
```

```bash
# FF 关闭基线（controller 开关默认 false）
./build/px4_link_smoke --config config/px4_sitl.json --duration 90 \
  --sitl-stage4-feedforward --tune-csv logs/ff_off.csv
# FF 打开（命令行仅覆盖本进程 controller 副本，不改 JSON）
./build/px4_link_smoke --config config/px4_sitl.json --duration 90 \
  --sitl-stage4-feedforward --feedforward --tune-csv logs/ff_on.csv
python3 tools/analysis/feedforward_report.py logs/ff_off.csv logs/ff_on.csv
```

- **环境前置与 G3 完全相同**（§2.2 末节：朝北出生、干净会话、
  `MPC_XY_VEL_MAX=2.0`、GCS 心跳在线）；**每次运行前必须重启 PX4 SITL**——
  目标坐标为 Home 相对绝对坐标，上一轮降落点残留会让本轮从错误位置起飞
  （2026-10-19 实测：未重启时自机从 ~41m 北起飞，目标在身后，滞后统计失效）；
- **判定（工具报告，硬判据）**：剧本走通/回收链完整/无安全回收/控制器无异常；
  S5 接管且位置设定值流建立；FF 关闭时 N 轴前馈样本为 0，FF 打开时 >0 且
  均值≈目标速度（容差 0.3m/s）；运动段结束水平间隙 ≤5m；
- **A/B 指标（软判据）**：`tools/analysis/feedforward_report.py` 统计最后 5s 北向
  稳态滞后。2026-10-19 本机 WSL2 SITL 实测（目标 1.0m/s、MPC_XY_VEL_MAX=2.0）：

  | 运行 | N 轴前馈样本 | 平均前馈 | 滞后均值 | p95\|lag\| | 末端间隙 |
  |---|---|---|---|---|---|
  | FF off | 0 | 0 | 1.391 m | 1.492 m | 1.453 m |
  | FF on | 413 | 1.000 m/s | 0.321 m | 0.400 m | 0.329 m |

  p95\|lag\| 降低约 73%，均值降低约 77%。证据 CSV：
  `tools/evidence/feedforward/ff_off_20261019.csv`、
  `ff_on_20261019.csv`；
- **非门禁**：不替代 G2/G3；G3 以 FF 默认关闭回归（2026-10-19 复跑全 PASS）。
  退出码：FF 专项剧本/判据通过 → 0，否则 3。

### 2.3.2 stage4-return S9~S14 返航专项（`--sitl-stage4-return`，非门禁）

装配与 stage4-tune 同构（状态机 + 控制器 + PX4Link + 注入台），剧本验证
**S9/S10 入口判据 → 发射 → S11~S14 返航/降落/上锁**：

```text
bootstrap/Offboard/ARM/起飞 1m → 目标 40m（S5 位置引导）→ SEARCHING→LOCKED
→ S6→S7 视觉伺服 → 测距收敛（d_exp=10m）→ interception 入口（LOCKED 帧/
测距 2~12m/Offboard+armed/命令接口就绪）→ S9 → 自动授权 S10 → 捕网触发
→ S11（不判命中）→ S12 算力板位置返航 Home → 到达 → S13a 机载受控下降到 1.2m
→ S13b AUTO.LAND（4/6）→ S14 DISARMED
```

```bash
# 使用专用 SITL 配置：复制 px4_sitl.json + interception(enabled=true, 2~12m)
# + return_home 默认值；仅 SITL 验证使用，禁止作为生产配置。
./build/px4_link_smoke --config config/px4_sitl_return.json --duration 120 \
  --sitl-stage4-return
```

- 环境前置与 G3 相同（§2.2：朝北出生、干净 SITL、`MPC_XY_VEL_MAX=2.0`、
  GCS 心跳）；**每次运行前重启 SITL**（目标为 Home 相对绝对坐标）。
- 判据（工具报告）：状态序列包含 S9/S10/S12/S13/S14；S10 发射（187）后
  由状态机接管返航；S13 AUTO.LAND（176，4/6）与 S14 前 DISARM（400）；
  飞行包线/回收链安全；CSV 可写。
- **187 ACK/保持时序自动断言（2026-10-22）**：触发 ACK accepted、复位 ACK
  accepted、复位相对触发在 `[reset_delay, reset_delay+500ms]`、无 ACK 超时/
  多余 187 命令；判据与 `--selftest` 的纯函数用例共用。
- 2026-10-19 本机 WSL2 实跑：**全 PASS**，状态机迁移 11 次、错误 0 次；
  最大相对高度 4.99m、最大北向 28.93m；S12 起始射程约 11.6m；证据 CSV
  `tools/evidence/return/stage4_return_20261019.csv`。
- 2026-10-21 新 ACK 时序复跑：**全 PASS**，状态机迁移 11 次、错误 0 次；
  187 触发 ACK 24ms、复位在触发 ACK 后 **1.585s** 发出、复位 ACK 10ms；
  S12/S13/S14 全 PASS，无 S16；证据 CSV
  `tools/evidence/return/stage4_return_20261021.csv`。
- 2026-10-22 报告自动断言复跑：**全 PASS**，187 触发/复位 ACK 均 accepted，
  复位相对触发 **1596ms**（`reset_delay=1500ms`，容差 500ms），无 ACK 超时/
  多余命令；证据 CSV `tools/evidence/return/stage4_return_20261022.csv`、
  报告日志 `tools/evidence/return/stage4_return_20261022_ack.log`。
- **非门禁**：不替代 G2/G3；`interception.enabled` 生产默认关闭，射程为
  占位值，需按实机捕网有效射程与授权策略冻结后再开启。

### 2.3.3 stage4-command 主动返航专项（`--sitl-stage4-command`，非门禁）

剧本与 stage4-return 同构，但**不进入拦截**：S7 稳定视觉伺服后由工具扮演地面站
下发一次 65020 主动返航，验证「人工指令 → 状态机守卫 → S12 带航向返航 → 落地/上锁」：

```text
bootstrap/Offboard/ARM/起飞 1m → 目标 40m（S5 位置引导）→ LOCKED → S6→S7
→ 注入 65020（command_id=1）→ 65021 result=0 state=12 → S12（位置设定值带 USE_YAW，
航向指向 Home）→ S13a 机载受控下降 → S13b AUTO.LAND → S14 DISARMED
```

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 120   --sitl-stage4-command
```

- 判据：65021 `result=0`、状态序列含 S12/S13/S14、**不进 S9/S10**（工具断言
  `!saw_intercept_executing_`）、S12 期间至少一帧位置设定值 `use_yaw=true` 且航向
  与「当前机体位置 → Home」方位角相差 ≤30°（或反向，`NormalizeDeg` 归一化）；
  返航/降落/上锁由状态机接管，工具不再补发 AUTO.LAND。
- **S13 两段（2026-11-17 P2 起）**：工具本身就是控制装配（注入命令窄接口），
  因此 S13 自动走 S13a→S13b：日志先出现
  `S13a 机载受控下降开始` 与 1Hz 的 `S13a 下降摘要: 相对高度=..m 目标=1.20m …`，
  到交段判据后 `S13a 交段判据满足 …` → `S13b AUTO.LAND 命令已入队` →
  `S13 交段确认: PX4 已接管降落`。想验证旧路径（直接 AUTO.LAND）把配置里
  `landing.enabled` 置 false。
- **65015 不会出现**：`PublishTakeoffAbortAck()` 首行即 `if (!accepted_assignment_.has_value()) return;`，
  本场景没有 65014 分配，故按既有设计不发 65015（带分配路径由单测覆盖）。
- 2026-10-28 WSL2 实跑：**PASS**，65021 `result=0 state=12`，返航航向样本 276 帧
  全部指向 Home，迁移 8 次、错误 0；日志
  `tools/evidence/sitl/command_fence_20261028/stage4_command_20261028_pass.log`。
- **2026-11-17 P2 实跑：PASS**，65021 `result=0 state=12`、返航航向样本 452 帧全部
  指向 Home、迁移 8 次、错误 0、最大相对高度 5.04 m。S13 两段实测：14:55:57.582
  进 S13（相对高度 5.01 m）→ 0.8 m/s 降到 2.74 m 后切 0.3 m/s → 14:56:05.589
  交段判据满足（**1.31 m**、垂速 0.10 m/s、水平 0.04 m、保持 501 ms）→
  14:56:05.689 AUTO.LAND 入队 → 14:56:05.789 交段确认（PX4 已在 4/6，停止 intent，
  控制权 ACTIVE→COAST→IDLE）→ 14:56:09.693 S14 DISARMED。S13a 全程
  `PX4 设定值下发统计` 保持 **22.0~22.4 Hz、拒绝=0**（intent 不断流）。
  日志 `build/logs/0010_20261117_145448.log`（harness 侧 `/tmp/sitl_harness/smoke_20261117_145448.log`）。
- **2026-12-14 信号分级 + 无雷达 S13a 退化链仿真（新增开关）**：在 `--sitl-stage4-command` 基础上加 `--sitl-inject-ekf-statustext`。工具把 Px4Link 真实快照转发给状态机，并在起飞后的 S5 巡航开始后对副本注入 `warn_statustext_valid=true`、`severity=WARNING(4)`、`text="[ekf2] synthetic estimator warning (non-fault)"`。由于转发 Topic 是最新帧语义，工具在**尚未观测到机载 L1 前逐帧重注**（单发副本可能被下一真实快照覆盖，首次试跑曾偶发未消费）；观测到 L1 后立即停注并恢复转发原始健康快照。该开关要求配置 `radar.enabled=false`（`config/px4_sitl.json` 默认满足），因而后续 S13a 必须走 **雷达→EKF 差分** 的退化链。报告新增断言：合成 EKF 文本已注入；机载 `EstimatorGuardSeverity` 锁存 `L1`；未升级 L2/未 `EstimatorDegraded`；65013 bit14 未置位；未切 `AUTO.LOITER(4/3)`；最终 S13→AUTO.LAND→S14 完成。未加开关时 `--sitl-stage4-command` 的状态机仍直连 Px4Link，行为不变。

  ```bash
  bash tools/sitl/sitl_harness.sh smoke --config config/px4_sitl.json --duration 150 \
    --sitl-stage4-command --sitl-inject-ekf-statustext
  ```

  2026-12-14 WSL2 Ubuntu 24.04 实跑 PASS（退出码 0）：注入=是、L1 观测=是、L2 误升级=否、bit14 误置=否、HOLD 误切=否、`radar.enabled=false`、S13→S14=是；状态机迁移 8 次、错误 0。证据 [`evidence/sitl/estimator_guard_20261214/`](../evidence/sitl/estimator_guard_20261214/README.md)。HOLD 命令 ACK 迟到/耗尽日志时机由 `mission_state_machine_test` 的 3 个 `EstimatorGuard_HoldExhaustion*` 用例覆盖（真实 SITL 的 PX4 正常立即 ACK，无法自然制造该超时窗口）。

### 2.3.4 stage4-fence 围栏越界专项（`--sitl-stage4-fence`，非门禁）

同样不进拦截，改为在 S7 稳定伺服后下发一份**半径 20m 的方形共享区域**（65018，
动作 `return`、高度基准 Home），让飞机在区域外触发越界链：

```text
bootstrap/Offboard/ARM/起飞 1m → 目标 40m → LOCKED → S6→S7（稳态保持 d_exp=10m，
此时水平位移约 22m，已在 20m 方形区域外）→ 注入 65018(zone=21/1, 半径 20m)
→ 防抖 1.5s 后 65019 fence_state=VIOLATED（距边界 −3.88m）→ 控制器对位置设定值
做多边形钳制（最大模长 18.98m ≤ 20m）→ S12 → S13 → S14
```

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 120   --sitl-stage4-fence
```

- 判据：65018 已下发、65019 出现 `VIOLATED`、**位置设定值模长始终 ≤ 半径+2m**
  （钳制证据）、状态序列含 S12/S13/S14、返航由状态机接管。
- 20m 半径是特意选的：小于主目标 40m，使 S7 一进入稳态就越界，不必额外飞远；
  若半径大于当前位移，越界不会发生，场景会等到超时。
- 2026-10-28 WSL2 实跑：**PASS**，注入时局部 `N=22.312m`、65019 距边界
  `−3.88015m`、持续 `901ms`、最大设定值模长 `18.9761m`，迁移 8 次；日志
  `tools/evidence/sitl/command_fence_20261028/stage4_fence_20261028_pass.log`。

### 2.3.5 stage4-command-assigned 中止回执专项（`--sitl-stage4-command-assigned`，非门禁）

stage4-command 的**带分配**版本：先让机载存在一份「已接受的任务分配」，再下发 65020，
专门验证 `65015 reason=cancelled_by_gcs`（12）这条中止回执真的会发出去——这是
2.3.3 覆盖不到的分支（那里没有 65014，`PublishTakeoffAbortAck()` 首行即返回）。

```text
bootstrap/Offboard/ARM/起飞 1m → 目标 40m → LOCKED → S6→S7
→ SeedAcceptedAssignmentForTest（测试钩子预置已接受分配）
→ 注入 65020（command_id=1）→ 65021 result=0 → 65015 reason=12
→ S12（带航向）→ S13 AUTO.LAND → S14 DISARMED
```

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 150   --sitl-stage4-command-assigned
```

- 判据：65020 已下发、65021 `result=0`、**65015 `reason=cancelled_by_gcs` 必须出现**
  （本场景是必需项，不是可选项）、状态序列含 S12/S13/S14、不进 S9/S10、返航设定值
  带 `USE_YAW` 且指向 Home。
- 前置是测试钩子 `MissionStateMachine::SeedAcceptedAssignmentForTest()`：只有
  `MissionStateMachineConfig::test_hooks_enabled=true` 才生效（生产装配不置位，
  误调会记错误并拒绝），语义等同「S2 已接受 65014」。
- 2026-10-28 WSL2 实跑：**PASS**，`65021 接受=是`、`65015 cancelled=是`、迁移 8 次；
  日志 `tools/evidence/sitl/command_fence_20261028/stage4_command_assigned_20261028_pass.log`。

### 2.3.6 stage4-fence-hold 围栏保持专项（`--sitl-stage4-fence-hold`，非门禁）

65018 动作取 `hold` 时的端到端验证：越界后**原地保持、不中止任务**，观察窗结束后再由
工具下发 65020 收尾，顺带覆盖「hold + 人工指令」组合链。

```text
S7 稳定伺服 → 注入 65018(zone=21/1, 半径 20m, action=hold) → 65019 VIOLATED
→ 观察窗 2500ms（状态必须仍是 S7、不得进 S12）→ 工具下发 65020
→ S12 → S13 → S14
```

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 150   --sitl-stage4-fence-hold
```

- 判据：65019 `VIOLATED`、观察窗内**未进 S12**（`hold_premature_return_==false`）、
  hold 期间位置设定点停在区域内（模长 ≤ 半径+2m）**且不追目标**（设定点到 40m 目标
  最近距离 ≥10m）、随后 65021 `result=0`、S12/S13/S14 完成。
- **判据为什么不是「设定点等于当前位置」**：hold 意图以越界瞬间位置为设定点，而该点
  在区域外，控制器会按 `fence.boundary_margin_m` 把它拉回区内，两者天然有 5~7m 偏差。
  实测该偏差 6.88m，属正常现象（报告里作为诊断输出，不作判据）。
- 2026-10-28 WSL2 实跑：**PASS**，观察窗 2500ms 内保持 `state=7`，hold 区内设定点
  38 帧、离目标最近 21.03m、最大设定值模长 18.97m；日志
  `tools/evidence/sitl/command_fence_20261028/stage4_fence_hold_20261028_pass.log`。

### 2.3.7 stage4-fence-land 围栏降落专项（`--sitl-stage4-fence-land`，非门禁）

65018 动作取 `land` 时的端到端验证：越界后**直接进 S13 发 AUTO.LAND，不得经过 S12 返航**。

```text
S7 稳定伺服 → 注入 65018(zone=21/1, 半径 20m, action=land) → 65019 VIOLATED
→ S13 AUTO.LAND（跳 S12）→ S14 DISARMED
```

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 150   --sitl-stage4-fence-land
```

- 判据：65018 已下发、65019 `VIOLATED`、**未出现 S12**（`saw_return_home_==false`）、
  S13 进入、S14 上锁完成、全程未进 S9/S10。
- 2026-10-28 WSL2 实跑：**PASS**，注入后局部位置 `N=22.34`（区域外），首次越界帧
  `距边界=-3.97m`，状态机直接 `7 → 13`（无 S12 停留）、随后 `13 → 14`；包线最大相对
  高度 1.08m、最大北向 24.79m；迁移 7 次、错误 0；日志
  `tools/evidence/sitl/command_fence_20261028/stage4_fence_land_20261028_pass.log`。
- 报告里不再打印「设定值模长」：S7 阶段机载发的是速度型意图，而 land 路径不进 S12，
  全程没有位置型设定值，该指标恒 0、不具判读价值，改用「越界距离」。

### 2.3.8 stage4-fence-altitude 高度带专项（`--sitl-stage4-fence-altitude`，非门禁）

只验证**高度带**：水平方向在区域内，仅高度越界也必须中止并返航。

```text
S7 稳定伺服 → 注入 65018(zone=21/1, 半径 100m, 高度带 [2m, 不限], 基准=Home 相对)
→ 水平距边界 ≈76m（在区内）+ 当前相对高度 ≈1.04m < 下界 2m → 65019 VIOLATED
→ S12 → S13 → S14
```

```bash
./build/px4_link_smoke --config config/px4_sitl.json --duration 150   --sitl-stage4-fence-altitude
```

- 判据：65018 已下发、65019 `VIOLATED`、S12 进入、S13/S14 完成、未进 S9/S10。
- **为什么用下界 2m 而不是上界 0.5m**：返航要求爬升到 `return_home.altitude_m=5.0`，
  若高度带上界只有 0.5m，控制器的高度钳制会把爬升设定值压在 0.5m，S12 的
  「先爬升到 5m 再飞 Home」永远判不稳，会一直停在 S12 直到 90s 超时（已实测复现）。
  用下界 2m：注入即越界（机体现在约 1m），而返航爬升到 5m 满足下界、不被围挡。
- 2026-10-28 WSL2 实跑：**PASS**，首次越界帧 `距边界=76.38m`（水平在区内）、
  `高度=1.04m`（低于下界 2m），S12→S13→S14；包线最大相对高度 5.02m（爬升到返航
  高度）、最大北向 25.77m；迁移 8 次、错误 0；日志
  `tools/evidence/sitl/command_fence_20261028/stage4_fence_altitude_20261028_pass.log`。

### 2.3.9 stage4-reset 重置并重启飞控专项（`--sitl-stage4-reset`，非门禁）

复用 stage4-command 的完整链路（起飞 → S5/S6/S7 → 注入 65020 `type=1` 主动返航 →
S12 → S13 两段降落 → S14 DISARMED），**在 S14 之后再加两段**，验收 P4b 的
「重置 = 清任务状态 + 重启 PX4」（设计见
`docs/archive/降落与估计器保护设计-2026-11-17.md` §6 / §6.7）：

```text
... S13a 机载受控下降 → S13b AUTO.LAND → S14 DISARMED
→ 注入 65020 type=2（command_id=2）→ 65021 result=0 accepted / state=1 SELF_CHECK
   + 机载发 246（MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN param1=1）
→ SITL 的 PX4 未编 CONFIG_BOARDCTL_RESET，对 246 恒回 DENIED
→ 机载停止重发、降级回 S2 READY（65013 state=2，远早于 mission.reboot_timeout=90s）
→ 再注入 65020 type=2（command_id=3）→ 65021 result=1 completed / state=2
   （已在 READY → 幂等，不再发 246）
```

```bash
./build/px4_link_smoke --config config/px4_sitl_assignment.json --duration 150   --sitl-stage4-reset
```

- 前置：机载（本工具装配的状态机）`mission.reset_reboot_px4=true`（默认）、
  `landing.enabled=true`（P2 两段降落，默认开）。`config/px4_sitl.json` 与
  `config/px4_sitl_assignment.json` 均满足。
- 判据（工具报告逐条 PASS/FAIL）：
  1. 第 1 条 65020 `type=2` 已下发；
  2. 65021 `result=0 accepted`、`reason=0`、`mission_state=S1 SELF_CHECK`；
  3. 65013 回到 `S2 READY`，且距下发 < `mission.reboot_timeout`（90 s）；
  4. 同一 `command_id` 只回一条 65021（两条重置各 1 条）；
  5. 第 2 条 65021 `result=1 completed`、`reason=0`、`mission_state=S2 READY`；
  6. 收尾时状态仍是 S2 READY。
- **SITL 边界**：PX4 SITL 未编板级 reset 能力（`CONFIG_BOARDCTL_RESET`），246 恒回
  `MAV_RESULT_DENIED`，因此本场景只覆盖「受理 → S1 → 降级回退 S2 → 幂等」；
  「等飞控重新上线（心跳 + 3D fix + 全局位置 + Home）」的**恢复段不可能在 SITL
  覆盖**，由状态机单测（`Reboot_*`）与真机拆桨台架/首飞前实测负责。
- 观测口径：状态机每 500ms 才发一次 65013，而 SITL 的 PX4 对 246 几乎立刻拒绝，
  S1 可能只活一个决策拍（100ms）；因此「S1 已发生」以 65021 回执里的
  `mission_state=S1` 为准（报告另打印 65013 是否真的抓到 S1 帧，仅作诊断）。
- **非门禁**：与 stage4-command 同性质，不替代 G2/G3；恢复段未覆盖前不得据此
  认为真机重启已验证。

### 2.3.10 SITL 生产同源 3D 近距目标跟踪演示（`--sitl-stage4-tune --tune-script track3d`，2026-12-18，方案 A，非门禁）

**定位**：复用 `stage4-tune` 的三路注入装配与真实 PX4/状态机/控制器闭环，新增
`track3d` 剧本和一个独立 Gazebo 可视化桥，让“S5 真实接近到约2m→S7 按生产
`d_exp=2.0m` 跟踪三轴变速机动目标”能在 3D 窗口中直接看到。**仅仿真演示，不是实飞
门禁，也不是像素在环视觉**：视觉/测距由目标真值经姿态/相机几何反算注入，Gazebo
红黄靶机只按同一真值移动作展示，摄像头画面没有接入 YOLO/双目。
**2026-12-18 修正**：演示改用独立 `config/px4_sitl_track3d.json`，直接继承生产
`config.json`，只覆盖 SITL 的PX4 UDP与关闭实物雷达/门禁；S5 standoff2.0m、
S7 d_exp2.0m、heading Ki0、vertical Ki0、distance参数、controller限幅全同生产。
此前用 `config/px4_sitl.json`（d_exp10、积分0.25/0.05）且提前注入，与生产不一致，
该证据仅作历史，3D 不再使用该整定配置。

```bash
# 推荐：一键脚本（GUI/无界面/截图/停止见 tools/sitl/sitl_harness.md §4.3）
bash tools/sitl/sitl_track3d.sh
SITL_GUI=0 SITL_TRACK3D_DURATION=150 SITL_TRACK3D_OUT_DIR=/tmp/sitl_harness/track3d_headless \
  bash tools/sitl/sitl_track3d.sh

# 或直接运行工具（需先起 PX4 SITL 与目标机桥；桥细节见 harness 文档）
./build/px4_link_smoke --config config/px4_sitl_track3d.json --duration 170 \
  --sitl-stage4-tune --tune-script track3d --tune-csv /tmp/track3d_tune.csv
```

`--tune-script` 新增合法值 `track3d`；时长仍受整定场景 ≥120s 校验。工具离线自检
`--selftest` 覆盖剧本名解析与该轨迹纯函数的初始/三轴周期节点、三轴同动拍数、
E/N/Up行程、合速度包线（0.377~0.928m/s≤1.0上界）与位置连续性。

**剧本**（专用 `config/px4_sitl_track3d.json` 继承生产：S5 standoff2.0m /
arrival2.1m、S7 `d_exp=2.0m`；工具启动校验两者对齐，不一致拒绝开跑）：

```text
工具引导 Offboard/ARM/起飞悬停1m → ForceStateForTest(S5)
→ 注入主目标 N=10m,E=+0.8m,up=1m（起始观察水平距约10m，工具不提前注入视觉）
→ S5 按生产 standoff2.0m 真实收口至 arrival_radius2.1m 内（实测注入时水平间隙2.0007m）
→ 地面站目标10Hz + SEARCHING 500ms → LOCKED 视觉/模拟测距20Hz → S6 → S7
→ [track3d 阶段 44s，A 方案注入 + Gazebo 目标机同真值；生产同源控制参数]
   0~2s    目标悬停 N=10m,E=+0.8m,Up=1m，S7 由约2m初始间距收敛
   2~38s   三轴同时机动 36s（τ=相对2s起点秒数，余弦相位起止平滑；近距视场内包线）：
             E  = 0.8·cos(2πτ/12)        m   东西 ±0.8m往返，摆幅1.6m，12s周期（峰值约0.42m/s）
             N  = 10 + 0.42τ + 0.78·(1-cos(2πτ/12)) m
                                             变速推进：瞬时约0.01~0.83m/s，近停后前冲，净推进15.12m
             Up = 1.0 + 0.35·(1-cos(2πτ/6)) m
                                             垂直 1.0↔1.7m，6s周期（峰值约0.37m/s）
              三轴合速度约 0.38~0.93m/s；E/Up含正反方向，N始终向前但速度近70倍变化
   38~44s  目标停稳在 N=25.12m,E=+0.8m,Up=1.0m，本机收敛跟随
→ 停止视觉注入 + 注入 65020 主动返航 command_id=1
→ 状态机 S12 返航 Home → S13 两段降落 → S14 DISARMED；工具报告通过/失败
```

**真值、可视化与参照物**：`EvaluateTrack3dTargetSample(t)` 为纯函数（Home 相对
NED，up 为正高）。每拍 `AdvanceTrack3d` 用它 `SetTargetNed` 并发布注入；工具同时
按 20Hz 通过本机 UDP（默认 `127.0.0.1:47635`，`SITL_TRACK3D_PORT` 可改）向后
`Up` 三列发给 [track3d_target_bridge.py](../sitl/track3d_target_bridge.py)。
桥非阻塞排空到最新真值（Gazebo请求偶发阻塞不会积压旧轨迹），按 PX4 `GZBridge`
的 ENU↔NED 约定 `GZ=(E,N,Up)` 在 Gazebo 生成/更新红黄靶机 `track3d_target`；
同时生成地面参照 `track3d_reference_field`：42块8m深海军蓝/浅灰蓝棋盘格 +
西侧绿/东侧青各7根灯柱（高2.8m、间隔8m），共56个visual，高对比且不拖慢WSLg。
GUI 模式用 `/gui/move_to/pose` 把相机放到两机侧上方俯视（`distance=0.92·span+2.2`），
随中点移动保持两机同框。桥以 pose/info 回读认定模型已生成（create应答偶发超时但
模型实际已存在），静止位姿不重复刷请求。桥只写 Gazebo 展示，不向 PX4/机载发控制
消息；UDP无接收方不影响控制闭环（只是没有 3D 展示目标）。

**硬判据**（除通用“剧本走通/CSV可写/无安全回收/控制器零异常/landed+DISARM”外）：

1. 整个 `track3d` 阶段（含悬停、三轴机动、停稳）任务状态始终 `kVisualTracking`（S7），
   未掉出；运动段样本 ≥100；
2. 距离环真实反馈（注入双目前向距离 `distance_m`）按配置 `d_exp` 判：均值偏离
   `|mean−d_exp|≤0.30m`、标准差 ≤0.60m、最小值 ≥0.4·d_exp、最大值 ≤1.6·d_exp；
3. 目标三轴同时机动：东西总摆幅 ≥1.59m（设计1.6m）、南北推进 ≥15m（设计15.12m）、
   升降 ≥0.69m（设计0.7m）；
4. 我方三轴都有实际跟随：北向位移 ≥6m、东西摆幅 ≥0.8m、垂直升降 ≥0.35m；
5. 目标投影像素全程在相机画幅内：`0≤x≤1280、0≤y≤720`（否则注入 LOCKED 不代表真实可见）。
   已知边界：注入器仍以理想真值几何替代真实检测/测距，不做 YOLO/双目退化建模。

**2026-12-18 生产同源版参考实测**（最终一键脚本 WSLg GUI，工具/脚本退出码0/0，全部PASS；
运行产物留在本地，不入库）：
S5 由约10m真实收到水平间隙**2.0007m**才开始注入；S7 运动段1944拍（约50Hz内部样本），
前向距离（距离环反馈）mean=**2.02394m**、std=**0.463312m**、min=**1.12873m**、
max=**2.7855m**，均值偏差+0.024m；真实三维斜距mean=**2.05427m**、std=0.46841m、
范围1.16677~2.8274m。目标E行程**1.6m**、N推进**15.109m**、Up升降**0.7m**；
我方实际北向位移**15.484m**、东西摆幅**1.478m**、升降**0.812m**，航向−38.3°~+27.7°。
CSV（20Hz `phase=track3d` 719行、43.93s）复算前向均值2.0202m、std0.4627m、RMSE0.4632m；
目标真值中心差分合速度0.377~0.929m/s。目标像素 x∈[350.0,1021.3]、y∈[408.9,642.2]，
全程在1280×720画幅。全程S7保持；65020受理/完成回执齐全，S12→S13→S14落地主动上锁；
脚本退出后确认无px4/gz/ruby/桥残留、3D窗口关闭。Gazebo独立位姿回读：靶机
x∈[−0.8,0.8]、y10→25.12、z1→1.7m，与真值范围一致（全时段位姿偏差均值1.18cm、
中位0；运动中软件渲染瞬时卡顿使更新滞后均值4.6cm/P95 23cm/最大84cm，仅影响展示）。
录制31帧制成900×900约5.4倍速GIF与3张代表帧。**结论边界**：这只证明方案 A 下
生产同源控制/交接参数在近距视场包线内的真实三轴跟随与距离响应，不证明 YOLO 小目标
检测、双目测距或真实空中追踪精度达标；瞬时距离1σ≈0.46m、约±0.8m波动是当前生产
参数对该强机动目标的真实响应，未改生产整定值。

CSV 仍为 `TuneCsvLogger` 原有列；track3d 阶段重点看 `phase=track3d`、
`mission_state=7`、`target_*`/`self_*`（E/N/Up三轴位置）、`pixel_x/y`（注入视线像素）、
`distance_m`（模拟双目前向距离，距离环反馈）、`range_true_m`（真实三维斜距）、`intent_vx/vy/vz_mps`
与 setpoint。中文六联图：
`python3 tools/analysis/track3d_report.py <track3d_tune.csv> --out <png>`（3D轨迹/距离/
东西+航向/南北/高度/目标速度变化）。`sitl_track3d.sh` 默认跑完自动关闭仿真与窗口，
只有 `SITL_TRACK3D_KEEP_RUNNING=1` 才保留现场。

### 2.4 消息流可用性只读探针（`--probe-message-interval <消息ID>`，2026-10-16）

```bash
# 实机（串口）：默认读 config/config.json；SITL（UDP）：--config config/px4_sitl.json
./build/px4_link_smoke --probe-message-interval 49
```

只读查询指定消息流在 PX4 端的状态，不发送任何飞行控制指令（只发 HEARTBEAT 与
`GET_MESSAGE_INTERVAL`/`REQUEST_MESSAGE` 两条查询）：

1. `MAV_CMD_GET_MESSAGE_INTERVAL(#510)` → PX4 回 `MESSAGE_INTERVAL(#244)`：
   `interval_us = -1` 表示该流未找到/未启用；`> 0` 为该流调度周期（µs）；
2. `MAV_CMD_REQUEST_MESSAGE(#512)` → 报告 COMMAND_ACK 结果（能否按需触发一条）；
3. 统计等待窗内该消息 ID 实收帧数；`--probe-message-interval 49`（GPS_GLOBAL_ORIGIN）
   会额外解码打印锚点经纬高（EKF 投影参考锚点）。

> ⚠️ **消息号提示**：GPS_GLOBAL_ORIGIN 的消息号是 **49**，不是 411——411 是
> `CURRENT_EVENT_SEQUENCE`。2026-10-16 定位到历史配置把锚点流请求写成 411，
> PX4 对两条请求分别回 DENIED(2)/FAILED(4)（`get_stream_name(411)` 未命中、
> 请求流不存在），锚点流从未被显式启用；配置已订正为 49。

退出码：

| 退出码 | 含义 |
|---|---|
| 0 | 探针完成，流已实例化（或等待窗内实收该消息帧 ≥1 条） |
| 2 | 传输打开失败（串口占用/权限，或 UDP 绑定失败） |
| 3 | 未收到 PX4 心跳，或未取得 MESSAGE_INTERVAL 应答（超时/写入失败） |
| 4 | 探针完成但 flow 未找到/未启用且无数据——**该消息不会自行下发** |

输出示例（伪 PX4 端到端用例，2026-10-16 验证）：

```text
[PASS] PX4 心跳（1/1）
[INFO] 已发送 GET_MESSAGE_INTERVAL(49)
[PASS] MESSAGE_INTERVAL 应答: message_id=49 interval_us=1000000
      判读: 流已实例化：周期 1000000µs（1.00 Hz）
[INFO] 已发送 REQUEST_MESSAGE(49)
[INFO] GET_MESSAGE_INTERVAL 的 COMMAND_ACK: result=0
[WARN] REQUEST_MESSAGE(49) 的 COMMAND_ACK: result=2（0=已接受并按需触发发送）
[INFO] 等待窗内实收 message_id=49 帧 1 条
[INFO] 锚点 ref=(28.8606, 105.496, 245.27m)
结果: 消息流可用（该消息会下发）
```

判读依据（PX4 v1.17.0 源码 `mavlink_receiver.cpp`）：`get_message_interval` 未找到
流时回 `-1`；`handle_request_message_command` 找不到流对象或 `send()` 返回 false 时
回 DENIED；`set_message_interval` 在 `get_stream_name` 未命中时返回 ERROR（→ result=4）。

### 2.5 G4 串口台架（`--bench-stage4-controller`，2026-10-20）

真实 PX4 + 机体、**卸桨、机体固定、遥控器可随时接管**的 G4-1/2/4 自动流程。
该模式只允许 `transport=serial`；UDP SITL 请继续使用 `--sitl-stage4-*`。

```bash
# 台架前置：拆桨、机体固定、遥控器 kill/接管可用；PX4 已上电且 landed、未解锁
./build/px4_link_smoke --config config/config.json --duration 60 \
  --bench-stage4-controller --bench-ack-props-off
echo "退出码=$?"
```

`--bench-ack-props-off` 是强制安全确认；缺少时工具在打开串口前直接拒绝。
未显式给 `--duration` 时台架模式默认 60 秒，最短 45 秒。

**启动预检（任一不满足不会进入控制序列）**：

- 收到 PX4 心跳、局部位置/姿态有效；
- PX4 报 `landed=是` 且 `armed=否`；已 armed 或未落地直接拒绝；
- **`RC_CHANNELS` 在线**：G4 虽拆桨，仍必须有可用遥控器接管；RC 流缺失时
  预检超时拒绝启动（不能证明人工接管可用）；
- `home_valid` 缺失只打 WARN，不伪造；ARM 可能被 PX4 preflight 拒绝。

**自动序列**：

1. 10Hz 注入零速引导 setpoint（≥20 条且 ≥2s）→ `DO_SET_MODE(6/0)` → 等 ACK 与
   真实模式 6/0；**预检通过即同时发布带 bit31 请求位的零速 `ControlIntent`**
   （引导 setpoint 只维持 PX4 Offboard 流；控制器授权还需要这个请求位）；
2. `ARM` → 等 ACK、真实 armed、控制器授权链全通并接管 setpoint 流；
3. 零速速度意图保持 **1 秒**（漂移判据 ≤0.15m）；
4. 依次下发北/东/南/西四个 **0.20m/s、600ms** 速度脉冲，每段后零速回落
   400ms；解锁后约 7.5 秒完成停发前序列；
   工具同时检查控制器发布侧设定值方向（北/东为正、南/西为负）；
5. 停止发意图：等控制器 `COAST → IDLE`、PX4 在 2.2s 内退出 Offboard、
   设定值发送停止（≤2 条额外发送）；
6. 确认仍落地后主动 `DISARM`；若 PX4 已自动上锁则接受。

**自动判定项**：心跳/链路错误、预检状态、引导流、Offboard/ARM ACK 与真实状态、
控制器接管、零速漂移、四向设定值方向、COAST/IDLE/Offboard 退出时延、
停发后发送停止、落地状态、DISARM 确认、控制器异常计数。

**2026-10-21 自动部分实测通过**：RC/Home/global/local 有效，ARM ACK accepted，
控制器接管，零速漂移 0.1157m（≤0.15），四向设定值方向全部正确，COAST/IDLE
触发，IDLE→PX4 退出 Offboard 1972ms（≤2200），停发后额外发送 0 条，落地状态
下 DISARM 确认。控制台最大上升/水平位移为 1.02m/0.98m（本地位置诊断；现场需
人工确认未离地）。G4-1 电机怠速响应已人工确认；G4-2 电机/机体实际方向已于
2026-10-28 由维护者遥控器成功飞行确认；G4-3 捕网行程随 G4-5 地面站直控台架
实跑观察到位（纯 PWM 映射，机制已于 2026-10-23 冻结）；G4-4 停 setpoint 分支
自动通过，拔串口分支的机载侧处置已完成
（停意图/关串口/心跳停止/刷盘/退出码4；PX4 failsafe 不在机载软件判定范围）。

> 2026-10-21 另一次正常台架在 armed 后记录的零速漂移为 0.2356m（本地位置
> EKF 游走），高于 0.15m 判据；该次因随后拔串口进入断链分支未参与总判定。
> 后续正常复跑若再次超限，应优先把该判据改为诊断/放宽，而不是把它当作
> 控制器漂移；G4-1 的电机怠速仍需人工确认。

**必须人工勾选（工具不能替代）**：

- 工具报告会打印 `ARM ACK result`、最近 ACK、RC/Home/global/local 状态；
  ARM ACK 拒绝会立即中止，不再等到 25s 引导超时；
- G4-1：ARM 后电机仅怠速级响应，不得高速/持续加速（2026-10-21 现场已确认）；
- G4-2：四个脉冲时电机/机体响应方向与指令一致，不得反转。**2026-10-28
  已由维护者遥控器成功飞行确认**（转向/位置正确、无反转）。判读方法：
  - **北向 +**：机头下俯趋势；后侧电机输出增加、前侧减少；
  - **南向 -**：机头上仰趋势；前侧增加、后侧减少；
  - **东向 +**：右滚趋势；左侧增加、右侧减少；
  - **西向 -**：左滚趋势；右侧增加、左侧减少。
  以 QGC Actuators 输出条/波形或电机声音为准；先确认机架电机布局，不要
  按电机编号死记。每向只有 600ms，可录慢动作或看 QGC 波形；需要更长
  观察时间时先把 `COM_DISARM_PRFLT` 调到 ≥30s。**不要装桨。**
- G4-3：捕网执行器行程/方向。本模式**不自动触发** `DO_SET_ACTUATOR`：
  PX4 侧对应关系已确认（2026-10-21：MAIN5 = `Peripheral via Actuator Set 1`；
  2026-10-28 实测校准 `PWM_MAIN_MIN5=1000`/`PWM_MAIN_MAX5=2000`/`DIS5=1500`、
  `Rev Range=off`，`0.0→1500µs`、`-0.7→1150µs`；机载 `net_channel=1`，只发
  归一化 -0.7/0.0），机构行程/方向已于 2026-10-28 台架实测到位，仍不得自动触发；
- G4-4：本模式自动验证“停 setpoint”分支；拔串口分支已在 2026-10-21 由
  现场手动执行，工具检测断链后完成机载侧处置。PX4 的
  `COM_OF_LOSS_T`/`COM_OBL_RC_ACT` 与最终模式/上锁属于飞控自身配置，
  不要求机载软件/工具判定；需要时用 QGC 另行核对。

**PX4 自动上锁（COM_DISARM_PRFLT）**：PX4 默认解锁后 10 秒内未起飞会自动
DISARM（官方文档默认 `COM_DISARM_PRFLT=10s`，`<=0` 关闭）。2026-10-21 首次
通过实测：解锁到 DISARM 约 9 秒，默认值余量仅约 1 秒；**每次台架前建议先在
QGC 把 `COM_DISARM_PRFLT` 临时调到 ≥30s，测完恢复 10s**（人工观察方向也需要）。
工具在解锁后若被 PX4 自动上锁会中止并提示 COM_DISARM_PRFLT/failsafe。

**安全设计**：

- 离地硬判据 = `landed=false` 持续 ≥1s **且**本地上升 >0.25m；一旦成立立即停发
  意图并 `AUTO.LAND`。只看 `landed=false` 会把台上电机起转误判为离地；
- armed 期间除停发验证段外，PX4 一旦退出 Offboard（failsafe/人工接管）立即停止
  意图并判失败，不继续发脉冲；
- 本地位置的最大上升/水平位移只作诊断：GNSS/EKF 静止游走可能达到米级，
  不能作为硬包线；
- 收尾若未确认落地，保持 armed 并提示现场接管，绝不空中 DISARM；
- 任何异常先停发意图，再按 PX4 状态回收；现场始终保留遥控器接管/断电手段。

**拔串口（G4-4 链路中断）**：运行中拔掉串口后，Px4Link 在心跳超时后置
`connected=false`。工具检测到断链会立即：

1. 停止发布控制意图（不再向已断开的串口写 setpoint）；
2. `controller.Stop()` + `link.Stop()` 关闭串口，机载心跳随之停止；
3. **不尝试 AUTO.LAND/DISARM**（写不到 PX4，且会掩盖失控保护）；
4. 打印链路中断报告并冲刷/关闭异步日志，以**退出码 4**退出。

机载侧到关闭串口/心跳停止为止，任务完成。PX4 是独立系统，其
`COM_OF_LOSS_T`/`COM_OBL_RC_ACT`、退出 Offboard、上锁由飞控自身负责，
不属于机载软件判定；需要时用 QGC 连接飞控另行核对。生产 `drone_control`
不应照此直接退出：它停发控制、标记健康降级并让 PX4 failsafe 接管；生产 `Px4Link` 自
2026-10-21 起还会在串口连续读错误后关闭端口、按 `reconnect_interval` 自动重开，
重连期间保持 `connected=false`，成功后等待新心跳（见 `include/communication/px4_link.md` §3.8）。

**退出码**：`0` 自动部分通过（人工项仍需勾选）；`1` 参数/配置错误；`2` 串口或
控制器启动失败；`3` 自动判定未通过；`4` 运行中串口链路中断（机载侧停发/关串口/
刷盘已完成；PX4 failsafe 不在本工具判定范围）。

## 3. 当前配置

机载身份（`onboard_system_id`/`onboard_component_id`）自 2026-09-02 多机区分配置改造起
与正式主程序一致，位于 **`px4` 节**（历史顶层 `mavlink` 节已废弃，照抄旧样例会被工具以
JSON 异常拒绝）。下面是与 `config/px4_sitl.json` 一致的**完整可运行样例**（可直接照抄为
SITL 配置文件）：

```json
{
    "log": {
        "dir": "logs/",
        "level": "info"
    },
    "px4": {
        "transport": "udp",
        "onboard_system_id": 1,
        "onboard_component_id": 191,
        "firmware_version": "1.17.0",
        "target_system_id": 1,
        "target_component_id": 1,
        "mavlink_version": 2,
        "heartbeat_send_interval_ms": 1000,
        "heartbeat_timeout_ms": 3000,
        "telemetry_timeout_ms": 2000,
        "state_publish_interval_ms": 100,
        "command_ack_timeout_ms": 1000,
        "setpoint_send_interval_ms": 50,
        "setpoint_timeout_ms": 500,
        "setpoint_queue_capacity": 4,
        "command_queue_capacity": 16,
        "one_shot_message_requests": [148, 242],
        "message_interval_requests": [
            {"message_id": 1, "interval_us": 1000000},
            {"message_id": 24, "interval_us": 200000},
            {"message_id": 30, "interval_us": 100000},
            {"message_id": 32, "interval_us": 100000},
            {"message_id": 33, "interval_us": 200000},
            {"message_id": 65, "interval_us": 200000},
            {"message_id": 147, "interval_us": 1000000},
            {"message_id": 245, "interval_us": 500000}
        ],
        "serial": {
            "device": "/dev/ttyS1",
            "baud_rate": 115200,
            "data_bits": 8,
            "stop_bits": 1,
            "parity": "N",
            "read_timeout_ms": 20,
            "write_timeout_ms": 100
        },
        "udp": {
            "bind_address": "127.0.0.1",
            "bind_port": 14540,
            "remote_address": "127.0.0.1",
            "remote_port": 14580,
            "read_timeout_ms": 20,
            "write_timeout_ms": 100
        },
        "reconnect_interval_ms": 1000
    }
}
```

上板串口（`config/config.json`）的 `px4` 节结构完全相同，区别只有：`transport` 为
`"serial"`（用 `serial` 子节，`udp` 子节仅为完整性保留）。工具只读 `log`、`px4` 节，
以及 stage4 / stage4-mission 用到的控制相关配置节（`controller`/`handover`/
`visual_tracking`/`target_estimator`/`actuator` 等）——**这些节在 `config/config.json`
与 `config/px4_sitl.json` 中均可缺席**（缺席时用 `config/config.h` 默认值，stage4 缺省
阈值即默认值），其余节忽略。stage4-mission 需要 `config/` 目录同级的双目校正矩阵
（读 `fxb_m_px`，路径取 `stereo_ranger.rectify_matrices_path`）。

波特率必须与 PX4 对应 MAVLink 实例一致。若实机不是 115200，只修改 JSON 后重新运行，不改代码。

## 4. 上板前检查

### 4.1 设备与权限

```bash
ls -l /dev/ttyS1
groups
```

当前用户应有串口读写权限，通常属于 `dialout` 组。若不属于：

```bash
sudo usermod -aG dialout "$USER"
```

随后注销并重新登录。不要长期使用 sudo 运行测试，否则日志目录可能产生 root 所有文件。

### 4.2 检查串口是否被系统控制台占用

```bash
sudo lsof /dev/ttyS1
systemctl status serial-getty@ttyS1.service
```

只有确认 `serial-getty@ttyS1` 正在占用该 PX4 专用串口时，才执行：

```bash
sudo systemctl disable --now serial-getty@ttyS1.service
```

### 4.3 硬件安全

- 首次联调拆除螺旋桨；
- 确认香橙派 UART 与 Pixhawk TELEM 接口均为兼容 TTL 电平；
- TX/RX 交叉连接并共地；
- 不把 RS-232 电平直接接到 TTL UART；
- 遥控器保持可用，PX4 不允许自动解锁。

## 5. 输出与退出码

运行中摘要示例：

```text
[3s] connected=是 armed=否 mode=3/0 landed=是 gps=3D+
     global=是 local=是 attitude=是 battery=是 home=是 rc=是
```

最终报告：

```text
[PASS] PX4 HEARTBEAT
[PASS] 测试结束时心跳仍连接
[PASS] 遥测请求 COMMAND_ACK
[PASS] AUTOPILOT_VERSION 收到 1 条
[PASS] ATTITUDE
...
[INFO] GPS_GLOBAL_ORIGIN（EKF锚点） 收到 N 条
...
结果: 基础 PX4 串口链路通过
```

> `GPS_GLOBAL_ORIGIN` 行为变化触发式（锚点变化 >1.1cm 才发一条）：
> **收到 0 条是正常静默态**（锚点稳定），非链路故障；收到 ≥1 条说明锚点
> 期间被重设过（次数 = 条数）。可用 `commander set_ekf_origin`（SITL/实机
> shell）改锚点主动验证链路。

退出码：

| 退出码 | 含义 |
|---|---|
| 0 | PX4 心跳建立、结束时仍连接且链路错误为 0 |
| 1 | 参数、配置文件或 JSON 解析失败 |
| 2 | 串口打开/线程启动失败 |
| 3 | 未收到 PX4 心跳、结束时断开或链路出现错误；G4 台架自动判定未通过 |

缺少某一遥测消息只记 WARN，不直接判定基础串口失败。它通常表示 PX4 对应 MAVLink 实例没有
配置该消息流，后续需要设置流频率或由 `Px4Link` 主动请求。

## 6. 日志行为

- 控制台：每秒状态摘要、状态变化、最终验收报告；
- 文件日志：沿用 `config.log` 配置和工程异步日志；
- 不逐条打印高频姿态/位置消息；
- `Px4Link` 仅记录生命周期、连接变化、版本首次上报和节流错误；命令拒绝/失败使用 WARN；
- SITL 飞行阶段仅打印状态变化、阶段切换、安全回收和最终验收，不逐设定值打印；
- stage4 期间控制器的控制权迁移（IDLE/ACTIVE/COAST 及原因串）由 `FlightController`
  自身 WARN 日志记录，工具侧只打印阶段切换与实测值；
- G4 台架只打印预检、阶段切换、四向脉冲方向、离地/安全回收和最终报告；
  不逐条打印设定值；报告末尾单独列出待人工勾选的 G4-1/2/3 项；
- stage4-mission 每秒打印一行任务摘要（状态机状态/告警位/注入目标/视觉注入状态/
  卡尔曼估计/控制权），阶段切换与验收证据打印实测值；状态机/估计器/控制器的业务
  日志按各自模块纪律记录，工具不逐条转发。

## 7. 排查要点

| 现象 | 排查方向 |
|---|---|
| 无法打开 `/dev/ttyS1` | 设备节点、dialout 权限、serial-getty/lsof 占用 |
| 串口打开但 HEARTBEAT FAIL | TX/RX、共地、波特率、PX4 MAVLink 端口、target ID |
| HEARTBEAT 反复断开 | 接线/电平、波特率、心跳频率、系统负载 |
| 只有 HEARTBEAT，其他全 WARN | PX4 MAVLink stream 配置或尚未主动请求消息 |
| 版本 WARN | PX4 未主动发送 AUTOPILOT_VERSION；后续命令阶段主动请求 |
| 收到消息但数值无效 | GPS/估计器/电池/RC 本身未就绪，检查 valid 标志而非默认零值 |
| 退出码 3 且错误计数增加 | 查看 `logs/` 中串口/UDP read/write 节流错误 |
| 起飞阶段拒绝启动 | 必须使用 `config/px4_sitl.json` 且 duration≥20 |
| ARM ACK denied | 检查 PX4 preflight 和 QGC/GCS 连接，禁止 force arm |
| 高度/漂移安全回收 | 查看最大相对高度、水平漂移和 local position；程序会优先请求 AUTO.LAND |
| AUTO.LAND 后未 landed | 检查 mode 4/6、land detector 和位置估计；未 landed 时程序不会空中 DISARM |
| 水平运动阶段安全回收 | 北向位移超过 1.50m、东西偏差超过 0.30m，或相对高度离开 0.65~1.30m |
| 水平运动位移验收失败 | 制动完成时北向位移必须在 0.70~1.30m；速度命令结束瞬间位移仅用于观察加速响应 |
| 停止 setpoint 后仍为 6/0 | 检查 `COM_OF_LOSS_T` 和实际 setpoint 发送计数；本工具最长等待 10 秒 |
| Offboard loss 保护模式与预期不同 | 对照运行前记录的 `COM_OBL_RC_ACT` 和 RC 是否存在，不在工具内猜测或改参数 |
| stage4 引导阶段超时 | 引导流是否 ≥2 秒且 ≥20 条、Offboard ACK 是否 accepted、PX4 是否真实 6/0；查日志中控制器迁移原因串 |
| stage4“控制器未接管设定值流” | 控制器授权链未全通：查 `controller.reason_code` bit31 是否置位、快照是否 armed+6/0（工具每拍带请求位） |
| stage4 起飞阶段超时 | 位置引导意图被拒（`home_valid=false` → 无 Home 基准）或 `local_position` 无效；报告打印控制器 rejected 计数 |
| stage4 刹车/退出时延超标 | 刹车过零上限 2000ms（指数收敛物理下限 ≈1.4s + 量化余量）、退出上限 2200ms（COM_OF_LOSS_T 1.0s + HEARTBEAT 1Hz 相位）；超标先看 PX4 `COM_OF_LOSS_T` 是否被改大，再对照报告打印的两段实测值 |
| stage4 无 SITL 时 | 10 秒连接超时后中止并 FAIL（退出码 3）；若退出码 1，先看参数互斥/时长/transport 门禁提示 |
| stage4-mission 退出码 1 且报"注入几何自检失败" | 反变换/正变换不互逆（代码级缺陷）：查 `NedToCameraFrame`/`OffsetToGeodetic` 与 `visual_ned_converter.cpp`/`geodetic_converter.cpp` 是否同步改动 |
| stage4-mission 卡在"交接段超时" | 按状态机排查要点四项逐项查（`include/state_machine/mission_state_machine.md`"停在 S5 不进 S6"）；工具侧另看：注入目标是否新鲜（Home 有效）、测距注入是否在跑、姿态/位置遥测是否有效、估计器诊断是否注入（本工具已注入真实估计器） |
| stage4-mission 卡在"S5 位置引导段超时" | 状态机未出位置意图：查估计是否有效（地面站目标是否被注入、Home 是否有效）、`TargetState.valid`、`reason` 低位=7 的意图是否出现（工具据此停止注入引导意图） |
| stage4-mission 卡在"围栏探针段超时" | 探针目标 150m 是否 > `controller.max_radius_m`（默认 100m；若配置把围栏放宽到 ≥150m 则无钳制可验）；控制器拒发位置意图（`home_valid=false`）时同样无钳制 |
| stage4-mission 卡在"切非 Offboard 停发补验" | AUTO.LOITER 是否被 ACK accepted、真实模式是否离开 6/0（快照 `flight_mode/flight_sub_mode`）、控制器是否仍 ACTIVE（授权链快照门禁） |
| stage4-mission 模式停发时延超标（>200ms） | 测量起点是**工具首个非 Offboard 快照**，终点是控制器转 IDLE；超标多为控制周期/快照发布周期设置过大（`controller.period_ms`、`px4.state_publish_interval_ms`），非状态机问题 |
| stage4-mission"目标过期链"超时 | 过期判据依赖注入目标有效期（工具 2s）；看状态机告警位 bit1、控制器 COAST（意图超龄）与 IDLE（`coast_timeout`）、PX4 `COM_OF_LOSS_T` 是否与配置自洽 |
| G4 台架启动即拒绝 | 缺少 `--bench-ack-props-off`、duration<45s 或 transport≠serial；按提示逐项修正，不要绕过安全确认 |
| G4 预检不通过 | 必须 landed+disarmed、局部位置/姿态有效；armed/空中启动会被拒绝；Home 无效只 WARN，ARM 可能被 PX4 拒绝 |
| G4 ARM ACK denied | 查 PX4 preflight/GPS/Home/遥控器；禁止 force arm；`--bench-ack-props-off` 不是绕过 preflight 的开关 |
| G4 四向脉冲方向判定失败 | 先看打印的控制器发布侧设定值北/东分量；若设定值方向正确而电机实际方向错误，按 G4-2 人工记录并查电机/桨序/机架坐标，不改工具阈值 |
| G4 停发后不退出 Offboard | 查 `COM_OF_LOSS_T`、Offboard 丢失保护与串口链路；工具只停发意图，不主动切模式 |
| G4 停发时 landed=false | 工具拒绝 DISARM 并尝试 AUTO.LAND；先确认是否真的离地，禁止伪造 landed/强制上锁 |
| stage4-tune/feedforward/return 停在 S2（状态机=2），不进入 S5 | 2026-10-22 起工具在自身起飞悬停完成后用测试钩子强制进入 S5；仍停在 S2 多为运行了旧工具二进制（`test_hooks_enabled` 未启用）或悬停未被判定完成 |

测试后请保存完整控制台输出和对应日志文件，供后续调整 PX4 1.17.0 消息流与串口参数。

## 8. 首次香橙派实测结果（2026-08-27）

```text
设备：/dev/ttyS1，115200，MAVLink 2
目标：system/component = 1/1
时长：30 秒
接收目标消息：763
ACK：首次版本尚未实现请求
链路错误：0
退出码：0
结果：基础 PX4 串口链路通过
```

- HEARTBEAT 全程稳定，实测模式 `4/3` 对应 PX4 1.17.0 `AUTO/LOITER`，飞控未解锁；
- 已收到 `EXTENDED_SYS_STATE`、`LOCAL_POSITION_NED`、`ATTITUDE`、`GPS_RAW_INT`；
- GPS 消息存在但没有 3D fix，因此 `GLOBAL_POSITION_INT`、Home 不可用符合当前台架条件；
- `AUTOPILOT_VERSION`、电池、Home、RC 未收到或未形成有效状态，需要主动请求或检查硬件；
- landed/local 偶尔显示未知，是消息间隔超过 `telemetry_timeout_ms=2000`，心跳并未断开。

下一轮 smoke 已具备 `MAV_CMD_REQUEST_MESSAGE`、`MAV_CMD_SET_MESSAGE_INTERVAL`、ACK
匹配/超时和每类 message ID 计数，可区分“消息未配置”“消息已收到但字段无效”和“解析缺陷”。

## 9. 第二次香橙派实测结果（2026-08-27）

```text
时长：30 秒
ACK 匹配：10
ACK 超时：0
sequence 1：REQUEST_MESSAGE(AUTOPILOT_VERSION)，result=0 ACCEPTED
sequence 2：REQUEST_MESSAGE(HOME_POSITION)，result=2 DENIED（当前无 GPS/Home）
sequence 3~10：SET_MESSAGE_INTERVAL，全部 result=0 ACCEPTED
AUTOPILOT_VERSION：1 条，版本 1.17.0，capabilities=59647
EXTENDED_SYS_STATE：17 条
LOCAL_POSITION_NED：85 条
ATTITUDE：86 条
GPS_RAW_INT：42 条，无 3D fix
SYS_STATUS/BATTERY_STATUS：18 条，但电池字段无效
GLOBAL_POSITION_INT / HOME_POSITION / RC_CHANNELS：未收到
链路错误：0
退出码：0
```

结论：PX4 1.17.0 接受版本请求和全部 8 条频率请求；Home 请求被明确拒绝，符合当前没有
GPS 3D fix、尚未建立 Home 的状态。可靠命令/ACK 链路实机通过；
落地和局部位置不再因 2 秒超时反复失效。无 GPS 3D fix 时全局位置/Home 缺失符合预期。
实机测试时未插动力电池、未开启遥控器，因此电池消息字段无效和 RC 未收到属于预期状态；
后续接入硬件后再验证。PX4 `mavlink status` 确认对应 instance #0 为 PX4 内部
`/dev/ttyS0 @115200`（对端香橙派 `/dev/ttyS1`），mode=Normal、tx rate max=1200 B/s、
rate multiplier=0.283，解释了实际消息频率约为请求值的三分之一。

## 10. 第三次香橙派实测结果：提高 MAVLink 带宽（2026-08-27）

将 PX4 参数 `MAV_0_RATE` 从 1200 调整为 0，使 PX4 按 115200 波特率自动使用约
`baudrate/20 = 5760 B/s` 上限。30 秒结果：

```text
EXTENDED_SYS_STATE：59 条（约 2 Hz）
LOCAL_POSITION_NED：294 条（约 10 Hz）
ATTITUDE：304 条（约 10 Hz）
GPS_RAW_INT：150 条（5 Hz）
SYS_STATUS/BATTERY_STATUS：60 条（两类各约 1 Hz）
总接收目标消息：1674
ACK 匹配：10
ACK 超时：0
链路错误：0
```

请求频率已全部达到预期，且 30 秒内状态有效性稳定。无全局位置/Home、无有效电池和无 RC
分别与无 GPS 3D fix、未插动力电池、未开启遥控器一致。当前 115200 串口带宽满足基础遥测，
PX4 接收与安全命令阶段验收完成。
