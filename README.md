# drone_test

运行在香橙派 RK3588（ARM64 / Ubuntu）上的**反无人机机载 C++17 控制系统**：
接收地面站目标位置 → YOLOv26/RKNN 目标识别 → 轨迹估计与预测 → 控制 PX4 无人机接近/视觉跟踪/反制 → 返航降落。

- **运行平台**：香橙派（Orange Pi），RK3588 芯片，Ubuntu（ARM64）
- **语言与工具链**：C++17、CMake、spdlog、Google Test、MAVLink、FFmpeg
- **当前状态与门禁**：见 [`docs/开发进度.md`](docs/开发进度.md)
- **文档入口与更新矩阵**：见 [`docs/README.md`](docs/README.md)
- **开发与 AI 协作规则**：见 [`AGENTS.md`](AGENTS.md)
- **团队合作开发规范**：见 [`docs/合作开发规范.md`](docs/合作开发规范.md)

## 安全基线

- **运行模式**：`config/config.json` 的 `runtime.enable_control=true`（2026-10-30 起为仓库默认，现场实测期）= **控制运行**（装配层绑定 `Px4Setpoint` 并注入 PX4 快照源与命令接口）；改成 `false` 重启即 **只读运行**（只采日志、不下发控制，用于地面排查）。唯一权威定义见 [`docs/运行模式与模块状态定义.md`](docs/运行模式与模块状态定义.md)。
- **估计器保护与降级边界**（以 [`docs/运行模式与模块状态定义.md`](docs/运行模式与模块状态定义.md) 与 [`docs/开发进度.md`](docs/开发进度.md) 为准）：`Px4Link` 读真气压 `ALTITUDE.altitude_monotonic`、拆出 `warn_statustext_*` 并将 `ESTIMATOR_STATUS(230)` 提频至 5 Hz；`EstimatorGuard` / `EstimatorRecovery` 自 2026-12-23 起**仅作纯观测**，`estimator_guard.enabled=false` 为默认值，显式置 `true` 也只记录 L0/L1/L2 日志与严重度——**不切 HOLD、不置 65013 bit14、不冻结任务、不停发控制意图**，估计器重置与故障保护交由 PX4 原生处理。上层只通过 `FlightController` 局部坐标跳变重锚定与单次边沿撤控守住坐标一致性和控制边界；S13b 绝不主动发 `DISARM`。
- **重置任务状态会重启飞控**（2026-11-17 P4b）：65020 `type=2` 重置 = 清任务状态 + 重启 PX4（发 `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN(246)`，飞控约 20~30 s 不可用，S1 SELF_CHECK 等飞控回来，超时置 65013 bit10）；`mission.reset_reboot_px4=false` 回滚为“只清状态回 S2”。
- **发射闸门默认关闭**：`interception.enabled=false`（S9/S10 自动拦截不可达）、`actuator.gcs_fire_enabled=false`（65016 直控不装配）。
- **观测模块边界**：`TargetEstimator`、`VisualTargetMonitor`、`StereoRanger` 是**观测**模块（跑真实算法、无控制输出），不直接接入控制器；控制意图只有 `MissionStateMachine` 一个生产者（由 `tools/check_rules.py` 静态检查装配边界）。
- **实机验证进度**：门禁 G1~G4 已完成，实机已飞多个场次（G5 首飞已完成）；当前按新保护方案进行 G5-1 复飞验收（判定线见 [`docs/PX4实链验证清单.md`](docs/PX4实链验证清单.md) §7.5）。

## 系统目标与主流程

系统接收地面站持续下发的目标无人机位置，先按 GPS 位置引导接近；视觉稳定锁定后切换为速度/方向跟踪；满足拦截条件后触发执行机构（V1 单发、不判命中），随后返回 Home、降落并上锁。

```text
地面站目标位置 → GPS 位置引导 → 视觉稳定锁定
  → 速度/方向跟踪 → 拦截 → 算力板控制返回 Home → AUTO.LAND → DISARM
```

## 架构设计与数据流

采用**线程 + 消息队列**的解耦架构：每条物理链路独立线程互不阻塞，图像数据经内存池零拷贝传递，模块间经类型安全的发布订阅 `Topic<T>`（`include/common/topic.h`）通信，公共消息定义集中在 `include/common/types.h`。

### 主要线程

| 线程 | 职责 |
|---|---|
| 摄像头采集线程 | RTSP/UVC 采集原始画面 → 解码 → 内存池 |
| YOLO 识别线程 | 取解码帧识别目标 → 检测结果与帧级观测 |
| 图传发送线程 | 叠加平滑主目标框/检测框 → 编码 → RTSP 推送 |
| PX4 串口通信线程 | 与 PX4 飞控 MAVLink 双向通信 |
| 电台数传线程 | 与地面站 MAVLink 双向通信 |
| 双目深度线程 | 消费左右目帧与检测框，输出稀疏 Census 距离（观测，无控制输出） |
| 状态机与控制线程 | 消费各线程数据，状态机决策并生成控制意图（估计器降级时停发）；装配层按运行模式决定是否绑定 `Px4Setpoint` 下发 |

### 装配模型与主数据流

- **装配根**：`main.cpp` → 解析配置 → `DroneApplication`（`src/application/drone_application.cpp`）负责 `BuildComponents()`、`BindTopics()`、`Start()/Stop()` 生命周期管理。
- **模块库**：`drone_video`（拉流/解码/拆分/RGA/叠加）、`drone_video_transmission`（编码+图传）、`drone_perception`（YOLO/双目测距/坐标换算/卡尔曼/目标估计/视觉稳定性）、`drone_communication`（串口/MAVLink/PX4/地面站）、`drone_state_machine`、`drone_control_core`、`drone_health`、`drone_config`、`drone_application`。FFmpeg 经 PIMPL 隔离；MAVLink 头以 SYSTEM include 传播压警告。
- **绿色目录路径**：所有运行时路径经 `/proc/self/exe` 相对可执行文件解析（`config/`、`models/`、`logs/`）；CMake 构建自动同步 `models/` 和 `config/` 到 `build/`。配置查找顺序：`--config` 参数 → 可执行文件旁 `config/config.json` → `./config/config.json`。

```text
摄像头 UVC/RTSP → CameraReceiver/UvcCameraReceiver → kCameraStream → VideoDecoder → kDecodedFrame
  → YoloDetector → kDetection（每目标一条）+ kVisualTarget（每帧一条）
  → VisualTargetMonitor（内置 OC-SORT + 单目标锁定状态机，观测）→ kVisualTargetStatus
  → FrameCompositor（直接叠加 OC-SORT 追踪结果）→ kAnnotatedFrame → VideoSender → H.264 → MediaMTX/HM30
PX4 /dev/ttyS1 → Px4Link → kFlightState → GroundStationLink → /dev/ttyS6 → 地面站
地面站目标 UPDATE/ACK：MAVLink2 V2_EXTENSION message_type 65010/65011，
  健康 65012、任务状态 65013、分配 65014/65015、围栏 65018/65019/65022、人工指令 65020/65021
```

## 已确认硬件与软件

| 项目 | 当前方案 |
|---|---|
| 算力板 | Orange Pi，RK3588，Ubuntu |
| 飞控 | Pixhawk 2.4.8，PX4 1.17.0 |
| 算力板与飞控 | `/dev/ttyS1` 串口 MAVLink |
| 地面站 | 自研，HM30 电台，`/dev/ttyS6` |
| 摄像头 | USB 双目 SBS MJPG（UVC）；左目用于 YOLO/图传，右目用于稀疏 Census 测距（观测） |
| 视觉算法 | YOLOv26 RKNN，生产输入 384×640 |
| 测距 | 双目稀疏 Census v2（观测）；室外目标 <8 m 可用，卷尺级精度待验收 |
| 导航 | PX4 融合 GPS/IMU/磁力计/气压计；算力板无独立 GPS |
| Home/锚点 | 目标估计以 EKF 锚点（`GPS_GLOBAL_ORIGIN` #49）为原点；返航使用 PX4 Home |
| 捕网枪 | PX4 MAIN5，Output Function=`Peripheral via Actuator Set 1`；机载 `net_channel=1` |
| 供电 | 香橙派 5V/4A 与 PX4 共用动力电池；电量统一读 PX4 电池状态 |

## V1 能力边界

- 地面站目标：编号、经纬度、高度、速度、航向、精度、时间戳、有效期；
- 未稳定识别时按目标位置做 GPS 位置引导；视觉稳定后切换速度/方向控制；
- 视觉短暂丢失可由追踪器有限 Coast 预测，完整丢失策略保留为可替换接口；
- 双目深度无效时必须显式降级，不能伪造距离；
- V1 遇障只减速/刹停/悬停，不承诺绕行（S8 暂缓）；
- V1 单发拦截、不判命中，结束后默认返航；不自动执行第二次任务；
- 正常返航不用 PX4 自动 RTL；算力板/程序/串口完全失效时由 PX4 自身失联保护兜底；
- 遥控器人工接管优先。

## 目录结构与边界

```text
drone_test/
├── CMakeLists.txt
├── main.cpp                 # 唯一正式入口：配置/日志/信号 + DroneApplication
├── README.md                # 项目说明（本文件）
├── AGENTS.md                # 开发与 AI 协作规则
├── docs/                    # 当前维护文档（唯一入口 docs/README.md）
├── include/                 # 正式头文件（与 src/ 镜像）
│   ├── application/         # drone_application.h（组件装配根）
│   ├── common/              # topic.h, types.h, logger.h, latency_statistics.h
│   ├── video/               # RTSP/UVC 接收、解码、帧池、SBS 拆分、RGA 转存、叠加
│   ├── video_transmission/  # 编码 + 图传
│   ├── perception/          # YOLO/RKNN、双目测距、WGS84→NED、目标估计、视觉稳定性与追踪器
│   ├── communication/       # serial_port.h, mavlink_handler.h, px4_link.h, ground_station_link.h
│   ├── control/             # flight_controller.h, tracking_control_law.h, 接近/返航速度律等
│   ├── state_machine/       # mission_state_machine.h（S0~S16）、EstimatorGuard 等
│   ├── health/              # health_manager.h
│   └── config/              # config.h（AppConfig 解析与校验）
├── src/                     # 与 include/ 对应的 .cpp 实现
├── tests/                   # Google Test，目录与 src/ 对应
├── config/                  # JSON 配置 + 相机标定/立体校正矩阵
├── tools/                   # SITL 验收装置、冒烟/探针、标定、Web 地面站、证据目录
├── models/                  # RKNN 模型（生产文件名见 config.json）
├── third_party/             # spdlog / mavlink / nlohmann / rknn 头文件
├── oc_sort_pc/              # 独立 PC 端 OC-SORT 离线测试子工程（不接入主应用，核心已拷贝移植至主工程）
├── target_tracker/          # 独立多目标追踪库（已冻结存档，不接入主应用）
├── visual_track_control/    # 独立视觉控制律库（已冻结存档，核心律已移植主工程）
├── stereo_depth/            # 独立双目深度子工程（不接入）
├── yolo_pt/                 # 模型训练与 pt→RKNN 导出（本地工作区，不入库）
├── videoPart/               # 视频/RKNN 历史验证原型（不进正式装配）
└── deploy/ logs/            # 部署文件 / 运行时日志（logs 不入库）
```

## 构建、测试与工具

开发机唯一构建环境：Windows + WSL2 **Ubuntu 24.04**（不使用 Ubuntu 20.04）；运行目标为香橙派 RK3588（Ubuntu ARM64，需 `ffmpeg-rockchip`、`librknnrt`、`librga`）。

```bash
# 主工程构建与全量验证
cmake -S . -B build
cmake --build build -j$(nproc)
ctest --test-dir build -j$(nproc) --output-on-failure  # 最新基线见 docs/README.md
python3 tools/check_docs.py                            # 文档基线/链接检查
python3 tools/check_rules.py                           # 仓库硬规则（配置红线/模块边界/LF/证据目录/文档）
./build/drone_control                                  # 生成 logs/0001_xxx.log
./build/drone_control --config /路径/config.json

# 日常分层提速与质量体检（WSL2 Ubuntu 24.04）
./tools/verify.sh --changed            # 按 git 改动自动推导受影响模块并并行测试
./tools/verify.sh --fast               # 仅跑 fast 分层测试（含 PBT，约 8s）
./tools/verify.sh --pbt                # 仅跑基于安全不变量的随机状态测试（约 0.7s）
./tools/verify.sh --module state_machine
./tools/verify.sh --asan pbt,state_machine,control
./tools/verify.sh --tsan common,communication,health
./tools/verify.sh --coverage pbt       # 输出 gcov 行覆盖率与分支命中明细

# 运行单个测试（二选一）
ctest --test-dir build -R <测试名> --output-on-failure
./build/<test_executable> --gtest_filter='Suite.Case'

# 切换 RKNN / RGA 后端（ARM64 默认 ON，x86_64 默认 OFF；CMakeCache 需 -U 清除）
cmake -S . -B build -U DRONE_HAVE_RKNN -DDRONE_HAVE_RKNN=ON
cmake -S . -B build -U DRONE_HAVE_RGA_DMA -DDRONE_HAVE_RGA_DMA=ON

# 独立子库（与主工程解耦，单独构建）
cmake -S target_tracker -B target_tracker/build && cmake --build target_tracker/build
ctest --test-dir target_tracker/build --output-on-failure
cmake -S visual_track_control -B build_vtc -DBUILD_TESTING=OFF && cmake --build build_vtc

# Web 开发版地面站（Vue3 + Node，tools/web平台/）
cd tools/web平台 && npm run dev
```

常用验证与诊断工具：

- [`tools/sitl/sitl_harness.sh`](tools/sitl/sitl_harness.md)：SITL 验收装置（PX4 SITL + PTY 桥 + GCS 心跳 + 生产程序，子命令 `stack`/`app`/`smoke`/`webgcs`/`stop`/`status`）
- [`px4_link_smoke`](tools/probes/px4_link_smoke.md)：PX4 串口冒烟 / SITL 分级测试（G4 拆桨台架 `--bench-stage4-controller --bench-ack-props-off`）
- `video_latency_probe`：视频链路延迟探针（文档见 [`tools/probes/video_latency_probe.md`](tools/probes/video_latency_probe.md)）
- `tools/analysis/visual_log_report.py`：视觉与控制律遥测 CSV（`*_visual.csv`）离线分析脚本
- `tools/analysis/safety_trace_checker.py`：SITL/实飞日志与 `*_visual.csv` 时序安全不变量自动验收器（含 `--selftest`）
- [`tools/README.md`](tools/README.md)：完整工具索引（`probes/`、`sitl/`、`gcs/`、`analysis/`、`evidence/`、`camera_calibration/`）

## 文档入口

统一入口见 [`docs/README.md`](docs/README.md)，日常维护最常用的文档：

- [`docs/合作开发规范.md`](docs/合作开发规范.md)：分工、分支、任务卡、PR、审核、验证、冲突与合并规则
- [`docs/运行模式与模块状态定义.md`](docs/运行模式与模块状态定义.md)：`enable_control` 与六种模块状态定义
- [`docs/项目总览与数据流.md`](docs/项目总览与数据流.md)：模块状态、数据流、线程、Topic 总表
- [`docs/模块索引.md`](docs/模块索引.md)：按类名/Topic/配置/测试定位代码
- [`docs/数据接口文档.md`](docs/数据接口文档.md)：消息字段、Topic、接口契约
- [`docs/故障排查手册.md`](docs/故障排查手册.md)：按现象定位故障
- [`docs/新增设备接入指南.md`](docs/新增设备接入指南.md)：替换/新增硬件步骤
- [`docs/部署与打包.md`](docs/部署与打包.md)：香橙派部署、依赖与自检
- [`docs/开发进度.md`](docs/开发进度.md)：当前状态、门禁与最近变更
- [`docs/物理追踪思路.md`](docs/物理追踪思路.md)：视觉跟踪控制律规格与参数/节拍
- [`docs/硬件资料/README.md`](docs/硬件资料/README.md)：硬件厂商 PDF 索引（PDF 本地保留不入库）
