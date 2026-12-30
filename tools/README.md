# 工具目录索引（`tools/`）

> 本文件汇总 `tools/` 下所有保留的工具脚本、C++ 探针、标定工具与验收证据，按使用场景分子目录组织。
> 文档总入口见 [`docs/README.md`](../docs/README.md)；项目总览见 [`README.md`](../README.md)。

## 目录总览

```text
tools/
├── README.md            # 本索引
├── check_docs.py        # 仓库文档基线与链接一致性检查（提交前必跑）
├── check_rules.py       # 仓库硬规则检查（配置红线/模块边界/LF/本地证据/文档一致性，提交前必跑）
├── verify.sh            # 分层/按改动精准测试、ASan/TSan 与 gcov 覆盖率一键入口
├── probes/              # C++ 探针/性能基准与板端硬件探测
├── sitl/                # PX4 SITL 验收装置与协议验收脚本
├── gcs/                 # 地面站实机通信测试工具（HM30/UDP）
├── analysis/            # 离线日志与控制律整定分析（纯 Python stdlib）
├── evidence/            # SITL / 整定 / 前馈 / 返航验收证据
├── camera_calibration/  # 双目 ChArUco 标定与校正矩阵导出工具
├── camera_test_ok/      # 本地未入库：双目测距 Python 参考实现（单测黄金值依赖，勿删）
└── web平台/              # 本地未入库：开发版 Web 地面站（独立 git 仓库）
```

## 1. 仓库维护与提交前检查

| 工具 | 运行环境 | 用途 | 常用命令 |
|---|---|---|---|
| [`check_docs.py`](check_docs.py) | WSL2 / Python 3 | 检查测试基线数字、Markdown 相对链接与改动文档提示（提交前必跑） | `python3 tools/check_docs.py` / `--changed` |
| [`check_rules.py`](check_rules.py) | WSL2 / Python 3（标准库） | 自动检查仓库硬规则：默认配置安全红线、禁止按 `enable_control` 分支、已删除观测模块不得重现、观测模块边界、非 `third_party/` 文本 LF 行尾、本地仿真证据目录不得入库、文档基线与链接（复用 `check_docs.py`）；可从任意 cwd 运行 | `python3 tools/check_rules.py` / `--list` / `--rule <id>` |
| [`verify.sh`](verify.sh) | WSL2 Ubuntu 24.04 | 按 git 改动精准测试、分层快测/PBT、全量并行门禁（含 `check_docs.py` + `check_rules.py`）、ASan+UBSan、TSan 与 gcov 行/分支覆盖率体检 | `./tools/verify.sh --changed` / `--fast` / `--pbt` / `--full` / `--asan` / `--tsan` / `--coverage` |

## 2. C++ 探针、基准与硬件探测（`probes/`）

> C++ 目标由根 [`CMakeLists.txt`](../CMakeLists.txt) 编译，输出二进制位于 `build/`。

| 源码 / 脚本 | 配套文档 | 运行环境 | 用途 |
|---|---|---|---|
| [`probes/px4_link_smoke.cpp`](probes/px4_link_smoke.cpp) | [`probes/px4_link_smoke.md`](probes/px4_link_smoke.md)、[`probes/PX4_SITL分级测试.md`](probes/PX4_SITL分级测试.md) | WSL2 / 香橙派 | PX4 串口冒烟、SITL 分级验收（G1~G3、返航、围栏、估计器保护）、`--tune-script track3d` 3D可见目标跟踪演示（方案A，仅演示）与 G4 拆桨台架（`--selftest` 纳入 `ctest`；**拆桨台架命令严禁装桨执行**） |
| [`probes/video_latency_probe.cpp`](probes/video_latency_probe.cpp) | [`probes/video_latency_probe.md`](probes/video_latency_probe.md)、[`probes/NPU性能分析探针使用方法.md`](probes/NPU性能分析探针使用方法.md) | 香橙派 RK3588 | 复用正式装配测试视频链路与 RKNN NPU 逐阶段/逐层耗时（P50/P95/P99） |
| [`probes/stereo_ranger_bench.cpp`](probes/stereo_ranger_bench.cpp) | [`probes/双目测距性能基准使用方法.md`](probes/双目测距性能基准使用方法.md) | WSL2 / 香橙派 | 双目稀疏 Census 测距核心性能基准（手动运行，不注册 `ctest`） |
| [`probes/stereo_camera_probe.sh`](probes/stereo_camera_probe.sh) | — | 香橙派 RK3588 | 双目 UVC 采集节点、格式/帧率、时间戳与抓帧硬件探测脚本 |

## 3. SITL 验收装置与协议验收脚本（`sitl/`）

| 工具 | 配套文档 | 运行环境 | 用途 |
|---|---|---|---|
| [`sitl/sitl_harness.sh`](sitl/sitl_harness.sh) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) | WSL2 Ubuntu 24.04 | 一键起停 PX4 SITL + PTY 桥 + GCS 心跳 + `drone_control`（子命令：`stack` / `app` / `smoke` / `webgcs` / `stop` / `status`） |
| [`sitl/sitl_gcs.py`](sitl/sitl_gcs.py) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) | WSL2 | SITL 地面站心跳（255/190）与 `HOME_POSITION` 读取 |
| [`sitl/sitl_pty_bridge.py`](sitl/sitl_pty_bridge.py) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) | WSL2 | 双 PTY 桥，连接 `/tmp/gcs_app`（机载程序）与 `/tmp/gcs_test`（测试脚本） |
| [`sitl/sitl_web_gcs.py`](sitl/sitl_web_gcs.py) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) | WSL2 | 将 `/tmp/gcs_test` 桥接到 TCP（默认 5761），供 Windows 侧 Web 地面站接入 SITL |
| [`sitl/sitl_restart.sh`](sitl/sitl_restart.sh) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) | WSL2 | 兼容包装脚本，直接转调 `sitl_harness.sh stack`（保留以兼容旧证据复现步骤） |
| [`sitl/assignment_sitl.py`](sitl/assignment_sitl.py) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) | WSL2 | 65014/65015 多机任务分配与自动起飞 SITL/台架验收脚本 |
| [`sitl/net_fire_tester.py`](sitl/net_fire_tester.py) | [`../docs/PX4实链验证清单.md`](../docs/PX4实链验证清单.md) | WSL2 | 65016/65017 捕网直控发射与幂等/门禁测试（**带桨严禁执行**） |
| [`sitl/sitl_track3d.sh`](sitl/sitl_track3d.sh) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) §4.3 | WSL2 Ubuntu 24.04 + WSLg | 一键 3D 近距三轴跟踪演示（仅仿真：**继承生产 `config.json`**，S5真实收口到约2m后S7按 `d_exp=2.0m` 闭环；目标近距 E±0.8m往返/N变速推进15.1m/Up1.0↔1.7m升降；红黄靶机+棋盘格/灯柱；真实PX4闭环；**结束自动关闭仿真/窗口**；`SITL_TRACK3D_KEEP_RUNNING=1` 才保留；`SITL_GUI=0` 仅控制回归） |
| [`sitl/track3d_target_bridge.py`](sitl/track3d_target_bridge.py) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) §4.3 | WSL2 + Gazebo Python 绑定 | 接收 `track3d` 目标真值 UDP（非阻塞排空到最新），在 Gazebo 生成/移动红黄靶机、8m棋盘格+彩色灯柱地面参照并做 GUI 俯视总览取景（只写 Gazebo，不发飞控） |
| [`sitl/track3d_capture.py`](sitl/track3d_capture.py) | [`sitl/sitl_harness.md`](sitl/sitl_harness.md) §4.3 | WSL2 + Gazebo GUI | 调内置 `/gui/screenshot`（ASCII暂存目录避免中文路径乱码）保存当前 3D 窗口 PNG |

## 4. 地面站实机通信测试工具（`gcs/`）

| 工具 | 配套文档 | 运行环境 | 用途 |
|---|---|---|---|
| [`gcs/ground_station_target_update_tester.py`](gcs/ground_station_target_update_tester.py) | [`gcs/地面站目标发送测试工具.md`](gcs/地面站目标发送测试工具.md) | WSL2 / Python 3 | 65010/65011 目标位置 UPDATE/ACK 实机测试工具 |
| [`gcs/ground_station_time_sync_responder.py`](gcs/ground_station_time_sync_responder.py) | [`gcs/地面站时间同步响应工具.md`](gcs/地面站时间同步响应工具.md) | WSL2 / Python 3 | MAVLink `TIMESYNC` 实机响应与 RTT/offset/jitter 测量工具 |

## 5. 离线日志与整定分析（`analysis/`；`track3d_report.py`、`track3d_pid_tune_plot.py` 用 matplotlib 绘图，其余为纯 Python stdlib）

| 工具 | 配套文档 | 用途 |
|---|---|---|
| [`analysis/visual_log_report.py`](analysis/visual_log_report.py) | — | 视觉与控制律遥测 CSV（`logs/*_visual.csv`）离线分析 |
| [`analysis/safety_trace_checker.py`](analysis/safety_trace_checker.py) | — | SITL/实飞主日志（`*.log`）与 `*_visual.csv` 时序安全不变量自动验收器（含裕度输出与 `--selftest`，纳入 `ctest`） |
| [`analysis/tune_report.py`](analysis/tune_report.py) | [`analysis/tune_report.md`](analysis/tune_report.md) | 读取 `px4_link_smoke --sitl-stage4-tune` CSV，输出三通道整定 PASS/FAIL 表 |
| [`analysis/feedforward_report.py`](analysis/feedforward_report.py) | [`analysis/feedforward_report.md`](analysis/feedforward_report.md) | 读取 `px4_link_smoke --sitl-stage4-feedforward` CSV，统计前馈 A/B 稳态滞后 |
| [`analysis/track3d_report.py`](analysis/track3d_report.py) | — | 读取 `--tune-script track3d` 生成的 CSV，画中文六联图（3D轨迹/前向距离环反馈与真实斜距/东西+航向/南北/高度/目标速度变化）；WSL matplotlib |
| [`analysis/track3d_pid_tune.py`](analysis/track3d_pid_tune.py) | — | 只读分析 `track3d` 整定 CSV：前向距离均值/std/极值、P/I/D贡献、±0.3/0.5m占比、指令与实际速度跟踪代价、沉降段指标 |
| [`analysis/track3d_pid_tune_plot.py`](analysis/track3d_pid_tune_plot.py) | — | 读取本地整定 `summary.json` 与各轮 CSV，生成中文四联对比图；WSL matplotlib；默认输入输出在 `.tmp/pid_tune/`，不入库 |

## 6. 相机标定（`camera_calibration/`）

| 路径 | 运行环境 | 用途 |
|---|---|---|
| [`camera_calibration/`](camera_calibration/相机标定工具.md) | Windows（OpenCV + NumPy） | 双目 ChArUco 标定板生成、采集、离线标定、校正矩阵导出与合成冒烟（采集图片 `captures/` 不入库） |

## 7. 验收证据目录（`evidence/`）

- [`evidence/sitl/`](evidence/sitl/)：SITL 分主题验收证据（任务分配、围栏/指令、G5 准备、估计器保护、3D可见目标跟踪演示等）
- [`evidence/feedforward/`](evidence/feedforward/)：速度前馈 A/B 对比 CSV
- [`evidence/return/`](evidence/return/)：返航段 SITL 验收 CSV 与日志
- [`evidence/tune/`](evidence/tune/)：控制律整定 CSV

> 说明：手工验收证据可按需入库 `README.md` 与关键 `.csv`，大体积原始 `.log` 由根 `.gitignore` 的 `*.log` 规则本地留存；**本地仿真图片/CSV 证据目录**（`tools/evidence/sitl/track3d_*/`、`tools/evidence/sitl/pid_tune_*/`、`tools/evidence/tracking_pid_trace_*/` 等）禁止纳入版本库，由 `.gitignore` 与 `tools/check_rules.py::tracked-local-artifacts` 双重约束。

## 8. 本地未入库目录（已配置 `.gitignore`）

- `tools/web平台/`：开发版 Web 地面站（Vue3 + Node，独立维护，父仓库不跟踪）。
- `tools/camera_test_ok/`：双目测距 Python 参考实现（含 `stereo_core.py`），供 `tests/perception/gen_stereo_golden.py` 重生成单测黄金值，**请勿删除**。
