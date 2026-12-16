# 工具目录索引（`tools/`）

> 本文件汇总 `tools/` 下所有保留的工具脚本、C++ 探针、标定工具与验收证据，方便按场景快速定位。
> 文档总入口见 [`docs/README.md`](../docs/README.md)；项目总览见 [`README.md`](../README.md)。

## 1. 仓库维护与提交前检查

| 工具 | 运行环境 | 用途 | 常用命令 |
|---|---|---|---|
| [`check_docs.py`](check_docs.py) | WSL2 / Python 3 | 检查测试基线数字、Markdown 相对链接与改动文档提示（提交前必跑） | `python3 tools/check_docs.py` / `--changed` |

## 2. C++ 探针与基准（由根 `CMakeLists.txt` 编译）

| 源码 | 配套文档 | 运行环境 | 用途 |
|---|---|---|---|
| [`px4_link_smoke.cpp`](px4_link_smoke.cpp) | [`px4_link_smoke.md`](px4_link_smoke.md)、[`PX4_SITL分级测试.md`](PX4_SITL分级测试.md) | WSL2 / 香橙派 | PX4 串口冒烟、SITL 分级验收（G1~G3、返航、围栏、估计器保护）与 G4 拆桨台架（`--selftest` 纳入 `ctest`；**拆桨台架命令严禁装桨执行**） |
| [`video_latency_probe.cpp`](video_latency_probe.cpp) | [`video_latency_probe.md`](video_latency_probe.md)、[`NPU性能分析探针使用方法.md`](NPU性能分析探针使用方法.md) | 香橙派 RK3588 | 复用正式装配测试视频链路与 RKNN NPU 逐阶段/逐层耗时（P50/P95/P99） |
| [`stereo_ranger_bench.cpp`](stereo_ranger_bench.cpp) | [`双目测距性能基准使用方法.md`](双目测距性能基准使用方法.md) | WSL2 / 香橙派 | 双目稀疏 Census 测距核心性能基准（手动运行，不注册 `ctest`） |

## 3. SITL 验收装置与协议测试脚本

| 工具 | 配套文档 | 运行环境 | 用途 |
|---|---|---|---|
| [`sitl_harness.sh`](sitl_harness.sh) | [`sitl_harness.md`](sitl_harness.md) | WSL2 Ubuntu 24.04 | 一键起停 PX4 SITL + PTY 桥 + GCS 心跳 + `drone_control`（子命令：`stack` / `app` / `smoke` / `stop` / `status`） |
| [`sitl_gcs.py`](sitl_gcs.py) | [`sitl_harness.md`](sitl_harness.md) | WSL2 | SITL 地面站心跳（255/190）与 `HOME_POSITION` 读取 |
| [`sitl_pty_bridge.py`](sitl_pty_bridge.py) | [`sitl_harness.md`](sitl_harness.md) | WSL2 | 双 PTY 桥，连接 `/tmp/gcs_app`（机载程序）与 `/tmp/gcs_test`（测试脚本） |
| [`sitl_web_gcs.py`](sitl_web_gcs.py) | [`sitl_harness.md`](sitl_harness.md) | WSL2 | 将 `/tmp/gcs_test` 桥接到 TCP（默认 5761），供 Windows 侧 Web 地面站接入 SITL |
| [`sitl_restart.sh`](sitl_restart.sh) | [`sitl_harness.md`](sitl_harness.md) | WSL2 | 兼容包装脚本，直接转调 `sitl_harness.sh stack`（保留以兼容旧证据复现步骤） |
| [`assignment_sitl.py`](assignment_sitl.py) | [`sitl_harness.md`](sitl_harness.md) | WSL2 | 65014/65015 多机任务分配与自动起飞 SITL/台架验收脚本 |
| [`net_fire_tester.py`](net_fire_tester.py) | [`../docs/PX4实链验证清单.md`](../docs/PX4实链验证清单.md) | WSL2 | 65016/65017 捕网直控发射与幂等/门禁测试（**带桨严禁执行**） |
| [`ground_station_target_update_tester.py`](ground_station_target_update_tester.py) | [`地面站目标发送测试工具.md`](地面站目标发送测试工具.md) | WSL2 / Python 3 | 65010/65011 目标位置 UPDATE/ACK 实机测试工具 |
| [`ground_station_time_sync_responder.py`](ground_station_time_sync_responder.py) | [`地面站时间同步响应工具.md`](地面站时间同步响应工具.md) | WSL2 / Python 3 | MAVLink `TIMESYNC` 实机响应与 RTT/offset/jitter 测量工具 |

## 4. 离线日志与整定分析（纯 Python stdlib）

| 工具 | 配套文档 | 用途 |
|---|---|---|
| [`visual_log_report.py`](visual_log_report.py) | — | 视觉与控制律遥测 CSV（`logs/*_visual.csv`）离线分析 |
| [`tune_report.py`](tune_report.py) | [`tune_report.md`](tune_report.md) | 读取 `px4_link_smoke --sitl-stage4-tune` CSV，输出三通道整定 PASS/FAIL 表 |
| [`feedforward_report.py`](feedforward_report.py) | [`feedforward_report.md`](feedforward_report.md) | 读取 `px4_link_smoke --sitl-stage4-feedforward` CSV，统计前馈 A/B 稳态滞后 |

## 5. 相机标定与硬件探测

| 路径 | 运行环境 | 用途 |
|---|---|---|
| [`camera_calibration/`](camera_calibration/相机标定工具.md) | Windows（OpenCV + NumPy） | 双目 ChArUco 标定板生成、采集、离线标定、校正矩阵导出与合成冒烟（采集图片 `captures/` 不入库） |
| [`stereo_camera_probe.sh`](stereo_camera_probe.sh) | 香橙派 RK3588 | 双目 UVC 采集节点、格式/帧率、时间戳与抓帧硬件探测脚本 |

## 6. 验收证据目录

- [`sitl_evidence/`](sitl_evidence/)：SITL 分主题验收证据（任务分配、围栏/指令、G5 准备、估计器保护等）
- [`feedforward_evidence/`](feedforward_evidence/)：速度前馈 A/B 对比 CSV
- [`return_evidence/`](return_evidence/)：返航段 SITL 验收 CSV 与日志
- [`tune_evidence/`](tune_evidence/)：控制律整定 CSV

> 说明：建议新增证据默认入库 `README.md` 与关键 `.csv`，大体积原始 `.log` 由根 `.gitignore` 的 `*.log` 规则本地留存，避免仓库膨胀。

## 7. 本地未入库目录（已配置 `.gitignore`）

- `tools/web平台/`：开发版 Web 地面站（Vue3 + Node，独立维护，父仓库不跟踪）。
- `tools/camera_test_ok/`：双目测距 Python 参考实现（含 `stereo_core.py`），供 `tests/perception/gen_stereo_golden.py` 重生成单测黄金值，**请勿删除**。
