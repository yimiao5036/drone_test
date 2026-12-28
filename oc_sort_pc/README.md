# oc_sort_pc：PC 端 OC-SORT 离线测试子工程

本目录把 `oc_sort_probe/scripts` 中的 Python 测试链路移植为 C++17，保持与主工程一致的
命名、目录和构建习惯。它是一个**独立子工程**，不接入 `DroneApplication`，也不修改主工程
的飞行控制、视觉跟踪或配置。

本子工程**不实现 YOLO 推理**。检测输入直接使用主工程 YOLO 的 C++ 数据契约
`drone::common::VisualTargetObservation`；离线视频测试时由检测 CSV 还原成同一数据契约。
因此后续接入主工程的 YOLO C++ 实现时，不需要再改 OC-SORT、状态机或可视化代码。

## 1. 与主工程 YOLO 的接轨方式

数据流：

```text
YoloDetector::ObservationOutput()（主工程 C++，每推理帧一条）
        │  drone::common::VisualTargetObservation
        ▼
oc_sort_pc::AdaptYoloObservation()      // 类别过滤、置信度下限、图像边界 clamp、排序
        ▼
oc_sort_pc::OcSort                      // BYTE + OCR + OCM + 7 维卡尔曼（含 ORU）
        ▼
oc_sort_pc::LockStateMachine            // SEARCHING / LOCKED / COASTING 单目标锁定
        ▼
oc_sort_pc::FrameResult
```

直接使用的主工程类型定义在 [`include/common/types.h`](../include/common/types.h)：

- `VisualDetectionBox`：`class_id`、`confidence`、`x1/y1/x2/y2`
- `VisualTargetObservation`：`frame_sequence`、`detected`、`frame_width/frame_height`、
  `inference_time_ms`、`detections`

在线接入示意（省略主工程 Topic 订阅的具体写法）：

```cpp
#include "ocsort_pc/tracking_session.h"

ocsort_pc::TrackingSessionConfig config;
config.adapter.target_class_id = 0;
config.adapter.conf_threshold = 0.10;  // 与上游 YOLO conf 保持一致
config.ocsort.det_thresh = 0.45;
config.ocsort.iou_threshold = 0.20;
config.ocsort.max_age = 45;
config.ocsort.min_hits = 3;
config.ocsort.delta_t = 3;
config.ocsort.inertia = 0.15;
config.ocsort.use_byte = true;
config.ocsort.low_det_thresh = 0.10;
config.lock.max_lost_frames = 15;
config.lock.trail_length = 30;

ocsort_pc::OcSortSession session(config);
// observation 来自 YoloDetector::ObservationOutput() 的订阅回调。
ocsort_pc::FrameResult result = session.Process(observation);
```

`OcSortSession::Process()` 每帧都会调用 `OcSort::Update()`；无检测时传入空检测数组，
不会跳过跟踪更新。`observation.inference_time_ms > 0` 时，状态面板和汇总会显示 YOLO 耗时。
离线 CSV 没有推理耗时，面板显示 `YOLO: --`，汇总中 `available_frames = 0`。

### 主工程 YOLO 配置要求

主工程 `include/perception/yolo_detector.h` 的 `conf_threshold` 默认值自 2026-12-28 起
已由 `0.25f` 对齐为 `0.10f`，而本测试链路要求上游保留低分框，接入时仍建议显式覆盖：

```cpp
drone::perception::YoloDetectorConfig yolo_config;
yolo_config.conf_threshold = 0.10f;  // 必须放宽到 0.10
yolo_config.nms_threshold = 0.45f;   // NMS IoU
```

否则低于上游 `conf_threshold`（旧默认 0.25，现默认 0.10）的框不会出现在
`VisualTargetObservation::detections` 中，BYTE 的
低分续命区间 `[0.10, 0.45)` 无法发挥作用。本子工程的适配层会再次按 `target_class_id`
和 `conf_threshold` 过滤，并做图像边界 clamp；这不会替代上游放宽 YOLO 阈值。

本子工程不依赖主工程 YOLO 的运行后端（RKNN/ONNX 等）。主工程当前 C++ YoloDetector
默认面向 RKNN 平台后端；本次 PC 端离线演示用检测 CSV 构造相同的观测对象，不重复实现
YOLO 推理。在线接入只需把观测对象交给 `OcSortSession::Process()`，数据契约完全一致。

## 2. 离线 CSV 输入

CSV 首行为表头，列固定为：

```text
frame,x1,y1,x2,y2,conf,cls_id
```

- `frame` 为 **0 起始**的视频帧号。
- 每行一个检测框；无检测的帧不产生行，回放时按帧补空 `VisualTargetObservation`。
- 至少需要 6 列，缺少 `cls_id` 时按 0 处理；退化框会被跳过。
- 当前两段视频的检测 CSV 已存在：
  - `oc_sort_probe/out/real2_conf010_byte/detections.csv`（413 行 / 495 帧）
  - `oc_sort_probe/out/real1_conf010_byte/detections.csv`（2255 行 / 1572 帧）

这些 CSV 必须由 `conf = 0.10`、`iou = 0.45` 的 YOLO 推理生成。重新生成示例
（Windows PowerShell，仓库根目录）：

```powershell
& 'D:\program file\conda\envs\pytorch\python.exe' oc_sort_probe\scripts\infer_video.py `
    --video asset\2.mp4 --model asset\v8-best.pt `
    --out oc_sort_probe\out\real2_conf010_byte --conf 0.10 --iou 0.45
```

如果 CSV 是用 0.25 等较高阈值生成的，C++ 工具仍然可以跑，但低分框已经不可恢复，
无法验证 BYTE 续命和 COASTING 找回效果。

## 3. 构建、单元测试与运行

### 3.1 环境

本次实际验证环境：

- WSL2 Ubuntu 22.04.5 LTS（内核 `6.6.114.1-microsoft-standard-WSL2`）
- g++ 11.4.0、CMake、pkg-config
- OpenCV 4.5.4（`core` / `imgproc` / `videoio` / `highgui`）
- GoogleTest
- WSLg 可用（`DISPLAY=:0`）

仓库规范要求的首选构建环境是 Ubuntu 24.04；本次按任务说明用现有的 22.04.5 完成验证，
该版本差异不影响本子工程的 C++17/OpenCV 功能验证。

核心库和单元测试不依赖 OpenCV；只有 `ocsort_pc` 可执行程序需要 OpenCV。
不依赖 `boxmot`、`filterpy`、`lap` 或 `spdlog`。

### 3.2 构建与测试

在仓库根目录执行：

```bash
cmake -S oc_sort_pc -B oc_sort_pc/build -DCMAKE_BUILD_TYPE=Release
cmake --build oc_sort_pc/build -j
ctest --test-dir oc_sort_pc/build --output-on-failure
```

当前基线：**20 / 20 项 GTest 通过**，覆盖：

- OC-SORT：空帧老化与删除、ID 从 1 开始及 Reset、BYTE 低分续命、
  `min_hits` 成熟度、ORU 跨缺失保 ID、IoU/GIoU/DIoU/CIoU/ct_dist 几何计算。
- 锁定状态机：按中心/面积选目标、锁定后忽略新 ID、COASTING 找回原 ID、
  超时重置/跳 ID 计数、尾迹长度。
- 主工程观测适配：类别/置信度过滤、clamp、排序、空检测回退单目标框。
- CSV 输入：按帧回放空帧、字段不足报错。
- 主工程 `VisualTargetObservation → OC-SORT → 锁定状态机` 端到端会话。
- 耗时/状态统计累积与空检测帧计数。

### 3.3 运行

默认配置直接使用 `asset/2.mp4` 与 `oc_sort_probe/out/real2_conf010_byte/detections.csv`，
相对路径以仓库根目录解析：

```bash
./oc_sort_pc/build/ocsort_pc --no-preview
```

输出：

- `oc_sort_pc/out/ocsort_result.mp4`
- `oc_sort_pc/out/summary.json`

处理另一段视频：

```bash
./oc_sort_pc/build/ocsort_pc \
    --video asset/1.mp4 \
    --detections oc_sort_probe/out/real1_conf010_byte/detections.csv \
    --output oc_sort_pc/out/ocsort_1.mp4 \
    --summary oc_sort_pc/out/summary_1.json \
    --no-preview
```

带预览窗口：

```bash
./oc_sort_pc/build/ocsort_pc \
    --video asset/2.mp4 \
    --detections oc_sort_probe/out/real2_conf010_byte/detections.csv
```

预览按键：

- `Space`：播放时暂停；暂停时单帧步进（也支持 `N`）。
- `P`：继续播放。
- `Q` / `Esc`：退出。
- 暂停横幅只叠加在预览画面上，不写入输出视频。
- 没有 `DISPLAY` / `WAYLAND_DISPLAY` 时自动关闭预览；也可显式 `--no-preview`。

常用选项（完整列表见 `--help`）：

| 选项 | 默认 | 说明 |
|---|---|---|
| `--video` | `asset/2.mp4` | 输入视频 |
| `--detections` | `oc_sort_probe/out/real2_conf010_byte/detections.csv` | 检测 CSV |
| `--output` | `oc_sort_pc/out/ocsort_result.mp4` | 输出视频 |
| `--summary` | `oc_sort_pc/out/summary.json` | 汇总 JSON |
| `--no-video` / `--no-summary` / `--no-save` | 保存 | 关闭对应输出 |
| `--det-thresh` | `0.45` | 高分门限 |
| `--iou-threshold` | `0.20` | OC-SORT 关联阈值 |
| `--max-age` | `45` | 最大失联保留帧数 |
| `--min-hits` | `3` | 成熟轨迹最小命中数 |
| `--delta-t` | `3` | OCM 回溯帧数 |
| `--inertia` | `0.15` | OCM 方向权重 |
| `--asso` | `iou` | `iou/giou/diou/ciou/ct_dist` |
| `--low-conf` | `0.10` | BYTE 低分下限 |
| `--no-byte` | 开启 | 关闭 BYTE 双阈值 |
| `--max-lost` | `15` | COASTING 最大等待帧数 |
| `--trail-length` | `30` | 尾迹长度 |
| `--lock-selection` | `center` | `center` 或 `area` |
| `--conf-threshold` | `0.10` | 适配层接收检测的最低分 |
| `--target-class` | `0` | 目标类别，`-1` 表示全部 |
| `--max-frames` | `0` | 仅处理前 N 帧，0 表示全部 |
| `--progress-every` | `100` | 每 N 帧打印进度，0 关闭 |
| `--hide-detections` / `--hide-unlocked` | 显示 | 关闭对应叠加 |

所有参数集中在
[`include/ocsort_pc/run_config.h`](include/ocsort_pc/run_config.h) 的
`PcTestConfig` 中。命令行只覆盖其中一部分，默认值即为任务给定值：

- YOLO 上游：`conf=0.10`、`NMS iou=0.45`、`target_class_id=0`
- OC-SORT：`det_thresh=0.45`、`iou_threshold=0.20`、`max_age=45`、
  `min_hits=3`、`delta_t=3`、`inertia=0.15`、`use_byte=true`、
  `low_det_thresh=0.10`
- 锁定状态机：`max_lost_frames=15`、`trail_length=30`、`selection=center`

YOLO 推理的 `conf` / NMS 并不由本工具设置或验证；上面的 `0.10` / `0.45` 是启动提示、
报告和 README 中记录的上游要求，主工程侧必须显式配置。

## 4. 画面与量化输出

### 4.1 叠加顺序和颜色

与 Python 参考脚本一致：

1. 高分 YOLO 检测框 `score >= det_thresh`：灰色细框。
2. 未锁定的 OC-SORT 输出轨迹：蓝色细框 + `id=N`。
3. 已锁定目标最近 `trail_length` 帧中心点尾迹：绿色折线。
4. `LOCKED`：锁定轨迹绿色粗框、中心点、`LOCK id=N` 标签。
5. `COASTING`：内部状态机的预测框用绿色虚线框，标 `COAST id=N lost=K`。
6. BYTE 低分检测框 `[low_det_thresh, det_thresh)`：黄色细框 + `score`；最后绘制，
   避免被粗轨迹框盖住。
7. 左上角半透明状态面板：帧号、检测数/轨迹数、状态、`locked_id`、
   `lost`、YOLO 耗时、OC-SORT 纯跟踪耗时、按键提示。

### 4.2 终端/JSON 汇总字段

终端报告和 `summary.json` 包含：

- 处理帧数、视频声明帧数、有检出帧数、目标类检测框总数
- `LOCKED / COASTING / SEARCHING` 帧数及占比
- 丢失重连次数、超时重置次数、重置后重新锁定次数、跳 ID 次数
- OC-SORT 单帧平均/最大耗时（只统计 `tracker.Update()`）
- YOLO 耗时（离线 CSV 回放时为不可用/`available_frames=0`）
- 本次总耗时（含视频读写和预览/暂停等待）

## 5. 实拍视频验证结果

使用与 Python 参考脚本相同的检测 CSV、默认参数和 `selection=center`，C++ 与 Python
的最终指标完全一致：

| 视频 | 总帧 | 有检出帧 | 检测框 | LOCKED | COASTING | SEARCHING | 丢失重连 | 超时重置 | 重置后锁定 | 跳 ID |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `asset/2.mp4` | 495 | 413 | 413 | 384 | 41 | 70 | 5 | 1 | 1 | 1 |
| `asset/1.mp4` | 1572 | 1505 | 2255 | 1359 | 141 | 72 | 5 | 8 | 8 | 8 |

C++ 实测 OC-SORT 纯跟踪耗时（本机 WSL，单次运行，仅作参考）：

| 视频 | 平均 | 最大 | 说明 |
|---|---:|---:|---|
| `asset/2.mp4` | 0.0112 ms | 0.0684 ms | 495 帧，输出视频 495 帧 / 1280x720 / 30fps |
| `asset/1.mp4` | 0.0138 ms | 0.0669 ms | 1572 帧 |

当前生成的产物：

- `oc_sort_pc/out/ocsort_result.mp4`、`oc_sort_pc/out/summary.json`：2.mp4 默认运行
- `oc_sort_pc/out/ocsort_1.mp4`、`oc_sort_pc/out/summary_1.json`：1.mp4 运行
- `oc_sort_pc/out/preview/frame_*.png`：2.mp4 抽取的 100/118/157/360 帧叠加检查图

Python 参考结果与逐帧 trace 保存在 `oc_sort_probe/out/python_reference_*.json`，
Python 端叠加画面在 `oc_sort_probe/out/python_yolo_ocsort/`。C++ 与 Python 的叠加
差异仅为：CSV 回放没有 YOLO 推理耗时，所以 C++ 面板中 `YOLO: --`；其余框、尾迹、
状态和计数均按同一口径绘制。

## 6. 目录结构

```text
oc_sort_pc/
├── CMakeLists.txt
├── README.md
├── include/ocsort_pc/
│   ├── detection_csv.h
│   ├── geometry.h
│   ├── hungarian.h
│   ├── kalman_filter7.h
│   ├── lock_state_machine.h
│   ├── ocsort.h
│   ├── report.h
│   ├── run_config.h
│   ├── run_metrics.h
│   ├── tracking_session.h
│   ├── visualizer.h
│   └── yolo_observation_adapter.h
├── src/
│   ├── detection_csv.cpp
│   ├── hungarian.cpp
│   ├── kalman_filter7.cpp
│   ├── lock_state_machine.cpp
│   ├── main.cpp
│   ├── ocsort.cpp
│   ├── report.cpp
│   ├── run_config.cpp
│   ├── run_metrics.cpp
│   ├── tracking_session.cpp
│   ├── visualizer.cpp
│   └── yolo_observation_adapter.cpp
└── tests/
    ├── detection_csv_test.cpp
    ├── lock_state_machine_test.cpp
    ├── ocsort_test.cpp
    ├── run_metrics_test.cpp
    ├── test_helpers.h
    ├── tracking_session_test.cpp
    └── yolo_observation_adapter_test.cpp
```

## 7. 算法对齐要点

OC-SORT 核心按 Python 参考脚本和官方 OC-SORT 语义移植，而非只保留 IoU 匹配：

- 7 维卡尔曼状态 `[cx, cy, s, r, vx, vy, vs]`，相同的 P/Q/R 初始化和 Joseph 更新。
- `KalmanFilter7` 的 ORU：轨迹缺失观测时 Freeze，重新获得观测时 Unfreeze，并按两次
  观测之间的虚拟轨迹回放 Predict/Update。
- BYTE：高分框新建轨迹并参与主匹配；低分框只用于已有轨迹续命，不能新建轨迹；
  高分/低分都由 `det_thresh` 和 `low_det_thresh` 控制。
- OCR：未匹配高分检测与未匹配轨迹的最近观测框再次关联。
- OCM：用 `delta_t` 回溯帧计算观测方向和速度方向一致性，`inertia` 参与方向代价。
- ID 从 1 开始；`Reset()` 同时重置跟踪器、ID 和锁定状态机。
- 空检测帧仍然推进跟踪器老化，不会跳过更新。

## 8. 已知边界

- 本子工程不做 YOLO 推理，也不写 YOLO 模型路径；`.pt`、`.onnx` 的推理由主工程 YOLO
  或上游 Python 推理脚本负责。
- 离线 CSV 无法提供 YOLO 推理耗时；实时接入时由 `VisualTargetObservation::inference_time_ms`
  提供。
- 本次 WSL 验证覆盖构建、20 项单测、两段视频离线回放、WSLg 预览窗口播放与抽帧检查；
  `Space`/`P`/`Q` 的按键注入没有自动化工具（WSL 未安装 xdotool），按键分支与 Python
  参考脚本保持同一逻辑。
- 本子工程未接入主工程 `DroneApplication`，也不修改主工程默认配置。
