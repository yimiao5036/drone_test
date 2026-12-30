# AGENTS.md

本文件只规定在本仓库开发与 AI 协作时**必须遵守的规则、红线与工作流**。
项目概述、硬件配置、系统架构、目录结构与构建命令统一见 [`README.md`](README.md)；文档导航与更新矩阵见 [`docs/README.md`](docs/README.md)。

## 1. 开发与验证环境规则（强制）

- **唯一本地构建环境**：Windows 主机上的 WSL2 **Ubuntu 24.04**。所有本地编译、单元测试和提交前检查一律在 Ubuntu 24.04 中执行。
- **禁止使用 Ubuntu 20.04**：WSL2 中的 Ubuntu 20.04 不用于本项目构建，避免工具链与依赖不一致。
- **提交前必检**：代码改动提交前必须在 WSL2 Ubuntu 24.04 中编译通过、全量 `ctest --test-dir build --output-on-failure` 通过，并运行 `python3 tools/check_docs.py`（当前基线见 `docs/README.md`）与 `python3 tools/check_rules.py`（仓库硬规则自动检查）。
- **板端验证**：最终部署与硬件相关验证在香橙派 RK3588（ARM64 / Ubuntu）上执行。

## 2. 架构与安全红线（强制）

- **装配与业务隔离**：`main.cpp` 与 `DroneApplication` 只做配置解析、组件创建、Topic 绑定与生命周期管理；**禁止把业务算法写进 `main.cpp` 或 `DroneApplication`**。
- **禁止按 `enable_control` 分支**：功能代码不得直接读取或按 `enable_control` 分支，只按可观测能力判断（如命令接口是否注入、快照是否有效）。运行模式与模块状态定义以 [`docs/运行模式与模块状态定义.md`](docs/运行模式与模块状态定义.md) 为唯一事实来源。
- **尊重模块状态边界**：改动前必须确认目标模块当前状态（正式 / 观测 / 预留 / Stub / 独立 / 阻塞），不得把规划能力当成已实现；`TargetEstimator`、`VisualTargetMonitor`、`StereoRanger` 属于观测模块，不直接输出控制，也不得直接接入控制器；已删除的历史视觉跟踪观测模块不得以文件、构建目标、测试或引用形式重新引入（含无消费者的观测控制意图 Topic）。
- **飞行与发射安全红线**：
  - 未经维护者明确确认，不得在仓库默认配置中开启 `interception.enabled` 或 `actuator.gcs_fire_enabled`；
  - 严禁上层主动发 `DO_SET_MODE(HOLD)` 干预 PX4 底层估计器保护（估计器重置与故障保护交由 PX4 原生处理，上层仅做纯观测、旧基准防残留与被动跟随），严禁在 S13b 机载侧主动发送 `MAV_CMD_COMPONENT_ARM_DISARM(400)` 上锁；
  - 硬件/拆桨台架命令（如 `px4_link_smoke --bench-stage4-controller`）严禁在装桨状态下执行。
- **目录与子工程边界**：`oc_sort_pc/`、`target_tracker/`、`visual_track_control/`、`stereo_depth/`、`videoPart/`、`yolo_pt/` 均不接入主应用 `DroneApplication`，保持各自独立边界。
- **自动强制**：默认配置安全红线（`interception.enabled=false`、`actuator.gcs_fire_enabled=false`）、禁止生产代码 `400` DISARM（仅精确放行 `takeoff_supervisor` 地面中止点，起飞 ARM 除外）与主动 `DO_SET_MODE(HOLD 4/3)`、禁止按 `enable_control` 分支、观测模块边界、禁止已删除观测模块重现，均由 `python3 tools/check_rules.py` 静态检查；规则→脚本/测试对照见 [`docs/合作开发规范.md`](docs/合作开发规范.md) §12。

## 3. 语言、命名与信息核实规则

- **统一中文**：项目沟通、代码注释、提交说明及文档正文统一使用中文；代码标识符（类名、函数名、变量名）、命令行、第三方库名保留原文（如 `Topic`、`cmake`、`spdlog`）。
- **文件命名**：`README.md`、`AGENTS.md`、`CMakeLists.txt` 等工具约定或配置文件保留规定名称；其余新建文档使用中文文件名。
- **不得猜测未确认的信息**：先核查源码、配置和 git 历史；仓库无依据时查阅官方文档或可靠来源并记录链接。无法联网、来源冲突或涉及产品/安全取舍时，先询问维护者确认后再执行。

## 4. 代码与工程规范

### 代码组织
- 头文件放在 `include/` 对应子目录，源文件放在 `src/` 对应子目录，保持镜像结构；
- 跨模块公共消息类型与 Topic 名称常量统一放在 `include/common/types.h`；
- 跨线程传递的数据必须带时间戳、序号、有效期和来源健康状态；图像经内存池零拷贝传递，队列有界、优先最新帧；
- 串口通信统一使用 `communication/serial_port.h`；MAVLink 编解码统一使用 `communication/mavlink_handler.h`；FFmpeg 通过 PIMPL 隔离，不泄漏到公开头文件；
- **头文件保护**：新头文件一律使用 `#pragma once`；已有沿用 include guard 的头文件（如 `topic.h`、`logger.h`、`video_frame.h`）保持原样不改动；
- **行尾统一为 LF**（由根 `.gitattributes` 强制 `text=auto eol=lf`）：禁止用 Windows 编辑器批量改写为 CRLF；`third_party/` 必须保持上游原始行尾不变。判断文件是否有真实改动以 `git diff` 为准；非 `third_party/` 文本文件的 LF 由 `tools/check_rules.py` 检查。

### 命名规范
- 类名：大驼峰（`SerialPort`、`YoloDetector`）
- 函数名：大驼峰（`SendCommand()`、`GetStatus()`）
- 局部变量/字段：小写下划线（`target_position`、`is_armed`）
- 成员变量：尾部加下划线（`port_`、`running_`）
- 常量：`k` 前缀 + 大驼峰（`kMaxRetryCount`、`kDefaultBaudRate`）
- 文件名：小写下划线（`serial_port.h`、`yolo_detector.cpp`）
- 宏：全大写下划线（`MAVLINK_COMM_NUM_BUFFERS`）

### C++17 设计与错误处理
- 遵循 SOLID 原则，模块间通过抽象接口解耦，减少直接依赖；
- 一律使用 RAII 管理资源，杜绝裸指针所有权；
- 构造函数和初始化错误抛异常交由上层处置；运行时错误使用 `std::optional` 或错误码，避免异常影响实时性；线程内错误记日志并通过消息队列交控制线程统一决策；
- 关键逻辑必须有清晰的中文注释；
- 编写新能力前先调研成熟库（考量 license、ARM64 交叉编译、依赖复杂度、社区活跃度），自研模块需独立封装并暴露抽象接口。

### 日志纪律（硬约束）
- **宁可少打，不可刷屏**：只打关键路径日志（模块生命周期、状态变化、错误），高频热路径（每帧/每条消息）禁止打日志；
- **异常日志必须节流**：采用第 1 次与每满 100 次打印（`ShouldLogThrottled` 模式），日志携带累计计数与关键上下文（容量、对象标识等）；
- **等级分层**：`INFO` = 生命周期与状态变化；`WARN` = 可恢复异常降级（丢帧、队列满）；`ERROR` = 逻辑缺陷与参数错误；
- 同一异常只在最合适的一层记录一次，调用链上不重复打印。

### 线程安全约定
- 线程内部状态默认线程独占、不共享；
- 跨线程通信统一走线程安全队列/`Topic<T>`；内存池为多生产者单消费者无锁同步模型；
- 共享状态使用 `std::atomic` 或读写锁保护，锁粒度尽量小，持锁期间不做耗时操作。

### 测试规范
- 各模块独立可测，硬件与外部依赖通过抽象接口注入并用 mock 替代；
- 使用 Google Test，测试文件放 `tests/` 下并与 `src/` 目录结构对应。

## 5. 文档维护规范

- **唯一文档入口**：项目文档统一放在 `docs/` 下维护，[`docs/README.md`](docs/README.md) 是唯一入口；**不在 `include/` 或 `src/` 下为每个源码文件维护同级 `.md`**，代码级契约直接写在头文件注释与 `docs/数据接口文档.md` 中。
- **单一事实来源**：同一状态/基线只在一处维护，其他文档引用而不重复抄写（当前状态看 `docs/开发进度.md`，跨端协议看 `docs/地面站目标位置与时间同步协议.md`）。
- **同步与校验**：改动代码前查 `docs/README.md` §4 更新矩阵，改动后按性质同步受影响文档；测试数量变化时只需更新 `docs/README.md` 的「当前基线」并同步 `docs/开发进度.md`「当前验证基线」。
- **提交前运行**：
  ```bash
  python3 tools/check_docs.py
  python3 tools/check_rules.py
  python3 tools/check_docs.py --changed
  ```
- **文档增删规则**：不再设置 `docs/archive/` 或 `docs/开发历史.md`；纯历史、重复、已下线功能或无现行契约价值的内容直接删除并清理引用；现行跨端契约（如 `docs/地面站目标位置与时间同步协议.md`）必须保留；当前文档不得保留指向不存在路径的断链（`tools/check_docs.py` 校验）。
- **规则自动强制**：`docs/合作开发规范.md` §12 给出“规则 → 实现脚本/测试 → 运行方式”的对照表；新增或修改强制规则必须同步实现与对照表，禁止只写文档不落检查。

## 6. Git 与 AI 协作规则

- 团队分工、分支模型、任务卡、PR 模板、审核、冲突处理、验证分级与交接流程见 [`docs/合作开发规范.md`](docs/合作开发规范.md)；所有开发者与 AI 在开发前必须同时遵守该规范，但本文件的安全红线与强制验证要求优先。
- 提交前确保 WSL2 编译通过、测试全绿、文档检查（`check_docs.py`）与规则检查（`check_rules.py`）通过；
- 提交信息使用简明中文，准确描述本次改动内容；
- **所有改动（包括文档与小修）必须先建分支，禁止在 `main` 上直接修改或提交；验证通过后合并到 `main`。** 普通改动不要求 PR 或他人审批，飞行安全改动按规范需第二人确认；
- 修改代码或文档前先全局搜索相关引用，确保所有关联文件同步更新、无遗漏；
- 遇到不确定的问题时不得猜测，必须先向用户确认再执行；回答应逻辑清晰、给出完整关键信息，不因简短省略重要细节。
