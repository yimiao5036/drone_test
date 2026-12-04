# 健康管理部件实现文档

## 一、功能职责与边界

`IHealthManager` 是系统健康管理与故障汇总接口，当前负责把双目摄像头（现阶段仍使用单路适配器）、PX4、地面站、解码器、NPU/YOLO和图传等模块的运行状态，统一转换为可供状态机和地面站消费的`HealthStatus`快照。原激光雷达和独立电源项仅保留协议兼容，不作为当前产品健康源。

它解决的问题是：**系统当前是否仍具备执行某一阶段任务的条件，以及故障或数据超时发生在哪里**。它不是单个硬件驱动，也不是控制器，不直接修复故障或发送飞行命令。

### 1.1 负责的功能

- 注册需要监控的数据源及其最大允许数据年龄 `max_age_ms`；
- 接收各模块上报的最近数据到达时间；
- 按单调时钟判断数据是否新鲜，识别链路断开、设备异常和数据超时；
- 汇总链路健康位、设备健康位、数据新鲜度位、错误位、**已注册位（`enabled_bits`）**和算力板负载；
- 周期性发布 `common::HealthStatus`；
- 统计数据超时事件和内部错误次数，供状态机和诊断工具观察；
- 为状态机提供任务相关的安全门禁输入，例如“PX4遥测是否新鲜”“视频/NPU是否可用”。

### 1.2 不负责的功能

- 不打开或读取串口、摄像头、雷达等硬件；硬件通信由对应模块负责；
- 不替代 `Px4Link`、`GroundStationLink` 或 `VideoSender` 的连接状态维护；这些模块提供原始状态，HealthManager 负责统一汇总；
- 不执行重连、重启服务、切换飞行模式、ARM/DISARM、返航或降落；
- 不根据单次异常直接决定任务状态，状态转移由 `MissionStateMachine` 结合任务阶段和健康快照完成；
- 不直接发送 `Px4Setpoint` 或任何飞行控制命令；
- 不把健康位伪装成详细诊断数据。详细错误上下文仍应由产生错误的模块记录并按需提供。

## 二、接口与数据流

### 2.1 接口

```cpp
class IHealthManager {
public:
    virtual bool Start() = 0;
    virtual void Stop() = 0;
    virtual bool IsRunning() const = 0;

    virtual bool RegisterSource(const std::string& name,
                                uint64_t max_age_ms) = 0;
    virtual void ReportData(const std::string& name,
                            uint64_t receive_time_ms) = 0;
    virtual void ReportError(const std::string& name,
                             uint64_t error_time_ms) = 0;

    virtual common::Topic<common::HealthStatus>& Output() = 0;
    virtual uint64_t TimeoutEventCount() const = 0;
    virtual uint64_t ErrorCount() const = 0;
};
```

### 2.2 输入与输出

```text
CameraReceiver / VideoDecoder / YoloDetector / VideoSender
Px4Link / GroundStationLink / LaserRangeFinder / 电源监测
        │
        │ RegisterSource + ReportData + 模块错误/状态
        ▼
   IHealthManager
        │ 周期性汇总
        ▼
Topic<common::HealthStatus>
        ├── MissionStateMachine：任务安全门禁和降级判断
        └── GroundStationLink：后续健康状态回传
```

`HealthStatus` 当前包含：

| 字段 | 含义 |
|------|------|
| `link_health_bits` | 链路健康位：bit0双目摄像头、bit1 PX4、bit2地面站电台、bit3兼容预留、bit4图传 |
| `device_health_bits` | 设备健康位：bit0解码器、bit1 NPU/YOLO、bit2~3兼容预留 |
| `data_freshness_bits` | 数据新鲜度位，与链路位顺序一致；`0` 表示新鲜，`1` 表示超时 |
| `error_bits` | 活动错误位：bit0摄像头、bit1解码器、bit2YOLO、bit3PX4、bit4地面站、bit5图传、bit6~7兼容预留 |
| `enabled_bits` | **已注册位**（2026-11-18 增）：bit0~7 链路来源与 `link_health_bits` 同号、bit8~15 设备来源 = 8 + `device_health_bits` 位号；`1=该来源已注册`，**与健康无关**，见 §3.5 |
| `cpu_load_pct` | 算力板CPU总负载百分比；采样预热或读取失败时为NaN |
| `timeout_event_count` | 累计进入数据超时状态的事件次数；持续超时不重复累计 |

当前实现冻结位语义：健康位中 `1` 表示对应数据源已注册且数据新鲜，`0` 表示未注册或不可用；`data_freshness_bits` 中 `1` 表示对应链路数据超时，`0` 表示未超时。未注册的源不会被当作故障。**`enabled_bits` 与健康位正交**：它只表示"注册过"，不随数据新鲜度变化，用于把"没注册"从健康位 0 里区分出来（§3.5）。CPU负载由Linux `/proc/stat` 相邻累计值差分计算，表示所有逻辑核心的整机综合利用率；首个样本只用于预热，读取失败或差分非法时发布NaN，并由状态协议有效位通知地面站显示未知。Linux `top`进程行的`%CPU`通常以单个逻辑核心100%计，与本字段口径不同。现有摄像头、解码器、YOLO、PX4、地面站和图传模块已接入活动错误上报；bit6~7仅保留协议兼容，当前产品不再接入独立激光雷达和电源监测。

### 2.3 Topic 与生命周期

- 输出 Topic 类型：`common::Topic<common::HealthStatus>`；
- Topic 名称：`common::topics::kHealthStatus`；
- 所有数据源必须在 `Start()` 前完成注册和绑定；
- 停止时先停止产生数据的模块，再停止 HealthManager 消费/汇总线程；
- `Start()`、`Stop()` 必须幂等；
- HealthManager 不应因为单个数据源失效而阻塞其他数据源或阻止系统安全停机。

## 三、关键实现点

### 3.1 新鲜度判断

- 所有超时判断使用算力板单调时钟，不使用会回拨的墙上时间；
- `ReportData()` 只记录最近一次有效到达时间，不能把发送时间误当作接收时间；
- 启动后每个数据源获得`max(max_age_ms, startup_grace_ms)`首包宽限期；生产默认`startup_grace_ms=5000`，宽限结束仍无数据才置超时，避免视频硬解/NPU初始化期间误报全部源；
- `now - receive_time_ms > max_age_ms` 时置对应新鲜度超时；
- 时间戳为零、时间回拨或明显非法时按“不可信/超时”处理，并累计错误；
- 新鲜度评估时刻必须在取得数据源互斥锁后读取，避免上报线程写入较新时间戳后被旧检查时刻误判为超时；
- 超时事件应按“进入超时状态”计数，不能每个周期重复累计同一个持续超时事件。

### 3.2 活动错误上报与恢复

- `ReportError(name, error_time_ms)`在模块累计`ErrorCount()`增加时调用，置对应`error_bits`；
- 错误位表示当前活动错误，不表示本次进程历史上曾经发生过错误；
- 后续`ReportData()`收到严格晚于错误时间的有效数据时清除对应活动错误；
- 同一数据源错误持续期间重复上报只更新时间，不重复打印未节流日志；
- 各模块累计`ErrorCount()`继续承担历史统计，不能用`ErrorCount()>0`永久置位。

### 3.3 健康汇总与任务决策解耦

HealthManager 只发布事实快照，例如 PX4 数据已超时、YOLO 最近没有有效结果或地面站已断联；它不直接把这些事实转换为 `RETURN_HOME`、`LANDING` 等任务状态。状态机需要结合当前任务阶段决定严重程度：例如 GPS 接近阶段的视频故障可能只是降级，而视觉跟踪阶段的视频故障可能必须退出视觉控制。

### 3.4 数据源命名

正式实现应集中定义数据源名称和位映射，避免各调用方散落字符串。建议至少覆盖：

```text
当前启用：camera / px4 / ground_station / video / video_decoder / yolo
兼容预留：laser_range / power_a / power_b
```

具体名称、最大年龄和错误位必须与配置、模块实现和地面站协议同步，不能只修改其中一处。

### 3.5 已注册位 `enabled_bits`（2026-11-18 增）

**它答的是"装了没有"，不答健不健康。** 健康位（`link_health_bits`/`device_health_bits`）的
语义是"**已注册且健康**"，所以位为 0 有两种完全不同的含义——"没跑/没装"和"坏了"，
界面无法区分。2026-11-18 现场看「系统状态」抽屉时，SITL/无 RKNN 环境下的"解码器/NPU-YOLO"
显示红色「异常」，实际是没装/没跑；`enabled_bits` 就是让界面能把它画成灰色「未启用」。

产生过程（只登记、不判健康）：

1. `RegisterSource(name, max_age_ms)` 按数据源名在 `SourceSpec` 里查出该源的 `enabled_bit`，
   连同 `health_bit`/`error_bit` 一起存进 `SourceState`（`src/health/health_manager.cpp`）；
2. 每次 `PublishSnapshot()` 汇总时，对**每个已注册来源**执行 `snapshot.enabled_bits |=
   source.enabled_bit`——**无条件置位**，与数据是否新鲜、是否有活动错误都无关；
3. 因此快照里该位为 1 等价于"本进程注册过这个源"；为 0 只可能是"没注册"（仿真/未装配/
   没接硬件）。

位布局（链路来源与 `link_health_bits` 同号，设备来源统一 +8，避免两套位图混用后
bit0 既可能是摄像头又可能是解码器）：

| 位 | 含义 | 说明 |
|---:|---|---|
| bit0 | 摄像头链路 | 与 `link_health_bits` bit0 同号 |
| bit1 | PX4 链路 | 与 `link_health_bits` bit1 同号 |
| bit2 | 地面站电台 | 与 `link_health_bits` bit2 同号 |
| bit3 | 激光测距（兼容预留） | 当前产品不装配，恒 0 |
| bit4 | 图传 | 与 `link_health_bits` bit4 同号 |
| bit5~7 | 保留 | 与 `link_health_bits` 对齐 |
| bit8 | 解码器 | = 8 + `device_health_bits` 位号 |
| bit9 | NPU/YOLO | = 8 + `device_health_bits` 位号 |
| bit10 | 电源 A（兼容预留） | 当前产品不装配，恒 0 |
| bit11 | 电源 B（兼容预留） | 当前产品不装配，恒 0 |
| bit12~15 | 保留 | — |

消费口径：`enabled_bits` 位=0 → 灰色「未启用」；位=1 但对应健康位=0 → 红色「异常」
（真的坏了/掉线）；两位都=1 → 正常。它不参与状态机的安全门禁判断，只用于诊断显示；
下行编码占用 65012 payload offset 40~43（原保留区，帧长仍 60 字节，旧地面站忽略即可）。

### 3.6 当前实现状态

当前仓库已经实现 `HealthManager` 真实类，保留 `HealthManagerStub` 供骨架冒烟测试：

- 支持 9 个标准数据源名称和链路/设备位映射；
- `RegisterSource()` 只允许在启动前注册，拒绝未知名称、重复注册和非法超时；
- `ReportData()`保存最近接收时间并清除时间更早的活动错误，`ReportError()`按标准映射置活动错误位；
- 独立监控线程默认每 100ms 检查一次新鲜度；
- 健康位、新鲜度位、状态序号和超时事件计数已经实现；
- 已注册位`enabled_bits`已实现（2026-11-18）：`RegisterSource()`记位号、每拍无条件置位，链路位与`link_health_bits`同号、设备位统一+8，经65012下行；
- 状态进入超时和恢复时记录一次状态变化日志；
- CPU负载已通过可替换的`ICpuLoadProvider`接入，生产使用`ProcStatCpuLoadProvider`读取`/proc/stat`，默认1000ms采样；
- `DroneApplication` 已创建真实 HealthManager、接入状态机并绑定地面站 HealthStatus 输入 Topic；应用级监控线程把视频、PX4、地面站、解码器、YOLO和图传计数变化转换为 `ReportData()`；地面站已通过V2_EXTENSION 65012下行健康状态；
- `DroneApplication`已比较摄像头、解码器、YOLO、PX4、地面站和图传的累计错误计数，计数增加时上报活动错误；当前产品不装配独立激光雷达和电源监测源，电池状态统一来自PX4快照。

`HealthManagerStub` 仍固定返回未实现，用于验证旧接口和骨架生命周期，不应与真实类混用。

## 四、日志行为

遵循项目日志纪律：

- INFO：HealthManager 创建、启动、停止、销毁；
- INFO/WARN：数据源首次进入超时或从超时恢复时记录一次状态变化；
- WARN：单个数据源异常降级、注册参数不合法；
- ERROR：重复注册、非法时间戳、内部线程或 Topic 错误；
- 高频 `ReportData()` 和每周期健康汇总不打印日志；
- 持续异常按第 1 次和每满 100 次节流，日志中带累计次数和数据源名称。

## 五、测试方式

当前测试：

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

`tests/health/health_manager_test.cpp` 当前覆盖：

- 合法/非法、未知、重复和运行中数据源注册；
- 数据新鲜、无数据超时、超时恢复；
- 链路位、设备位和新鲜度位映射；
- 未注册数据和未来时间戳拒绝；
- 启停、重复启停和重新启动；
- `/proc/stat`累计值差分计算、CPU采样预热为NaN、注入采样器发布有效负载；
- 活动错误置位、错误位映射和较新有效数据恢复清除；
- 已注册位`enabled_bits`（2026-11-18）：链路/设备位映射（设备位统一+8）、注册 YOLO 后置位、
  数据超时与活动错误期间**仍保持置位**（`EnabledBits*` 三例）；
- 启动首包宽限期内不产生虚假超时事件。

后续还需补充：

- 多数据源独立超时的长期运行测试；
- Topic 队列满时不阻塞数据源上报；
- 应用层多模块错误注入与恢复的集成测试；
- 状态机消费健康快照后的安全降级行为。

硬件验证应在香橙派上进行：拔断 PX4、地面站、摄像头或图传链路，分别确认对应健康位和新鲜度位变化，且其他独立模块仍可运行；恢复链路后确认状态恢复，不能发送任何未授权飞行控制命令。

## 六、排查与修改要点

- 看到“健康超时”时，先确认对应模块是否调用 `ReportData()`，再检查接收时间是否使用单调时钟；
- 如果所有数据源同时超时，优先检查 HealthManager 线程、Topic 绑定或系统单调时钟，而不是逐个怀疑硬件；
- 如果只有 `data_freshness_bits` 变化，说明链路可能仍在线，但业务数据没有按期到达；不能简单等同于串口断开；
- 界面显示某设备红色「异常」但现场根本没装/没启（无 RKNN、无双目、SITL 无电源项）：先看 `enabled_bits`
  对应位——为 0 说明该源没注册，属"未启用"而不是故障；只有 `enabled_bits=1` 且健康位=0 才是真不健康
  （见 §3.5；排查入口见 `docs/故障排查手册.md` §17.14）；
- 修改位定义时必须同步更新 `include/common/types.h`、`docs/数据接口文档.md`、本实现文档、状态机规则和地面站协议；
- 修改 `DroneApplication` 健康接线时，必须先完成 Topic 绑定，再启动状态机、地面站消费者和 HealthManager；
- 在只读运行（`enable_control=false`）阶段，健康状态只能用于观察与观测决策，不能触发任何 PX4 控制命令。

## 2026-12-03 修正：`header.health` 与位图口径对齐（P2-3⑦）

`header.health` 的判定由「只看有没有源超时」改为三者合取：

| 值 | 语义 |
|---|---|
| `0` | 没有注册任何数据源（`sources_.empty()`） |
| `1` | 全部源新鲜、无 `error_bits`、且无源仍在首包宽限期 |
| `2` | 有源超时 / 有源置了 `error_bits`（驱动异常、解析失败） / 仍有源在等首包 |

原实现只看 `all_sources_healthy`，于是两种情况下会误报健康：
① 某源已置 `error_bits`，`health` 仍为 1；
② 首包宽限期内一个字节都没收到，`health` 也为 1。

注意：65012 报文**不编码** `header.health`（见 `GroundStationLink::SendHealthStatus`），
该字段目前只供进程内诊断与结构体自洽，改它不影响地面站显示。

## 2026-12-03 补充：健康阈值与链路超时的层级告警（P2-3⑦）

`config.cpp` 加载期新增两条 WARN（不拒绝加载，属配置取舍）：

- `health.px4_max_age_ms < px4.telemetry_timeout_ms`
- `health.ground_station_max_age_ms < ground_station.heartbeat_timeout_ms`

两层判据方向不同：健康阈值配得比链路自身超时还小 → 链路每次短暂抖动都会先被健康监控判成
「数据源超时」，65012 新鲜度位反复置/清；配得过大 → 链路已断很久、健康面板还要再等几秒才
变色。生产当前 `px4_max_age_ms=3000` / `ground_station_max_age_ms=3000`，与
`ground_station.heartbeat_timeout_ms=3000` 相等，不会告警。
