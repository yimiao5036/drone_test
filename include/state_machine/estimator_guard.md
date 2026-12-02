# 估计器健康判据（estimator_guard）

> 对应实现：`include/state_machine/estimator_guard.h`、`src/state_machine/estimator_guard.cpp`
> 使用方：`MissionStateMachine`（2026-11-25 重构后：L1 预警 / L2 严重故障可升级两级模型，命中即置 65013 bit14 + 切 `AUTO.LOITER(4/3)` HOLD 悬停 + 停发意图 + 冻结任务）
> **设计依据**：[`docs/降落与估计器保护重构方案-2026-11-25.md`](../../docs/降落与估计器保护重构方案-2026-11-25.md)（旧设计归档于 [`docs/archive/降落与估计器保护设计-2026-11-17.md`](../../docs/archive/降落与估计器保护设计-2026-11-17.md)）
>
> **2026-11-25 重构（R1~R3 已落地）**：
> - **分级可升级模型**：引入 `EstimatorSeverity`（`kOk` / `kHeightWarning` L1 / `kFault` L2），取代旧版单一 `degraded` 死锁；L1 锁存后每拍仍继续评估 L2 判据，后续出现单拍跳变 / `ESTIMATOR_STATUS.flags` / `STATUSTEXT` / 位置超时时立即升级为 `kFault`；
> - **真气压 + 雷达优先高度对比**：`kHeightMismatch` 改由 `Px4Link` 提供的真气压 `ALTITUDE.altitude_monotonic`（不再是随 EKF 联动的 `altitude_amsl`），且当 `radar.enabled=true` 且雷达有效时优先对比 `|雷达 AGL − EKF 相对高度| > radar_height_mismatch_m`（默认 `1.5 m`），无雷达时退回 `|真气压 AGL − EKF 相对高度| > height_mismatch_m`（默认 `2.5 m`），并输出 `HeightCompareSource`；
> - **防告警覆盖 + 抗抖动**：`kStatustext` 改为消费独立 `warn_statustext_*` 缓冲（不被 `INFO/NOTICE` 覆盖）；`local_position_stale_ms` 默认值放宽至 `1000 ms`；
> - **统一安全切 HOLD**：状态机侧删除旧版切 `POSCTL(3/0)` 与 ②' 有界爬升，L1/L2 统一置 65013 bit14 + 发 `DO_SET_MODE(AUTO.LOITER 4/3)`（校验 ACK/模式）+ 停发意图 + 冻结任务。

## 1. 功能职责

只回答一个问题：**这一帧 PX4 快照里的位置/高度估计还能不能信（以及处于 L1 高度不一致预警还是 L2 严重故障）。**

| 做 | 不做 |
|---|---|
| 从一帧 `FlightStateSnapshot` 里判跳变、遥测新鲜度、PX4 自述的估计器故障、高度源一致性 | 切模式、发 `COMMAND_LONG`、写日志、访问 Topic |
| 维护滞回计时（`height_mismatch_hold_ms`）与 L1→L2 升级 | 决定处置动作（切 `AUTO.LOITER` HOLD 由状态机执行） |
| L1/L2 均**锁存**不自动降级，`Reset()` 才清除 | 自动恢复：好转也不解除，避免抖动下反复切模式 |
| 给出命中的级别、原因、量值与高度对比源（日志/告警用） | **判传感器好坏 / 做多源仲裁** |

线程安全：无内部同步，只能在状态机决策线程内调用。所有接口不抛异常。

**与处置的分工**：`MissionStateMachine::Evaluate()` 每决策拍（100 ms）喂一帧快照与 `radar_.ToGateParams()`；判据命中 L1 或 L2 后由状态机置 65013 bit14、发 `DO_SET_MODE(AUTO.LOITER 4/3)`（HOLD 悬停，校验 ACK 或模式 `4/3`，最多有限重试 3 次）、停发一切控制意图、冻结任务推进；若后续由 L1 升级到 L2，状态机补打 ERROR 升级日志并在未确认 HOLD/人工接管时允许额外再试一次切 HOLD。本模块不决定处置、不持有命令接口，也不感知 `enable_control`——只读运行时由状态机按"命令接口是否注入"决定只告警。

## 2. 接口与数据流

```cpp
EstimatorGuard guard;  // 阈值由构造注入（estimator_guard 节，10 键）
guard.Update(snapshot, now_ms, armed, radar_gate);  // 状态机每决策拍（100 ms）调一次
guard.result();        // { degraded, severity, issue, since_ms, magnitude, height_compare_source }
guard.Thresholds();    // 生效阈值（只读）
guard.Reset();         // 重置任务状态 / 程序重启时清锁存
```

输入为快照、`now_ms`、`armed` 及可选 `common::RadarGateParams`（默认关闭，未传时退回真气压 vs EKF）；不额外持有时间戳表（`LOCAL_POSITION_NED` 的到达时刻由 `px4_link` 写进快照的 `local_position_time_ms`）。

**阈值来源**：`config/config.json` 的 `estimator_guard` 节 **10 键**——`enabled` + `z_jump_m`、`z_jump_speed_margin_m`、`xy_jump_m`、`xy_jump_speed_margin_m`、`height_mismatch_m`（默认 `2.5`）、`radar_height_mismatch_m`（默认 `1.5`）、`height_mismatch_hold_ms`（默认 `3000`）、`local_position_stale_ms`（默认 `1000`）、`bad_estimator_flag_mask`（默认 `0xC00`）；`enabled=false` 是唯一回滚开关（判据完全不跑）；老配置里的 `escape_*` 等旧键解析期静默忽略。
`DroneApplication::BuildComponents` 整节注入 `MissionStateMachineConfig::estimator_guard`，`config::EstimatorGuardConfig` → `EstimatorGuardThresholds` 的换算**唯一**发生在 `src/state_machine/mission_state_machine.cpp` 的 `ToEstimatorThresholds()`——本模块不依赖 config，保持纯函数、只依赖 `common/types.h`。

`Thresholds()` 是只读访问器，**启动日志与现场排查以它为准**，不要回读 `config.json` 猜实际生效值。

## 3. 判据与阈值

| 判据 | 级别 | 触发条件 | 形态 | 层次 |
|---|---|---|---|---|
| `kStatustext` | **L2 `kFault`** | `warn_statustext_valid` 新时间戳（仅 `severity ≤ WARNING`），且文本含 `ekf`/`estimator` | 瞬时 | PX4 自述 |
| `kEstimatorFlag` | **L2 `kFault`** | `estimator_status_valid` 且 `(estimator_flags & bad_estimator_flag_mask) != 0`（默认 `0xC00`） | 瞬时 | PX4 自评 |
| `kLocalPositionStale` | **L2 `kFault`** | `local_position_time_ms` 距今 > `1000 ms`，或该字段从未有效 | 瞬时 | 接口契约 |
| `kVerticalJump` | **L2 `kFault`** | 单拍 `\|Δz\| > 0.5 m` **且** `\|Δz\| > \|vz\|·Δt + 0.1 m` | 瞬时（一帧命中） | 接口契约 |
| `kHorizontalJump` | **L2 `kFault`** | 单拍 `\|Δxy\| > 1.0 m` **且** `\|Δxy\| > 地速·Δt + 0.3 m` | 瞬时 | 接口契约 |
| `kHeightMismatch` | **L1 `kHeightWarning`** | 低空雷达有效时 `\|雷达 AGL − EKF 相对高度\| > 1.5 m`；无雷达回退 `\|真气压 AGL (altitude_monotonic) − EKF 相对高度\| > 2.5 m` | 持续 `3000 ms`（锁存后仍每拍评估 L2，命中即升级） | 接口自洽 |

关键设计点：

- **只在 `armed` 时判**。地面上的 EKF 重置无害，上电阶段的对齐抖动不误报；`armed=false` 时只刷新位置基线与 `warn_statustext` 水位。
- **L1 可升级到 L2，L2 不可降级**。当高度缓慢分歧先锁存 `kHeightWarning`（L1）后，后续每一拍仍评估全部 L2 判据，一旦出现 9 m 跳变、`ACCEL_ERROR` 或 `STATUSTEXT` 告警立即升级为 `kFault`（L2）并更新 `issue`/`magnitude`/`since_ms`。
- **单拍跳变要扣掉速度位移**。`HandleGlobalPosition()` 已不再覆写新鲜的 `LOCAL_POSITION_NED` 速度（R1），确保速度补偿公式稳定准确。
- **只看"新的一帧"**。跳变比较以 `local_position_time_ms` 前进为触发条件，避免同帧重复判定。
- **`kHeightMismatch` 只回答"差多少"和"哪两路在比"，不回答"谁坏"**。`ALTITUDE.altitude_monotonic` 是 PX4 `vehicle_air_data.baro_alt_meter` 纯气压计高度，不会被 EKF 重置整体平移；`RadarAglM()` 是下视激光雷达物理离地距离；**2026-12-02 实飞日志 0006 修复**：EKF 侧改走 `common::EkfAboveTakeoffLockedM()`，优先使用解锁瞬间与 `baro_takeoff_ref_monotonic_m` 同刻锁定的 `takeoff_ref_local_z_m`（未锁时回退 `home_local_z_m`），避免空中 PX4 重设 `HOME_POSITION` 平移 `home_local_z_m` 暂时掩盖真实 EKF 高度漂移。`HeightCompareSource`（`kRadarVsEkf` / `kBaroVsEkf`）随结果返回供状态机打印日志。
- **默认掩码 `0xC00`**：bit10 `GPS_GLITCH` 与 bit11 `ACCEL_ERROR` 是 PX4 v1.17 的故障位（`ekf_helper.cpp::get_ekf_soln_status()`）；bit0~bit9 是"可用/可用性"语义，**绝不能**当故障位。设为 0 可关闭该判据。
- **不做的事**：不判 `SYS_STATUS` 健康位、不看 `vibration_*`、不用新息检验比（这些归 PX4 或地面起飞前门禁）。

### 为什么不看 `SYS_STATUS.LASER_POSITION`（2026-11-18 源码核对备忘）

1. 本版 PX4 `SYS_STATUS.hpp` 的 `fillOutComponent()` 不填 `distance_sensor`，`bit8(0x100)` 恒为 0；
2. 飞行中雷达掉数据/超量程应按设计平滑退化回真气压（`kBaroVsEkf`），不该误判为估计器故障冻结任务。

## 4. 日志行为

模块本身**不打日志**（纯判据，便于单测）。日志全部在状态机侧：首次触发 L1/L2 打一条 WARN/ERROR（含级别、判据、数值、当时三路高度：雷达/真气压/EKF、当前状态与切 HOLD 命令结果），L1→L2 升级再打一条 ERROR，冻结后每 10 s 一条存活摘要，逐条文案见 [`mission_state_machine.md`](mission_state_machine.md)「日志行为」。

## 5. 测试方式

```bash
cmake --build build -j$(nproc)
./build/estimator_guard_test
# 或 ctest --test-dir build -R estimator_guard --output-on-failure
```

`tests/state_machine/estimator_guard_test.cpp` 覆盖 **17 条**（含 2026-12-02 回归：`空中Home重设平移不掩盖真气压与EKF起飞基准分歧`）：

- 未上锁时 9 m 跳变不判（地面重置无害）；
- 高度跳变**一帧**命中（L2 `kFault`），量级正确；
- 0.8 m/s 正常下降 100 帧不误报；
- 水平跳变命中（L2 `kFault`），而 10 m/s 真实高速位移不误报；
- 局部位置超时（默认 `1000 ms`，800 ms 不误报，1100 ms 命中 L2 `kFault`）；
- 无雷达时两路高度不一致使用真气压 `altitude_monotonic`（门限 `2.5 m`，持续 `3 s` 命中 L1 `kHeightWarning`，`height_compare_source=kBaroVsEkf`）；
- 雷达有效时优先使用雷达 AGL（门限 `1.5 m`，`height_compare_source=kRadarVsEkf`），雷达过期/失效自动回退真气压（`2.5 m`）；
- **L1→L2 升级**：`kHeightWarning` 锁存后仍可被垂直跳变 / `ESTIMATOR_STATUS.flags` / `warn_statustext` 升级为 `kFault`；
- 回归：传感器健康位掉线、新息检验比超限不判降级；
- `warn_statustext_*` 触发（现场原文 `primary EKF changed ... (filter fault)`），普通 `INFO` 文本不触发；
- 默认掩码 `0xC00` 识别 bit10/bit11 且不把 bit0~bit9 可用位当故障；掩码 0 关闭该判据；
- L2 锁存不自动降级/恢复，`Reset()` 后可重新判定；
- 判据与级别、对比源文案非空可读。

## 6. 排查/修改要点

| 现象 | 先查 |
|---|---|
| 从不触发 | `armed` 是否一直为 false；`local_position_time_valid` 是否写入（`HandleLocalPosition`）；`baro_takeoff_ref_valid` 是否在解锁时抓到了 `altitude_monotonic` 基准 |
| 频繁误报 | `height_mismatch_hold_ms` 是否太短；起飞前气压曲线是否平稳；`radar_height_mismatch_m`(1.5 m) 是否小于场地地形起伏；`bad_estimator_flag_mask` 是否误含 bit0~bit9 |
| 跳变判据漏报 | `z_jump_m` 是否被调大；`local_position_time_ms` 是否随消息更新 |
| 降级后不恢复 | 这是设计：只能 `Reset()`（状态机在「重置任务状态」65020 `type=2` 或程序重启时调用） |

修改判据时**必须**同步：[`docs/降落与估计器保护重构方案-2026-11-25.md`](../../docs/降落与估计器保护重构方案-2026-11-25.md)、
`include/common/types.h` 的字段注释、[`include/config/配置管理.md`](../config/配置管理.md)（键增减）、
[`docs/数据接口文档.md`](../../docs/数据接口文档.md) 的快照字段说明。
