# 估计器保护信号分级 + 无雷达 S13a 退化链 SITL 证据（2026-12-14）

## 结论

最终构建（WSL2 Ubuntu 24.04）运行 `px4_link_smoke` 仿真场景 **PASS，退出码 0**。

```bash
bash tools/sitl_harness.sh smoke --config config/px4_sitl.json --duration 150 \
  --sitl-stage4-command --sitl-inject-ekf-statustext
```

配置 `config/px4_sitl.json` 继承生产基线但覆写 `radar.enabled=false`，因此场景同时覆盖：

- **信号分级**：工具在真实 Px4Link 快照的转发副本上注入 `warn_statustext_valid=true`、
  `severity=WARNING(4)`、`text="[ekf2] synthetic estimator warning (non-fault)"`；
  机载锁存 **L1 可疑预警**，仅首次 WARN，不置 65013 bit14、不切 `AUTO.LOITER(HOLD 4/3)`、
  不冻结、不进入自愈；随后仍完成 S5→S6→S7→65020 人工返航→S12→S13→S14。
- **S13a 无雷达退化链**：`radar.enabled=false`，任务实际下降并交段；机载日志显示
  `S13a 交段判据满足（高度=1.30m@EKF差分 …）`，证明位置闭环走 EKF 差分而非裸气压。

报告关键实测：

```text
[PASS] 合成 EKF STATUSTEXT 已注入
[PASS] 机载锁存 L1 可疑预警（仅告警）
[PASS] L1 未升级 L2/未触发 EstimatorDegraded
[PASS] L1 未置 65013 bit14 冻结位
[PASS] L1 未切 AUTO.LOITER(HOLD 4/3)
[PASS] 无雷达配置下 S13 受控下降→AUTO.LAND→DISARM 完成
信号分级实测: 注入=是，L1观测=是，L2误升级=否，bit14误置=否，HOLD误切=否，radar.enabled=否，S13→S14=是
包线: 最大相对高度 5.01395 m，最大北向 23.3335 m，最大东西 0.357959 m；状态机迁移 8 次，错误 0 次
结果: 65020 主动返航专项通过
[harness] px4_link_smoke 退出码=0；PX4/GCS 仍在运行，可继续场景或执行 stop
```

`[WARN] 65015 回执 reason=cancelled_by_gcs` 是该剧本未预置 65014 分配时的设计行为
（无分配不发 65015），不是本次功能失败；判定以 `结果: …通过` 与退出码 0 为准。

## 文件

- `stage4_command_ekf_warning.log`：最终通过场景的完整 stdout 报告（来自最终构建的 `build/px4_link_smoke`）。
- `mission_estimator_guard_20261214.log`：生产组件同源日志（`build/logs/0084_20261214_224051.log` 副本）：
  - L53 `估计器保护预警 [L1可疑预警]（仅记录+告警，不切模式、不冻结任务）… 判据=PX4 估计器告警文本`；
  - L133 `S13a 交段判据满足（高度=1.30m@EKF差分 …），发 AUTO.LAND（4/6）交 PX4`；
  - 末尾 `LANDING -> DISARMED reason=PX4 已确认 landed + disarmed，任务结束`，全程无 L2 日志。
- `stage4_command_ekf_warning_20261214.csv`：对应 20 Hz 整定/过程 CSV（`build/logs/stage4_tune_20261214_224051.csv` 副本）。
- `ctest_full_975.log`：最终核心代码全量 `ctest --test-dir build --output-on-failure` 日志，**975/975 通过**。

## 测试工具收口说明

首轮通过后复跑暴露了测试工具自身的两个时序问题，均已修入 `tools/px4_link_smoke.cpp`：
1. 单帧合成告警可能被下一帧真实快照覆盖 → 在观测到机载 L1 前逐帧重注，观测到后立即停注；
2. 工具额外转发快照导致循环变慢、订阅队列积压旧帧，长飞后在 S13 被误判 `LOCAL_POSITION_NED` 超时
   → 每次唤醒排空订阅队列只保留最新帧，消除工具侧人为滞后。

修后才得到上列最终通过证据；这也说明该场景具备发现真实 L2 冻结（bit14/HOLD/EstimatorDegraded）的灵敏度。
HOLD 命令 ACK 延迟/耗尽 ERROR 时机由单测 3 个 `EstimatorGuard_HoldExhaustion*` 用例覆盖；
真实 SITL 的 PX4 正常立即 ACK，无法自然制造该超时窗口。
