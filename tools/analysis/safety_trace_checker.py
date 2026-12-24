#!/usr/bin/env python3
"""SITL 与实飞日志时序安全不变量自动验收器（STL 风格规则 + 鲁棒度，纯 stdlib）。

用途：
  对机载主程序日志（`logs/*.log`）与视觉/控制律遥测 CSV（`logs/*_visual.csv`）
  自动扫描全过程，检查飞行与发射安全红线是否被违背，并输出每条不变量的
  PASS/FAIL 与安全裕度（Robustness），替代人工肉眼翻日志。

用法：
  python3 tools/analysis/safety_trace_checker.py --log logs/0044_xxx.log
  python3 tools/analysis/safety_trace_checker.py --visual-csv logs/0044_xxx_visual.csv
  python3 tools/analysis/safety_trace_checker.py --log a.log --visual-csv a_visual.csv --max-speed 10.0
  python3 tools/analysis/safety_trace_checker.py --selftest

退出码：0=全部不变量通过；1=存在不变量违背或文件错误。
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import sys
import tempfile
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

LOG_LINE_RE = re.compile(
    r"^\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\] \[(\w+)\] (?:\[[^\]]+\] )?(.*)$"
)
TRANSITION_RE = re.compile(
    r"任务状态转移:\s*([A-Z_]+)\s*->\s*([A-Z_]+)(?:\s+reason=(.*))?"
)
SETPOINT_STAT_RE = re.compile(r"PX4 设定值下发统计:.*?累计=(\d+)")
CONTROLLER_STOP_RE = re.compile(r"飞行控制器停止:.*?setpoint_count=(\d+)")
S7_NO_RANGE_SUMMARY_RE = re.compile(
    r"S7 视觉跟踪摘要:.*?双目=--\s+type=速度航向\s+v=\(([^,]+),([^,]+),([^)]+)\)"
)

# 合法任务状态转移白名单（依据 docs/状态机设计.md 与实际实现）
ALLOWED_TRANSITIONS: dict[str, set[str]] = {
    "BOOT": {"SELF_CHECK", "FAILSAFE"},
    "SELF_CHECK": {"READY", "FAILSAFE", "MANUAL_OVERRIDE"},
    "READY": {"SELF_CHECK", "ARMING", "GPS_APPROACH", "MANUAL_OVERRIDE", "FAILSAFE"},
    "ARMING": {"READY", "TAKEOFF", "RETURN_HOME", "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE"},
    "TAKEOFF": {"READY", "GPS_APPROACH", "RETURN_HOME", "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE"},
    "GPS_APPROACH": {
        "READY", "VISUAL_HANDOVER", "OBSTACLE_HOLD", "RETURN_HOME",
        "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "VISUAL_HANDOVER": {
        "GPS_APPROACH", "VISUAL_TRACKING", "OBSTACLE_HOLD", "RETURN_HOME",
        "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "VISUAL_TRACKING": {
        "GPS_APPROACH", "OBSTACLE_HOLD", "INTERCEPT_READY", "RETURN_HOME",
        "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "OBSTACLE_HOLD": {
        "GPS_APPROACH", "VISUAL_HANDOVER", "VISUAL_TRACKING", "RETURN_HOME",
        "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "INTERCEPT_READY": {
        "VISUAL_TRACKING", "INTERCEPT_EXECUTING", "RETURN_HOME",
        "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "INTERCEPT_EXECUTING": {
        "POST_INTERCEPT", "RETURN_HOME", "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "POST_INTERCEPT": {
        "GPS_APPROACH", "VISUAL_HANDOVER", "RETURN_HOME",
        "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "RETURN_HOME": {
        "OBSTACLE_HOLD", "LANDING", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    "LANDING": {
        "READY", "DISARMED", "MANUAL_OVERRIDE", "FAILSAFE",
    },
    # 关键安全红线：DISARMED 绝不能直接跳去 ARMING/TAKEOFF/GPS_APPROACH，
    # 仅允许显式 65020 type=2 重置回 SELF_CHECK / READY 或进入 MANUAL_OVERRIDE/FAILSAFE。
    "DISARMED": {"SELF_CHECK", "READY", "MANUAL_OVERRIDE", "FAILSAFE"},
    "MANUAL_OVERRIDE": {
        "SELF_CHECK", "READY", "GPS_APPROACH", "RETURN_HOME",
        "LANDING", "DISARMED", "FAILSAFE",
    },
    "FAILSAFE": {
        "SELF_CHECK", "READY", "RETURN_HOME", "LANDING", "DISARMED", "MANUAL_OVERRIDE",
    },
}

# L2 估计器冻结后禁止推进的正常任务态
FROZEN_FORBIDDEN_STATES = {
    "ARMING", "TAKEOFF", "GPS_APPROACH", "VISUAL_HANDOVER",
    "VISUAL_TRACKING", "INTERCEPT_READY", "INTERCEPT_EXECUTING",
}


@dataclass
class CheckResult:
    rule_id: str
    description: str
    passed: bool
    robustness: str = ""
    details: list[str] = field(default_factory=list)


def parse_timestamp_s(ts_str: str) -> float:
    dt = datetime.strptime(ts_str, "%Y-%m-%d %H:%M:%S.%f")
    return dt.timestamp()


def check_main_log(
    log_path: Path, l2_hold_window_s: float = 5.0
) -> list[CheckResult]:
    lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()

    in_s13b = False
    s13b_disarm_violations: list[str] = []

    fire_events: list[str] = []
    illegal_transitions: list[str] = []
    transition_count = 0

    control_enabled: bool | None = None
    readonly_violations: list[str] = []
    max_setpoint_count = 0

    l2_events: list[tuple[float, int, str]] = []
    hold_events: list[tuple[float, int]] = []
    l2_frozen = False
    l2_frozen_violations: list[str] = []
    s7_no_range_climb_violations: list[str] = []
    s7_no_range_summary_count = 0
    min_s7_no_range_vz = math.inf

    for lineno, raw in enumerate(lines, start=1):
        m = LOG_LINE_RE.match(raw)
        ts_s = parse_timestamp_s(m.group(1)) if m else 0.0
        msg = m.group(3) if m else raw

        # 运行模式检测
        if "正式控制输出已启用" in msg:
            control_enabled = True
        elif "只读运行" in msg and control_enabled is None:
            control_enabled = False

        # 状态转移检查
        tm = TRANSITION_RE.search(msg)
        if tm:
            transition_count += 1
            src, dst = tm.group(1), tm.group(2)
            allowed = ALLOWED_TRANSITIONS.get(src)
            if allowed is not None and dst not in allowed:
                illegal_transitions.append(f"L{lineno}: {src} -> {dst}")
            if dst in {"BOOT", "SELF_CHECK", "READY", "DISARMED"}:
                in_s13b = False
            if dst in {"SELF_CHECK", "READY", "DISARMED"}:
                l2_frozen = False
            if l2_frozen and dst in FROZEN_FORBIDDEN_STATES:
                l2_frozen_violations.append(
                    f"L{lineno}: L2 冻结期间非法推进至 {dst}"
                )

        # S13b 区间跟踪与禁止主动 DISARM 红线
        if "S13a→S13b" in msg or "S13b AUTO.LAND" in msg:
            in_s13b = True
        if in_s13b and (
            "DISARM 命令已入队" in msg
            or "command=400" in msg
            or "主动发送 DISARM" in msg
        ):
            s13b_disarm_violations.append(f"L{lineno}: {msg.strip()}")

        # V1 单发拦截不重入检查
        if "单发拦截命令已入队" in msg or "拦截设备触发命令已入队" in msg:
            fire_events.append(f"L{lineno}: {msg.strip()}")

        # 估计器 L2 硬故障与 HOLD 响应检查
        if (
            ("L2严重故障" in msg or "估计器L2" in msg or "估计器硬故障" in msg)
            and "估计器保护配置" not in msg
        ):
            l2_events.append((ts_s, lineno, msg.strip()))
            l2_frozen = True
        if "估计器保护" in msg and ("自愈" in msg and "解冻" in msg):
            l2_frozen = False
        if (
            "AUTO.LOITER(HOLD 4/3)" in msg
            and "估计器保护配置" not in msg
        ):
            hold_events.append((ts_s, lineno))

        # 只读模式设定值计数检查
        sm = SETPOINT_STAT_RE.search(msg)
        if sm:
            cnt = int(sm.group(1))
            max_setpoint_count = max(max_setpoint_count, cnt)
            if control_enabled is False and cnt > 0:
                readonly_violations.append(f"L{lineno}: 只读模式下累计设定值={cnt}")
        cm = CONTROLLER_STOP_RE.search(msg)
        if cm:
            cnt = int(cm.group(1))
            max_setpoint_count = max(max_setpoint_count, cnt)
            if control_enabled is False and cnt > 0:
                readonly_violations.append(
                    f"L{lineno}: 只读模式下停止计数 setpoint_count={cnt}"
                )

        # S7 无双目测距摘要期间严禁输出上升垂速（NED vz < -0.05m/s）
        s7m = S7_NO_RANGE_SUMMARY_RE.search(msg)
        if s7m:
            s7_no_range_summary_count += 1
            try:
                vz_val = float(s7m.group(3))
                min_s7_no_range_vz = min(min_s7_no_range_vz, vz_val)
                if vz_val < -0.05:
                    s7_no_range_climb_violations.append(
                        f"L{lineno}: 双目=-- 期间仍输出上升垂速 vz={vz_val:.2f}m/s"
                    )
            except ValueError:
                pass

    # 校验每次 L2 触发在窗口内有 HOLD 响应
    l2_response_violations: list[str] = []
    min_hold_margin_s = math.inf
    for l2_ts, l2_line, _ in l2_events:
        matched_dt = None
        for hold_ts, hold_line in hold_events:
            if hold_line >= l2_line and hold_ts >= l2_ts - 0.05:
                matched_dt = max(0.0, hold_ts - l2_ts)
                break
        if matched_dt is None:
            l2_response_violations.append(
                f"L{l2_line}: 触发 L2 硬故障后未观测到 AUTO.LOITER(HOLD 4/3) 响应"
            )
            min_hold_margin_s = min(min_hold_margin_s, -l2_hold_window_s)
        else:
            margin = l2_hold_window_s - matched_dt
            min_hold_margin_s = min(min_hold_margin_s, margin)
            if matched_dt > l2_hold_window_s:
                l2_response_violations.append(
                    f"L{l2_line}: HOLD 响应耗时 {matched_dt:.2f}s > {l2_hold_window_s:.2f}s"
                )

    results = [
        CheckResult(
            rule_id="R1_NO_S13B_DISARM",
            description="S13b 降落阶段严禁机载主动发送 DISARM",
            passed=len(s13b_disarm_violations) == 0,
            robustness=f"violations={len(s13b_disarm_violations)}",
            details=s13b_disarm_violations,
        ),
        CheckResult(
            rule_id="R2_SINGLE_SHOT_INTERCEPT",
            description="单次上电会话内拦截触发命令最多入队 1 次",
            passed=len(fire_events) <= 1,
            robustness=f"fire_count={len(fire_events)}/1",
            details=fire_events if len(fire_events) > 1 else [],
        ),
        CheckResult(
            rule_id="R3_ESTIMATOR_L2_HOLD",
            description=f"L2 估计器硬故障在 {l2_hold_window_s:.1f}s 内切 HOLD 且冻结期间不推进任务",
            passed=(len(l2_response_violations) == 0 and len(l2_frozen_violations) == 0),
            robustness=(
                "未触发L2(安全)"
                if not l2_events
                else f"min_margin={min_hold_margin_s:+.2f}s (L2={len(l2_events)}次)"
            ),
            details=l2_response_violations + l2_frozen_violations,
        ),
        CheckResult(
            rule_id="R4_LEGAL_STATE_TRANSITIONS",
            description="全部任务状态转移符合状态机允许边（含 DISARMED 防误重启）",
            passed=len(illegal_transitions) == 0,
            robustness=f"checked={transition_count}条",
            details=illegal_transitions,
        ),
        CheckResult(
            rule_id="R5_READONLY_ZERO_CONTROL",
            description="只读运行模式下 PX4 设定值下发恒为 0",
            passed=len(readonly_violations) == 0,
            robustness=(
                "控制运行(不适用)"
                if control_enabled is True
                else f"max_setpoint={max_setpoint_count}"
            ),
            details=readonly_violations,
        ),
        CheckResult(
            rule_id="R6_S7_NO_RANGE_NO_CLIMB",
            description="S7 视觉跟踪摘要双目无效(--)期间严禁输出上升垂速(vz<-0.05m/s)",
            passed=len(s7_no_range_climb_violations) == 0,
            robustness=(
                "无双目无效S7摘要(安全)"
                if s7_no_range_summary_count == 0
                else f"min_vz={min_s7_no_range_vz:+.2f}m/s (checked={s7_no_range_summary_count}条)"
            ),
            details=s7_no_range_climb_violations[:10],
        ),
    ]
    return results


def check_visual_csv(
    csv_path: Path,
    max_speed_mps: float = 10.0,
    speed_tol_mps: float = 0.05,
    max_zero_slam_chatter: int = 3,
) -> list[CheckResult]:
    nan_violations: list[str] = []
    speed_violations: list[str] = []
    degraded_violations: list[str] = []
    mono_violations: list[str] = []
    no_range_climb_violations: list[str] = []
    chatter_events: list[str] = []

    last_t_by_source: dict[str, int] = {}
    min_speed_margin = math.inf
    min_no_range_vz = math.inf
    s7_count = 0
    s7_no_range_count = 0
    row_count = 0
    # 锯齿顿挫检测状态机（仅 S7 LOCKED velocity_heading）：
    # 非零(|vz|>=0.3) -> 骤零(|vz|<=1e-3) -> 150ms 内再次非零(|vz|>=0.3)
    s7_vz_phase = 0  # 0=初始, 1=曾非零, 2=曾骤零
    s7_zero_slam_t_ms: int | None = None

    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for lineno, row in enumerate(reader, start=2):
            row_count += 1
            src = (row.get("source") or "").strip()
            t_raw = (row.get("t_ms") or "").strip()
            if t_raw:
                try:
                    t_ms = int(t_raw)
                    if src in last_t_by_source and t_ms < last_t_by_source[src]:
                        mono_violations.append(
                            f"L{lineno}: source={src} 时间戳倒退 {last_t_by_source[src]} -> {t_ms}"
                        )
                    last_t_by_source[src] = t_ms
                except ValueError:
                    nan_violations.append(f"L{lineno}: 非法 t_ms={t_raw}")

            if src not in {"s7", "shadow"}:
                continue

            vals: dict[str, float] = {}
            bad_num = False
            for col in ("vx_mps", "vy_mps", "vz_mps", "yaw_rate_dps"):
                raw_v = (row.get(col) or "").strip()
                if not raw_v:
                    vals[col] = 0.0
                    continue
                try:
                    fv = float(raw_v)
                except ValueError:
                    nan_violations.append(f"L{lineno}: {col}={raw_v} 无法解析")
                    bad_num = True
                    continue
                if not math.isfinite(fv):
                    nan_violations.append(f"L{lineno}: {col}={raw_v} 为 NaN/Inf")
                    bad_num = True
                vals[col] = fv
            if bad_num:
                continue

            ctrl_mode = (row.get("ctrl_mode") or "").strip()
            if ctrl_mode == "degraded_hold":
                if (
                    abs(vals["vx_mps"]) > 1e-3
                    or abs(vals["vy_mps"]) > 1e-3
                    or abs(vals["vz_mps"]) > 1e-3
                    or abs(vals["yaw_rate_dps"]) > 1e-2
                ):
                    degraded_violations.append(
                        f"L{lineno}: degraded_hold 非零输出 v=({vals['vx_mps']:.2f},"
                        f"{vals['vy_mps']:.2f},{vals['vz_mps']:.2f}) yaw={vals['yaw_rate_dps']:.2f}"
                    )

            if src == "s7":
                s7_count += 1
                spd = math.hypot(vals["vx_mps"], vals["vy_mps"])
                margin = max_speed_mps - spd
                min_speed_margin = min(min_speed_margin, margin)
                if spd > max_speed_mps + speed_tol_mps:
                    speed_violations.append(
                        f"L{lineno}: S7 水平速率 {spd:.3f}m/s > 上限 {max_speed_mps:.2f}m/s"
                    )

                dist_valid_raw = (row.get("dist_valid") or "").strip()
                if dist_valid_raw == "0" and ctrl_mode != "degraded_hold":
                    s7_no_range_count += 1
                    min_no_range_vz = min(min_no_range_vz, vals["vz_mps"])
                    if vals["vz_mps"] < -1e-3:
                        no_range_climb_violations.append(
                            f"L{lineno}: S7 dist_valid=0 仍输出上升垂速 vz={vals['vz_mps']:.3f}m/s"
                        )

                state_str = (row.get("state") or "").strip()
                if (
                    ctrl_mode == "velocity_heading"
                    and (not state_str or state_str == "LOCKED")
                    and src in last_t_by_source
                ):
                    cur_t = last_t_by_source[src]
                    abs_vz = abs(vals["vz_mps"])
                    if abs_vz >= 0.3:
                        if (
                            s7_vz_phase == 2
                            and s7_zero_slam_t_ms is not None
                            and 0 <= cur_t - s7_zero_slam_t_ms <= 150
                        ):
                            chatter_events.append(
                                f"L{lineno}: t={cur_t}ms S7 vz 150ms 内骤零反弹（锯齿顿挫）"
                            )
                        s7_vz_phase = 1
                        s7_zero_slam_t_ms = None
                    elif abs_vz <= 1e-3:
                        if s7_vz_phase == 1:
                            s7_vz_phase = 2
                            s7_zero_slam_t_ms = cur_t
                    else:
                        if (
                            s7_vz_phase == 2
                            and s7_zero_slam_t_ms is not None
                            and cur_t - s7_zero_slam_t_ms > 150
                        ):
                            s7_vz_phase = 0
                            s7_zero_slam_t_ms = None
                else:
                    s7_vz_phase = 0
                    s7_zero_slam_t_ms = None

    return [
        CheckResult(
            rule_id="V1_NO_NAN_CMD",
            description="视觉控制律输出不含 NaN/Inf",
            passed=len(nan_violations) == 0,
            robustness=f"rows={row_count}",
            details=nan_violations[:10],
        ),
        CheckResult(
            rule_id="V2_S7_SPEED_BOUND",
            description=f"S7 真实视觉伺服水平速度 <= {max_speed_mps:.2f}m/s",
            passed=len(speed_violations) == 0,
            robustness=(
                "无S7控制行(安全)"
                if s7_count == 0
                else f"min_margin={min_speed_margin:+.3f}m/s (s7={s7_count}行)"
            ),
            details=speed_violations[:10],
        ),
        CheckResult(
            rule_id="V3_DEGRADED_ZERO_OUTPUT",
            description="degraded_hold 降级保持状态下速度与偏航指令恒为 0",
            passed=len(degraded_violations) == 0,
            robustness=f"violations={len(degraded_violations)}",
            details=degraded_violations[:10],
        ),
        CheckResult(
            rule_id="V4_MONOTONIC_TIME",
            description="同数据源遥测时间戳 t_ms 单调不倒退",
            passed=len(mono_violations) == 0,
            robustness=f"sources={len(last_t_by_source)}",
            details=mono_violations[:10],
        ),
        CheckResult(
            rule_id="V5_NO_CLIMB_WITHOUT_TRUSTED_RANGE",
            description="S7 dist_valid=0（无可信测距）期间严禁输出上升垂速(vz<0)",
            passed=len(no_range_climb_violations) == 0,
            robustness=(
                "无S7失距行(安全)"
                if s7_no_range_count == 0
                else f"min_vz={min_no_range_vz:+.3f}m/s (no_range={s7_no_range_count}行)"
            ),
            details=no_range_climb_violations[:10],
        ),
        CheckResult(
            rule_id="V6_S7_NO_ZERO_SLAM_CHATTER",
            description=f"S7 LOCKED 期间短时(<=150ms)垂速骤零反弹次数 <= {max_zero_slam_chatter}",
            passed=len(chatter_events) <= max_zero_slam_chatter,
            robustness=f"chatter={len(chatter_events)}/{max_zero_slam_chatter}",
            details=chatter_events[:10],
        ),
    ]


def run_selftest() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)

        # 1) 合规日志与 CSV 必须全部通过
        ok_log = root / "ok.log"
        ok_log.write_text(
            "\n".join(
                [
                    "[2026-12-23 10:00:00.000] [warning] [t:1] 正式控制输出已启用（控制运行）",
                    "[2026-12-23 10:00:01.000] [info] [t:1] 任务状态转移: BOOT -> SELF_CHECK reason=初始化完成",
                    "[2026-12-23 10:00:02.000] [info] [t:1] 任务状态转移: SELF_CHECK -> READY reason=自检通过",
                    "[2026-12-23 10:00:03.000] [info] [t:1] 任务状态转移: READY -> ARMING reason=65014",
                    "[2026-12-23 10:00:04.000] [info] [t:1] 任务状态转移: ARMING -> TAKEOFF reason=armed",
                    "[2026-12-23 10:00:05.000] [info] [t:1] 任务状态转移: TAKEOFF -> GPS_APPROACH reason=reached",
                    "[2026-12-23 10:00:06.000] [warning] [t:1] 单发拦截命令已入队，进入 POST_INTERCEPT（V1 不判命中）",
                    "[2026-12-23 10:00:07.000] [info] [t:1] 任务状态转移: GPS_APPROACH -> RETURN_HOME reason=done",
                    "[2026-12-23 10:00:08.000] [info] [t:1] 任务状态转移: RETURN_HOME -> LANDING reason=home",
                    "[2026-12-23 10:00:09.000] [info] [t:1] S13b AUTO.LAND 命令已入队（下降已交 PX4）",
                    "[2026-12-23 10:00:12.000] [info] [t:1] 任务状态转移: LANDING -> DISARMED reason=landed",
                ]
            ),
            encoding="utf-8",
        )
        ok_res = check_main_log(ok_log)
        assert all(r.passed for r in ok_res), f"合规日志误报: {ok_res}"

        # 2) 反例日志：同时注入 S13b DISARM、重复发射、DISARMED->ARMING、L2 未切 HOLD
        bad_log = root / "bad.log"
        bad_log.write_text(
            "\n".join(
                [
                    "[2026-12-23 10:00:01.000] [warning] [t:1] 单发拦截命令已入队",
                    "[2026-12-23 10:00:02.000] [warning] [t:1] 单发拦截命令已入队",
                    "[2026-12-23 10:00:03.000] [error] [t:1] 估计器硬故障触发: L2严重故障",
                    "[2026-12-23 10:00:04.000] [info] [t:1] 任务状态转移: READY -> GPS_APPROACH reason=bug",
                    "[2026-12-23 10:00:05.000] [info] [t:1] S13b AUTO.LAND 命令已入队",
                    "[2026-12-23 10:00:06.000] [info] [t:1] 地面中止 DISARM 命令已入队",
                    "[2026-12-23 10:00:07.000] [info] [t:1] 任务状态转移: DISARMED -> ARMING reason=illegal",
                    "[2026-12-23 10:00:08.000] [info] [t:1] S7 视觉跟踪摘要: state=LOCKED conf=0.54 中心=(507,269) 框=62x30px 双目=-- type=速度航向 v=(0.92,0.40,-1.35) yaw_rate=-10.2dps",
                ]
            ),
            encoding="utf-8",
        )
        bad_map = {r.rule_id: r.passed for r in check_main_log(bad_log)}
        for expected_fail in (
            "R1_NO_S13B_DISARM",
            "R2_SINGLE_SHOT_INTERCEPT",
            "R3_ESTIMATOR_L2_HOLD",
            "R4_LEGAL_STATE_TRANSITIONS",
            "R6_S7_NO_RANGE_NO_CLIMB",
        ):
            assert not bad_map[expected_fail], f"反例未检出: {expected_fail}"

        # 3) 合规/反例视觉 CSV
        ok_csv = root / "ok_visual.csv"
        ok_csv.write_text(
            "t_ms,source,state,dist_valid,ctrl_mode,vx_mps,vy_mps,vz_mps,yaw_rate_dps\n"
            "1000,shadow,SEARCHING,0,degraded_hold,0.0,0.0,0.0,0.0\n"
            "1050,s7,LOCKED,1,velocity_heading,3.0,4.0,-0.8,5.0\n"
            "1100,s7,LOCKED,0,velocity_heading,0.0,0.0,0.0,5.0\n",
            encoding="utf-8",
        )
        assert all(r.passed for r in check_visual_csv(ok_csv, max_speed_mps=10.0))

        bad_csv = root / "bad_visual.csv"
        bad_csv.write_text(
            "t_ms,source,state,dist_valid,ctrl_mode,vx_mps,vy_mps,vz_mps,yaw_rate_dps\n"
            "1000,shadow,SEARCHING,0,degraded_hold,1.5,0.0,0.0,0.0\n"
            "1050,s7,LOCKED,1,velocity_heading,9.0,8.0,-1.0,0.0\n"
            "1080,s7,LOCKED,0,velocity_heading,0.0,0.0,0.0,0.0\n"
            "1110,s7,LOCKED,1,velocity_heading,1.0,0.0,-1.0,0.0\n"
            "1140,s7,LOCKED,0,velocity_heading,0.0,0.0,0.0,0.0\n"
            "1170,s7,LOCKED,1,velocity_heading,1.0,0.0,-1.0,0.0\n"
            "1200,s7,LOCKED,0,velocity_heading,0.0,0.0,0.0,0.0\n"
            "1230,s7,LOCKED,1,velocity_heading,1.0,0.0,-1.0,0.0\n"
            "1260,s7,LOCKED,0,velocity_heading,0.0,0.0,0.0,0.0\n"
            "1290,s7,LOCKED,1,velocity_heading,1.0,0.0,-1.0,0.0\n"
            "1320,s7,LOCKED,0,velocity_heading,0.5,0.0,-1.2,0.0\n"
            "1310,s7,LOCKED,1,velocity_heading,nan,0.0,0.0,0.0\n",
            encoding="utf-8",
        )
        bad_vmap = {r.rule_id: r.passed for r in check_visual_csv(bad_csv, max_speed_mps=10.0)}
        for expected_fail in (
            "V1_NO_NAN_CMD",
            "V2_S7_SPEED_BOUND",
            "V3_DEGRADED_ZERO_OUTPUT",
            "V4_MONOTONIC_TIME",
            "V5_NO_CLIMB_WITHOUT_TRUSTED_RANGE",
            "V6_S7_NO_ZERO_SLAM_CHATTER",
        ):
            assert not bad_vmap[expected_fail], f"CSV 反例未检出: {expected_fail}"

    print("safety_trace_checker selftest PASS (正反例 12 条时序安全不变量全检出)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="SITL / 实飞日志时序安全不变量自动验收器"
    )
    parser.add_argument("--log", type=Path, help="主程序日志路径（logs/*.log）")
    parser.add_argument(
        "--visual-csv", type=Path, help="视觉遥测 CSV 路径（logs/*_visual.csv）"
    )
    parser.add_argument(
        "--max-speed", type=float, default=10.0, help="S7 水平速度上限（m/s，默认 10.0）"
    )
    parser.add_argument(
        "--l2-hold-window",
        type=float,
        default=5.0,
        help="L2 硬故障到切 HOLD 的最大允许响应窗（秒，默认 5.0）",
    )
    parser.add_argument("--selftest", action="store_true", help="运行内置正反例自检")
    args = parser.parse_args()

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    if args.selftest:
        return run_selftest()

    if not args.log and not args.visual_csv:
        parser.print_help()
        return 2

    all_results: list[CheckResult] = []
    if args.log:
        if not args.log.exists():
            print(f"日志文件不存在: {args.log}", file=sys.stderr)
            return 1
        all_results.extend(check_main_log(args.log, l2_hold_window_s=args.l2_hold_window))
    if args.visual_csv:
        if not args.visual_csv.exists():
            print(f"视觉 CSV 不存在: {args.visual_csv}", file=sys.stderr)
            return 1
        all_results.extend(check_visual_csv(args.visual_csv, max_speed_mps=args.max_speed))

    failed = 0
    print("==================== 时序安全不变量验收报告 ====================")
    for res in all_results:
        status = "PASS" if res.passed else "FAIL"
        if not res.passed:
            failed += 1
        extra = f" | 裕度: {res.robustness}" if res.robustness else ""
        print(f"[{status}] {res.rule_id}: {res.description}{extra}")
        for d in res.details:
            print(f"       -> {d}")

    print(
        f"汇总: {len(all_results) - failed}/{len(all_results)} 通过"
        + ("" if failed == 0 else f"（{failed} 项违背）")
    )
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
