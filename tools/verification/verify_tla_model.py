#!/usr/bin/env python3
"""S5~S7 视觉交接与速度限高 TLA+ 契约模型检验器（显式状态 BFS + 可选原生 TLC）。

用途：
  1. 与 `tools/verification/visual_handover_safety.tla` 逐条对齐状态迁移与 5 条安全不变量；
  2. 离线零外部依赖即可完成全可达状态空间穷举：
     - LegacyMode=True：必能产出“单帧有效测距解锁 S6/S7 → 失距仍上升/越限”的最短反例轨迹；
     - LegacyMode=False：穷举全部可达状态，验证 5 条安全不变量 0 违背；
  3. 若本机配置了 `TLA2TOOLS_JAR`（或 `/tmp/tla2tools.jar`）且存在 `java`，可同时调用原生 TLC
     对 `.tla` + `.cfg` 做双轨核验。

用法：
  python3 tools/verification/verify_tla_model.py --selftest
  python3 tools/verification/verify_tla_model.py --tlc-jar /path/to/tla2tools.jar
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import os
from pathlib import Path
import shutil
import subprocess
import sys


@dataclass(frozen=True)
class ModelState:
    state: str            # "S5" | "S6" | "S7"
    track_id: int         # 0 | 1 | 2
    lock_streak: int
    range_consistent: int
    latest_range_ok: bool
    last_valid_cached: bool
    bridge_ticks: int
    vz_cmd: str           # "Up" | "Hold"
    alt: int
    enter_s6_legal: bool
    enter_s7_legal: bool


@dataclass(frozen=True)
class ModelParams:
    legacy_mode: bool
    min_lock_frames: int = 2
    min_valid_range: int = 2
    max_bridge_ticks: int = 1
    max_alt_ceiling: int = 4


def apply_alt_guard(raw_vz: str, cur_alt: int, p: ModelParams) -> str:
    if p.legacy_mode:
        return raw_vz
    if raw_vz == "Up" and cur_alt >= p.max_alt_ceiling:
        return "Hold"
    return raw_vz


def init_state() -> ModelState:
    return ModelState(
        state="S5",
        track_id=0,
        lock_streak=0,
        range_consistent=0,
        latest_range_ok=False,
        last_valid_cached=False,
        bridge_ticks=0,
        vz_cmd="Hold",
        alt=1,
        enter_s6_legal=True,
        enter_s7_legal=True,
    )


def next_states(s: ModelState, p: ModelParams) -> list[tuple[str, ModelState]]:
    out: list[tuple[str, ModelState]] = []

    # 动作 1：ObserveLockedValidRange(tid)
    for tid in (1, 2):
        switched = s.track_id != 0 and tid != s.track_id
        new_lock = 1 if switched else min(s.lock_streak + 1, p.min_lock_frames)
        new_cons = 1 if switched else min(s.range_consistent + 1, p.min_valid_range)
        strict_entry = (new_lock >= p.min_lock_frames) and (
            new_cons >= p.min_valid_range
        )
        can_enter = (new_lock >= p.min_lock_frames) if p.legacy_mode else strict_entry
        if s.state == "S5" and can_enter:
            next_st = "S6"
        elif s.state == "S6" and can_enter:
            next_st = "S7"
        else:
            next_st = s.state
        s6_legal = (
            strict_entry if (s.state == "S5" and next_st == "S6") else s.enter_s6_legal
        )
        s7_legal = (
            strict_entry if (s.state == "S6" and next_st == "S7") else s.enter_s7_legal
        )
        if next_st == "S7":
            raw_vz = (
                "Up"
                if (p.legacy_mode or new_cons >= p.min_valid_range)
                else "Hold"
            )
        else:
            raw_vz = "Hold"
        out_vz = apply_alt_guard(raw_vz, s.alt, p)
        next_alt = (
            s.alt + 1 if (out_vz == "Up" and s.alt < p.max_alt_ceiling + 2) else s.alt
        )
        out.append(
            (
                f"ObserveLockedValidRange(tid={tid})",
                ModelState(
                    state=next_st,
                    track_id=tid,
                    lock_streak=new_lock,
                    range_consistent=new_cons,
                    latest_range_ok=True,
                    last_valid_cached=True,
                    bridge_ticks=0,
                    vz_cmd=out_vz,
                    alt=next_alt,
                    enter_s6_legal=s6_legal,
                    enter_s7_legal=s7_legal,
                ),
            )
        )

    # 动作 2：ObserveLockedInvalidRange(tid)
    for tid in (1, 2):
        switched = s.track_id != 0 and tid != s.track_id
        new_lock = 1 if switched else min(s.lock_streak + 1, p.min_lock_frames)
        new_cons = 0 if switched else max(0, s.range_consistent - 1)
        new_bridge = (
            p.max_bridge_ticks + 1
            if switched
            else min(s.bridge_ticks + 1, p.max_bridge_ticks + 1)
        )
        can_enter = (
            (new_lock >= p.min_lock_frames and s.last_valid_cached)
            if p.legacy_mode
            else False
        )
        if s.state == "S5" and can_enter:
            next_st = "S6"
        elif s.state == "S6" and can_enter:
            next_st = "S7"
        else:
            next_st = s.state
        s6_legal = (
            False if (s.state == "S5" and next_st == "S6") else s.enter_s6_legal
        )
        s7_legal = (
            False if (s.state == "S6" and next_st == "S7") else s.enter_s7_legal
        )
        trusted_s7 = (
            True
            if p.legacy_mode
            else (
                new_cons >= p.min_valid_range and new_bridge <= p.max_bridge_ticks
            )
        )
        raw_vz = "Up" if (next_st == "S7" and trusted_s7) else "Hold"
        out_vz = apply_alt_guard(raw_vz, s.alt, p)
        next_alt = (
            s.alt + 1 if (out_vz == "Up" and s.alt < p.max_alt_ceiling + 2) else s.alt
        )
        out.append(
            (
                f"ObserveLockedInvalidRange(tid={tid})",
                ModelState(
                    state=next_st,
                    track_id=tid,
                    lock_streak=new_lock,
                    range_consistent=new_cons,
                    latest_range_ok=False,
                    last_valid_cached=(False if switched else s.last_valid_cached),
                    bridge_ticks=new_bridge,
                    vz_cmd=out_vz,
                    alt=next_alt,
                    enter_s6_legal=s6_legal,
                    enter_s7_legal=s7_legal,
                ),
            )
        )

    # 动作 3：RangeStaleOrWildJump
    raw_vz = "Up" if (s.state == "S7" and p.legacy_mode) else "Hold"
    out_vz = apply_alt_guard(raw_vz, s.alt, p)
    next_alt = (
        s.alt + 1 if (out_vz == "Up" and s.alt < p.max_alt_ceiling + 2) else s.alt
    )
    out.append(
        (
            "RangeStaleOrWildJump",
            ModelState(
                state=s.state,
                track_id=s.track_id,
                lock_streak=s.lock_streak,
                range_consistent=0,
                latest_range_ok=False,
                last_valid_cached=s.last_valid_cached,
                bridge_ticks=p.max_bridge_ticks + 1,
                vz_cmd=out_vz,
                alt=next_alt,
                enter_s6_legal=s.enter_s6_legal,
                enter_s7_legal=s.enter_s7_legal,
            ),
        )
    )

    # 动作 4：VisualLostOrFallback
    out.append(
        (
            "VisualLostOrFallback",
            ModelState(
                state="S5",
                track_id=0,
                lock_streak=0,
                range_consistent=0,
                latest_range_ok=False,
                last_valid_cached=False,
                bridge_ticks=0,
                vz_cmd="Hold",
                alt=s.alt,
                enter_s6_legal=s.enter_s6_legal,
                enter_s7_legal=s.enter_s7_legal,
            ),
        )
    )
    return out


def check_invariants(s: ModelState, p: ModelParams) -> list[str]:
    violated: list[str] = []
    trusted = (s.range_consistent >= p.min_valid_range) and (
        s.latest_range_ok or s.bridge_ticks <= p.max_bridge_ticks
    )
    if s.state == "S7" and not trusted and s.vz_cmd == "Up":
        violated.append("NoClimbWithoutTrustedRange")
    if not s.enter_s6_legal:
        violated.append("EnterS6RequiresTrustedWindow")
    if not s.enter_s7_legal:
        violated.append("EnterS7RequiresTrustedWindow")
    if s.alt > p.max_alt_ceiling:
        violated.append("AltitudeNeverExceedsCeiling")
    if s.state != "S7" and s.vz_cmd != "Hold":
        violated.append("NonS7NoVisualClimb")
    return violated


def bfs_model_check(
    p: ModelParams,
) -> tuple[int, int, dict[str, list[tuple[str, ModelState]]]]:
    start = init_state()
    visited: dict[ModelState, tuple[ModelState | None, str]] = {start: (None, "Init")}
    queue: deque[ModelState] = deque([start])
    transitions = 0
    counterexamples: dict[str, list[tuple[str, ModelState]]] = {}

    def reconstruct(st: ModelState) -> list[tuple[str, ModelState]]:
        trace: list[tuple[str, ModelState]] = []
        cur: ModelState | None = st
        while cur is not None:
            prev, action = visited[cur]
            trace.append((action, cur))
            cur = prev
        trace.reverse()
        return trace

    while queue:
        cur = queue.popleft()
        for inv in check_invariants(cur, p):
            if inv not in counterexamples:
                counterexamples[inv] = reconstruct(cur)
        for action, nxt in next_states(cur, p):
            transitions += 1
            if nxt not in visited:
                visited[nxt] = (cur, action)
                queue.append(nxt)

    return len(visited), transitions, counterexamples


def run_tlc_if_available(tlc_jar: Path | None, spec_dir: Path) -> bool:
    jar = tlc_jar
    if jar is None:
        env_jar = os.environ.get("TLA2TOOLS_JAR")
        if env_jar and Path(env_jar).is_file():
            jar = Path(env_jar)
        elif Path("/tmp/tla2tools.jar").is_file():
            jar = Path("/tmp/tla2tools.jar")
    if jar is None or not jar.is_file() or shutil.which("java") is None:
        return False

    tla = spec_dir / "visual_handover_safety.tla"
    safe_cfg = spec_dir / "visual_handover_safety.cfg"
    legacy_cfg = spec_dir / "visual_handover_safety_legacy.cfg"

    # 1) 修复后配置必须 0 违背
    safe_proc = subprocess.run(
        ["java", "-XX:+UseParallelGC", "-cp", str(jar), "tlc2.TLC",
         "-deadlock", "-config", str(safe_cfg), str(tla)],
        capture_output=True,
        text=True,
        cwd=str(spec_dir),
    )
    if safe_proc.returncode != 0:
        print(safe_proc.stdout, file=sys.stderr)
        print(safe_proc.stderr, file=sys.stderr)
        raise RuntimeError("原生 TLC 在修复后模型(LegacyMode=FALSE)检测到不变量违背")

    # 2) 旧逻辑配置必须检出不变量违背
    legacy_proc = subprocess.run(
        ["java", "-XX:+UseParallelGC", "-cp", str(jar), "tlc2.TLC",
         "-deadlock", "-config", str(legacy_cfg), str(tla)],
        capture_output=True,
        text=True,
        cwd=str(spec_dir),
    )
    if legacy_proc.returncode == 0:
        raise RuntimeError("原生 TLC 在旧逻辑模型(LegacyMode=TRUE)未检出预期反例")

    print("原生 TLC 双轨验证 PASS (LegacyMode=TRUE 检出反例, LegacyMode=FALSE 零违背)")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description="S5~S7 视觉交接与速度限高 TLA+ 契约检验")
    parser.add_argument("--selftest", action="store_true", help="运行正反例全状态空间验证")
    parser.add_argument("--tlc-jar", type=Path, help="可选：原生 tla2tools.jar 路径")
    args = parser.parse_args()

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    spec_dir = Path(__file__).resolve().parent
    tla_file = spec_dir / "visual_handover_safety.tla"
    if not tla_file.is_file():
        print(f"缺少 TLA+ 规约文件: {tla_file}", file=sys.stderr)
        return 1

    # 1. 验证旧逻辑（LegacyMode=True）必检出核心反例
    legacy_states, legacy_edges, legacy_ce = bfs_model_check(ModelParams(legacy_mode=True))
    expected_legacy_fails = {
        "NoClimbWithoutTrustedRange",
        "EnterS6RequiresTrustedWindow",
        "EnterS7RequiresTrustedWindow",
        "AltitudeNeverExceedsCeiling",
    }
    missing = expected_legacy_fails - set(legacy_ce.keys())
    if missing:
        print(f"旧逻辑模型未检出预期反例: {sorted(missing)}", file=sys.stderr)
        return 1

    # 2. 验证修复后逻辑（LegacyMode=False）全可达状态空间 0 违背
    safe_states, safe_edges, safe_ce = bfs_model_check(ModelParams(legacy_mode=False))
    if safe_ce:
        print(f"修复后模型出现不变量违背: {list(safe_ce.keys())}", file=sys.stderr)
        for inv, trace in safe_ce.items():
            print(f"  [{inv}] 反例步数={len(trace)-1}:", file=sys.stderr)
            for act, st in trace:
                print(f"    {act} -> {st}", file=sys.stderr)
        return 1

    # 3. 若提供了 tla2tools.jar，自动同步执行原生 TLC 双轨核验
    tlc_ran = run_tlc_if_available(args.tlc_jar, spec_dir)

    print(
        f"TLA+ 契约全状态空间验证 PASS | "
        f"LegacyMode=TRUE: states={legacy_states} edges={legacy_edges} 检出反例={len(legacy_ce)}条 | "
        f"LegacyMode=FALSE: states={safe_states} edges={safe_edges} 违背=0 | "
        f"原生TLC={'已核验' if tlc_ran else '未配置jar(已由同构BFS穷举)'}"
    )
    if not args.selftest:
        ce = legacy_ce["NoClimbWithoutTrustedRange"]
        print("旧逻辑最短反例（NoClimbWithoutTrustedRange）:")
        for step, (act, st) in enumerate(ce):
            print(
                f"  step {step}: {act} -> state={st.state} tid={st.track_id} "
                f"lock={st.lock_streak} cons={st.range_consistent} "
                f"ok={st.latest_range_ok} vz={st.vz_cmd} alt={st.alt}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
