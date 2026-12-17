#!/usr/bin/env python3
"""视觉与控制律遥测 CSV 离线分析脚本（纯 stdlib）。

用法：
  python3 tools/analysis/visual_log_report.py logs/0013_20261204_114248_visual.csv
  python3 tools/analysis/visual_log_report.py logs/0013_20261204_114248_visual.csv --window 5
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path


def percentile(values: list[float], p: float) -> float:
    if not values:
        return math.nan
    s = sorted(values)
    idx = (len(s) - 1) * p
    lo = int(math.floor(idx))
    hi = min(len(s) - 1, lo + 1)
    frac = idx - lo
    return s[lo] * (1.0 - frac) + s[hi] * frac


def to_float(text: str | None, default: float = 0.0) -> float:
    if not text:
        return default
    try:
        return float(text)
    except (TypeError, ValueError):
        return default


def to_int(text: str | None, default: int = 0) -> int:
    if not text:
        return default
    try:
        return int(text)
    except (TypeError, ValueError):
        return default


def analyze(csv_path: Path, window_s: float) -> int:
    if not csv_path.exists():
        print(f"文件不存在: {csv_path}", file=sys.stderr)
        return 1

    monitor_rows: list[dict[str, str]] = []
    shadow_rows: list[dict[str, str]] = []
    s7_rows: list[dict[str, str]] = []
    all_t: list[int] = []

    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            t_ms = to_int(row.get("t_ms", ""))
            if t_ms > 0:
                all_t.append(t_ms)
            src = row.get("source", "")
            if src == "monitor":
                monitor_rows.append(row)
            elif src == "shadow":
                shadow_rows.append(row)
            elif src == "s7":
                s7_rows.append(row)

    if not all_t:
        print(f"CSV 无有效数据行: {csv_path}")
        return 1

    t0 = min(all_t)
    duration_s = (max(all_t) - t0) / 1000.0
    print(f"文件: {csv_path}")
    print(
        f"总时长: {duration_s:.1f}s | monitor={len(monitor_rows)} 行 | "
        f"shadow={len(shadow_rows)} 行 | s7={len(s7_rows)} 行"
    )

    # ---- 1. 视觉检测与追踪统计 ----
    if monitor_rows:
        state_counts = Counter(r["state"] for r in monitor_rows)
        measured_rows = [
            r for r in monitor_rows
            if to_int(r.get("consec_det")) > 0 and to_int(r.get("is_predicted")) == 0
        ]
        coast_rows = [r for r in monitor_rows if to_int(r.get("is_predicted")) == 1]
        confs = [to_float(r.get("conf")) for r in measured_rows if to_float(r.get("conf")) > 0]
        box_ws = [to_float(r.get("bbox_w")) for r in measured_rows if to_float(r.get("bbox_w")) > 0]
        box_hs = [to_float(r.get("bbox_h")) for r in measured_rows if to_float(r.get("bbox_h")) > 0]
        low_conf = sum(1 for c in confs if c < 0.42)

        # 统计连续 Coast 段长度
        coast_runs: list[int] = []
        cur_run = 0
        for r in monitor_rows:
            if to_int(r.get("is_predicted")) == 1:
                cur_run += 1
            elif cur_run > 0:
                coast_runs.append(cur_run)
                cur_run = 0
        if cur_run > 0:
            coast_runs.append(cur_run)

        print("\n===== 1. 视觉检测与追踪（monitor）=====")
        total_m = len(monitor_rows)
        print(
            f"有效检出: {len(measured_rows)}/{total_m} "
            f"({100.0 * len(measured_rows) / total_m:.1f}%) | "
            f"Coast 预测: {len(coast_rows)} ({100.0 * len(coast_rows) / total_m:.1f}%)"
        )
        state_summary = " ".join(
            f"{k}={v}({100.0 * v / total_m:.1f}%)"
            for k, v in state_counts.most_common()
        )
        print(f"状态分布: {state_summary}")
        if confs:
            print(
                f"置信度 P10/P50/P90: {percentile(confs, 0.1):.2f} / "
                f"{percentile(confs, 0.5):.2f} / {percentile(confs, 0.9):.2f} | "
                f"近阈值(<0.42): {low_conf}/{len(confs)} "
                f"({100.0 * low_conf / len(confs):.1f}%)"
            )
        if box_ws and box_hs:
            print(
                f"目标框宽 P50/Max: {percentile(box_ws, 0.5):.0f}/{max(box_ws):.0f}px | "
                f"框高 P50/Max: {percentile(box_hs, 0.5):.0f}/{max(box_hs):.0f}px"
            )
        if coast_runs:
            print(
                f"Coast 连续段: {len(coast_runs)} 次 | "
                f"均值={sum(coast_runs) / len(coast_runs):.1f} 帧 | "
                f"最长={max(coast_runs)} 帧"
            )
        lumas = [to_float(r.get("luma_mean")) for r in monitor_rows if r.get("luma_mean")]
        overs = [to_float(r.get("overexposed_pct")) for r in monitor_rows if r.get("overexposed_pct")]
        lats = [to_float(r.get("e2e_latency_ms")) for r in monitor_rows if to_float(r.get("e2e_latency_ms")) > 0]
        cands = [to_int(r.get("candidate_count")) for r in monitor_rows if r.get("candidate_count")]
        if lumas:
            print(
                f"画面亮度 P50/P90: {percentile(lumas, 0.5):.1f}/{percentile(lumas, 0.9):.1f} | "
                f"过曝(Y>245) P50/Max: {percentile(overs, 0.5):.1f}%/{max(overs):.1f}%"
            )
        if lats:
            print(
                f"视觉端到端延迟 P50/P95/Max: {percentile(lats, 0.5):.1f} / "
                f"{percentile(lats, 0.95):.1f} / {max(lats):.1f} ms"
            )
        if cands:
            multi = sum(1 for c in cands if c > 1)
            print(f"多目标帧(candidates>1): {multi}/{len(cands)} ({100.0 * multi / len(cands):.1f}%)")

    # ---- 2. 控制律影子与双目测距统计 ----
    if shadow_rows:
        mode_counts = Counter(r.get("ctrl_mode") or "unknown" for r in shadow_rows)
        degraded_counts = Counter(
            r.get("degraded_reason") or "unknown"
            for r in shadow_rows
            if r.get("ctrl_mode") == "degraded_hold"
        )
        dists = [
            to_float(r.get("dist_m"))
            for r in shadow_rows
            if to_int(r.get("dist_valid")) == 1 and to_float(r.get("dist_m")) > 0
        ]
        # 统计模式切换与超龄降级进入次数
        mode_switches = 0
        stale_entries = 0
        win_switches: dict[int, int] = defaultdict(int)
        prev_mode = ""
        for r in shadow_rows:
            m = r.get("ctrl_mode") or ""
            if not m:
                continue
            if prev_mode and m != prev_mode:
                mode_switches += 1
                if m == "degraded_hold" and r.get("degraded_reason") == "vision_stale":
                    stale_entries += 1
                bucket = int(((to_int(r.get("t_ms")) - t0) / 1000.0) // window_s)
                win_switches[bucket] += 1
            prev_mode = m

        print("\n===== 2. 控制律与双目测距（shadow）=====")
        total_s = len(shadow_rows)
        mode_str = " ".join(
            f"{k}={v}({100.0 * v / total_s:.1f}%)"
            for k, v in mode_counts.most_common()
        )
        print(f"控制模式分布: {mode_str}")
        print(
            f"模式切换总计: {mode_switches} 次 | "
            f"视觉超龄降级(vision_stale)进入: {stale_entries} 次"
        )
        if degraded_counts:
            deg_str = " ".join(f"{k}={v}" for k, v in degraded_counts.most_common())
            print(f"降级拍原因分布: {deg_str}")
        if dists:
            print(
                f"双目有效测距: {len(dists)}/{total_s} "
                f"({100.0 * len(dists) / total_s:.1f}%) | "
                f"min/P50/max = {min(dists):.2f}/{percentile(dists, 0.5):.2f}/{max(dists):.2f}m"
            )
        if win_switches:
            top = sorted(win_switches.items(), key=lambda kv: kv[1], reverse=True)[:5]
            print(f"\n===== 3. 抖动高发时段 Top-{len(top)}（每 {window_s:.0f}s 窗口）=====")
            for bucket, cnt in top:
                start_s = bucket * window_s
                end_s = start_s + window_s
                print(f"  t=[{start_s:5.1f}s, {end_s:5.1f}s): 模式切换 {cnt} 次")

    # ---- 3. 正式 S7 实飞控制链统计 ----
    if s7_rows:
        s7_modes = Counter(r.get("ctrl_mode") or "unknown" for r in s7_rows)
        betas = [abs(to_float(r.get("beta_rel_deg"))) for r in s7_rows if r.get("beta_rel_deg")]
        alphas = [abs(to_float(r.get("alpha_deg"))) for r in s7_rows if r.get("alpha_deg")]
        rolls = [abs(to_float(r.get("roll_deg"))) for r in s7_rows if r.get("roll_deg")]
        pitches = [abs(to_float(r.get("pitch_deg"))) for r in s7_rows if r.get("pitch_deg")]
        print("\n===== 4. 正式 S7 实飞控制链（s7）=====")
        print(
            "模式分布: "
            + " ".join(f"{k}={v}" for k, v in s7_modes.most_common())
        )
        if betas and alphas:
            print(
                f"|β_rel| P50/P90/Max: {percentile(betas, 0.5):.2f}°/{percentile(betas, 0.9):.2f}°/{max(betas):.2f}° | "
                f"|α| P50/P90/Max: {percentile(alphas, 0.5):.2f}°/{percentile(alphas, 0.9):.2f}°/{max(alphas):.2f}°"
            )
        if rolls and pitches:
            print(
                f"机体姿态峰值: |roll|_max={max(rolls):.1f}° |pitch|_max={max(pitches):.1f}°"
            )

    return 0


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description="分析视觉与控制律遥测 CSV")
    parser.add_argument("csv_file", type=Path, help="视觉遥测 CSV 文件路径")
    parser.add_argument(
        "--window", type=float, default=5.0, help="抖动统计时间窗口（秒），默认 5"
    )
    args = parser.parse_args()
    return analyze(args.csv_file, args.window)


if __name__ == "__main__":
    raise SystemExit(main())
