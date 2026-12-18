#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只读分析 track3d 整定 CSV：输出每个 PID 候选的距离误差/指令/跟随指标。"""
import argparse
import csv
import json
import math
import statistics
import sys

HOVER_S = 2.0
MOTION_S = 36.0
SETTLE_S = 6.0


def ff(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return math.nan


def stats(values):
    values = [v for v in values if math.isfinite(v)]
    if not values:
        return {"n": 0}
    mean = statistics.fmean(values)
    sd = statistics.pstdev(values)
    ordered = sorted(values)
    return {
        "n": len(values),
        "mean": mean,
        "std": sd,
        "min": ordered[0],
        "max": ordered[-1],
        "p05": ordered[int(0.05 * (len(values) - 1))],
        "p50": ordered[int(0.50 * (len(values) - 1))],
        "p95": ordered[int(0.95 * (len(values) - 1))],
    }


def corr(a, b):
    pairs = [(x, y) for x, y in zip(a, b) if math.isfinite(x) and math.isfinite(y)]
    if len(pairs) < 3:
        return math.nan
    xs, ys = zip(*pairs)
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    den = math.sqrt(sum((x - mx) ** 2 for x in xs) * sum((y - my) ** 2 for y in ys))
    return sum((x - mx) * (y - my) for x, y in pairs) / den if den > 0 else math.nan


def analyze(path):
    with open(path, encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    track = [r for r in rows if r.get("phase") == "track3d"]
    if not track:
        raise ValueError("no phase=track3d rows")
    t0 = ff(track[0], "t_ms")
    for r in track:
        r["_rel"] = (ff(r, "t_ms") - t0) / 1000.0
    motion = [r for r in track if HOVER_S <= r["_rel"] <= HOVER_S + MOTION_S]
    pid_rows = [r for r in motion if r.get("pid_valid") == "1" and math.isfinite(ff(r, "pid_raw_mps"))]
    d_exp = statistics.fmean([ff(r, "d_exp_m") for r in pid_rows if math.isfinite(ff(r, "d_exp_m"))])
    # 目标/本机中心差分速度（用于解释误差与目标速度关系）
    for i, r in enumerate(track):
        if 0 < i < len(track) - 1:
            dt = track[i + 1]["_rel"] - track[i - 1]["_rel"]
            if dt > 1e-6:
                r["_tn_v"] = (ff(track[i + 1], "target_north_m") - ff(track[i - 1], "target_north_m")) / dt
                r["_te_v"] = (ff(track[i + 1], "target_east_m") - ff(track[i - 1], "target_east_m")) / dt
                r["_tu_v"] = (ff(track[i + 1], "target_up_m") - ff(track[i - 1], "target_up_m")) / dt
                r["_sn_v"] = (ff(track[i + 1], "self_north_m") - ff(track[i - 1], "self_north_m")) / dt
                r["_se_v"] = (ff(track[i + 1], "self_east_m") - ff(track[i - 1], "self_east_m")) / dt
                r["_sd_v"] = (ff(track[i + 1], "self_down_m") - ff(track[i - 1], "self_down_m")) / dt
            else:
                r["_tn_v"] = r["_te_v"] = r["_tu_v"] = math.nan
                r["_sn_v"] = r["_se_v"] = r["_sd_v"] = math.nan
        else:
            r["_tn_v"] = r["_te_v"] = r["_tu_v"] = math.nan
            r["_sn_v"] = r["_se_v"] = r["_sd_v"] = math.nan
    fwd = [ff(r, "distance_m") for r in pid_rows]
    err = [x - d_exp for x in fwd]
    r3 = [ff(r, "range_true_m") for r in pid_rows]
    raw = [ff(r, "pid_raw_mps") for r in pid_rows]
    p_term = [ff(r, "pid_p_mps") for r in pid_rows]
    i_term = [ff(r, "pid_i_mps") for r in pid_rows]
    d_term = [ff(r, "pid_d_mps") for r in pid_rows]
    # 最终控制意图在机头前向的投影（NED intent_vx/vy 按 yaw 投到机体前向）
    cmd_fwd = []
    ach_fwd = []
    for r in pid_rows:
        yaw = math.radians(ff(r, "self_yaw_deg"))
        cmd = ff(r, "intent_vx_mps") * math.cos(yaw) + ff(r, "intent_vy_mps") * math.sin(yaw)
        ach = r.get("_sn_v", math.nan) * math.cos(yaw) + r.get("_se_v", math.nan) * math.sin(yaw)
        cmd_fwd.append(cmd)
        ach_fwd.append(ach)
    cmd_step = [abs(b - a) for a, b in zip(cmd_fwd, cmd_fwd[1:]) if math.isfinite(a) and math.isfinite(b)]
    raw_step = [abs(b - a) for a, b in zip(raw, raw[1:]) if math.isfinite(a) and math.isfinite(b)]
    sat = sum(1 for r in pid_rows if str(r.get("pid_saturated", "0")).strip() not in ("0", "", "0.0"))
    settle = [r for r in track if HOVER_S + MOTION_S <= r["_rel"]]
    settle_err = [ff(r, "distance_m") - d_exp for r in settle if math.isfinite(ff(r, "distance_m"))]
    result = {
        "csv": path,
        "t0_ms": t0,
        "rows_track": len(track),
        "rows_motion_pid": len(pid_rows),
        "mission_states": sorted(set(r.get("mission_state") for r in track)),
        "track_duration_s": track[-1]["_rel"],
        "d_exp_m": d_exp,
        "fwd": stats(fwd),
        "err": stats(err),
        "abs_err": stats([abs(x) for x in err]),
        "range_true": stats(r3),
        "within_0_3_pct": 100.0 * sum(1 for x in err if abs(x) <= 0.3) / len(err),
        "within_0_5_pct": 100.0 * sum(1 for x in err if abs(x) <= 0.5) / len(err),
        "rms_err_m": math.sqrt(statistics.fmean([x * x for x in err])),
        "settle_err": stats(settle_err),
        "p_term": stats(p_term),
        "i_term": stats(i_term),
        "d_term": stats(d_term),
        "raw": stats(raw),
        "raw_abs_step_mean": statistics.fmean(raw_step) if raw_step else math.nan,
        "raw_abs_step_max": max(raw_step) if raw_step else math.nan,
        "cmd_fwd": stats(cmd_fwd),
        "ach_fwd": stats(ach_fwd),
        "cmd_abs_step_mean": statistics.fmean(cmd_step) if cmd_step else math.nan,
        "saturated_samples": sat,
        "err_vs_target_vn_corr": corr(err, [r.get("_tn_v", math.nan) for r in pid_rows]),
        "corr_err_target_vn": corr(err, [r.get("_tn_v", math.nan) for r in pid_rows]),
        "rms_cmd_minus_ach": math.sqrt(statistics.fmean([(c - a) ** 2 for c, a in zip(cmd_fwd, ach_fwd) if math.isfinite(c) and math.isfinite(a)])),
        "target_speed_mean": statistics.fmean([math.sqrt(r.get("_tn_v", math.nan) ** 2 + r.get("_te_v", math.nan) ** 2 + r.get("_tu_v", math.nan) ** 2) for r in pid_rows]),
    }
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--json", default="")
    args = parser.parse_args()
    results = []
    for arg in args.runs:
        label, path = arg.split("=", 1)
        res = analyze(path)
        res["label"] = label
        results.append(res)
        e = res["err"]
        print(
            "%-12s fwd mean %.4f std %.4f min %.3f max %.3f | |e|max %.3f RMS %.3f within.3=%.1f%% within.5=%.1f%% | settle mean %+.3f std %.3f | Pstd %.3f I[%.3f..%.3f] Dstd %.3f | raw mean %.3f std %.3f step %.3f | cmdMean %.3f achMean %.3f trackRMS %.3f | sat %d corrVn %.3f"
            % (label, res["fwd"]["mean"], res["fwd"]["std"], res["fwd"]["min"], res["fwd"]["max"],
               res["abs_err"]["max"], res["rms_err_m"], res["within_0_3_pct"], res["within_0_5_pct"],
               res["settle_err"].get("mean", math.nan), res["settle_err"].get("std", math.nan),
               res["p_term"]["std"], res["i_term"]["min"], res["i_term"]["max"], res["d_term"]["std"],
               res["raw"]["mean"], res["raw"]["std"], res["raw_abs_step_mean"],
               res["cmd_fwd"].get("mean", math.nan), res["ach_fwd"].get("mean", math.nan), res["rms_cmd_minus_ach"], res["saturated_samples"], res["corr_err_target_vn"])
        )
    if len(results) == 1 and results[0]["label"] == "json":
        pass
    if args.json:
        with open(args.json, "w", encoding="utf-8") as h:
            json.dump(results, h, ensure_ascii=False, indent=2)
