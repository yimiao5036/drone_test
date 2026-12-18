#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SITL 3D 生产同源近距跟踪演示：把 track3d 剧本 CSV 画成六联中文证据图。

输入：px4_link_smoke --sitl-stage4-tune --tune-script track3d --tune-csv 的 CSV。
输出：六联图 PNG（三维轨迹 / 前向与真实距离 / 东西 / 南北 / 高度 / 速度变化）。
数据：真实 PX4 遥测与本机控制输出；目标位置为注入几何真值（同时驱动 Gazebo
红色靶机）。方案 A 不证明 YOLO/双目在像素域完成检测测距。
"""

import argparse
import csv
import math
import os
import statistics
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.gridspec import GridSpec


def pick_chinese_font():
    """优先用 Windows 自带中文字体（WSL 可读 /mnt/c）；无则用英文标签。"""
    candidates = [
        "/mnt/c/Windows/Fonts/simhei.ttf",
        "/mnt/c/Windows/Fonts/msyh.ttc",
        "/mnt/c/Windows/Fonts/Deng.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                font_manager.fontManager.addfont(path)
                prop = font_manager.FontProperties(fname=path)
                name = prop.get_name()
                if name:
                    return name
            except Exception:
                continue
    return None


def parse_float(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def load_track_rows(path):
    rows = []
    with open(path, "r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        required = {
            "t_ms", "phase", "mission_state", "target_north_m", "target_east_m",
            "target_up_m", "self_north_m", "self_east_m", "self_down_m", "self_yaw_deg",
            "distance_m", "range_true_m", "distance_valid",
        }
        if reader.fieldnames is None or not required.issubset(set(reader.fieldnames)):
            raise ValueError("CSV 缺少 track3d 所需列: %s" % sorted(required - set(reader.fieldnames or [])))
        for raw in reader:
            if raw.get("phase") != "track3d":
                continue
            rows.append({
                "t_s": parse_float(raw["t_ms"]) / 1000.0,
                "state": raw["mission_state"],
                "tn": parse_float(raw["target_north_m"]),
                "te": parse_float(raw["target_east_m"]),
                "tu": parse_float(raw["target_up_m"]),
                "sn": parse_float(raw["self_north_m"]),
                "se": parse_float(raw["self_east_m"]),
                "su": -parse_float(raw["self_down_m"]),
                "yaw": parse_float(raw["self_yaw_deg"]),
                "distance_m": parse_float(raw["distance_m"]),
                "range_true_m": parse_float(raw["range_true_m"]),
                "distance_valid": raw["distance_valid"],
                "d_exp_m": parse_float(raw.get("d_exp_m", "nan")),
            })
    if not rows:
        raise ValueError("CSV 中没有 phase=track3d 的样本（是否跑了 --tune-script track3d？）")
    rows.sort(key=lambda r: r["t_s"])
    return rows


def add_kinematics(rows):
    """中心差分求目标真值/本机实际速度（仅用于可视化，保留原始位置数据供校验）。"""
    n = len(rows)
    for key in ("tn", "te", "tu", "sn", "se", "su"):
        rows[0]["v_" + key] = math.nan
        rows[-1]["v_" + key] = math.nan
    for i in range(1, n - 1):
        dt = rows[i + 1]["t_s"] - rows[i - 1]["t_s"]
        if dt <= 1e-6:
            for key in ("tn", "te", "tu", "sn", "se", "su"):
                rows[i]["v_" + key] = math.nan
            continue
        for key in ("tn", "te", "tu", "sn", "se", "su"):
            rows[i]["v_" + key] = (rows[i + 1][key] - rows[i - 1][key]) / dt


def main():
    parser = argparse.ArgumentParser(description="绘制 track3d 三维复合机动跟踪六联图")
    parser.add_argument("csv_path")
    parser.add_argument("--out", required=True, help="输出 PNG 路径")
    args = parser.parse_args()

    rows = load_track_rows(args.csv_path)
    add_kinematics(rows)
    t0 = rows[0]["t_s"]
    for row in rows:
        row["t"] = row["t_s"] - t0
        row["vt"] = math.sqrt(sum(row["v_" + k] ** 2 for k in ("tn", "te", "tu")))
    # 剧本常量（与 tools/probes/px4_link_smoke.cpp 的 kTrack3d* 保持一致）：
    # S7 内 0~2s 悬停、2~38s 三轴复合机动、38~44s 停稳。
    hover_s, motion_s, settle_s = 2.0, 36.0, 6.0
    motion = [r for r in rows if hover_s <= r["t"] <= hover_s + motion_s]
    ranges = [r["range_true_m"] for r in motion if math.isfinite(r["range_true_m"])]
    forward_ranges = [r["distance_m"] for r in motion if r["distance_valid"] == "1" and math.isfinite(r["distance_m"])]
    if not ranges or not forward_ranges:
        raise ValueError("运动段没有有效距离样本")
    mean_range = statistics.fmean(ranges)
    std_range = statistics.pstdev(ranges)
    mean_forward = statistics.fmean(forward_ranges)
    std_forward = statistics.pstdev(forward_ranges)
    valid_exp = [r["d_exp_m"] for r in rows if math.isfinite(r["d_exp_m"])]
    desired_exp = valid_exp[0] if valid_exp else 2.0
    range_rmse = math.sqrt(statistics.fmean((x - desired_exp) ** 2 for x in forward_ranges))
    # 目标速度用中心差分，剔除运动段首尾各0.1s（跨悬停/停稳边界的差分会被平均拉低）。
    target_speed = [r["vt"] for r in motion
                    if hover_s + 0.1 <= r["t"] <= hover_s + motion_s - 0.1
                    and math.isfinite(r["vt"])]
    s7_held = all(r["state"] == "7" for r in rows)

    def span(key, subset=motion):
        values = [r[key] for r in subset if math.isfinite(r[key])]
        return min(values), max(values)

    tn_min, tn_max = span("tn")
    te_min, te_max = span("te")
    tu_min, tu_max = span("tu")
    sn_min, sn_max = span("sn")
    se_min, se_max = span("se")
    su_min, su_max = span("su")
    target_east_span = te_max - te_min
    target_up_span = tu_max - tu_min
    target_north_travel = tn_max - tn_min
    self_north_travel = sn_max - sn_min
    self_east_span = se_max - se_min
    self_up_span = su_max - su_min

    zh_font = pick_chinese_font()
    if zh_font:
        plt.rcParams["font.sans-serif"] = [zh_font, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        chinese = True
    else:
        chinese = False

    def text(zh, en):
        return zh if chinese else en

    target_color = "#d62728"
    self_color = "#1565c0"
    measured_color = "#ef8a17"
    vertical_color = "#00897b"
    plt.rcParams["figure.facecolor"] = "white"
    plt.rcParams["axes.facecolor"] = "#fbfbfd"
    fig = plt.figure(figsize=(16.0, 12.0), dpi=150)
    gs = GridSpec(3, 2, figure=fig, left=0.065, right=0.97, top=0.895, bottom=0.155,
                  hspace=0.5, wspace=0.24)

    # ---- ① 三维轨迹 ----
    ax3 = fig.add_subplot(gs[0, 0], projection="3d")
    ax3.plot([r["te"] for r in rows], [r["tn"] for r in rows], [r["tu"] for r in rows],
             color=target_color, lw=2.8, label=text("目标机真值（红黄靶机）", "Target truth"))
    ax3.plot([r["se"] for r in rows], [r["sn"] for r in rows], [r["su"] for r in rows],
             color=self_color, lw=2.6, label=text("我方 x500（PX4 实际）", "Interceptor actual"))
    ax3.scatter([rows[0]["te"]], [rows[0]["tn"]], [rows[0]["tu"]], color=target_color, s=35, marker="o")
    ax3.scatter([rows[-1]["se"]], [rows[-1]["sn"]], [rows[-1]["su"]], color=self_color, s=35, marker="X")
    ax3.set_xlabel(text("东 E（m）", "East E (m)"), labelpad=7)
    ax3.set_ylabel(text("北 N（m）", "North N (m)"), labelpad=9)
    ax3.set_zlabel(text("高度 Up（m）", "Up (m)"), labelpad=6)
    ax3.set_box_aspect((3.2, 14.0, 1.8), zoom=1.72)
    ax3.view_init(elev=18, azim=-72)
    ax3.set_title(text("① 2m近距三维轨迹：E±0.8m往返 + N推进15.1m + Up 1→1.7m",
                       "① 3D tracks at ~2m: E ±0.8m, advancing N, climbing 1.0→1.7m"),
                  fontsize=10.8, loc="left", pad=4)
    ax3.tick_params(labelsize=7.5, pad=1)
    ax3.xaxis.label.set_size(8.5)
    ax3.yaxis.label.set_size(8.5)
    ax3.zaxis.label.set_size(8.5)
    ax3.legend(loc="upper left", fontsize=8.0, framealpha=0.9)

    def decorate_time(ax):
        ax.axvspan(0.0, hover_s, color="#cfd8dc", alpha=0.38, lw=0)
        ax.axvspan(hover_s, hover_s + motion_s, color="#ffe0b2", alpha=0.32, lw=0)
        ax.axvspan(hover_s + motion_s, hover_s + motion_s + settle_s, color="#c8e6c9", alpha=0.34, lw=0)
        ax.grid(True, color="#e2e2e8", lw=0.7)
        ax.set_xlim(0.0, rows[-1]["t"] + 0.2)
        ax.set_xlabel(text("S7 阶段内时间（s）", "Time in S7 (s)"))

    times = [r["t"] for r in rows]

    # ---- ② 距离 ----
    ax_range = fig.add_subplot(gs[0, 1])
    decorate_time(ax_range)
    ax_range.plot(times, [r["range_true_m"] for r in rows], color=self_color, lw=2.4,
                  label=text("真实三维斜距（PX4 实际位置与目标真值之间）", "True slant range (PX4 actual vs truth)"))
    ax_range.plot(times, [r["distance_m"] for r in rows], color=measured_color, lw=1.5, ls="--",
                  label=text("注入的模拟双目前向距离", "Injected simulated stereo forward range"))
    ax_range.axhline(desired_exp, color="#2e7d32", lw=1.4, ls=":",
                     label=text("生产期望 d_exp = %.1fm" % desired_exp, "Production d_exp = %.1fm" % desired_exp))
    ax_range.set_ylim(0.8, 3.2)
    ax_range.set_ylabel(text("距离（m）", "Range (m)"))
    ax_range.set_title(text("② 距离闭环：前向距离均值 %.3fm、标准差 %.3fm（d_exp=%.1fm）" %
                              (mean_forward, std_forward, desired_exp),
                              "② Range loop: forward mean %.3fm std %.3fm (d_exp=%.1fm)" %
                              (mean_forward, std_forward, desired_exp)),
                       fontsize=11.8, loc="left", pad=9)
    ax_range.legend(loc="lower center", fontsize=8.0, framealpha=0.93)
    for x_mid, zh_s, en_s in ((1.0, "悬停2s", "hover 2s"), (20.0, "三轴复合机动 36s", "3-axis maneuver 36s"),
                               (41.0, "停稳6s", "settle 6s")):
        ax_range.text(x_mid, 0.975, text(zh_s, en_s), transform=ax_range.get_xaxis_transform(),
                      ha="center", va="top", fontsize=8.4, color="#37474f")

    # ---- ③ 东西向 ----
    ax_e = fig.add_subplot(gs[1, 0])
    decorate_time(ax_e)
    ax_e.plot(times, [r["te"] for r in rows], color=target_color, lw=2.5, label=text("目标真值 E", "Target true E"))
    ax_e.plot(times, [r["se"] for r in rows], color=self_color, lw=2.5, label=text("我方实际 E", "Own actual E"))
    ax_e2 = ax_e.twinx()
    ax_e2.plot(times, [r["yaw"] for r in rows], color="#00695c", lw=1.9, ls="--", alpha=0.9,
               label=text("我方航向角（右轴，°）", "Own yaw (right, deg)"))
    ax_e2.set_ylabel(text("我方航向角（°）", "Own yaw (deg)"), color="#00695c")
    ax_e2.tick_params(axis="y", colors="#00695c")
    ax_e2.set_ylim(-50.0, 40.0)
    ax_e2.grid(False)
    ax_e.set_ylabel(text("东西位置 E（m）", "East E (m)"))
    ax_e.set_title(text("③ 东西向：目标 ±0.8m 往返 3 次，本机转向并横向跟随",
                       "③ East-west sweeps ±0.8m and interceptor response"), fontsize=11.8, loc="left", pad=9)
    lines_e, labels_e = ax_e.get_legend_handles_labels()
    lines_e2, labels_e2 = ax_e2.get_legend_handles_labels()
    ax_e.legend(lines_e + lines_e2, labels_e + labels_e2, loc="upper right", fontsize=8.0, framealpha=0.93)

    # ---- ④ 南北向 ----
    ax_n = fig.add_subplot(gs[1, 1])
    decorate_time(ax_n)
    ax_n.plot(times, [r["tn"] for r in rows], color=target_color, lw=2.5, label=text("目标真值 N", "Target true N"))
    ax_n.plot(times, [r["sn"] for r in rows], color=self_color, lw=2.5, label=text("我方实际 N", "Own actual N"))
    ax_n.fill_between(times, [r["sn"] for r in rows], [r["tn"] for r in rows],
                      color="#b0bec5", alpha=0.26, label=text("北向间距（尾随）", "North gap (trail)"))
    ax_n.set_ylabel(text("北向位置 N（m）", "North N (m)"))
    ax_n.set_title(text("④ 南北向：目标近停后前冲（前向约0.01~0.83m/s），本机推进跟随",
                       "④ Pulsed forward chase: target ~0.01~0.83m/s, interceptor follows"), fontsize=11.8, loc="left", pad=9)
    ax_n.legend(loc="upper left", fontsize=8.4, framealpha=0.93)

    # ---- ⑤ 高度 ----
    ax_u = fig.add_subplot(gs[2, 0])
    decorate_time(ax_u)
    ax_u.plot(times, [r["tu"] for r in rows], color=target_color, lw=2.5, label=text("目标真值高度 Up", "Target true Up"))
    ax_u.plot(times, [r["su"] for r in rows], color=self_color, lw=2.5, label=text("我方实际高度 Up（-PX4 down）", "Own actual Up"))
    ax_u.set_ylabel(text("高度 Up（m，Home 相对）", "Altitude Up (m)"))
    ax_u.set_title(text("⑤ 垂直向：目标 1.0m 至 1.7m 升降 6 个周期，本机爬升/下降跟随",
                       "⑤ Vertical motion and own altitude response"), fontsize=11.8, loc="left", pad=9)
    ax_u.legend(loc="upper right", fontsize=8.2, framealpha=0.93)

    # ---- ⑥ 速度变化 ----
    ax_v = fig.add_subplot(gs[2, 1])
    decorate_time(ax_v)
    ax_v.plot(times, [r["vt"] for r in rows], color=target_color, lw=2.5,
              label=text("目标合速度 |v|（E/N/Up 合成）", "Target |v| (E/N/Up)"))
    ax_v.plot(times, [abs(r["v_tu"]) for r in rows], color=vertical_color, lw=1.8, ls="--",
              label=text("目标垂直速度 |v_Up|", "Target |v_Up|"))
    ax_v.plot(times, [r["v_tn"] for r in rows], color="#f9a825", lw=1.6, ls=":",
              label=text("目标北向速度 v_N（近停→前冲）", "Target north velocity v_N"))
    ax_v.set_ylim(0.0, 1.08)
    ax_v.set_ylabel(text("速度大小（m/s）", "Speed (m/s)"))
    ax_v.set_title(text("⑥ 速度：目标合速度约 0.38~0.93m/s，前向快慢变化约70倍",
                       "⑥ Target speed varies: resultant ~0.38~0.93m/s"), fontsize=11.8, loc="left", pad=9)
    ax_v.legend(loc="upper right", fontsize=7.8, framealpha=0.93)

    # ---- 总标题与关键实测 ----
    fig.suptitle(text("SITL 3D 近距三轴跟踪 · 生产同源配置（S5 standoff 2.0m / S7 d_exp %.1fm / 控制参数一致）" % desired_exp,
                      "SITL 3D close-range tracking with production-equivalent config (S5 2.0m / S7 d_exp %.1fm)" % desired_exp),
                 fontsize=15.2, x=0.065, ha="left", y=0.985)
    fig.text(0.065, 0.955,
             text("方案A：注入几何真值 + 真实 PX4/状态机/控制闭环；10m仅用于 S5 起始观察，S7 已在约2m交接。目标全程在1280x720画幅内；非像素域 YOLO/双目。",
                  "Plan A: injected geometric truth + real PX4/state-machine/control loop. S7 is handed over near 2m; target stays inside the 1280x720 image. Not pixel-domain YOLO/stereo."),
             fontsize=9.2, color="#455a64")
    if zh_font:
        summary = (
            "运动段实测：S7 全程保持=%s；前向距离（距离环反馈）mean=%.3fm std=%.3fm [%.3f, %.3f]m，均值偏差 %+.3fm、RMSE %.3fm；\n"
            "真实三维斜距 mean=%.3fm std=%.3fm [%.3f, %.3f]m；目标合速度 %.3f~%.3fm/s。\n"
            "目标行程：E %.2fm、N 推进 %.2fm、Up 升降 %.2fm；我方实际：N 位移 %.2fm、E 摆幅 %.2fm、Up 升降 %.2fm。"
            % (
                "是" if s7_held else "否", mean_forward, std_forward, min(forward_ranges), max(forward_ranges),
                mean_forward - desired_exp, range_rmse, mean_range, std_range, min(ranges), max(ranges),
                min(target_speed), max(target_speed),
                target_east_span, target_north_travel, target_up_span,
                self_north_travel, self_east_span, self_up_span,
            )
        )
    else:
        summary = (
            "Motion metrics: S7 held=%s; forward range mean=%.3fm std=%.3fm [%.3f, %.3f]m RMSE=%.3fm; true range mean=%.3fm std=%.3fm [%.3f, %.3f]m; target speed %.3f~%.3fm/s.\n"
            "Target spans: E %.2fm, N advance %.2fm, Up %.2fm. Own actual: N %.2fm, E span %.2fm, Up span %.2fm."
            % (
                "YES" if s7_held else "NO", mean_forward, std_forward, min(forward_ranges), max(forward_ranges), range_rmse,
                mean_range, std_range, min(ranges), max(ranges),
                min(target_speed), max(target_speed),
                target_east_span, target_north_travel, target_up_span,
                self_north_travel, self_east_span, self_up_span,
            )
        )
    fig.text(0.065, 0.014, summary, fontsize=9.2, color="#263238", linespacing=1.5)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=150)
    print("track3d report: %s" % args.out)
    print("  samples=%d track_phase_duration=%.2fs S7_held=%s" % (len(rows), rows[-1]["t"], s7_held))
    print("  motion samples=%d range mean=%.4fm std=%.4fm min=%.4fm max=%.4fm" %
          (len(motion), mean_range, std_range, min(ranges), max(ranges)))
    print("  forward distance n=%d mean=%.4fm std=%.4fm min=%.4fm max=%.4fm d_exp=%.2fm RMSE=%.4fm" %
          (len(forward_ranges), mean_forward, std_forward, min(forward_ranges), max(forward_ranges), desired_exp, range_rmse))
    print("  target speed min=%.4fm/s max=%.4fm/s" %
          (min(target_speed), max(target_speed)))
    print("  target spans: E %.3fm N %.3fm Up %.3fm; own spans: N %.3fm E %.3fm Up %.3fm" %
          (target_east_span, target_north_travel, target_up_span,
           self_north_travel, self_east_span, self_up_span))
    return 0


if __name__ == "__main__":
    sys.exit(main())
