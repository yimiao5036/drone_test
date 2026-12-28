#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 track3d 距离环 PID 整定的 summary.json + 原始 CSV 画成中文四联对比图。

只读分析；不参与控制、不修改任何配置。输入为本地整定目录的 summary.json
（默认 .tmp/pid_tune/summary.json，或 --summary 指定的同类文件）；原始运行产物不入库。
"""
import argparse
import csv
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager


def chinese_font():
    for path in ("/mnt/c/Windows/Fonts/simhei.ttf", "/mnt/c/Windows/Fonts/msyh.ttc",
                 "/mnt/c/Windows/Fonts/Deng.ttf"):
        if os.path.exists(path):
            try:
                font_manager.fontManager.addfont(path)
                return font_manager.FontProperties(fname=path).get_name()
            except Exception:
                pass
    return None


def read_distance_curve(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8", newline="")))
    track = [r for r in rows if r.get("phase") == "track3d"]
    t0 = float(track[0]["t_ms"])
    ts, fs = [], []
    for r in track:
        if r.get("distance_valid") != "1":
            continue
        try:
            ts.append((float(r["t_ms"]) - t0) / 1000.0)
            fs.append(float(r["distance_m"]))
        except ValueError:
            pass
    return ts, fs


def main():
    parser = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(here))
    default = os.path.join(repo, ".tmp", "pid_tune")
    parser.add_argument("--summary", default=os.path.join(default, "summary.json"))
    parser.add_argument("--out", default=os.path.join(default, "pid_tuning_report.png"))
    args = parser.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    root = os.path.dirname(os.path.abspath(args.summary))
    data = json.load(open(args.summary, encoding="utf-8"))
    runs = {r["label"]: r for r in data["runs"]}
    font = chinese_font()
    if font:
        plt.rcParams["font.family"] = font
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["font.size"] = 10

    fig = plt.figure(figsize=(16, 12.2), dpi=145)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.08, 1.12], hspace=0.36, wspace=0.34,
                          left=0.185, right=0.975, top=0.885, bottom=0.075)
    ax_time = fig.add_subplot(gs[0, :])
    ax_bar = fig.add_subplot(gs[1, 0])
    ax_trade = fig.add_subplot(gs[1, 1])

    # ---- 上：同一轨迹下不同 PID 的前向距离时间响应 ----
    curves = [
        ("B0", "生产基线 Kp1.0 Ki.25 Kd.1", "#111827", "-", 2.1),
        ("D06", "只加阻尼 Kd=.6", "#2563eb", "-", 1.45),
        ("P140", "Kp=1.4", "#0d9488", "-", 1.5),
        ("P180_rep", "推荐 Kp=1.8（复跑）", "#15803d", "-", 2.3),
        ("P200", "Kp=2.0", "#d97706", "-", 1.55),
        ("P240", "Kp=2.4（过激）", "#dc2626", "--", 1.55),
    ]
    ax_time.axhspan(2.0 - 0.3, 2.0 + 0.3, color="#86efac", alpha=0.25, label="±0.3m 参考带")
    ax_time.axhline(2.0, color="#111827", lw=1.0, ls=":", alpha=0.8)
    for label, desc, color, ls, lw in curves:
        run = runs[label]
        ts, fs = read_distance_curve(os.path.join(root, "runs", run["run_dir"], "track3d_tune.csv"))
        # 显示完整跟踪段（含前2s悬停、36s三轴机动、最后6s停稳）。
        ax_time.plot(ts, fs, color=color, ls=ls, lw=lw, label=desc, alpha=0.94)
    for x, text in ((0, "悬停"), (2, "三轴复合机动 36s：前冲/减速、横摆、升降同步"), (38, "停稳")):
        ax_time.axvline(x, color="#94a3b8", lw=0.7, ls="--", alpha=0.55)
    ax_time.text(1.0, 0.90, "悬停", ha="center", fontsize=9, color="#475569")
    ax_time.text(41.0, 0.90, "停稳", ha="center", fontsize=9, color="#475569")
    ax_time.set_xlim(-0.4, 44.3)
    ax_time.set_ylim(0.85, 2.98)
    ax_time.set_xlabel("S7 跟踪阶段时间 (s)（同一目标真值轨迹，仅距离环 PID 参数不同）")
    ax_time.set_ylabel("双目前向距离反馈 (m)")
    ax_time.set_title("A. 距离响应对比：±0.3m 带内占比 34.5%→74%，Kp 过高反伤内环", loc="left", fontsize=13, weight="bold")
    ax_time.grid(True, alpha=0.25)
    ax_time.legend(loc="upper right", ncol=4, fontsize=9, framealpha=0.92)

    # ---- 左下：全部候选的距离标准差 ----
    order = [
        ("B0", "基线 Kp1.0/Ki.25/Kd.1", "baseline"),
        ("D06", "D06  Kd=.6", "kd"),
        ("D10", "D10  Kd=1.0", "kd"),
        ("I012", "I012 Ki=.12", "ki"),
        ("I040", "I040 Ki=.40", "ki"),
        ("P120", "P120 Kp=1.2", "kp"),
        ("P140", "P140 Kp=1.4", "kp"),
        ("P180_rep", "P180 Kp=1.8 复跑", "best"),
        ("P200", "P200 Kp=2.0", "kp"),
        ("P240", "P240 Kp=2.4", "bad"),
        ("P14D03", "P140+Kd.3", "combo"),
        ("P18D03", "P180+Kd.3 未过画幅", "combo_fail"),
    ]
    colors = {"baseline": "#64748b", "kd": "#f59e0b", "ki": "#8b5cf6", "kp": "#3b82f6",
              "best": "#15803d", "bad": "#dc2626", "combo": "#14b8a6", "combo_fail": "#b91c1c"}
    ylabels, values, cs = [], [], []
    for label, name, cat in reversed(order):
        r = runs[label]
        ylabels.append(name)
        values.append(r["fwd"]["std"])
        cs.append(colors[cat])
    bars = ax_bar.barh(ylabels, values, color=cs, alpha=0.9, height=0.68)
    for bar, val in zip(bars, values):
        ax_bar.text(val + 0.006, bar.get_y() + bar.get_height() / 2, f"{val:.3f}", va="center", fontsize=9)
    ax_bar.axvline(runs["B0"]["fwd"]["std"], color="#64748b", ls=":", lw=1.2)
    ax_bar.set_xlim(0, 0.56)
    ax_bar.set_xlabel("运动段前向距离标准差 (m)，越小越好")
    ax_bar.set_title("B. 距离标准差：Kp 最有效，Ki 无效或变差，Kd 改善有限", loc="left", fontsize=11.5, weight="bold")
    ax_bar.grid(True, axis="x", alpha=0.25)

    # ---- 右下：距离稳定 vs 指令-实际速度跟踪代价 ----
    trade = [
        ("B0", "基线", "#111827"), ("D06", "Kd.6", "#f59e0b"), ("D10", "Kd1.0", "#d97706"),
        ("P140", "Kp1.4", "#14b8a6"), ("P180", "Kp1.8 #1", "#15803d"),
        ("P180_rep", "Kp1.8 复跑", "#22c55e"), ("P200", "Kp2.0", "#2563eb"), ("P240", "Kp2.4", "#dc2626"),
    ]
    for label, name, color in trade:
        r = runs[label]
        x = r["rms_cmd_minus_ach"]
        y = r["fwd"]["std"]
        marker = "*" if label in ("P180", "P180_rep") else "o"
        ax_trade.scatter([x], [y], s=180 if marker == "*" else 62, c=color, marker=marker, edgecolors="white", linewidths=0.7, zorder=3)
        if label in ("P180", "P180_rep"):
            continue
        dx, dy, ha = 0.009, 0.006, "left"
        if label == "P240":
            dx, dy, ha = -0.012, 0.0, "right"
        ax_trade.annotate(f"{name}\n({x:.3f}, {y:.3f})", (x, y), xytext=(x + dx, y + dy), textcoords="data",
                          fontsize=8.5, ha=ha, color=color)
    ax_trade.annotate("Kp=1.8 两次独立实跑\n(x 0.322~0.328，y 0.244~0.247)",
                      xy=(0.325, 0.2453), xytext=(0.292, 0.272),
                      textcoords="data", fontsize=8.5, ha="left", color="#15803d",
                      arrowprops=dict(arrowstyle="->", color="#15803d", lw=0.9, shrinkA=0, shrinkB=3))
    ax_trade.axvspan(0.30, 0.37, color="#dcfce7", alpha=0.55, zorder=0)
    ax_trade.set_xlim(0.29, 0.57)
    ax_trade.set_ylim(0.19, 0.49)
    ax_trade.set_xlabel("指令前向速度与PX4实际前向速度的跟踪RMS (m/s)，越小越好")
    ax_trade.set_ylabel("前向距离标准差 (m)，越小越好")
    ax_trade.set_title("C. 推荐 Kp=1.8：距离更稳，实际速度跟随不恶化；更高增益代价上升", loc="left", fontsize=11.3, weight="bold")
    ax_trade.grid(True, alpha=0.25)
    ax_trade.text(0.30, 0.197, "左下角更好；绿色星为推荐候选（两次实跑）", fontsize=8.5, color="#166534")
    fig.suptitle("S7 距离环 PID 整定仿真对比（生产同源2m / 三轴复合机动 / 理想几何注入；仅改距离环 PID）",
                 fontsize=15.5, weight="bold", y=0.972)
    fig.text(0.185, 0.927, "每轮干净重启 SITL、相同目标真值；统计窗口为三轴机动36s，约720条20Hz CSV样本；所有PASS运行未出现指令饱和。整定实验时生产配置未改，最终仅将生产Kp写为1.8。",
                fontsize=9.5, color="#475569")
    fig.savefig(args.out, dpi=145)
    print("saved", args.out)


if __name__ == "__main__":
    main()
