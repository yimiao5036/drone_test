#!/usr/bin/env bash
# -*- coding: utf-8 -*-
# ============================================================================
# SITL 3D 可见目标跟踪演示（方案 A）一键入口 —— 仅仿真，不接触真实飞机。
#
# 做什么：用 WSLg 拉起 Gazebo 3D 窗口；红色目标机由 track3d_target_bridge.py
#         按注入真值做三轴复合机动，并自动生成高对比棋盘格地面 + 彩色灯柱参照；
#         px4_link_smoke 的 track3d 剧本驱动真实 PX4/状态机/控制器闭环；数据与
#         Gazebo 位姿回读写到输出目录；运行结束（含失败/中断）自动关闭仿真与窗口。
# 配置：继承生产 config.json（优先），仅把 PX4 改为 UDP、关闭实物雷达；
#        S5 standoff=2.0m / S7 d_exp=2.0m 及控制参数与生产一致，不再使用整定用 10m。
# 不做什么：不送 Gazebo 相机画面进 YOLO/双目（不是像素在环）；不改生产配置。
#
# 用法（WSL2 Ubuntu 24.04，仓库根目录）：
#   bash tools/sitl/sitl_track3d.sh
#   SITL_GUI=0 bash tools/sitl/sitl_track3d.sh      # 无界面自检（不看 3D 窗口）
#   SITL_TRACK3D_DURATION=180 bash tools/sitl/sitl_track3d.sh
# 可选环境变量：
#   SITL_TRACK3D_OUT_DIR   输出目录（默认 /tmp/sitl_harness/track3d_latest）
#   SITL_TRACK3D_DURATION  工具墙钟时长秒（默认 150；GUI 软件渲染慢时加大）
#   SITL_TRACK3D_PORT      真值 UDP 端口（默认 47635）
#   SITL_TRACK3D_CONFIG    仅整定时的可选配置覆盖（默认 config/px4_sitl_track3d.json；
#                          务必为继承它的 SITL 专用配置，禁止指向实机配置）
#   LOG_DIR                与 sitl_harness.sh 相同（默认 /tmp/sitl_harness）
#   SITL_TRACK3D_KEEP_RUNNING=1  跑完不自动关闭（仅调试用；会持续占用渲染资源）
#
# 观看：3D 窗口在 Windows 桌面（标题 Gazebo Sim）。默认退出时自动 stop；若中途
#       手动中止（Ctrl+C / 关闭 tmux）也会走清理。异常残留可手动执行
#       bash tools/sitl/sitl_harness.sh stop
# ============================================================================
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$SCRIPT_DIR/../.." && pwd)"
OUT_DIR="${SITL_TRACK3D_OUT_DIR:-/tmp/sitl_harness/track3d_latest}"
# 每次演示的 harness 日志与输出同目录，避免沿用上一次残留的 px4.log/桥进程；
# 需要与既有一键 harness 共用日志时可显式传入 LOG_DIR=/tmp/sitl_harness。
LOG_DIR="${LOG_DIR:-$OUT_DIR/logs}"
DURATION="${SITL_TRACK3D_DURATION:-150}"
CONFIG="${SITL_TRACK3D_CONFIG:-$REPO/config/px4_sitl_track3d.json}"

mkdir -p "$OUT_DIR" "$LOG_DIR"
export SITL_GUI="${SITL_GUI:-1}"
export LOG_DIR
export SITL_TRACK3D_TRACE_CSV="$OUT_DIR/gazebo_pose.csv"
export SITL_TRACK3D_PORT="${SITL_TRACK3D_PORT:-47635}"

# 无论演示成功、失败还是被中断，都关闭 PX4/Gazebo/GCS/目标机桥，避免 3D 软件
# 渲染进程继续占用 CPU/GPU 拖慢整机。只清理本脚本启动的 SITL 进程，不触碰实机。
cleanup() {
    local rc=$?
    trap - EXIT INT TERM HUP
    if [ "${SITL_TRACK3D_KEEP_RUNNING:-0}" = "1" ]; then
        echo "[track3d] SITL_TRACK3D_KEEP_RUNNING=1：保留仿真进程/3D 窗口；看完请执行 bash tools/sitl/sitl_harness.sh stop"
        exit "$rc"
    fi
    echo "[track3d] 演示结束（退出码 $rc），自动关闭 PX4 / Gazebo / GCS / 目标机桥..."
    bash "$REPO/tools/sitl/sitl_harness.sh" stop >/dev/null 2>&1 || true
    # 给 Gazebo GUI 一点时间完全退出；仍残留则仅终止本演示的仿真进程。
    local i
    for i in 1 2 3 4; do
        pgrep -f '[p]x4_sitl_default/bin/px4|[g]z sim|^python3 .*track3d_target_bridge\.py' >/dev/null 2>&1 || break
        sleep 0.5
    done
    if pgrep -f '[p]x4_sitl_default/bin/px4|[g]z sim|^python3 .*track3d_target_bridge\.py' >/dev/null 2>&1; then
        pkill -TERM -f '[p]x4_sitl_default/bin/px4' 2>/dev/null || true
        pkill -TERM -f '[g]z sim' 2>/dev/null || true
        pkill -TERM -f '^python3 .*track3d_target_bridge\.py' 2>/dev/null || true
        sleep 1
        pkill -KILL -f '[p]x4_sitl_default/bin/px4' 2>/dev/null || true
        pkill -KILL -f '[g]z sim' 2>/dev/null || true
        pkill -KILL -f '^python3 .*track3d_target_bridge\.py' 2>/dev/null || true
    fi
    if pgrep -f '[p]x4_sitl_default/bin/px4|[g]z sim|^python3 .*track3d_target_bridge\.py' >/dev/null 2>&1; then
        echo "[track3d][警告] 仍有仿真进程未退出，请查看 ps 或执行 bash tools/sitl/sitl_harness.sh stop"
    else
        echo "[track3d] 已确认 PX4 / Gazebo / 目标机桥全部退出，3D 窗口已关闭"
    fi
    exit "$rc"
}
trap cleanup EXIT INT TERM HUP

echo "[track3d] 输出目录: $OUT_DIR"
echo "[track3d] 配置: $CONFIG"
echo "[track3d] SITL_GUI=$SITL_GUI（1=桌面 3D 窗口；0=无界面） 时长=${DURATION}s 端口=$SITL_TRACK3D_PORT"
echo "[track3d] 说明：方案 A，红色目标机是注入真值的 3D 可视化，不代表 YOLO/双目相机识别；三轴复合机动 + 棋盘格/灯柱参照。"

bash "$REPO/tools/sitl/sitl_harness.sh" smoke \
    --config "$CONFIG" \
    --duration "$DURATION" \
    --sitl-stage4-tune --tune-script track3d \
    --tune-csv "$OUT_DIR/track3d_tune.csv"
rc=$?
echo "[track3d] px4_link_smoke 退出码=$rc"
echo "[track3d] 曲线 CSV: $OUT_DIR/track3d_tune.csv"
echo "[track3d] Gazebo 位姿回读: $OUT_DIR/gazebo_pose.csv"
echo "[track3d] 桥日志: $LOG_DIR/track3d_bridge.log；工具日志: $LOG_DIR/smoke_*.log"
# 正常返回后由 EXIT trap 自动清理并保留退出码。
exit "$rc"
