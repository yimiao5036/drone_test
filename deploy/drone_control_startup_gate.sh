#!/bin/sh
# ============================================================
# 香橙派机载主程序开机启动门禁（systemd ExecStartPre）
# ============================================================
# 只按开机后经过的单调时间等待，不依赖网络、NTP 或系统墙钟：
#   - 开机不足 DRONE_STARTUP_MIN_UPTIME_SEC（默认 15 秒）时补足等待；
#   - 已超过该时长（例如远程重启程序）立即放行，不增加额外延迟。
# 室外无网络、RTC 无电池时墙钟可能接近上次关机时间或与真实时间不符，
# 无法靠等待解决；运行会话的区分以日志运行编号与首/尾“运行会话开始/结束”标记为准。
# 可选环境变量：
#   DRONE_STARTUP_MIN_UPTIME_SEC  最小开机秒数（默认 15，非负整数）
#   DRONE_STARTUP_UPTIME_FILE     开机时长来源文件（默认 /proc/uptime，测试用）
# 输出直接进入 systemd journal：journalctl -u drone-control -b
# ============================================================
set -u

MIN_UPTIME_SEC="${DRONE_STARTUP_MIN_UPTIME_SEC:-15}"
UPTIME_FILE="${DRONE_STARTUP_UPTIME_FILE:-/proc/uptime}"

case "${MIN_UPTIME_SEC}" in
    ''|*[!0-9]*)
        echo "[drone-control][startup-gate] 非法的 DRONE_STARTUP_MIN_UPTIME_SEC=${MIN_UPTIME_SEC}，按 15 秒处理" >&2
        MIN_UPTIME_SEC=15
        ;;
esac

# /proc/uptime 第一列形如 "1234.56"；直接丢弃小数部分（向下取整），
# 后续按整秒补足，保证实际等待不少于 MIN_UPTIME_SEC。
uptime_raw=""
if [ -r "${UPTIME_FILE}" ]; then
    IFS= read -r uptime_raw < "${UPTIME_FILE}" || true
fi
uptime_sec="${uptime_raw%%.*}"

case "${uptime_sec}" in
    ''|*[!0-9]*)
        # 读不到开机时长时不阻塞开机，避免门禁本身成为启动故障点。
        echo "[drone-control][startup-gate] 无法读取 ${UPTIME_FILE} 的开机时长，跳过等待"
        exit 0
        ;;
esac

if [ "${uptime_sec}" -ge "${MIN_UPTIME_SEC}" ]; then
    echo "[drone-control][startup-gate] 开机已 ${uptime_sec}s（>= ${MIN_UPTIME_SEC}s），直接启动"
    exit 0
fi

wait_sec=$((MIN_UPTIME_SEC - uptime_sec))
echo "[drone-control][startup-gate] 开机仅 ${uptime_sec}s，等待 ${wait_sec}s 后启动（不依赖网络/NTP）"
# sleep 被中断（systemd 取消启动/收到信号）时直接退出，不继续放行程序。
sleep "${wait_sec}" || exit 1
echo "[drone-control][startup-gate] 等待完成，允许启动程序"
exit 0
