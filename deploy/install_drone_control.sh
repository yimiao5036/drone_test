#!/usr/bin/env bash
# ============================================================
# 香橙派机载主程序（drone_control）上电自启与远程关机/重启部署脚本
# ============================================================
# 协同机制（与 main.cpp / 65020 type=3/4 配套）：
#   - 上电自启：注册 systemd 服务 drone-control.service（enable）；unit 的
#     ExecStartPre 调用开机启动门禁脚本：只按 /proc/uptime 补足“开机后至少 15 秒”
#     （不依赖网络/NTP；已过开机阶段立即放行，不影响 65020 type=4 重启程序）
#     unit 只依赖 network.target 与本地 mediaMTX，不等 network-online.target，
#     室外无网络时不会被“网络在线”检测/DHCP 等待拖延
#   - 重启程序（65020 type=4）：进程有序停止刷日志后返回退出码 75；
#     systemd 配合 Restart=on-failure + RestartSec=2 在 2s 后拉起全新进程
#     （香橙派系统、SSH 与 MediaMTX 不重启）
#   - 整机关机（65020 type=3）：进程有序停止刷日志后调用免密 poweroff，
#     spdlog::shutdown() + sync() 后再等待 1 秒（给内核/存储留出落盘时间），
#     并返回退出码 0（防止关机前被误拉起）；本脚本配置最小权限 sudoers 白名单
#   - 手动停止（systemctl stop）：发 SIGTERM，进程有序停止并返回 0，不拉起
#
# 用法：
#   sudo bash deploy/install_drone_control.sh
#   sudo bash deploy/install_drone_control.sh --bin /opt/drone_app/drone_control
#   sudo bash deploy/install_drone_control.sh --bin /path/to/drone_control --config /path/to/config.json --user orangepi
#   sudo bash deploy/install_drone_control.sh --uninstall
# ============================================================
set -euo pipefail

SERVICE_NAME="drone-control"
UNIT_PATH="/etc/systemd/system/${SERVICE_NAME}.service"
SUDOERS_PATH="/etc/sudoers.d/${SERVICE_NAME}-poweroff"
STARTUP_GATE_DIR="/usr/local/lib/drone-control"
STARTUP_GATE_PATH="${STARTUP_GATE_DIR}/startup_gate.sh"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
STARTUP_GATE_SRC="${SCRIPT_DIR}/drone_control_startup_gate.sh"

BIN_PATH=""
CONFIG_PATH=""
RUN_USER="${SUDO_USER:-orangepi}"
if [ "${RUN_USER}" = "root" ]; then
  RUN_USER="orangepi"
fi
UNINSTALL=0

usage() {
  cat <<'EOF'
用法:
  sudo bash deploy/install_drone_control.sh [选项]

选项:
  --bin <路径>       指定 drone_control 可执行文件路径
                     （默认按顺序查找: <仓库>/build/drone_control → /opt/drone_app/drone_control）
  --config <路径>    可选，显式传递 --config 给 drone_control
                     （默认不传，由程序按绿色目录规则读取 <程序目录>/config/config.json）
  --user <用户名>    服务运行用户（默认: 当前 sudo 调用者或 orangepi）
  --uninstall        停止、取消自启并删除 systemd 服务、开机启动门禁脚本与 sudoers 规则
  -h, --help         显示本帮助
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --bin)
      [ $# -ge 2 ] || { echo "[ERROR] --bin 缺少参数" >&2; exit 1; }
      BIN_PATH="$2"
      shift 2
      ;;
    --config)
      [ $# -ge 2 ] || { echo "[ERROR] --config 缺少参数" >&2; exit 1; }
      CONFIG_PATH="$2"
      shift 2
      ;;
    --user)
      [ $# -ge 2 ] || { echo "[ERROR] --user 缺少参数" >&2; exit 1; }
      RUN_USER="$2"
      shift 2
      ;;
    --uninstall)
      UNINSTALL=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[ERROR] 未知参数: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

if [ "$(id -u)" -ne 0 ]; then
  echo "[ERROR] 请使用 sudo 运行本脚本，例如: sudo bash $0" >&2
  exit 1
fi

if [ "${UNINSTALL}" -eq 1 ]; then
  echo "[1/3] 停止并禁用 ${SERVICE_NAME}.service"
  systemctl stop "${SERVICE_NAME}" 2>/dev/null || true
  systemctl disable "${SERVICE_NAME}" 2>/dev/null || true
  echo "[2/3] 清理 systemd 单元、开机启动门禁脚本与 sudoers 规则"
  rm -f "${UNIT_PATH}" "${SUDOERS_PATH}" "${STARTUP_GATE_PATH}"
  rmdir "${STARTUP_GATE_DIR}" 2>/dev/null || true
  echo "[3/3] 重新加载 systemd 配置"
  systemctl daemon-reload
  echo "== 卸载完成：已取消开机自启并移除免密关机授权 =="
  exit 0
fi

# 1) 校验运行用户
if ! id "${RUN_USER}" >/dev/null 2>&1; then
  echo "[ERROR] 指定的运行用户不存在: ${RUN_USER}（可用 --user 指定）" >&2
  exit 1
fi
RUN_GROUP="$(id -gn "${RUN_USER}")"

# 1.5) 校验开机启动门禁脚本（安装时复制到 /usr/local/lib，不引用仓库路径）
if [ ! -f "${STARTUP_GATE_SRC}" ]; then
  echo "[ERROR] 缺少开机启动门禁脚本: ${STARTUP_GATE_SRC}" >&2
  exit 1
fi

# 2) 自动查找并校验可执行文件
if [ -z "${BIN_PATH}" ]; then
  if [ -x "${REPO_ROOT}/build/drone_control" ]; then
    BIN_PATH="${REPO_ROOT}/build/drone_control"
  elif [ -x "/opt/drone_app/drone_control" ]; then
    BIN_PATH="/opt/drone_app/drone_control"
  fi
fi

if [ -z "${BIN_PATH}" ] || [ ! -f "${BIN_PATH}" ]; then
  echo "[ERROR] 未找到 drone_control 可执行文件。" >&2
  echo "请先在香橙派编译（cmake -S . -B build && cmake --build build -j6），或通过 --bin 指定路径。" >&2
  exit 1
fi
BIN_PATH="$(readlink -f "${BIN_PATH}")"
chmod +x "${BIN_PATH}"
BIN_DIR="$(dirname "${BIN_PATH}")"

EXEC_START="${BIN_PATH}"
if [ -n "${CONFIG_PATH}" ]; then
  if [ ! -f "${CONFIG_PATH}" ]; then
    echo "[ERROR] 指定的配置文件不存在: ${CONFIG_PATH}" >&2
    exit 1
  fi
  CONFIG_PATH="$(readlink -f "${CONFIG_PATH}")"
  EXEC_START="${BIN_PATH} --config ${CONFIG_PATH}"
fi

echo "[1/6] 校验设备访问组（video / dialout）: user=${RUN_USER}"
for grp in video dialout; do
  if getent group "${grp}" >/dev/null 2>&1; then
    usermod -aG "${grp}" "${RUN_USER}" || true
  fi
done

echo "[2/6] 写入最小权限免密关机授权 ${SUDOERS_PATH}"
TMP_SUDOERS="$(mktemp)"
cat > "${TMP_SUDOERS}" <<EOF
# 由 deploy/install_drone_control.sh 自动生成：
# 仅允许机载程序运行用户在地面站 65020 type=3（整机关机）安全校验通过后无密码执行 poweroff。
${RUN_USER} ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff, /bin/systemctl poweroff, /usr/sbin/poweroff, /sbin/poweroff
EOF
chmod 0440 "${TMP_SUDOERS}"
if command -v visudo >/dev/null 2>&1; then
  if ! visudo -cf "${TMP_SUDOERS}"; then
    rm -f "${TMP_SUDOERS}"
    echo "[ERROR] sudoers 语法校验失败，已中止安装" >&2
    exit 1
  fi
fi
mv "${TMP_SUDOERS}" "${SUDOERS_PATH}"
chown root:root "${SUDOERS_PATH}"
chmod 0440 "${SUDOERS_PATH}"

echo "[3/6] 安装开机启动门禁脚本 ${STARTUP_GATE_PATH}"
install -d -m 0755 "${STARTUP_GATE_DIR}"
install -m 0755 -o root -g root "${STARTUP_GATE_SRC}" "${STARTUP_GATE_PATH}"

echo "[4/6] 写入 systemd 服务单元 ${UNIT_PATH}"
cat > "${UNIT_PATH}" <<EOF
[Unit]
Description=Drone Control Onboard Service (drone_test)
# 只依赖基础网络目标与本地 mediaMTX（本地 RTSP 转发），不等 network-online.target：
# 室外无网络时不被在线检测/DHCP 等待拖延；启动时机由下方 ExecStartPre 门禁按 /proc/uptime 控制
After=network.target mediamtx.service
Wants=network.target mediamtx.service
StartLimitIntervalSec=60
StartLimitBurst=10

[Service]
Type=simple
User=${RUN_USER}
Group=${RUN_GROUP}
SupplementaryGroups=video dialout
WorkingDirectory=${BIN_DIR}
# 开机后至少运行 15 秒才启动（只按 /proc/uptime 等待，不依赖网络/NTP 或系统墙钟；
# 已过开机阶段立即放行，65020 type=4 重启程序不会额外等待）
ExecStartPre=${STARTUP_GATE_PATH}
ExecStart=${EXEC_START}
Restart=on-failure
RestartSec=2
TimeoutStopSec=15
KillSignal=SIGTERM
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

echo "[5/6] 启用开机自启并立即启动服务"
systemctl daemon-reload
systemctl enable "${SERVICE_NAME}"
systemctl restart "${SERVICE_NAME}"

echo "[6/6] 服务状态检查"
systemctl status "${SERVICE_NAME}" --no-pager || true

echo ""
echo "== 安装完成 =="
echo "可执行文件 : ${BIN_PATH}"
echo "运行目录   : ${BIN_DIR}"
echo "运行用户   : ${RUN_USER} (${RUN_GROUP}, 附加组: video dialout)"
echo "启动命令   : ${EXEC_START}"
echo "开机门禁   : ${STARTUP_GATE_PATH}（开机不足 15 秒时等待，不依赖网络）"
echo "免密关机   : ${SUDOERS_PATH}"
echo ""
echo "常用运维命令："
echo "  查看实时日志 : journalctl -u ${SERVICE_NAME} -f"
echo "  查看服务状态 : sudo systemctl status ${SERVICE_NAME}"
echo "  手动重启程序 : sudo systemctl restart ${SERVICE_NAME}"
echo "  临时停止程序 : sudo systemctl stop ${SERVICE_NAME}"
echo "  取消开机自启 : sudo systemctl disable ${SERVICE_NAME}"
echo "  完全卸载服务 : sudo bash deploy/install_drone_control.sh --uninstall"
