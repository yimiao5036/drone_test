#!/usr/bin/env bash
# =============================================================================
# tools/verify.sh —— 分层验证与质量体检入口（WSL2 Ubuntu 24.04）
#
# 用途：
#   1. 日常开发按 git 改动精准测试或只跑快测/单模块（秒级反馈，不再每次全量干等）；
#   2. 一键跑 ASan+UBSan、TSan、gcov/lcov 覆盖率体检与提交前全量门禁。
#
# 用法：
#   ./tools/verify.sh --changed           # 按 git 改动推导受影响模块并并行测试
#   ./tools/verify.sh --fast              # 仅跑 fast 标签测试（含 PBT，几秒级）
#   ./tools/verify.sh --pbt               # 仅跑基于安全不变量的随机状态测试
#   ./tools/verify.sh --module <label>    # 仅跑指定 CTest 标签（如 state_machine）
#   ./tools/verify.sh --full              # 提交前完整门禁：编译 + 并行全量 ctest + check_docs + check_rules
#   ./tools/verify.sh --asan [label]      # 独立 build-asan 目录启用 ASan+UBSan 测试
#   ./tools/verify.sh --tsan [label]      # 独立 build-tsan 目录启用 TSan 并发检测
#   ./tools/verify.sh --coverage [label]  # 独立 build-cov 目录采集行/分支覆盖率
# =============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

JOBS="${JOBS:-$(nproc)}"
SAN_TEST_JOBS="${SAN_TEST_JOBS:-4}"
BUILD_DIR="${BUILD_DIR:-build}"

usage() {
    sed -n '3,20p' "$0" | sed 's/^# \{0,1\}//'
}

cmake_common_args() {
    local dir="$1"
    local args=(-S . -B "$dir")
    # 仅在新建目录时选择 Ninja + ccache，避免与已有 Makefiles 目录冲突
    if [[ ! -f "$dir/CMakeCache.txt" ]]; then
        if command -v ninja >/dev/null 2>&1; then
            args+=(-G Ninja)
        fi
        if command -v ccache >/dev/null 2>&1; then
            args+=(-DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
        fi
    fi
    printf '%s\n' "${args[@]}"
}

ensure_configured() {
    local dir="$1"
    shift
    local cfg_args=()
    while IFS= read -r line; do
        cfg_args+=("$line")
    done < <(cmake_common_args "$dir")
    cmake "${cfg_args[@]}" "$@"
}

build_and_test_label() {
    local dir="$1"
    local label_regex="$2"
    local test_jobs="${3:-$JOBS}"
    cmake --build "$dir" -j"$JOBS"
    if [[ -z "$label_regex" ]]; then
        ctest --test-dir "$dir" -j"$test_jobs" --output-on-failure
    else
        echo "[verify] 运行标签匹配: -L '${label_regex}' (并行=${test_jobs})"
        ctest --test-dir "$dir" -L "$label_regex" -j"$test_jobs" --output-on-failure
    fi
}

detect_changed_labels() {
    python3 - <<'PY'
import subprocess

cmds = [
    ["git", "-c", "core.quotepath=false", "diff", "--name-only"],
    ["git", "-c", "core.quotepath=false", "diff", "--cached", "--name-only"],
    ["git", "-c", "core.quotepath=false", "ls-files", "--others", "--exclude-standard"],
]
files = set()
for cmd in cmds:
    out = subprocess.run(cmd, capture_output=True, text=True, check=False).stdout
    files.update(line.strip() for line in out.splitlines() if line.strip())

if not files:
    print("FAST")
    raise SystemExit(0)

# 改动公共类型或顶层构建脚本时回归全量
full_triggers = ("include/common/types.h", "include/common/topic.h", "CMakeLists.txt")
for f in files:
    if f in full_triggers:
        print("FULL")
        raise SystemExit(0)

mapping = [
    ("state_machine/", {"state_machine"}),
    ("control/", {"control", "state_machine"}),
    ("communication/", {"communication", "control"}),
    ("perception/", {"perception"}),
    ("video/", {"video"}),
    ("video_transmission/", {"video_transmission"}),
    ("health/", {"health"}),
    ("config/", {"config", "application"}),
    ("application/", {"application", "skeleton"}),
    ("common/", {"common"}),
    ("tools/probes/px4_link_smoke.cpp", {"tools"}),
]

labels = set()
for f in files:
    for key, mods in mapping:
        if key in f:
            labels.update(mods)

if not labels:
    print("FAST")
else:
    print("|".join(sorted(labels)))
PY
}

cmd="${1:-}"
shift || true

case "$cmd" in
    --changed)
        ensure_configured "$BUILD_DIR"
        regex="$(detect_changed_labels)"
        if [[ "$regex" == "FULL" ]]; then
            echo "[verify] 检测到公共基础文件或 CMakeLists.txt 变更，执行全量并行回归"
            build_and_test_label "$BUILD_DIR" ""
        elif [[ "$regex" == "FAST" ]]; then
            echo "[verify] 无核心 C++ 改动或仅非核心文件，执行 fast 标签回归"
            build_and_test_label "$BUILD_DIR" "^fast$"
        else
            echo "[verify] 根据 git 改动精准回归模块: ${regex}"
            build_and_test_label "$BUILD_DIR" "^(${regex})$"
        fi
        ;;
    --fast)
        ensure_configured "$BUILD_DIR"
        build_and_test_label "$BUILD_DIR" "^fast$"
        ;;
    --pbt)
        ensure_configured "$BUILD_DIR"
        build_and_test_label "$BUILD_DIR" "^pbt$"
        ;;
    --module)
        mod="${1:-}"
        if [[ -z "$mod" ]]; then
            echo "缺少模块标签，例如: ./tools/verify.sh --module state_machine" >&2
            exit 2
        fi
        mod="${mod//,/|}"
        ensure_configured "$BUILD_DIR"
        build_and_test_label "$BUILD_DIR" "^(${mod})$"
        ;;
    --full)
        ensure_configured "$BUILD_DIR"
        build_and_test_label "$BUILD_DIR" ""
        python3 tools/check_docs.py
        python3 tools/check_rules.py
        python3 tools/check_docs.py --changed
        ;;
    --asan)
        label="${1:-}"
        label="${label//,/|}"
        ensure_configured "build-asan" -DDRONE_ENABLE_ASAN_UBSAN=ON
        export ASAN_OPTIONS="${ASAN_OPTIONS:-detect_leaks=1:halt_on_error=1:abort_on_error=1}"
        export UBSAN_OPTIONS="${UBSAN_OPTIONS:-print_stacktrace=1:halt_on_error=1}"
        if [[ -n "$label" ]]; then
            build_and_test_label "build-asan" "^(${label})$" "$SAN_TEST_JOBS"
        else
            build_and_test_label "build-asan" "" "$SAN_TEST_JOBS"
        fi
        ;;
    --tsan)
        # 默认优先跑并发热点模块；传 all 可跑全量。
        # Linux 6.x / WSL2 高熵 mmap ASLR 会触发 GCC TSan unexpected memory mapping，
        # 自动通过 setarch -R 仅对当前命令关闭 ASLR。
        label="${1:-communication,state_machine,control,health,common,perception}"
        label="${label//,/|}"
        ensure_configured "build-tsan" -DDRONE_ENABLE_TSAN=ON
        export TSAN_OPTIONS="${TSAN_OPTIONS:-halt_on_error=1:second_deadlock_stack=1}"
        tsan_prefix=()
        if command -v setarch >/dev/null 2>&1; then
            tsan_prefix=(setarch "$(uname -m)" -R)
        fi
        "${tsan_prefix[@]}" cmake --build "build-tsan" -j"$JOBS"
        if [[ "$label" == "all" ]]; then
            "${tsan_prefix[@]}" ctest --test-dir "build-tsan" -j"$SAN_TEST_JOBS" --output-on-failure
        else
            echo "[verify] TSan 运行标签匹配: -L '^(${label})$' (并行=${SAN_TEST_JOBS})"
            "${tsan_prefix[@]}" ctest --test-dir "build-tsan" -L "^(${label})$" -j"$SAN_TEST_JOBS" --output-on-failure
        fi
        ;;
    --coverage)
        label="${1:-}"
        label="${label//,/|}"
        ensure_configured "build-cov" -DDRONE_ENABLE_COVERAGE=ON
        cmake --build "build-cov" -j"$JOBS"
        find "build-cov" -name "*.gcda" -delete
        # gcov 写 .gcda 非并发安全，且 GCC 13 + Ubuntu 24.04 lcov 2.0 易出现版本错位；
        # 采用串行运行被测二进制（或 -j1）+ GCC 原生 gcov -b -n 精准解析行与分支覆盖率。
        if [[ -n "$label" ]]; then
            ctest --test-dir "build-cov" -L "^(${label})$" -j1 --output-on-failure
        else
            ctest --test-dir "build-cov" -j1 --output-on-failure
        fi
        python3 - "$ROOT" <<'PY'
import glob
import os
import re
import subprocess
import sys

root = os.path.abspath(sys.argv[1])
gcno_files = sorted(glob.glob(os.path.join(root, "build-cov", "CMakeFiles", "drone_*.dir", "src", "**", "*.gcno"), recursive=True))
if not gcno_files:
    print("未找到项目 .gcno 覆盖率文件")
    raise SystemExit(1)

file_re = re.compile(r"^File '(.+)'$")
lines_re = re.compile(r"^Lines executed:([0-9.]+)% of (\d+)$")
branch_re = re.compile(r"^Taken at least once:([0-9.]+)% of (\d+)$")

records = {}
for gcno in gcno_files:
    res = subprocess.run(
        ["gcov", "-b", "-n", gcno],
        cwd=os.path.join(root, "build-cov"),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    cur_file = None
    for line in res.stdout.splitlines():
        m = file_re.match(line.strip())
        if m:
            path = os.path.abspath(m.group(1))
            if path.startswith(os.path.join(root, "src") + os.sep):
                cur_file = os.path.relpath(path, root)
                records.setdefault(cur_file, {"lines_pct": 0.0, "lines_tot": 0, "br_pct": 0.0, "br_tot": 0})
            else:
                cur_file = None
            continue
        if cur_file is None:
            continue
        lm = lines_re.match(line.strip())
        if lm:
            pct, tot = float(lm.group(1)), int(lm.group(2))
            if tot > records[cur_file]["lines_tot"]:
                records[cur_file]["lines_pct"] = pct
                records[cur_file]["lines_tot"] = tot
            continue
        bm = branch_re.match(line.strip())
        if bm:
            pct, tot = float(bm.group(1)), int(bm.group(2))
            if tot > records[cur_file]["br_tot"]:
                records[cur_file]["br_pct"] = pct
                records[cur_file]["br_tot"] = tot

active = [(f, r) for f, r in records.items() if r["lines_pct"] > 0.0]
active.sort(key=lambda x: (x[1]["lines_pct"], x[1]["br_pct"]))

tot_l = sum(r["lines_tot"] for _, r in active)
hit_l = sum(round(r["lines_tot"] * r["lines_pct"] / 100.0) for _, r in active)
tot_b = sum(r["br_tot"] for _, r in active)
hit_b = sum(round(r["br_tot"] * r["br_pct"] / 100.0) for _, r in active)

print("\n==================== 项目源码真实行/分支覆盖率（gcov） ====================")
print(f"{'源文件':<48} {'行覆盖':>12} {'总行':>6} {'分支命中':>12} {'总分支':>7}")
print("-" * 92)
for f, r in active:
    print(f"{f:<48} {r['lines_pct']:>10.1f}% {r['lines_tot']:>6d} {r['br_pct']:>10.1f}% {r['br_tot']:>7d}")
print("-" * 92)
if tot_l > 0 and tot_b > 0:
    print(f"{'已测文件汇总':<48} {100.0*hit_l/tot_l:>10.1f}% {tot_l:>6d} {100.0*hit_b/tot_b:>10.1f}% {tot_b:>7d}")
PY
        ;;
    -h|--help|"")
        usage
        ;;
    *)
        echo "未知参数: $cmd" >&2
        usage >&2
        exit 2
        ;;
esac
