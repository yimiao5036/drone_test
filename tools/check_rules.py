#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仓库硬规则自动检查（零第三方依赖，Python 3 标准库）。

规则清单见 AGENTS.md §2/§4/§5 与 docs/合作开发规范.md §12.1：
  config-safety            默认配置安全红线；禁止生产代码 DO_SET_MODE(HOLD 4/3)
                           与除地面中止点外的 400 DISARM
  enable-control-isolation 禁止生产代码读取/分支 enable_control
  shadow-module-removed    已删除的历史视觉跟踪观测模块不得以文件/目标/引用重现
  observation-boundary     观测模块不得直接依赖/接入控制器
  lf-line-endings          非 third_party 文本文件必须为 LF
  tracked-local-artifacts  本地仿真图片/CSV 证据目录与运行产物不得纳入版本库
  docs-consistency         文档入口/现行契约保留/基线一致/相对链接无断链

用法：
  python3 tools/check_rules.py
  python3 tools/check_rules.py --list
  python3 tools/check_rules.py --rule config-safety

退出码：0=全部通过；1=存在失败；2=规则名/命令行错误。
支持从任意 cwd 运行（仓库根由本文件位置推导）。
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Callable

ROOT = Path(__file__).resolve().parents[1]
TOOLS_DIR = Path(__file__).resolve().parent

PRODUCTION_SUFFIXES = {".cpp", ".h", ".hpp", ".cc", ".cxx", ".inl"}
CPP_SUFFIXES = PRODUCTION_SUFFIXES
TEXT_SUFFIXES = {
    ".md", ".txt", ".cpp", ".h", ".hpp", ".cc", ".cxx", ".inl", ".c",
    ".cmake", ".json", ".py", ".sh", ".yml", ".yaml", ".xml", ".in",
}
BINARY_SUFFIXES = {
    ".png", ".jpg", ".jpeg", ".webp", ".gif", ".bmp", ".ico", ".pdf",
    ".rknn", ".onnx", ".pt", ".bin", ".so", ".a", ".o", ".obj", ".exe",
    ".zip", ".gz", ".tar", ".7z", ".mp4", ".avi", ".mov", ".wav", ".mp3",
    ".ttf", ".woff", ".woff2", ".npy", ".npz", ".pkl",
}

# 已删除模块的符号特征（规则脚本自身除外，不在文档中写出字面量）。
SHADOW_SYMBOL_RE = re.compile(r"(?i)visual[_]?tracking[_]?shadow")
SHADOW_PATH_FRAGMENT = "visual_tracking_shadow"

# 允许读/声明 enable_control 的生产文件（见 docs/运行模式与模块状态定义.md §2.1）。
ENABLE_CONTROL_ALLOWED = {
    "src/application/drone_application.cpp",
    "src/config/config.cpp",
    "include/config/config.h",
}

# 400/176 命令的通用符号（本地 constexpr 之外兜底）。
COMMON_MAVLINK_CONSTANTS = {
    "MAV_CMD_DO_SET_MODE": 176.0,
    "MAV_CMD_COMPONENT_ARM_DISARM": 400.0,
}

GROUND_DISARM_ALLOWED_FILE = "src/state_machine/takeoff_supervisor.cpp"
GROUND_DISARM_FUNCTION = "SendGroundDisarmOnce"

_BYTES_CACHE: dict[Path, bytes] = {}
_TEXT_CACHE: dict[Path, str] = {}
_MASK_CACHE: dict[tuple[Path, bool], str] = {}


class RuleEnvironmentError(RuntimeError):
    """环境/git 不可用等无法完成确定性检查的错误。"""


def rel_path(path: Path) -> str:
    return path.resolve().relative_to(ROOT.resolve()).as_posix()


def read_bytes(path: Path) -> bytes:
    cached = _BYTES_CACHE.get(path)
    if cached is None:
        cached = path.read_bytes()
        _BYTES_CACHE[path] = cached
    return cached


def read_text(path: Path) -> str:
    cached = _TEXT_CACHE.get(path)
    if cached is None:
        cached = read_bytes(path).decode("utf-8")
        _TEXT_CACHE[path] = cached
    return cached


def masked_text(path: Path, *, mask_strings: bool = True) -> str:
    key = (path, mask_strings)
    cached = _MASK_CACHE.get(key)
    if cached is None:
        cached = mask_cpp(read_text(path), mask_strings=mask_strings)
        _MASK_CACHE[key] = cached
    return cached


def mask_cpp(text: str, *, mask_strings: bool = True) -> str:
    """把 C++ 注释（及可选字符串/字符字面量）替换为空格，保留换行与偏移。"""
    out = list(text)
    n = len(text)
    i = 0

    def blank(start: int, end: int) -> None:
        for k in range(start, min(end, n)):
            if out[k] != "\n":
                out[k] = " "

    while i < n:
        c = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if c == "/" and nxt == "/":
            end = text.find("\n", i)
            end = n if end == -1 else end
            blank(i, end)
            i = end
            continue
        if c == "/" and nxt == "*":
            end = text.find("*/", i + 2)
            end = n if end == -1 else end + 2
            blank(i, end)
            i = end
            continue
        # 原始字符串 R"delim(...)delim"
        if c == "R" and nxt == '"':
            paren = text.find("(", i + 2)
            if paren != -1:
                delim = text[i + 2:paren]
                closing = ")" + delim + '"'
                end = text.find(closing, paren + 1)
                end = n if end == -1 else end + len(closing)
                if mask_strings:
                    blank(i, end)
                i = end
                continue
        if c == '"' or (c == "'" and not (i > 0 and text[i - 1].isalnum())):
            quote = c
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == quote:
                    j += 1
                    break
                j += 1
            if mask_strings:
                blank(i, j)
            i = j
            continue
        i += 1
    return "".join(out)


def _git_prefix(root: Path) -> list[str]:
    """返回可用的 git 前缀参数；兼容 WSL 下 Windows 创建的 worktree .git 文件。"""
    prefix = ["git", "-C", str(root)]
    git_file = root / ".git"
    if git_file.is_file():
        try:
            content = git_file.read_text(encoding="utf-8")
        except OSError:
            content = ""
        match = re.search(r"^gitdir:\s*(.+?)\s*$", content, re.M)
        if match:
            raw = match.group(1).strip()
            win = re.match(r"^([A-Za-z]):[\\/](.*)$", raw)
            if win:
                candidate = Path(f"/mnt/{win.group(1).lower()}") / win.group(2).replace("\\", "/")
                if candidate.exists():
                    prefix = [
                        "git", "--git-dir", str(candidate), "--work-tree", str(root),
                    ]
    return prefix


def _git(prefix: list[str], args: list[str]) -> bytes:
    try:
        res = subprocess.run(
            [*prefix, "-c", "core.quotepath=false", *args],
            cwd=ROOT,
            capture_output=True,
            check=False,
        )
    except OSError as exc:
        raise RuleEnvironmentError(f"无法调用 git: {exc}") from exc
    if res.returncode != 0:
        stderr = res.stderr.decode("utf-8", errors="replace").strip()
        raise RuleEnvironmentError(f"git {' '.join(args)} 失败: {stderr}")
    return res.stdout


def _git_paths(prefix: list[str], args: list[str]) -> list[str]:
    raw = _git(prefix, [*args, "-z"]).decode("utf-8", errors="replace")
    return [item for item in raw.split("\0") if item]


def _walk_production() -> list[Path]:
    files: list[Path] = []
    main_cpp = ROOT / "main.cpp"
    if main_cpp.exists():
        files.append(main_cpp)
    for base in ("src", "include"):
        base_dir = ROOT / base
        if not base_dir.exists():
            continue
        for path in sorted(base_dir.rglob("*")):
            if path.is_file() and path.suffix.lower() in PRODUCTION_SUFFIXES:
                files.append(path)
    return files


# ---------------------------------------------------------------------------
# C++ SendCommand(...) 解析（用于 400 ARM/DISARM 与 176 DO_SET_MODE 检查）
# ---------------------------------------------------------------------------

NUMBER_RE = re.compile(r"^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?[fFuUlL]*$")
CAST_RE = re.compile(
    r"^(?:static_cast|reinterpret_cast|const_cast)\s*<[^<>]*>\s*\((.*)\)$", re.S
)
CONST_RE = re.compile(
    r"\b(?:constexpr|const)\s+(?:static\s+)?(?:inline\s+)?"
    r"(?:unsigned\s+|signed\s+)?[A-Za-z_]\w*(?:::\w+)*"
    r"(?:\s*<[^;{}()]*>)?\s+([A-Za-z_]\w*)\s*=\s*([^;{}]+);"
)
DEFINE_RE = re.compile(r"^\s*#\s*define\s+([A-Za-z_]\w*)\s+([^\n]+)", re.M)


def _strip_outer_parens(expr: str) -> str:
    expr = expr.strip()
    while expr.startswith("(") and expr.endswith(")"):
        depth = 0
        ok = True
        for i, ch in enumerate(expr):
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0 and i != len(expr) - 1:
                    ok = False
                    break
        if not ok or depth != 0:
            break
        expr = expr[1:-1].strip()
    return expr


def _resolve_number(expr: str, symbols: dict[str, str], depth: int = 0) -> float | None:
    if depth > 6:
        return None
    expr = _strip_outer_parens(expr)
    cast = CAST_RE.match(expr)
    if cast:
        return _resolve_number(cast.group(1), symbols, depth + 1)
    if NUMBER_RE.match(expr):
        return float(re.sub(r"[fFuUlL]+$", "", expr))
    if re.match(r"^[A-Za-z_]\w*$", expr):
        if expr in COMMON_MAVLINK_CONSTANTS:
            return COMMON_MAVLINK_CONSTANTS[expr]
        if expr in symbols:
            return _resolve_number(symbols[expr], symbols, depth + 1)
    return None


def _collect_symbols(code: str) -> dict[str, str]:
    symbols: dict[str, str] = {}
    for match in CONST_RE.finditer(code):
        symbols[match.group(1)] = match.group(2).strip()
    for match in DEFINE_RE.finditer(code):
        symbols.setdefault(match.group(1), match.group(2).strip())
    return symbols


def _line_of(text: str, offset: int) -> int:
    return text.count("\n", 0, offset) + 1


def _extract_call_args(code: str, open_paren: int) -> tuple[list[str], int] | None:
    """从 '(' 位置提取顶层实参；返回 (args, 右括号后的位置)。"""
    depth_paren = 0
    depth_bracket = 0
    depth_brace = 0
    start = open_paren + 1
    args: list[str] = []
    i = open_paren
    n = len(code)
    while i < n:
        ch = code[i]
        if ch == "(":
            depth_paren += 1
        elif ch == ")":
            depth_paren -= 1
            if depth_paren == 0:
                last = code[start:i].strip()
                if last or args:
                    args.append(last)
                return args, i + 1
        elif ch == "[":
            depth_bracket += 1
        elif ch == "]":
            depth_bracket -= 1
        elif ch == "{":
            depth_brace += 1
        elif ch == "}":
            depth_brace -= 1
        elif ch == "," and depth_paren == 1 and depth_bracket == 0 and depth_brace == 0:
            args.append(code[start:i].strip())
            start = i + 1
        i += 1
    return None


def _matching_brace(code: str, open_brace: int) -> int:
    depth = 0
    for i in range(open_brace, len(code)):
        if code[i] == "{":
            depth += 1
        elif code[i] == "}":
            depth -= 1
            if depth == 0:
                return i
    return len(code)


def _inside_ground_disarm_function(code: str, offset: int) -> bool:
    pattern = re.compile(
        r"\b" + re.escape(GROUND_DISARM_FUNCTION) + r"\s*\([^{};]*\)\s*\{", re.S
    )
    for match in pattern.finditer(code):
        open_brace = match.end() - 1
        end = _matching_brace(code, open_brace)
        if open_brace < offset < end:
            return True
    return False


def _send_command_symbols(code: str) -> dict[str, str]:
    return _collect_symbols(code)


# ---------------------------------------------------------------------------
# 规则实现
# ---------------------------------------------------------------------------


def check_config_safety() -> list[str]:
    errors: list[str] = []
    config_path = ROOT / "config" / "config.json"
    try:
        config = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return [f"config/config.json: 无法解析配置（{exc}）；修复：恢复合法 JSON 后重跑"]

    for section, key in (("interception", "enabled"), ("actuator", "gcs_fire_enabled")):
        node = config.get(section)
        value = node.get(key) if isinstance(node, dict) else None
        if value is not False:
            errors.append(
                f"config/config.json: {section}.{key} 必须显式设为 false（当前 {value!r}）；"
                f"修复：未获维护者书面确认前保持 {section}.{key}=false"
            )

    for path in _walk_production():
        rel = rel_path(path)
        code = masked_text(path, mask_strings=False)
        symbols = _send_command_symbols(code)
        for match in re.finditer(r"\bSendCommand\s*\(", code):
            open_paren = match.end() - 1
            extracted = _extract_call_args(code, open_paren)
            if extracted is None:
                continue
            args, _ = extracted
            if len(args) < 2:
                continue
            command = _resolve_number(args[0], symbols)
            if command == 400.0:
                line = _line_of(code, match.start())
                param1 = _resolve_number(args[1], symbols)
                if param1 is None:
                    errors.append(
                        f"{rel}:{line}: 无法静态解析 ARM/DISARM(400) 的 param1=`{args[1]}`；"
                        f"修复：用字面量/常量表达 param1，便于规则判定"
                    )
                elif param1 == 1.0:
                    continue  # 起飞 ARM 允许
                elif param1 == 0.0:
                    if rel == GROUND_DISARM_ALLOWED_FILE and _inside_ground_disarm_function(
                        code, match.start()
                    ):
                        continue
                    errors.append(
                        f"{rel}:{line}: 禁止生产代码发送 MAV_CMD_COMPONENT_ARM_DISARM(400) DISARM"
                        f"（仅允许 {GROUND_DISARM_ALLOWED_FILE} 的 {GROUND_DISARM_FUNCTION} 地面中止点）；"
                        f"修复：删除主动上锁，S13b 交 PX4 AUTO.LAND，上锁交飞控原生处理"
                    )
                else:
                    errors.append(
                        f"{rel}:{line}: ARM/DISARM(400) 的 param1={param1} 非 0/1；"
                        f"修复：仅允许起飞 ARM(1) 与地面中止点 DISARM(0)"
                    )
            elif command == 176.0:
                line = _line_of(code, match.start())
                if len(args) < 4:
                    errors.append(
                        f"{rel}:{line}: DO_SET_MODE(176) 实参不足，无法核对主/子模式；"
                        f"修复：补齐 param1~param7"
                    )
                    continue
                main_mode = _resolve_number(args[2], symbols)
                sub_mode = _resolve_number(args[3], symbols)
                if main_mode is None or sub_mode is None:
                    errors.append(
                        f"{rel}:{line}: 无法静态解析 DO_SET_MODE(176) 目标模式"
                        f"（main=`{args[2]}` sub=`{args[3]}`）；修复：使用字面量/常量"
                    )
                    continue
                if main_mode == 4.0 and sub_mode == 3.0:
                    errors.append(
                        f"{rel}:{line}: 禁止主动发送 DO_SET_MODE(AUTO.LOITER/HOLD 4/3)；"
                        f"修复：估计器保护交 PX4 原生处理，上层仅纯观测，S13b 仅允许 AUTO.LAND(4/6)"
                    )

    # 地面中止点是唯一允许的 DISARM 调用点；确保它只在落地且已解锁的地面中止分支被调用。
    disarm_call_sites = []
    for path in _walk_production():
        rel = rel_path(path)
        code = masked_text(path, mask_strings=False)
        for match in re.finditer(r"\bSendGroundDisarmOnce\s*\(", code):
            if rel == GROUND_DISARM_ALLOWED_FILE:
                continue  # 定义
            if rel == "include/state_machine/takeoff_supervisor.h":
                continue  # 声明
            disarm_call_sites.append((rel, code, match.start()))
    other_sites = [item for item in disarm_call_sites if item[0] != "src/state_machine/mission_state_machine.cpp"]
    if other_sites:
        loc = other_sites[0][0]
        errors.append(
            f"{loc}: 地面中止 DISARM 仅允许在 mission_state_machine.cpp 的落地中止分支调用；"
            f"修复：移除其他调用点"
        )
    for rel, code, offset in disarm_call_sites:
        if rel != "src/state_machine/mission_state_machine.cpp":
            continue
        window = code[max(0, offset - 1200):offset]
        if "landed" not in window or "armed" not in window:
            errors.append(
                f"{rel}:{_line_of(code, offset)}: {GROUND_DISARM_FUNCTION} 调用前缺少 landed+armed 地面守卫；"
                f"修复：仅在 landed_known && landed && armed 的地面中止分支单次调用"
            )
    return errors


def check_enable_control_isolation() -> list[str]:
    errors: list[str] = []
    patterns = [
        re.compile(r"\benable_control\b"),
        re.compile(r"\bEnableControl\b"),
        re.compile(r"\benableControl\b"),
    ]
    for path in _walk_production():
        rel = rel_path(path)
        if rel in ENABLE_CONTROL_ALLOWED:
            continue
        code = masked_text(path, mask_strings=True)
        for pattern in patterns:
            for match in pattern.finditer(code):
                errors.append(
                    f"{rel}:{_line_of(code, match.start())}: 功能代码不得读取/分支 `{match.group(0)}`；"
                    f"修复：只按可观测能力判断（command_sender_ != nullptr、快照有效位）；"
                    f"仅 drone_application.cpp 装配层与 config.cpp 加载校验可读"
                )
    return errors


def _iter_repo_files(prefix: list[str]) -> list[tuple[str, Path]]:
    tracked = _git_paths(prefix, ["ls-files", "--cached"])
    others = _git_paths(prefix, ["ls-files", "--others", "--exclude-standard"])
    seen: set[str] = set()
    result: list[tuple[str, Path]] = []
    for rel in tracked + others:
        if rel in seen:
            continue
        seen.add(rel)
        path = ROOT / rel
        if path.exists() and path.is_file():
            result.append((rel, path))
    return result


def _is_text_file(rel: str, path: Path) -> bool:
    suffix = Path(rel).suffix.lower()
    if suffix in BINARY_SUFFIXES:
        return False
    if suffix not in TEXT_SUFFIXES and Path(rel).name not in {"CMakeLists.txt", ".gitattributes", ".gitignore"}:
        return False
    try:
        if b"\x00" in read_bytes(path)[:8192]:
            return False
    except OSError:
        return False
    return True


def check_shadow_module_removed(prefix: list[str]) -> list[str]:
    errors: list[str] = []
    this_file = rel_path(Path(__file__).resolve())
    for rel, path in _iter_repo_files(prefix):
        if rel == this_file:
            continue
        if SHADOW_PATH_FRAGMENT in rel.lower():
            errors.append(
                f"{rel}: 已删除的历史视觉跟踪观测模块文件/目录不得重新引入；"
                f"修复：删除该文件/目录并移除构建、测试与文档引用"
            )
            continue
        if not _is_text_file(rel, path):
            continue
        try:
            text = read_text(path)
        except (OSError, UnicodeDecodeError):
            continue
        for match in SHADOW_SYMBOL_RE.finditer(text):
            errors.append(
                f"{rel}:{_line_of(text, match.start())}: 检测到已删除模块符号 `{match.group(0)}`；"
                f"修复：删除残留引用（旧配置键的 fail-fast 文案也请使用不含旧模块名的中文说明）"
            )
    return errors


def check_observation_boundary() -> list[str]:
    errors: list[str] = []
    forbidden_includes = (
        "control/",
        "state_machine/",
        "application/",
        "communication/px4_link.h",
        "communication/ground_station_link.h",
    )
    forbidden_identifiers = [
        "ControlIntent",
        "Px4Setpoint",
        "IPx4CommandSender",
        "SendCommand",
        "FlightController",
        "MissionStateMachine",
        "CommandSender",
        "kControlIntent",
        "kPx4Setpoint",
    ]
    for base in ("include/perception", "src/perception"):
        base_dir = ROOT / base
        if not base_dir.exists():
            continue
        for path in sorted(base_dir.rglob("*")):
            if not path.is_file() or path.suffix.lower() not in CPP_SUFFIXES:
                continue
            rel = rel_path(path)
            raw = read_text(path)
            for i, line in enumerate(raw.splitlines(), 1):
                match = re.match(r'\s*#\s*include\s*[<"]([^">]+)[">]', line)
                if match:
                    inc = match.group(1)
                    if any(inc.startswith(item) for item in forbidden_includes):
                        errors.append(
                            f"{rel}:{i}: 观测模块不得包含控制器/命令接口头文件 `{inc}`；"
                            f"修复：观测模块只产出观测 Topic，由状态机/控制器消费"
                        )
            code = masked_text(path, mask_strings=True)
            for ident in forbidden_identifiers:
                for match in re.finditer(r"\b" + re.escape(ident) + r"\b", code):
                    errors.append(
                        f"{rel}:{_line_of(code, match.start())}: 观测模块不得直接引用控制器/命令符号 `{ident}`；"
                        f"修复：保持观测模块只输出观测消息，不产生控制意图/命令"
                    )

    app_path = ROOT / "src" / "application" / "drone_application.cpp"
    if not app_path.exists():
        return errors
    code = masked_text(app_path, mask_strings=True)
    set_input_args: list[tuple[int, list[str]]] = []
    for match in re.finditer(r"\bflight_controller_\s*->\s*(\w+)\s*\(", code):
        method = match.group(1)
        extracted = _extract_call_args(code, match.end() - 1)
        if extracted is None:
            continue
        args, _ = extracted
        joined = ",".join(args)
        if method == "SetInput":
            set_input_args.append((match.start(), args))
        obs_markers = (
            "target_estimator_", "visual_monitor_", "stereo_ranger_", "range_binder_",
            "EstimatedOutput", "StatusOutput", "DistanceOutput", "BoundDistanceOutput",
        )
        if any(marker in joined for marker in obs_markers):
            errors.append(
                f"src/application/drone_application.cpp:{_line_of(code, match.start())}: "
                f"FlightController::{method} 不得直接消费观测模块输出（{joined.strip()}）；"
                f"修复：控制器只消费 MissionStateMachine::IntentOutput()"
            )
    if len(set_input_args) != 1:
        errors.append(
            f"src/application/drone_application.cpp: FlightController::SetInput 调用应恰好 1 处"
            f"（当前 {len(set_input_args)} 处）；修复：只绑定 MissionStateMachine::IntentOutput()"
        )
    else:
        args = set_input_args[0][1]
        normalized = ",".join(args).replace(" ", "").replace("\n", "")
        if len(args) != 1 or normalized != "mission_state_machine_->IntentOutput()":
            errors.append(
                f"src/application/drone_application.cpp:{_line_of(code, set_input_args[0][0])}: "
                f"FlightController::SetInput 只能接 mission_state_machine_->IntentOutput()"
                f"（当前 `{normalized}`）；修复：恢复唯一意图生产者"
            )

    for match in re.finditer(
        r"\b(target_estimator_|visual_monitor_|stereo_ranger_|range_binder_)\s*->\s*(\w+)\s*\(",
        code,
    ):
        extracted = _extract_call_args(code, match.end() - 1)
        if extracted is None:
            continue
        args, _ = extracted
        joined = ",".join(args)
        forbidden_args = ("IntentOutput", "ControlIntent", "command_sender", "flight_controller_", "SetpointOutput")
        if any(marker in joined for marker in forbidden_args):
            errors.append(
                f"src/application/drone_application.cpp:{_line_of(code, match.start())}: "
                f"观测模块 {match.group(1)}->{match.group(2)} 不得接收控制器/意图/命令接口；"
                f"修复：观测模块只接观测输入，不直接接控制器"
            )
    return errors


def check_lf_line_endings(prefix: list[str]) -> list[str]:
    errors: list[str] = []
    seen: set[str] = set()
    paths = _git_paths(prefix, ["ls-files", "--cached"]) + _git_paths(
        prefix, ["ls-files", "--others", "--exclude-standard"]
    )
    for rel in paths:
        if rel in seen or rel.startswith("third_party/"):
            continue
        seen.add(rel)
        path = ROOT / rel
        if not path.exists() or not path.is_file() or not _is_text_file(rel, path):
            continue
        try:
            data = read_bytes(path)
        except OSError:
            continue
        crlf = data.find(b"\r\n")
        if crlf != -1:
            line = data.count(b"\n", 0, crlf) + 1
            errors.append(
                f"{rel}:{line}: 检测到 CRLF 行尾（共 {data.count(bytes([13, 10]))} 处）；"
                f"修复：转为 LF（third_party/ 保持上游原样）"
            )
            continue
        lone = data.find(b"\r")
        if lone != -1:
            line = data.count(b"\n", 0, lone) + 1
            errors.append(
                f"{rel}:{line}: 检测到孤立 CR 行尾；修复：转为 LF"
            )
    return errors


def _is_local_artifact(rel: str) -> bool:
    parts = rel.split("/")
    if parts and parts[0] == "logs":
        return True
    if rel.endswith(".tmp"):
        return True
    if rel.startswith("tools/evidence/sitl/track3d_") or rel.startswith("tools/evidence/sitl/pid_tune_"):
        return True
    if rel.startswith("tools/evidence/tracking_pid_trace_"):
        return True
    if rel.startswith("tools/camera_calibration/captures/"):
        return True
    if parts and parts[0].startswith("stereo_probe_"):
        return True
    return False


def check_tracked_local_artifacts(prefix: list[str]) -> list[str]:
    errors: list[str] = []
    for rel in _git_paths(prefix, ["ls-files", "--cached"]):
        if _is_local_artifact(rel):
            errors.append(
                f"{rel}: 本地仿真图片/CSV 证据目录或运行产物不得纳入版本库；"
                f"修复：从 git 索引移除并保留 .gitignore 规则（只留本地）"
            )
    return errors


def check_docs_consistency() -> list[str]:
    errors: list[str] = []
    if not (ROOT / "docs" / "README.md").exists():
        errors.append("docs/README.md: 文档唯一入口缺失；修复：恢复文档入口")
    contract = ROOT / "docs" / "地面站目标位置与时间同步协议.md"
    if not contract.exists():
        errors.append(
            "docs/地面站目标位置与时间同步协议.md: 现行跨端协议文档必须保留；修复：恢复该文档"
        )
    archive = ROOT / "docs" / "archive"
    if archive.exists():
        errors.append(
            "docs/archive/: 历史归档已删除，不得重新建立；修复：删除归档目录，纯历史内容不再保留"
        )
    history = ROOT / "docs" / "开发历史.md"
    if history.exists():
        errors.append(
            "docs/开发历史.md: 已删除，不得重新建立；修复：删除该文件，当前状态只维护 docs/开发进度.md"
        )

    sys.path.insert(0, str(TOOLS_DIR))
    try:
        import check_docs  # type: ignore
    except Exception as exc:  # pragma: no cover - 环境异常
        errors.append(f"tools/check_docs.py: 无法导入文档检查模块（{exc}）；修复：恢复该脚本")
        return errors
    try:
        baseline = check_docs.current_baseline()
    except SystemExit as exc:
        errors.append(f"docs: {exc}；修复：按 docs/README.md 单一事实来源修正基线")
        return errors
    errors.extend(f"docs: {item}" for item in check_docs.check_baseline(baseline))
    errors.extend(check_docs.check_links())
    return errors


RULES: list[tuple[str, str, Callable[[], list[str]]]] = []


def _cfg() -> list[str]:
    return check_config_safety()


def _enable() -> list[str]:
    return check_enable_control_isolation()


def _shadow() -> list[str]:
    return check_shadow_module_removed(_git_prefix(ROOT))


def _obs() -> list[str]:
    return check_observation_boundary()


def _lf() -> list[str]:
    return check_lf_line_endings(_git_prefix(ROOT))


def _artifacts() -> list[str]:
    return check_tracked_local_artifacts(_git_prefix(ROOT))


def _docs() -> list[str]:
    return check_docs_consistency()


RULES = [
    ("config-safety", "默认配置安全红线 + 禁止 DO_SET_MODE(HOLD 4/3) 与主动 DISARM(400)", _cfg),
    ("enable-control-isolation", "禁止生产代码读取/分支 enable_control", _enable),
    ("shadow-module-removed", "已删除的历史视觉跟踪观测模块不得重现", _shadow),
    ("observation-boundary", "观测模块不得直接依赖/接入控制器", _obs),
    ("lf-line-endings", "非 third_party 文本文件 LF 行尾", _lf),
    ("tracked-local-artifacts", "本地仿真证据目录/运行产物不得纳入版本库", _artifacts),
    ("docs-consistency", "文档入口/契约保留/基线与相对链接", _docs),
]


def main() -> int:
    parser = argparse.ArgumentParser(description="仓库硬规则自动检查（零第三方依赖）")
    parser.add_argument("--list", action="store_true", help="列出规则 ID 与说明")
    parser.add_argument(
        "--rule", action="append", default=[], metavar="ID",
        help="只运行指定规则（可重复）；默认运行全部",
    )
    args = parser.parse_args()

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    rule_map = {rule_id: (title, func) for rule_id, title, func in RULES}
    if args.list:
        for rule_id, title, _ in RULES:
            print(f"{rule_id}: {title}")
        return 0

    selected = args.rule or [rule_id for rule_id, _, _ in RULES]
    unknown = [rule_id for rule_id in selected if rule_id not in rule_map]
    if unknown:
        print(f"未知规则: {', '.join(unknown)}；可用规则：{', '.join(rule_map)}", file=sys.stderr)
        return 2

    failed = 0
    for rule_id in selected:
        title, func = rule_map[rule_id]
        try:
            errors = func()
        except RuleEnvironmentError as exc:
            errors = [f"环境错误: {exc}；修复：在含 .git 的仓库工作树内运行，或检查 git 可用性"]
        except Exception as exc:  # 规则实现异常必须显式失败而非静默通过
            errors = [f"规则执行异常: {exc!r}；修复：检查 tools/check_rules.py 实现"]
        if errors:
            failed += 1
            print(f"[FAIL] {rule_id} - {title}（{len(errors)} 项）")
            for error in errors:
                print(f"  - {error}")
        else:
            print(f"[PASS] {rule_id} - {title}")

    if failed:
        print(f"规则检查失败：{failed}/{len(selected)} 条规则未通过。")
        return 1
    print(f"规则检查通过：{len(selected)}/{len(selected)} 条规则通过。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
