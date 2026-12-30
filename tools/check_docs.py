#!/usr/bin/env python3
"""文档一致性检查（基线数字、相对链接、按改动提示）。

用法：
  python3 tools/check_docs.py
  python3 tools/check_docs.py --changed

退出码：0=通过；1=基线/链接检查失败。
--changed 只打印“改动了这些源码，建议核对哪些文档”，不改变退出码。
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASELINE_SOURCE = ROOT / "docs" / "README.md"
BASELINE_RE = re.compile(r"当前基线：(\d+)/(\d+)")

# 当前基线唯一同步点：精确匹配 docs/开发进度.md「当前验证基线」中的主工程行，
# 避免仅在「最近变更」出现过同串导致假绿。
PROGRESS_DOC = "docs/开发进度.md"
PROGRESS_BASELINE_RE = re.compile(r"主工程：(\d+/\d+)\s*测试通过")

CHANGED_RULES = [
    ("src/video_transmission/", [
        "docs/模块索引.md", "docs/故障排查手册.md", "docs/开发进度.md",
    ]),
    ("include/video_transmission/", [
        "docs/模块索引.md", "docs/数据接口文档.md", "docs/开发进度.md",
    ]),
    ("src/video/", [
        "docs/模块索引.md", "docs/故障排查手册.md",
        "docs/项目总览与数据流.md", "docs/开发进度.md",
    ]),
    ("include/video/", [
        "docs/模块索引.md", "docs/数据接口文档.md", "docs/开发进度.md",
    ]),
    ("src/perception/", [
        "docs/模块索引.md", "docs/数据接口文档.md",
        "docs/故障排查手册.md", "docs/开发进度.md",
    ]),
    ("include/perception/", [
        "docs/模块索引.md", "docs/数据接口文档.md", "docs/开发进度.md",
    ]),
    ("src/communication/", [
        "docs/数据接口文档.md", "docs/模块索引.md",
        "docs/故障排查手册.md", "docs/地面站目标位置与时间同步协议.md",
        "docs/开发进度.md",
    ]),
    ("include/communication/", [
        "docs/数据接口文档.md", "docs/模块索引.md",
        "docs/地面站目标位置与时间同步协议.md", "docs/开发进度.md",
    ]),
    ("src/state_machine/", [
        "docs/状态机设计.md", "docs/项目总览与数据流.md", "docs/开发进度.md",
    ]),
    ("include/state_machine/", [
        "docs/状态机设计.md", "docs/数据接口文档.md", "docs/开发进度.md",
    ]),
    ("src/control/", [
        "docs/物理追踪思路.md", "docs/开发进度.md",
    ]),
    ("include/control/", [
        "docs/物理追踪思路.md", "docs/数据接口文档.md", "docs/开发进度.md",
    ]),
    ("src/config/", [
        "docs/部署与打包.md", "docs/故障排查手册.md", "docs/开发进度.md",
    ]),
    ("include/config/", [
        "docs/部署与打包.md", "docs/模块索引.md", "docs/开发进度.md",
    ]),
    ("src/application/", [
        "docs/项目总览与数据流.md", "docs/开发进度.md",
    ]),
    ("include/application/", [
        "docs/项目总览与数据流.md", "docs/开发进度.md",
    ]),
    ("src/common/", [
        "docs/数据接口文档.md", "docs/模块索引.md", "docs/开发进度.md",
    ]),
    ("include/common/", [
        "docs/数据接口文档.md", "docs/模块索引.md", "docs/开发进度.md",
    ]),
    ("src/health/", [
        "docs/项目总览与数据流.md", "docs/模块索引.md", "docs/开发进度.md",
    ]),
    ("include/health/", [
        "docs/数据接口文档.md", "docs/模块索引.md", "docs/开发进度.md",
    ]),
    ("tests/", ["docs/README.md（当前基线）", "docs/开发进度.md"]),
    ("config/", ["docs/部署与打包.md", "docs/开发进度.md"]),
    ("tools/", ["tools/README.md", "对应工具文档（tools/**/*.md）", "docs/部署与打包.md", "docs/新增设备接入指南.md"]),
]


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def current_baseline() -> str:
    if not BASELINE_SOURCE.exists():
        raise SystemExit(f"缺少基线源文件: {BASELINE_SOURCE}")
    match = BASELINE_RE.search(read(BASELINE_SOURCE))
    if not match:
        raise SystemExit("docs/README.md 中未找到“当前基线：N/N”")
    passed, total = match.group(1), match.group(2)
    if passed != total:
        raise SystemExit(f"docs/README.md 基线未全绿: {passed}/{total}")
    return f"{passed}/{total}"


def check_baseline(baseline: str) -> list[str]:
    errors = []
    path = ROOT / PROGRESS_DOC
    if not path.exists():
        return [f"缺少基线文件: {PROGRESS_DOC}"]
    match = PROGRESS_BASELINE_RE.search(read(path))
    if not match:
        errors.append(f"基线格式缺失: {PROGRESS_DOC} 中未找到“主工程：N/N 测试通过”")
    elif match.group(1) != baseline:
        errors.append(
            f"基线不一致: {PROGRESS_DOC} 当前验证基线为 {match.group(1)}（应为 {baseline}）"
        )
    return errors


def discover_link_targets() -> list[str]:
    """自动发现全部当前有效文档（含根 README/AGENTS、docs/*.md、目录索引与 tools 下有效文档）。
    历史归档与开发历史文档已删除，docs/ 下只检查当前维护文档；
    tools/ 下跳过本地未入库目录（web平台、camera_test_ok）与冻结的历史证据目录（evidence）。
    """
    targets: list[str] = ["README.md", "AGENTS.md"]
    docs_dir = ROOT / "docs"
    if docs_dir.exists():
        for md in sorted(docs_dir.glob("*.md")):
            targets.append(md.relative_to(ROOT).as_posix())
    for extra in ("docs/硬件资料/README.md",):
        if (ROOT / extra).exists():
            targets.append(extra)
    tools_dir = ROOT / "tools"
    if tools_dir.exists():
        skip_top = {"web平台", "camera_test_ok", "evidence"}
        for md in sorted(tools_dir.rglob("*.md")):
            rel = md.relative_to(tools_dir)
            if rel.parts and rel.parts[0] in skip_top:
                continue
            targets.append(md.relative_to(ROOT).as_posix())
    return targets


def strip_code(text: str) -> str:
    # 先移除围栏代码块，再移除行内代码，避免示例代码里的 [a](b) 误报断链。
    # 注意：链接标签里的行内代码也会被移除，`[`x.md`](x.md)` 会变成
    # `[](x.md)`；因此下面的 link_re 必须允许空标签，否则这类真实链接会被漏检。
    text = re.sub(r"```.*?```", "", text, flags=re.S)
    text = re.sub(r"`[^`\n]+`", "", text)
    return text


def check_links() -> list[str]:
    errors = []
    link_re = re.compile(r"\[[^\]]*\]\(([^)]+)\)")
    for rel in discover_link_targets():
        path = ROOT / rel
        if not path.exists():
            errors.append(f"缺少链接检查文件: {rel}")
            continue
        text = strip_code(read(path))
        for raw in link_re.findall(text):
            target = raw.strip().strip("<>")
            target = target.split(' "')[0].strip()
            if not target or target.startswith(("#", "http://", "https://", "mailto:")):
                continue
            target = target.split("#", 1)[0]
            if not target:
                continue
            resolved = (path.parent / target).resolve()
            if not resolved.exists():
                errors.append(f"断链: {rel} -> {raw}")
    return errors


def changed_files() -> list[str]:
    # 兼容 WSL 下访问 Windows 创建的 worktree：.git 文件中的 gitdir 可能是
    # `E:/...` 形式，普通 `git -C` 无法解析，需要转换为 /mnt/<drive>/... 后
    # 显式传 --git-dir/--work-tree。普通仓库/正常 worktree 仍走 `git -C`。
    git_prefix: list[str] = ["git", "-C", str(ROOT)]
    git_file = ROOT / ".git"
    if git_file.is_file():
        try:
            match = re.search(r"^gitdir:\s*(.+?)\s*$", git_file.read_text(encoding="utf-8"), re.M)
        except OSError:
            match = None
        if match:
            raw_gitdir = match.group(1)
            win_match = re.match(r"^([A-Za-z]):[\\/](.*)$", raw_gitdir)
            if win_match:
                drive = win_match.group(1).lower()
                candidate = Path(f"/mnt/{drive}") / win_match.group(2).replace("\\", "/")
                if candidate.exists():
                    git_prefix = [
                        "git", "--git-dir", str(candidate), "--work-tree", str(ROOT),
                    ]
    # 关闭 core.quotepath，保证中文路径以 UTF-8 原文返回而非八进制转义串。
    commands = [
        ["-c", "core.quotepath=false", "diff", "--name-only"],
        ["-c", "core.quotepath=false", "diff", "--cached", "--name-only"],
        ["-c", "core.quotepath=false", "ls-files", "--others", "--exclude-standard"],
    ]
    files: set[str] = set()
    for command in commands:
        try:
            output = subprocess.run(
                [*git_prefix, *command],
                cwd=ROOT,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                check=False,
            ).stdout
        except OSError:
            continue
        files.update(line.strip() for line in output.splitlines() if line.strip())
    return sorted(files)


def print_changed_hints() -> None:
    files = changed_files()
    if not files:
        print("未检测到未提交改动。")
        return
    hinted: dict[str, set[str]] = {}
    for rel in files:
        for prefix, docs in CHANGED_RULES:
            if rel == prefix or rel.startswith(prefix):
                hinted.setdefault(prefix, set()).update(docs)
    if not hinted:
        print("改动未命中文档矩阵；请人工确认是否需要更新文档。")
        return
    print("检测到源码/配置改动，建议核对以下文档：")
    for prefix in sorted(hinted):
        print(f"- {prefix}")
        for doc in sorted(hinted[prefix]):
            print(f"    - {doc}")
    print("提示：这只是建议；最终以 docs/README.md §4 的矩阵为准。")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--changed", action="store_true",
                        help="按 git 改动列出建议核对的文档")
    args = parser.parse_args()

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    if args.changed:
        print_changed_hints()
        return 0

    baseline = current_baseline()
    errors = []
    errors.extend(check_baseline(baseline))
    errors.extend(check_links())

    if errors:
        print(f"文档检查失败（当前基线 {baseline}，共 {len(errors)} 项）：")
        for error in errors:
            print(f"- {error}")
        return 1

    print(f"文档检查通过：基线 {baseline}，链接一致。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
