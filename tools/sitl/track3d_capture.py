#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""调用 Gazebo GUI 内置 /gui/screenshot 服务，把当前 3D 窗口截图另存到指定路径。

仅用于 SITL 3D 演示留证。Gazebo 的截图服务把请求字符串当“输出目录”，并在其中
自动生成带 ISO 时间戳的 PNG；请求目录必须已存在且为纯 ASCII 路径（GUI 中文字符
路径提示可能乱码，且服务不会自动创建目录）。本脚本因此固定用 ASCII 暂存目录，
再复制到用户给定的目标路径。
"""

import argparse
import os
import shutil
import sys
import time

try:
    import gz.transport13 as gz_transport
    from gz.msgs10 import boolean_pb2, stringmsg_pb2
except ImportError as exc:  # pragma: no cover
    print("[track3d-capture][ERROR] 缺少 Gazebo Python 绑定: %s" % exc, file=sys.stderr)
    raise SystemExit(2)


def main():
    parser = argparse.ArgumentParser(description="抓取当前 Gazebo 3D 窗口截图")
    parser.add_argument("--out", required=True, help="目标 PNG 路径（可含中文）")
    parser.add_argument(
        "--dir",
        default="/tmp/sitl_harness/track3d_shots",
        help="Gazebo 截图服务使用的 ASCII 暂存目录（自动创建）",
    )
    args = parser.parse_args()
    os.makedirs(args.dir, exist_ok=True)
    before = set(n for n in os.listdir(args.dir) if n.lower().endswith(".png"))
    node = gz_transport.Node()
    req = stringmsg_pb2.StringMsg(data=args.dir)
    ok, resp = node.request(
        "/gui/screenshot", req, stringmsg_pb2.StringMsg, boolean_pb2.Boolean, 3000
    )
    if not (ok and getattr(resp, "data", False)):
        print(
            "[track3d-capture][ERROR] /gui/screenshot 调用失败（需 GUI 正在运行）: transport=%s data=%s"
            % (ok, getattr(resp, "data", None)),
            file=sys.stderr,
        )
        return 1
    deadline = time.time() + 3.0
    new_pngs = []
    while time.time() < deadline:
        new_pngs = [
            os.path.join(args.dir, n)
            for n in os.listdir(args.dir)
            if n.lower().endswith(".png") and n not in before
        ]
        if new_pngs:
            # 等文件写完整
            time.sleep(0.1)
            break
        time.sleep(0.05)
    if not new_pngs:
        print("[track3d-capture][ERROR] 截图服务返回成功但目录中没有新 PNG: %s" % args.dir, file=sys.stderr)
        return 1
    newest = max(new_pngs, key=os.path.getmtime)
    out_path = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    shutil.copyfile(newest, out_path)
    print("[track3d-capture] %s → %s（%d 字节）" % (newest, out_path, os.path.getsize(out_path)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
