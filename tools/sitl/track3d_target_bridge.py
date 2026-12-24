#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SITL 3D 可见目标跟踪演示：Gazebo 目标机可视化桥（仅仿真，不接触真实飞机）。

数据链（方案 A：真值注入视觉几何 + 真实 PX4/状态机/控制器闭环）：
    build/px4_link_smoke --tune-script track3d
        ├─ 注入地面站目标 / VisualTargetStatus / StereoTargetDistance（控制闭环）
        └─ UDP 127.0.0.1:<port> 发送目标真值 N/E/Up（20Hz）
                ↓
    track3d_target_bridge.py（本脚本）
        ├─ 收到首包后经 Gazebo /world/<world>/create 生成红色四旋翼目标机
        ├─ 后续真值经 /world/<world>/set_pose 更新目标机位姿（ENU：x=E,y=N,z=Up）
        └─ 可选读取 /world/<world>/pose/info 写 trace CSV，核对模型确实在动

注意：目标机是按真值移动的静态可视化模型；Gazebo 相机画面没有送入 YOLO/双目。
本脚本不向 PX4/机载发送任何控制或 MAVLink 消息，只驱动 Gazebo 中的展示模型。
"""

import argparse
import math
import os
import signal
import socket
import sys
import time

try:
    import gz.transport13 as gz_transport
    from gz.msgs10 import boolean_pb2, entity_factory_pb2, gui_camera_pb2, pose_pb2, pose_v_pb2
except ImportError as exc:  # pragma: no cover - 环境缺绑定时只报错退出
    print("[track3d-bridge][ERROR] 缺少 Gazebo Python 绑定: %s" % exc, file=sys.stderr)
    raise SystemExit(2)


# 红色四旋翼靶机：纯基本几何，无动力学、无插件，由本桥按真值移动。
# 尺寸特意比 x500 略大（旋翼中心对角约 1.2m）+ 红/黄高对比色，10m 外 3D 画面可辨认。
TARGET_SDF_TEMPLATE = """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="red_body">
        <pose>0 0 0 0 0 0</pose>
        <geometry><ellipsoid><radii>0.34 0.20 0.10</radii></ellipsoid></geometry>
        <material>
          <diffuse>1.0 0.05 0.02 1.0</diffuse>
          <ambient>0.75 0.03 0.01 1.0</ambient>
          <specular>0.6 0.4 0.4 1.0</specular>
        </material>
      </visual>
      <visual name="yellow_nose">
        <pose>0.37 0 0.01 0 0 0</pose>
        <geometry><ellipsoid><radii>0.12 0.075 0.05</radii></ellipsoid></geometry>
        <material>
          <diffuse>1.0 0.85 0.05 1.0</diffuse>
          <ambient>0.8 0.6 0.02 1.0</ambient>
        </material>
      </visual>
      <visual name="arm_pp">
        <pose>0.21 0.21 -0.03 0 0 0.785398</pose>
        <geometry><box><size>0.90 0.06 0.04</size></box></geometry>
        <material><diffuse>0.95 0.95 0.95 1.0</diffuse><ambient>0.5 0.5 0.5 1.0</ambient></material>
      </visual>
      <visual name="arm_pm">
        <pose>0.21 -0.21 -0.03 0 0 -0.785398</pose>
        <geometry><box><size>0.90 0.06 0.04</size></box></geometry>
        <material><diffuse>0.95 0.95 0.95 1.0</diffuse><ambient>0.5 0.5 0.5 1.0</ambient></material>
      </visual>
      <visual name="arm_mp">
        <pose>-0.21 0.21 -0.03 0 0 -0.785398</pose>
        <geometry><box><size>0.90 0.06 0.04</size></box></geometry>
        <material><diffuse>0.95 0.95 0.95 1.0</diffuse><ambient>0.5 0.5 0.5 1.0</ambient></material>
      </visual>
      <visual name="arm_mm">
        <pose>-0.21 -0.21 -0.03 0 0 0.785398</pose>
        <geometry><box><size>0.90 0.06 0.04</size></box></geometry>
        <material><diffuse>0.95 0.95 0.95 1.0</diffuse><ambient>0.5 0.5 0.5 1.0</ambient></material>
      </visual>
      <visual name="rotor_pp">
        <pose>0.42 0.42 0.075 0 0 0</pose>
        <geometry><cylinder><radius>0.20</radius><length>0.022</length></cylinder></geometry>
        <material><diffuse>1.0 0.78 0.04 1.0</diffuse><ambient>0.8 0.55 0.02 1.0</ambient></material>
      </visual>
      <visual name="rotor_pm">
        <pose>0.42 -0.42 0.075 0 0 0</pose>
        <geometry><cylinder><radius>0.20</radius><length>0.022</length></cylinder></geometry>
        <material><diffuse>1.0 0.78 0.04 1.0</diffuse><ambient>0.8 0.55 0.02 1.0</ambient></material>
      </visual>
      <visual name="rotor_mp">
        <pose>-0.42 0.42 0.075 0 0 0</pose>
        <geometry><cylinder><radius>0.20</radius><length>0.022</length></cylinder></geometry>
        <material><diffuse>1.0 0.78 0.04 1.0</diffuse><ambient>0.8 0.55 0.02 1.0</ambient></material>
      </visual>
      <visual name="rotor_mm">
        <pose>-0.42 -0.42 0.075 0 0 0</pose>
        <geometry><cylinder><radius>0.20</radius><length>0.022</length></cylinder></geometry>
        <material><diffuse>1.0 0.78 0.04 1.0</diffuse><ambient>0.8 0.55 0.02 1.0</ambient></material>
      </visual>
      <visual name="top_beacon">
        <pose>0 0 0.13 0 0 0</pose>
        <geometry><sphere><radius>0.07</radius></sphere></geometry>
        <material><diffuse>1.0 0.95 0.2 1.0</diffuse><ambient>0.9 0.7 0.1 1.0</ambient></material>
      </visual>
    </link>
  </model>
</sdf>
"""

def build_reference_sdf(name):
    """生成静态地面参照：高对比棋盘格 + 两列彩色灯柱（仅视觉，无碰撞/动力学）。

    默认 Gazebo ground_plane 是单一灰色，移动相机跟随两机时几乎看不出位移。
    这里在 z≈0.02m 铺 8m 方格（深海军蓝/浅灰蓝交替，共 42 块），并沿两机走廊
    两侧布置 8m 间隔的绿色/青色灯柱（共 14 根）。灯柱高 2.4m，能同时提供
    前向视差与高度参照；全部使用蓝绿中性色，避免与红黄目标机混淆。
    刻意用少量大块基本几何（约 56 个 visual，而非上百块小格/双层球头）：
    WSLg 软件渲染下仍能保持相机与目标位姿请求的响应，不会把 GUI 拖死。
    地面/灯柱是 Gazebo 展示模型，不是视觉识别目标，也不进入 PX4 或机载感知。
    """
    rows = []
    rows.append('<?xml version="1.0" encoding="UTF-8"?>')
    rows.append('<sdf version="1.9">')
    rows.append(f'  <model name="{name}">')
    rows.append('    <static>true</static>')
    rows.append('    <link name="reference_link">')
    tile = 8.0
    # x 向东覆盖 [-24,24]m，y 向北覆盖 [-12,44]m（目标最远约 N=26m + 尾随/相机留余量）。
    cols = [-20.0, -12.0, -4.0, 4.0, 12.0, 20.0]
    rows_y = [-8.0, 0.0, 8.0, 16.0, 24.0, 32.0, 40.0]
    dark = (0.035, 0.115, 0.22)
    light = (0.72, 0.82, 0.89)
    for j, y in enumerate(rows_y):
        for i, x in enumerate(cols):
            r, g, b = light if (i + j) % 2 == 0 else dark
            rows.append(
                f'      <visual name="tile_{j:02d}_{i:02d}">'
                f'<pose>{x:.3f} {y:.3f} 0.015 0 0 0</pose>'
                f'<geometry><box><size>{tile - 0.06:.3f} {tile - 0.06:.3f} 0.03</size></box></geometry>'
                f'<material><diffuse>{r:.3f} {g:.3f} {b:.3f} 1.0</diffuse>'
                f'<ambient>{r * 0.55:.3f} {g * 0.55:.3f} {b * 0.55:.3f} 1.0</ambient>'
                f'<specular>0.15 0.15 0.15 1.0</specular></material></visual>'
            )
    # 两列灯柱：西侧绿色、东侧青色；沿北向每 8m 一根，提醒前向位移与俯仰/升降。
    # 东列放在 x=+16m：总览相机在走廊东侧上方约 x=+8m，避免灯柱贴近镜头遮挡画面。
    pylon_specs = [(-12.0, (0.08, 0.95, 0.32), "west_green"),
                   (16.0, (0.05, 0.72, 1.0), "east_cyan")]
    for x, (r, g, b), side in pylon_specs:
        for index, y in enumerate([-8.0, 0.0, 8.0, 16.0, 24.0, 32.0, 40.0]):
            rows.append(
                f'      <visual name="pylon_{side}_{index}">'
                f'<pose>{x:.2f} {y:.2f} 1.40 0 0 0</pose>'
                f'<geometry><cylinder><radius>0.17</radius><length>2.80</length></cylinder></geometry>'
                f'<material><diffuse>{r:.3f} {g:.3f} {b:.3f} 1.0</diffuse>'
                f'<ambient>{r * 0.7:.3f} {g * 0.7:.3f} {b * 0.7:.3f} 1.0</ambient></material></visual>'
            )
    rows.append('    </link>')
    rows.append('  </model>')
    rows.append('</sdf>')
    return "\n".join(rows) + "\n"


def env_int_port():
    try:
        value = int(os.environ.get("SITL_TRACK3D_PORT", "47635"))
        return value if 0 < value <= 65535 else 47635
    except ValueError:
        return 47635


def yaw_from_motion(de, dn, fallback):
    """ENU 偏航：+X 为东、+Y 为北；模型机头沿 +X，故 yaw=atan2(v_N,v_E)。"""
    if math.hypot(de, dn) < 0.002:
        return fallback
    return math.atan2(dn, de)


def look_at_quaternion(position, target):
    """Gazebo 用户相机朝 +X、+Z 向上；返回从 position 看向 target 的 wxyz 四元数。"""
    fx, fy, fz = (target[i] - position[i] for i in range(3))
    fl = math.sqrt(fx * fx + fy * fy + fz * fz)
    x = [fx / fl, fy / fl, fz / fl]
    # 相机 +Z 取世界上方向在视平面内的投影
    zx, zy, zz = -x[2] * x[0], -x[2] * x[1], 1.0 - x[2] * x[2]
    zl = math.sqrt(zx * zx + zy * zy + zz * zz)
    z = [zx / zl, zy / zl, zz / zl]
    y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ]
    r = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        qx = (r[2][1] - r[1][2]) / s
        qy = (r[0][2] - r[2][0]) / s
        qz = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        w = (r[2][1] - r[1][2]) / s
        qx = 0.25 * s
        qy = (r[0][1] + r[1][0]) / s
        qz = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        w = (r[0][2] - r[2][0]) / s
        qx = (r[0][1] + r[1][0]) / s
        qy = 0.25 * s
        qz = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        w = (r[1][0] - r[0][1]) / s
        qx = (r[0][2] + r[2][0]) / s
        qy = (r[1][2] + r[2][1]) / s
        qz = 0.25 * s
    return w, qx, qy, qz


class Track3dTargetBridge:
    def __init__(self, args):
        self.args = args
        self.node = gz_transport.Node()
        self.running = True
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", args.port))
        # 非阻塞 + 每轮排空到最新包：Gazebo 请求偶尔阻塞时也不能积压旧真值，
        # 否则 20Hz 注入在跑而 3D 目标还停在队列最早的初始位置。
        self.sock.setblocking(False)
        self.truth = None
        self.prev_truth = None
        self.last_truth_time = 0.0
        self.last_packet_mono = None
        self.last_packet_wall = None
        self.reference_spawned = False
        self.last_reference_attempt = 0.0
        self.reference_attempts = 0
        self.reference_sdf = build_reference_sdf(args.reference_name) if args.reference_field else ""
        self.spawned = False
        self.last_spawn_attempt = 0.0
        self.spawn_attempts = 0
        self.set_pose_failures = 0
        self.last_set_pose_attempt = 0.0
        self.last_sent_pose = None
        self.target_yaw = math.pi / 2.0
        self.own_pose = None
        self.target_pose = None
        self.saw_pose_names = False
        self.trace = None
        self.trace_start = time.monotonic()
        self.next_trace = 0.0
        self.camera_next_attempt = 0.0
        self.camera_ready = False
        self.camera_failures = 0
        if args.trace_csv:
            parent = os.path.dirname(os.path.abspath(args.trace_csv))
            os.makedirs(parent, exist_ok=True)
            self.trace = open(args.trace_csv, "w", encoding="utf-8", newline="\n")
            self.trace.write(
                "t_ms,truth_north_m,truth_east_m,truth_up_m,"
                "target_gz_x_m,target_gz_y_m,target_gz_z_m,"
                "own_gz_x_m,own_gz_y_m,own_gz_z_m,"
                "target_model_seen,own_model_seen\n"
            )
            self.trace.flush()
        self.node.subscribe(
            pose_v_pb2.Pose_V, "/world/%s/pose/info" % args.world, self.on_pose_info
        )
        print(
            "[track3d-bridge] 等待目标真值 UDP 127.0.0.1:%d；Gazebo world=%s，目标模型名=%s"
            % (args.port, args.world, args.target_name),
            flush=True,
        )
        if args.focus_camera:
            print(
                "[track3d-bridge] 已启用 Gazebo 3D 总览相机：自动取景我方与目标机（仅 GUI 模式）",
                flush=True,
            )

    def stop(self, *_):
        self.running = False

    def on_pose_info(self, msg):
        # 运行在 Gazebo transport 线程；只拷贝坐标，落盘由主循环完成。
        for pose in msg.pose:
            if pose.name == self.args.own_name:
                self.own_pose = (
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                )
            elif pose.name == self.args.target_name:
                self.target_pose = (
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                )
                # Gazebo 重载时 create 的应答可能晚于超时，但模型实际已生成；以
                # pose/info 回读为准认定生成成功，避免反复 create 导致永不 set_pose。
                if not self.spawned:
                    self.spawned = True
                    print("[track3d-bridge] pose/info 已回读到目标机模型，开始按真值更新位姿", flush=True)
            elif pose.name == self.args.reference_name:
                self.reference_spawned = True
        if not self.saw_pose_names and len(msg.pose) > 0:
            self.saw_pose_names = True
            names = [p.name for p in list(msg.pose)[:24]]
            print("[track3d-bridge] pose/info 实体名示例: %s" % ", ".join(names), flush=True)

    def gnu_pose(self, north, east, up, yaw):
        # PX4 GZBridge: NED=(gz_y, gz_x, -gz_z)，反变换即 gz=(E,N,Up)。
        req = pose_pb2.Pose()
        req.name = self.args.target_name
        req.position.x = float(east)
        req.position.y = float(north)
        req.position.z = float(up)
        req.orientation.x = 0.0
        req.orientation.y = 0.0
        req.orientation.z = math.sin(yaw / 2.0)
        req.orientation.w = math.cos(yaw / 2.0)
        return req

    def try_spawn_reference(self, now):
        """在地面铺棋盘格+彩色灯柱。只用 Gazebo 展示服务，失败不影响控制闭环。"""
        if self.reference_spawned or not self.args.reference_field:
            return
        if now - self.last_reference_attempt < 0.5:
            return
        self.last_reference_attempt = now
        self.reference_attempts += 1
        req = entity_factory_pb2.EntityFactory()
        req.name = self.args.reference_name
        req.allow_renaming = False
        req.sdf = self.reference_sdf
        try:
            ok, resp = self.node.request(
                "/world/%s/create" % self.args.world,
                req,
                entity_factory_pb2.EntityFactory,
                boolean_pb2.Boolean,
                3000,
            )
        except Exception as exc:
            if self.reference_attempts == 1 or self.reference_attempts % 20 == 0:
                print("[track3d-bridge] 地面参照 create 异常（第 %d 次）: %s"
                      % (self.reference_attempts, exc), flush=True)
            return
        if ok and getattr(resp, "data", False):
            self.reference_spawned = True
            print("[track3d-bridge] 已生成地面参照 %s：8m 深蓝/浅灰蓝棋盘格 + 西侧绿色/东侧青色灯柱（每8m一根）"
                  % self.args.reference_name, flush=True)
        elif self.reference_attempts == 1 or self.reference_attempts % 20 == 0:
            print("[track3d-bridge] 地面参照尚未就绪（第 %d 次，等待 Gazebo 服务）"
                  % self.reference_attempts, flush=True)

    def try_spawn(self, now):
        if now - self.last_spawn_attempt < 0.5:
            return
        self.last_spawn_attempt = now
        self.spawn_attempts += 1
        north, east, up = self.truth
        req = entity_factory_pb2.EntityFactory()
        req.name = self.args.target_name
        req.allow_renaming = False
        req.sdf = TARGET_SDF_TEMPLATE.format(name=self.args.target_name)
        req.pose.CopyFrom(self.gnu_pose(north, east, up, self.target_yaw))
        try:
            ok, resp = self.node.request(
                "/world/%s/create" % self.args.world,
                req,
                entity_factory_pb2.EntityFactory,
                boolean_pb2.Boolean,
                1500,
            )
        except Exception as exc:  # 服务尚未就绪/超时：下个节拍重试
            if self.spawn_attempts == 1 or self.spawn_attempts % 20 == 0:
                print("[track3d-bridge] create 请求异常（第 %d 次）: %s" % (self.spawn_attempts, exc), flush=True)
            return
        if ok and resp.data:
            self.spawned = True
            print(
                "[track3d-bridge] 已生成 Gazebo 目标机 %s，初始真值 N=%.2f E=%.2f Up=%.2f m → GZ(x=%.2f,y=%.2f,z=%.2f)"
                % (self.args.target_name, north, east, up, east, north, up),
                flush=True,
            )
        elif self.spawn_attempts == 1 or self.spawn_attempts % 20 == 0:
            print(
                "[track3d-bridge] create 未成功（第 %d 次）: transport=%s data=%s（等待 Gazebo 服务就绪）"
                % (self.spawn_attempts, ok, getattr(resp, "data", None)),
                flush=True,
            )

    def update_target_pose(self, now):
        """把目标真值映射到 Gazebo 目标机位姿（单次 set_pose，20Hz，静止时跳过）。"""
        if not self.spawned or now - self.last_set_pose_attempt < 0.04:
            return
        self.last_set_pose_attempt = now
        north, east, up = self.truth
        if self.prev_truth is not None:
            dt = now - self.last_truth_time
            if dt > 1e-4:
                de = east - self.prev_truth[1]
                dn = north - self.prev_truth[0]
                self.target_yaw = yaw_from_motion(de, dn, self.target_yaw)
        self.prev_truth = self.truth
        self.last_truth_time = now
        # 静止悬停/停稳后不重复刷同一请求，降低 GUI 主线程负担，避免相机请求超时。
        if self.last_sent_pose is not None:
            prev_n, prev_e, prev_u, prev_yaw = self.last_sent_pose
            if (abs(north - prev_n) < 0.001 and abs(east - prev_e) < 0.001 and
                    abs(up - prev_u) < 0.001 and
                    abs(math.sin((self.target_yaw - prev_yaw) / 2.0)) < 0.005):
                return
        req = self.gnu_pose(north, east, up, self.target_yaw)
        try:
            ok, resp = self.node.request(
                "/world/%s/set_pose" % self.args.world,
                req,
                pose_pb2.Pose,
                boolean_pb2.Boolean,
                500,
            )
        except Exception:
            ok, resp = False, None
        if not (ok and getattr(resp, "data", False)):
            self.set_pose_failures += 1
            if self.set_pose_failures == 1 or self.set_pose_failures % 100 == 0:
                print(
                    "[track3d-bridge][WARN] set_pose 失败累计 %d 次（transport=%s data=%s）"
                    % (self.set_pose_failures, ok, getattr(resp, "data", None)),
                    flush=True,
                )
        else:
            self.last_sent_pose = (north, east, up, self.target_yaw)

    def write_trace(self, now):
        if self.trace is None or self.truth is None or now < self.next_trace:
            return
        north, east, up = self.truth
        tp = self.target_pose if self.target_pose is not None else ("", "", "")
        op = self.own_pose if self.own_pose is not None else ("", "", "")
        self.trace.write(
            "%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d\n"
            % (
                int((now - self.trace_start) * 1000.0),
                north,
                east,
                up,
                tp[0] if tp[0] != "" else float("nan"),
                tp[1] if tp[1] != "" else float("nan"),
                tp[2] if tp[2] != "" else float("nan"),
                op[0] if op[0] != "" else float("nan"),
                op[1] if op[1] != "" else float("nan"),
                op[2] if op[2] != "" else float("nan"),
                1 if self.target_pose is not None else 0,
                1 if self.own_pose is not None else 0,
            )
        )
        self.trace.flush()
        self.next_trace = now + 0.05

    def update_camera(self, now):
        """GUI 模式专用：把自由相机放到两机连线侧上方，随中点移动保持两机同框。

        默认 PX4 的 Gazebo 相机贴在我方机尾，目标在 10m 外会看不见。这里用
        Gazebo 内置 /gui/move_to/pose 服务做纯展示取景，不向 PX4/机载发任何消息。
        headless（无 GUI 服务）时不启用本函数。
        """
        if not self.args.focus_camera or not self.spawned or now < self.camera_next_attempt:
            return
        if self.own_pose is None or self.target_pose is None:
            return
        own = self.own_pose
        target = self.target_pose
        # 用 Gazebo 回读的实际模型位姿取景（不是注入真值），确保画面里确实有两架。
        mid = [(own[i] + target[i]) / 2.0 for i in range(3)]
        span = math.sqrt(sum((target[i] - own[i]) ** 2 for i in range(3)))
        # 视线方向：东侧、南侧、上方；距离随两机间距自适应。较首版抬高俯视分量
        # 并适当拉近（0.92·span+2.2），让两机在 WSLg 小窗口里也清晰可辨，同时
        # 保留棋盘格/灯柱地面参照与三轴大幅机动的画面余量。
        dx, dy, dz = 5.5, -9.5, 6.5
        norm = math.sqrt(dx * dx + dy * dy + dz * dz)
        distance = 0.92 * span + 2.2
        pos = [mid[0] + dx / norm * distance, mid[1] + dy / norm * distance,
               mid[2] + dz / norm * distance]
        w, qx, qy, qz = look_at_quaternion(pos, [mid[0], mid[1], mid[2] + 0.2])
        req = gui_camera_pb2.GUICamera()
        req.name = "track3d_overview"
        req.view_controller = "Orbit"
        req.pose.position.x, req.pose.position.y, req.pose.position.z = pos
        req.pose.orientation.w, req.pose.orientation.x = w, qx
        req.pose.orientation.y, req.pose.orientation.z = qy, qz
        try:
            ok, resp = self.node.request(
                "/gui/move_to/pose", req, gui_camera_pb2.GUICamera, boolean_pb2.Boolean, 400
            )
        except Exception:
            ok, resp = False, None
        if ok and getattr(resp, "data", False):
            if not self.camera_ready:
                print("[track3d-bridge] 3D 总览相机已就位：两机同框并随中点自动取景", flush=True)
            self.camera_ready = True
            self.camera_next_attempt = now + 0.25
        else:
            self.camera_failures += 1
            # GUI 尚未启动完成/手动关闭窗口时只节流提示，不影响目标机驱动。
            if self.camera_failures == 1 or self.camera_failures % 20 == 0:
                print(
                    "[track3d-bridge] 总览相机尚未就绪（累计 %d 次），等待 GUI 服务"
                    % self.camera_failures,
                    flush=True,
                )
            self.camera_next_attempt = now + 1.0

    def run(self):
        while self.running:
            now = time.monotonic()
            while True:
                try:
                    data, _ = self.sock.recvfrom(256)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    parts = data.decode("ascii", errors="strict").strip().split()
                    if len(parts) != 3:
                        continue
                    north, east, up = (float(parts[0]), float(parts[1]), float(parts[2]))
                    if not all(math.isfinite(v) for v in (north, east, up)):
                        continue
                    if self.truth is None:
                        print(
                            "[track3d-bridge] 收到首包目标真值 N=%.3f E=%.3f Up=%.3f m"
                            % (north, east, up),
                            flush=True,
                        )
                    self.truth = (north, east, up)
                    self.last_packet_mono = now
                except (UnicodeDecodeError, ValueError) as exc:
                    print("[track3d-bridge][WARN] 忽略非法 UDP 数据: %s" % exc, flush=True)
            if self.truth is not None:
                self.try_spawn_reference(now)
                if not self.spawned:
                    self.try_spawn(now)
                else:
                    self.update_target_pose(now)
            self.update_camera(now)
            self.write_trace(now)
            time.sleep(0.005)
        self.close()

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass
        if self.trace is not None:
            self.trace.close()
            self.trace = None
        print("[track3d-bridge] 已停止", flush=True)


def main():
    parser = argparse.ArgumentParser(description="SITL 3D 演示 Gazebo 目标机桥（方案 A）")
    parser.add_argument("--port", type=int, default=env_int_port(), help="目标真值 UDP 端口（默认 47635）")
    parser.add_argument("--world", default="default", help="Gazebo world 名称（默认 default）")
    parser.add_argument("--target-name", default="track3d_target", help="Gazebo 目标模型名")
    parser.add_argument("--reference-name", default="track3d_reference_field",
                        help="Gazebo 地面棋盘格/灯柱参照模型名")
    parser.add_argument("--no-reference-field", dest="reference_field", action="store_false",
                        help="不生成棋盘格/灯柱（默认生成，仅用于 Gazebo 展示）")
    parser.set_defaults(reference_field=True)
    parser.add_argument("--own-name", default="x500_0", help="我方模型在 pose/info 中的名称")
    parser.add_argument("--trace-csv", default="", help="可选：Gazebo 位姿回读 CSV")
    parser.add_argument(
        "--focus-camera",
        action="store_true",
        help="GUI 模式：自动把 Gazebo 自由相机放到两机侧上方取景（默认关闭）",
    )
    args = parser.parse_args()
    bridge = Track3dTargetBridge(args)
    signal.signal(signal.SIGINT, bridge.stop)
    signal.signal(signal.SIGTERM, bridge.stop)
    bridge.run()


if __name__ == "__main__":
    main()
