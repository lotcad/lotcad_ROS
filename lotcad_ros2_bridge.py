#!/usr/bin/env python3
"""LotCAD ROS 2 다리 — LotCAD 를 ROS 2 시뮬레이터로 쓴다. 실행 중인 LotCAD 의 외부 연결(link, TCP 7700, 줄 하나 = JSON 하나)에 붙는다.

ROS 2 는 엔진 안에 넣지 않는다. 엔진은 ROS 를 모르는 일반 질의만 연다(로봇 싣기·관절·자리 놓기·광선 부채, lot_ext_link.h 주석이 규약) —
ROS 토픽·메시지·주행 계산은 전부 이 노드가 한다. 값은 ROS 단위(m·rad)로 보내고 엔진이 장면 단위(mm)로 바꾼다.

로봇 정의는 URDF 하나 — 실제 로봇·Gazebo 와 같은 파일을 그대로 쓴다(.xacro 면 펼쳐서):
  바퀴   = continuous 관절(축 Y) + 원기둥 모양 링크. 반지름·자리는 URDF 에서.
  구동   = <ros2_control> 에서 velocity 명령 관절(블록이 없으면 조향 밑이 아닌 바퀴 전부).
  조향   = <ros2_control> 에서 position 명령 + 축 Z + 그 밑에 바퀴가 있는 revolute 관절 → 있으면 Ackermann, 없으면 차동 구동.
  센서   = <gazebo reference="링크"><sensor type="ray|gpu_ray|lidar|gpu_lidar"> — 엔진 광선 부채로 흉내.
           플러그인 <output_type>sensor_msgs/Range</output_type> 이면 Range(초음파), 아니면 LaserScan.
           토픽은 <topic> 또는 플러그인 <remapping>~/out:=이름</remapping>, 없으면 센서 이름.
  엔진은 링크마다 첫 <visual> 하나·그 안의 <color> 만 읽으므로, 보내기 전에 이름 붙은 색을 풀어 넣고
  남는 <visual> 은 고정 관절로 붙인 보조 링크로 나눈다(ROS 쪽 URDF 는 그대로).

mode:=sim (기본) — LotCAD 가 시뮬레이터(Gazebo 자리)
  /cmd_vel (Twist)            → 차동 구동 또는 Ackermann(조향 서보 속도 = 관절 velocity 한계) → 엔진 robot_pose + 관절
  /joint_commands (JointState) → 바퀴·조향 밖의 관절(예: 머리 서보) 목표 — 관절 velocity 한계로 다가간다
  엔진 scan                    → 센서마다 /scan(LaserScan) 또는 /ultrasonic(Range) 같은 토픽
  계산한 자리                  → /odom + TF odom → base_link,  모든 움직이는 관절 → /joint_states
  센서 광선이 앞(뒤)으로 stop_front(stop_back) 안에서 막히면 그 방향으로는 안 간다.
mode:=view — LotCAD 가 보기 도구(RViz 자리): 실제 로봇·다른 시뮬레이터가 내는 상태를 따라 그린다
  /robot_description → robot_load · /joint_states → joints · TF fixed_frame → base_frame → robot_pose

쓰는 법(우분투 24.04 + ROS 2 Jazzy) — 한 번에: ./run.sh (README.md)
  1) LotCAD 를 띄우고 명령행에 link → Enter → on → Enter (Space 는 Enter 라 한 줄로 못 친다), 또는 LOTCAD_LINK=1 로 실행.
  2) source /opt/ros/jazzy/setup.bash
  3) python3 lotcad_ros2_bridge.py --urdf urdf/picar_b.urdf.xacro                # 시뮬레이터
     ros2 run teleop_twist_keyboard teleop_twist_keyboard                         # 키보드로 몰기

매개변수(--ros-args -p 이름:=값)
  공통: mode(sim|view) · host(127.0.0.1) · port(7700) · robot_name("" = URDF 이름) · scale(1000.0 = mm 장면) · rate_hz(30)
        · base_frame("" = URDF 루트 링크) · description_topic(/robot_description)
  sim:  cmd_vel_topic(/cmd_vel) · joint_commands_topic(/joint_commands) · odom_frame(odom) · cmd_timeout(0.5 초)
        · start_x·start_y·start_yaw(0) · stop_front(0.12)·stop_back(0.20) — 센서에서 앞뒤로 이 거리 안이면 그쪽으로 안 감
  view: fixed_frame("" = 로봇 자리 안 보냄) · joint_states_topic(/joint_states)
엔진이 꺼졌다 켜지면 다시 붙어 로봇을 다시 싣는다(sim 은 자리도 이어서).
"""
import argparse
import json
import math
import socket
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan, Range
from std_msgs.msg import String

try:   # TF 는 있으면 쓴다
    from tf2_ros import Buffer, TransformBroadcaster, TransformListener
except ImportError:  # pragma: no cover
    Buffer = None
    TransformBroadcaster = None


# ── 쿼터니언 (x, y, z, w) ──
def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_rot(q, v):
    x, y, z, _ = q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def q_rpy(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def q_axis(axis, a):
    s = math.sin(a / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(a / 2))


def q_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


# ── URDF ──
def _vec(s, default=(0.0, 0.0, 0.0)):
    if not s:
        return tuple(default)
    try:
        v = [float(t) for t in s.split()]
    except ValueError:
        return tuple(default)
    return tuple((v + list(default))[:3])


def _text(elem, path, default=None):
    e = elem.find(path) if elem is not None else None
    return e.text.strip() if e is not None and e.text else default


class Joint:
    def __init__(self, e):
        self.name = e.get("name")
        self.type = e.get("type", "fixed")
        self.parent = e.find("parent").get("link")
        self.child = e.find("child").get("link")
        o = e.find("origin")
        self.xyz = _vec(o.get("xyz") if o is not None else None)
        self.rpy = _vec(o.get("rpy") if o is not None else None)
        a = e.find("axis")
        ax = _vec(a.get("xyz") if a is not None else None, (1.0, 0.0, 0.0))   # URDF 기본 축 = X
        n = math.sqrt(sum(c * c for c in ax)) or 1.0
        self.axis = tuple(c / n for c in ax)
        lim = e.find("limit")
        self.lower = float(lim.get("lower", 0)) if lim is not None else 0.0
        self.upper = float(lim.get("upper", 0)) if lim is not None else 0.0
        self.velocity = float(lim.get("velocity", 1.0)) if lim is not None else 1.0
        self.limited = self.type in ("revolute", "prismatic") and self.upper > self.lower

    @property
    def movable(self):
        return self.type in ("revolute", "continuous", "prismatic")

    def clamp(self, v):
        return min(max(v, self.lower), self.upper) if self.limited else v


class Sensor:
    """<gazebo reference><sensor> 의 광선 센서 하나."""

    def __init__(self, link, e):
        self.link = link
        self.name = e.get("name", link)
        ray = e.find("ray")
        if ray is None:
            ray = e.find("lidar")
        self.samples = max(1, int(float(_text(ray, "scan/horizontal/samples", "1"))))
        self.angle_min = float(_text(ray, "scan/horizontal/min_angle", "0"))
        self.angle_max = float(_text(ray, "scan/horizontal/max_angle", "0"))
        self.range_min = float(_text(ray, "range/min", "0"))
        self.range_max = float(_text(ray, "range/max", "10"))
        self.rate = float(_text(e, "update_rate", "10"))
        self.topic = _text(e, "topic")
        self.kind = "scan"
        self.radiation = Range.ULTRASOUND
        self.frame = link
        plugin = e.find("plugin")
        if plugin is not None:
            for rm in plugin.iter("remapping"):
                t = (rm.text or "").strip()
                if t.startswith("~/out:="):
                    self.topic = t.split(":=", 1)[1]
            if (_text(plugin, "output_type") or "").replace("::", "/").endswith("Range"):
                self.kind = "range"
            if (_text(plugin, "radiation_type") or "ultrasound").lower().startswith("infra"):
                self.radiation = Range.INFRARED
            self.frame = _text(plugin, "frame_name", link)
        self.topic = self.topic or self.name
        # 광선 각도 — 한 바퀴면 끝 광선이 처음과 겹치지 않게
        n = self.samples
        span = self.angle_max - self.angle_min
        if n == 1:
            self.a0 = self.a1 = 0.5 * (self.angle_min + self.angle_max)
            self.inc = 0.0
        elif span >= 2 * math.pi - 1e-3:
            self.inc = span / n
            self.a0, self.a1 = self.angle_min, self.angle_min + self.inc * (n - 1)
        else:
            self.inc = span / (n - 1)
            self.a0, self.a1 = self.angle_min, self.angle_max


RAY_SENSORS = ("ray", "gpu_ray", "lidar", "gpu_lidar")


class UrdfModel:
    def __init__(self, text):
        root = ET.fromstring(text)
        self.name = root.get("name", "")
        self.links = [l.get("name") for l in root.findall("link")]
        self.joints = {}
        for e in root.findall("joint"):
            if e.find("parent") is not None and e.find("child") is not None:
                j = Joint(e)
                self.joints[j.name] = j
        self.by_child = {j.child: j for j in self.joints.values()}
        roots = [l for l in self.links if l not in self.by_child]
        self.root = roots[0] if roots else ""
        # 링크 모양 — collision 이 있으면 그것, 없으면 첫 visual
        self.shape = {}
        for l in root.findall("link"):
            for tag in ("collision", "visual"):
                g = l.find(f"{tag}/geometry")
                if g is None:
                    continue
                c = g.find("cylinder")
                if c is not None:
                    self.shape[l.get("name")] = ("cylinder", float(c.get("radius", 0)), float(c.get("length", 0)))
                elif g.find("box") is not None:
                    self.shape[l.get("name")] = ("box",)
                elif g.find("sphere") is not None:
                    self.shape[l.get("name")] = ("sphere", float(g.find("sphere").get("radius", 0)))
                break
        # ros2_control 명령 인터페이스
        self.commands = {}
        for rc in root.findall("ros2_control"):
            for je in rc.findall("joint"):
                self.commands.setdefault(je.get("name"), set()).update(c.get("name") for c in je.findall("command_interface"))
        # 센서
        self.sensors, self.skipped_sensors = [], []
        for g in root.findall("gazebo"):
            ref = g.get("reference")
            for s in g.findall("sensor"):
                if ref and s.get("type") in RAY_SENSORS and (s.find("ray") is not None or s.find("lidar") is not None):
                    self.sensors.append(Sensor(ref, s))
                else:
                    self.skipped_sensors.append(f"{s.get('name')}({s.get('type')})")

    def pose(self, link, q=None):
        """루트에서 본 link 자리 (xyz, 쿼터니언) — q: 관절 이름 → 값(없으면 0)."""
        chain = []
        cur = link
        while cur != self.root:
            j = self.by_child.get(cur)
            if j is None:
                return None
            chain.append(j)
            cur = j.parent
        pos, rot = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
        for j in reversed(chain):
            d = q_rot(rot, j.xyz)
            pos = (pos[0] + d[0], pos[1] + d[1], pos[2] + d[2])
            rot = q_mul(rot, q_rpy(*j.rpy))
            v = (q or {}).get(j.name, 0.0)
            if j.type in ("revolute", "continuous"):
                rot = q_mul(rot, q_axis(j.axis, v))
            elif j.type == "prismatic":
                d = q_rot(rot, tuple(a * v for a in j.axis))
                pos = (pos[0] + d[0], pos[1] + d[1], pos[2] + d[2])
        return pos, rot

    def ancestors(self, link):
        """link 위 관절들(가까운 것부터)."""
        out = []
        while link in self.by_child:
            j = self.by_child[link]
            out.append(j)
            link = j.parent
        return out


def expand_xacro(path):
    if path.endswith(".xacro"):
        return subprocess.run(["xacro", path], check=True, capture_output=True, text=True).stdout
    with open(path, encoding="utf-8") as f:
        return f.read()


def engine_urdf(text):
    """엔진에 보낼 URDF — 이름 붙은 색을 풀어 넣고, 링크의 둘째 이후 <visual> 은 고정 관절 보조 링크로 나눈다."""
    root = ET.fromstring(text)
    colors = {}
    for m in root.iter("material"):
        c = m.find("color")
        if m.get("name") and c is not None and c.get("rgba"):
            colors.setdefault(m.get("name"), c.get("rgba"))
    for tag in ("gazebo", "ros2_control", "transmission"):   # 엔진은 안 쓴다
        for e in root.findall(tag):
            root.remove(e)
    for link in list(root.findall("link")):
        visuals = link.findall("visual")
        for v in visuals:
            m = v.find("material")
            if m is not None and m.find("color") is None and m.get("name") in colors:
                ET.SubElement(m, "color", rgba=colors[m.get("name")])
        for i, v in enumerate(visuals[1:], 1):
            link.remove(v)
            name = f"{link.get('name')}__visual{i}"
            extra = ET.SubElement(root, "link", name=name)
            extra.append(v)
            j = ET.SubElement(root, "joint", name=name + "_joint", type="fixed")
            ET.SubElement(j, "parent", link=link.get("name"))
            ET.SubElement(j, "child", link=name)
    return ET.tostring(root, encoding="unicode")


class Drive:
    """URDF 에서 읽은 주행 장치 — 바퀴·구동·조향."""

    def __init__(self, model):
        self.wheels = {}           # 관절 → (반지름, 축 부호, 조향 관절 | None, x, y)
        for j in model.joints.values():
            sh = model.shape.get(j.child)
            if j.type == "continuous" and abs(j.axis[1]) > 0.9 and sh and sh[0] == "cylinder":
                steer = next((a.name for a in model.ancestors(j.parent) if a.type == "revolute" and abs(a.axis[2]) > 0.9), None)
                (x, y, _), _ = model.pose(j.child)
                self.wheels[j.name] = (sh[1], 1.0 if j.axis[1] > 0 else -1.0, steer, x, y)
        has_control = bool(model.commands)
        self.steer = sorted({w[2] for w in self.wheels.values() if w[2]
                             and (not has_control or "position" in model.commands.get(w[2], ()))})
        if has_control:
            self.driven = [n for n in self.wheels if "velocity" in model.commands.get(n, ())]
        else:
            self.driven = [n for n, w in self.wheels.items() if not w[2]]
        self.ackermann = False
        rear = [w for w in self.wheels.values() if not w[2]]
        if self.steer and rear:
            self.x_rear = sum(w[3] for w in rear) / len(rear)
            self.steer_pos = {}
            for s in self.steer:
                (x, y, _), _ = model.pose(model.joints[s].child)
                self.steer_pos[s] = (x - self.x_rear, y)
            self.L = sum(p[0] for p in self.steer_pos.values()) / len(self.steer_pos)
            js = [model.joints[s] for s in self.steer]
            self.limit = min(min(abs(j.lower), abs(j.upper)) if j.limited else 0.6 for j in js)
            self.steer_speed = min(j.velocity for j in js)
            self.ackermann = self.L > 0.01

    def describe(self):
        if not self.wheels:
            return "바퀴 없음 — /cmd_vel 은 차체만 옮긴다"
        kind = (f"Ackermann(축간 {self.L:.3f} m, 조향 ±{math.degrees(self.limit):.0f}°)" if self.ackermann
                else "차동 구동")
        return f"{kind} · 구동 {self.driven} · 조향 {self.steer or '없음'} · 바퀴 {len(self.wheels)}개"


# ── 엔진 연결 ──
class EngineLink:
    """엔진 TCP 연결 — 보내기, 답(id) 기다리기, 끊기면 다시 붙기."""

    def __init__(self, host, port, log):
        self.host, self.port, self.log = host, port, log
        self.sock = None
        self.lock = threading.Lock()
        self.replies = {}
        self.reply_cv = threading.Condition()
        self.next_id = 1
        self.generation = 0          # 다시 붙을 때마다 +1 — 노드가 로봇을 다시 싣는다

    def connected(self):
        return self.sock is not None

    def connect(self):
        try:
            s = socket.create_connection((self.host, self.port), timeout=2.0)
        except OSError:
            return False
        s.settimeout(None)
        with self.lock:
            self.sock = s
            self.generation += 1
        threading.Thread(target=self._reader, args=(s,), daemon=True).start()
        self.log(f"엔진에 붙음 {self.host}:{self.port}")
        return True

    def _drop(self, s):
        with self.lock:
            if self.sock is s:
                self.sock = None
        try:
            s.close()
        except OSError:
            pass

    def _reader(self, s):
        buf = b""
        while True:
            try:
                chunk = s.recv(65536)
            except OSError:
                chunk = b""
            if not chunk:
                self._drop(s)
                self.log("엔진 연결 끊김 — 다시 붙기를 기다림")
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    msg = json.loads(line.decode("utf-8"))
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("type") == "result" and "id" in msg:
                    with self.reply_cv:
                        self.replies[msg["id"]] = msg
                        self.reply_cv.notify_all()

    def send(self, obj):
        data = (json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")
        with self.lock:
            s = self.sock
        if s is None:
            return False
        try:
            s.sendall(data)
            return True
        except OSError:
            self._drop(s)
            return False

    def call(self, obj, timeout=10.0):
        with self.reply_cv:
            rid = self.next_id
            self.next_id += 1
        obj = dict(obj, id=rid)
        if not self.send(obj):
            return None
        end = time.time() + timeout
        with self.reply_cv:
            while rid not in self.replies:
                left = end - time.time()
                if left <= 0:
                    return None
                self.reply_cv.wait(left)
            return self.replies.pop(rid)


class LotcadBridge(Node):
    def __init__(self, urdf_text=None):
        super().__init__("lotcad_bridge")
        p = lambda n, v: self.declare_parameter(n, v).value   # noqa: E731
        self.mode = p("mode", "sim")
        self.host = p("host", "127.0.0.1")
        self.port = int(p("port", 7700))
        self.robot_name_param = p("robot_name", "")
        self.scale = float(p("scale", 1000.0))
        self.rate_hz = float(p("rate_hz", 30.0))
        self.base_frame_param = p("base_frame", "")
        desc_topic = p("description_topic", "/robot_description")
        if self.mode not in ("sim", "view"):
            raise SystemExit(f"mode 는 sim 또는 view: {self.mode}")

        self.link = EngineLink(self.host, self.port, lambda m: self.get_logger().info(m))
        self.urdf = None
        self.model = None
        self.robot = ""            # 엔진이 돌려준 로봇 이름
        self.base_frame = ""
        self.loaded_gen = -1       # 어느 연결에 실었나
        self.tf_out = TransformBroadcaster(self) if TransformBroadcaster is not None else None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, desc_topic, self.on_description, latched)
        if self.mode == "sim":
            self.setup_sim(p)
        else:
            self.setup_view(p)
        if urdf_text:
            self.set_urdf(urdf_text)
        self.create_timer(1.0 / max(1.0, self.rate_hz), self.on_tick)
        self.create_timer(1.0, self.on_connect_tick)
        self.get_logger().info(f"LotCAD 다리({self.mode}): {self.host}:{self.port}, scale {self.scale}, {self.rate_hz} Hz")

    # ── 준비 ──
    def setup_sim(self, p):
        self.odom_frame = p("odom_frame", "odom")
        self.cmd_timeout = float(p("cmd_timeout", 0.5))
        self.x, self.y, self.yaw = float(p("start_x", 0.0)), float(p("start_y", 0.0)), float(p("start_yaw", 0.0))
        self.stop_front = float(p("stop_front", 0.12))   # 센서에서 앞으로 이만큼 안에 무언가 있으면 앞으로 안 감
        self.stop_back = float(p("stop_back", 0.20))
        cmd_topic = p("cmd_vel_topic", "/cmd_vel")
        jc_topic = p("joint_commands_topic", "/joint_commands")

        self.cmd = (0.0, 0.0)      # (v m/s, w rad/s)
        self.cmd_time = 0.0
        self.twist = (0.0, 0.0, 0.0)   # 실제로 낸 (vx, vy, w) — base_link 원점
        self.q = {}                # 관절 값
        self.targets = {}          # /joint_commands 목표
        self.steer_angle = 0.0     # Ackermann 가운데 조향각
        self.sent_q = {}
        self.last_tick = None
        self.blocked = {}          # 센서 이름 → (앞, 뒤)
        self.drive = None
        self.sensor_timers = []
        self.sensor_pubs = {}
        self.create_subscription(Twist, cmd_topic, self.on_cmd_vel, 10)
        self.create_subscription(JointState, jc_topic, self.on_joint_commands, 10)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)

    def setup_view(self, p):
        self.fixed_frame = p("fixed_frame", "")
        js_topic = p("joint_states_topic", "/joint_states")
        self.joints = {}           # 이름 → 값(마지막 것)
        self.joints_dirty = False
        self.last_pose = None
        self.create_subscription(JointState, js_topic, self.on_joint_states, 50)
        self.tf_buffer = None
        if Buffer is not None:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

    # ── ROS → 상태 ──
    def set_urdf(self, text):
        try:
            model = UrdfModel(text)
        except (ET.ParseError, AttributeError, ValueError) as e:
            self.get_logger().error(f"URDF 를 못 읽음: {e}")
            return
        self.urdf, self.model = text, model
        self.base_frame = self.base_frame_param or model.root
        self.loaded_gen = -1       # 다음 틱에 (다시) 싣는다
        if self.mode == "sim":
            self.setup_robot_sim()

    def setup_robot_sim(self):
        m = self.model
        self.drive = Drive(m)
        self.q = {n: j.clamp(self.q.get(n, 0.0)) for n, j in m.joints.items() if j.movable}
        self.targets = {n: v for n, v in self.targets.items() if n in self.q}
        self.sent_q = {}
        for t in self.sensor_timers:
            self.destroy_timer(t)
        self.sensor_timers, self.blocked = [], {}
        for s in m.sensors:
            if s.topic not in self.sensor_pubs:
                self.sensor_pubs[s.topic] = self.create_publisher(Range if s.kind == "range" else LaserScan, s.topic, 10)
            self.sensor_timers.append(self.create_timer(1.0 / max(0.5, s.rate), lambda s=s: self.on_sensor(s)))
        log = self.get_logger()
        log.info(f"로봇 '{m.name}': {self.drive.describe()}")
        for s in m.sensors:
            kind = "Range" if s.kind == "range" else "LaserScan"
            log.info(f"  센서 {s.name}: {s.link} → {s.topic} ({kind}, 광선 {s.samples}, {s.rate:g} Hz, ~{s.range_max:g} m)")
        if m.skipped_sensors:
            log.info(f"  흉내 내지 않는 센서: {', '.join(m.skipped_sensors)}")

    def on_description(self, msg):
        if msg.data and msg.data != self.urdf:
            self.get_logger().info("robot_description 받음")
            self.set_urdf(msg.data)

    def on_joint_states(self, msg):
        for n, v in zip(msg.name, msg.position):
            if self.joints.get(n) != v:
                self.joints[n] = v
                self.joints_dirty = True

    def on_cmd_vel(self, msg):
        self.cmd = (float(msg.linear.x), float(msg.angular.z))
        self.cmd_time = time.monotonic()

    def on_joint_commands(self, msg):
        if self.model is None:
            return
        busy = set(self.drive.wheels) | set(self.drive.steer) if self.drive else set()
        for n, v in zip(msg.name, msg.position):
            j = self.model.joints.get(n)
            if j is None or not j.movable or n in busy:
                self.get_logger().warn(f"/joint_commands: 움직일 수 없는 관절 {n}", throttle_duration_sec=2.0)
                continue
            self.targets[n] = j.clamp(float(v))

    # ── 엔진으로 ──
    def on_connect_tick(self):
        if not self.link.connected():
            self.link.connect()

    def ensure_loaded(self):
        if self.urdf is None or not self.link.connected():
            return False
        if self.loaded_gen == self.link.generation:
            return True
        req = {"type": "robot_load", "urdf": engine_urdf(self.urdf), "scale": self.scale}
        if self.robot_name_param:
            req["name"] = self.robot_name_param
        r = self.link.call(req)
        if r is None:
            self.get_logger().warn("robot_load: 엔진 답 없음")
            return False
        if r.get("isError"):
            self.get_logger().error(f"robot_load 실패: {r.get('error')}")
            self.loaded_gen = self.link.generation   # 같은 설명으로 계속 다시 하지 않는다
            return False
        self.robot = r.get("robot", "")
        self.loaded_gen = self.link.generation
        self.get_logger().info(f"엔진에 로봇 '{self.robot}' 실음 — 관절 {len(r.get('joints', []))}개")
        if self.mode == "sim":
            self.sent_q = {}
            self.send_pose()       # 다시 붙었으면 마지막 자리에서 이어서
        else:
            self.joints_dirty = True
            self.last_pose = None
        return True

    def on_tick(self):
        if self.mode == "sim":
            self.sim_tick()
        else:
            self.view_tick()

    # ── 보기 모드 ──
    def view_tick(self):
        if not self.ensure_loaded() or not self.robot:
            return
        if self.joints_dirty and self.joints:
            names = list(self.joints.keys())
            if self.link.send({"type": "joints", "robot": self.robot, "name": names, "position": [self.joints[n] for n in names]}):
                self.joints_dirty = False
        if self.tf_buffer is not None and self.fixed_frame and self.base_frame:
            try:
                t = self.tf_buffer.lookup_transform(self.fixed_frame, self.base_frame, rclpy.time.Time())
            except Exception:  # 아직 TF 없음 — 조용히
                return
            tr, q = t.transform.translation, t.transform.rotation
            pose = (round(tr.x, 6), round(tr.y, 6), round(tr.z, 6), round(q.x, 6), round(q.y, 6), round(q.z, 6), round(q.w, 6))
            if pose != self.last_pose and self.link.send({"type": "robot_pose", "robot": self.robot,
                                                          "position": list(pose[:3]), "orientation": list(pose[3:])}):
                self.last_pose = pose

    # ── 시뮬레이터 모드 ──
    def send_pose(self):
        self.link.send({"type": "robot_pose", "robot": self.robot, "position": [self.x, self.y, 0.0], "orientation": list(q_yaw(self.yaw))})

    def step(self, dt):
        """한 걸음 — 명령 → 조향·차체 속도 → 자리 적분 → 바퀴 회전. 차체가 움직였으면 True."""
        d = self.drive
        v, w = self.cmd if time.monotonic() - self.cmd_time <= self.cmd_timeout else (0.0, 0.0)
        front = any(b[0] for b in self.blocked.values())
        back = any(b[1] for b in self.blocked.values())
        if (v > 0 and front) or (v < 0 and back):
            v = 0.0
        if d is not None and d.ackermann:
            # 가운데 조향각 목표 → 서보 속도로 다가감 → 실제 각으로 회전 속도(자전거 모형, 기준점 = 뒷축 가운데)
            if abs(v) > 1e-4:
                target = math.atan(w * d.L / v)
            elif abs(w) > 1e-4:
                target = math.copysign(d.limit, w)       # 제자리에선 못 돌지만 바퀴는 꺾는다
            else:
                target = self.steer_angle
            target = max(-d.limit, min(d.limit, target))
            step = d.steer_speed * dt
            self.steer_angle += max(-step, min(step, target - self.steer_angle))
            t = math.tan(self.steer_angle)
            w = v * t / d.L
            for s, (lx, ly) in d.steer_pos.items():      # 바퀴마다 Ackermann 각(안쪽이 더 꺾인다)
                self.q[s] = self.model.joints[s].clamp(math.atan2(lx * t, lx - ly * t) if abs(t) > 1e-9 else 0.0)
            vx, vy = v, -w * d.x_rear                    # base_link 원점의 속도(뒷축 밖이면 옆 성분)
        else:
            vx, vy = v, 0.0
        self.twist = (vx, vy, w)
        moved = vx != 0.0 or vy != 0.0 or w != 0.0
        if moved:
            mid = self.yaw + 0.5 * w * dt                # 반 걸음 향으로 적분(2차 정확도)
            c, s = math.cos(mid), math.sin(mid)
            self.x += (vx * c - vy * s) * dt
            self.y += (vx * s + vy * c) * dt
            self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        if d is not None:
            for n, (r, sign, steer, wx, wy) in d.wheels.items():   # 바퀴 = 접지점 속도 / 반지름
                h = self.q.get(steer, 0.0) if steer else 0.0
                px, py = vx - w * wy, vy + w * wx
                self.q[n] = math.remainder(self.q[n] + sign * (px * math.cos(h) + py * math.sin(h)) / r * dt, 2 * math.pi)
        for n, target in self.targets.items():          # 머리 서보 같은 나머지 관절
            j = self.model.joints[n]
            stp = j.velocity * dt
            self.q[n] += max(-stp, min(stp, target - self.q[n]))
        return moved

    def sim_tick(self):
        now = time.monotonic()
        dt = 0.0 if self.last_tick is None else min(0.2, now - self.last_tick)
        self.last_tick = now
        if self.model is None:
            return
        moved = self.step(dt)
        if self.ensure_loaded() and self.robot:
            if moved:
                self.send_pose()
            changed = [n for n, v in self.q.items() if self.sent_q.get(n) != v]
            if changed and self.link.send({"type": "joints", "robot": self.robot, "name": changed,
                                           "position": [self.q[n] for n in changed]}):
                self.sent_q.update({n: self.q[n] for n in changed})
        self.publish_state()

    def publish_state(self):
        stamp = self.get_clock().now().to_msg()
        q = q_yaw(self.yaw)
        vx, vy, w = self.twist
        if self.tf_out is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            self.tf_out.sendTransform(t)
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, w
        self.pub_odom.publish(o)
        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.q.keys())
        js.position = [float(v) for v in self.q.values()]
        self.pub_js.publish(js)

    def on_sensor(self, s):
        if self.model is None or not self.robot or not self.link.connected():
            return
        local = self.model.pose(s.link, self.q)
        if local is None:
            return
        (lx, ly, lz), lq = local
        yq = q_yaw(self.yaw)
        d = q_rot(yq, (lx, ly, lz))
        r = self.link.call({"type": "scan", "origin": [self.x + d[0], self.y + d[1], d[2]], "orientation": list(q_mul(yq, lq)),
                            "angle_min": s.a0, "angle_max": s.a1, "count": s.samples, "range_max": s.range_max,
                            "exclude_robot": self.robot}, timeout=1.0)
        if r is None or r.get("isError"):
            if r is not None:
                self.get_logger().warn(f"scan({s.name}): {r.get('error')}", throttle_duration_sec=5.0)
            return
        ranges = [float("inf") if v < 0 else float(v) for v in r.get("ranges", [])]
        # 막힘 — 차체 기준 앞(±40°)으로 향한 광선이 stop_front, 뒤로 향한 광선이 stop_back 안에 맞으면
        front = back = False
        cos40 = math.cos(math.radians(40))
        for i, v in enumerate(ranges):
            if not (s.range_min <= v < math.inf):
                continue
            a = s.a0 + i * s.inc
            fx = q_rot(lq, (math.cos(a), math.sin(a), 0.0))[0]
            if fx > cos40 and v * fx < self.stop_front:
                front = True
            elif fx < -cos40 and -v * fx < self.stop_back:
                back = True
        self.blocked[s.name] = (front, back)
        stamp = self.get_clock().now().to_msg()
        if s.kind == "range":
            msg = Range()
            msg.header.stamp, msg.header.frame_id = stamp, s.frame
            msg.radiation_type = s.radiation
            msg.field_of_view = float(s.angle_max - s.angle_min)
            msg.min_range, msg.max_range = s.range_min, s.range_max
            hits = [v for v in ranges if s.range_min <= v <= s.range_max]
            msg.range = min(hits) if hits else float("inf")
        else:
            msg = LaserScan()
            msg.header.stamp, msg.header.frame_id = stamp, s.frame
            msg.angle_min, msg.angle_max, msg.angle_increment = s.a0, s.a1, s.inc
            msg.time_increment = 0.0
            msg.scan_time = 1.0 / max(0.5, s.rate)
            msg.range_min, msg.range_max = s.range_min, s.range_max
            msg.ranges = ranges
        self.sensor_pubs[s.topic].publish(msg)


def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--urdf", help="robot_description 대신 이 URDF(.urdf 또는 .xacro) 를 싣는다")
    known, rest = ap.parse_known_args()
    text = expand_xacro(known.urdf) if known.urdf else None
    rclpy.init(args=[sys.argv[0]] + rest)
    node = LotcadBridge(urdf_text=text)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
