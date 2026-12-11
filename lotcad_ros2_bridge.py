#!/usr/bin/env python3
"""LotCAD ROS 2 다리 — LotCAD 를 ROS 2 시뮬레이터로 쓴다. 실행 중인 LotCAD 의 외부 연결(link, TCP 7700, 줄 하나 = JSON 하나)에 붙는다.

ROS 2 는 엔진 안에 넣지 않는다. 엔진은 ROS 를 모르는 일반 질의만 연다(로봇 싣기·관절·자리 놓기·광선 부채, lot_ext_link.h 주석이 규약) —
ROS 토픽·메시지·주행 계산은 전부 이 노드가 한다. 값은 ROS 단위(m·rad)로 보내고 엔진이 장면 단위(mm)로 바꾼다.

mode:=sim (기본) — LotCAD 가 시뮬레이터(Gazebo 자리)
  /cmd_vel (geometry_msgs/Twist)  → 두 바퀴 차동 구동으로 자리 계산 → 엔진 robot_pose + 바퀴 joints
  엔진 scan(광선 부채, laser 링크에서)  → /scan (sensor_msgs/LaserScan)
  계산한 자리                       → /odom (nav_msgs/Odometry) + TF odom → base_link
  바퀴 각도                         → /joint_states (robot_state_publisher 가 나머지 링크 TF 를 낸다)
  라이다에서 앞(뒤)이 stop_front(stop_back) 안에서 막히면 그 방향으로는 안 간다(제자리 돌기는 됨).
mode:=view — LotCAD 가 보기 도구(RViz 자리): 실제 로봇·다른 시뮬레이터가 내는 상태를 따라 그린다
  /robot_description → robot_load · /joint_states → joints · TF fixed_frame → base_frame → robot_pose

쓰는 법(우분투 24.04 + ROS 2 Jazzy) — 한 번에: ./run.sh (README.md)
  1) LotCAD 를 띄우고 명령행에 `link on`(또는 LOTCAD_LINK=1 로 실행).
  2) source /opt/ros/jazzy/setup.bash
  3) python3 lotcad_ros2_bridge.py --urdf lot_car.urdf                      # 시뮬레이터
     ros2 run teleop_twist_keyboard teleop_twist_keyboard                    # 키보드로 몰기
  URDF 를 robot_state_publisher 에 줄 땐 매개변수 파일로(-p robot_description:="$(cat …)" 는 주석의 한글·'--' 를
  ROS 인자 해석기가 못 읽어 robot_state_publisher 가 죽는다). run.sh 가 그렇게 한다.

매개변수(--ros-args -p 이름:=값)
  공통: mode(sim|view) · host(127.0.0.1) · port(7700) · robot_name("" = URDF 이름) · scale(1000.0 = mm 장면) · rate_hz(30)
        · base_frame("" = URDF 루트 링크) · description_topic(/robot_description)
  sim:  cmd_vel_topic(/cmd_vel) · odom_frame(odom) · wheel_left·wheel_right(left_wheel_joint·right_wheel_joint)
        · wheel_radius(0.033) · wheel_separation(0.16) · cmd_timeout(0.5 초) · start_x·start_y·start_yaw(0)
        · laser_frame(laser, "" = 라이다 없음) · scan_rate(10) · scan_count(360) · range_min(0.05) · range_max(8.0)
        · stop_front(0.12)·stop_back(0.20) — 라이다에서 앞뒤로 이 거리 안이면 그쪽으로 안 감
  view: fixed_frame("" = 로봇 자리 안 보냄) · joint_states_topic(/joint_states)
엔진이 꺼졌다 켜지면 다시 붙어 로봇을 다시 싣는다(sim 은 자리도 이어서).
"""
import argparse
import json
import math
import socket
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
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String

try:   # TF 는 있으면 쓴다
    from tf2_ros import Buffer, TransformBroadcaster, TransformListener
except ImportError:  # pragma: no cover
    Buffer = None
    TransformBroadcaster = None


# ── URDF 읽기 ──
def urdf_info(xml_text):
    """(로봇 이름, 루트 링크, {자식 링크: (부모, xyz, rpy)})."""
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError:
        return "", "", {}
    links = [l.get("name") for l in root.findall("link")]
    parent_of = {}
    for j in root.findall("joint"):
        c, p = j.find("child"), j.find("parent")
        if c is None or p is None:
            continue
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        parent_of[c.get("link")] = (p.get("link"), xyz, rpy)
    roots = [l for l in links if l not in parent_of]
    return root.get("name", ""), (roots[0] if roots else ""), parent_of


def q_mul(a, b):   # (x,y,z,w)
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


def link_offset(parent_of, base, link):
    """base 에서 본 link 의 고정 자리(xyz, 쿼터니언) — 고정 관절 사슬만 따라간다(움직이는 관절은 0 자세)."""
    chain = []
    cur = link
    while cur != base:
        if cur not in parent_of:
            return None
        par, xyz, rpy = parent_of[cur]
        chain.append((xyz, rpy))
        cur = par
    pos, rot = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
    for xyz, rpy in reversed(chain):
        d = q_rot(rot, xyz)
        pos = (pos[0] + d[0], pos[1] + d[1], pos[2] + d[2])
        rot = q_mul(rot, q_rpy(*rpy))
    return pos, rot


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
    def __init__(self, urdf_file=None):
        super().__init__("lotcad_bridge")
        p = lambda n, v: self.declare_parameter(n, v).value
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
        self.robot = ""            # 엔진이 돌려준 로봇 이름
        self.base_frame = ""
        self.parent_of = {}
        self.loaded_gen = -1       # 어느 연결에 실었나
        self.tf_out = TransformBroadcaster(self) if TransformBroadcaster is not None else None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, desc_topic, self.on_description, latched)
        if self.mode == "sim":
            self.setup_sim(p)
        else:
            self.setup_view(p)
        if urdf_file:
            with open(urdf_file, encoding="utf-8") as f:
                self.set_urdf(f.read())
        self.create_timer(1.0 / max(1.0, self.rate_hz), self.on_tick)
        self.create_timer(1.0, self.on_connect_tick)
        self.get_logger().info(f"LotCAD 다리({self.mode}): {self.host}:{self.port}, scale {self.scale}, {self.rate_hz} Hz")

    # ── 준비 ──
    def setup_sim(self, p):
        self.odom_frame = p("odom_frame", "odom")
        self.wheel_names = [p("wheel_left", "left_wheel_joint"), p("wheel_right", "right_wheel_joint")]
        self.wheel_radius = float(p("wheel_radius", 0.033))
        self.wheel_sep = float(p("wheel_separation", 0.16))
        self.cmd_timeout = float(p("cmd_timeout", 0.5))
        self.x, self.y, self.yaw = float(p("start_x", 0.0)), float(p("start_y", 0.0)), float(p("start_yaw", 0.0))
        self.laser_frame = p("laser_frame", "laser")
        self.scan_count = int(p("scan_count", 360))
        self.range_min = float(p("range_min", 0.05))
        self.range_max = float(p("range_max", 8.0))
        self.stop_front = float(p("stop_front", 0.12))   # 라이다에서 앞으로 이만큼 안에 무언가 있으면 앞으로 안 감
        self.stop_back = float(p("stop_back", 0.20))     # 뒤 — 라이다가 앞쪽에 달려 차 꼬리까지 더 길다
        scan_rate = float(p("scan_rate", 10.0))
        cmd_topic = p("cmd_vel_topic", "/cmd_vel")

        self.cmd = (0.0, 0.0)      # (v m/s, w rad/s)
        self.cmd_time = 0.0
        self.v = self.w = 0.0      # 실제로 낸 속도(막히면 0)
        self.wheel_pos = [0.0, 0.0]
        self.last_tick = None
        self.ranges = None         # 마지막 스캔(막힘 판정용)
        self.blocked_front = self.blocked_back = False
        self.create_subscription(Twist, cmd_topic, self.on_cmd_vel, 10)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 10)
        self.create_timer(1.0 / max(0.5, scan_rate), self.on_scan)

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
        self.urdf = text
        _, root, self.parent_of = urdf_info(text)
        self.base_frame = self.base_frame_param or root
        self.loaded_gen = -1       # 다음 틱에 (다시) 싣는다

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

    # ── 엔진으로 ──
    def on_connect_tick(self):
        if not self.link.connected():
            self.link.connect()

    def ensure_loaded(self):
        if self.urdf is None or not self.link.connected():
            return False
        if self.loaded_gen == self.link.generation:
            return True
        req = {"type": "robot_load", "urdf": self.urdf, "scale": self.scale}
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
        names = ", ".join(j["name"] for j in r.get("joints", []))
        self.get_logger().info(f"엔진에 로봇 '{self.robot}' 실음 — 관절 {names}")
        if self.mode == "sim":
            missing = [w for w in self.wheel_names if w not in {j["name"] for j in r.get("joints", [])}]
            if missing:
                self.get_logger().warn(f"바퀴 관절이 URDF 에 없음: {missing} (wheel_left·wheel_right)")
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
    def yaw_q(self):
        return (0.0, 0.0, math.sin(self.yaw / 2), math.cos(self.yaw / 2))

    def send_pose(self):
        q = self.yaw_q()
        self.link.send({"type": "robot_pose", "robot": self.robot, "position": [self.x, self.y, 0.0], "orientation": list(q)})

    def sim_tick(self):
        now = time.monotonic()
        dt = 0.0 if self.last_tick is None else min(0.2, now - self.last_tick)
        self.last_tick = now
        if not self.ensure_loaded() or not self.robot:
            return
        v, w = self.cmd if now - self.cmd_time <= self.cmd_timeout else (0.0, 0.0)
        if (v > 0 and self.blocked_front) or (v < 0 and self.blocked_back):
            v = 0.0
        self.v, self.w = v, w
        moved = dt > 0 and (v != 0.0 or w != 0.0)
        if moved:
            # 차동 구동 — 반 걸음 향으로 적분(2차 정확도)
            mid = self.yaw + 0.5 * w * dt
            self.x += v * math.cos(mid) * dt
            self.y += v * math.sin(mid) * dt
            self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
            vl = v - w * self.wheel_sep / 2
            vr = v + w * self.wheel_sep / 2
            self.wheel_pos[0] += vl / self.wheel_radius * dt
            self.wheel_pos[1] += vr / self.wheel_radius * dt
            self.send_pose()
            self.link.send({"type": "joints", "robot": self.robot, "name": self.wheel_names,
                            "position": [math.remainder(a, 2 * math.pi) for a in self.wheel_pos]})
        self.publish_state()

    def publish_state(self):
        stamp = self.get_clock().now().to_msg()
        q = self.yaw_q()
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
        o.twist.twist.linear.x = self.v
        o.twist.twist.angular.z = self.w
        self.pub_odom.publish(o)
        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.wheel_names)
        js.position = [math.remainder(a, 2 * math.pi) for a in self.wheel_pos]
        vl = self.v - self.w * self.wheel_sep / 2
        vr = self.v + self.w * self.wheel_sep / 2
        js.velocity = [vl / self.wheel_radius, vr / self.wheel_radius]
        self.pub_js.publish(js)

    def on_scan(self):
        if self.mode != "sim" or not self.laser_frame or not self.robot or not self.link.connected():
            return
        off = link_offset(self.parent_of, self.base_frame, self.laser_frame)
        if off is None:
            return
        (lx, ly, lz), lq = off
        yq = self.yaw_q()
        d = q_rot(yq, (lx, ly, lz))
        origin = [self.x + d[0], self.y + d[1], d[2]]
        orient = q_mul(yq, lq)
        n = max(1, self.scan_count)
        inc = 2 * math.pi / n
        a0, a1 = -math.pi, math.pi - inc
        r = self.link.call({"type": "scan", "origin": origin, "orientation": list(orient), "angle_min": a0, "angle_max": a1,
                            "count": n, "range_max": self.range_max, "exclude_robot": self.robot}, timeout=1.0)
        if r is None or r.get("isError"):
            if r is not None:
                self.get_logger().warn(f"scan: {r.get('error')}", throttle_duration_sec=5.0)
            return
        ranges = [float("inf") if v < 0 else float(v) for v in r.get("ranges", [])]
        self.ranges = ranges
        # 막힘 — 라이다에서 앞(±40°) 부채가 stop_front, 뒤 부채가 stop_back 안이면 그쪽으로 안 간다
        front = back = False
        cos40 = math.cos(math.radians(40))
        for i, v in enumerate(ranges):
            if not (self.range_min <= v < math.inf):
                continue
            ca = math.cos(a0 + i * inc)
            if ca > cos40 and v * ca < self.stop_front:
                front = True
            elif ca < -cos40 and -v * ca < self.stop_back:
                back = True
        self.blocked_front, self.blocked_back = front, back
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.laser_frame
        msg.angle_min, msg.angle_max, msg.angle_increment = a0, a1, inc
        msg.time_increment = 0.0
        msg.scan_time = 0.0
        msg.range_min, msg.range_max = self.range_min, self.range_max
        msg.ranges = ranges
        self.pub_scan.publish(msg)


def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--urdf", help="robot_description 대신 이 URDF 파일을 싣는다")
    known, rest = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + rest)
    node = LotcadBridge(urdf_file=known.urdf)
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
