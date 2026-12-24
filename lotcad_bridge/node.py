"""ROS 2 노드 — sim(LotCAD 가 시뮬레이터)·view(LotCAD 가 보기 도구) 모드, 놓인 로봇에 붙기는 attach.py. 쓰는 법은 lotcad_ros2_bridge.py 머리 주석."""
import math
import time
import xml.etree.ElementTree as ET

import rclpy.time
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

from .attach import AttachMixin
from .engine_link import EngineLink
from .geom import q_mul, q_rot, q_yaw
from .urdf_model import Drive, UrdfModel, engine_urdf


class LotcadBridge(AttachMixin, Node):
    def __init__(self, urdf_text=None, attach=None):
        super().__init__("lotcad_bridge")
        self.attach = attach       # 이미 놓인 로봇의 이름(attach) — 싣지 않고 그 로봇에 붙는다. None = 로봇을 싣는다
        self.prefix = self.get_namespace().strip("/") + "/" if attach is not None and self.get_namespace() != "/" else ""   # TF 이름 앞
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
        if attach is not None:
            self.setup_attach()
        self.create_timer(1.0 / max(1.0, self.rate_hz), self.on_tick)
        self.create_timer(1.0, self.on_connect_tick)
        self.get_logger().info(f"LotCAD 다리({'attach' if attach is not None else self.mode}): {self.host}:{self.port}, scale {self.scale}, {self.rate_hz} Hz")

    # ── 준비 ──
    def setup_sim(self, p):
        self.odom_frame = p("odom_frame", self.prefix + "odom")
        self.cmd_timeout = float(p("cmd_timeout", 0.5))
        self.x, self.y, self.yaw = float(p("start_x", 0.0)), float(p("start_y", 0.0)), float(p("start_yaw", 0.0))
        self.stop_front = float(p("stop_front", 0.12))   # 센서에서 앞으로 이만큼 안에 무언가 있으면 앞으로 안 감
        self.stop_back = float(p("stop_back", 0.20))
        self.z, self.tilt = 0.0, (0.0, 0.0, 0.0, 1.0)      # 높이 · 기움(yaw 를 뺀 회전) — attach 에서만 0 이 아니다
        cmd_topic = p("cmd_vel_topic", self.topic("/cmd_vel"))
        jc_topic = p("joint_commands_topic", self.topic("/joint_commands"))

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
        self.pub_odom = self.create_publisher(Odometry, self.topic("/odom"), 10)
        self.pub_js = self.create_publisher(JointState, self.topic("/joint_states"), 10)

    def topic(self, name):
        """attach 는 로봇마다 이름 공간(/talos/cmd_vel …)이라 앞의 '/' 를 뗀다."""
        return name.lstrip("/") if self.attach is not None else name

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
                self.sensor_pubs[s.topic] = self.create_publisher(Range if s.kind == "range" else LaserScan, self.topic(s.topic), 10)
            self.sensor_timers.append(self.create_timer(1.0 / max(0.5, s.rate), lambda s=s: self.on_sensor(s)))
        log = self.get_logger()
        if self.attach is None or self.drive.wheels:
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
        if self.attach is not None and self.attach_joint_commands(msg):
            return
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
        if not self.link.connected() and not (self.attach is not None and self.link.generation):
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
        if self.attach is not None:
            self.attach_tick()
        elif self.mode == "sim":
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
    def pose(self):
        return (self.x, self.y, self.z), q_mul(q_yaw(self.yaw), self.tilt)

    def send_pose(self):
        p, q = self.pose()
        self.link.send({"type": "robot_pose", "robot": self.robot, "position": list(p), "orientation": list(q)})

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
            self.push(moved)
        self.publish_state()

    def push(self, moved):
        if moved:
            self.send_pose()
        changed = [n for n, v in self.q.items() if self.sent_q.get(n) != v]
        if changed and self.link.send({"type": "joints", "robot": self.robot, "name": changed,
                                       "position": [self.q[n] for n in changed]}):
            self.sent_q.update({n: self.q[n] for n in changed})
        return bool(changed)

    def publish_state(self):
        stamp = self.get_clock().now().to_msg()
        (x, y, z), q = self.pose()
        vx, vy, w = self.twist
        base = self.prefix + self.base_frame
        if self.tf_out is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = base
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            self.tf_out.sendTransform(t)
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = base
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, z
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
        p, yq = self.pose()
        d = q_rot(yq, (lx, ly, lz))
        r = self.link.call({"type": "scan", "origin": [p[0] + d[0], p[1] + d[1], p[2] + d[2]], "orientation": list(q_mul(yq, lq)),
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
            msg.header.stamp, msg.header.frame_id = stamp, self.prefix + s.frame
            msg.radiation_type = s.radiation
            msg.field_of_view = float(s.angle_max - s.angle_min)
            msg.min_range, msg.max_range = s.range_min, s.range_max
            hits = [v for v in ranges if s.range_min <= v <= s.range_max]
            msg.range = min(hits) if hits else float("inf")
        else:
            msg = LaserScan()
            msg.header.stamp, msg.header.frame_id = stamp, self.prefix + s.frame
            msg.angle_min, msg.angle_max, msg.angle_increment = s.a0, s.a1, s.inc
            msg.time_increment = 0.0
            msg.scan_time = 1.0 / max(0.5, s.rate)
            msg.range_min, msg.range_max = s.range_min, s.range_max
            msg.ranges = ranges
        self.sensor_pubs[s.topic].publish(msg)
