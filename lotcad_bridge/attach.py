"""attach 모드 — LotCAD 로봇 창의 [ROS 2 연결]. 이미 놓인 로봇 하나에 붙는다(싣거나 바꿔 끼우지 않는다).

세워 둔 로봇(균형 계산 중)은 엔진의 물리가 움직인다 — /cmd_vel 을 바퀴 속도·걷기 명령으로 넘기고 자리·관절은 읽기만 한다.
세우지 않은 바퀴 로봇은 sim 모드와 같은 계산으로 옮긴다. 걷는 로봇은 세워야 걷는다(미끄러뜨려 흉내 내지 않는다).
"""
import math
import time

from geometry_msgs.msg import TransformStamped

try:
    from tf2_ros import StaticTransformBroadcaster
except ImportError:  # pragma: no cover
    StaticTransformBroadcaster = None

from .geom import q_mul, q_yaw

STRIDE = 0.5                    # 한 번에 시키는 걷기(m) — 명령이 이어지면 끝날 때마다 다음 것
TURN = math.radians(45)         # 제자리 돌기 한 번


class AttachMixin:
    def setup_attach(self):
        self.balance = False       # 엔진이 균형 계산 중인가
        self.state = {}
        self.next_query = 0.0
        self.started = time.monotonic()
        self.last_state = None     # (시각, 자리, yaw) — 속도 계산
        self.drove = (0.0, 0.0)
        self.walk_plan = None      # 시킨 걷기 (방향, 굽음)
        self.retry_at = 0.0
        self.static_tf = None
        if self.prefix and StaticTransformBroadcaster is not None:   # 여러 로봇을 RViz 한 화면에 — 모두 LotCAD 원점 기준
            self.static_tf = StaticTransformBroadcaster(self)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = "world", self.odom_frame
            t.transform.rotation.w = 1.0
            self.static_tf.sendTransform(t)

    def finish(self, why):
        raise SystemExit(f"LotCAD: {why}")

    def query(self):
        r = self.link.call({"type": "robot_state", "robot": self.attach}, timeout=3.0)
        if r is None:
            return False
        if r.get("isError"):
            self.finish(r.get("error"))
        if not self.robot:
            self.get_logger().info(f"로봇 '{self.attach}' 에 붙음 — 관절 {len(r['joints']['name'])}개")
        self.robot = self.attach
        self.state = r
        return True

    def adopt(self):
        """엔진의 자리·관절을 그대로 받는다."""
        x, y, z, w = self.state["orientation"]
        self.x, self.y, self.z = self.state["position"]
        self.yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.tilt = q_mul(q_yaw(-self.yaw), (x, y, z, w))
        j = self.state["joints"]
        self.q = dict(zip(j["name"], j["position"]))
        self.sent_q = dict(self.q)

    def fresh_cmd(self):
        return self.cmd if time.monotonic() - self.cmd_time <= self.cmd_timeout else (0.0, 0.0)

    def attach_tick(self):
        now = time.monotonic()
        if not self.link.connected():
            if self.link.generation:
                self.finish("LotCAD 가 닫혔습니다")
            if now - self.started > 15.0:
                self.finish(f"LotCAD 에 붙지 못했습니다({self.host}:{self.port})")
            return
        dt = 0.0 if self.last_tick is None else min(0.2, now - self.last_tick)
        self.last_tick = now
        wheels = self.drive is not None and bool(self.drive.wheels)
        if self.balance or not self.robot or now >= self.next_query:
            if not self.query():
                return
            self.next_query = now + 0.2
            was, self.balance = self.balance, bool(self.state["balance"])
            idle = not self.targets and (not wheels or self.fresh_cmd() == (0.0, 0.0))
            if self.balance or was or idle or not self.q:
                self.adopt()           # 사람이 LotCAD 에서 옮긴 자리·관절도 따라간다
            if was != self.balance:
                self.targets, self.last_state, self.drove, self.walk_plan = {}, None, (0.0, 0.0), None
        if self.balance:
            self.measure(now)
            self.command(now)
        else:
            if not wheels and self.fresh_cmd() != (0.0, 0.0):
                self.cmd = (0.0, 0.0)
                self.get_logger().warn("/cmd_vel: LotCAD 로봇 창에서 [모두 세우기] 를 먼저 누르세요", throttle_duration_sec=5.0)
            self.push(self.step(dt))
            self.targets = {n: v for n, v in self.targets.items() if self.q.get(n) != v}
        self.publish_state()

    def measure(self, now):
        """물리가 움직인 자리의 차이로 속도(차체 기준)."""
        if self.last_state is not None:
            t, x, y, yaw = self.last_state
            if now - t < 0.05:
                return
            c, s, dt = math.cos(self.yaw), math.sin(self.yaw), now - t
            dx, dy = (self.x - x) / dt, (self.y - y) / dt
            self.twist = (dx * c + dy * s, -dx * s + dy * c, math.remainder(self.yaw - yaw, 2 * math.pi) / dt)
        self.last_state = (now, self.x, self.y, self.yaw)

    def command(self, now):
        v, w = self.fresh_cmd()
        if (v > 0 and any(b[0] for b in self.blocked.values())) or (v < 0 and any(b[1] for b in self.blocked.values())):
            v = 0.0
        if self.state.get("canDrive"):
            if (v, w) != self.drove and self.act(now, act="drive", v=v, w=w):   # 바뀔 때만 — 아니면 로봇 창의 단추를 덮어쓴다
                self.drove = (v, w)
        elif self.state.get("canWalk"):
            if v == 0.0 and w == 0.0:
                if self.walk_plan is not None:
                    self.act(now, act="stop")
                    self.walk_plan = None
                return
            busy = self.state.get("busy")
            plan = (math.copysign(1.0, v), max(-3.0, min(3.0, w / abs(v)))) if v else (0.0, math.copysign(1.0, w))
            if busy:
                if self.walk_plan is not None and (plan[0] != self.walk_plan[0] or abs(plan[1] - self.walk_plan[1]) > 0.2):
                    self.act(now, act="stop")      # 방향이 바뀌었다 — 서고 나서 새로
                    self.walk_plan = plan
            elif now >= self.retry_at:
                dist, turn = (plan[0] * STRIDE, plan[1] * STRIDE) if v else (0.0, plan[1] * TURN)
                if self.act(now, act="walk", distance=dist, turn=turn):
                    self.walk_plan = plan
        elif (v, w) != (0.0, 0.0):
            self.get_logger().warn("/cmd_vel: 걷거나 바퀴로 가는 로봇이 아니거나 균형 제어가 꺼져 있습니다", throttle_duration_sec=5.0)

    def act(self, now, **what):
        r = self.link.call(dict({"type": "robot_act", "robot": self.attach}, **what), timeout=3.0)
        if r is not None and not r.get("isError"):
            return True
        self.retry_at = now + 1.0
        if r is not None:
            self.get_logger().warn(f"{what['act']}: {r.get('error')}", throttle_duration_sec=5.0)
        return False

    def attach_joint_commands(self, msg):
        """세운 로봇·URDF 를 모르는 로봇의 관절 목표 — 한계는 엔진이 지킨다. 넘겼으면 True."""
        if not self.balance and self.model is not None:
            return False
        got = [(n, float(v)) for n, v in zip(msg.name, msg.position) if n in self.q and math.isfinite(v)]
        if got:
            self.link.send({"type": "joints", "robot": self.attach, "name": [n for n, _ in got], "position": [v for _, v in got]})
        if len(got) < len(msg.name):
            self.get_logger().warn(f"joint_commands: 모르는 관절 {[n for n in msg.name if n not in self.q]}", throttle_duration_sec=2.0)
        return True
