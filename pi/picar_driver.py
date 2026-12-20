#!/usr/bin/env python3
"""실제 PiCar-B ↔ ROS 2. LotCAD sim 다리와 같은 토픽을 받는다 — 명령 쪽은 그대로 두고 sim ↔ 실물만 바꾼다.

  받음  /cmd_vel         geometry_msgs/Twist     linear.x(m/s) → 뒷바퀴 모터, angular.z → 앞바퀴 조향(자전거 모형)
        /joint_commands  sensor_msgs/JointState  head_pan_joint · head_tilt_joint (rad, URDF 방향)
  보냄  /joint_states    10 Hz  머리·조향(명령한 값 — 서보는 실제 각을 알려주지 않는다), 바퀴(속도 적분, 추정)
        /robot_description  (latched, urdf 파라미터의 파일)
        /battery         sensor_msgs/BatteryState 1 Hz (dry_run 이 아닐 때)

  파라미터
    drive     (false)  true 일 때만 모터에 전기를 준다. false 면 조향만 따라 한다(책상 위 안전).
    dry_run   (false)  칩에 쓰지 않는다 — PC 에서 시험용.
    urdf      (/ros_ws/picar_b.urdf)
    calib     (이 파일 옆 picar_calib.json)
    state_file(/ros_ws/head_state.json)  head.py 와 같은 파일 — 다시 켤 때 여기서부터 천천히 간다.
    stop_front(0.04)  /ultrasonic(Range) 가 이 거리(m) 안이면 앞으로는 안 간다. 0 = 끔. LotCAD sim 의 가상 장애물에도 선다.

  켜는 순간 서보를 움직이지 않는다. 처음 명령이 와야 그 쪽으로 천천히 간다.
  /cmd_vel 이 cmd_timeout_s 동안 안 오면 모터를 끈다. 끌 때 모터는 끄고 서보는 그 자리에 붙잡아 둔다(고개 떨굼 방지)."""
import math
import os
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, JointState, Range
from std_msgs.msg import String

from picar_hw import AXES, Picar, load_calib, load_state, save_state

# URDF 치수(urdf/picar_b.urdf.xacro 와 맞출 것)
WHEELBASE, TRACK, WHEEL_R = 0.145, 0.114, 0.0325
STEER = ("front_left_steer_joint", "front_right_steer_joint")
WHEELS = ("rear_left_wheel_joint", "rear_right_wheel_joint", "front_left_wheel_joint", "front_right_wheel_joint")


class PicarDriver(Node):
    def __init__(self):
        super().__init__("picar_driver")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.drive = p("drive", False)
        dry = p("dry_run", False)
        urdf = p("urdf", "/ros_ws/picar_b.urdf")
        self.state_file = p("state_file", "/ros_ws/head_state.json")
        self.car = Picar(load_calib(p("calib", "") or None), dry=dry)
        c = self.car.c
        self.slew = c.get("servo_slew_deg_s", 60.0)
        self.m = c["motor"]
        self.stop_front = float(p("stop_front", 0.04))   # /ultrasonic 이 이 거리(m) 안이면 앞으로는 안 간다(0 = 끔)
        self.range, self.range_time = None, 0.0

        self.cur = load_state(self.state_file)    # 마지막으로 쓴 각(도) — 여기서부터 천천히
        self.target = {}                          # 축 → 목표(도). 없으면 손대지 않음
        self.steer_cmd = 0.0                      # 마지막 조향 명령(도, 보정 전)
        self.settled = {}                         # 축 → 마지막으로 움직였거나 명령받은 시각(힘 빼기용)
        self.powered = set()                      # 이 드라이버가 힘을 준 축
        self.v = 0.0
        self.cmd_time = 0.0
        self.wheel = [0.0] * 4
        self.saved = dict(self.cur)
        self.last = time.monotonic()

        if os.path.exists(urdf):
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_publisher(String, "/robot_description", latched).publish(String(data=open(urdf).read()))
        else:
            self.get_logger().warn(f"urdf 없음: {urdf} — /robot_description 안 보냄")
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_bat = self.create_publisher(BatteryState, "/battery", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(JointState, "/joint_commands", self.on_joint_commands, 10)
        # 초음파 — 지금은 LotCAD sim 다리가 내는 값(가상 장애물), 나중에 실물 초음파도 같은 토픽
        self.create_subscription(Range, p("range_topic", "/ultrasonic"), self.on_range, 10)
        self.create_timer(0.02, self.tick)        # 50 Hz — 서보 펄스 주기와 같다
        self.create_timer(0.1, self.publish_js)
        self.create_timer(1.0, self.slow_tick)
        self.get_logger().info(f"PiCar 드라이버: drive={self.drive} dry_run={dry} — 시작 각 {self.cur}")

    # ── 명령 ──
    def on_cmd_vel(self, msg):
        v, w = float(msg.linear.x), float(msg.angular.z)
        self.v = v
        self.cmd_time = time.monotonic()
        # drive_bias_deg: 달릴 때만 더하는 조향 보정(실물 미끄러짐·가속 차이 — 서 있을 땐 영점 그대로 곧다)
        bias = self.car.c["steer"].get("drive_bias_deg", 0.0)
        if abs(v) > 1e-4:
            deg = math.degrees(math.atan(w * WHEELBASE / v))
            self.steer_cmd = deg
            deg += bias
        elif abs(w) > 1e-4:
            deg = math.copysign(self.car.c["steer"]["max_deg"], w)
            self.steer_cmd = deg
        else:
            deg = self.steer_cmd                     # 멈춤 — 명령했던 조향(보정 뺀 값)으로
        self.target["steer"] = self.car.clamp("steer", deg)
        self.settled["steer"] = time.monotonic()     # 달리는 동안은 조향 힘을 빼지 않는다

    def on_range(self, m):
        self.range = m.range if m.min_range <= m.range <= m.max_range else None
        self.range_time = time.monotonic()

    def blocked_front(self, now):
        return (self.stop_front > 0 and self.range is not None and now - self.range_time < 0.5
                and self.range < self.stop_front)

    def on_joint_commands(self, msg):
        now = time.monotonic()
        for n in msg.name:
            ax = {"head_pan_joint": "pan", "head_tilt_joint": "tilt"}.get(n, "steer" if n in STEER else None)
            if ax:
                self.settled[ax] = now
        for n, q in zip(msg.name, msg.position):
            if n == "head_pan_joint":
                self.target["pan"] = self.car.clamp("pan", math.degrees(q))
            elif n == "head_tilt_joint":             # URDF Y 축 + = 숙임, 영점 각 + = 위
                self.target["tilt"] = self.car.clamp("tilt", -math.degrees(q))
            elif n in STEER:                         # 조향만 직접(모터 없이) — 가운데 각으로 본다
                self.steer_cmd = math.degrees(q)
                self.target["steer"] = self.car.clamp("steer", self.steer_cmd)

    # ── 하드웨어 ──
    def tick(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        for ax, t in list(self.target.items()):
            step = self.car.c[ax].get("slew_deg_s", self.slew) * dt   # 축마다 다르게(조향은 빠르게, 머리는 천천히)
            d = t - self.cur[ax]
            if ax not in self.powered:               # 힘이 빠져 있던 축 — 지금 자리부터 다시 잡는다
                self.car.servo(ax, self.cur[ax])
                self.powered.add(ax)
                self.settled[ax] = now
            if abs(d) > 1e-3:
                self.cur[ax] = self.car.servo(ax, self.cur[ax] + max(-step, min(step, d)))
                self.settled[ax] = now
            else:
                # release_after_s: 목표에 닿고 이만큼 지나면 힘을 뺀다(버티는 소리·전류 줄이기). 새 명령이 오면 다시 잡는다
                rel = self.car.c[ax].get("release_after_s")
                if rel is not None and now - self.settled.get(ax, now) > rel:
                    self.car.servo_release(ax)
                    self.powered.discard(ax)
                    del self.target[ax]

        fresh = now - self.cmd_time < self.m["cmd_timeout_s"]
        v = self.v if (self.drive and fresh) else 0.0
        if v > 0 and self.blocked_front(now):
            v = 0.0                                  # 앞이 막힘 — 뒤로만 간다
        if v:
            self.car.motor(v / self.m["full_speed_mps"])
        else:
            self.car.motor_stop()
        # 바퀴 각(추정 — 엔코더 없음): 뒷바퀴는 v, 앞바퀴도 같은 속도로 근사
        for i in range(4):
            self.wheel[i] += v / WHEEL_R * dt

    def publish_js(self):
        s = math.tan(math.radians(self.cur["steer"]))
        # Ackermann: 안쪽 바퀴가 더 꺾인다(다리의 sim 과 같은 식, 기준 = 뒷축 가운데)
        left = math.atan2(WHEELBASE * s, WHEELBASE - (TRACK / 2) * s)
        right = math.atan2(WHEELBASE * s, WHEELBASE + (TRACK / 2) * s)
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = ["head_pan_joint", "head_tilt_joint", *STEER, *WHEELS]
        m.position = [math.radians(self.cur["pan"]), -math.radians(self.cur["tilt"]), left, right, *self.wheel]
        self.pub_js.publish(m)

    def slow_tick(self):
        if self.cur != self.saved:
            save_state(self.state_file, self.cur)
            self.saved = dict(self.cur)
        try:
            volt = self.car.battery_v()
        except OSError as e:
            self.get_logger().warn(f"배터리 읽기 실패: {e}", throttle_duration_sec=30.0)
            return
        if volt is not None:
            b = BatteryState()
            b.header.stamp = self.get_clock().now().to_msg()
            b.voltage = float(volt)
            b.present = volt > 1.0
            b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            self.pub_bat.publish(b)

    def shutdown(self):
        self.car.motor_stop()
        save_state(self.state_file, self.cur)


def main():
    rclpy.init()
    node = PicarDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
