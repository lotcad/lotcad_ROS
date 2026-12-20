#!/usr/bin/env python3
"""앞에 장애물이 보이면 왼쪽으로 옆 차선 바꾸듯 비켜 지나가고, 조금 더 간 뒤 멈춘다(한 번).
/ultrasonic(Range)·/odom 을 보고 /cmd_vel 을 낸다 — LotCAD sim 다리와, 같은 /cmd_vel 을 받는 실물에 같이.
   python3 examples/avoid.py [--ros-args -p see:=0.6 -p side:=0.11 -p after:=0.25 -p speed:=0.1 -p turn_speed:=0.0(= speed) -p go_back:=false -p loops:=1]
   side = 옆으로 비킬 거리(m). 조향 끝(13°)으로 S 자를 그리므로 앞으로는 약 2·R·sin θ 만큼 간다(R ≈ 0.63 m)."""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range

WHEELBASE, STEER_MAX = 0.145, math.radians(13.0)


class Avoid(Node):
    def __init__(self):
        super().__init__("avoid")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.see = float(p("see", 0.6))         # 이 거리(m) 안에 보이면 비키기 시작
        self.after = float(p("after", 0.25))    # 비킨 뒤 곧게 더 가는 거리
        self.speed = float(p("speed", 0.1))
        self.turn_speed = float(p("turn_speed", 0.0)) or self.speed   # 비킬 때 속도(늦추면 조향 지연 영향이 줄어든다)
        R = WHEELBASE / math.tan(STEER_MAX)
        side = float(p("side", 0.11))
        self.theta = math.acos(max(-1.0, 1.0 - side / (2 * R)))   # S 자 한쪽 호의 각
        self.w = self.turn_speed / R
        self.go_back = bool(p("go_back", False))   # 끝나면 같은 길을 후진으로 되짚어 출발점으로
        self.loops = int(p("loops", 1))             # go_back 일 때 몇 번 왕복
        self.state, self.range, self.odom = "forward", None, None
        self.start = None
        self.back_first = float(p("back_first", 0.0))   # >0: 지난번 끝 자리에서 시작 — 먼저 이만큼(m) 앞이었던 출발점으로 되짚어 감
        if self.back_first > 0:
            self.state = "back_straight"
        self.mark = None
        self.end = time.monotonic() + float(p("run_s", 40.0))
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Range, "/ultrasonic", self.on_range, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f"{self.see} m 안에 보이면 왼쪽으로 {side} m 비킴(호 {math.degrees(self.theta):.0f}° 두 번, 앞으로 약 {2*R*math.sin(self.theta):.2f} m)")

    def on_range(self, m):
        self.range = m.range if m.min_range <= m.range <= m.max_range else None

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def go(self, v, w):
        t = Twist(); t.linear.x = v; t.angular.z = w
        self.pub.publish(t)

    def tick(self):
        if self.odom is None:
            return
        x, y, yaw = self.odom
        if self.start is None:
            self.start = (x - self.back_first, y)
            self.mark = (x, y)
        if time.monotonic() > self.end and self.state != "done":
            self.loops = 0
            self.state = "done"
        if self.state == "forward":
            if self.range is not None and self.range < self.see:
                self.get_logger().info(f"장애물 {self.range:.2f} m — 왼쪽으로 비킴")
                self.state = "left"
            self.go(self.speed, 0.0)
        elif self.state == "left":
            self.go(self.turn_speed, self.w)
            if yaw >= self.theta:
                self.state = "right"
        elif self.state == "right":
            self.go(self.turn_speed, -self.w)
            if yaw <= 0.0:
                self.state, self.mark = "straight", (x, y)
                self.get_logger().info(f"비킴 끝 — 옆으로 {y:.2f} m")
        elif self.state == "straight":
            self.go(self.turn_speed, 0.0)
            if math.hypot(x - self.mark[0], y - self.mark[1]) >= self.after:
                self.state = "back_straight" if self.go_back else "done"
                self.mark = (x, y)
                if self.go_back:
                    self.get_logger().info("되돌아감 — 후진으로 같은 길")
        # ── 후진으로 되짚기: 곧게 → 오른쪽 호(조향 오른쪽) → 왼쪽 호(조향 왼쪽) → 출발 줄까지 곧게 ──
        elif self.state == "back_straight":
            self.go(-self.turn_speed, 0.0)
            if math.hypot(x - self.mark[0], y - self.mark[1]) >= self.after:
                self.state = "back_right"
        elif self.state == "back_right":
            self.go(-self.turn_speed, self.w)        # v<0 · w>0 → 조향 오른쪽, 뒤로 가며 yaw 가 θ 로
            if yaw >= self.theta:
                self.state = "back_left"
        elif self.state == "back_left":
            self.go(-self.turn_speed, -self.w)       # 조향 왼쪽, 뒤로 가며 yaw 가 0 으로
            if yaw <= 0.0:
                self.state = "back_home"
        elif self.state == "back_home":
            self.go(-self.turn_speed, 0.0)
            if x <= self.start[0]:
                self.loops -= 1
                self.get_logger().info(f"출발점 — 자리 x {x:.2f} y {y:.2f}, 남은 왕복 {self.loops}")
                self.state = "forward" if self.loops > 0 else "done"
        if self.state == "done":
            self.go(0.0, 0.0)
            self.get_logger().info(f"멈춤 — 자리 x {x:.2f} y {y:.2f}")
            raise SystemExit


def main():
    rclpy.init()
    n = Avoid()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.go(0.0, 0.0)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
