#!/usr/bin/env python3
"""앞에 장애물이 보이면 왼쪽으로 옆 차선 바꾸듯 비켜 지나가고, 조금 더 간 뒤 멈춘다(한 번).
/ultrasonic(Range)·/odom 을 보고 /cmd_vel 을 낸다 — LotCAD sim 다리와, 같은 /cmd_vel 을 받는 실물에 같이.
   python3 examples/avoid.py [--ros-args -p see:=0.6 -p side:=0.11 -p after:=0.25 -p speed:=0.1 -p turn_speed:=0.0(= speed)]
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
        self.state, self.range, self.odom = "forward", None, None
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
        if time.monotonic() > self.end and self.state != "done":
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
                self.state = "done"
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
