#!/usr/bin/env python3
"""앞으로 가다가 초음파에 장애물이 가까우면 살짝 뒤로 — 계속 반복. LotCAD sim 이든 실물이든 /cmd_vel·/ultrasonic 만 쓴다.
   python3 examples/bounce.py [--ros-args -p near:=0.20 -p speed:=0.10 -p back_s:=0.8 -p run_s:=120]
   Ctrl+C 또는 run_s 가 지나면 멈춤(0 을 보내고 끝)."""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range


class Bounce(Node):
    def __init__(self):
        super().__init__("bounce")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.near = float(p("near", 0.20))      # 이 거리(m) 안이면 뒤로
        self.speed = float(p("speed", 0.10))    # m/s
        self.back_s = float(p("back_s", 0.8))   # 뒤로 가는 시간
        self.end = time.monotonic() + float(p("run_s", 120.0))
        self.range = None
        self.back_until = 0.0
        self.count = 0
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Range, p("range_topic", "/ultrasonic"), self.on_range, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"앞으로 {self.speed} m/s, {self.near} m 안이면 {self.back_s} 초 뒤로")

    def on_range(self, m):
        self.range = m.range if m.min_range <= m.range <= m.max_range else None   # 범위 밖 = 안 보임

    def tick(self):
        now = time.monotonic()
        if now > self.end:
            self.stop()
            raise SystemExit
        t = Twist()
        if now < self.back_until:
            t.linear.x = -self.speed
        elif self.range is not None and self.range < self.near:
            self.back_until = now + self.back_s
            self.count += 1
            self.get_logger().info(f"장애물 {self.range:.2f} m — 뒤로 ({self.count}번째)")
            t.linear.x = -self.speed
        else:
            t.linear.x = self.speed
        self.pub.publish(t)

    def stop(self):
        self.pub.publish(Twist())


def main():
    rclpy.init()
    n = Bounce()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.stop()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
