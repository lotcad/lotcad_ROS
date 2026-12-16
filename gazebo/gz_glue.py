#!/usr/bin/env python3
"""Gazebo 쪽을 LotCAD 다리와 같은 토픽으로 맞추는 작은 노드.

  /cmd_vel (Twist)              → /ackermann_steering_controller/reference (TwistStamped)
  /ultrasonic/scan (LaserScan)  → /ultrasonic (Range, 광선 최솟값 — LotCAD 다리와 같은 방식)
  /ackermann_steering_controller/odometry → /odom
  /joint_commands (JointState, 이름·position) → /head_controller/commands (머리 관절만)
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan, Range
from std_msgs.msg import Float64MultiArray

HEAD = ["head_pan_joint", "head_tilt_joint"]


class Glue(Node):
    def __init__(self):
        super().__init__("gz_glue")
        self.head = [0.0, 0.0]
        self.pub_ref = self.create_publisher(TwistStamped, "/ackermann_steering_controller/reference", 10)
        self.pub_range = self.create_publisher(Range, "/ultrasonic", 10)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_head = self.create_publisher(Float64MultiArray, "/head_controller/commands", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(LaserScan, "/ultrasonic/scan", self.on_scan, 10)
        self.create_subscription(Odometry, "/ackermann_steering_controller/odometry", self.pub_odom.publish, 10)
        self.create_subscription(JointState, "/joint_commands", self.on_joint_cmd, 10)

    def on_cmd(self, t):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.twist = t
        self.pub_ref.publish(m)

    def on_scan(self, s):
        r = Range()
        r.header = s.header
        r.header.frame_id = "ultrasonic_link"
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = s.angle_max - s.angle_min
        r.min_range, r.max_range = s.range_min, s.range_max
        hits = [x for x in s.ranges if math.isfinite(x) and s.range_min <= x <= s.range_max]
        r.range = min(hits) if hits else math.inf
        self.pub_range.publish(r)

    def on_joint_cmd(self, js):
        changed = False
        for n, p in zip(js.name, js.position):
            if n in HEAD:
                self.head[HEAD.index(n)] = p
                changed = True
        if changed:
            self.pub_head.publish(Float64MultiArray(data=list(self.head)))


def main():
    rclpy.init()
    rclpy.spin(Glue())


if __name__ == "__main__":
    main()
