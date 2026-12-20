#!/usr/bin/env python3
"""키보드로 PiCar-B — 조향·머리는 /joint_commands, 주행은 /cmd_vel.
PC 든 Pi 든 같은 ROS 네트워크면 어디서나:  python3 pi/teleop_keys.py

  w / x   앞 / 뒤로 조금(누를 때마다 0.5초)   스페이스  바로 멈춤
  a / d   조향 왼쪽 / 오른쪽 4.5°               s  조향 가운데
  j / l   머리 왼쪽 / 오른쪽 15°                i / k  머리 위 / 아래 10°
  o       머리 정면(좌우·위아래 0)               q  끝
모터는 드라이버를 drive:=true 로 켰을 때만 돈다(start.sh -p drive:=true). 아니면 w/x 는 아무것도 안 한다.
각도는 영점 기준, 범위는 드라이버가 picar_calib.json 으로 한 번 더 자른다."""
import math
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

STEP = {"steer": 4.5, "pan": 15.0, "tilt": 10.0}   # 조향 3번이면 끝(±13°)
LIM = {"steer": 13.0, "pan": 30.0, "tilt_up": 10.0, "tilt_down": -30.0}
SPEED = 0.25        # m/s — 드라이버에서 듀티 0.25/0.5 × max_duty 0.4 = 0.2 (바퀴 띄워 돌던 세기)
PULSE = 0.5         # 한 번 누를 때 가는 시간(초)
WHEELBASE = 0.145


def main():
    rclpy.init()
    node = rclpy.create_node("picar_teleop_keys")
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    pub_cmd = node.create_publisher(Twist, "/cmd_vel", 10)
    st = {"steer": 0.0, "pan": 0.0, "tilt": 0.0}
    sent = set()                       # 한 번이라도 움직인 축만 보낸다(힘 뺀 서보를 깨우지 않게)
    drive = {"v": 0.0, "until": 0.0}

    def show():
        v = drive["v"] if time.monotonic() < drive["until"] else 0.0
        print(f"\r조향 {st['steer']:+5.1f}°  머리 좌우 {st['pan']:+4.0f}°  위아래 {st['tilt']:+4.0f}°  주행 {v:+.2f} m/s   ",
              end="", flush=True)

    def send():
        m = JointState()
        names = {"steer": ["front_left_steer_joint"], "pan": ["head_pan_joint"], "tilt": ["head_tilt_joint"]}
        val = {"steer": math.radians(st["steer"]), "pan": math.radians(st["pan"]), "tilt": -math.radians(st["tilt"])}
        for ax in sent:
            m.name += names[ax]
            m.position.append(val[ax])
        pub.publish(m)

    def send_cmd(v):
        t = Twist()
        t.linear.x = v
        t.angular.z = v * math.tan(math.radians(st["steer"])) / WHEELBASE   # 지금 조향 그대로(드라이버가 바퀴를 곧게 돌리지 않게)
        pub_cmd.publish(t)

    keys = {"a": ("steer", +1), "d": ("steer", -1), "j": ("pan", +1), "l": ("pan", -1), "i": ("tilt", +1), "k": ("tilt", -1)}
    print(__doc__)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    moving = False
    try:
        tty.setcbreak(fd)
        while True:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                c = sys.stdin.read(1).lower()
                if c == "q":
                    break
                if c in keys:
                    ax, d = keys[c]
                    lo, hi = (LIM["tilt_down"], LIM["tilt_up"]) if ax == "tilt" else (-LIM[ax], LIM[ax])
                    st[ax] = max(lo, min(hi, st[ax] + d * STEP[ax]))
                    sent.add(ax)
                    send()
                elif c == "s":
                    st["steer"] = 0.0
                    sent.add("steer")
                    send()
                elif c == "o":
                    st["pan"] = st["tilt"] = 0.0
                    sent.update(("pan", "tilt"))
                    send()
                elif c in "wx":
                    drive["v"] = SPEED if c == "w" else -SPEED
                    drive["until"] = time.monotonic() + PULSE
                elif c == " ":
                    drive["until"] = 0.0
                show()
            # 주행: 누른 뒤 PULSE 동안 10 Hz 로 보내고, 끝나면 0 을 한 번
            if time.monotonic() < drive["until"]:
                send_cmd(drive["v"])
                moving = True
            elif moving:
                send_cmd(0.0)
                moving = False
                show()
    finally:
        send_cmd(0.0)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
