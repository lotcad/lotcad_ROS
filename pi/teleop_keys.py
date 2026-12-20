#!/usr/bin/env python3
"""키보드로 PiCar-B 조향·머리 — /joint_commands 만 보낸다(모터는 절대 안 돌린다).
PC 든 Pi 든 같은 ROS 네트워크면 어디서나:  python3 pi/teleop_keys.py

  a / d   조향 왼쪽 / 오른쪽 4.5°     s  조향 가운데
  j / l   머리 왼쪽 / 오른쪽 15°     i / k  머리 위 / 아래 10°
  o       머리 정면(좌우·위아래 0)    q  끝
각도는 영점 기준, 범위는 드라이버가 picar_calib.json 으로 한 번 더 자른다."""
import math
import sys
import termios
import tty

import rclpy
from sensor_msgs.msg import JointState

STEP = {"steer": 4.5, "pan": 15.0, "tilt": 10.0}   # 조향 3번이면 끝(±13°)
LIM = {"steer": 13.0, "pan": 30.0, "tilt_up": 10.0, "tilt_down": -30.0}


def main():
    rclpy.init()
    node = rclpy.create_node("picar_teleop_keys")
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    st = {"steer": 0.0, "pan": 0.0, "tilt": 0.0}
    sent = set()                       # 한 번이라도 움직인 축만 보낸다(힘 뺀 서보를 깨우지 않게)

    def send():
        m = JointState()
        names = {"steer": ["front_left_steer_joint"], "pan": ["head_pan_joint"], "tilt": ["head_tilt_joint"]}
        val = {"steer": math.radians(st["steer"]), "pan": math.radians(st["pan"]), "tilt": -math.radians(st["tilt"])}
        for ax in sent:
            m.name += names[ax]
            m.position.append(val[ax])
        pub.publish(m)
        print(f"\r조향 {st['steer']:+5.0f}°   머리 좌우 {st['pan']:+5.0f}°   위아래 {st['tilt']:+5.0f}°   ", end="", flush=True)

    keys = {"a": ("steer", +1), "d": ("steer", -1), "j": ("pan", +1), "l": ("pan", -1), "i": ("tilt", +1), "k": ("tilt", -1)}
    print(__doc__)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while True:
            c = sys.stdin.read(1).lower()
            if c == "q":
                break
            if c in keys:
                ax, d = keys[c]
                lo, hi = (LIM["tilt_down"], LIM["tilt_up"]) if ax == "tilt" else (-LIM[ax], LIM[ax])
                st[ax] = max(lo, min(hi, st[ax] + d * STEP[ax]))
                sent.add(ax)
            elif c == "s":
                st["steer"] = 0.0
                sent.add("steer")
            elif c == "o":
                st["pan"] = st["tilt"] = 0.0
                sent.update(("pan", "tilt"))
            else:
                continue
            send()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
