#!/usr/bin/env python3
"""PiCar-B 서보를 손으로 — 영점 기준 각도로 천천히. 범위 밖은 잘라낸다(케이블 보호).
   ./head.py pan 10       머리 왼쪽 10°   (음수 = 오른쪽)
   ./head.py tilt -15     머리 아래 15°   (양수 = 위)
   ./head.py steer 10     앞바퀴 왼쪽 10° (음수 = 오른쪽)
   ./head.py zero         머리 정면(조향은 그대로)
   ./head.py off          머리 힘 빼기(고개가 숙여진다)
   ./head.py pan-off | tilt-off | steer-off   하나만 힘 빼기
   ./head.py servo90 1    혼 다시 끼우기용 — 그 채널 하나만 90°(1450 µs). 영점·범위 무시.
picar_driver.py 가 돌고 있으면 같이 쓰지 말 것(둘이 같은 칩에 쓴다)."""
import os
import sys
import time

from picar_hw import AXES, Picar, load_calib, load_state, save_state

STATE = os.environ.get("PICAR_STATE", os.path.expanduser("~/ros_ws/head_state.json"))


def move(car, axis, target, st):
    t = car.clamp(axis, target)
    if t != target:
        a = car.c[axis]
        print(f"{axis}: {target:g}° 는 범위 밖 → {t:g}° (범위 {a['min_deg']}..{a['max_deg']})")
    cur = st[axis]
    n = max(1, int(abs(t - cur)))
    for i in range(1, n + 1):
        car.servo(axis, cur + (t - cur) * i / n)
        time.sleep(0.04)
    st[axis] = t
    print(f"{axis} = {t:g}° (펄스 {car.us_of(axis, t):.0f} µs)")


def main(argv):
    car = Picar(load_calib(), dry=bool(os.environ.get("PICAR_DRY")))
    st = load_state(STATE)
    cmd = argv or ["zero"]
    if cmd[0] in AXES:
        move(car, cmd[0], float(cmd[1]), st)
    elif cmd[0] == "zero":
        move(car, "pan", 0, st)
        move(car, "tilt", 0, st)
    elif cmd[0] == "off":
        car.servo_release("pan")
        car.servo_release("tilt")
        print("머리 힘 뺌")
    elif cmd[0].endswith("-off") and cmd[0][:-4] in AXES:
        car.servo_release(cmd[0][:-4])
        print(f"{cmd[0][:-4]} 힘 뺌")
    elif cmd[0] == "servo90":
        ch = int(cmd[1])
        car.pca.pulse_us(ch, 1450)
        print(f"채널 {ch} = 90° (1450 µs). 혼을 정면으로 끼운 뒤 picar_calib.json 의 zero_us 를 1450 근처로.")
        return
    else:
        print(__doc__)
        return
    save_state(STATE, st)


if __name__ == "__main__":
    main(sys.argv[1:])
