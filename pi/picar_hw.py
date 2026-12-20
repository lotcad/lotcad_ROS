"""PiCar-B 하드웨어 한 겹 — 영점 기준 각도(도)로 서보를, -1..1 로 뒷바퀴 모터를.
picar_driver.py(ROS) 와 head.py(손으로) 가 같이 쓴다. 각도·상태 파일 형식도 같다."""
import json
import os

from pca9685 import ADS7830, PCA9685

HERE = os.path.dirname(os.path.abspath(__file__))
AXES = ("pan", "tilt", "steer")


def load_calib(path=None):
    return json.load(open(path or os.path.join(HERE, "picar_calib.json")))


class Picar:
    def __init__(self, calib, dry=False):
        self.c = calib
        self.dry = dry
        self.pca = PCA9685(calib.get("i2c_bus", 1), int(calib["pca9685_address"], 16), dry=dry)
        self.adc = None

    # ── 서보 ──
    def clamp(self, axis, deg):
        a = self.c[axis]
        return max(a["min_deg"], min(a["max_deg"], deg))

    def us_of(self, axis, deg):
        a = self.c[axis]
        return a["zero_us"] + a.get("sign", 1) * deg * a.get("us_per_deg", self.c["us_per_deg"])  # 축마다 다르면 덮어씀(조향: 바퀴 각 기준)

    def servo(self, axis, deg):
        """범위로 자른 각도를 바로 쓴다(천천히 가는 건 부르는 쪽이 한다). 실제로 쓴 각도를 돌려준다."""
        deg = self.clamp(axis, deg)
        self.pca.pulse_us(self.c[axis]["channel"], self.us_of(axis, deg))
        return deg

    def servo_release(self, axis):
        self.pca.release(self.c[axis]["channel"])

    # ── 뒷바퀴 모터(H 브리지 두 핀) ──
    def motor(self, u):
        """u = -1..1 (+ = 앞). max_duty 로 한 번 더 줄인다."""
        m = self.c["motor"]
        u = max(-1.0, min(1.0, u)) * m.get("sign", 1)
        lo = m.get("min_duty", 0.0)          # 이보다 약하면 바닥에서 안 움직인다 — 0 이 아니면 lo..max_duty 로 펼친다
        d = (lo + (m["max_duty"] - lo) * abs(u)) if abs(u) > 0.01 else 0.0
        fwd, back = (m["in1"], m["in2"]) if u >= 0 else (m["in2"], m["in1"])
        self.pca.duty(back, 0.0)
        self.pca.duty(fwd, d)

    def motor_stop(self):
        m = self.c["motor"]
        self.pca.duty(m["in1"], 0.0)
        self.pca.duty(m["in2"], 0.0)

    # ── 배터리 ──
    def battery_v(self):
        b = self.c.get("battery")
        if self.dry or not b:
            return None
        if self.adc is None:
            self.adc = ADS7830(self.c.get("i2c_bus", 1), int(b["ads7830_address"], 16))
        return self.adc.read(b["channel"]) / 255.0 * b["vref"] / b["divider"]


def load_state(path):
    try:
        st = json.load(open(path))
    except Exception:
        st = {}
    return {k: float(st.get(k, 0.0)) for k in AXES}


def save_state(path, st):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump({k: round(v, 2) for k, v in st.items()}, f)
    os.replace(tmp, path)
