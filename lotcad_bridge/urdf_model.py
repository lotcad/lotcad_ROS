"""URDF 읽기 — 관절·센서·주행 장치(Drive)를 표준 태그에서 가려낸다. ROS 를 모른다(xacro 펼치기만 명령으로).

  바퀴   = continuous 관절(축 Y) + 원기둥 모양 링크
  구동   = <ros2_control> velocity 명령 관절
  조향   = <ros2_control> position 명령 + 축 Z + 그 밑에 바퀴 → Ackermann, 없으면 차동 구동
  센서   = <gazebo reference><sensor type="ray|gpu_ray|lidar|gpu_lidar">
"""
import math
import subprocess
import xml.etree.ElementTree as ET

from .geom import q_axis, q_mul, q_rot, q_rpy

# sensor_msgs/Range.radiation_type 와 같은 값
ULTRASOUND = 0
INFRARED = 1


def _vec(s, default=(0.0, 0.0, 0.0)):
    if not s:
        return tuple(default)
    try:
        v = [float(t) for t in s.split()]
    except ValueError:
        return tuple(default)
    return tuple((v + list(default))[:3])


def _text(elem, path, default=None):
    e = elem.find(path) if elem is not None else None
    return e.text.strip() if e is not None and e.text else default


class Joint:
    def __init__(self, e):
        self.name = e.get("name")
        self.type = e.get("type", "fixed")
        self.parent = e.find("parent").get("link")
        self.child = e.find("child").get("link")
        o = e.find("origin")
        self.xyz = _vec(o.get("xyz") if o is not None else None)
        self.rpy = _vec(o.get("rpy") if o is not None else None)
        a = e.find("axis")
        ax = _vec(a.get("xyz") if a is not None else None, (1.0, 0.0, 0.0))   # URDF 기본 축 = X
        n = math.sqrt(sum(c * c for c in ax)) or 1.0
        self.axis = tuple(c / n for c in ax)
        lim = e.find("limit")
        self.lower = float(lim.get("lower", 0)) if lim is not None else 0.0
        self.upper = float(lim.get("upper", 0)) if lim is not None else 0.0
        self.velocity = float(lim.get("velocity", 1.0)) if lim is not None else 1.0
        self.limited = self.type in ("revolute", "prismatic") and self.upper > self.lower

    @property
    def movable(self):
        return self.type in ("revolute", "continuous", "prismatic")

    def clamp(self, v):
        return min(max(v, self.lower), self.upper) if self.limited else v


class Sensor:
    """<gazebo reference><sensor> 의 광선 센서 하나."""

    def __init__(self, link, e):
        self.link = link
        self.name = e.get("name", link)
        ray = e.find("ray")
        if ray is None:
            ray = e.find("lidar")
        self.samples = max(1, int(float(_text(ray, "scan/horizontal/samples", "1"))))
        self.angle_min = float(_text(ray, "scan/horizontal/min_angle", "0"))
        self.angle_max = float(_text(ray, "scan/horizontal/max_angle", "0"))
        self.range_min = float(_text(ray, "range/min", "0"))
        self.range_max = float(_text(ray, "range/max", "10"))
        self.rate = float(_text(e, "update_rate", "10"))
        self.topic = _text(e, "topic")
        self.kind = "scan"
        self.radiation = ULTRASOUND
        self.frame = link
        plugin = e.find("plugin")
        if plugin is not None:
            for rm in plugin.iter("remapping"):
                t = (rm.text or "").strip()
                if t.startswith("~/out:="):
                    self.topic = t.split(":=", 1)[1]
            if (_text(plugin, "output_type") or "").replace("::", "/").endswith("Range"):
                self.kind = "range"
            if (_text(plugin, "radiation_type") or "ultrasound").lower().startswith("infra"):
                self.radiation = INFRARED
            self.frame = _text(plugin, "frame_name", link)
        self.topic = self.topic or self.name
        # 광선 각도 — 한 바퀴면 끝 광선이 처음과 겹치지 않게
        n = self.samples
        span = self.angle_max - self.angle_min
        if n == 1:
            self.a0 = self.a1 = 0.5 * (self.angle_min + self.angle_max)
            self.inc = 0.0
        elif span >= 2 * math.pi - 1e-3:
            self.inc = span / n
            self.a0, self.a1 = self.angle_min, self.angle_min + self.inc * (n - 1)
        else:
            self.inc = span / (n - 1)
            self.a0, self.a1 = self.angle_min, self.angle_max


RAY_SENSORS = ("ray", "gpu_ray", "lidar", "gpu_lidar")


class UrdfModel:
    def __init__(self, text):
        root = ET.fromstring(text)
        self.name = root.get("name", "")
        self.links = [l.get("name") for l in root.findall("link")]
        self.joints = {}
        for e in root.findall("joint"):
            if e.find("parent") is not None and e.find("child") is not None:
                j = Joint(e)
                self.joints[j.name] = j
        self.by_child = {j.child: j for j in self.joints.values()}
        roots = [l for l in self.links if l not in self.by_child]
        self.root = roots[0] if roots else ""
        # 링크 모양 — collision 이 있으면 그것, 없으면 첫 visual
        self.shape = {}
        for l in root.findall("link"):
            for tag in ("collision", "visual"):
                g = l.find(f"{tag}/geometry")
                if g is None:
                    continue
                c = g.find("cylinder")
                if c is not None:
                    self.shape[l.get("name")] = ("cylinder", float(c.get("radius", 0)), float(c.get("length", 0)))
                elif g.find("box") is not None:
                    self.shape[l.get("name")] = ("box",)
                elif g.find("sphere") is not None:
                    self.shape[l.get("name")] = ("sphere", float(g.find("sphere").get("radius", 0)))
                break
        # ros2_control 명령 인터페이스
        self.commands = {}
        for rc in root.findall("ros2_control"):
            for je in rc.findall("joint"):
                self.commands.setdefault(je.get("name"), set()).update(c.get("name") for c in je.findall("command_interface"))
        # 센서
        self.sensors, self.skipped_sensors = [], []
        for g in root.findall("gazebo"):
            ref = g.get("reference")
            for s in g.findall("sensor"):
                if ref and s.get("type") in RAY_SENSORS and (s.find("ray") is not None or s.find("lidar") is not None):
                    self.sensors.append(Sensor(ref, s))
                else:
                    self.skipped_sensors.append(f"{s.get('name')}({s.get('type')})")

    def pose(self, link, q=None):
        """루트에서 본 link 자리 (xyz, 쿼터니언) — q: 관절 이름 → 값(없으면 0)."""
        chain = []
        cur = link
        while cur != self.root:
            j = self.by_child.get(cur)
            if j is None:
                return None
            chain.append(j)
            cur = j.parent
        pos, rot = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
        for j in reversed(chain):
            d = q_rot(rot, j.xyz)
            pos = (pos[0] + d[0], pos[1] + d[1], pos[2] + d[2])
            rot = q_mul(rot, q_rpy(*j.rpy))
            v = (q or {}).get(j.name, 0.0)
            if j.type in ("revolute", "continuous"):
                rot = q_mul(rot, q_axis(j.axis, v))
            elif j.type == "prismatic":
                d = q_rot(rot, tuple(a * v for a in j.axis))
                pos = (pos[0] + d[0], pos[1] + d[1], pos[2] + d[2])
        return pos, rot

    def ancestors(self, link):
        """link 위 관절들(가까운 것부터)."""
        out = []
        while link in self.by_child:
            j = self.by_child[link]
            out.append(j)
            link = j.parent
        return out


def expand_xacro(path):
    if path.endswith(".xacro"):
        return subprocess.run(["xacro", path], check=True, capture_output=True, text=True).stdout
    with open(path, encoding="utf-8") as f:
        return f.read()


def engine_urdf(text):
    """엔진에 보낼 URDF — 이름 붙은 색을 풀어 넣고, 링크의 둘째 이후 <visual> 은 고정 관절 보조 링크로 나눈다."""
    root = ET.fromstring(text)
    colors = {}
    for m in root.iter("material"):
        c = m.find("color")
        if m.get("name") and c is not None and c.get("rgba"):
            colors.setdefault(m.get("name"), c.get("rgba"))
    for tag in ("gazebo", "ros2_control", "transmission"):   # 엔진은 안 쓴다
        for e in root.findall(tag):
            root.remove(e)
    for link in list(root.findall("link")):
        visuals = link.findall("visual")
        for v in visuals:
            m = v.find("material")
            if m is not None and m.find("color") is None and m.get("name") in colors:
                ET.SubElement(m, "color", rgba=colors[m.get("name")])
        for i, v in enumerate(visuals[1:], 1):
            link.remove(v)
            name = f"{link.get('name')}__visual{i}"
            extra = ET.SubElement(root, "link", name=name)
            extra.append(v)
            j = ET.SubElement(root, "joint", name=name + "_joint", type="fixed")
            ET.SubElement(j, "parent", link=link.get("name"))
            ET.SubElement(j, "child", link=name)
    _fill_massless(root)
    return ET.tostring(root, encoding="unicode")


def _fill_massless(root):
    """고정 관절로 한 덩어리인 링크 중 하나라도 무게가 적혀 있으면, 안 적힌 링크에 아주 작은 무게를 준다.
    엔진은 무게가 없거나 0 인 링크를 부피×밀도로 셈해 덩어리 무게에 또 더한다. 덩어리에 무게가 하나도 없으면 그 어림에 맡긴다."""
    links = {l.get("name"): l for l in root.findall("link")}
    group = {n: {n} for n in links}
    for j in root.findall("joint"):
        a, b = j.find("parent").get("link"), j.find("child").get("link")
        if j.get("type") == "fixed" and a in group and b in group and group[a] is not group[b]:
            group[a] |= group[b]
            for n in group[b]:
                group[n] = group[a]

    def mass(name):
        m = links[name].find("inertial/mass")
        return float(m.get("value", 0)) if m is not None else 0.0

    weighed = {n for n in links if mass(n) > 0}
    for n, link in links.items():
        if n in weighed or not group[n] & weighed:
            continue
        for e in link.findall("inertial"):
            link.remove(e)
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "mass", value="1e-6")
        ET.SubElement(inertial, "inertia", ixx="0", ixy="0", ixz="0", iyy="0", iyz="0", izz="0")


class Drive:
    """URDF 에서 읽은 주행 장치 — 바퀴·구동·조향."""

    def __init__(self, model):
        self.wheels = {}           # 관절 → (반지름, 축 부호, 조향 관절 | None, x, y)
        for j in model.joints.values():
            sh = model.shape.get(j.child)
            if j.type == "continuous" and abs(j.axis[1]) > 0.9 and sh and sh[0] == "cylinder":
                steer = next((a.name for a in model.ancestors(j.parent) if a.type == "revolute" and abs(a.axis[2]) > 0.9), None)
                (x, y, _), _ = model.pose(j.child)
                self.wheels[j.name] = (sh[1], 1.0 if j.axis[1] > 0 else -1.0, steer, x, y)
        has_control = bool(model.commands)
        self.steer = sorted({w[2] for w in self.wheels.values() if w[2]
                             and (not has_control or "position" in model.commands.get(w[2], ()))})
        if has_control:
            self.driven = [n for n in self.wheels if "velocity" in model.commands.get(n, ())]
        else:
            self.driven = [n for n, w in self.wheels.items() if not w[2]]
        self.ackermann = False
        rear = [w for w in self.wheels.values() if not w[2]]
        if self.steer and rear:
            self.x_rear = sum(w[3] for w in rear) / len(rear)
            self.steer_pos = {}
            for s in self.steer:
                (x, y, _), _ = model.pose(model.joints[s].child)
                self.steer_pos[s] = (x - self.x_rear, y)
            self.L = sum(p[0] for p in self.steer_pos.values()) / len(self.steer_pos)
            js = [model.joints[s] for s in self.steer]
            self.limit = min(min(abs(j.lower), abs(j.upper)) if j.limited else 0.6 for j in js)
            self.steer_speed = min(j.velocity for j in js)
            self.ackermann = self.L > 0.01

    def describe(self):
        if not self.wheels:
            return "바퀴 없음 — /cmd_vel 은 차체만 옮긴다"
        kind = (f"Ackermann(축간 {self.L:.3f} m, 조향 ±{math.degrees(self.limit):.0f}°)" if self.ackermann
                else "차동 구동")
        return f"{kind} · 구동 {self.driven} · 조향 {self.steer or '없음'} · 바퀴 {len(self.wheels)}개"


# ── 엔진 연결 ──
