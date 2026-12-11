#!/bin/bash
# LotCAD 를 ROS 2 시뮬레이터로 — robot_state_publisher + LotCAD 다리를 한 번에 띄운다(README.md).
# 먼저 LotCAD 를 LOTCAD_LINK=1 로 띄우거나, 명령행에 link → Enter → on → Enter. 끝내려면 Ctrl+C(띄운 것을 다 닫는다).
#   ./run.sh                         시뮬레이터: 예제 차(urdf/lot_car.urdf) — /cmd_vel 로 몰고 /odom·/scan·/tf 를 받는다
#   ./run.sh urdf/picar_b.urdf.xacro  PiCar-B(Ackermann 조향 + 초음파 /ultrasonic)
#   ./run.sh my_car.urdf [--ros-args -p 이름:=값 …]   내 차 — 바퀴·조향·센서는 URDF 에서 읽는다(README.md)
#   ./run.sh view [URDF(기본 urdf/demo_arm.urdf)] [--ros-args …]   보기: 관절 슬라이더 창 → LotCAD 가 따라 그림
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
MODE=sim
if [ "${1:-}" = "view" ]; then MODE=view; shift; fi
DEFAULT_URDF="$HERE/urdf/lot_car.urdf"; [ "$MODE" = view ] && DEFAULT_URDF="$HERE/urdf/demo_arm.urdf"
if [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; then URDF="$(realpath "$1" 2>/dev/null || echo "$1")"; shift; else URDF="$DEFAULT_URDF"; fi
[ -f "$URDF" ] || { echo "URDF 가 없습니다: $URDF"; exit 1; }
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy 가 없습니다(/opt/ros/jazzy) — README.md 의 설치를 먼저"; exit 1; }
source /opt/ros/jazzy/setup.bash

# .xacro 면 펼친다 — robot_state_publisher 와 다리가 같은 URDF 를 쓴다
TMP_URDF=""
if [ "${URDF%.xacro}" != "$URDF" ]; then
    TMP_URDF="$(mktemp --suffix=.urdf)"
    xacro "$URDF" > "$TMP_URDF"
    URDF="$TMP_URDF"
fi

# URDF 는 매개변수 파일로(명령 인자로 넘기면 주석의 한글·'--' 때문에 robot_state_publisher 가 죽는다)
PARAMS="$(mktemp --suffix=.yaml)"
python3 - "$URDF" "$PARAMS" <<'EOF'
import sys, yaml
yaml.safe_dump({"robot_state_publisher": {"ros__parameters": {"robot_description": open(sys.argv[1], encoding="utf-8").read()}}},
               open(sys.argv[2], "w", encoding="utf-8"), allow_unicode=True)
EOF

PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
    rm -f "$PARAMS" ${TMP_URDF:+"$TMP_URDF"}
}
trap cleanup EXIT INT TERM

setsid ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$PARAMS" & PIDS+=($!)
if [ "$MODE" = view ]; then
    setsid ros2 run joint_state_publisher_gui joint_state_publisher_gui & PIDS+=($!)
    if [ $# -gt 0 ]; then setsid python3 "$HERE/lotcad_ros2_bridge.py" "$@" -p mode:=view & PIDS+=($!)
    else setsid python3 "$HERE/lotcad_ros2_bridge.py" --ros-args -p mode:=view & PIDS+=($!); fi
    echo "보기 — 관절 슬라이더 창을 움직이면 LotCAD 의 로봇이 따라 움직입니다. 끝내려면 Ctrl+C"
else
    setsid python3 "$HERE/lotcad_ros2_bridge.py" --urdf "$URDF" "$@" & PIDS+=($!)
    echo "시뮬레이터 — 다른 터미널에서 몰기:  ros2 run teleop_twist_keyboard teleop_twist_keyboard"
    echo "  토픽: /cmd_vel·/joint_commands(받음) · /odom · /joint_states · /tf · URDF 센서 토픽. 끝내려면 Ctrl+C"
fi
wait
