#!/bin/bash
# LotCAD 로봇 창의 [ROS 2 연결] 이 부른다 — 놓인 로봇 하나를 ROS 2 에 잇는다(다리 --attach + robot_state_publisher).
#   connect.sh --port 7700 --robot "로봇 이름" --ns talos [--urdf 파일.urdf]
# 토픽은 /<ns>/ 아래: cmd_vel·joint_commands(받음), joint_states·odom·센서(냄). 어느 하나가 끝나면 모두 끝난다.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
PORT=7700 ROBOT="" NS="" URDF=""
while [ $# -gt 0 ]; do
    case "$1" in
        --port) PORT="$2";; --robot) ROBOT="$2";; --ns) NS="$2";; --urdf) URDF="$2";;
        *) echo "LotCAD: 모르는 인자 $1"; exit 2;;
    esac
    shift 2
done
[ -n "$ROBOT" ] && [ -n "$NS" ] || { echo "LotCAD: --robot 과 --ns 가 필요합니다"; exit 2; }
SETUP=/opt/ros/jazzy/setup.bash
[ -f "$SETUP" ] || SETUP="$(ls /opt/ros/*/setup.bash 2>/dev/null | tail -1)"
[ -f "$SETUP" ] || { echo "LotCAD: ROS 2 가 없습니다(/opt/ros)"; exit 1; }
source "$SETUP"

TMP="$(mktemp -d)"
cleanup() {
    trap - EXIT; trap "" INT TERM
    kill -TERM $(jobs -p) 2>/dev/null || true
    wait 2>/dev/null || true      # ROS 에서 이름을 지우고 끝나게 기다린다
    rm -rf "$TMP"
}
trap cleanup EXIT
trap 'cleanup; exit 0' INT TERM

ARGS=()
if [ -n "$URDF" ]; then
    case "$URDF" in *.xacro) xacro "$URDF" > "$TMP/robot.urdf"; URDF="$TMP/robot.urdf";; esac
    ARGS=(--urdf "$URDF")
    # URDF 는 매개변수 파일로(명령 인자로 넘기면 주석의 한글·'--' 때문에 robot_state_publisher 가 죽는다)
    python3 - "$URDF" "$TMP/params.yaml" "$NS/" <<'PY'
import sys, yaml
yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": open(sys.argv[1], encoding="utf-8").read(), "frame_prefix": sys.argv[3]}}},
               open(sys.argv[2], "w", encoding="utf-8"), allow_unicode=True)
PY
    "$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" \
        --ros-args -r __ns:="/$NS" --params-file "$TMP/params.yaml" &
fi
python3 "$HERE/lotcad_ros2_bridge.py" --attach "$ROBOT" "${ARGS[@]}" --ros-args -r __ns:="/$NS" -p port:="$PORT" &
wait -n || {
    rc=$?
    [ $rc -le 128 ] || echo "LotCAD: 연결 프로그램이 갑자기 꺼졌습니다(신호 $((rc - 128)))"
    exit $rc
}
