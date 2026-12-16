#!/usr/bin/env bash
# PiCar-B 를 Gazebo Harmonic 에서 — LotCAD sim 모드와 같은 토픽(/cmd_vel·/odom·/ultrasonic·/joint_commands)으로.
#   ./gazebo/run_gz.sh                 화면 없이(headless)
#   GUI=1 ./gazebo/run_gz.sh           가제보 창도 띄움
#   WORLD=내월드.sdf ./gazebo/run_gz.sh
# 필요: sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
source /opt/ros/jazzy/setup.bash
export GZ_IP="${GZ_IP:-127.0.0.1}"   # gz 내부 통신은 이 PC 안에서만 (방화벽·와이파이 멀티캐스트 문제 피함)
WORLD="${WORLD:-$HERE/compare_world.sdf}"
TMP="$(mktemp -d)"
pids=()
cleanup() { for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; wait 2>/dev/null; rm -rf "$TMP"; }
trap cleanup EXIT INT TERM

xacro "$ROOT/urdf/picar_b.urdf.xacro" hardware:=gazebo controllers:="$HERE/picar_b_controllers.yaml" > "$TMP/picar_b.urdf"
python3 - "$TMP/picar_b.urdf" "$TMP/rsp.yaml" <<'PY'
import sys, yaml
urdf = open(sys.argv[1]).read()
yaml.safe_dump({"robot_state_publisher": {"ros__parameters": {"robot_description": urdf, "use_sim_time": True}}}, open(sys.argv[2], "w"))
PY

if [ -n "$GUI" ]; then gz sim -r "$WORLD" & else gz sim -s -r --headless-rendering "$WORLD" & fi
pids+=($!)
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$TMP/rsp.yaml" & pids+=($!)
ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /ultrasonic/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan & pids+=($!)
sleep 2
ros2 run ros_gz_sim create -topic robot_description -name picar_b -z 0.01
ros2 run controller_manager spawner joint_state_broadcaster ackermann_steering_controller head_controller \
  --controller-manager-timeout 30
python3 "$HERE/gz_glue.py" --ros-args -p use_sim_time:=true & pids+=($!)
echo "준비 끝 — 예: ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'"
wait
