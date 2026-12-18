#!/bin/bash
# Pi 에서 실행: ROS 컨테이너(ros) 안에 picar_driver 를 (다시) 띄운다.
#   ~/ros_ws/picar/start.sh                 조향·머리만 (모터 꺼짐)
#   ~/ros_ws/picar/start.sh -p drive:=true  모터까지 — 바닥에 내려놓고만
#   ~/ros_ws/picar/start.sh stop            끄기
for i in $(seq 30); do docker exec ros true 2>/dev/null && break; sleep 2; done
docker exec ros pkill -INT -f "picar_driver.py|picar_state.py" 2>/dev/null; sleep 1
[ "$1" = stop ] && { echo "picar_driver 멈춤"; exit 0; }
docker exec -d ros bash -c "source /opt/ros/jazzy/setup.bash && cd /ros_ws/picar && exec python3 picar_driver.py --ros-args $* > /ros_ws/picar_driver.log 2>&1"
sleep 3; tail -3 ~/ros_ws/picar_driver.log
