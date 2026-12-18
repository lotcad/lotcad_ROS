#!/bin/bash
# PC 에서 실행: pi/ 와 URDF 를 Pi 의 ~/ros_ws 로 보낸다. picar_calib.json 은 Pi 에 없을 때만(영점은 Pi 쪽이 원본).
#   pi/deploy.sh [lot700@192.168.0.200] [--autostart]   --autostart = 부팅 때 start.sh (crontab @reboot, sudo 불필요)
set -e
cd "$(dirname "$0")"
PI=lot700@192.168.0.200; AUTO=
for a in "$@"; do case $a in --autostart) AUTO=1 ;; *) PI=$a ;; esac; done
source /opt/ros/jazzy/setup.bash
TMP=$(mktemp -d); trap 'rm -rf $TMP' EXIT
xacro ../urdf/picar_b.urdf.xacro > $TMP/picar_b.urdf
ssh $PI 'mkdir -p ~/ros_ws/picar'
scp -q pca9685.py picar_hw.py head.py picar_driver.py start.sh $PI:ros_ws/picar/
scp -q $TMP/picar_b.urdf $PI:ros_ws/picar_b.urdf
ssh $PI 'test -f ~/ros_ws/picar/picar_calib.json' || scp -q picar_calib.json $PI:ros_ws/picar/
ssh $PI 'chmod +x ~/ros_ws/picar/*.py ~/ros_ws/picar/start.sh'
if [ -n "$AUTO" ]; then
  ssh $PI '(crontab -l 2>/dev/null | grep -v picar/start.sh; echo "@reboot sleep 15 && \$HOME/ros_ws/picar/start.sh >> \$HOME/ros_ws/picar_start.log 2>&1") | crontab -'
  echo "부팅 때 자동 시작 등록"
fi
echo "보냄 → $PI:~/ros_ws/picar  (켜기: ssh $PI ros_ws/picar/start.sh)"
