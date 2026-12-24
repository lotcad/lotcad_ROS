#!/usr/bin/env python3
"""LotCAD ROS 2 다리 — LotCAD 를 ROS 2 시뮬레이터로 쓴다. 실행 중인 LotCAD 의 외부 연결(link, TCP 7700, 줄 하나 = JSON 하나)에 붙는다.

ROS 2 는 엔진 안에 넣지 않는다. 엔진은 ROS 를 모르는 일반 질의만 연다(로봇 싣기·관절·자리 놓기·광선 부채, lot_ext_link.h 주석이 규약) —
ROS 토픽·메시지·주행 계산은 전부 이 노드가 한다. 값은 ROS 단위(m·rad)로 보내고 엔진이 장면 단위(mm)로 바꾼다.

로봇 정의는 URDF 하나 — 실제 로봇·Gazebo 와 같은 파일을 그대로 쓴다(.xacro 면 펼쳐서):
  바퀴   = continuous 관절(축 Y) + 원기둥 모양 링크. 반지름·자리는 URDF 에서.
  구동   = <ros2_control> 에서 velocity 명령 관절(블록이 없으면 조향 밑이 아닌 바퀴 전부).
  조향   = <ros2_control> 에서 position 명령 + 축 Z + 그 밑에 바퀴가 있는 revolute 관절 → 있으면 Ackermann, 없으면 차동 구동.
  센서   = <gazebo reference="링크"><sensor type="ray|gpu_ray|lidar|gpu_lidar"> — 엔진 광선 부채로 흉내.
           플러그인 <output_type>sensor_msgs/Range</output_type> 이면 Range(초음파), 아니면 LaserScan.
           토픽은 <topic> 또는 플러그인 <remapping>~/out:=이름</remapping>, 없으면 센서 이름.
  엔진은 링크마다 첫 <visual> 하나·그 안의 <color> 만 읽으므로, 보내기 전에 이름 붙은 색을 풀어 넣고
  남는 <visual> 은 고정 관절로 붙인 보조 링크로 나눈다(ROS 쪽 URDF 는 그대로).

mode:=sim (기본) — LotCAD 가 시뮬레이터(Gazebo 자리)
  /cmd_vel (Twist)            → 차동 구동 또는 Ackermann(조향 서보 속도 = 관절 velocity 한계) → 엔진 robot_pose + 관절
  /joint_commands (JointState) → 바퀴·조향 밖의 관절(예: 머리 서보) 목표 — 관절 velocity 한계로 다가간다
  엔진 scan                    → 센서마다 /scan(LaserScan) 또는 /ultrasonic(Range) 같은 토픽
  계산한 자리                  → /odom + TF odom → base_link,  모든 움직이는 관절 → /joint_states
  센서 광선이 앞(뒤)으로 stop_front(stop_back) 안에서 막히면 그 방향으로는 안 간다.
mode:=view — LotCAD 가 보기 도구(RViz 자리): 실제 로봇·다른 시뮬레이터가 내는 상태를 따라 그린다
  /robot_description → robot_load · /joint_states → joints · TF fixed_frame → base_frame → robot_pose

--attach 이름 — LotCAD 로봇 창의 [ROS 2 연결](connect.sh 가 부른다, lotcad_bridge/attach.py)
  이미 놓인 로봇에 붙는다. 토픽·TF 는 로봇마다 이름 공간(/talos/cmd_vel …). 엔진이 닫히거나 로봇이 지워지면 끝난다.

쓰는 법(우분투 24.04 + ROS 2 Jazzy) — 한 번에: ./run.sh (README.md)
  1) LotCAD 를 띄우고 명령행에 link → Enter → on → Enter (Space 는 Enter 라 한 줄로 못 친다), 또는 LOTCAD_LINK=1 로 실행.
  2) source /opt/ros/jazzy/setup.bash
  3) python3 lotcad_ros2_bridge.py --urdf urdf/picar_b.urdf.xacro                # 시뮬레이터
     ros2 run teleop_twist_keyboard teleop_twist_keyboard                         # 키보드로 몰기

매개변수(--ros-args -p 이름:=값)
  공통: mode(sim|view) · host(127.0.0.1) · port(7700) · robot_name("" = URDF 이름) · scale(1000.0 = mm 장면) · rate_hz(30)
        · base_frame("" = URDF 루트 링크) · description_topic(/robot_description)
  sim:  cmd_vel_topic(/cmd_vel) · joint_commands_topic(/joint_commands) · odom_frame(odom) · cmd_timeout(0.5 초)
        · start_x·start_y·start_yaw(0) · stop_front(0.12)·stop_back(0.20) — 센서에서 앞뒤로 이 거리 안이면 그쪽으로 안 감
  view: fixed_frame("" = 로봇 자리 안 보냄) · joint_states_topic(/joint_states)
엔진이 꺼졌다 켜지면 다시 붙어 로봇을 다시 싣는다(sim 은 자리도 이어서).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy                                       # noqa: E402
import rclpy.executors                             # noqa: E402

from lotcad_bridge.node import LotcadBridge        # noqa: E402
from lotcad_bridge.urdf_model import expand_xacro  # noqa: E402


def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--urdf", help="robot_description 대신 이 URDF(.urdf 또는 .xacro) 를 싣는다")
    ap.add_argument("--attach", metavar="이름", help="LotCAD 에 이미 놓인 이 로봇에 붙는다(connect.sh 가 쓴다)")
    known, rest = ap.parse_known_args()
    text = expand_xacro(known.urdf) if known.urdf else None
    rclpy.init(args=[sys.argv[0]] + rest)
    node = LotcadBridge(urdf_text=text, attach=known.attach)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:
        if rclpy.ok():          # 끝내라는 신호와 겹친 마지막 발행 — 그 밖에는 진짜 오류
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
