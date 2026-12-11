# lotcad_ROS — LotCAD 를 ROS 2 시뮬레이터·보기 도구로

ROS 2 로봇을 LotCAD 화면에 띄워 **시뮬레이터**(Gazebo 자리)나 **보기 도구**(RViz 자리)로 쓴다.
엔진 안에 ROS 를 넣지 않는다 — 이 레포의 다리 노드(`lotcad_ros2_bridge.py`)가 ROS 토픽과
**LotCAD 외부 연결(link, TCP 7700, 줄 하나 = JSON 하나)** 사이를 잇는다(Gazebo 의 ros_gz_bridge 와 같은 구조).

```
[로봇/차]  ROS 2 (제어·내비 코드)
     │  ROS 2 네트워크 (같은 LAN, 같은 ROS_DOMAIN_ID)
     ▼
[PC]  다리 lotcad_ros2_bridge.py ──TCP 7700──▶ LotCAD
```

## 두 가지 모드

| 모드 | LotCAD 역할 | 흐름 |
|------|-------------|------|
| `sim` (기본) | 시뮬레이터 — 실제 로봇 없이 | `/cmd_vel` → 다리가 차동 구동 계산 → LotCAD 의 차가 움직임. LotCAD 장애물은 가상 라이다(`/scan`)로 보이고, 앞뒤가 막히면 그쪽으로 못 간다. `/odom`·`/joint_states`·TF `odom → base_link` 를 낸다 |
| `view` | 보기(디지털 트윈) — 실제 로봇이 움직이면 같이 | `/robot_description` → 로봇 싣기 · `/joint_states` → 관절 · TF `fixed_frame → base_frame` → 로봇 자리 |

## 준비 (우분투 24.04)

ROS 2 **Jazzy** 와 쓰는 패키지:

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros \
                 ros-jazzy-teleop-twist-keyboard ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2
```

(ROS 2 저장소 추가는 <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>.)

LotCAD 는 link 메시지 `robot_load`·`joints`·`robot_pose`·`scan` 을 아는 판이어야 한다.

## 실행

1. LotCAD 를 띄우고 명령행에 `link on` (또는 `LOTCAD_LINK=1` 로 실행).
2. 이 폴더에서:

```bash
./run.sh                          # 시뮬레이터: 예제 차(lot_car.urdf)
ros2 run teleop_twist_keyboard teleop_twist_keyboard    # 다른 터미널에서 키보드로 몰기

./run.sh my_car.urdf --ros-args -p wheel_radius:=0.05 -p wheel_separation:=0.3   # 내 차

./run.sh view                     # 보기: 예제 팔(demo_arm.urdf) + 관절 슬라이더 창
./run.sh view my_robot.urdf --ros-args -p fixed_frame:=odom   # 로봇 자리까지 따라 그리기
```

Ctrl+C 로 띄운 것을 다 닫는다.

실제 로봇이 이미 robot_state_publisher 를 돌리고 있으면 PC 에서 다리만:

```bash
source /opt/ros/jazzy/setup.bash
python3 lotcad_ros2_bridge.py --ros-args -p mode:=view -p fixed_frame:=odom
```

### 매개변수 (`--ros-args -p 이름:=값`)

| 이름 | 기본 | 뜻 |
|------|------|----|
| `mode` | `sim` | `sim` 또는 `view` |
| `host` · `port` | `127.0.0.1` · `7700` | LotCAD link 주소 |
| `robot_name` | URDF 이름 | 엔진의 로봇 이름(같은 이름이면 바꿔 끼움) |
| `scale` | `1000.0` | 장면 단위 / m (mm 장면 = 1000) |
| `rate_hz` | `30` | 엔진으로 보내는 최대 횟수 |
| `base_frame` | URDF 루트 링크 | 로봇 바닥 프레임 |
| **sim** `wheel_left` · `wheel_right` | `left_wheel_joint` · `right_wheel_joint` | 바퀴 관절 이름 |
| **sim** `wheel_radius` · `wheel_separation` | `0.033` · `0.16` | 바퀴 반지름·간격(m) |
| **sim** `laser_frame` | `laser` | 가상 라이다 링크(`""` = 없음) |
| **sim** `scan_rate` · `scan_count` · `range_max` | `10` · `360` · `8.0` | 라이다 주기·광선 수·최대 거리 |
| **sim** `stop_front` · `stop_back` | `0.12` · `0.20` | 라이다에서 앞뒤로 이 거리 안이면 그쪽으로 안 감 |
| **sim** `start_x` · `start_y` · `start_yaw` | `0` | 시작 자리 |
| **view** `fixed_frame` | (없음) | 이 프레임 기준으로 로봇 자리를 보냄 |
| **view** `joint_states_topic` | `/joint_states` | 관절 토픽 |

전체 목록은 `lotcad_ros2_bridge.py` 머리 주석. 엔진이 꺼졌다 켜지면 다시 붙어 로봇을 다시 싣는다(sim 은 자리도 이어서).

### 주의

- **URDF 를 `-p robot_description:="$(cat …)"` 로 넘기지 말 것** — 주석의 한글·`--` 를 ROS 인자 해석기가 못 읽어
  robot_state_publisher 가 죽는다. `run.sh` 는 매개변수 파일로 넘긴다.
- ROS 의 URDF 읽기는 움직이는 관절의 `<limit>` 에 `effort`·`velocity` 가 꼭 있어야 한다.
- link 는 지금 `127.0.0.1` 만 듣는다 — 다리는 LotCAD 와 같은 PC 에서. 로봇과 PC 사이는 ROS 2 네트워크로.

## link 메시지 (다른 언어로 다리를 만들 때)

값은 ROS 단위(m·rad) 그대로 보내고 엔진이 장면 단위로 바꾼다. 규약은 엔진의 `lot_ext_link.h` 머리 주석.

```json
{"type":"robot_load","id":1,"urdf":"<robot …>…</robot>","name":"car","scale":1000}
→ {"type":"result","id":1,"isError":false,"robot":"car","scale":1000,"joints":[{"name":"left_wheel_joint","type":"continuous"}, …]}
{"type":"joints","robot":"car","name":["left_wheel_joint"],"position":[0.5]}
{"type":"robot_pose","robot":"car","position":[0.3,0.2,0],"orientation":[0,0,0.707,0.707]}
{"type":"scan","id":2,"origin":[0,0,0.1],"orientation":[0,0,0,1],"angle_min":-3.14,"angle_max":3.12,"count":360,"range_max":8,"exclude_robot":"car"}
→ {"type":"result","id":2,"isError":false,"ranges":[…]}      // 안 맞으면 -1
```

`joints`·`robot_pose` 는 답이 없다(초당 수십 번 보내는 값).

## 남은 일

- 화면 확인 — 차 바퀴 방향(원기둥 rpy)·라이다 높이가 벽에 맞는지.
- `run.sh` 가 SIGKILL 로 죽으면 자식이 남는다.
- `/clock`(use_sim_time)·Nav2·카메라.
