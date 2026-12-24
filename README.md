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

**필요한 엔진**: LotCAD 엔진 커밋 `73c31d2` 이상
(lotcad/Vulkan_CMake, `30_vulkan_LLM_Start` 브랜치 — 연결 메시지 `robot_load`·`joints`·`robot_pose`·`scan`).

## 파일

| 파일 | 하는 일 |
|------|---------|
| `lotcad_ros2_bridge.py` | 실행하는 파일 — 쓰는 법·매개변수 주석, `--urdf` 읽고 노드 띄우기 |
| `lotcad_bridge/node.py` | ROS 2 노드 — sim·view 모드, 토픽, 주행 계산, 센서 |
| `lotcad_bridge/urdf_model.py` | URDF 읽기 — 관절·센서·주행 장치(바퀴·구동·조향) 가려내기, 엔진용 URDF 다듬기 (ROS 모름) |
| `lotcad_bridge/engine_link.py` | LotCAD 연결 — TCP·JSON 줄, 답 기다리기, 다시 붙기 (ROS 모름) |
| `lotcad_bridge/geom.py` | 쿼터니언 계산 |
| `lotcad_bridge/attach.py` | 이미 놓인 로봇 하나에 붙기(`--attach`) — 토픽·TF 를 로봇마다 나눔 |
| `run.sh` | robot_state_publisher + 다리 한 번에 |
| `connect.sh` | LotCAD 로봇 창의 [ROS 2 연결] 이 부르는 파일 — 직접 칠 일은 없다 |
| `urdf/` · `gazebo/` | 예제 로봇 · Gazebo 비교용 |
| `pi/` | 실제 PiCar-B(라즈베리 파이 5) 쪽 — ROS 2 드라이버, 손 조작, 영점 파일 |

## 두 가지 모드

| 모드 | LotCAD 역할 | 흐름 |
|------|-------------|------|
| `sim` (기본) | 시뮬레이터 — 실제 로봇 없이 | `/cmd_vel` → 다리가 차동 구동 또는 Ackermann 조향 계산 → LotCAD 의 차가 움직임. LotCAD 장애물은 URDF 의 센서(라이다·초음파)로 보이고, 앞뒤가 막히면 그쪽으로 못 간다. `/odom`·`/joint_states`·TF `odom → base_link` 를 낸다 |
| `view` | 보기(디지털 트윈) — 실제 로봇이 움직이면 같이 | `/robot_description` → 로봇 싣기 · `/joint_states` → 관절 · TF `fixed_frame → base_frame` → 로봇 자리 |

## 로봇 정의 = URDF 하나

실제 로봇(robot_state_publisher)·Gazebo·LotCAD 가 **같은 URDF** 를 쓴다. 다리는 표준 태그에서 필요한 것을 읽는다 —
바퀴 반지름·간격 같은 매개변수를 따로 넣지 않는다. `.xacro` 는 `run.sh`·다리가 펼친다.

| 무엇 | URDF 에서 |
|------|-----------|
| 바퀴 | `continuous` 관절(축 Y) + 원기둥 모양 링크 — 반지름·자리 |
| 구동 바퀴 | `<ros2_control>` 에서 `velocity` 명령 관절 (블록이 없으면 조향 밑이 아닌 바퀴 전부) |
| 조향 | `<ros2_control>` 에서 `position` 명령 + 축 Z + 밑에 바퀴가 있는 `revolute` 관절 → 있으면 **Ackermann**, 없으면 **차동 구동**. 조향 한계·서보 속도 = 관절 `<limit>` |
| 센서 | `<gazebo reference="링크"><sensor type="ray·gpu_ray·lidar·gpu_lidar">` — 광선 수·각도·거리·주기. 플러그인 `<output_type>sensor_msgs/Range</output_type>` 면 `Range`(초음파), 아니면 `LaserScan`. 토픽은 `<topic>` 또는 `<remapping>~/out:=이름</remapping>` |
| 그 밖의 관절 | `/joint_commands`(JointState) 로 목표를 주면 관절 `velocity` 한계로 다가간다(예: 머리 서보) |

엔진은 링크마다 첫 `<visual>` 과 그 안의 `<color>` 만 그리므로, 다리가 엔진에 보내기 전에 이름 붙은 색(`<material name>`)을 풀어 넣고
둘째 이후 `<visual>` 은 고정 관절 보조 링크로 나눈다. 메시(`<mesh>`)는 아직 그리지 않는다 — 상자·원기둥·구로.

### 예제 (`urdf/`)

| 파일 | 로봇 |
|------|------|
| `lot_car.urdf` | 두 바퀴 차동 구동 + 받침 바퀴 + 360° 라이다(`/scan`) |
| `picar_b.urdf.xacro` | Adeept PiCar-B — 앞바퀴 서보 조향(Ackermann) + 뒷바퀴 구동 + 머리(좌우·위아래) 초음파(`/ultrasonic`, Range)·카메라. 전체 크기 23 × 14 cm 는 실물 기준, **나머지 치수는 추정값** — 실물을 재서 파일 위 속성만 고치면 된다 |
| `demo_arm.urdf` | 6축 팔 + 그리퍼 (보기 모드 예제) |

## 준비 (우분투 24.04)

ROS 2 **Jazzy** 와 쓰는 패키지:

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros ros-jazzy-xacro \
                 ros-jazzy-teleop-twist-keyboard ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2
```

(ROS 2 저장소 추가는 <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>.)

LotCAD 는 link 메시지 `robot_load`·`joints`·`robot_pose`·`scan` 을 아는 판이어야 한다.

## LotCAD 안에서 연결 — [ROS 2 연결] 단추

로봇 창(명령 `robotlib`)에 놓인 로봇을 고르고 **[ROS 2 연결]** 을 누르면 그 로봇만 ROS 2 에 이어진다. 터미널도 `link on` 도 필요 없다.
단추는 **우분투 + ROS 2** 에서만 보인다(윈도우·맥에는 없다). 이 단추가 있는 LotCAD 판이어야 한다 — 없는 판은 아래 `run.sh` 로.

로봇마다 토픽이 따로다. `talos` 를 이으면:

| 토픽 | 방향 |
|------|------|
| `/talos/cmd_vel` · `/talos/joint_commands` | 받음 |
| `/talos/odom` · `/talos/joint_states` · URDF 센서 토픽 | 냄 |
| TF `world` → `talos/odom` → `talos/base_link` … | 냄 |

```bash
ros2 topic pub -r 10 /talos/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}'
```

- 이름은 로봇 이름에서 온다. 한글 이름이면 URDF 파일 이름을 쓰고, 겹치면 `_2` 가 붙는다. 창에 토픽 이름이 나온다.
- 걷는 로봇은 **[모두 세우기]** 뒤에만 `/cmd_vel` 을 따른다. 0.5 m 앞뒤로·45° 돌기를 이어 하는 것이라 **속도 값은 듣지 않는다**(방향만).
- 바퀴 로봇은 세우기 전에도 달린다.
- 로봇을 지우거나 LotCAD 를 닫으면 연결 프로그램도 끝난다. 갑자기 꺼지면 창에 까닭이 나온다.
- 이 폴더는 `~/lotcad_ROS` 나 LotCAD 실행 파일 옆·위(`../../lotcad_ROS` 까지)에서 찾는다. 다른 곳이면 명령행에
  `robotlib` → **Enter** → `ros /폴더/lotcad_ROS` → **Enter**(기억한다). 환경 변수 `LOTCAD_ROS_DIR` 이 있으면 그것이 먼저다.

## 실행

1. LotCAD 를 `LOTCAD_LINK=1` 로 띄운다. 이미 떠 있으면 명령행에 `link` → **Enter** → `on` → **Enter**.
   (명령행은 Space 가 Enter 라 `link on` 을 한 줄로 칠 수 없다.)
2. 이 폴더에서:

```bash
./run.sh                               # 시뮬레이터: 예제 차(urdf/lot_car.urdf)
./run.sh urdf/picar_b.urdf.xacro       # PiCar-B
ros2 run teleop_twist_keyboard teleop_twist_keyboard    # 다른 터미널에서 키보드로 몰기

# PiCar-B 머리 돌리기
ros2 topic pub --once /joint_commands sensor_msgs/msg/JointState "{name: [head_pan_joint], position: [0.8]}"

./run.sh view                          # 보기: 예제 팔(urdf/demo_arm.urdf) + 관절 슬라이더 창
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
| `rate_hz` | `30` | 계산·엔진으로 보내는 횟수 |
| `base_frame` | URDF 루트 링크 | 로봇 바닥 프레임 |
| **sim** `cmd_vel_topic` · `joint_commands_topic` | `/cmd_vel` · `/joint_commands` | 받는 토픽 |
| **sim** `stop_front` · `stop_back` | `0.12` · `0.20` | 센서에서 앞뒤로 이 거리(m) 안이 막히면 그쪽으로 안 감 |
| **sim** `start_x` · `start_y` · `start_yaw` | `0` | 시작 자리 |
| **sim** `cmd_timeout` | `0.5` | 이 시간(초) 동안 `/cmd_vel` 이 없으면 멈춤 |
| **view** `fixed_frame` | (없음) | 이 프레임 기준으로 로봇 자리를 보냄 |
| **view** `joint_states_topic` | `/joint_states` | 관절 토픽 |

엔진이 꺼졌다 켜지면 다시 붙어 로봇을 다시 싣는다(sim 은 자리도 이어서).

### 주의

- **URDF 를 `-p robot_description:="$(cat …)"` 로 넘기지 말 것** — 주석의 한글·`--` 를 ROS 인자 해석기가 못 읽어
  robot_state_publisher 가 죽는다. `run.sh` 는 매개변수 파일로 넘긴다.
- ROS 의 URDF 읽기는 움직이는 관절의 `<limit>` 에 `effort`·`velocity` 가 꼭 있어야 한다.
- 루트 링크에 `<inertial>` 을 두면 robot_state_publisher(KDL)가 경고한다 — 예제처럼 고정 관절 링크로 뺀다.
- link 는 지금 `127.0.0.1` 만 듣는다 — 다리는 LotCAD 와 같은 PC 에서. 로봇과 PC 사이는 ROS 2 네트워크로.

## Gazebo 와 나란히 (비교용)

같은 `picar_b.urdf.xacro` 를 Gazebo Harmonic 에서도 돌린다 — `hardware:=gazebo` 를 주면 구동이
`gz_ros2_control` + `ackermann_steering_controller` 로 바뀐다. 토픽은 LotCAD sim 모드와 같다
(`/cmd_vel` · `/odom` · `/ultrasonic` · `/joint_commands` · `/joint_states` · TF).

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
./gazebo/run_gz.sh            # 화면 없이 — GUI=1 이면 가제보 창도
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
```

| 파일 | 하는 일 |
|------|---------|
| `gazebo/run_gz.sh` | 가제보 + robot_state_publisher + ros_gz_bridge + 컨트롤러 + gz_glue 를 한 번에 |
| `gazebo/picar_b_controllers.yaml` | 컨트롤러 설정 (치수는 URDF 와 맞출 것) |
| `gazebo/gz_glue.py` | `/cmd_vel`→컨트롤러 reference, 라이다 5광선→`/ultrasonic`(Range, 최솟값), odom 이름 맞추기 |
| `gazebo/compare_world.sdf` | 출발점 앞 1 m 에 상자 하나(앞면 x = 0.90 m) |

차이: LotCAD 다리는 센서가 장애물을 보면 `stop_front` 앞에서 **스스로 멈추지만**, Gazebo 는 물리대로 부딪힌다.
Gazebo 의 `/odom` 은 바퀴 회전으로 셈하므로 부딪혀 미끄러지면 실제 위치보다 커진다.
gz 내부 통신은 `GZ_IP=127.0.0.1` 로 이 PC 안에서만 한다(방화벽·와이파이에서 멀티캐스트가 막히는 문제 피함).

## 실제 PiCar-B (`pi/`)

Pi 의 ROS 2 는 Docker 컨테이너 `ros`(`ros:jazzy-ros-base`, `--net=host --privileged -v ~/ros_ws:/ros_ws`) 안에서 돈다.
드라이버는 LotCAD **sim 다리와 같은 토픽**을 받으므로, 명령 쪽은 그대로 두고 LotCAD(sim) ↔ 실물만 바꿔 끼운다.
실물을 LotCAD 에서 보려면 PC 에서 다리를 `mode:=view` 로 띄운다.

| 파일 | 하는 일 |
|---|---|
| `pi/picar_driver.py` | `/cmd_vel` → 뒷바퀴 모터·앞바퀴 조향, `/joint_commands` → 머리. `/joint_states`·`/robot_description`·`/battery` 를 낸다 |
| `pi/head.py` | 손으로 서보 하나씩 — `pan 10`, `steer -5`, `zero`, `off`, `servo90 1`(혼 다시 끼우기용) |
| `pi/picar_calib.json` | 서보 영점(µs)·범위, 모터 채널·최대 듀티, 배터리 분압 — **Pi 쪽 파일이 원본** |
| `pi/picar_hw.py` · `pi/pca9685.py` | 영점 기준 각도 ↔ 펄스, PCA9685(0x5f)·ADS7830(0x48) 을 `/dev/i2c-1` 로 바로 (추가 패키지 없음) |
| `pi/teleop_keys.py` | 키보드 — a/d 조향, j/l/i/k 머리, w/x 0.5초 주행(모터는 drive:=true 일 때만), 스페이스 멈춤 |
| `examples/bounce.py` | 초음파로 장애물 앞(`near`)까지 갔다가 살짝 뒤로 — 반복. LotCAD sim 과 실물에 같이 |
| `pi/deploy.sh` · `pi/start.sh` | PC → Pi 로 보내기(`--autostart` = 부팅 때 시작) · Pi 에서 컨테이너 안에 드라이버 띄우기 |

```bash
pi/deploy.sh                                   # PC: 보내기 (영점 파일은 Pi 에 없을 때만)
ssh lot700@192.168.0.200 ros_ws/picar/start.sh                 # 조향·머리만 — 모터는 전기 안 줌
ssh lot700@192.168.0.200 ros_ws/picar/start.sh -p drive:=true  # 모터까지 (바닥에서만)
python3 pi/picar_driver.py --ros-args -p dry_run:=true         # PC 에서 칩 없이 시험
```

안전: 켜는 순간 서보를 움직이지 않는다(첫 명령이 와야 `servo_slew_deg_s` 로 천천히). 각도는 영점 파일 범위로 자른다(머리 케이블 보호).
`/cmd_vel` 이 0.5 초 끊기면 모터를 끈다. 서보는 실제 각을 알려 주지 않으므로 `/joint_states` 의 머리·조향은 **명령한 값**, 바퀴는 속도 적분(추정)이다.
영점 파일 값(2026-12-20 실물 확인): 조향 + = 왼쪽·바퀴 ±13°, 모터 M1 sign −1 = 앞. `full_speed_mps`(0.2)는 아직 재지 않은 값이라 LotCAD 와 실물 속도가 다를 수 있다.

LotCAD 장애물 앞에서 실물과 같이 왕복: `./run.sh urdf/picar_b.urdf.xacro --ros-args -p stop_front:=0.035` + Pi `start.sh -p drive:=true` + `python3 examples/bounce.py --ros-args -p near:=0.04`.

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

- 실제 LotCAD 화면 확인 — 바퀴 방향(원기둥 rpy)·PiCar-B 모양·센서 높이.
- PiCar-B: 서보 혼을 90° 에서 다시 끼우고 영점 다시 잡기, 모터 채널·속도 확인, 초음파(GPIO 23/24)·카메라를 드라이버에.
- 엔진에서 `<mesh>`(STL) 그리기, 카메라 영상.
- `run.sh` 가 SIGKILL 로 죽으면 자식이 남는다. `/clock`(use_sim_time)·Nav2.
