# ROS2 Robot Car & Arm: 2WD 로봇카 · 4축 로봇암 Sim-to-Real · OpenCV 객체 추적

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus)
![OpenCV](https://img.shields.io/badge/OpenCV-4-5C3EE8?logo=opencv)
![MuJoCo](https://img.shields.io/badge/MuJoCo-ros2__control-3B5998)
![Arduino / ESP32](https://img.shields.io/badge/Arduino%20%2F%20ESP32-00878F?logo=arduino&logoColor=white)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)

ROS 2 Jazzy로 만든 소형 로봇 프로젝트 모음입니다.
**시뮬레이션에서 검증한 코드를 노드 하나만 바꿔 끼워 실물 하드웨어에 그대로 쓰는 구조**를 목표로 했습니다.

| 패키지 | 언어 | 내용 |
|---|---|---|
| [`robot_car`](src/robot_car) | Python | 2륜 차동구동 로봇카: URDF, PyBullet 시뮬레이션, WASD 조종, USB 시리얼 / WiFi(TCP) 브리지, IMU·IR 센서 토픽 |
| [`robot_arm/arm_*`](src/robot_arm) | Python · C++ | 4축 SG90 로봇암: 같은 MoveToPose 코드를 mock → MuJoCo → 실물에서 실행 (ros2_control, 해석적 IK), 디지털 트윈, 가상 ToF 2D 스캐너 |
| [`cv_red_center`](src/cv_red_center) | C++ | OpenCV로 웹캠에서 빨간 물체를 검출해 중심 좌표 발행 (런타임 파라미터 변경 지원) |
| [`cv_msg`](src/cv_msg) | msg | 커스텀 메시지 `MsgCenter` (x, y) |
| [`arduino/`](arduino) | C++ (Arduino) | 로봇카 모터 펌웨어: Arduino Uno 버전, ESP32 버전 (WiFi, 자이로 직진 보정, IR 정지, 워치독) |
| [`tools/build_robot.py`](tools/build_robot.py) | Python | YAML 치수 설정 → URDF·파라미터 자동 생성 + 배치 검사 + PyBullet 주행 테스트 |

---

## 1. robot_car: 2WD 차동구동 로봇카

```mermaid
flowchart LR
    T["wasd_hold / wasd_teleop<br/>(키보드)"] -- /cmd_vel --> S{"모드"}
    S -- sim --> P["pybullet_sim<br/>물리 시뮬레이션"]
    S -- real --> SR["serial_node<br/>USB 시리얼"]
    S -- wifi --> TC["tcp_node<br/>WiFi TCP"]
    SR -- "L,R PWM" --> E["Arduino Uno / ESP32<br/>L298N + TT 모터"]
    TC -- "L,R PWM" --> E
    E -- "IMU / IR / 상태 보고" --> SR & TC
    P -- "/odom, /joint_states, TF" --> R["RViz"]
    SR & TC -- "/imu, /ir/left, /ir/right" --> R
```

### 주요 설계

- **sim ↔ 실물 교체 구조**: `/cmd_vel` 인터페이스와 운동학 코드(`kinematics.py`)를 시뮬레이터와 실물 노드가 함께 씁니다. 시뮬레이션에서 확인한 계산이 그대로 실물에 들어갑니다.
- **설정 한 곳에서 모델 생성**: 실측 치수를 `config/robot_layout.yaml`에 적으면 `tools/build_robot.py`가 URDF와 `robot_params.py`를 생성합니다. 부품 간섭 검사와 PyBullet 주행 테스트도 함께 실행합니다.
- **차동구동 운동학**: `(v, ω)` → 좌/우 바퀴 각속도. 한쪽이 최대 속도를 넘으면 두 바퀴를 같은 비율로 줄여 회전 반경을 유지합니다.
- **통신 방식만 바꿔 끼우기**: 유선(`/dev/ttyUSB0`)과 무선(TCP, mDNS `robot-car.local`)이 같은 텍스트 프로토콜 `"L,R\n"`을 씁니다. ESP32 스케치 하나로 둘 다 지원합니다.
- **안전장치**
  - 명령이 0.5초 끊기면 정지합니다. PC 노드, 펌웨어, `esp_timer` 독립 워치독 세 곳에서 확인합니다.
  - IR 장애물 센서가 감지하면 ESP32가 직접 전진만 막습니다. WiFi 지연과 상관없이 즉시 멈춥니다.
  - 가속을 제한하고, 반대 방향으로 바꿀 때는 0을 거칩니다. 순간 전류로 인한 brownout 재부팅을 막기 위해서입니다.
  - 재부팅 원인(BROWNOUT/WDT/PANIC)을 PC로 보고해 ROS 로그에 경고로 띄웁니다.
- **자이로 직진 보정**: MPU-6050 DMP의 yaw로 직진 중 틀어진 방향을 PD 보정합니다. `heading_kp`/`heading_kd`를 launch 인자로 조절해 보정을 켜고 끈 상태를 비교할 수 있습니다.
- **누르는 동안만 움직이는 조종**: 터미널은 '키를 뗐다'는 이벤트를 받을 수 없어서 tkinter 창으로 key press/release를 받습니다. 자동 반복으로 생기는 가짜 release는 디바운스로 걸러냅니다.

### 발행 토픽

| 토픽 | 타입 | 출처 |
|---|---|---|
| `/odom`, TF `odom → base_link` | `nav_msgs/Odometry` | pybullet_sim |
| `/joint_states` | `sensor_msgs/JointState` | pybullet_sim |
| `/imu`, `/imu/yaw_deg`, `/imu/heading_hold` | `Imu`, `Float32`, `Bool` | ESP32 → serial/tcp_node |
| `/ir/left`, `/ir/right` | `sensor_msgs/Range` | ESP32 → serial/tcp_node |

### 하드웨어

ESP32 DevKit (또는 Arduino Uno) · L298N 모터 드라이버 · TT 기어모터 ×2 · MPU-6050 (GY-521) · FC-51 IR 센서 ×2 · 볼 캐스터

---

## 2. robot_arm: 4축 로봇암 Sim-to-Real

**같은 상위 코드를 mock → MuJoCo → 실물에서 수정 없이 실행**하는 것이 목표입니다. 시뮬레이터와 실물의 차이는 ros2_control의 hardware plugin 한 곳에만 두고, 그 위의 IK·동작 계획·응용 노드는 모두 공통입니다.

```mermaid
flowchart TB
    C["move_to_pose (명령행)"] -- "/move_to_pose<br/>MoveToPose action" --> M["move_to_pose_server<br/>해석적 IK · 한계 검사 · 30% 속도 제한"]
    A["arm_apps<br/>슬라이더 조작 · 스캐너"] -- FollowJointTrajectory --> J
    M -- FollowJointTrajectory --> J["joint_trajectory_controller<br/>(ros2_control, 50 Hz)"]
    J --> H{"sim_mode"}
    H -- mock --> HM["mock_components<br/>명령 = 상태"]
    H -- mujoco --> HJ["mujoco_ros2_control<br/>물리 시뮬레이션"]
    H -- real --> HR["arm_hardware (C++)<br/>소프트 리밋 · 속도 제한"]
    HR -- "USB 시리얼<br/>a90.0b7.3c28.2d90.0e" --> U["Arduino Uno<br/>SG90 ×4"]
    HM & HJ & HR -- /joint_states --> R["RViz<br/>실제 + 명령 고스트"]
```

### 패키지

| 패키지 | 언어 | 내용 |
|---|---|---|
| `arm_description` | xacro | 로봇 모델(xacro 하나), 메시, 사양 파일 `arm_params.yaml`, RViz 설정 |
| `arm_interfaces` | action | `MoveToPose.action` (목표 x, y, z, pitch, 이동 시간) |
| `arm_motion` | Python | 해석적 IK, MoveToPose 서버·클라이언트 |
| `arm_control` | yaml | 컨트롤러 설정 (joint_trajectory_controller), mock·실물 launch |
| `arm_hardware` | C++ | 실물 hardware interface, Uno 펌웨어, 가짜 Arduino(실물 없이 시험) |
| `arm_mujoco` | Python | xacro → MJCF 자동 생성, MuJoCo launch, 응답 기록·비교·시스템 식별 |
| `arm_bringup` | launch | `sim_mode:=mock\|mujoco\|real` 하나로 전체 실행 |
| `arm_apps` | Python | 디지털 트윈(명령 고스트 + 슬라이더 조작), 가상 ToF 센서, 2D 스캐너 |

### 주요 설계

- **로봇 모델은 xacro 하나**: `sim_mode` 인자로 ros2_control hardware plugin만 바뀌고 링크·관절은 그대로입니다. MuJoCo 모델(MJCF)도 손으로 관리하지 않고 실행할 때마다 xacro에서 생성합니다.
- **수치는 한 파일에서**: 링크 길이, 관절 한계, 서보 보정값, 질량, MuJoCo 서보 모델을 `arm_params.yaml` 하나에 두고 URDF·IK·MJCF·실물 hardware가 모두 여기서 읽습니다.
- **해석적 IK**: 4축이라 목표를 위치(x, y, z) + 손목 pitch로 받습니다. 최대 4개의 해 중 관절 한계 안에 있으면서 현재 자세에 가장 가까운 해를 고릅니다. FK를 xacro로 만든 URDF와 대조하는 단위 테스트가 있습니다.
- **안전장치 3겹**
  - MoveToPose 서버: 관절 한계 밖 목표와 바닥 아래 목표를 거부하고, 속도·가속도 30%에 맞춰 이동 시간을 정합니다.
  - 실물 hardware(C++): 컨트롤러가 무엇을 보내든 소프트 리밋으로 자르고 속도·가속도를 제한합니다. 펌웨어 상태를 받기 전에는 명령을 보내지 않고, 상태가 1초 끊기면 멈춥니다.
  - 펌웨어: 서보를 0–180°, 120°/s 이하로만 움직이고, 마지막 자세를 EEPROM에 저장해 부팅할 때 팔이 튀지 않게 합니다.
- **디지털 트윈**: 궤적 컨트롤러가 내리는 명령(reference)을 반투명 고스트로, 실제 상태를 진한 모델로 RViz에 겹쳐 그립니다. 슬라이더 GUI로 조작할 때는 사용자가 움직인 슬라이더의 관절만 명령해서, GUI가 처음 0을 보내도 팔이 튀지 않습니다.
- **ToF 스캐너**: base 관절을 왕복 회전하면서 스텝마다 거리를 모아 `/scan`(LaserScan)과 `/tof/points`(PointCloud2)를 발행합니다. 가상 VL53L0X는 TF로 센서 자세를 구해 광선-상자 교차로 거리를 계산합니다(0.03–1.2 m, 시야각 25°, 노이즈 모델).
- **Sim-to-Real 도구**: 같은 자세 순서를 MuJoCo와 실물에서 기록해 추종 오차·지연을 비교하고, 기록에 맞춰 MuJoCo 서보 파라미터를 추정합니다.

### 하드웨어

Arduino Uno (CH340 호환, `/dev/ttyUSB0`) · SG90 서보 ×4 · 서보용 외부 5V 전원 (AA 4개 등, GND는 Uno와 공통)

| 관절 | Uno 핀 |
|---|---|
| base_yaw | D3 |
| shoulder_pitch | D4 |
| elbow_pitch | D5 |
| wrist_pitch | D6 |

### 현재 상태와 한계

- mock과 MuJoCo에서 MoveToPose·디지털 트윈·스캐너가 동작합니다. 실물은 PC ↔ Uno 통신과 명령 실행까지 확인했고, 서보 구동은 아직 확인 중입니다.
- SG90에는 위치 센서가 없어서, 실물의 "상태"는 펌웨어가 서보에 내보낸 각도입니다. 실제 각도와의 비교에는 별도 측정 수단이 필요합니다.
- 현재 서보 보정값에서는 shoulder와 elbow가 거의 한쪽으로만 굽어서, 닿는 작업 영역이 −x 쪽입니다.
- 링크 질량, 관절 한계(기구 간섭), 가속도 상한, MuJoCo 서보 모델은 아직 실측하지 않은 임시값입니다 (`arm_params.yaml`에 `TODO`로 표시).
- 실물 ToF 센서는 펌웨어가 아직 읽지 않아서 가상 센서만 동작합니다.

자세한 설계와 단계별 진행 기록은 [`src/robot_arm/CLAUDE.md`](src/robot_arm/CLAUDE.md)에 있습니다.

---

## 3. cv_red_center: OpenCV 빨간 물체 추적 (C++)

웹캠 프레임을 HSV로 변환하고 빨강의 두 Hue 구간(0–10, 170–180)을 마스킹합니다. 가장 큰 컨투어의 중심을 `cv_msg/MsgCenter`로 `red_center` 토픽에 발행합니다.
HSV 임계값은 `config/params.yaml`에서 정하며, `ros2 param set`으로 실행 중에 바꿀 수 있습니다.

---

## 빌드 및 실행

**환경**: Ubuntu 24.04 · ROS 2 Jazzy · Python 3.12 · OpenCV 4

```bash
# 0) 소스 받기
git clone https://github.com/pth6254/ros2-robot-car-and-arm.git
cd ros2-robot-car-and-arm

# 1) 의존성
sudo apt install ros-jazzy-desktop ros-jazzy-joint-state-publisher-gui libopencv-dev \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-mujoco-ros2-control
python3 -m venv --system-site-packages venv
venv/bin/pip install -r requirements.txt

# 2) 빌드 (ROS2 + venv 활성화 후, colcon 을 venv python 으로 실행
#    -> 노드 실행 스크립트가 venv python 을 써서 pybullet 을 찾을 수 있음)
source /opt/ros/jazzy/setup.bash
source venv/bin/activate
python3 -m colcon build --symlink-install
source install/setup.bash
```

### 실행 예

```bash
# 로봇카: 시뮬레이션 (PyBullet + RViz + 키보드 조종 창)
ros2 launch robot_car display.launch.py

# 로봇카: 실물
ros2 launch robot_car bringup.launch.py                                # ESP32 WiFi (기본)
ros2 launch robot_car bringup.launch.py mode:=real port:=/dev/ttyUSB0  # ESP32 USB
ros2 launch robot_car bringup.launch.py mode:=real                     # Arduino Uno USB

# 로봇카 모델 치수 수정 후 URDF 재생성 + 검사 + 주행 테스트
python3 tools/build_robot.py

# 로봇암: 컨트롤러 + MoveToPose 서버 (sim_mode 만 바꾸면 같은 코드가 다른 대상에서 돈다)
ros2 launch arm_bringup bringup.launch.py                        # mock (물리 없음)
ros2 launch arm_bringup bringup.launch.py sim_mode:=mujoco       # MuJoCo
ros2 launch arm_bringup bringup.launch.py sim_mode:=real velocity_scale:=0.1 acceleration_scale:=0.1   # 실물
ros2 run arm_motion move_to_pose -- -0.12 0.0 0.15 0             # 목표 x y z [m], pitch [deg]

# 로봇암 디지털 트윈 (실제 + 명령 고스트 + 슬라이더 조작), ToF 스캔
ros2 launch arm_apps twin.launch.py sim_mode:=mujoco
ros2 launch arm_apps scan.launch.py

# 로봇암 모델만 보기 (슬라이더로 관절 확인)
ros2 launch arm_description display.launch.py

# 빨간 물체 추적
ros2 launch cv_red_center red_center.launch.py
```

### 펌웨어 업로드

| 스케치 | 보드 | 비고 |
|---|---|---|
| `arduino/robot_car_motor` | Arduino Uno | USB 시리얼 전용 |
| `arduino/robot_car_motor_esp32` | ESP32 DevKit | 라이브러리: `MPU6050` (Electronic Cats, I2Cdev 포함) |
| `src/robot_arm/arm_hardware/firmware/arm_servo_firmware` | Arduino Uno | 로봇암 서보 4개 (D3~D6) |

ESP32는 업로드 전에 WiFi 설정 파일을 만들어야 합니다. `wifi_config.h`는 git에 올라가지 않습니다.

```bash
cd arduino/robot_car_motor_esp32
cp wifi_config.example.h wifi_config.h   # SSID / 비밀번호 입력 (2.4GHz)
```

---

## 폴더 구조

```
.
├── arduino/
│   ├── robot_car_motor/          # Uno 모터 펌웨어
│   └── robot_car_motor_esp32/    # ESP32 모터 펌웨어 (WiFi, IMU, IR)
├── src/
│   ├── robot_car/                # 로봇카 (launch, urdf, config, rviz, 노드)
│   ├── robot_arm/                # 4축 로봇암 (패키지 8개를 담는 폴더)
│   │   ├── arm_description/      # xacro, 메시, arm_params.yaml, RViz
│   │   ├── arm_interfaces/       # MoveToPose.action
│   │   ├── arm_motion/           # IK, MoveToPose 서버·클라이언트
│   │   ├── arm_control/          # 컨트롤러 설정
│   │   ├── arm_hardware/         # 실물 hardware interface (C++), Uno 펌웨어
│   │   ├── arm_mujoco/           # MJCF 생성, MuJoCo, Sim-to-Real 도구
│   │   ├── arm_bringup/          # sim_mode 하나로 전체 실행
│   │   └── arm_apps/             # 디지털 트윈, 가상 ToF, 스캐너
│   ├── cv_red_center/            # OpenCV C++ 노드
│   └── cv_msg/                   # 커스텀 메시지
├── tools/build_robot.py          # YAML → URDF 생성기 + 검사 + 주행 테스트
└── requirements.txt
```

## 라이선스 및 크레딧

[MIT License](LICENSE)

로봇암 펌웨어(`arm_servo_firmware`)는 수업 예제 코드(© 2024 JD edu, MIT License)를 바탕으로 다시 작성했으며, 원 저작권 표기를 유지했습니다.
