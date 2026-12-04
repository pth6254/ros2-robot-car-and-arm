# 4축 로봇암 Sim-to-Real 프로젝트

## 목표
4축 로봇암에 커스텀 ROS 2 Action(MoveToPose)을 구현하고, **같은 코드**를
MuJoCo → 실물 순서로 돌려서 Sim-to-Real을 검증한다.
(Gazebo는 쓰지 않는다. 물리 없는 사전 검증은 ros2_control `mock_components`로 한다.)

## 환경
- Ubuntu 24.04, ROS 2 Jazzy, MuJoCo (Python bindings + mujoco_ros2_control)
- 언어: Python(rclpy) 위주. hardware interface만 필요하면 C++
- 워크스페이스 루트: `~/PROJECT/ROS2_MINI_PROJECT` (이 폴더는 `src/robot_arm/`)
- 빌드는 워크스페이스 루트에서, 시스템 python으로 한다. `~/python-venv`가 켜져 있으면
  ament_cmake가 `catkin_pkg`를 못 찾아 실패하므로 먼저 `deactivate` 한다.
  ```bash
  cd ~/PROJECT/ROS2_MINI_PROJECT
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install
  source install/setup.bash
  ```
- MuJoCo 모드에 필요한 apt 패키지: `sudo apt install ros-jazzy-mujoco-ros2-control` (0.1.4, `mujoco_vendor` 포함)

## 실물 하드웨어
- Arduino Uno + SG90 서보 ×4. 그리퍼 없음, 팔 끝에 VL53L0X ToF 센서
- 보드는 CH340 칩 호환 Uno → 포트 `/dev/ttyUSB0` (launch 기본값). 고정 경로: `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`
- 배선: base_yaw → D3(채널 a), shoulder_pitch → D4(b), elbow_pitch → D5(c), wrist_pitch → D6(d).
  서보 전원은 외부 5V 권장, GND는 Uno와 공통.
- SG90은 위치 피드백이 없다 → 실물의 "상태"는 펌웨어가 보낸 명령 위치의 에코다
- 시리얼 프로토콜(115200): 명령 `a90b90c90d90e`(deg), 상태 `s90.0,90.0,90.0,90.0`
  → 펌웨어 `arm_hardware/firmware/arm_servo_firmware/arm_servo_firmware.ino` (Uno에 올리는 것은 이것)
  - 관절 이름을 새 URDF와 맞춰 다시 작성했다. 프로토콜·EEPROM 형식은 예전 스케치(`ros_control.ino`, 삭제함)와 같다.
  - 컴파일: `arduino-cli compile --fqbn arduino:avr:uno arm_hardware/firmware/arm_servo_firmware`
- 서보 각도 = 90 + direction × 관절각[deg] + offset → `arm_params.yaml`의 `servo:` (변환은 PC가, 펌웨어는 서보 각도만)

## 로봇 사양
값의 단일 출처는 `arm_description/config/arm_params.yaml` 이다. 여기에는 요약만 적는다.

| 항목 | 값 | 출처 |
|---|---|---|
| 관절 | base_yaw(+z), shoulder_pitch, elbow_pitch, wrist_pitch(+y) | |
| 영점 | 모든 관절 0 = 팔이 수직으로 선 자세 = 서보 90° | |
| L0 (바닥→shoulder 축) | 69.1 mm (38.15 + 30.95) | Onshape CAD |
| L1 (shoulder→elbow) | 75.15 mm | Onshape CAD |
| L2 (elbow→wrist) | 75.15 mm | Onshape CAD |
| L3 (wrist→ee_link) | 30 mm | **TODO 실측** (예전 URDF의 ToF 위치) |
| 관절 한계 | base·wrist ±90°, shoulder −90~+7.3°, elbow −90~+28.2° | 예전 URDF ±90° ∩ 서보가 닿는 범위. 기구 간섭은 **TODO 실측** |
| 서보 보정 | direction/offset (`arm_params.yaml`의 `servo:`) | 예전 디지털 트윈에서 맞춘 값. 재조립 시 **TODO 확인** |
| 서보 속도/토크 | 600 °/s, 0.176 N·m | SG90 데이터시트, **TODO 실측** |
| 링크 질량 | 임시값 | **TODO 실측** |

- pitch 관절은 양(+)의 각도가 +x쪽으로 숙이는 방향이다.
- 서보 보정값 때문에 shoulder/elbow는 거의 −방향으로만 굽는다. 그래서 **닿는 작업 영역은 −x 쪽**이다
  (예: `move_to_pose -- -0.12 0.0 0.15 0`. 음수 인자 앞에는 `--`가 필요하다).
- 예전 Onshape URDF(삭제, `arm_description/usd/`의 USD가 이것 기반) 대비 base_yaw만 부호가 반대이고 pitch 3개는 같다.
  관절 이름 대응: base_shoulder→base_yaw, shoulder_arm1→shoulder_pitch,
  arm1_arm2→elbow_pitch, arn2_end_arm→wrist_pitch

## 아키텍처 원칙 (반드시 지킬 것)
1. URDF/xacro는 `arm_description/urdf/arm.urdf.xacro` **하나만** 유지한다.
   xacro 인자 `sim_mode:=mock|mujoco|real` 로 ros2_control hardware plugin만 교체한다.
2. 컨트롤러는 `joint_trajectory_controller`로 통일한다. 상위 코드는 FollowJointTrajectory action만 사용한다.
3. 커스텀 Action(MoveToPose)은 시뮬레이터/실물을 몰라야 한다.
4. 4축이므로 IK는 위치(x, y, z) + wrist pitch 기준의 해석적 IK로 직접 구현한다.

## 패키지 구조
`src/robot_arm/` 은 패키지가 아니라 패키지들을 담는 폴더다.

| 패키지 | 빌드 | 내용 |
|---|---|---|
| `arm_description` | ament_cmake | xacro, meshes, RViz 설정, 사양 yaml, display launch. `usd/`는 예전 모델의 Isaac Sim USD(설치 안 함) |
| `arm_interfaces` | ament_cmake | `MoveToPose.action` |
| `arm_control` | ament_cmake | ros2_control 설정(yaml), 컨트롤러 launch (mock, real) |
| `arm_hardware` | ament_cmake (C++) | 실물 hardware interface `arm_hardware/ArduinoServoSystem`, 가짜 Arduino |
| `arm_motion` | ament_python | IK, MoveToPose action server/client |
| `arm_mujoco` | ament_cmake | MJCF 생성 스크립트, MuJoCo launch, 시스템 식별 스크립트(7단계) |
| `arm_bringup` | ament_cmake | sim_mode 하나로 전체 실행하는 launch |
| `arm_apps` | ament_python | 응용: 디지털 트윈(명령 고스트 + 슬라이더 조작), 가상 ToF 센서, 2D 스캐너 |

예전 `robot_arm` 패키지(Python 브리지 기반 디지털 트윈 + 스캐너)는 `arm_apps`로 옮기고 삭제했다 (git 기록에 남아 있음).

## 작업 규칙
- 각 단계는 작게 나누고, 끝날 때마다 사용자가 직접 실행해볼 명령어와 기대 결과를 알려준다.
- `colcon build`가 통과하는지 확인하고 넘어간다.
- 값이 불확실하면(관성, 서보 파라미터 등) 추측하지 말고 TODO로 표시한 뒤 사용자에게 묻는다.
  임시값을 넣어야 할 때는 `arm_params.yaml`에 `TODO(user)` 주석과 함께 넣는다.
- 실물 관련 코드에는 속도/가속도 제한(기본 30%)과 소프트 리밋을 항상 넣는다.
- 치수·한계·질량은 코드에 하드코딩하지 말고 `arm_params.yaml`에서 읽는다.

## 진행 상황
- [x] 1단계: CLAUDE.md, 패키지 골격, xacro(박스/실린더 관성 근사), RViz display launch
- [x] 2단계: ros2_control 설정 + `sim_mode:=mock` 으로 FollowJointTrajectory 확인 (`arm_control`)
  - 실행: `ros2 launch arm_control control.launch.py`, action: `/arm_controller/follow_joint_trajectory`
  - 컨트롤러 이름 `arm_controller`, 제어 주기 50 Hz, position 명령 / position+velocity 상태
  - 주의: 관절 한계 밖 목표도 그대로 실행된다 (JTC·mock 모두 한계를 강제하지 않음).
    한계 검사는 MoveToPose 서버(4단계)와 실물 hardware interface(6단계)에 넣는다.
- [x] 3단계: 해석적 IK + 단위 테스트 (`arm_motion`)
  - `arm_motion/kinematics.py` (ROS 비의존): `ArmKinematics.forward / inverse / solve`, 실패 시 `IKError`
  - 목표점은 `ee_link`. pitch 정의: 끝 링크가 바깥쪽 수평과 이루는 각, 아래가 +
    (0 = 수평, +90° = 바닥, -90° = 하늘 = 영점 자세)
  - 확인: `ros2 run arm_motion ik <x> <y> <z> <pitch_deg> [--all]`, 테스트: `colcon test --packages-select arm_motion`
  - 주의: IK는 관절 한계만 검사한다. 바닥(z<0)·받침대와의 충돌은 검사하지 않는다 (4단계 서버에서 z 하한 필요).
- [x] 4단계: MoveToPose action 정의/서버/클라이언트, mock에서 동작 확인 (`arm_interfaces`, `arm_motion`)
  - 실행: `ros2 launch arm_bringup bringup.launch.py`, 목표: `ros2 run arm_motion move_to_pose <x> <y> <z> <pitch_deg> [--duration s]`
  - action 이름 `/move_to_pose` (`arm_interfaces/action/MoveToPose`). 한 번에 목표 하나만 받는다(실행 중이면 거부).
  - 서버 안전 장치: 관절 한계 밖 해 거부, 속도·가속도 30% 제한으로 이동 시간 결정(짧은 요청은 늘림), `min_z`(기본 0) 아래 거부
  - 가속도 상한(`arm_params.yaml` joints.*.acceleration = 600°/s²)은 근거 없는 임시값. 6단계에서 정한다.
  - rclpy 주의: 같은 줄에서 logger 심각도를 바꿔 부르면 예외가 난다 (info/warn 을 변수에 담아 호출 금지).
- [x] 5단계: MuJoCo — MJCF, `sim_mode:=mujoco` (`arm_mujoco`)
  - 실행: `ros2 launch arm_bringup bringup.launch.py sim_mode:=mujoco [headless:=true] [rviz:=false]`
  - MJCF는 손으로 관리하지 않는다. launch 때마다 `arm_mujoco/scripts/generate_mjcf.py`가 xacro + `arm_params.yaml`에서
    생성한다 (기본 출력 `/tmp/arm_mujoco/arm.xml`). URDF→MJCF 변환은 `mujoco_vendor`의 `compile`을 쓴다.
  - 서보 모델 = 관절별 position 액추에이터. 게인·armature 등은 `arm_params.yaml`의 `mujoco:` 섹션 (전부 임시값, 7단계에서 식별)
  - MuJoCo 모드는 시뮬레이션 시간을 쓴다 (`use_sim_time: true`, MuJoCo가 `/clock` 발행)
  - 액추에이터 이름은 관절 이름과 같아야 한다 (mujoco_ros2_control이 이름으로 연결)
- [x] 6단계: 실물 — `sim_mode:=real` hardware interface(Arduino 시리얼), 30% 제한, 소프트 리밋 (`arm_hardware`)
  - 실물 확인(2026-12-04): PC ↔ Uno ↔ 펌웨어 통신과 hardware 활성화, MoveToPose 실행까지 정상.
    **서보가 실제로 움직이는 것은 아직 확인 못 함** (서보 전원 배선 점검 중이었음).
  - 실행: `ros2 launch arm_bringup bringup.launch.py sim_mode:=real port:=/dev/ttyUSB0`
  - 실물 없이: `ros2 run arm_hardware fake_arduino.py --link /tmp/fake_arduino --start 90,7.3,28.2,90` 후 `port:=/tmp/fake_arduino`
  - hardware 안전 장치(`CommandLimiter`): 소프트 리밋 clamp + 속도·가속도 상한(30%). 컨트롤러가 무엇을 보내든 적용된다.
  - 시작 시 펌웨어 상태(`s...`)를 받기 전에는 명령을 보내지 않고, 받은 자세에서 정지 상태로 시작한다.
  - 상태가 1초 끊기거나 포트 오류면 hardware 오류 → 컨트롤러 정지.
  - 소프트 리밋이 서보 0~180° 밖으로 나가면 시작을 거부한다 (`arm_params.yaml`의 joints/servo 불일치 방지).
  - 펌웨어: 소수 각도 명령(`a90.5...`)을 받도록 `atof`로 바꿨다. 다시 올리기 전의 펌웨어에서도 동작하지만 1° 단위로 움직인다.
  - 펌웨어의 자체 속도 제한(120°/s)은 그대로다. hardware 상한은 30%에서 180°/s라 펌웨어 제한이 더 낮다.
    MoveToPose 이동은 보통 그보다 느리지만, 빠른 명령은 펌웨어가 늦춰서 추종 오차로 보일 수 있다.
- [x] 7단계: MuJoCo ↔ 실물 비교, 시스템 식별 — **도구만 완성. 실물 데이터로는 아직 돌리지 않았다** (`arm_mujoco/scripts`)
  - `record_response.py`: 정해진 자세 순서(`config/sysid_sequence.yaml`)를 실행하며 명령/상태를 CSV로 기록 (sim_mode 무관)
  - `compare_responses.py a.csv b.csv [--plot x.png]`: 두 기록의 추종 오차·지연·상호 차이 표와 그래프
  - `identify_servo.py --mjcf arm.xml --data real.csv`: 기록에 MuJoCo 서보 파라미터(kp, dampratio, armature…)를 맞춤.
    `mujoco` 모듈이 필요해서 `~/python-venv/bin/python`으로 실행한다 (ROS 시스템 python에는 없음). 결과는 출력만 하고 yaml은 고치지 않는다.
  - 검증: MuJoCo 기록(정답 kp 10 / dampratio 1 / armature 1e-4)을 틀린 값에서 출발해 맞추면 kp 9.4, dampratio 0.96, armature 1.8e-4.
    30% 속도의 느린 동작으로는 armature가 잘 정해지지 않는다.
  - 기록의 시간 규약: `reference[k]`는 직전 주기에 걸려 있던 명령, `feedback[k]`는 그 주기 끝의 상태.
  - 한계: 실물 상태는 펌웨어 에코라서, 실물 기록에 맞춘 값은 서보가 아니라 펌웨어 속도 제한을 흉내 낼 뿐이다.
    서보 실제 각도를 재는 수단(내부 포텐셔미터 → A0~A3 등)이 생겨야 식별이 의미를 가진다.

- [x] 통합: 예전 `robot_arm` 패키지의 기능을 새 구조 위로 옮김 (`arm_apps`)
  - `ros2 launch arm_apps twin.launch.py [sim_mode:=mock|mujoco|real]`: 실제 팔 + 명령 고스트(반투명) + 슬라이더 조작
    - 고스트 = 궤적 컨트롤러의 reference (`command_ghost`). mock에서는 명령 = 상태라 고스트가 실제와 겹친다.
    - 슬라이더 → `slider_teleop` → `/arm_controller/joint_trajectory`. **사용자가 움직인 슬라이더의 관절만** 명령한다
      (GUI가 처음 0을 보내도 팔이 영점으로 튀지 않게). 한계 clamp, 30% 제한.
  - `ros2 launch arm_apps scan.launch.py [sim_mode:=...] [step_deg:=2.0]`: 가상 ToF(`tof_sim`) + 스캐너(`arm_scanner`)
    - 스캐너는 FollowJointTrajectory로 스텝 이동. 스캔 자세 shoulder 0 / elbow 0 / wrist +90°(센서 수평), base −90~+90°.
    - 컨트롤러 action 서버가 활성화 직전에 먼저 보이므로 첫 이동이 거부되면 1초 뒤 재시도한다.
  - 실물 ToF는 펌웨어가 아직 읽지 않는다. 센서는 가상만 동작한다.

아직 실측이 필요한 값: L3·IK 목표점, 링크 질량, 관절 한계(기구 간섭), 가속도 상한, MuJoCo 서보 모델.
