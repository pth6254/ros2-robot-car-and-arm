# USD (Isaac Sim)

`ros_arm/` 은 예전 Onshape URDF(`ros_arm.urdf`, 삭제됨 - git 기록에 남아 있음)를 Isaac Sim 으로 가져와
만든 USD 다. ROS 2 쪽에서는 쓰지 않는다 (설치되지 않는다).

현재 로봇 기술(`../urdf/arm.urdf.xacro`)과 다른 점:

- 관절 이름이 옛 이름이다: `base_shoulder`, `shoulder_arm1`, `arm1_arm2`, `arn2_end_arm`
  (현재: `base_yaw`, `shoulder_pitch`, `elbow_pitch`, `wrist_pitch`)
- 루트 프레임이 `base_sub_assembly` 이고, base 관절의 회전 방향이 현재와 반대다.

Isaac Sim 에서 현재 모델을 쓰려면 `xacro ../urdf/arm.urdf.xacro > arm.urdf` 로 URDF 를 만든 뒤 다시 가져온다.
