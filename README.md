# gimbal_mani

SO-100 ARM과 2축 짐벌을 시뮬레이션 및 실기체에서 제어하기 위한 ROS 2 모노레포다.

## 패키지 구성

- `gimbal_mani_interfaces`: 공통 ROS 메시지
- `gimbal_mani_description`: 공통 URDF, xacro, 메시 및 RViz 설정
- `gimbal_mani_control`: ARM·짐벌 상위 제어와 명령 라우팅
- `gimbal_mani_sim`: Gazebo 전용 모델 구성과 PC/WSL 런치
- `gimbal_mani_sts3215_hardware`: STS3215 버스, `ros2_control` 플러그인과 Raspberry Pi 런치

공통 모델에는 하드웨어 플러그인을 포함하지 않는다. `gimbal_mani_sim`과
`gimbal_mani_sts3215_hardware`가 각각 공통 모델을 불러와 필요한
`ros2_control` 구성을 추가한다.

## 빌드

저장소를 ROS 2 워크스페이스의 `src` 아래에 복제한 뒤 실행한다.

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

PC 시뮬레이션만 의존 순서대로 빌드하려면:

```bash
colcon build --packages-up-to gimbal_mani_sim --symlink-install
```

Raspberry Pi 실기체 구성만 빌드하려면:

```bash
colcon build --packages-up-to gimbal_mani_sts3215_hardware --symlink-install
```

## 실행

PC/WSL의 Gazebo와 실기체 명령 동시 제어:

```bash
ros2 launch gimbal_mani_sim arm_mirror.launch.py
```

Raspberry Pi의 STS3215 하드웨어 제어:

```bash
ros2 launch gimbal_mani_sts3215_hardware arm_real.launch.py
```

보정과 안전 절차는 [`docs/arm_real_control.md`](docs/arm_real_control.md)를 참고한다.

## 외부 자산 라이선스

SO-100 ARM에서 파생한 URDF와 메시 파일은 Apache License 2.0 조건을 따른다.

짐벌 STL은 Filatech의 Heavy Duty Pan&Tilt for FPV 자산이며
CC BY-NC-ND 4.0 조건을 따른다. 비상업적 용도로만 사용해야 한다.
상세 고지는 `gimbal_mani_description/LICENSE/`에 보존되어 있다.
