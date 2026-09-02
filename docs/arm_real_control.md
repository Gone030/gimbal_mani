# ARM 실기체 동시 제어

## 제어 구조

- PC/WSL은 상위 ARM 제어와 Gazebo를 실행한다.
- Raspberry Pi CM4는 STS3215 통신과 실기체 `ros2_control`을 실행한다.
- `/joint_trajectory_in/arm` 명령은 PC의 라우터에서 Gazebo와 실기체로 동시에 전달된다.
- 상위 ARM 제어의 관절 측정값은 `/real/joint_states`를 사용한다.
- TF용 관절 상태는 Gazebo 상태에 실기체 ARM 6축 값을 덮어쓴 `/joint_states_authoritative`를 사용한다. 이 방식으로 이후 짐벌 상태 경로를 유지한다.
- Gazebo 시간과 Raspberry Pi 시스템 시간이 다르므로 전달 trajectory의 시작 시각은 0으로 바꾸어 각 수신 측에서 즉시 시작한다.

## 보정 파일

[`sts3215_arm.yaml`](../gimbal_mani_sts3215_hardware/config/sts3215_arm.yaml)의 각 관절에 다음 값을 실측하여 입력한다.

- `id`: 버스 서보 ID
- `home_tick`: `/arm/home` 자세와 일치하는 실제 서보 tick
- `direction`: ROS 각도 증가 방향과 서보 tick 증가 방향이 같으면 `1`, 반대면 `-1`
- `min_tick`, `max_tick`: 기구 간섭을 피하는 실제 안전 범위
- `ros_home`: 기존 `/arm/home` 명령의 관절별 기준 각도

모든 값을 확인하기 전에는 `calibrated: false`를 유지한다. 이 상태에서는 하드웨어 플러그인이 시리얼 포트를 열거나 토크를 켜지 않고 구성을 거부한다.

## 실행 순서

두 장치에서 같은 `ROS_DOMAIN_ID`를 사용하고 서로 ROS 2 토픽이 보이는지 먼저 확인한다.

Raspberry Pi에서:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch gimbal_mani_sts3215_hardware arm_real.launch.py
```

PC/WSL에서:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch gimbal_mani_sim arm_mirror.launch.py
```

실기체 관절 상태와 heartbeat가 모두 준비된 뒤에만 다음 서비스로 trajectory 전달을 허용한다.

```bash
ros2 service call /real/arm/set_enabled std_srvs/srv/SetBool "{data: true}"
```

비활성화:

```bash
ros2 service call /real/arm/set_enabled std_srvs/srv/SetBool "{data: false}"
```

PC heartbeat가 0.5초 이상 끊기면 현재 위치 hold를 한 번 전송하고 자동으로 비활성화한다. 통신이 돌아와도 서비스를 다시 호출하기 전에는 실기체 명령을 받지 않는다.

## 실제 연결 전 점검

1. 서보를 기구부에서 분리하거나 움직임이 안전한 상태로 둔다.
2. `gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py`로 ID와 현재 tick을 한 개씩 읽는다.
3. 관절별 방향, HOME tick, 최소·최대 tick을 기록한다.
4. 보정값 검토가 끝난 뒤에만 `calibrated: true`로 변경한다.
5. Pi 런치 후 `/real/joint_states`가 정상인지 확인한다.
6. PC 미러 런치 후 서비스를 활성화하고 작은 범위부터 시험한다.
