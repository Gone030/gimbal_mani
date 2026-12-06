# ARM 실기체 사용법

## 실행

[README의 빌드 절차](../README.md#빌드)를 마친 뒤 USB 서보 어댑터를 WSL에 연결한다. 팔의 가동 공간을 비우고, 사용할 터미널마다 워크스페이스를 불러온다.

```bash
source ~/ros2_ws/install/setup.bash
```

첫 번째 터미널에서 실기체를 실행한다.

```bash
ros2 launch gimbal_mani_sts3215_hardware arm_real.launch.py
```

두 번째 터미널에서 자동파지 데모나 수동 슬라이더 중 사용할 모드를 하나 실행한다.

- **자동파지** `ros2 launch gimbal_mani_sim grasp_demo.launch.py gui:=false real_demo:=true`를 실행하고 [카메라 UI](http://localhost:8767)를 연다. `H`로 HOME에 복귀한 뒤 `1` 사전 접근, `2` 최종 접근, `3` 그리퍼 닫기 순으로 조작한다.
- **수동 제어** `ros2 launch gimbal_mani_sim arm_mirror.launch.py ui:=true`를 실행하고 [슬라이더 UI](http://localhost:8765)를 연다. HOME 버튼을 누르고 슬라이더가 활성화되면 관절을 조작한다.

현재 시연은 PC/WSL에 USB를 직접 연결하는 구성을 기준으로 한다. 초기 설계에서는 Raspberry Pi CM4가 서보 통신과 실기체 ROS 2를 담당한다. 두 장비로 나눠 실행할 때는 같은 보정 파일과 `ROS_DOMAIN_ID`를 사용한다.

## 설정

장비에 맞는 값은 [서보 보정 YAML](../gimbal_mani_sts3215_hardware/config/sts3215_arm.yaml)에서 확인한다. 장비를 새로 보정할 때는 값 확인을 마칠 때까지 `calibrated: false`로 둔다.

- `port`는 USB 서보 어댑터의 장치 경로다.
- `home_tick`은 관절의 HOME 위치다.
- `min_tick`과 `max_tick`은 명령 범위다. `feedback_min_tick`과 `feedback_max_tick`은 측정값을 받아들일 범위다.
- `motion_speed`와 `motion_acceleration`은 관절별 서보 속도와 가속도다.

설정을 바꾼 뒤 실기체 런치와 사용 중인 데모 또는 수동 제어 런치를 다시 시작한다.

## 정지와 HOME 복구

팔이 걸리면 실기체 런치 터미널에서 `Ctrl+C`로 종료한다. 종료 과정에서 토크 해제를 시도하며, 토크가 풀리면 팔이 처질 수 있다. 팔 아래 공간을 미리 비워 두고, 종료 후에도 구동이 계속되면 서보 전원을 차단한다.

HOME이 거부되면 로그에 나온 관절과 보정 YAML의 측정 범위를 확인한다. 팔이 처져 시작 자세가 명령 범위 밖이지만 측정 허용 범위 안이라면, 이동 경로를 비운 뒤 실기체 런치를 `recover_home:=true`로 다시 실행한다. 시작 직후 복귀 동작이 실행된다. 측정 허용 범위까지 벗어났다면 전원을 끄고 팔을 지지한 상태에서 위치를 확인한다.

서보 ID와 현재 위치 확인은 [STS3215 진단 도구 문서](../gimbal_mani_sts3215_hardware/tools/sts3215/README.md)를 참고한다. 같은 USB 포트를 쓰는 실기체 런치를 먼저 종료한다.
