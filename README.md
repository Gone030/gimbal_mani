# gimbal_mani

SO-100 ARM과 손목 위에 장착한 2축 팬·틸트 카메라로 비주얼 서보잉을 구현하는 ROS 2 프로젝트다.

![Gazebo 카메라 UI에서 빨간 블록을 추적하고 파지하는 시연](assets/gazebo-grasp-demo.gif)

## 프로젝트 배경

손목 위에 카메라를 달면 그리퍼 가까이에서 목표물과 손가락의 상대 위치를 관찰할 수 있다. 팬·틸트 축을 따로 두어 팔이 현재 자세를 유지한 채 카메라만 돌려 목표를 찾거나 추적할 수 있도록 설계했다. 영상에서 얻은 목표 방향과 거리 정보를 사용하고, 현재 팔 관절과 팬·틸트 각도로 계산한 카메라 자세를 기준으로 목표 위치를 ARM의 베이스 좌표계로 변환한다. 팔은 이 좌표를 바탕으로 어떻게 접근하고 파지할지 결정한다.

현재 데모에서는 Gazebo의 팬·틸트 카메라로 색상으로 구분되는 블록을 추적한다. 시뮬레이션에서 계산한 단계별 목표 자세를 실기체에도 전달한다. 실기체는 단계마다 최종 목표 틱을 받아 서보에 설정된 속도와 가속도로 이동한다. 이렇게 가상 카메라로 파지 로직을 실기체 구동에 연결한 뒤, 실제 카메라를 장착해 목표 탐색부터 파지까지 실기체 영상으로 수행하는 것을 목표로 한다.

카메라의 방향을 독립적으로 제어하는 구조는 파지 전후에도 활용할 수 있다. 움직이는 목표를 추적하며 접근 위치를 갱신하거나, 물체를 잡은 뒤 내려놓을 곳을 먼저 확인하는 동작으로 확장할 수 있다. 팔이 이동하기 전 진행 방향을 살펴 장애물 후보를 확인하는 것도 확장 방향 중 하나다.


## 구현한 내용

- **시각 추적** — Gazebo의 손목 팬·틸트 카메라로 블록을 탐색하고 추적한다. 감지한 목표 위치를 ARM의 베이스 좌표계로 변환한다.
- **Gazebo 자동파지** — 숄더 회전, 사전 접근, 최종 접근, 그리퍼 닫기를 구현하고 블록 파지를 확인했다.
- **실기체 구동** — STS3215 6축 보정, 관절별 속도·가속도 설정, HOME 복귀를 구현했다.
- **Gazebo–실기체 연동** — Gazebo에서 계산한 단계별 목표를 실기체에 전달하고, 각 서보에는 단계의 최종 목표 틱을 보낸다.
- **시연 UI** — 브라우저에서 카메라 4뷰와 키보드 조작을 제공한다. Gazebo 단독 모드와 실기체 연동 모드에서 사용할 수 있다.

## 다음 개발 목표

- [ ] 실기체에 카메라를 장착하고 실제 영상으로 목표를 찾아 파지.
- [ ] 움직이는 목표를 추적하면서 팔의 접근 위치를 갱신.
- [ ] 붙잡은 물체를 내려놓을 위치를 카메라로 확인하고 배치.
- [ ] 팔을 움직이기 전에 카메라로 진행 방향을 살펴 장애물 후보를 확인.

## 패키지 구성

- `gimbal_mani_interfaces`: 공통 ROS 메시지
- `gimbal_mani_description`: 공통 URDF, xacro, 메시 및 RViz 설정
- `gimbal_mani_control`: ARM·팬·틸트 상위 제어와 명령 라우팅
- `gimbal_mani_sim`: Gazebo 전용 모델 구성과 PC/WSL 런치
- `gimbal_mani_sts3215_hardware`: STS3215 버스, `ros2_control` 플러그인, 실기체 런치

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

Gazebo 단독 실행에 필요한 패키지를 빌드한다.

```bash
colcon build --packages-up-to gimbal_mani_sim --symlink-install
```

실기체와 함께 실행할 경우 하드웨어 패키지도 함께 빌드한다.

```bash
colcon build --packages-up-to gimbal_mani_sim gimbal_mani_sts3215_hardware --symlink-install
```

실행에 사용하는 각 터미널에서 ROS 2와 빌드한 워크스페이스를 불러온다.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

## Gazebo 단독 실행

```bash
ros2 launch gimbal_mani_sim grasp_demo.launch.py gui:=true real_demo:=false
```

브라우저에서 [Gazebo 카메라 UI](http://localhost:8767)를 연다. 팬·틸트, 후방 상단, 매니 정면, 파지 클로즈업 영상을 볼 수 있다.

`WASD`로 카메라를 움직이고 `R`로 카메라를 리셋한다. `H`는 팔을 HOME으로 복귀시킨다. 블록이 추적되면 `1`로 사전 접근, `2`로 최종 접근, `3`으로 그리퍼 닫기를 실행한다. 각 단계가 끝나면 다음 버튼이 활성화된다.

## Gazebo와 실기체 연동

PC/WSL에 서보 어댑터를 연결하고, 보정 파일의 시리얼 포트와 관절 범위가 실제 장비와 맞는지 확인한다. 첫 번째 터미널에서 실기체를 실행한다.

```bash
ros2 launch gimbal_mani_sts3215_hardware arm_real.launch.py
```

두 번째 터미널에서 연동 데모를 실행한다.

```bash
ros2 launch gimbal_mani_sim grasp_demo.launch.py gui:=false real_demo:=true
```

팔의 가동 공간을 확인한 뒤 카메라 UI에서 `H`를 눌러 양쪽을 HOME으로 보낸다. HOME 도달을 확인한 뒤  `1` → `2` → `3` 순서로 파지한다. 목표 추적은 Gazebo 카메라가 담당하며, 실기체의 각 단계 완료는 관절 피드백으로 확인한다. [Gazebo 카메라 UI](http://localhost:8767)

![Gazebo 카메라 화면과 실기체 팔의 접근 및 그리퍼 동작](assets/real-arm-demo.gif)

관절 슬라이더로 양쪽을 수동 제어할 때는 연동 데모 대신 `ros2 launch gimbal_mani_sim arm_mirror.launch.py ui:=true`를 사용한다. 보정과 장비 설정은 [실기체 제어 문서](docs/arm_real_control.md)를 참고한다.

## 외부 자산 라이선스

- SO-100 ARM에서 파생한 URDF와 메시 파일은 Apache License 2.0 조건을 따른다. [SO-100 라이선스](gimbal_mani_description/LICENSE/so-100_LICENSE.txt)
- 팬·틸트 STL은 Filatech의 Heavy Duty Pan&Tilt for FPV 자산이며 비상업적 사용을 조건으로 하는 CC BY-NC-ND 4.0을 따른다. [팬·틸트 자산 라이선스](gimbal_mani_description/LICENSE/gimbal_LICENCES.txt)
