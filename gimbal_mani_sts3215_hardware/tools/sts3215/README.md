# STS3215 단일 서보 시험 도구

FEETECH URT-1을 통해 STS3215 서보 한 개의 상태를 읽고, 현재 위치를
기준으로 작은 상대 이동을 시험하는 독립형 도구다. ROS 2나 `colcon build`는
필요하지 않으며 Python의 `pyserial`만 사용한다.

패키지를 빌드한 뒤에는 저장소 경로 대신 다음 형식으로도 실행할 수 있다.

```bash
ros2 run gimbal_mani_sts3215_hardware single_servo_test list-ports
```

## 안전 조건

- 시험 중에는 URT-1에 서보 한 개만 연결한다.
- 서보 혼과 로봇팔 링크를 분리한 무부하 상태에서 구동한다.
- STS3215의 전원 전압과 URT-1 단자 극성을 확인한다.
- 전류 제한 전원과 즉시 차단 가능한 스위치를 사용한다.
- 처음에는 `list-ports`와 `read`만 실행한다.
- `move-relative`는 최대 ±10도이며, `move-absolute`는 원시 위치 0..4095 tick을 지정한다.
- 이동이 끝난 뒤에도 토크는 유지된다. 기구적으로 안전한 상태에서 별도로
  `torque off`를 실행한다.

## 실기체 웹 UI

ROS 2 없이 PC/WSL이나 Raspberry Pi에서 다음 서버를 실행할 수 있다.
Python 3와 `pyserial`을 사용하며 별도 웹 프레임워크 설치는 필요 없다.

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/web_ui.py
```

실행한 PC의 브라우저에서 `http://localhost:8765`에 접속한다.
보드 연결 → ID 검색 또는 직접 선택 → 현재 위치 확인 → 토크 ON 순으로 진행한다.
이후 슬라이더나 중앙 버튼으로 이동하고, 종료할 때 토크 OFF와 연결 해제를 누른다.
토크 ON은 현재 위치에서 유지하며, 슬라이더 목표는 원시 위치 0..4095 tick이다.
서보 선택만으로 이동하지 않으며, 중앙 버튼은 2048 tick을 목표로 한다.
정상 이동 후에는 토크가 유지된다. 화면 응답이 4초 끊기면 토크 해제를 시도한다.
서보 선택 변경 및 연결 해제 시에도 이 UI가 활성화한 토크를 해제한다.
토크 OFF는 모터 유지력을 없애므로 조립된 ARM이 중력으로 떨어지지 않도록 지지한다.
다른 CLI나 ROS 하드웨어 노드와 동시에 같은 시리얼 포트를 열지 않는다.

USB 포트 목록은 2초마다 갱신한다. Windows에서만 보이는 보드는
`usbipd attach --wsl --busid <BUSID>`로 연결해야 한다.
현재 서버는 로컬 PC용으로 localhost에만 바인딩한다. Pi 원격 접속은
SSH 포워딩 `ssh -L 8765:127.0.0.1:8765 <사용자>@<Pi주소>` 후 같은 URL을 사용한다.

### 조립된 ARM 6축 단발 시험

시리얼 포트를 사용하는 실기체 ROS 런치와 `sm`을 종료한다. 팔을 받치고,
6축을 보정 YAML의 명령 범위 안에 둔 뒤 토크가 꺼져 있는지 확인한다.
Python의 `pyserial`과 `PyYAML`을 사용한다.

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/web_ui.py --arm-test --port 8766
```

`http://127.0.0.1:8766`에서 보드를 연결하고 현재 위치와 토크를 확인한다. 연결만으로는
토크가 켜지지 않는다. 시험 시작을 누르면 현재 위치를 유지 목표로 기록한 뒤 6축의
토크를 켠다. 명령 각도와 속도·가속도는 `sts3215_arm.yaml`을 따른다.
슬라이더를 놓으면 선택한 축의 최종 위치를 한 패킷으로 보내며 다른 축은 자세를 유지한다.
이동 중에는 실제 각도·속도·토크와 6축 전류 합계를 표시한다.

팔을 받친 상태에서 **시험 종료 · 토크 OFF**를 누르면 6축에 토크 OFF를 기록한다.
정상 서버 종료와 브라우저 요청이 4초 끊긴 경우에도 토크 OFF를 시도한다.
토크를 껐다는 응답을 읽지 못하면 해당 축을 오류로 표시한다. 통신이 끊겨 해제를 확인할
수 없으면 팔을 지지한 상태에서 서보 전원을 차단한다.

## WSL에서 포트 확인

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py list-ports
```

URT-1이 나타나지 않으면 Windows에서 USB 장치를 WSL에 연결한 뒤 다시
확인한다. 정상적으로 연결되면 일반적으로 `/dev/ttyUSB0` 또는
`/dev/ttyACM0` 같은 장치가 표시된다.

## 읽기 전용 상태 확인

출고 기본값으로 흔히 사용되는 ID 1, 1 Mbps의 예시는 다음과 같다. 실제
서보 설정이 다르면 `--id`와 `--baudrate`를 변경한다.

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py read \
  --port /dev/ttyUSB0 \
  --id 1
```

출력되는 `position`의 degree 값은 엔코더 원시값을 1회전 각도로 환산한
값이다. 아직 ROS 관절각이나 HOME 각도를 의미하지 않는다.

## 토크 시험

쓰기 명령은 `--confirm-detached`가 없으면 차단된다.

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py torque \
  --port /dev/ttyUSB0 \
  --id 1 \
  on \
  --confirm-detached
```

토크 해제:

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py torque \
  --port /dev/ttyUSB0 \
  --id 1 \
  off \
  --confirm-detached
```

## 현재 위치 기준 이동 시험

먼저 5도 이동으로 방향과 통신을 확인한다.

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py move-relative \
  --port /dev/ttyUSB0 \
  --id 1 \
  --degrees 5 \
  --speed 100 \
  --acceleration 10 \
  --confirm-detached
```

반대 방향은 `--degrees -5`로 지정한다. 도구는 절대 HOME 위치 이동이나
EEPROM의 ID·영점·제한값 변경을 제공하지 않는다. 관절별 방향과 안전 범위를
확인한 후 별도 캘리브레이션 단계에서 추가한다.

## 원시 중앙 위치로 이동

기구부에서 분리한 서보 한 개를 2048 tick으로 이동하고 토크를 해제한다.
이 명령은 엔코더 영점이나 ROS HOME 보정값을 변경하지 않는다.

```bash
python3 gimbal_mani_sts3215_hardware/tools/sts3215/single_servo_test.py move-absolute \
  --port /dev/ttyACM0 --id 1 --ticks 2048 \
  --speed 100 --acceleration 10 --wait 30 \
  --confirm-detached --release-torque
```

목표에서 5 tick 이내이고 움직임이 멈춰야 성공한다. 실패나 중단 시에는
토크 해제를 시도한다. 정상 완료 후 유지하려면 `--release-torque`를 생략한다.

## 참고한 레지스터

레지스터 주소는 FEETECH의 `FTServo_Arduino`에 포함된 `SMS_STS.h` 정의를
따른다.

- Torque enable: 40
- Acceleration: 41
- Goal position: 42-43
- Goal speed: 46-47
- Present position: 56-57
- Present speed: 58-59
- Present load: 60-61
- Present voltage: 62
- Present temperature: 63
- Moving: 66
- Present current: 69-70

## 웹 UI의 ID 변경

서보를 하나만 연결하고 현재 ID를 선택한 다음, 팔을 지지하고 토크를 OFF로 둔다.
화면 하단의 단일 연결 확인란을 체크하고 새 ID(0..253)를 입력해 `ID 변경 및 확인`을 누른다.
EEPROM 잠금 해제 → ID 기록 → 새 ID 읽기 확인 → 재잠금 순서로 처리하며 위치 명령은 보내지 않는다.
변경 후 전원을 차단하고 다시 연결하여 새 ID가 유지되는지 확인한다.
같은 ID의 여러 서보는 검색 결과로 개수를 판별할 수 없다. 반드시 단일 연결로 작업한다.
오류가 나면 자동 재시도하지 말고 기존 ID와 새 ID를 각각 조회한다.
