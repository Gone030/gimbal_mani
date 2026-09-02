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
- 이동 명령은 현재 위치 기준 최대 10도로 제한된다.
- 이동이 끝난 뒤에도 토크는 유지된다. 기구적으로 안전한 상태에서 별도로
  `torque off`를 실행한다.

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
