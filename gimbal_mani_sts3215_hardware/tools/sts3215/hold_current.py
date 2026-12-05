#!/usr/bin/env python3
"""ROS 없이 숄더 피치 서보에 현재 위치 유지 목표를 한 번 보내고 상태를 읽는다."""

import argparse
from pathlib import Path
import sys
import time

import yaml

from single_servo_test import (
    ADDR_ACCELERATION,
    ADDR_PRESENT_POSITION,
    ADDR_TORQUE_ENABLE,
    STS3215Bus,
    ServoError,
    u16_le,
)


def hold_shoulder_pitch(
    bus: STS3215Bus, servo_id: int, low: int, high: int,
    *, speed: int | None, acceleration: int | None,
) -> None:
    if bus.read_u8(servo_id, ADDR_TORQUE_ENABLE) != 0:
        raise ServoError(f'ID {servo_id}: 시험 전 토크 OFF 확인 필요')
    profile = bus.read(servo_id, ADDR_ACCELERATION, 7)
    if acceleration is None:
        acceleration = profile[0]
    if speed is None:
        speed = u16_le(profile[5:7])
    if u16_le(profile[3:5]) != 0:
        raise ServoError(f'ID {servo_id}: 기존 목표 시간이 0이어야 같은 설정으로 비교할 수 있음')
    start = bus.read_u16(servo_id, ADDR_PRESENT_POSITION)
    if not low <= start <= high:
        raise ServoError(f'ID {servo_id}: 시작 {start}틱이 명령 범위 [{low}, {high}] 밖임')

    # 위치·속도·가속도를 위치 명령 블록에 한 번만 기록한다.
    bus.write_position(servo_id, start, speed=speed, acceleration=acceleration)
    expected = (bytes((acceleration,)) + start.to_bytes(2, 'little') +
                b'\x00\x00' + speed.to_bytes(2, 'little'))
    if bus.read(servo_id, ADDR_ACCELERATION, 7) != expected:
        raise ServoError(f'ID {servo_id}: 위치·속도·가속도 명령 읽기 확인 실패')
    before_torque = bus.read_u16(servo_id, ADDR_PRESENT_POSITION)
    if not low <= before_torque <= high or abs(before_torque - start) > 20:
        raise ServoError(f'ID {servo_id}: 토크 ON 전 위치가 {start} → {before_torque}틱으로 바뀜')

    print(f'ID {servo_id} write=full_position goal_tick={start} '
          f'speed={speed} acceleration={acceleration} before_torque_tick={before_torque}', flush=True)
    max_drift = 0
    try:
        bus.set_torque(servo_id, True)
        begin = time.monotonic()
        for sample in range(50):
            time.sleep(max(0.0, begin + sample * 0.1 - time.monotonic()))
            registers = bus.read(servo_id, ADDR_TORQUE_ENABLE, 4)
            feedback = bus.read(servo_id, ADDR_PRESENT_POSITION, 13)
            torque = registers[0]
            goal = u16_le(registers[2:4])
            current = u16_le(feedback[:2])
            internal = u16_le(feedback[11:13])
            drift = (current - start + 2048) % 4096 - 2048
            max_drift = max(max_drift, abs(drift))
            elapsed = time.monotonic() - begin
            print(f'{elapsed:.2f}s current_tick={current} goal_tick={goal} '
                  f'internal_target_tick={internal} torque={torque} drift={drift:+d}', flush=True)
            if torque != 1 or goal != start:
                raise ServoError('유지 목표 또는 토크 상태가 달라짐')
            if not low <= current <= high or abs(drift) > 20:
                raise ServoError('명령 범위 이탈 또는 시작 위치에서 20틱 초과 이동')
        time.sleep(max(0.0, begin + 5.0 - time.monotonic()))
        print(f'5초 유지 시험 완료, 최대 편차 {max_drift}틱', flush=True)
    finally:
        try:
            bus.set_torque(servo_id, False)
        except (ServoError, OSError) as error:
            raise ServoError(f'ID {servo_id}: 토크 OFF 확인 실패 ({error})') from error
        print(f'ID {servo_id} 토크 OFF 확인', flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-supported', action='store_true', required=True,
                        help='시험 전후 팔을 받치고 시리얼 포트를 비웠음을 확인')
    parser.add_argument('--speed', type=int, help='명령 속도 레지스터 값')
    parser.add_argument('--acceleration', type=int, help='명령 가속도 레지스터 값')
    args = parser.parse_args()

    config_path = Path(__file__).resolve().parents[2] / 'config' / 'sts3215_arm.yaml'
    try:
        config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
        joint = config['joints']['Shoulder_Pitch']
        servo_id, low, high = (joint[name] for name in ('id', 'min_tick', 'max_tick'))
        if config['calibrated'] is not True or servo_id != 2 or not 0 <= low <= high <= 4095:
            raise ValueError('숄더 피치 ID 2와 보정된 명령 범위가 필요함')
        with STS3215Bus(config['port'], config['baudrate'], config['timeout_ms'] / 1000.0) as bus:
            hold_shoulder_pitch(
                bus, servo_id, low, high, speed=args.speed, acceleration=args.acceleration)
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, KeyError, TypeError, ValueError, ServoError, yaml.YAMLError) as error:
        print(f'오류: {error}', file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
