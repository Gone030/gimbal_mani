#!/usr/bin/env python3
"""일반 ROS 제어를 정지한 상태에서만 실행하는 명시적 저속 HOME 복구."""
import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path

import yaml
from single_servo_test import (
    STS3215Bus, ServoError, ADDR_GOAL_POSITION, ADDR_PRESENT_POSITION,
    ADDR_TORQUE_ENABLE,
)

NAMES = ['Shoulder_Rotation', 'Shoulder_Pitch', 'Elbow',
         'Wrist_Pitch', 'Wrist_Roll', 'Gripper']


@dataclass(frozen=True)
class RecoveryPath:
    name: str
    servo_id: int
    start: int
    home: int
    tolerance: int = 10
    feedback_low: int = 0
    feedback_high: int = 4095

    def reached(self, measured):
        return (abs(measured - self.home) <= self.tolerance and
                self.feedback_low <= measured <= self.feedback_high)

    def target(self, fraction):
        return round(self.start + (self.home - self.start) * fraction)

    @property
    def crosses_zero(self):
        return self.start // 4096 != self.home // 4096


def plan(config, positions, confirm_wrap=False):
    paths = []
    ids = set()
    for name in NAMES:
        c = config['joints'][name]
        sid, home, low, high = (c[k] for k in ('id', 'home_tick', 'min_tick', 'max_tick'))
        tick = positions[name]
        if type(sid) is not int or not 1 <= sid <= 253 or sid in ids:
            raise ValueError(f'{name}: ID 오류')
        ids.add(sid)
        if any(type(v) is not int or not 0 <= v <= 4095 for v in (home, low, high, tick)):
            raise ValueError(f'{name}: 원시 tick 오류')
        wrapped = low > high
        upper = high + (4096 if wrapped else 0)
        home_unwrapped = home + (4096 if wrapped and home < low else 0)
        if not low <= home_unwrapped <= upper:
            raise ValueError(f'{name}: HOME이 안전 범위 밖')
        inside = low <= tick <= high if not wrapped else tick >= low or tick <= high
        if name == 'Gripper' and not inside:
            raise ValueError('Gripper: 4000틱 하한은 복구에서도 유지한다. 범위 밖이면 수동 확인이 필요하다')
        if inside:
            start = tick + (4096 if wrapped and tick < low else 0)
        else:
            # 범위 밖 값만 HOME에서 가장 가까운 회전 구간으로 해석한다.
            start = min((tick - 4096, tick, tick + 4096),
                        key=lambda v: abs(v - home_unwrapped))
        feedback_high = c.get('feedback_max_tick', high)
        tolerance = c.get('position_tolerance_tick', 10)
        if (type(feedback_high) is not int or not high <= feedback_high <= 4095 or
                (wrapped and feedback_high != high) or
                type(tolerance) is not int or not 1 <= tolerance <= 60):
            raise ValueError(f'{name}: 측정 상한 또는 HOME 허용오차 오류')
        path = RecoveryPath(name, sid, start, home_unwrapped, tolerance, low,
                            feedback_high + (4096 if wrapped else 0))
        if abs(path.home - path.start) > 2048:
            raise ValueError(f'{name}: 180도를 넘는 복구 경로는 자동 실행하지 않는다')
        if path.crosses_zero and not confirm_wrap:
            raise ValueError(f'{name}: 4095→0 경계 경로는 --confirm-wrap-path 확인이 필요하다')
        paths.append(path)
    return paths


def read_positions(bus, config):
    return {name: bus.read_u16(config['joints'][name]['id'], ADDR_PRESENT_POSITION)
            for name in NAMES}


def recover(bus, paths, duration, clock=time.monotonic, pause=time.sleep):
    """통신 실패를 재시도하지 않고 전체 토크 해제를 시도한다."""
    try:
        for p in paths:
            bus.set_torque(p.servo_id, False)
        # 이전 목표를 실행하지 않도록 원시 현재 위치를 기록·확인한다.
        for p in paths:
            bus.write_position(p.servo_id, p.start % 4096, 80, 5)
            if bus.read_u16(p.servo_id, ADDR_GOAL_POSITION) != p.start % 4096:
                raise ServoError(f'{p.name}: 초기 목표 확인 실패')
        for p in paths:
            bus.set_torque(p.servo_id, True)
        begin = clock()
        last_report = -5.0
        while True:
            elapsed = clock() - begin
            fraction = min(1.0, elapsed / duration)
            measured = []
            for p in paths:
                raw = bus.read_u16(p.servo_id, ADDR_PRESENT_POSITION)
                if not 0 <= raw <= 4095:
                    raise ServoError(f'{p.name}: 원시 위치 오류')
                target = p.target(fraction)
                unwrapped = min((raw - 4096, raw, raw + 4096), key=lambda v: abs(v - target))
                # 일반 제한을 넓히지 않고 측정한 시작값부터 HOME 사이만 허용한다.
                if not (min(p.start, p.home) <= unwrapped <= max(p.start, p.home) or
                        p.reached(unwrapped)):
                    raise ServoError(f'{p.name}: HOME 복구 경로 이탈 ({raw})')
                if abs(unwrapped - target) > 60:
                    raise ServoError(f'{p.name}: 목표 추종 오차 60틱 초과')
                if bus.read_u8(p.servo_id, ADDR_TORQUE_ENABLE) != 1:
                    raise ServoError(f'{p.name}: 토크 상태 이상')
                measured.append(unwrapped)
            for p in paths:
                bus.write_position(p.servo_id, p.target(fraction) % 4096, 80, 5)
            if elapsed - last_report >= 5:
                print('복구 tick:', [v % 4096 for v in measured], flush=True)
                last_report = elapsed
            if fraction == 1.0 and all(p.reached(v) for v, p in zip(measured, paths)):
                print('HOME 확인 tick:', [v % 4096 for v in measured], flush=True)
                print('6축 HOME 복귀 확인. 전체 토크를 해제합니다.', flush=True)
                break
            if elapsed > duration + 5:
                raise ServoError('HOME 도달 시간 초과')
            pause(0.05)
    finally:
        failures = []
        for p in paths:
            try:
                bus.set_torque(p.servo_id, False)
            except Exception as exc:
                failures.append(f'{p.name}: {exc}')
        if failures:
            raise ServoError('토크 해제 확인 실패, 전원 차단 필요: ' + '; '.join(failures))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--port', required=True)
    parser.add_argument('--confirm-clear-path', action='store_true',
                        help='기구 간섭이 없고 팔을 지지함을 확인하고 실제 복구 실행')
    parser.add_argument('--confirm-wrap-path', action='store_true',
                        help='0틱 경계를 넘는 경로의 실물 회전 방향을 확인')
    parser.add_argument('--duration', type=float, default=30.0)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 20:
        parser.error('복구 시간은 20초 이상이어야 한다')
    config = yaml.safe_load(args.config.read_text(encoding='utf-8'))
    with STS3215Bus(args.port, config['baudrate'], 0.3) as bus:
        positions = read_positions(bus, config)
        paths = plan(config, positions, args.confirm_wrap_path)
        duration = max(args.duration, max(abs(p.home - p.start) for p in paths) / 40.0)
        for p in paths:
            print(f'{p.name}: {p.start % 4096} → {p.home % 4096} tick', flush=True)
        print(f'복구 시간: {duration:.1f}초', flush=True)
        if not args.confirm_clear_path:
            print('읽기 전용 계획. 실행하려면 --confirm-clear-path가 필요합니다.')
            return
        print('팔을 계속 지지하세요. 완료·실패·종료 모두 토크를 해제합니다.', flush=True)
        recover(bus, paths, duration)


if __name__ == '__main__':
    main()
