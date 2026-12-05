"""조립된 ARM의 여섯 축을 최종 목표 위치 한 패킷씩으로 시험한다."""

from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time

import yaml

from single_servo_test import (
    ADDR_ACCELERATION, ADDR_PRESENT_POSITION, ADDR_TORQUE_ENABLE,
    STS3215Bus, ServoError, TICKS_PER_REVOLUTION, ticks_to_degrees, u16_le,
)


BOARD_CURRENT_LIMIT_MA = 5000
WATCHDOG_SECONDS = 4
HOLD_DRIFT_TICKS = 3
DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / 'config' / 'sts3215_arm.yaml'
ARM_JOINTS = ('Shoulder_Rotation', 'Shoulder_Pitch', 'Elbow', 'Wrist_Pitch', 'Wrist_Roll', 'Gripper')


def offset(tick, low):
    return (tick - low) % TICKS_PER_REVOLUTION


def in_range(tick, low, high):
    return 0 <= tick < TICKS_PER_REVOLUTION and offset(tick, low) <= offset(high, low)


def signed_word(data):
    value = u16_le(data)
    return -(value & 0x7fff) if value & 0x8000 else value


@dataclass(frozen=True)
class Joint:
    name: str
    id: int
    home: int
    home_deg: float
    direction: int
    low: int
    high: int
    feedback_low: int
    feedback_high: int
    speed: int
    acceleration: int

    @classmethod
    def from_config(cls, name, values):
        low, high = values['min_tick'], values['max_tick']
        joint = cls(name, values['id'], values['home_tick'], math.degrees(values['ros_home']),
                    values['direction'], low, high, values.get('feedback_min_tick', low),
                    values.get('feedback_max_tick', high), values.get('motion_speed', 80),
                    values.get('motion_acceleration', 5))
        integers = (joint.id, joint.home, joint.direction, low, high, joint.feedback_low,
                    joint.feedback_high, joint.speed, joint.acceleration)
        if (any(type(value) is not int for value in integers)
                or not 0 <= joint.id <= 253 or joint.direction not in (-1, 1)
                or not all(0 <= tick < TICKS_PER_REVOLUTION
                           for tick in (low, high, joint.feedback_low, joint.feedback_high))
                or low == high or not in_range(joint.home, low, high)
                or offset(low, joint.feedback_low) + offset(high, low)
                > offset(joint.feedback_high, joint.feedback_low)
                or not math.isfinite(joint.home_deg)
                or not 1 <= joint.speed <= 3400 or not 1 <= joint.acceleration <= 254):
            raise ValueError(f'{name}: 유효한 보정값과 속도·가속도가 필요합니다')
        return joint

    def degrees(self, tick):
        delta = offset(tick, self.feedback_low) - offset(self.home, self.feedback_low)
        return self.home_deg + ticks_to_degrees(self.direction * delta)


class ArmTrial:
    def __init__(self, config_path):
        config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
        if config['calibrated'] is not True:
            raise ValueError('보정 완료된 ARM 설정이 필요합니다')
        self.joints = {joint.id: joint for joint in
                       (Joint.from_config(name, config['joints'][name]) for name in ARM_JOINTS)}
        if len(self.joints) != len(ARM_JOINTS):
            raise ValueError('ARM 6축의 서보 ID는 서로 달라야 합니다')
        self.port = config['port']
        self.baudrate = config['baudrate']
        self.timeout = config['timeout_ms'] / 1000
        self.lock = threading.RLock()
        self.bus = None
        self.armed = False
        self.release_required = False
        self.last_seen = 0.0
        self.goals = {}
        self.message = '보드를 연결하세요.'
        self.shutting_down = False

    def disable_torque(self):
        self.armed = False
        remaining = tuple(self.joints)
        for _ in range(2):
            failures = {}
            for servo_id in remaining:
                try:
                    self.bus.set_torque(servo_id, False)
                except (ServoError, OSError) as error:
                    failures[servo_id] = str(error)
            if not failures:
                break
            remaining = tuple(failures)
        self.release_required = bool(failures)
        self.goals.clear()
        if failures:
            details = ', '.join(f'ID {sid}: {error}' for sid, error in failures.items())
            self.message = f'토크 OFF 확인 실패 ({details})'
            print(self.message, flush=True)
            raise ServoError(self.message)
        self.message = '6축 토크 OFF 확인'
        print(self.message, flush=True)

    def close(self):
        try:
            if self.bus and self.release_required:
                self.disable_torque()
        finally:
            if self.bus:
                self.bus.close()
                self.bus = None

    def shutdown(self):
        self.shutting_down = True
        self.close()

    def watchdog(self):
        while True:
            time.sleep(0.25)
            with self.lock:
                if self.bus and self.release_required and time.monotonic() - self.last_seen > WATCHDOG_SECONDS:
                    try:
                        self.close()
                    except (ServoError, OSError):
                        # 해제 실패 축은 disable_torque에서 보고한다.
                        pass

    def write_goal(self, joint, target):
        self.bus.write_position(joint.id, target, joint.speed, joint.acceleration)
        profile = self.bus.read(joint.id, ADDR_ACCELERATION, 7)
        expected = (bytes((joint.acceleration,)) + target.to_bytes(2, 'little')
                    + b'\x00\x00' + joint.speed.to_bytes(2, 'little'))
        if profile != expected:
            raise ServoError(f'ID {joint.id}: 위치·속도·가속도 기록 확인 실패')

    def arm(self):
        if self.armed:
            return
        starts = {}
        for servo_id, joint in self.joints.items():
            if self.bus.read_u8(servo_id, ADDR_TORQUE_ENABLE) != 0:
                raise ServoError(f'ID {servo_id}: 시험 시작 전에 토크 OFF를 확인하세요')
            tick = self.bus.read_u16(servo_id, ADDR_PRESENT_POSITION)
            if not in_range(tick, joint.low, joint.high):
                raise ServoError(f'ID {servo_id}: 시작 위치 {tick}틱이 명령 범위 밖입니다')
            starts[servo_id] = tick
        for servo_id, joint in self.joints.items():
            self.write_goal(joint, starts[servo_id])
        for servo_id, joint in self.joints.items():
            tick = self.bus.read_u16(servo_id, ADDR_PRESENT_POSITION)
            drift = abs(offset(tick, joint.low) - offset(starts[servo_id], joint.low))
            if not in_range(tick, joint.low, joint.high) or drift > HOLD_DRIFT_TICKS:
                raise ServoError(f'ID {servo_id}: 토크 ON 전 위치가 {starts[servo_id]} → {tick}틱으로 바뀌었습니다')
            self.release_required = True
            self.bus.set_torque(servo_id, True)
        self.goals = starts
        self.armed = True
        self.message = '6축 토크 ON · 슬라이더를 놓으면 최종 목표가 한 번 전송됩니다.'

    def move(self, servo_id, target):
        if not self.armed:
            raise ValueError('시험 시작을 먼저 누르세요')
        if type(servo_id) is not int or servo_id not in self.joints or type(target) is not int:
            raise ValueError('유효한 축과 목표 틱을 지정하세요')
        joint = self.joints[servo_id]
        if not in_range(target, joint.low, joint.high):
            raise ValueError(f'ID {servo_id}: 목표가 보정 명령 범위 밖입니다')
        if self.goals[servo_id] == target:
            return
        current = self.bus.read_u16(servo_id, ADDR_PRESENT_POSITION)
        if not in_range(current, joint.feedback_low, joint.feedback_high):
            raise ServoError(f'ID {servo_id}: 현재 위치 {current}틱이 측정 범위 밖입니다')
        self.write_goal(joint, target)
        self.goals[servo_id] = target
        self.message = f'ID {servo_id} · {current} → {target}틱 · 위치 패킷 1회'
        print(f'{self.message} · 속도 {joint.speed} · 가속도 {joint.acceleration}', flush=True)

    def execute(self, action, data):
        with self.lock:
            if self.shutting_down:
                raise ValueError('시험 서버를 종료하는 중입니다')
            self.last_seen = time.monotonic()
            if action == 'connect':
                if not self.bus:
                    self.bus = STS3215Bus(self.port, self.baudrate, self.timeout)
                    self.message = '연결됨 · 각 축의 위치와 토크를 확인하세요.'
            elif action != 'status':
                if not self.bus:
                    raise ValueError('보드를 먼저 연결하세요')
                if action == 'arm':
                    if data.get('supported') is not True:
                        raise ValueError('팔 지지와 시험 경로를 확인하세요')
                    self.arm()
                elif action == 'move':
                    self.move(data.get('id'), data.get('tick'))
                elif action == 'finish':
                    self.disable_torque()
                else:
                    raise ValueError('지원하지 않는 명령입니다')
            return self.state()

    def state(self):
        rows = []
        for servo_id, joint in self.joints.items():
            row = {'id': servo_id, 'name': joint.name, 'min_tick': joint.low,
                   'span': offset(joint.high, joint.low), 'min_angle': joint.degrees(joint.low),
                   'direction': joint.direction, 'speed_setting': joint.speed,
                   'acceleration_setting': joint.acceleration}
            if self.bus:
                torque = self.bus.read_u8(servo_id, ADDR_TORQUE_ENABLE)
                feedback = self.bus.read(servo_id, ADDR_PRESENT_POSITION, 15)
                tick = u16_le(feedback[:2])
                valid = in_range(tick, joint.feedback_low, joint.feedback_high)
                if self.armed and (torque != 1 or not valid):
                    raise ServoError(f'ID {servo_id}: 토크 상태 변경 또는 측정 범위 이탈 ({tick}틱)')
                row.update(torque=torque, tick=tick, goal=self.goals.get(servo_id),
                           angle=joint.degrees(tick) if valid else None,
                           speed=ticks_to_degrees(joint.direction * signed_word(feedback[2:4])),
                           current_ma=abs(signed_word(feedback[13:15])) * 6.5,
                           moving=bool(feedback[10]))
            rows.append(row)
        total = sum(row['current_ma'] for row in rows) if self.bus else None
        return {'connected': self.bus is not None, 'armed': self.armed, 'joints': rows,
                'port': self.port, 'message': self.message, 'total_current_ma': total,
                'board_current_limit_ma': BOARD_CURRENT_LIMIT_MA}
