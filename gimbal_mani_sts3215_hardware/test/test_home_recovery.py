import copy
import io
from pathlib import Path
import sys
import unittest
from contextlib import redirect_stdout

import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'sts3215'))
from home_recovery import plan, recover
from single_servo_test import STS3215Bus, ServoError, checksum


class MockBus:
    def __init__(self, paths):
        self.positions = {p.servo_id: p.start % 4096 for p in paths}
        self.goals = dict(self.positions)
        self.torques = {p.servo_id: 0 for p in paths}
        self.fail_goal = False
        self.fail_motion = False

    def set_torque(self, sid, enabled):
        self.torques[sid] = int(enabled)

    def write_position(self, sid, tick, speed, acceleration):
        if not self.fail_goal:
            self.goals[sid] = tick
            self.positions[sid] = tick

    def read_u16(self, sid, address):
        if address == 42:
            return self.goals[sid]
        if self.fail_motion and any(self.torques.values()):
            raise ServoError('모의 통신 실패')
        return self.positions[sid]

    def read_u8(self, sid, address):
        return self.torques[sid]


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((Path(__file__).resolve().parents[1] /
                                    'config' / 'sts3215_arm.yaml').read_text())
        self.positions = {n: c['home_tick'] for n, c in self.config['joints'].items()}

    def test_outside_elbow_only_extends_start_home_corridor(self):
        self.positions['Elbow'] = 2116
        paths = plan(self.config, self.positions)
        p = paths[2]
        self.assertEqual((p.start, p.home), (2116, 2097))
        self.assertEqual(p.target(0.5), 2106)
        self.assertEqual(self.config['joints']['Elbow']['max_tick'], 2107)

    def test_zero_crossing_needs_separate_confirmation(self):
        self.positions['Shoulder_Pitch'] = 4022
        with self.assertRaises(ValueError):
            plan(self.config, self.positions)
        p = plan(self.config, self.positions, True)[1]
        self.assertEqual((p.start, p.home), (-74, 61))

    def test_elbow_tolerance_does_not_expand_command_limit(self):
        p = plan(self.config, self.positions)[2]
        self.assertTrue(p.reached(2110))
        self.assertTrue(p.reached(2112))
        self.assertFalse(p.reached(2113))
        self.assertEqual(self.config['joints']['Elbow']['max_tick'], 2107)

    def test_stationary_elbow_error_completes_and_turns_off(self):
        self.positions['Elbow'] = 2122
        paths = plan(self.config, self.positions)
        class StationaryBus(MockBus):
            def write_position(self, sid, tick, speed, acceleration):
                super().write_position(sid, tick, speed, acceleration)
                if sid == 3:
                    self.positions[sid] = max(tick, 2110)
        bus = StationaryBus(paths)
        clock = [0.0]
        def pause(seconds):
            clock[0] += 0.5
        with redirect_stdout(io.StringIO()):
            recover(bus, paths, 20, lambda: clock[0], pause)
        self.assertEqual(bus.positions[3], 2110)
        self.assertTrue(all(v == 0 for v in bus.torques.values()))

    def test_home_and_id_must_remain_valid(self):
        bad = copy.deepcopy(self.config)
        bad['joints']['Elbow']['home_tick'] = 3000
        with self.assertRaises(ValueError):
            plan(bad, self.positions)
        bad = copy.deepcopy(self.config)
        bad['joints']['Gripper']['id'] = 1
        with self.assertRaises(ValueError):
            plan(bad, self.positions)

    def test_gripper_hard_lower_bound_is_not_relaxed(self):
        self.positions['Gripper'] = 3999
        with self.assertRaises(ValueError):
            plan(self.config, self.positions, True)

    def test_complete_recovery_turns_all_torque_off(self):
        self.positions['Elbow'] = 2116
        paths = plan(self.config, self.positions)
        bus = MockBus(paths)
        clock = [0.0]
        def pause(seconds):
            clock[0] += 0.5
        with redirect_stdout(io.StringIO()):
            recover(bus, paths, 20, lambda: clock[0], pause)
        self.assertTrue(all(v == 0 for v in bus.torques.values()))
        self.assertEqual(bus.positions[3], 2097)

    def test_goal_failure_cannot_enable_torque(self):
        self.positions['Elbow'] = 2116
        paths = plan(self.config, self.positions)
        bus = MockBus(paths)
        bus.fail_goal = True
        # 목표 읽기 불일치를 강제로 만들어 활성화를 막는다.
        bus.goals[3] = 0
        with self.assertRaises(ServoError):
            recover(bus, paths, 20)
        self.assertTrue(all(v == 0 for v in bus.torques.values()))

    def test_communication_failure_turns_all_torque_off(self):
        paths = plan(self.config, self.positions)
        bus = MockBus(paths)
        bus.fail_motion = True
        with self.assertRaises(ServoError):
            recover(bus, paths, 20)
        self.assertTrue(all(v == 0 for v in bus.torques.values()))

    def test_python_parser_skips_foreign_packet_and_ack(self):
        def packet(sid, data, error=0):
            body = bytes([sid, len(data) + 2, error]) + data
            return b'\xff\xff' + body + bytes([checksum(body)])
        class Serial:
            def __init__(self, data):
                self.data = data
            def read(self, size):
                result, self.data = self.data[:size], self.data[size:]
                return result
        bus = STS3215Bus.__new__(STS3215Bus)
        bus._timeout = 0.1
        bus._serial = Serial(packet(6, b'\x00\x08') + packet(5, b'') + packet(5, b'\x17\x00'))
        self.assertEqual(bus._read_status(5, 2).parameters, b'\x17\x00')
        bus._serial = Serial(packet(5, b'', 32))
        with self.assertRaises(ServoError):
            bus._read_status(5, 2)


if __name__ == '__main__':
    unittest.main()
