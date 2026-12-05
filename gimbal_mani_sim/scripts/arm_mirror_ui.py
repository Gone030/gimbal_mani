#!/usr/bin/env python3
"""브라우저에서 실기체와 Gazebo의 ARM을 함께 제어한다."""

from concurrent.futures import Future, TimeoutError
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
from queue import Empty as QueueEmpty, Full, Queue
from threading import Thread
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_feedback import ARM_JOINTS, TICK_RAD, read_joint_sample
from arm_rotation_profile import NANOSECONDS_PER_SECOND, distance_profile


STATE_MAX_AGE = 0.5
BOARD_CURRENT_LIMIT_MA = 5_000  # Waveshare Bus Servo Adapter (A)의 보드 전체 한도.
MOTION_TICKS_PER_SECOND = 64.0
SETTLE_SECONDS = 0.5
START_RANGE_EPSILON = 1e-9
SLIDER_LIMIT_MARGIN = 1e-6
ROTATION_TRIAL_START_TICK = 2063
ROTATION_TRIAL_END_TICK = 1892  # HOME에서 같은 방향으로 약 15도(171틱) 이동한다.


@dataclass
class Motion:
    goal: tuple[float, ...]
    ends_at: float
    is_home: bool
    settled_since: float | None = None


class ArmMirrorUI(Node):
    def __init__(self):
        super().__init__('arm_mirror_ui')
        self.port = self.declare_parameter('port', 8765).value
        if not 1 <= self.port <= 65535:
            raise ValueError('UI 포트는 1~65535 범위여야 합니다.')
        self.calibrated = self.declare_parameter('calibrated', False).value
        self.servo_ids = self.read_array('servo_ids', Parameter.Type.INTEGER_ARRAY)
        self.home = self.read_array('home_positions', Parameter.Type.DOUBLE_ARRAY)
        self.rotation_home_tick = self.declare_parameter('rotation_home_tick', -1).value
        self.rotation_direction = self.declare_parameter('rotation_direction', 0).value
        self.declare_parameter('rotation_trial_seconds', 2.0, ParameterDescriptor(
            description='숄더 로테이션 시험 궤적 시간(초)',
            floating_point_range=[FloatingPointRange(from_value=0.5, to_value=2.0)],
        ))
        self.declare_parameter('rotation_trial_mode', 'fixed', ParameterDescriptor(
            description='숄더 로테이션 시험 모드(fixed 또는 distance)',
        ))
        self.declare_parameter('rotation_trial_max_speed_ticks_s', 140.0)
        self.declare_parameter('rotation_trial_max_acceleration_ticks_s2', 700.0)
        self.declare_parameter('slider_max_speeds_ticks_s', [140.0, 64.0, 64.0, 64.0, 64.0, 64.0])
        self.declare_parameter(
            'slider_max_accelerations_ticks_s2', [700.0, 320.0, 320.0, 320.0, 320.0, 320.0],
        )
        self.minimums = self.read_array('joint_min_positions', Parameter.Type.DOUBLE_ARRAY)
        self.maximums = self.read_array('joint_max_positions', Parameter.Type.DOUBLE_ARRAY)
        self.real_minimums = self.read_array('real_min_positions', Parameter.Type.DOUBLE_ARRAY)
        self.real_maximums = self.read_array('real_max_positions', Parameter.Type.DOUBLE_ARRAY)
        self.home_recovery_minimums = self.read_array(
            'home_recovery_min_positions', list(self.real_minimums),
        )
        self.home_recovery_maximums = self.read_array(
            'home_recovery_max_positions', list(self.real_maximums),
        )
        tolerance_ticks = self.read_array('home_tolerance_ticks', Parameter.Type.INTEGER_ARRAY)
        if not all(1 <= ticks <= 60 for ticks in tolerance_ticks):
            raise ValueError('HOME 허용오차는 관절마다 1~60틱이어야 합니다.')
        self.tolerances = tuple(ticks * TICK_RAD for ticks in tolerance_ticks)

        self.sim = self.real = None
        self.torque = {}
        self.servo_current = {}
        self.hardware_at = self.heartbeat_at = self.output_at = -math.inf
        self.output_enabled = False
        self.commands = Queue(maxsize=4)
        self.snapshot = {}
        self.home_attempt = None
        self.motion = None
        self.aligned = False
        self.goal = None
        self.note = 'HOME으로 이동해 양쪽의 시작 자세를 맞추세요.'

        self.trajectory = self.create_publisher(JointTrajectory, '/joint_trajectory_in/arm', 10)
        self.home_request = self.create_publisher(Empty, '/arm/home', 10)
        self.enable = self.create_client(SetBool, '/real/arm/set_enabled')
        self.controller_clients = [
            self.create_client(ListControllers, f'{side}/controller_manager/list_controllers')
            for side in ('', '/real')
        ]
        self.controller_queries = {}
        self.controllers_active_at = {}
        self.next_controller_poll = 0.0

        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/real/arm/hardware_ready', self.on_hardware, status_qos)
        self.create_subscription(Bool, '/real/arm/output_enabled', self.on_output, status_qos)
        self.create_subscription(Empty, '/real/arm/heartbeat', self.on_heartbeat, 10)
        self.create_subscription(Empty, '/arm/home', self.on_home, 10)
        self.create_subscription(JointState, '/joint_states', self.on_sim, qos_profile_sensor_data)
        self.create_subscription(JointState, '/real/joint_states', self.on_real, qos_profile_sensor_data)
        self.create_subscription(
            String, '/real/arm/servo_ticks', self.on_servo_ticks, qos_profile_sensor_data,
        )
        self.create_service(Trigger, '~/rotation_trial', self.on_rotation_trial)
        self.create_timer(0.05, self.update)

    def read_array(self, name, parameter_type):
        values = tuple(self.declare_parameter(name, parameter_type).value)
        if len(values) != len(ARM_JOINTS) or not all(math.isfinite(value) for value in values):
            raise ValueError(f'{name}에 유효한 ARM 6축 값이 필요합니다.')
        return values

    def on_hardware(self, message):
        self.hardware_at = time.monotonic() if message.data else -math.inf

    def on_output(self, message):
        self.output_at = time.monotonic()
        self.output_enabled = message.data
        if not message.data and (self.motion or self.aligned):
            self.require_home('실기체 명령이 차단됐습니다. HOME부터 다시 시작하세요.')

    def on_heartbeat(self, _message):
        self.heartbeat_at = time.monotonic()

    def on_sim(self, message):
        self.sim = read_joint_sample(message)

    def on_real(self, message):
        self.real = read_joint_sample(message)

    def on_servo_ticks(self, message):
        now = time.monotonic()
        torque_samples = {}
        current_samples = {}
        for line in message.data.splitlines()[1:]:
            parts = line.split()
            if len(parts) < 3 or parts[0] != 'ID' or parts[2] not in ARM_JOINTS:
                continue
            fields = dict(part.split('=', 1) for part in parts[3:] if '=' in part)
            value = fields.get('torque')
            age_ms = fields.get('last_register_sample_age_ms', '0')
            if value in ('ON', 'OFF') and age_ms.isdecimal():
                torque_samples[parts[2]] = (value, now - int(age_ms) / 1000.0)
            drive_age_ms = fields.get('drive_sample_age_ms', '')
            if drive_age_ms.isdecimal():
                try:
                    current_ma = float(fields.get('current_ma', 'nan'))
                except ValueError:
                    continue
                if math.isfinite(current_ma):
                    current_samples[parts[2]] = (abs(current_ma), now - int(drive_age_ms) / 1000.0)
        self.torque = torque_samples
        self.servo_current = current_samples

    def torque_status(self, name, now):
        value, received_at = self.torque.get(name, (None, -math.inf))
        return value if now - received_at <= STATE_MAX_AGE else None

    def poll_controllers(self, now):
        for client, (future, sent_at) in tuple(self.controller_queries.items()):
            if not future.done() and now - sent_at < 1.0:
                continue
            del self.controller_queries[client]
            if not future.done():
                client.remove_pending_request(future)
                self.controllers_active_at.pop(client, None)
                continue
            response = future.result() if future.exception() is None else None
            if response and any(c.name == 'arm_controller' and c.state == 'active'
                                for c in response.controller):
                self.controllers_active_at[client] = now
            else:
                self.controllers_active_at.pop(client, None)
        if now >= self.next_controller_poll:
            self.next_controller_poll = now + 1.0
            for client in self.controller_clients:
                if client not in self.controller_queries and client.service_is_ready():
                    self.controller_queries[client] = (client.call_async(ListControllers.Request()), now)

    @staticmethod
    def fresh(sample, now):
        return sample is not None and now - sample.received_at <= STATE_MAX_AGE

    def readiness_problem(self, now):
        if not self.calibrated:
            return '실기체 보정이 확인되지 않았습니다.'
        if not self.fresh(self.sim, now):
            return 'Gazebo 관절 상태를 기다리는 중입니다.'
        if not self.fresh(self.real, now) or now - self.hardware_at > STATE_MAX_AGE:
            return '실기체 관절 상태와 하드웨어 준비를 기다리는 중입니다.'
        if now - min(self.heartbeat_at, self.output_at) > STATE_MAX_AGE:
            return '라우터 heartbeat와 실기체 게이트웨이 상태를 기다리는 중입니다.'
        if any(now - self.controllers_active_at.get(client, -math.inf) > 2.0
               for client in self.controller_clients):
            return '양쪽 ARM 컨트롤러가 활성화될 때까지 기다리는 중입니다.'
        if self.trajectory.get_subscription_count() == 0 or not self.enable.service_is_ready():
            return '명령 라우터와 실기체 출력 서비스를 기다리는 중입니다.'
        if any(self.torque_status(name, now) == 'OFF' for name in ARM_JOINTS):
            return '실기체에서 토크가 꺼진 서보가 확인됐습니다.'
        return None

    def home_problem(self, now):
        if self.home_attempt or self.motion:
            return '현재 궤적이 끝난 뒤 HOME을 요청하세요.'
        problem = self.readiness_problem(now)
        if problem:
            return problem
        problem = self.real_start_problem(for_home=True)
        if problem:
            return problem
        for index, name in enumerate(ARM_JOINTS):
            real, sim, home = self.real.positions[index], self.sim.positions[index], self.home[index]
            if max(abs(real - home), abs(sim - home)) > math.pi:
                return f'{name} HOME 이동량이 180°를 넘습니다.'
        return None

    def real_start_problem(self, *, for_home=False):
        minimums = self.home_recovery_minimums if for_home else self.real_minimums
        maximums = self.home_recovery_maximums if for_home else self.real_maximums
        for name, position, low, high in zip(ARM_JOINTS, self.real.positions, minimums, maximums):
            if not low - START_RANGE_EPSILON <= position <= high + START_RANGE_EPSILON:
                return f'{name} 실기체 시작 각도가 보정 명령 범위 밖입니다.'
        return None

    def on_home(self, _message):
        now = time.monotonic()
        problem = self.home_problem(now)
        if problem:
            self.note = problem
            return
        self.aligned = False
        self.home_attempt = (self.enable.call_async(SetBool.Request(data=True)), now + 2.0)
        self.note = '실기체 명령 출력을 활성화하는 중입니다.'

    def start_motion(self, goal, now, *, is_home):
        distance = max(abs(target - position) for sample in (self.real, self.sim)
                       for target, position in zip(goal, sample.positions))
        duration = max(4 if is_home else 1, math.ceil(distance / TICK_RAD / MOTION_TICKS_PER_SECOND))
        start = None
        if is_home and any(not low <= position <= high for position, low, high in
                           zip(self.real.positions, self.real_minimums, self.real_maximums)):
            # 측정 여유 구간에서 복귀할 때는 첫 점부터 양쪽 명령 범위 안에 둔다.
            start = tuple(min(max(position, low), high) for position, low, high in
                          zip(self.real.positions, self.minimums, self.maximums))
        # 평소에는 양쪽 제어기가 각자의 현재 자세를 시작점으로 잡는다.
        self.publish_motion(goal, now, duration, is_home=is_home, start=start)

    def publish_motion(self, goal, now, duration, *, is_home, start=None):
        points = []
        if start is not None:
            points.append(JointTrajectoryPoint(positions=list(start)))
        # 소수 초를 정수 나노초로 변환해 궤적 시간에 보존한다.
        seconds, nanoseconds = divmod(round(duration * 1_000_000_000), 1_000_000_000)
        points.append(JointTrajectoryPoint(
            positions=list(goal),
            time_from_start=Duration(sec=seconds, nanosec=nanoseconds)))
        self.publish_points(points, goal, now, duration, is_home=is_home)

    def publish_points(self, points, goal, now, duration, *, is_home):
        self.trajectory.publish(JointTrajectory(
            joint_names=list(ARM_JOINTS), points=points,
        ))
        self.goal = goal
        self.motion = Motion(goal, now + duration, is_home)
        self.note = f'{"HOME" if is_home else "관절 목표"} 이동 중 · {duration}초 궤적'

    def require_home(self, note):
        self.motion = None
        self.aligned = False
        self.note = note

    def at_goal(self, goal):
        for index, (target, tolerance) in enumerate(zip(goal, self.tolerances)):
            real, sim = self.real.positions[index], self.sim.positions[index]
            if max(abs(real - target), abs(sim - target), abs(real - sim)) > tolerance:
                return False
        return True

    def update_home_attempt(self, now):
        future, deadline = self.home_attempt
        if now >= deadline:
            if not future.done():
                self.enable.remove_pending_request(future)
            self.home_attempt = None
            self.note = '실기체 명령 출력 상태를 확인하지 못했습니다. HOME을 다시 요청하세요.'
            return
        if not future.done():
            return
        response = future.result() if future.exception() is None else None
        if not response or not response.success:
            self.home_attempt = None
            self.note = response.message if response else '실기체 출력 활성화에 실패했습니다.'
        elif self.output_enabled and now - self.output_at <= STATE_MAX_AGE:
            self.home_attempt = None
            problem = self.home_problem(now)
            if problem:
                self.note = problem
            else:
                self.start_motion(self.home, now, is_home=True)

    def update_motion(self, now, problem):
        if problem or not self.output_enabled:
            self.require_home(problem or '실기체 명령이 차단됐습니다. HOME부터 다시 시작하세요.')
            return
        if not self.motion:
            if not self.at_goal(self.goal):
                self.require_home('현재 자세가 허용오차를 벗어났습니다. HOME을 다시 요청하세요.')
            return

        motion = self.motion
        if now < motion.ends_at:
            return
        # 실기체 속도는 tick 차분으로 계산해 1틱 오차에도 튄다. 도달은 위치를 연속 확인한다.
        if self.at_goal(motion.goal):
            if motion.settled_since is None:
                motion.settled_since = now
            elif now - motion.settled_since >= SETTLE_SECONDS:
                self.motion = None
                self.aligned = True
                self.note = '양쪽 HOME 도달 · 슬라이더 조작 가능' if motion.is_home else '양쪽 목표 도달'
        else:
            motion.settled_since = None
        if self.motion and now > motion.ends_at + 4.0:
            self.require_home('양쪽 도달을 확인하지 못했습니다. 자세와 오차를 확인한 뒤 HOME을 다시 요청하세요.')

    def motion_problem(self, now):
        problem = self.readiness_problem(now)
        if problem:
            return problem
        if not self.aligned or self.motion or self.home_attempt or not self.output_enabled:
            return '양쪽 자세가 맞춰진 뒤에 조작할 수 있습니다.'
        problem = self.real_start_problem()
        if problem:
            return problem
        if not self.at_goal(self.goal):
            return '현재 위치가 허용오차를 벗어났습니다. HOME을 다시 요청하세요.'
        return None

    def on_rotation_trial(self, _request, response):
        now = time.monotonic()
        problem = self.motion_problem(now)
        if problem or self.goal != self.home:
            response.message = problem or '양쪽을 HOME으로 복귀시킨 뒤 시험을 실행하세요.'
            return response

        index = ARM_JOINTS.index('Shoulder_Rotation')
        if (self.servo_ids[index] != 1 or self.rotation_home_tick != ROTATION_TRIAL_START_TICK
                or self.rotation_direction != -1):
            response.message = '숄더 로테이션 시험은 ID 1, HOME 2063틱, 방향 -1 보정에서만 실행됩니다.'
            return response
        target = self.home[index] + self.rotation_direction * (
            ROTATION_TRIAL_END_TICK - ROTATION_TRIAL_START_TICK) * TICK_RAD
        if not self.minimums[index] <= target <= self.maximums[index]:
            response.message = '숄더 로테이션 시험 목표가 공통 명령 범위 밖입니다.'
            return response

        goal = list(self.home)
        goal[index] = target
        goal = tuple(goal)
        mode = self.get_parameter('rotation_trial_mode').value
        if mode == 'distance':
            return self.start_rotation_distance_trial(index, goal, now, response)
        if mode != 'fixed':
            response.message = '숄더 로테이션 시험 모드는 fixed 또는 distance여야 합니다.'
            return response
        duration = self.get_parameter('rotation_trial_seconds').value
        if not 0.5 <= duration <= 2.0:
            response.message = '숄더 로테이션 시험 시간은 0.5~2.0초여야 합니다.'
            return response
        self.publish_motion(goal, now, duration, is_home=False, start=self.home)
        self.note = (f'ID 1 시험 궤적 발행 · {ROTATION_TRIAL_START_TICK} → '
                     f'{ROTATION_TRIAL_END_TICK}틱 · {duration}초')
        response.success = True
        response.message = self.note
        return response

    def start_rotation_distance_trial(self, index, goal, now, response):
        speed = self.get_parameter('rotation_trial_max_speed_ticks_s').value
        acceleration = self.get_parameter('rotation_trial_max_acceleration_ticks_s2').value
        try:
            points, duration = self.joint_distance_points(index, goal, speed, acceleration)
        except ValueError as error:
            response.message = str(error)
            return response
        if duration == 0.0:
            response.success = True
            response.message = '숄더 로테이션이 이미 목표 위치에 있습니다.'
            return response

        self.publish_points(points, goal, now, duration, is_home=False)
        distance_ticks = abs(goal[index] - points[0].positions[index]) / TICK_RAD
        self.note = (f'ID 1 거리 기반 궤적 발행 · 목표 {ROTATION_TRIAL_END_TICK}틱 '
                     f'· 이동 {distance_ticks:.1f}틱 · {duration:.3f}초')
        response.success = True
        response.message = self.note
        return response

    def joint_distance_points(self, index, goal, speed, acceleration, *, start_margin=0.0):
        measured = self.real.positions[index]
        low, high = self.minimums[index], self.maximums[index]
        if not low - start_margin <= measured <= high + start_margin:
            raise ValueError(f'{ARM_JOINTS[index]} 실기체 시작 위치가 공통 명령 범위 밖입니다.')
        start = min(max(measured, low), high)
        profile = distance_profile(start, goal[index], speed * TICK_RAD, acceleration * TICK_RAD)
        points = []
        for point in profile:
            positions = list(goal)
            positions[index] = point.position
            velocities = [0.0] * len(ARM_JOINTS)
            velocities[index] = point.velocity
            seconds, nanoseconds = divmod(point.time_ns, NANOSECONDS_PER_SECOND)
            points.append(JointTrajectoryPoint(
                positions=positions, velocities=velocities,
                time_from_start=Duration(sec=seconds, nanosec=nanoseconds),
            ))
        return points, profile[-1].time_ns / NANOSECONDS_PER_SECOND

    def handle_command(self, path, payload, now):
        if path == '/api/home':
            problem = self.home_problem(now)
            if problem:
                return 409, {'message': problem}
            self.home_request.publish(Empty())
            return 202, {'message': 'HOME을 요청했습니다.'}

        fraction = payload.get('fraction')
        joint = payload.get('joint')
        if (joint not in ARM_JOINTS or type(fraction) not in (int, float)
                or not 0 <= fraction <= 1):
            return 400, {'message': '슬라이더 요청이 올바르지 않습니다.'}
        problem = self.motion_problem(now)
        if problem:
            return 409, {'message': problem}

        index = ARM_JOINTS.index(joint)
        low, high = self.slider_bounds(index)
        position = low + fraction * (high - low)
        goal = list(self.goal)
        if math.isclose(position, goal[index], abs_tol=1e-9):
            return 200, {'message': '현재 목표를 유지합니다.'}
        goal[index] = position
        goal = tuple(goal)
        speeds = self.get_parameter('slider_max_speeds_ticks_s').value
        accelerations = self.get_parameter('slider_max_accelerations_ticks_s2').value
        if len(speeds) != len(ARM_JOINTS) or len(accelerations) != len(ARM_JOINTS):
            return 409, {'message': '슬라이더 속도와 가속도 한계는 각각 6개여야 합니다.'}
        try:
            # 실기체 보정 범위와 양쪽 정렬을 확인했으므로 첫 점을 공통 범위 안에 둔다.
            points, duration = self.joint_distance_points(
                index, goal, speeds[index], accelerations[index], start_margin=self.tolerances[index],
            )
        except ValueError as error:
            return 409, {'message': str(error)}
        self.publish_points(points, goal, now, duration, is_home=False)
        return 202, {'message': self.note}

    def slider_bounds(self, index):
        low, high = self.minimums[index], self.maximums[index]
        # tick 환산 과정에서 부동소수점 반올림으로 명령 경계를 넘지 않게 한다.
        margin = min(SLIDER_LIMIT_MARGIN, (high - low) / 2)
        return low + margin, high - margin

    def update(self):
        now = time.monotonic()
        self.poll_controllers(now)
        if self.home_attempt:
            self.update_home_attempt(now)
        problem = self.readiness_problem(now)
        if self.motion or self.aligned:
            self.update_motion(now, problem)
        try:
            path, payload, reply = self.commands.get_nowait()
        except QueueEmpty:
            pass
        else:
            if reply.set_running_or_notify_cancel():
                reply.set_result(self.handle_command(path, payload, now))
        self.snapshot = self.make_snapshot(now, problem)

    def make_snapshot(self, now, problem):
        real = self.real if self.fresh(self.real, now) else None
        sim = self.sim if self.fresh(self.sim, now) else None
        currents = [value for value, sampled_at in self.servo_current.values()
                    if now - sampled_at <= STATE_MAX_AGE]
        total_current_ma = sum(currents) if len(currents) == len(ARM_JOINTS) else None
        joints = []
        for index, name in enumerate(ARM_JOINTS):
            row = {'name': name, 'id': self.servo_ids[index], 'torque': self.torque_status(name, now)}
            for prefix, sample in (('real', real), ('sim', sim)):
                velocity = sample.velocities[index] if sample else None
                row[f'{prefix}_angle'] = math.degrees(sample.positions[index]) if sample else None
                row[f'{prefix}_speed'] = math.degrees(velocity) if velocity is not None else None
            low, high = self.slider_bounds(index)
            row.update(low=math.degrees(low), high=math.degrees(high),
                       home=math.degrees(self.home[index]),
                       goal=math.degrees(self.goal[index]) if self.goal else None,
                       tolerance=math.degrees(self.tolerances[index]))
            joints.append(row)
        busy = self.motion is not None or self.home_attempt is not None
        home_problem = self.home_problem(now) if not busy else None
        return {'joints': joints, 'real_connected': real is not None, 'sim_connected': sim is not None,
                'total_current_ma': total_current_ma, 'board_current_limit_ma': BOARD_CURRENT_LIMIT_MA,
                'output_enabled': self.output_enabled if now - self.output_at <= STATE_MAX_AGE else None,
                'can_home': not busy and home_problem is None,
                'can_jog': not busy and self.aligned and home_problem is None and self.output_enabled,
                'message': problem or home_problem or self.note}


def serve_ui(node, page):
    origin = f'http://127.0.0.1:{node.port}'

    class Handler(BaseHTTPRequestHandler):
        def send_body(self, status, kind, data):
            self.send_response(status)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def send_json(self, status, data):
            self.send_body(status, 'application/json; charset=utf-8', json.dumps(data).encode())

        def do_GET(self):
            if self.path == '/':
                self.send_body(200, 'text/html; charset=utf-8', page)
            elif self.path == '/api/state':
                self.send_json(200, node.snapshot)
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path not in ('/api/home', '/api/jog'):
                self.send_error(404)
                return
            if (self.headers.get('Origin') != origin
                    or self.headers.get_content_type() != 'application/json'):
                self.send_error(403)
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 1 <= length <= 1024:
                    raise ValueError('요청 길이 오류')
                payload = json.loads(self.rfile.read(length))
                if not isinstance(payload, dict):
                    raise ValueError('요청 형식 오류')
            except ValueError:
                self.send_json(400, {'message': '요청 형식이 올바르지 않습니다.'})
                return
            reply = Future()
            try:
                node.commands.put_nowait((self.path, payload, reply))
                status, result = reply.result(timeout=1.0)
            except Full:
                status, result = 503, {'message': '다른 명령을 처리 중입니다.'}
            except TimeoutError:
                reply.cancel()
                status, result = 503, {'message': 'ROS 제어 노드가 응답하지 않습니다.'}
            self.send_json(status, result)

        def log_message(self, _format, *_args):
            pass

    return ThreadingHTTPServer(('127.0.0.1', node.port), Handler)


def main():
    page = (Path(get_package_share_directory('gimbal_mani_sim')) / 'ui' / 'arm_mirror.html').read_bytes()
    rclpy.init()
    node = ArmMirrorUI()
    try:
        with serve_ui(node, page) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            node.get_logger().info(f'ARM 미러 UI http://127.0.0.1:{node.port}')
            try:
                rclpy.spin(node)
            finally:
                server.shutdown()
                thread.join()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
