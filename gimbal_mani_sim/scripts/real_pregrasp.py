#!/usr/bin/env python3
"""Gazebo의 단계 목표를 실기체 관절 상태에 맞춰 실행한다."""

from math import degrees, isfinite, pi, radians
from pathlib import Path
from time import monotonic, time_ns

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_feedback import ARM_JOINTS, TICK_RAD, read_joint_sample
from gimbal_mani_interfaces.msg import ArmPreGraspStage


COMMAND_TOPIC = '/real/arm/trajectory_cmd'
COMMAND_ACTION = '/real/arm/follow_joint_trajectory'
FRESH_SEC = 0.5
START_TOL_RAD = radians(5.0)
REACH_TOL_RAD = radians(2.0)
DEFAULT_MOTION_SPEED = 80
HOME_MIN_SEC = 4.0
SETTLING_MARGIN_SEC = 4.0
GATEWAY_ENABLE_TIMEOUT_SEC = 3.0
GRIPPER_MIN_SEC = 0.8
FINAL_APPROACH_MIN_SEC = 0.25


def load_calibration(path):
    with Path(path).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if config.get('calibrated') is not True:
        raise ValueError('실기체 보정 파일이 calibrated 상태가 아님.')
    homes, limits, speeds, wrap_boundaries = [], [], [], []
    for name in ARM_JOINTS:
        joint = config['joints'][name]
        low, high, home = (joint[k] for k in ('min_tick', 'max_tick', 'home_tick'))
        angle, direction = joint['ros_home'], joint['direction']
        speed = joint.get('motion_speed', DEFAULT_MOTION_SPEED)
        if (any(type(tick) is not int or not 0 <= tick <= 4095 for tick in (low, high, home)) or
                not isfinite(angle) or direction not in (-1, 1) or type(speed) is not int or not 1 <= speed <= 3400):
            raise ValueError(f'{name}: 보정 범위 또는 HOME이 유효하지 않음.')
        wraps = low > high
        if wraps:
            high += 4096
            if home < low:
                home += 4096
        if not low <= home <= high:
            raise ValueError(f'{name}: HOME이 명령 범위 밖임.')
        endpoints = [angle + direction * (tick - home) * TICK_RAD for tick in (low, high)]
        homes.append(angle)
        limits.append((min(endpoints), max(endpoints)))
        speeds.append(speed)
        wrap_boundaries.append(angle + direction * (4095.5 - home) * TICK_RAD if wraps else None)
    return homes, limits, speeds, wrap_boundaries


class RealPreGrasp(Node):
    def __init__(self):
        super().__init__('real_pregrasp')
        calibration = self.declare_parameter('calibration', '').value
        self.home, self.limits, self.speeds, self.wrap_boundaries = load_calibration(calibration)
        self.rotate_sec = self.declare_parameter('rotation_seconds', 1.5).value
        self.approach_sec = self.declare_parameter('pregrasp_seconds', 2.0).value
        self.timeout_sec = self.declare_parameter('stage_timeout_seconds', 8.0).value
        durations = (self.rotate_sec, self.approach_sec, self.timeout_sec)
        if not all(isfinite(value) and value > 0 for value in durations):
            raise ValueError('실기체 단계 시간은 양수여야 함.')

        self.feedback = None
        self.enabled = False
        self.enabled_at = 0.0
        self.run_id = 0
        self.last_run_id = 0
        self.state = 'idle'
        self.detail = ''
        self.goal = None
        self.pregrasp_goal = None
        self.gripper_hold = None
        self.goal_end = 0.0
        self.deadline = 0.0
        self.home_enable_request_at = 0.0
        self.home_enable_future = None
        self.final_goal = None
        self.gripper_open_goal = None
        self.motion_request = None
        self.motion_result = None
        self.motion_completed = False
        self.trace_subscription = None
        self.last_pitch_trace = ''

        self.trajectory = ActionClient(self, FollowJointTrajectory, COMMAND_ACTION)
        self.heartbeat = self.create_publisher(Empty, '/real/arm/heartbeat', 10)
        self.ready = self.create_publisher(Bool, '/real/arm/pregrasp_ready', 10)
        self.status = self.create_publisher(String, '/real/arm/pregrasp_status', 10)
        self.grasp_stage_ready = self.create_publisher(ArmPreGraspStage, '/real/arm/grasp_stage_ready', 10)
        self.gateway = self.create_client(SetBool, '/real/arm/set_enabled')
        self.create_subscription(JointState, '/real/joint_states', self.receive_feedback, qos_profile_sensor_data)
        self.create_subscription(Bool, '/real/arm/output_enabled', self.receive_enabled,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(ArmPreGraspStage, '/arm/demo/pregrasp_stage', self.receive_stage, 10)
        self.create_timer(0.1, self.tick)

    def receive_feedback(self, message):
        self.feedback = read_joint_sample(message)

    def receive_enabled(self, message):
        self.enabled = message.data
        self.enabled_at = monotonic()

    def limit_error(self, positions):
        if len(positions) != len(ARM_JOINTS):
            return '6축 목표가 필요함.'
        for name, value, (lo, hi) in zip(ARM_JOINTS, positions, self.limits):
            if not isfinite(value) or not lo <= value <= hi:
                return f'{name} 명령 {value:.3f} rad가 [{lo:.3f}, {hi:.3f}] 밖.'
        return ''

    def connection_error(self, now, *, require_enabled=True):
        if self.count_publishers(COMMAND_TOPIC) != 0:
            return '실기체 궤적 토픽에 다른 명령 발행자가 연결돼 있습니다.'
        if not self.trajectory.server_is_ready():
            return '실기체 게이트웨이 액션 연결을 확인하세요.'
        if self.feedback is None or now - self.feedback.received_at > FRESH_SEC:
            return '실기체 관절 상태를 기다리는 중.'
        if require_enabled and (not self.enabled or now - self.enabled_at > FRESH_SEC):
            return '실기체 명령 출력 활성화를 기다리는 중.'
        return ''

    def readiness_error(self, now):
        error = self.connection_error(now)
        if error:
            return error
        positions = self.feedback.positions
        error = self.limit_error(positions)
        if error:
            return error
        for name, position, home in zip(ARM_JOINTS[1:5], positions[1:5], self.home[1:5]):
            if abs(position - home) > START_TOL_RAD:
                return f'{name}을 실기체 HOME 5° 이내로.'
        return ''

    def receive_stage(self, message):
        stamp = message.header.stamp
        age_ns = time_ns() - (stamp.sec * 1_000_000_000 + stamp.nanosec)
        if not 0 <= age_ns <= 2_000_000_000 or message.run_id == 0:
            return
        if message.stage == ArmPreGraspStage.HOME:
            if message.run_id > self.last_run_id and self.state not in ('home', 'home_enabling'):
                self.request_home(message.run_id)
            return
        if message.stage == ArmPreGraspStage.CANCEL:
            if message.run_id == self.run_id or (self.state == 'fault' and message.run_id == self.last_run_id):
                self.stop('실기체 접근을 취소했습니다.', 'idle')
            return
        valid_shape = tuple(message.joint_names) == ARM_JOINTS and len(message.joint_positions) == len(ARM_JOINTS)
        if message.stage == ArmPreGraspStage.ROTATE:
            if self.state != 'idle' or message.run_id <= self.last_run_id:
                return
            self.last_run_id = self.run_id = message.run_id
            error = self.readiness_error(monotonic())
            if error or not valid_shape:
                self.stop(error or '잘못된 숄더 회전 목표.')
                return
            positions = list(self.feedback.positions)
            self.gripper_hold = positions[5]
            positions[0] = message.joint_positions[0]
            self.send_goal(positions, self.rotate_sec, 'rotation', '실기체 숄더 회전 중')
            return
        if (message.stage == ArmPreGraspStage.PRE_GRASP and message.run_id == self.run_id and
                self.state in ('rotation', 'waiting') and self.pregrasp_goal is None):
            positions = list(message.joint_positions)
            if not valid_shape:
                self.stop('잘못된 사전 접근 목표.')
                return
            positions[5] = self.gripper_hold
            error = self.limit_error(positions)
            if error:
                self.stop(error)
            else:
                self.pregrasp_goal = positions
            return
        if message.run_id == self.run_id:
            self.receive_final_stage(message, valid_shape)

    def reset_final_approach(self):
        self.final_goal = None
        self.gripper_open_goal = None

    def receive_final_stage(self, message, valid_shape):
        stage = message.stage
        if (stage == ArmPreGraspStage.FINAL_TARGET and self.state in ('gripper_opening', 'final_wait')
                and self.final_goal is None):
            if not valid_shape:
                self.stop('잘못된 최종 접근 목표.')
                return
            positions = list(message.joint_positions)
            positions[5] = self.gripper_open_goal
            error = self.limit_error(positions)
            if error:
                self.stop(error)
            else:
                self.final_goal = positions
            return

        open_gripper = stage == ArmPreGraspStage.OPEN_GRIPPER and self.state == 'hold'
        close_gripper = stage == ArmPreGraspStage.CLOSE_GRIPPER and self.state == 'final_ready'
        if not (open_gripper or close_gripper):
            return
        error = self.connection_error(monotonic())
        if error or not valid_shape or not self.reached():
            self.stop(error or '실기체 그리퍼를 움직일 수 있는 자세가 확인되지 않았습니다.')
            return
        positions = list(self.goal)
        positions[5] = message.joint_positions[5]
        if open_gripper:
            self.reset_final_approach()
            self.gripper_open_goal = positions[5]
            self.send_goal(positions, GRIPPER_MIN_SEC, 'gripper_opening', '실기체 그리퍼 여는 중')
        else:
            self.send_goal(positions, GRIPPER_MIN_SEC, 'gripper_closing', '실기체 그리퍼 닫는 중')

    def home_start_error(self, now):
        error = self.connection_error(now, require_enabled=False)
        if error:
            return error
        error = self.limit_error(self.feedback.positions) or self.limit_error(self.home)
        if error:
            return error
        for name, current, home, boundary in zip(ARM_JOINTS, self.feedback.positions, self.home, self.wrap_boundaries):
            if abs(home - current) > pi:
                return f'{name}: HOME 이동이 180°를 넘습니다.'
            if boundary is not None and (current < boundary) != (home < boundary):
                return f'{name}: HOME 이동에 4095/0 경계 통과 확인이 필요합니다.'
        return ''

    def request_home(self, run_id):
        now = monotonic()
        self.last_run_id = self.run_id = run_id
        error = self.home_start_error(now)
        if error:
            self.stop(error)
            return
        self.pregrasp_goal = self.gripper_hold = None
        self.reset_final_approach()
        motion_pending = self.motion_request is not None or self.motion_result is not None
        if not motion_pending and self.state not in ('fault', 'stopping') and not self.connection_error(now):
            self.send_goal(self.home, HOME_MIN_SEC, 'home', '실기체 HOME 복귀 중')
            return
        if motion_pending and self.gateway.service_is_ready():
            self.gateway.call_async(SetBool.Request(data=False))
        self.state, self.detail = 'home_enabling', '실기체 HOME 출력 활성화 중'
        self.home_enable_request_at = now
        self.home_enable_future = None
        self.deadline = now + GATEWAY_ENABLE_TIMEOUT_SEC

    def enable_for_home(self, now):
        error = self.home_start_error(now)
        if error or now >= self.deadline:
            self.stop(error or '실기체 HOME 출력 활성화 시간 초과.')
            return
        if self.motion_request is not None or self.motion_result is not None:
            return
        if self.home_enable_future is None:
            # 기존 비활성화 응답과 새 heartbeat가 게이트웨이에 반영될 시간을 둔다.
            if now - self.home_enable_request_at >= 0.2 and self.gateway.service_is_ready():
                self.home_enable_future = self.gateway.call_async(SetBool.Request(data=True))
            return
        if self.home_enable_future.done():
            response = self.home_enable_future.result()
            if response is None or not response.success:
                self.stop(response.message if response is not None else '실기체 HOME 출력 활성화 실패.')
            elif not self.connection_error(now):
                self.home_enable_future = None
                self.send_goal(self.home, HOME_MIN_SEC, 'home', '실기체 HOME 복귀 중')

    def send_goal(self, positions, minimum_duration, state, detail):
        error = self.limit_error(positions)
        if error:
            self.stop(error)
            return
        # 설정 속도의 80%로 도달 확인 시간을 산정해 서보 가감속에 여유를 둔다.
        # HOME은 164틱/초 상한을 적용한다.
        speeds = [min(speed * 0.8, 164.0) if state == 'home' else speed * 0.8 for speed in self.speeds]
        duration = max(minimum_duration, max(
            abs(goal - current) / TICK_RAD / speed
            for goal, current, speed in zip(positions, self.feedback.positions, speeds)
        ))
        trajectory = JointTrajectory(joint_names=list(ARM_JOINTS))
        point = JointTrajectoryPoint(positions=positions)
        point.time_from_start = Duration(seconds=duration).to_msg()
        # 첫 제어 주기에 최종 위치를 설정하고, 같은 위치에서 도달을 확인한다.
        trajectory.points = [JointTrajectoryPoint(positions=positions), point]
        self.close_pitch_trace()
        self.last_pitch_trace = ''
        if state in ('home', 'rotation', 'approach'):
            self.trace_subscription = self.create_subscription(
                String, '/real/arm/servo_ticks', self.receive_pitch_trace, qos_profile_sensor_data)
        self.motion_completed = False
        now = monotonic()
        self.goal = positions
        self.goal_end = now + duration
        self.deadline = now + max(self.timeout_sec, duration + SETTLING_MARGIN_SEC)
        self.state, self.detail = state, detail
        try:
            self.motion_request = self.trajectory.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory))
        except Exception as error:
            self.motion_failed(f'실기체 궤적 전송 오류: {error}')
            return
        self.get_logger().info(f'{detail} · 최종 목표 즉시 적용 · 도달 기준 {duration:.2f}초')

    def reached(self):
        return self.motion_completed and self.feedback.received_at >= self.goal_end and all(
            abs(position - goal) <= REACH_TOL_RAD
            for position, goal in zip(self.feedback.positions, self.goal)
        )

    def poll_motion(self):
        ignoring_result = self.state in ('home_enabling', 'fault', 'stopping', 'idle')
        if self.motion_request is not None and self.motion_request.done():
            request, self.motion_request = self.motion_request, None
            try:
                handle = request.result()
                if handle is not None and handle.accepted:
                    self.motion_result = handle.get_result_async()
                elif not ignoring_result:
                    self.motion_failed('실기체 게이트웨이가 궤적 목표를 거부했습니다.')
            except Exception as error:
                if not ignoring_result:
                    self.motion_failed(f'실기체 궤적 수락 응답 오류: {error}')
        if self.motion_result is None or not self.motion_result.done():
            return
        pending, self.motion_result = self.motion_result, None
        if ignoring_result:
            return
        try:
            response = pending.result()
        except Exception as error:
            self.motion_failed(f'실기체 궤적 결과 응답 오류: {error}')
            return
        if response is None:
            self.motion_failed('실기체 궤적 결과가 비어 있습니다.')
            return
        if (response.status == GoalStatus.STATUS_SUCCEEDED and
                response.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL):
            self.motion_completed = True
        else:
            result = response.result
            self.motion_failed(f'관절 제어기 결과 코드 {result.error_code}: {result.error_string or "실행 중단"}')

    def motion_failed(self, reason):
        if self.last_pitch_trace:
            self.get_logger().warning(f'중단 직전 숄더 피치: {self.last_pitch_trace}')
        self.stop(f'{self.detail}. {reason} · 목표-실측: {self.position_errors()}')

    def position_errors(self):
        if self.goal is None or self.feedback is None:
            return '관절 위치 확인 불가'
        errors = ', '.join(
            f'{name} {degrees(goal - position):+.1f}°'
            for name, position, goal in zip(ARM_JOINTS, self.feedback.positions, self.goal)
            if abs(goal - position) > REACH_TOL_RAD
        )
        return errors or '2° 초과 오차 없음'

    def receive_pitch_trace(self, message):
        for line in message.data.splitlines():
            parts = line.split()
            if len(parts) < 4 or parts[0] != 'ID' or parts[2] != 'Shoulder_Pitch':
                continue
            fields = dict(token.split('=', 1) for token in parts[3:] if '=' in token)
            keys = ('sent_tick', 'current_tick', 'internal_target_tick', 'speed_raw', 'current_ma', 'drive_sample_age_ms')
            self.last_pitch_trace = ' '.join(f'{key}={fields.get(key, "unknown")}' for key in keys)
            self.get_logger().info(f'{self.detail} · ID {parts[1]} {self.last_pitch_trace}')
            break

    def close_pitch_trace(self):
        if self.trace_subscription is not None:
            self.destroy_subscription(self.trace_subscription)
            self.trace_subscription = None

    def stop(self, detail, state='fault'):
        self.goal = self.pregrasp_goal = self.gripper_hold = None
        self.reset_final_approach()
        self.home_enable_future = None
        self.motion_completed = False
        self.close_pitch_trace()
        self.run_id = 0
        self.state, self.detail = 'stopping' if state == 'idle' else state, detail
        # 게이트웨이가 실측 자세에서 정지 목표를 적용한다.
        if self.gateway.service_is_ready():
            self.gateway.call_async(SetBool.Request(data=False))
        self.get_logger().warning(detail)

    def tick(self):
        now = monotonic()
        self.poll_motion()
        if self.state == 'stopping' and not self.enabled and now - self.enabled_at <= FRESH_SEC:
            self.state = 'idle'
        if self.state not in ('fault', 'stopping') and self.count_publishers(COMMAND_TOPIC) == 0:
            self.heartbeat.publish(Empty())
        if self.state == 'home_enabling':
            self.enable_for_home(now)
        if self.state in ('rotation', 'waiting', 'approach', 'hold', 'home', 'gripper_opening',
                          'final_wait', 'final_move', 'final_ready', 'gripper_closing', 'closed'):
            error = self.connection_error(now)
            if error:
                self.stop(error)
            elif self.state not in ('hold', 'final_ready', 'closed') and now >= self.deadline:
                self.motion_failed('단계 제한 시간 초과.')
            elif self.state == 'rotation' and self.reached():
                self.state, self.detail = 'waiting', '실기체 회전 도달 · 사전 접근 목표 대기'
                self.close_pitch_trace()
                self.deadline = now + self.timeout_sec
            elif self.state == 'waiting' and self.pregrasp_goal is not None and self.reached():
                self.send_goal(self.pregrasp_goal, self.approach_sec, 'approach', '실기체 사전 접근 중')
            elif self.state == 'approach' and self.reached():
                self.state, self.detail = 'hold', '실기체 사전 접근 도달 · 자세 유지'
                self.close_pitch_trace()
                self.get_logger().info(self.detail)
            elif self.state == 'home' and self.reached():
                self.state = 'idle'
                self.close_pitch_trace()
                self.get_logger().info('실기체 6축 HOME 도달 · 자세 유지')
            elif self.state == 'gripper_opening' and self.reached():
                self.state, self.detail = 'final_wait', '시뮬레이션 최종 파지 자세 확정 대기'
                self.deadline = now + self.timeout_sec
            elif self.state == 'final_wait' and self.final_goal is not None and self.reached():
                self.send_goal(self.final_goal, FINAL_APPROACH_MIN_SEC, 'final_move', '실기체 최종 접근 중')
            elif self.state == 'final_move' and self.reached():
                self.state, self.detail = 'final_ready', '실기체 최종 접근 도달 · 닫기 대기'
                self.get_logger().info(self.detail)
            elif self.state == 'gripper_closing' and self.reached():
                self.state, self.detail = 'closed', '실기체 그리퍼 닫힘 목표 도달'
                self.get_logger().info(self.detail)

        detail = self.readiness_error(now) if self.state == 'idle' else self.detail
        ready = self.state == 'idle' and not detail
        self.ready.publish(Bool(data=ready))
        self.status.publish(String(data='실기체 준비 완료' if ready else detail))
        stage = 0
        if self.state in ('hold', 'final_ready') and self.reached():
            stage = ArmPreGraspStage.PRE_GRASP if self.state == 'hold' else ArmPreGraspStage.FINAL_READY
        self.grasp_stage_ready.publish(ArmPreGraspStage(run_id=self.run_id, stage=stage))


def main():
    rclpy.init()
    node = None
    try:
        node = RealPreGrasp()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
