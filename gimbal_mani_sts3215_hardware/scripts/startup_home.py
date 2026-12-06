#!/usr/bin/env python3
"""실기체 ARM 제어기가 활성화된 뒤 HOME 목표를 적용한다."""

import math
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectoryPoint


# HOME 도달 시간 계산에 적용하는 상한이다.
HOME_TICKS_PER_SECOND = 164.0
MIN_HOME_DURATION_SECONDS = 4
RESULT_WAIT_MARGIN_SECONDS = 4.0
TICK_RAD = math.tau / 4096.0
RANGE_EPS_RAD = 1e-9


class StartupHome(Node):
    def __init__(self):
        super().__init__('startup_home')
        self.joints = self.declare_parameter('joint_names', Parameter.Type.STRING_ARRAY).value
        motion_speeds = self.declare_parameter('motion_speeds', [80] * len(self.joints)).value
        if len(motion_speeds) != len(self.joints) or any(not 1 <= speed <= 3400 for speed in motion_speeds):
            raise RuntimeError('HOME의 관절별 서보 속도 설정이 유효하지 않음')
        # 실제 서보 속도를 기준으로 도달을 확인할 여유 시간을 잡는다.
        self.speeds = [min(speed * 0.8, HOME_TICKS_PER_SECOND) for speed in motion_speeds]
        self.home = self.declare_parameter('home_positions', Parameter.Type.DOUBLE_ARRAY).value
        self.tolerances = self.declare_parameter('position_tolerances', Parameter.Type.DOUBLE_ARRAY).value
        self.minimums = self.declare_parameter('min_positions', Parameter.Type.DOUBLE_ARRAY).value
        self.maximums = self.declare_parameter('max_positions', Parameter.Type.DOUBLE_ARRAY).value
        self.feedback_minimums = self.declare_parameter('feedback_min_positions', self.minimums).value
        self.feedback_maximums = self.declare_parameter('feedback_max_positions', self.maximums).value
        self.wrapped = self.declare_parameter('wrapped_joints', Parameter.Type.BOOL_ARRAY).value
        self.boundaries = self.declare_parameter('wrap_boundaries', Parameter.Type.DOUBLE_ARRAY).value
        self.confirm_wrap_path = self.declare_parameter('confirm_wrap_path', False).value
        self.ready_at = -math.inf
        self.state_at = -math.inf
        self.positions = []
        self.create_subscription(
            Bool, '/real/arm/hardware_ready', self.on_ready,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            JointState, '/real/joint_state_broadcaster/joint_states',
            self.on_joint_state, qos_profile_sensor_data)
        self.controller = ActionClient(
            self, FollowJointTrajectory, '/real/arm_controller/follow_joint_trajectory')

    def on_ready(self, message):
        self.ready_at = time.monotonic() if message.data else -math.inf

    def on_joint_state(self, message):
        positions = dict(zip(message.name, message.position))
        if any(name not in positions or not math.isfinite(positions[name]) for name in self.joints):
            self.state_at = -math.inf
            return
        self.positions = [positions[name] for name in self.joints]
        self.state_at = time.monotonic()

    def state_is_fresh(self):
        return time.monotonic() - min(self.ready_at, self.state_at) <= 0.5

    def wait_for(self, predicate, seconds, *, require_ready=False):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                return True
            if require_ready and not self.state_is_fresh():
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def validate_start(self):
        for name, current, home, low, high, wraps, boundary in zip(
            self.joints, self.positions, self.home, self.feedback_minimums, self.feedback_maximums,
            self.wrapped, self.boundaries,
        ):
            if current < low - RANGE_EPS_RAD or current > high + RANGE_EPS_RAD:
                raise RuntimeError(f'{name}: 시작 위치 {current:.4f} rad가 측정 허용 범위 밖임')
            if abs(home - current) > math.pi:
                raise RuntimeError(f'{name}: HOME 이동량이 180도를 넘음')
            if wraps and (current < boundary) != (home < boundary) and not self.confirm_wrap_path:
                raise RuntimeError(f'{name}: 4095/0 경계 통과 방향 확인이 필요함')

    def entry_positions(self):
        positions = list(self.positions)
        for i, (current, home, low, high, tolerance) in enumerate(zip(
            self.positions, self.home, self.minimums, self.maximums, self.tolerances,
        )):
            # 위치 오차가 남더라도 실측값이 명령 범위 안으로 들어오도록 여유를 둔다.
            if current < low - RANGE_EPS_RAD:
                positions[i] = min(home, low + tolerance + TICK_RAD)
            elif current > high + RANGE_EPS_RAD:
                positions[i] = max(home, high - tolerance - TICK_RAD)
            if positions[i] != current:
                self.get_logger().info(
                    f'{self.joints[i]} 명령 범위 복귀: {current:.5f} → {positions[i]:.5f} rad')
        return positions

    def within_command_range(self):
        return self.state_is_fresh() and all(
            low - RANGE_EPS_RAD <= current <= high + RANGE_EPS_RAD
            for current, low, high in zip(self.positions, self.minimums, self.maximums)
        )

    def run(self):
        if not self.wait_for(lambda: self.state_is_fresh() and self.controller.server_is_ready(), 5.0):
            raise RuntimeError('실기체 관절 상태와 ARM 제어기가 준비되지 않음')
        self.validate_start()
        if not self.within_command_range():
            self.move_to(self.entry_positions(), min_duration=2, range_entry=True)
            if not self.wait_for(self.within_command_range, 1.0, require_ready=True):
                raise RuntimeError('실측 관절이 명령 범위 안으로 들어오지 않아 HOME 이동을 중단합니다.')
        self.move_to(self.home, min_duration=MIN_HOME_DURATION_SECONDS)
        self.get_logger().info('6축 HOME 도달 확인. ARM 제어기가 HOME 목표를 유지합니다.')

    def move_to(self, positions, *, min_duration, range_entry=False):
        move_ticks = [abs(target - current) / TICK_RAD for target, current in zip(positions, self.positions)]
        duration = max(
            min_duration, math.ceil(max(ticks / speed for ticks, speed in zip(move_ticks, self.speeds)))
        )

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joints
        point = JointTrajectoryPoint(positions=positions)
        point.time_from_start.sec = duration
        # 첫 제어 주기에 최종 위치를 설정하고, 같은 위치에서 도달을 확인한다.
        goal.trajectory.points = [JointTrajectoryPoint(positions=positions), point]
        goal.goal_tolerance = [
            JointTolerance(name=name, position=tolerance)
            for name, tolerance in zip(self.joints, self.tolerances)
        ]
        label = '명령 범위 복귀' if range_entry else 'HOME'
        self.get_logger().info(f'{label} 최종 목표 즉시 적용 · 도달 기준 {duration}초 (최대 이동 {max(move_ticks):.0f}틱)')
        request = self.controller.send_goal_async(goal)
        if not self.wait_for(request.done, 3.0):
            raise RuntimeError(f'{label} 궤적 수락 응답 시간 초과')
        handle = request.result()
        if not handle.accepted:
            raise RuntimeError(f'ARM 제어기가 {label} 궤적을 거부함')
        result = handle.get_result_async()
        if not self.wait_for(result.done, duration + RESULT_WAIT_MARGIN_SECONDS, require_ready=True):
            cancellation = handle.cancel_goal_async()
            self.wait_for(cancellation.done, 1.0)
            raise RuntimeError(f'실기체 상태 이상 또는 {label} 도달 시간 초과')
        response = result.result()
        if (response.status != GoalStatus.STATUS_SUCCEEDED or
                response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(
                f'{label} 궤적 실패 (코드 {response.result.error_code}) {response.result.error_string}')


def main():
    rclpy.init()
    node = StartupHome()
    try:
        node.run()
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
