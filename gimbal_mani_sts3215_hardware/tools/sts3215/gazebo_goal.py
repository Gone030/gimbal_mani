"""Gazebo 자동 파지의 확정된 접근 목표를 읽는다."""

from contextlib import contextmanager
from threading import Thread
import time

from gimbal_mani_interfaces.msg import ArmAutoDebug
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


TOPIC = '/arm/auto_debug'


@contextmanager
def subscribe_gazebo_goal(trial):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('arm_trial_gazebo_goal')
    executor = SingleThreadedExecutor()

    def receive(message):
        received_at = time.monotonic()
        stable = (message.auto_enabled and message.phase == 'PRE_GRASP_HOLD' and
                  message.target_valid and message.has_locked_object_point and message.hold_frozen and
                  message.joint_goal_reached and message.cartesian_goal_reached and
                  message.hold_elapsed_sec >= message.hold_time_sec)
        # 두 제어 노드의 자동 파지 상태가 섞이지 않도록 단일 발행자만 허용한다.
        single_source = node.count_publishers(TOPIC) == 1
        positions = message.target_joint_positions if stable and single_source else None
        problem = '' if single_source else '/arm/auto_debug 발행자가 여러 개입니다.'
        trial.observe_gazebo_goal(positions, received_at, problem)

    node.create_subscription(ArmAutoDebug, TOPIC, receive, 1)
    executor.add_node(node)
    worker = Thread(target=executor.spin, name='gazebo-goal')
    worker.start()
    try:
        yield
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown()
