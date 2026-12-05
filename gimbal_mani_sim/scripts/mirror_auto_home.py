#!/usr/bin/env python3

import math
import time

from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty
from std_srvs.srv import SetBool


class MirrorAutoHome(Node):
    def __init__(self):
        super().__init__('mirror_auto_home')
        self.joints = set(self.declare_parameter(
            'expected_joints', Parameter.Type.STRING_ARRAY).value)
        self.last_ready = -math.inf
        self.last_joint_state = -math.inf
        self.last_heartbeat = -math.inf
        self.home = self.create_publisher(Empty, '/arm/home', 10)
        self.enable = self.create_client(SetBool, '/real/arm/set_enabled')
        self.controllers = [
            self.create_client(ListControllers, service)
            for service in ('/controller_manager/list_controllers',
                            '/real/controller_manager/list_controllers')
        ]
        self.create_subscription(
            Bool, '/real/arm/hardware_ready', self.on_ready,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            JointState, '/real/joint_states', self.on_joint_state, qos_profile_sensor_data)
        self.create_subscription(Empty, '/real/arm/heartbeat', self.on_heartbeat, 10)

    def on_ready(self, message):
        self.last_ready = time.monotonic() if message.data else -math.inf

    def on_joint_state(self, message):
        valid = (len(message.name) == len(message.position) == len(self.joints)
                 and set(message.name) == self.joints
                 and all(math.isfinite(position) for position in message.position))
        self.last_joint_state = time.monotonic() if valid else -math.inf

    def on_heartbeat(self, _message):
        self.last_heartbeat = time.monotonic()

    def signals_ready(self):
        observed = min(self.last_ready, self.last_joint_state, self.last_heartbeat)
        return time.monotonic() - observed <= 0.5 and self.home.get_subscription_count() >= 2

    def spin_until(self, condition, deadline):
        while rclpy.ok() and time.monotonic() < deadline:
            if condition():
                return True
            rclpy.spin_once(self, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
        return False

    def wait_for_controllers(self, deadline):
        def ready_to_query():
            return (self.signals_ready() and self.enable.service_is_ready()
                    and all(client.service_is_ready() for client in self.controllers))

        while self.spin_until(ready_to_query, deadline):
            checks = [client.call_async(ListControllers.Request()) for client in self.controllers]
            if not self.spin_until(lambda: all(check.done() for check in checks),
                                   min(deadline, time.monotonic() + 1.0)):
                for client, check in zip(self.controllers, checks):
                    client.remove_pending_request(check)
            elif self.signals_ready() and all(
                any(controller.name == 'arm_controller' and controller.state == 'active'
                    for controller in check.result().controller)
                for check in checks
            ):
                return True
            self.spin_until(lambda: False, min(deadline, time.monotonic() + 0.25))
        return False

    def run(self):
        self.get_logger().info('Gazebo와 실기체의 ARM 구동 준비를 기다립니다.')
        if not self.wait_for_controllers(time.monotonic() + 90.0):
            self.get_logger().error('90초 안에 구동 준비를 확인하지 못했습니다. HOME 요청을 중단합니다.')
            return 1

        # 게이트웨이가 활성화 요청을 처리하는 시점에 실기체 상태와 heartbeat를 다시 검사한다.
        enabled = self.enable.call_async(SetBool.Request(data=True))
        if not self.spin_until(enabled.done, time.monotonic() + 2.0):
            self.get_logger().error('실기체 출력 활성화 응답이 없습니다. HOME 요청을 중단합니다.')
            return 1
        response = enabled.result()
        if not response.success:
            self.get_logger().error(f'실기체 출력 활성화 실패. {response.message}')
            return 1
        if not self.signals_ready():
            self.get_logger().error(
                '출력 활성화 직후 준비 상태가 해제됐습니다. HOME 요청을 중단합니다. '
                '실기체 게이트웨이의 출력 상태를 확인하십시오.')
            return 1

        self.home.publish(Empty())
        self.get_logger().info('Gazebo와 실기체에 전달할 HOME을 한 번 요청했습니다.')
        # 발행 직후 노드가 종료되어 DDS 전송이 끊기는 것을 피한다.
        self.spin_until(lambda: False, time.monotonic() + 0.5)
        return 0


def main():
    rclpy.init()
    node = MirrorAutoHome()
    try:
        return node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
