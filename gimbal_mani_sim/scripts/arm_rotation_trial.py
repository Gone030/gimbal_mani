#!/usr/bin/env python3
"""ARM 동시 제어 UI에 숄더 로테이션 시험 궤적을 한 번 요청한다."""

import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = rclpy.create_node('arm_rotation_trial')
    try:
        client = node.create_client(Trigger, '/arm_mirror_ui/rotation_trial')
        if not client.wait_for_service(timeout_sec=3.0):
            print('시험 서비스에 연결할 수 없습니다. UI 런치를 확인하세요.', file=sys.stderr)
            return 1
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
        if not future.done():
            print('시험 응답을 받지 못했습니다. UI에서 궤적 발행 여부를 확인하세요.', file=sys.stderr)
            return 1
        response = future.result()
        print(response.message, file=sys.stdout if response.success else sys.stderr)
        return 0 if response.success else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
