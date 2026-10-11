"""실제 서보 없이 구동 준비 상태와 명령 차단을 검증한다."""
import argparse
import os
import signal
import subprocess
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def run(executable):
    process = subprocess.Popen([executable, '--ros-args', '-p', 'expected_joints:=[joint1]',
        '-p', 'hold_min_positions:=[-0.5]', '-p', 'hold_max_positions:=[0.5]',
        '-p', 'command_input_topic:=/test/input', '-p', 'controller_output_topic:=/test/output',
        '-p', 'joint_state_input_topic:=/test/state', '-p', 'joint_state_output_topic:=/test/canonical',
        '-p', 'enable_service:=/test/enable'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    node = rclpy.create_node('mock_gateway_safety_test')
    ready = node.create_publisher(Bool, '/real/arm/hardware_ready',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    states = node.create_publisher(JointState, '/test/state', qos_profile_sensor_data)
    heartbeat = node.create_publisher(Empty, '/real/arm/heartbeat', 10)
    commands = node.create_publisher(JointTrajectory, '/test/input', 10)
    homes = node.create_publisher(Empty, '/arm/home', 10)
    output, canonical = [], []
    a = node.create_subscription(JointTrajectory, '/test/output', output.append, 10)
    b = node.create_subscription(JointState, '/test/canonical', canonical.append, qos_profile_sensor_data)
    client = node.create_client(SetBool, '/test/enable')
    health = [None]
    measured = [0.0]
    send_heartbeat = [True]
    def pulse():
        if send_heartbeat[0]:
            heartbeat.publish(Empty())
        if health[0] is not None:
            message = Bool(); message.data = health[0]; ready.publish(message)
        message = JointState(); message.name = ['joint1']; message.position = measured.copy()
        states.publish(message)
    timer = node.create_timer(0.05, pulse)
    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
    def enable(value=True):
        request = SetBool.Request(); request.data = value
        future = client.call_async(request)
        end = time.monotonic() + 2
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert future.done(), '서비스 응답 없음'
        return future.result().success
    def command(position=0.1, duration=1):
        message = JointTrajectory(); message.joint_names = ['joint1']
        message.header.stamp = node.get_clock().now().to_msg()
        point = JointTrajectoryPoint(); point.positions = [position]; point.time_from_start.sec = duration
        message.points = [point]; commands.publish(message)
        pump(0.3)
    try:
        assert client.wait_for_service(timeout_sec=3), '게이트웨이 시작 실패'
        pump(0.5)
        assert not enable(), '준비 상태 없이 활성화됨'
        assert not canonical, '준비 상태 없이 측정값을 정상 발행함'
        health[0] = True; pump(0.5)
        assert canonical and enable(), '정상 준비 상태를 차단함'
        command(); assert len(output) == 1, '정상 명령 전달 실패'
        command(); command(); assert len(output) == 1, '시각만 다른 동일 궤적 재전송'
        command(0.2); assert len(output) == 2, '새 목표를 중복으로 취급함'
        command(0.2, 2); assert len(output) == 3, '변경된 도달시간을 무시함'
        homes.publish(Empty()); pump(0.1)
        command(0.2, 2); assert len(output) == 4, '명시적 HOME 재전달 실패'
        health[0] = False; pump(0.3)
        count = len(output); seen = len(canonical)
        command(); assert len(output) == count and len(canonical) == seen, '오류 상태 명령/측정값 전달'
        health[0] = True; pump(0.3)
        command(); assert len(output) == count, '오류 후 자동 재활성화됨'
        assert enable(), '명시적 재활성화 실패'
        command(0.2, 2); assert len(output) == count + 1, '재활성화 뒤 동일 목표 전달 실패'
        measured[0] = 0.6; pump(0.2)
        assert enable(False), '수동 정지 실패'
        pump(0.2)
        assert list(output[-1].points[0].positions) == [0.5], '수동 정지 상한 제한 실패'
        measured[0] = -0.6; pump(0.2)
        assert enable(), 'watchdog 시험 활성화 실패'
        count = len(output)
        send_heartbeat[0] = False; pump(0.8)
        assert len(output) == count + 1, 'heartbeat 시간 초과 정지 명령 누락/중복'
        assert list(output[-1].points[0].positions) == [-0.5], 'watchdog 정지 하한 제한 실패'
        send_heartbeat[0] = True; pump(0.2)
        count = len(output)
        command(0.2, 2); assert len(output) == count, 'watchdog 이후 자동 재활성화됨'
        health[0] = None; pump(0.8)
        seen = len(canonical); pump(0.3)
        assert not enable() and len(canonical) == seen, '오래된 준비 상태를 정상 취급함'
        print('게이트웨이 준비 없음·정상 전달·오류 차단·자동 재개 금지·상태 만료 검증 통과')
    finally:
        node.destroy_node(); rclpy.shutdown()
        process.send_signal(signal.SIGINT)
        process.wait(timeout=3)


def test_gateway_safety():
    assert os.environ.get('ROS_DOMAIN_ID') == '174'
    run(os.environ['GATEWAY_EXECUTABLE'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('executable')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '174':
        parser.error('격리 시험은 ROS_DOMAIN_ID=174에서만 실행하세요')
    run(args.executable)
