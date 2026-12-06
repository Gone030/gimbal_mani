#!/usr/bin/env python3
"""Gazebo의 팬·틸트와 고정 카메라를 로컬 브라우저에 표시한다."""

import json
import secrets
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from pathlib import Path
from threading import Condition, Event, Lock, Thread
import time

from ament_index_python.packages import get_package_share_directory
from gimbal_mani_interfaces.msg import ArmAutoDebug, ArmPreGraspStage
from PIL import Image as PillowImage
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


FRAME_INTERVAL = 1 / 15
STALE_AFTER = 2.0


def jpeg_bytes(image):
    with BytesIO() as output:
        image.save(output, format='JPEG', quality=80)
        return output.getvalue()


def encode_jpeg(message):
    formats = {'rgb8': ('RGB', 'RGB'), 'bgr8': ('RGB', 'BGR'), 'mono8': ('L', 'L')}
    if message.encoding not in formats:
        raise ValueError(f'지원하지 않는 영상 형식 {message.encoding}')
    mode, raw_mode = formats[message.encoding]
    image = PillowImage.frombytes(mode, (message.width, message.height), bytes(message.data),
                                  'raw', raw_mode, message.step, 1)
    return jpeg_bytes(image)


class CameraFeed:
    def __init__(self):
        self.ready = Condition()
        self.jpeg = b''
        self.sequence = 0
        self.updated_at = None
        self.next_encode_at = 0.0

    def update(self, jpeg):
        with self.ready:
            self.jpeg = jpeg
            self.sequence += 1
            self.updated_at = time.monotonic()
            self.ready.notify_all()

    def after(self, sequence):
        with self.ready:
            self.ready.wait_for(lambda: self.sequence > sequence, timeout=1)
            return self.sequence, self.jpeg

    def status(self, now):
        with self.ready:
            if self.updated_at is None:
                return 'waiting'
            return 'live' if now - self.updated_at < STALE_AFTER else 'stale'


class DemoControls:
    def __init__(self, node, shared_pre_grasp):
        services = {
            'camera-reset': '/gimbal/demo/reset',
            'arm-home': '/arm/demo/home',
            'approach': '/arm/demo/approach',
            'final-approach': '/arm/demo/final_approach',
            'close-gripper': '/arm/demo/close_gripper',
            **{direction: f'/gimbal/demo/{direction}' for direction in ('up', 'down', 'left', 'right')},
        }
        self.clients = {name: node.create_client(Trigger, service) for name, service in services.items()}
        self.tracker_pub = node.create_publisher(String, '/gimbal/tracker', 10)
        self.color = 'NONE'
        self.arm_state = None
        self.shared_pre_grasp = shared_pre_grasp
        self.real_ready = (0.0, False)
        self.real_status = (0.0, '')
        self.real_stage = (0.0, 0)
        self.command_lock = Lock()
        node.create_subscription(String, '/gimbal/tracker', self.receive_tracker, 1)
        node.create_subscription(ArmAutoDebug, '/arm/auto_debug', self.receive_arm, 1)
        if self.shared_pre_grasp:
            node.create_subscription(Bool, '/real/arm/pregrasp_ready', self.receive_real_ready, 1)
            node.create_subscription(String, '/real/arm/pregrasp_status', self.receive_real_status, 1)
            node.create_subscription(ArmPreGraspStage, '/real/arm/grasp_stage_ready', self.receive_real_stage, 1)

    def receive_real_ready(self, message):
        self.real_ready = time.monotonic(), message.data

    def receive_real_status(self, message):
        self.real_status = time.monotonic(), message.data

    def receive_real_stage(self, message):
        self.real_stage = time.monotonic(), message.stage

    def receive_tracker(self, message):
        self.color = message.data

    def receive_arm(self, message):
        pre_grasp_ready = (message.phase == 'PRE_GRASP_HOLD' and message.freeze_ready and
                           message.hold_elapsed_sec >= message.hold_time_sec)
        self.arm_state = (time.monotonic(), {
            'phase': message.phase,
            'has_joint_state': message.has_joint_state,
            'can_start': (message.has_joint_state and
                          message.phase == ('TARGET_LOCKED' if self.shared_pre_grasp else 'IDLE') and
                          (not message.target_valid or message.joint_goal_reached)),
            'pre_grasp_ready': pre_grasp_ready,
            'tof_available': message.has_tof_range,
            'can_close': message.phase == 'READY_TO_CLOSE' and message.tof_target_inside_gripper,
        })

    def status(self, now):
        sample = self.arm_state
        arm = sample[1] if sample and now - sample[0] < STALE_AFTER else None
        status = {'arm': arm, 'color': self.color}
        if self.shared_pre_grasp:
            ready_at, ready = self.real_ready
            status_at, detail = self.real_status
            stage_at, stage = self.real_stage
            status['real'] = {
                'ready': ready and now - ready_at < 0.5,
                'detail': detail if now - status_at < 0.5 else '실기체 접근 노드 연결 대기',
                'pre_grasp_ready': stage == ArmPreGraspStage.PRE_GRASP and now - stage_at < 0.5,
                'can_close': stage == ArmPreGraspStage.FINAL_READY and now - stage_at < 0.5,
            }
        return status

    def command(self, action):
        if not self.command_lock.acquire(blocking=False):
            return False, '이전 명령의 응답을 기다리는 중입니다.'
        try:
            if action in ('track-red', 'track-green', 'track-blue'):
                if self.shared_pre_grasp and action != 'track-red':
                    return False, '실기체 동시 접근은 빨간 블록으로 시험합니다.'
                self.color = action.removeprefix('track-').upper()
                self.tracker_pub.publish(String(data=self.color))
                return True, '선택한 색상 추적을 시작합니다.'
            if action == 'approach' and self.color not in ('RED', 'GREEN', 'BLUE'):
                return False, '먼저 추적할 물체 색상을 선택하세요.'
            client = self.clients.get(action)
            if client is None or not client.service_is_ready():
                return False, 'Gazebo 제어 서비스가 준비되지 않았습니다.'
            finished = Event()
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _: finished.set())
            if not finished.wait(1.5):
                client.remove_pending_request(future)
                return False, '응답이 지연됐습니다. 현재 단계에서 명령이 반영됐는지 확인하세요.'
            response = future.result()
            return response.success, response.message
        finally:
            self.command_lock.release()


class GazeboCameraView(Node):
    def __init__(self):
        super().__init__('gazebo_camera_view')
        self.port = self.declare_parameter('port', 8767).value
        if not 1 <= self.port <= 65535:
            raise ValueError('포트는 1~65535 범위여야 합니다.')
        topics = {
            'gimbal': self.declare_parameter('gimbal_topic', '/gimbal/camera/image_raw').value,
            'overview': self.declare_parameter('overview_topic', '/overview/rear_top/image_raw').value,
            'front': self.declare_parameter('front_topic', '/overview/front_top/image_raw').value,
            'grasp': self.declare_parameter('grasp_topic', '/overview/grasp_close/image_raw').value,
        }
        self.feeds = {name: CameraFeed() for name in topics}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, topic in topics.items():
            self.create_subscription(Image, topic, partial(self.receive, name), qos)
        shared_pre_grasp = self.declare_parameter('shared_pre_grasp', False).value
        self.demo = DemoControls(self, shared_pre_grasp) if self.declare_parameter('demo_controls', False).value else None

    def receive(self, name, message):
        feed = self.feeds[name]
        now = time.monotonic()
        if now < feed.next_encode_at:
            return
        feed.next_encode_at = now + FRAME_INTERVAL
        try:
            feed.update(encode_jpeg(message))
        except (ValueError, OSError) as error:
            self.get_logger().warning(f'{name} 카메라 영상 변환 실패 ({error})', throttle_duration_sec=5)


def make_handler(feeds, page, stopped, demo=None):
    streams = {f'/{name}.mjpg': feed for name, feed in feeds.items()}
    blank = jpeg_bytes(PillowImage.new('RGB', (4, 3), '#0b0d0f'))
    token = secrets.token_hex(32)
    page = page.replace(b'__CONTROL_TOKEN__', token.encode())

    class Handler(BaseHTTPRequestHandler):
        def send_body(self, content_type, body, status=200):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            try:
                if self.path == '/':
                    self.send_body('text/html; charset=utf-8', page)
                elif self.path == '/status':
                    now = time.monotonic()
                    status = {name: feed.status(now) for name, feed in feeds.items()}
                    if demo:
                        status['demo'] = demo.status(now)
                    self.send_body('application/json', json.dumps(status).encode())
                elif self.path in streams:
                    self.send_stream(streams[self.path])
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass

        def do_POST(self):
            if demo is None or not self.path.startswith('/command/'):
                self.send_error(404)
                return
            if not secrets.compare_digest(self.headers.get('X-Control-Token', ''), token):
                self.send_error(403)
                return
            action = self.path.removeprefix('/command/')
            try:
                success, message = demo.command(action)
                body = json.dumps({'success': success, 'message': message}).encode()
                self.send_body('application/json', body, 200 if success else 409)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass

        def send_stream(self, feed):
            self.connection.settimeout(2)
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            sequence = 0
            while not stopped.is_set():
                sequence, jpeg = feed.after(sequence)
                # 입력이 끊긴 상태에서도 브라우저의 연결 종료를 감지한다.
                jpeg = jpeg or blank
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                                 str(len(jpeg)).encode() + b'\r\n\r\n')
                self.wfile.write(jpeg)
                self.wfile.write(b'\r\n')

        def log_message(self, *_args):
            pass

    return Handler


def main():
    rclpy.init()
    node = None
    try:
        node = GazeboCameraView()
        page = Path(__file__).resolve().parents[1] / 'ui' / 'gazebo_camera_view.html'
        if not page.is_file():
            page = Path(get_package_share_directory('gimbal_mani_sim')) / 'ui' / page.name
        stopped = Event()
        handler = make_handler(node.feeds, page.read_bytes(), stopped, node.demo)
        with ThreadingHTTPServer(('127.0.0.1', node.port), handler) as server:
            worker = Thread(target=server.serve_forever, name='gazebo-camera-http')
            worker.start()
            try:
                node.get_logger().info(f'Gazebo 카메라 http://127.0.0.1:{node.port}')
                rclpy.spin(node)
            finally:
                stopped.set()
                server.shutdown()
                worker.join()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
