#!/usr/bin/env python3
"""STS3215 실기체 시험용 로컬 웹 서버. 시작만으로 서보를 움직이지 않는다."""

import argparse
from contextlib import nullcontext
import json
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from single_servo_test import (
    STS3215Bus, ServoError, read_status, list_ports,
)


class Controller:
    def __init__(self):
        self.lock = threading.RLock()
        self.bus = None
        self.port = None
        self.servo_id = None
        self.armed = False
        self.last_seen = time.monotonic()
        self.touched = set()

    def close(self):
        # 이 화면에서 토크를 켠 서보만 해제한 뒤 시리얼 포트를 닫는다.
        failures = []
        if self.bus:
            try:
                for servo_id in self.touched:
                    try:
                        self.bus.set_torque(servo_id, False)
                    except Exception as exc:
                        failures.append(f"ID {servo_id}: {exc}")
            finally:
                self.bus.close()
        self.bus = None
        self.port = None
        self.servo_id = None
        self.armed = False
        self.touched.clear()
        if failures:
            raise ServoError("포트는 닫았으나 토크 해제 확인 실패: " + "; ".join(failures))

    def state(self):
        result = {"connected": bool(self.bus), "port": self.port,
                  "servo_id": self.servo_id, "armed": self.armed}
        if self.bus and self.servo_id is not None:
            result["status"] = read_status(self.bus, self.servo_id)
        return result

    def execute(self, action, data):
        with self.lock:
            self.last_seen = time.monotonic()
            if action == "ports":
                return {"ports": [{"device": p.device, "description": p.description,
                                   "hwid": p.hwid} for p in list_ports.comports()]}
            if action == "disconnect":
                self.close()
                return self.state()
            if action == "connect":
                port = data["port"]
                if port not in {p.device for p in list_ports.comports()}:
                    raise ValueError("감지된 포트를 선택하세요")
                self.close()
                self.bus = STS3215Bus(port, 1_000_000, 0.2)
                self.port = port
                return self.state()
            if action == "status":
                return self.state()
            if not self.bus:
                raise ValueError("보드에 먼저 연결하세요")
            if action == "scan":
                # 기본 ARM ID 범위만 조회한다. 검색 중에는 위치 쓰기를 허용하지 않는다.
                if self.armed:
                    raise ValueError("서보 검색 전에 토크 OFF를 누르세요")
                upper = int(data.get("max_id", 6))
                if not 1 <= upper <= 32:
                    raise ValueError("검색 마지막 ID는 1..32 범위여야 합니다")
                found = []
                for servo_id in range(1, upper + 1):
                    try:
                        self.bus.ping(servo_id)
                        found.append(servo_id)
                    except ServoError:
                        pass
                return {"ids": found}
            if action == "select":
                servo_id = int(data["id"])
                if not 0 <= servo_id <= 253:
                    raise ValueError("서보 ID는 0..253이어야 합니다")
                if self.servo_id in self.touched:
                    self.bus.set_torque(self.servo_id, False)
                    self.touched.discard(self.servo_id)
                self.armed = False
                read_status(self.bus, servo_id)
                self.servo_id = servo_id
                return self.state()
            if self.servo_id is None:
                raise ValueError("서보를 먼저 선택하세요")
            if action == "change-id":
                if data.get("confirm_single") is not True:
                    raise ValueError("서보 하나만 연결했는지 확인하세요")
                new_id = data.get("new_id")
                if type(new_id) is not int or not 0 <= new_id <= 253:
                    raise ValueError("새 ID는 0..253 정수여야 합니다")
                old_id = self.servo_id
                if new_id == old_id:
                    raise ValueError("현재 ID와 다른 ID를 입력하세요")
                if self.armed or read_status(self.bus, old_id)["torque_enabled"]:
                    raise ValueError("팔을 지지하고 토크 OFF 후 ID를 변경하세요")
                try:
                    self.bus.ping(new_id)
                except ServoError:
                    pass
                else:
                    raise ValueError("새 ID가 이미 응답합니다. 다른 ID를 선택하세요")
                # EEPROM 잠금을 풀고 ID만 기록한다. 위치와 영점은 변경하지 않는다.
                try:
                    self.bus.write(old_id, 55, bytes((0,)))
                    if self.bus.read_u8(old_id, 55) != 0:
                        raise ServoError("EEPROM 잠금 해제 확인 실패")
                    self.bus.write(old_id, 5, bytes((new_id,)))
                    self.bus.ping(new_id)
                    self.servo_id = new_id
                    if self.bus.read_u8(new_id, 5) != new_id:
                        raise ServoError("새 ID 기록 확인 실패")
                except Exception as exc:
                    # 기록 후 응답이 끊겨도 기존/새 주소 양쪽에 재잠금을 시도한다.
                    for candidate in (new_id, old_id):
                        try:
                            self.bus.write(candidate, 55, bytes((1,)))
                        except Exception:
                            pass
                    raise ServoError(f"ID 변경 확인 실패(기존 {old_id}, 새 {new_id}). "
                                     f"자동 재시도하지 말고 단일 연결로 두 ID를 확인하세요: {exc}") from exc
                self.bus.write(new_id, 55, bytes((1,)))
                if self.bus.read_u8(new_id, 55) != 1:
                    raise ServoError(f"새 ID {new_id}는 확인했으나 EEPROM 재잠금 확인 실패")
                return self.state()
            if action == "torque":
                enabled = data.get("enabled") is True
                if enabled:
                    # 이전 목표 위치로 튀지 않도록 현재 위치를 목표로 넣고 토크를 켠다.
                    current = read_status(self.bus, self.servo_id)["position"]
                    if not 0 <= current <= 4095:
                        raise ValueError("원시 위치 범위를 벗어났습니다. 서보 모드를 확인하세요")
                    self.bus.set_torque(self.servo_id, False)
                    self.bus.write_position(self.servo_id, current, 50, 10)
                    self.touched.add(self.servo_id)
                self.bus.set_torque(self.servo_id, enabled)
                self.armed = enabled
                if not enabled:
                    self.touched.discard(self.servo_id)
            elif action == "move":
                if not self.armed:
                    raise ValueError("움직임을 허용하려면 토크 ON을 누르세요")
                ticks = int(data["ticks"])
                speed = int(data.get("speed", 50))
                if not 0 <= ticks <= 4095 or not 1 <= speed <= 200:
                    raise ValueError("위치 0..4095, 시험 속도 1..200 범위만 허용합니다")
                self.bus.write_position(self.servo_id, ticks, speed, 10)
            else:
                raise ValueError("지원하지 않는 명령")
            return self.state()

    def watchdog(self):
        while True:
            time.sleep(0.5)
            with self.lock:
                # 브라우저가 닫히거나 응답이 끊기면 이 UI가 켠 토크를 해제한다.
                if self.bus and self.touched and time.monotonic() - self.last_seen > 4:
                    try:
                        for servo_id in tuple(self.touched):
                            self.bus.set_torque(servo_id, False)
                        self.touched.clear()
                    except Exception as exc:
                        print(f"응답 중단 후 토크 해제 확인 실패: {exc}", flush=True)
                    self.armed = False


def make_handler(controller, token, page_name="web_ui.html"):
    class Handler(BaseHTTPRequestHandler):
        def send_json(self, status, data):
            payload = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            if self.path != "/":
                self.send_json(404, {"error": "경로 없음"})
                return
            html = Path(__file__).with_name(page_name).read_text(encoding="utf-8")
            payload = html.replace("__TOKEN__", token).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_POST(self):
            # 외부 페이지가 브라우저를 통해 모터 명령을 보내는 것을 차단한다.
            if not secrets.compare_digest(self.headers.get("X-Servo-Token", ""), token):
                self.send_json(403, {"error": "잘못된 세션"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 <= length <= 4096:
                    raise ValueError("요청 크기 초과")
                data = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(data, dict) or not self.path.startswith("/api/"):
                    raise ValueError("잘못된 요청")
                with controller.lock:
                    try:
                        result = controller.execute(self.path[5:], data)
                    except Exception as exc:
                        # 실패한 명령 뒤에 대기 중인 요청이 구동되기 전에 정리한다.
                        try:
                            controller.close()
                        except Exception as cleanup_error:
                            exc = ServoError(f"{exc}; {cleanup_error}")
                        failure = str(exc)
                    else:
                        failure = None
            except Exception as exc:
                with controller.lock:
                    try:
                        controller.close()
                    except Exception as cleanup_error:
                        exc = ServoError(f"{exc}; {cleanup_error}")
                failure = str(exc)
            if failure is None:
                self.send_json(200, result)
            else:
                self.send_json(400, {"error": failure})

        def log_message(self, *_args):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765, help="웹 서버 포트")
    parser.add_argument("--arm-test", action="store_true", help="보정된 ARM 6축 단발 시험 UI")
    parser.add_argument("--gazebo-goal", action="store_true",
                        help="Gazebo의 PRE_GRASP_HOLD 목표로 ARM을 시험")
    args = parser.parse_args()
    if args.gazebo_goal and not args.arm_test:
        parser.error("--gazebo-goal에는 --arm-test가 필요합니다")
    page_name = "web_ui.html"
    gazebo_subscription = nullcontext()
    if args.arm_test:
        try:
            from arm_trial import ArmTrial, DEFAULT_CONFIG
            controller = ArmTrial(DEFAULT_CONFIG, gazebo_goal=args.gazebo_goal)
            if args.gazebo_goal:
                from gazebo_goal import subscribe_gazebo_goal
                gazebo_subscription = subscribe_gazebo_goal(controller)
        except (ImportError, OSError, KeyError, TypeError, ValueError) as error:
            parser.error(str(error))
        page_name = "arm_trial.html"
    else:
        controller = Controller()
    # 현재 버전은 인증 없는 원격 노출을 피하고 localhost에서만 제공한다.
    server = ThreadingHTTPServer(("127.0.0.1", args.port),
                                 make_handler(controller, secrets.token_hex(32), page_name))
    try:
        with server, gazebo_subscription:
            threading.Thread(target=controller.watchdog, daemon=True).start()
            print(f"Gimbal Mani 실기체 UI: http://localhost:{args.port}", flush=True)
            try:
                server.serve_forever()
            finally:
                with controller.lock:
                    if args.arm_test:
                        controller.shutdown()
                    else:
                        controller.close()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
