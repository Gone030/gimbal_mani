#!/usr/bin/env python3
"""FEETECH URT-1 어댑터용 STS3215 단일 서보 시험 도구.

기본 동작은 읽기 전용이다. 서보가 의도하지 않게 움직이지 않도록 위치 및
토크 쓰기에는 명시적인 안전 확인 인자가 필요하다.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from typing import Iterable

import serial
from serial.tools import list_ports


HEADER = b"\xff\xff"
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83
BROADCAST_ID = 0xFE

ADDR_MODEL = 3
ADDR_TORQUE_ENABLE = 40
ADDR_ACCELERATION = 41
ADDR_GOAL_POSITION = 42
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_SPEED = 58
ADDR_PRESENT_LOAD = 60
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_MOVING = 66
ADDR_PRESENT_CURRENT = 69

TICKS_PER_REVOLUTION = 4096
MIN_POSITION_TICK = 0
MAX_POSITION_TICK = TICKS_PER_REVOLUTION - 1
MAX_RELATIVE_DEGREES = 10.0


class ServoError(RuntimeError):
    """시리얼 버스 프로토콜 또는 장치 오류를 나타낸다."""


@dataclass(frozen=True)
class StatusPacket:
    servo_id: int
    error: int
    parameters: bytes


def checksum(values: Iterable[int]) -> int:
    return (~sum(values)) & 0xFF


def u16_le(data: bytes) -> int:
    if len(data) != 2:
        raise ValueError(f"expected two bytes, got {len(data)}")
    return data[0] | (data[1] << 8)


def ticks_to_degrees(ticks: int) -> float:
    return ticks * 360.0 / TICKS_PER_REVOLUTION


def degrees_to_ticks(degrees: float) -> int:
    return round(degrees * TICKS_PER_REVOLUTION / 360.0)


class STS3215Bus:
    def __init__(self, port: str, baudrate: int, timeout: float) -> None:
        self._serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=min(timeout, 0.02),
            write_timeout=timeout,
            exclusive=True,
        )
        self._timeout = timeout

    def close(self) -> None:
        if self._serial.is_open:
            self._serial.close()

    def __enter__(self) -> "STS3215Bus":
        return self

    def __exit__(self, _exc_type, _exc, _traceback) -> None:
        self.close()

    def _request(self, servo_id: int, instruction: int, parameters: bytes) -> StatusPacket:
        if not 0 <= servo_id <= 253:
            raise ValueError("servo ID must be in the range 0..253")

        self._send_packet(servo_id, instruction, parameters)
        expected_size = parameters[1] if instruction == INST_READ else 0
        return self._read_status(servo_id, expected_size)

    def _send_packet(self, servo_id: int, instruction: int, parameters: bytes) -> None:
        length = len(parameters) + 2
        body = bytes((servo_id, length, instruction)) + parameters
        packet = HEADER + body + bytes((checksum(body),))

        self._serial.reset_input_buffer()
        if self._serial.write(packet) != len(packet):
            raise ServoError("incomplete STS3215 packet write")
        self._serial.flush()

    def _write_without_status(self, servo_id: int, address: int, data: bytes) -> None:
        self._send_packet(servo_id, INST_WRITE, bytes((address,)) + data)

    def _read_status(self, expected_id: int, expected_size: int = 0) -> StatusPacket:
        deadline = time.monotonic() + self._timeout
        for _ in range(32):
            header_state = 0
            while time.monotonic() < deadline:
                byte = self._serial.read(1)
                if not byte:
                    continue
                if header_state and byte == b"\xff":
                    break
                header_state = int(byte == b"\xff")
            else:
                raise ServoError("timed out waiting for a status packet")
            servo_id, length = self._read_exact(2, deadline)
            if length < 2:
                raise ServoError(f"invalid status-packet length: {length}")
            payload = self._read_exact(length, deadline)
            error, parameters = payload[0], payload[1:-1]
            if payload[-1] != checksum(bytes((servo_id, length)) + payload[:-1]):
                raise ServoError("status checksum mismatch")
            # 늦은 다른 ID 패킷과 읽기 전에 남은 쓰기 응답은 끝까지 소비한다.
            if servo_id != expected_id:
                continue
            if error:
                raise ServoError(f"servo returned error byte 0x{error:02x}")
            if len(parameters) != expected_size:
                continue
            return StatusPacket(servo_id, error, parameters)
        raise ServoError("too many unrelated status packets")

    def _read_exact(self, size: int, deadline: float) -> bytes:
        result = bytearray()
        while len(result) < size and time.monotonic() < deadline:
            chunk = self._serial.read(size - len(result))
            if chunk:
                result.extend(chunk)
        if len(result) != size:
            raise ServoError(f"short status packet: expected {size} bytes, got {len(result)}")
        return bytes(result)

    def ping(self, servo_id: int) -> None:
        self._request(servo_id, INST_PING, b"")

    def read(self, servo_id: int, address: int, size: int) -> bytes:
        response = self._request(servo_id, INST_READ, bytes((address, size)))
        if len(response.parameters) != size:
            raise ServoError(
                f"register read returned {len(response.parameters)} bytes, expected {size}"
            )
        return response.parameters

    def read_u8(self, servo_id: int, address: int) -> int:
        return self.read(servo_id, address, 1)[0]

    def read_u16(self, servo_id: int, address: int) -> int:
        return u16_le(self.read(servo_id, address, 2))

    def write(self, servo_id: int, address: int, data: bytes) -> None:
        # 쓰기 응답을 보내지 않도록 설정된 서보가 있으므로 다음 읽기로 결과를 검증한다.
        self._write_without_status(servo_id, address, data)
        time.sleep(0.03)

    def set_torque(self, servo_id: int, enabled: bool) -> None:
        value = 1 if enabled else 0
        self.write(servo_id, ADDR_TORQUE_ENABLE, bytes((value,)))
        actual = self.read_u8(servo_id, ADDR_TORQUE_ENABLE)
        if actual != value:
            raise ServoError(f"torque write verification failed: expected {value}, got {actual}")

    def write_position(self, servo_id: int, position: int, speed: int, acceleration: int) -> None:
        if not MIN_POSITION_TICK <= position <= MAX_POSITION_TICK:
            raise ValueError(f"position must be in {MIN_POSITION_TICK}..{MAX_POSITION_TICK}")
        if not 1 <= speed <= 3400:
            raise ValueError("speed must be in 1..3400; zero means unlimited and is prohibited")
        if not 1 <= acceleration <= 254:
            raise ValueError("acceleration must be in 1..254; zero is prohibited")

        payload = bytes(
            (
                acceleration,
                position & 0xFF,
                (position >> 8) & 0xFF,
                0,
                0,
                speed & 0xFF,
                (speed >> 8) & 0xFF,
            )
        )
        self.write(servo_id, ADDR_ACCELERATION, payload)

    def sync_write_positions(self, positions: dict[int, int]) -> None:
        if not 1 <= len(positions) <= (255 - 4) // 3:
            raise ValueError("동기 위치 전송의 서보 개수가 유효하지 않습니다")
        parameters = bytearray((ADDR_GOAL_POSITION, 2))
        for servo_id, tick in positions.items():
            if not 0 <= servo_id <= 253 or not MIN_POSITION_TICK <= tick <= MAX_POSITION_TICK:
                raise ValueError("동기 위치 전송의 서보 ID 또는 목표 틱이 유효하지 않습니다")
            parameters.append(servo_id)
            parameters.extend(tick.to_bytes(2, "little"))
        # 브로드캐스트 쓰기의 결과는 호출자가 각 서보의 목표 레지스터에서 확인한다.
        self._send_packet(BROADCAST_ID, INST_SYNC_WRITE, bytes(parameters))


def print_ports() -> int:
    ports = list(list_ports.comports())
    if not ports:
        print("사용 가능한 시리얼 포트를 찾지 못했습니다.")
        print("WSL에서 URT-1이 연결되었는지 확인하세요.")
        return 1

    for port in ports:
        print(f"{port.device}: {port.description} [{port.hwid}]")
    return 0


def read_status(bus: STS3215Bus, servo_id: int) -> dict[str, int]:
    bus.ping(servo_id)
    return {
        "model": bus.read_u16(servo_id, ADDR_MODEL),
        "position": bus.read_u16(servo_id, ADDR_PRESENT_POSITION),
        "speed_raw": bus.read_u16(servo_id, ADDR_PRESENT_SPEED),
        "load_raw": bus.read_u16(servo_id, ADDR_PRESENT_LOAD),
        "voltage_raw": bus.read_u8(servo_id, ADDR_PRESENT_VOLTAGE),
        "temperature": bus.read_u8(servo_id, ADDR_PRESENT_TEMPERATURE),
        "moving": bus.read_u8(servo_id, ADDR_MOVING),
        "current_raw": bus.read_u16(servo_id, ADDR_PRESENT_CURRENT),
        "torque_enabled": bus.read_u8(servo_id, ADDR_TORQUE_ENABLE),
    }


def print_status(servo_id: int, status: dict[str, int]) -> None:
    position = status["position"]
    print(f"servo_id:       {servo_id}")
    print(f"model_number:   {status['model']}")
    print(f"position:       {position} tick ({ticks_to_degrees(position):.2f} deg raw)")
    print(f"speed_raw:      {status['speed_raw']}")
    print(f"load_raw:       {status['load_raw']}")
    print(f"voltage:        {status['voltage_raw'] * 0.1:.1f} V")
    print(f"temperature:    {status['temperature']} degC")
    print(f"current_raw:    {status['current_raw']}")
    print(f"moving:         {bool(status['moving'])}")
    print(f"torque_enabled: {bool(status['torque_enabled'])}")


def require_write_confirmation(args: argparse.Namespace) -> None:
    if not args.confirm_detached:
        raise ServoError(
            "write command blocked: reconnect a single unloaded servo and add "
            "--confirm-detached"
        )


def run_read(args: argparse.Namespace) -> int:
    with STS3215Bus(args.port, args.baudrate, args.timeout) as bus:
        print_status(args.servo_id, read_status(bus, args.servo_id))
    return 0


def read_tick_lines(bus: STS3215Bus, ids: Iterable[int]) -> tuple[list[str], bool]:
    lines = []
    failed = False
    for sid in ids:
        try:
            tick = bus.read_u16(sid, ADDR_PRESENT_POSITION)
            if not MIN_POSITION_TICK <= tick <= MAX_POSITION_TICK:
                raise ServoError(f"원시 위치 {tick}이 0..4095 범위 밖임")
            position = f"{tick:4d} tick"
        except (ServoError, serial.SerialException) as exc:
            position = f"위치 읽기 실패 ({exc})"
            failed = True
        try:
            torque = bus.read_u8(sid, ADDR_TORQUE_ENABLE)
            if torque not in (0, 1):
                raise ServoError(f"토크 상태 값 {torque}이 유효하지 않음")
            torque_status = "ON" if torque else "OFF"
        except (ServoError, serial.SerialException) as exc:
            torque_status = f"확인 실패 ({exc})"
            failed = True
        lines.append(f"ID {sid:3d}  {position}  토크 {torque_status}")
    return lines, failed


def run_read_ticks(args: argparse.Namespace) -> int:
    if len(set(args.ids)) != len(args.ids) or any(not 0 <= sid <= 253 for sid in args.ids):
        raise ValueError("서보 ID는 중복 없이 0..253이어야 한다")
    live_terminal = args.watch and sys.stdout.isatty()
    with STS3215Bus(args.port, args.baudrate, args.timeout) as bus:
        while True:
            start = time.monotonic()
            lines, failed = read_tick_lines(bus, args.ids)
            if not args.watch:
                print("\n".join(lines))
                return 1 if failed else 0
            frame = "\n".join(["현재 위치 및 토크 상태 (Ctrl+C로 종료)", *lines])
            if live_terminal:
                # 같은 화면에서 값을 갱신하고 이전 오류 메시지의 잔여 문자를 지운다.
                frame = "\x1b[H" + "\x1b[K\n".join(frame.splitlines()) + "\x1b[K\x1b[J"
            print(frame, end="\n" if live_terminal else "\n\n", flush=True)
            time.sleep(max(0.0, 0.2 - (time.monotonic() - start)))


def run_torque(args: argparse.Namespace) -> int:
    require_write_confirmation(args)
    with STS3215Bus(args.port, args.baudrate, args.timeout) as bus:
        bus.ping(args.servo_id)
        bus.set_torque(args.servo_id, args.state == "on")
        print(f"torque {args.state}: servo {args.servo_id}")
    return 0


def run_move_relative(args: argparse.Namespace) -> int:
    require_write_confirmation(args)
    if not math.isfinite(args.degrees) or abs(args.degrees) > MAX_RELATIVE_DEGREES:
        raise ServoError(
            f"relative move is limited to +/-{MAX_RELATIVE_DEGREES:.1f} degrees"
        )

    with STS3215Bus(args.port, args.baudrate, args.timeout) as bus:
        before = read_status(bus, args.servo_id)
        current = before["position"]
        delta = degrees_to_ticks(args.degrees)
        target = current + delta
        if not MIN_POSITION_TICK <= target <= MAX_POSITION_TICK:
            raise ServoError(
                f"target {target} tick is outside {MIN_POSITION_TICK}..{MAX_POSITION_TICK}"
            )

        move_to_target(bus, args, current, target)
    return 0


def move_to_target(bus: STS3215Bus, args: argparse.Namespace, current: int, target: int) -> None:
    # 잘못된 입력은 토크나 위치를 쓰기 전에 차단한다.
    if not MIN_POSITION_TICK <= target <= MAX_POSITION_TICK:
        raise ValueError("목표 위치는 0..4095 tick이어야 한다")
    if not 1 <= args.speed <= 3400 or not 1 <= args.acceleration <= 254:
        raise ValueError("속도는 1..3400, 가속도는 1..254이어야 한다")
    if not math.isfinite(args.wait) or args.wait <= 0:
        raise ValueError("대기 시간은 유한한 양수이어야 한다")
    print(f"current: {current} tick ({ticks_to_degrees(current):.2f} deg raw)")
    print(f"target:  {target} tick ({ticks_to_degrees(target):.2f} deg raw)")
    reached = False
    try:
        # 이전 목표로 움직이지 않도록 토크를 끄고 새 목표를 먼저 기록한다.
        bus.set_torque(args.servo_id, False)
        bus.write_position(args.servo_id, target, args.speed, args.acceleration)
        bus.set_torque(args.servo_id, True)
        deadline = time.monotonic() + args.wait
        while time.monotonic() < deadline:
            position = bus.read_u16(args.servo_id, ADDR_PRESENT_POSITION)
            moving = bus.read_u8(args.servo_id, ADDR_MOVING)
            print(
                f"position: {position} tick ({ticks_to_degrees(position):.2f} deg raw), "
                f"moving={bool(moving)}"
            )
            if not moving and abs(position - target) <= 5:
                reached = True
                break
            time.sleep(0.5)

        final_position = bus.read_u16(args.servo_id, ADDR_PRESENT_POSITION)
        print(f"final:   {final_position} tick ({ticks_to_degrees(final_position):.2f} deg raw)")
        if not reached:
            raise ServoError("목표 위치 도달 시간이 초과됐다")
    finally:
        # 실패나 사용자 중단 시에는 토크를 해제한다. 정상 완료 시에는 옵션을 따른다.
        if not reached or args.release_torque:
            bus.set_torque(args.servo_id, False)
            print("torque_enabled: False (해제 확인)")
        else:
            print("토크 유지 중: 해제하려면 torque off를 실행한다")


def run_move_absolute(args: argparse.Namespace) -> int:
    require_write_confirmation(args)
    with STS3215Bus(args.port, args.baudrate, args.timeout) as bus:
        before = read_status(bus, args.servo_id)
        move_to_target(bus, args, before["position"], args.ticks)
    return 0


def add_bus_arguments(parser: argparse.ArgumentParser, *, single_id: bool = True) -> None:
    parser.add_argument("--port", required=True, help="URT-1 serial port, e.g. /dev/ttyUSB0")
    if single_id:
        parser.add_argument("--id", dest="servo_id", type=int, required=True, help="single servo ID")
    parser.add_argument("--baudrate", type=int, default=1_000_000)
    parser.add_argument("--timeout", type=float, default=0.25)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    ports_parser = subparsers.add_parser("list-ports", help="list serial ports (read-only)")
    ports_parser.set_defaults(handler=lambda _args: print_ports())

    read_parser = subparsers.add_parser("read", help="read one servo status (read-only)")
    add_bus_arguments(read_parser)
    read_parser.set_defaults(handler=run_read)

    ticks_parser = subparsers.add_parser("read-ticks", help="ID별 원시 위치 tick과 토크 상태 읽기")
    add_bus_arguments(ticks_parser, single_id=False)
    ticks_parser.add_argument(
        "--ids", nargs="+", type=int, default=list(range(1, 7)), help="조회할 ID 목록 (기본 1~6)"
    )
    ticks_parser.add_argument("--watch", action="store_true", help="현재 tick을 약 0.2초 간격으로 갱신")
    ticks_parser.set_defaults(handler=run_read_ticks)

    torque_parser = subparsers.add_parser("torque", help="enable or disable servo torque")
    add_bus_arguments(torque_parser)
    torque_parser.add_argument("state", choices=("on", "off"))
    torque_parser.add_argument("--confirm-detached", action="store_true")
    torque_parser.set_defaults(handler=run_torque)

    move_parser = subparsers.add_parser(
        "move-relative", help="move at most 10 degrees from the measured position"
    )
    add_bus_arguments(move_parser)
    move_parser.add_argument("--degrees", type=float, required=True)
    move_parser.add_argument("--speed", type=int, default=100)
    move_parser.add_argument("--acceleration", type=int, default=10)
    move_parser.add_argument("--wait", type=float, default=3.0)
    move_parser.add_argument("--confirm-detached", action="store_true")
    move_parser.add_argument("--release-torque", action="store_true", help="정상 이동 후 토크 해제")
    move_parser.set_defaults(handler=run_move_relative)

    absolute_parser = subparsers.add_parser("move-absolute", help="절대 원시 위치로 이동 (중앙: 2048 tick)")
    add_bus_arguments(absolute_parser)
    absolute_parser.add_argument("--ticks", type=int, required=True)
    absolute_parser.add_argument("--speed", type=int, default=100)
    absolute_parser.add_argument("--acceleration", type=int, default=10)
    absolute_parser.add_argument("--wait", type=float, default=30.0)
    absolute_parser.add_argument("--confirm-detached", action="store_true")
    absolute_parser.add_argument("--release-torque", action="store_true", help="정상 이동 후 토크 해제")
    absolute_parser.set_defaults(handler=run_move_absolute)

    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        return args.handler(args)
    except (ServoError, serial.SerialException, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
