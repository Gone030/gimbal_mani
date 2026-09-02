#!/usr/bin/env python3
"""STS3215 single-servo bring-up tool for a FEETECH URT-1 adapter.

The default operations are read-only. Motion and torque writes require an
explicit safety acknowledgement so this utility cannot move a servo by
accident.
"""

from __future__ import annotations

import argparse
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
    """Raised for serial-bus protocol or device errors."""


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

        length = len(parameters) + 2
        body = bytes((servo_id, length, instruction)) + parameters
        packet = HEADER + body + bytes((checksum(body),))

        self._serial.reset_input_buffer()
        self._serial.write(packet)
        self._serial.flush()
        return self._read_status(servo_id)

    def _write_without_status(self, servo_id: int, address: int, data: bytes) -> None:
        parameters = bytes((address,)) + data
        length = len(parameters) + 2
        body = bytes((servo_id, length, INST_WRITE)) + parameters
        packet = HEADER + body + bytes((checksum(body),))

        self._serial.reset_input_buffer()
        self._serial.write(packet)
        self._serial.flush()

    def _read_status(self, expected_id: int) -> StatusPacket:
        deadline = time.monotonic() + self._timeout
        header_state = 0

        while time.monotonic() < deadline:
            byte = self._serial.read(1)
            if not byte:
                continue
            if header_state == 0:
                header_state = 1 if byte == b"\xff" else 0
            elif byte == b"\xff":
                break
            else:
                header_state = 0
        else:
            raise ServoError("timed out waiting for a status packet")

        prefix = self._read_exact(2, deadline)
        servo_id, length = prefix
        if length < 2:
            raise ServoError(f"invalid status-packet length: {length}")

        payload = self._read_exact(length, deadline)
        error = payload[0]
        parameters = payload[1:-1]
        received_checksum = payload[-1]
        expected_checksum = checksum(bytes((servo_id, length)) + payload[:-1])

        if servo_id != expected_id:
            raise ServoError(f"received servo ID {servo_id}, expected {expected_id}")
        if received_checksum != expected_checksum:
            raise ServoError(
                f"checksum mismatch: received 0x{received_checksum:02x}, "
                f"expected 0x{expected_checksum:02x}"
            )
        if error:
            raise ServoError(f"servo returned error byte 0x{error:02x}")
        return StatusPacket(servo_id, error, parameters)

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
        # STS servos may be configured not to return status packets for writes.
        # Verify writes through a following read instead of waiting for a reply.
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


def run_torque(args: argparse.Namespace) -> int:
    require_write_confirmation(args)
    with STS3215Bus(args.port, args.baudrate, args.timeout) as bus:
        bus.ping(args.servo_id)
        bus.set_torque(args.servo_id, args.state == "on")
        print(f"torque {args.state}: servo {args.servo_id}")
    return 0


def run_move_relative(args: argparse.Namespace) -> int:
    require_write_confirmation(args)
    if abs(args.degrees) > MAX_RELATIVE_DEGREES:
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

        print(f"current: {current} tick ({ticks_to_degrees(current):.2f} deg raw)")
        print(f"target:  {target} tick ({ticks_to_degrees(target):.2f} deg raw)")
        bus.set_torque(args.servo_id, True)
        bus.write_position(args.servo_id, target, args.speed, args.acceleration)

        deadline = time.monotonic() + args.wait
        while time.monotonic() < deadline:
            position = bus.read_u16(args.servo_id, ADDR_PRESENT_POSITION)
            moving = bus.read_u8(args.servo_id, ADDR_MOVING)
            print(
                f"position: {position} tick ({ticks_to_degrees(position):.2f} deg raw), "
                f"moving={bool(moving)}"
            )
            if not moving:
                break
            time.sleep(0.1)

        final_position = bus.read_u16(args.servo_id, ADDR_PRESENT_POSITION)
        print(f"final:   {final_position} tick ({ticks_to_degrees(final_position):.2f} deg raw)")
        print("torque remains enabled; use the torque-off command when it is mechanically safe")
    return 0


def add_bus_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--port", required=True, help="URT-1 serial port, e.g. /dev/ttyUSB0")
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
    move_parser.set_defaults(handler=run_move_relative)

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
