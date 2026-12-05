"""실기체와 Gazebo의 관절 상태를 같은 순서와 단위로 읽는다."""

from dataclasses import dataclass
import math
import time


ARM_JOINTS = (
    'Shoulder_Rotation', 'Shoulder_Pitch', 'Elbow', 'Wrist_Pitch', 'Wrist_Roll', 'Gripper',
)
TICK_RAD = math.tau / 4096.0


@dataclass(frozen=True)
class JointSample:
    received_at: float
    positions: tuple[float, ...]
    velocities: tuple[float | None, ...]


def read_joint_sample(message):
    if len(message.name) != len(message.position):
        return None
    indices = {name: index for index, name in enumerate(message.name)}
    if len(indices) != len(message.name) or any(name not in indices for name in ARM_JOINTS):
        return None
    order = [indices[name] for name in ARM_JOINTS]
    positions = tuple(message.position[index] for index in order)
    if not all(math.isfinite(value) for value in positions):
        return None
    velocities = tuple(
        message.velocity[index] if index < len(message.velocity)
        and math.isfinite(message.velocity[index]) else None for index in order
    )
    # Gazebo와 실기체의 헤더 시계가 달라 PC 수신 시간을 쓴다.
    return JointSample(time.monotonic(), positions, velocities)
