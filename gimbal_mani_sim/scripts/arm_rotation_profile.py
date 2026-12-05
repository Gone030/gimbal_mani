"""위치와 속도 경계점으로 한 축의 가감속 궤적을 계산한다."""

from dataclasses import dataclass
import math


NANOSECONDS_PER_SECOND = 1_000_000_000
ROS_DURATION_LIMIT_SECONDS = 2 ** 31
PROFILE_STEP_NS = 20_000_000


@dataclass(frozen=True)
class ProfilePoint:
    time_ns: int
    position: float
    velocity: float


def distance_profile(
        start: float, target: float, max_speed: float, max_acceleration: float) -> list[ProfilePoint]:
    """같은 단위의 위치·속도·가속도로 정지에서 정지까지의 경계점을 만든다."""
    if not all(math.isfinite(value) and value > 0 for value in (max_speed, max_acceleration)):
        raise ValueError('궤적 속도와 가속도 한계는 유한한 양수여야 합니다.')
    distance = abs(target - start)
    if not math.isfinite(distance):
        raise ValueError('궤적 이동 거리는 유한해야 합니다.')
    points = [ProfilePoint(0, start, 0.0)]
    if distance == 0.0:
        return points

    direction = math.copysign(1.0, target - start)
    ramp_seconds = math.sqrt(distance) / math.sqrt(max_acceleration)
    speed_limited_ramp = max_speed / max_acceleration
    cruise_seconds = 0.0
    if ramp_seconds > speed_limited_ramp:
        ramp_seconds = speed_limited_ramp
        cruise_seconds = max(0.0, distance / max_speed - ramp_seconds)
    if not 2 * ramp_seconds + cruise_seconds < ROS_DURATION_LIMIT_SECONDS:
        raise ValueError('궤적 시간이 ROS 메시지 범위를 벗어났습니다.')

    # 구간을 실기체 제어 주기(20ms) 단위로 올림한 뒤 최고 속도를 다시 계산한다.
    steps_per_second = NANOSECONDS_PER_SECOND / PROFILE_STEP_NS
    ramp_ns = max(1, math.ceil(ramp_seconds * steps_per_second)) * PROFILE_STEP_NS
    cruise_ns = math.ceil(cruise_seconds * steps_per_second) * PROFILE_STEP_NS
    end_ns = 2 * ramp_ns + cruise_ns
    if end_ns >= ROS_DURATION_LIMIT_SECONDS * NANOSECONDS_PER_SECOND:
        raise ValueError('궤적 시간이 ROS 메시지 범위를 벗어났습니다.')
    velocity = direction * distance / ((ramp_ns + cruise_ns) / NANOSECONDS_PER_SECOND)
    ramp_delta = velocity * (ramp_ns / NANOSECONDS_PER_SECOND) / 2

    # 각 구간의 이동량은 양 끝 속도의 평균×시간이다. ROS의 3차 보간이 등가속을 재현한다.
    points.append(ProfilePoint(ramp_ns, start + ramp_delta, velocity))
    if cruise_ns:
        points.append(ProfilePoint(ramp_ns + cruise_ns, target - ramp_delta, velocity))
    points.append(ProfilePoint(end_ns, target, 0.0))
    return points
