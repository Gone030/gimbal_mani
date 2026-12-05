"""숄더 로테이션 궤적의 경계와 구간별 운동 조건을 확인한다."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from arm_rotation_profile import NANOSECONDS_PER_SECOND, PROFILE_STEP_NS, distance_profile


@pytest.mark.parametrize(('start', 'target', 'count', 'duration'), [
    (0.0, 7.0, 3, 0.20),
    (0.0, 171.0, 4, 1.44),
    (171.0, 0.0, 4, 1.44),
    (0.0, 28.0, 3, 0.40),
    (0.0, 28.000001, 4, 0.42),
])
def test_distance_profile(start, target, count, duration):
    speed, acceleration = 140.0, 700.0
    points = distance_profile(start, target, speed, acceleration)
    assert len(points) == count
    assert points[0].time_ns == 0
    assert points[0].position == start
    assert points[-1].position == target
    assert points[0].velocity == points[-1].velocity == 0.0
    assert points[-1].time_ns / NANOSECONDS_PER_SECOND == pytest.approx(duration)

    direction = 1 if target > start else -1
    for first, last in zip(points, points[1:]):
        elapsed_ns = last.time_ns - first.time_ns
        assert elapsed_ns >= PROFILE_STEP_NS
        elapsed = elapsed_ns / NANOSECONDS_PER_SECOND
        assert (last.position - first.position) * direction > 0.0
        assert first.velocity * direction >= 0.0
        assert last.velocity * direction >= 0.0
        assert max(abs(first.velocity), abs(last.velocity)) <= speed + 1e-9
        assert abs(last.velocity - first.velocity) / elapsed <= acceleration + 1e-9
        # 이 관계가 성립하면 위치·속도 3차 스플라인의 구간 가속도가 일정하다.
        assert last.position - first.position == pytest.approx(
            (first.velocity + last.velocity) * elapsed / 2,
        )


def test_same_position():
    points = distance_profile(1.0, 1.0, 140.0, 700.0)
    assert len(points) == 1
    assert (points[0].time_ns, points[0].position, points[0].velocity) == (0, 1.0, 0.0)


@pytest.mark.parametrize(('speed', 'acceleration'), [
    (0.0, 700.0), (-1.0, 700.0), (float('nan'), 700.0),
    (140.0, 0.0), (140.0, -1.0), (140.0, float('inf')),
    (1e-10, 700.0),
])
def test_invalid_limits(speed, acceleration):
    with pytest.raises(ValueError):
        distance_profile(0.0, 171.0, speed, acceleration)


def test_unrepresentable_duration():
    with pytest.raises(ValueError):
        distance_profile(0.0, 1e-300, 1e-320, 1e308)
