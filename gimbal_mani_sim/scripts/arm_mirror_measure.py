#!/usr/bin/env python3
"""ARM 미러 명령과 양쪽 관절 상태를 구독하여 추종 오차를 기록한다."""

import argparse
from collections import deque
import csv
from dataclasses import dataclass
import math
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from arm_feedback import ARM_JOINTS, read_joint_sample


SETTLE_WINDOW_SECONDS = 2.0
MOTION_ONSET_DEG = 0.25


@dataclass
class JointStats:
    real_start: float | None
    sim_start: float | None
    real_onset: float | None = None
    sim_onset: float | None = None
    peak: float = 0.0
    sum_squared: float = 0.0
    last_real_error: float = math.nan
    last_sim_error: float = math.nan

    def add(self, real, sim, goal, real_time, sim_time, start):
        delta = real - sim
        self.peak = max(self.peak, abs(delta))
        self.sum_squared += delta * delta
        self.last_real_error = real - goal
        self.last_sim_error = sim - goal
        if (self.real_onset is None and self.real_start is not None and real_time >= start
                and abs(real - self.real_start) >= MOTION_ONSET_DEG):
            self.real_onset = real_time - start
        if (self.sim_onset is None and self.sim_start is not None and sim_time >= start
                and abs(sim - self.sim_start) >= MOTION_ONSET_DEG):
            self.sim_onset = sim_time - start


class MirrorMeasure(Node):
    def __init__(self, stream, max_skew_ms):
        super().__init__('arm_mirror_measure')
        self.stream = stream
        self.writer = csv.writer(stream)
        self.writer.writerow(('command', 'elapsed_sec', 'joint', 'real_deg', 'gazebo_deg', 'goal_deg',
                              'real_minus_gazebo_deg', 'real_deg_s', 'gazebo_deg_s',
                              'real_minus_gazebo_receipt_ms'))
        self.max_skew = max_skew_ms / 1000.0
        self.real_sample = None
        self.sim_samples = deque(maxlen=128)
        self.pending_real = deque(maxlen=128)
        self.active = False
        self.command = 0
        self.create_subscription(JointState, '/real/joint_states', self.on_real, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_sim, qos_profile_sensor_data)
        self.create_subscription(JointTrajectory, '/real/arm/trajectory_cmd', self.on_command, 10)
        self.create_timer(0.1, self.check_end)

    def on_command(self, message):
        if len(message.points) != 1 or tuple(message.joint_names) != ARM_JOINTS:
            return
        point = message.points[0]
        if len(point.positions) != len(ARM_JOINTS) or not all(map(math.isfinite, point.positions)):
            return
        goal = tuple(map(math.degrees, point.positions))
        duration = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
        if duration <= 0.0:
            return
        if self.active and goal == self.goal and duration == self.duration:
            return
        self.finish()
        self.command += 1
        self.goal, self.duration = goal, duration
        self.started_at = time.monotonic()
        self.ends_at = self.started_at + duration + SETTLE_WINDOW_SECONDS
        self.count = self.skipped = 0
        self.pending_real.clear()
        sim = self.sim_samples[-1] if self.sim_samples else None
        self.stats = []
        for index in range(len(ARM_JOINTS)):
            starts = [math.degrees(sample.positions[index])
                      if sample and self.started_at - sample.received_at <= 0.5 else None
                      for sample in (self.real_sample, sim)]
            self.stats.append(JointStats(*starts))
        self.active = True
        self.get_logger().info(f'명령 {self.command} 기록 시작 ({duration:g}초 궤적)')

    def on_real(self, message):
        self.real_sample = read_joint_sample(message)
        if self.active and self.real_sample:
            if len(self.pending_real) == self.pending_real.maxlen:
                self.skipped += 1
            self.pending_real.append(self.real_sample)

    def on_sim(self, message):
        sim = read_joint_sample(message)
        if not sim:
            return
        self.sim_samples.append(sim)
        # 실기체 샘플 뒤에 온 Gazebo 샘플까지 보고, 전후 수신 시간 중 가까운 쪽을 고른다.
        while self.pending_real:
            real = self.pending_real.popleft()
            closest = min(self.sim_samples, key=lambda sample: abs(sample.received_at - real.received_at))
            if abs(closest.received_at - real.received_at) <= self.max_skew:
                self.record(real, closest)
            else:
                self.skipped += 1

    def record(self, real, sim):
        if real.received_at > self.ends_at:
            return
        self.count += 1
        elapsed = real.received_at - self.started_at
        skew = (real.received_at - sim.received_at) * 1000.0
        for index, name in enumerate(ARM_JOINTS):
            real_deg, sim_deg = math.degrees(real.positions[index]), math.degrees(sim.positions[index])
            speeds = [math.degrees(velocity) if velocity is not None else None
                      for velocity in (real.velocities[index], sim.velocities[index])]
            goal = self.goal[index]
            self.writer.writerow((self.command, elapsed, name, real_deg, sim_deg, goal,
                                  real_deg - sim_deg, *speeds, skew))
            self.stats[index].add(real_deg, sim_deg, goal, real.received_at, sim.received_at, self.started_at)

    def check_end(self):
        if self.active and time.monotonic() >= self.ends_at:
            self.finish()

    def finish(self):
        if not self.active:
            return
        self.active = False
        self.skipped += len(self.pending_real)
        self.pending_real.clear()
        self.stream.flush()
        print(f'명령 {self.command} | 비교 {self.count}쌍, 제외 {self.skipped}쌍', flush=True)
        if not self.count:
            return
        for name, stat in zip(ARM_JOINTS, self.stats):
            rms = math.sqrt(stat.sum_squared / self.count)
            lag = ('—' if stat.real_onset is None or stat.sim_onset is None
                   else f'{(stat.real_onset - stat.sim_onset) * 1000.0:+.0f} ms')
            print(f'{name:18} 최대 {stat.peak:.2f}°  RMS {rms:.2f}°  '
                  f'마지막 목표 오차 실기체 {stat.last_real_error:+.2f}°, Gazebo {stat.last_sim_error:+.2f}°  '
                  f'움직임 시작 차이 {lag}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='arm_mirror_measure.csv', help='새 CSV 파일 경로')
    parser.add_argument('--max-skew-ms', type=float, default=25.0, help='짝지을 샘플의 최대 수신 시간차')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if not math.isfinite(args.max_skew_ms) or args.max_skew_ms <= 0.0:
        parser.error('--max-skew-ms에는 양수를 입력하세요.')

    with open(args.output, 'x', newline='', encoding='utf-8') as stream:
        rclpy.init()
        node = MirrorMeasure(stream, args.max_skew_ms)
        node.get_logger().info(f'미러 명령과 상태를 구독합니다. CSV {args.output}')
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.finish()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
