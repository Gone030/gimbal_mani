#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace gimbal_mani::hardware
{

constexpr double kSts3215TicksPerRevolution = 4096.0;
constexpr double kTwoPi = 2.0 * M_PI;

struct JointCalibration
{
    int servo_id{0};
    int home_tick{0};
    int direction{1};
    int min_tick{0};
    int max_tick{4095};
    double ros_home{0.0};
};

inline bool tick_in_range(int tick, const JointCalibration &calibration)
{
    if (tick < 0 || tick > 4095 || calibration.min_tick < 0 ||
        calibration.min_tick > 4095 || calibration.max_tick < 0 ||
        calibration.max_tick > 4095)
    {
        return false;
    }
    // 최소값이 최대값보다 크면 4095→0을 통과하는 구간이다.
    return calibration.min_tick <= calibration.max_tick
        ? tick >= calibration.min_tick && tick <= calibration.max_tick
        : tick >= calibration.min_tick || tick <= calibration.max_tick;
}

inline int unwrapped_tick(int tick, const JointCalibration &calibration)
{
    return calibration.min_tick > calibration.max_tick && tick < calibration.min_tick
        ? tick + 4096 : tick;
}

inline std::optional<int> radians_to_ticks(
    double radians,
    const JointCalibration &calibration)
{
    if (!std::isfinite(radians) ||
        (calibration.direction != 1 && calibration.direction != -1) ||
        !std::isfinite(calibration.ros_home) ||
        !tick_in_range(calibration.home_tick, calibration))
    {
        return std::nullopt;
    }

    const double delta_ticks =
        static_cast<double>(calibration.direction) *
        (radians - calibration.ros_home) *
        kSts3215TicksPerRevolution / kTwoPi;
    const double target = unwrapped_tick(calibration.home_tick, calibration) + delta_ticks;
    const int upper = calibration.max_tick +
        (calibration.min_tick > calibration.max_tick ? 4096 : 0);
    // 제한 검사 전에 순환시키면 한 바퀴 밖의 위험 명령도 통과하므로 먼저 검사한다.
    if (!std::isfinite(target) || target < calibration.min_tick || target > upper)
    {
        return std::nullopt;
    }
    return static_cast<int>(std::lround(target)) % 4096;
}

inline double ticks_to_radians(int tick, const JointCalibration &calibration)
{
    if (!tick_in_range(tick, calibration) ||
        !tick_in_range(calibration.home_tick, calibration) ||
        !std::isfinite(calibration.ros_home) ||
        (calibration.direction != 1 && calibration.direction != -1))
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double delta_ticks = static_cast<double>(
        unwrapped_tick(tick, calibration) - unwrapped_tick(calibration.home_tick, calibration));
    return calibration.ros_home +
           static_cast<double>(calibration.direction) *
               delta_ticks * kTwoPi / kSts3215TicksPerRevolution;
}

}
