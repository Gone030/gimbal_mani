#pragma once

#include <cmath>
#include <cstdint>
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

inline std::optional<int> radians_to_ticks(
    double radians,
    const JointCalibration &calibration)
{
    if (!std::isfinite(radians) ||
        (calibration.direction != 1 && calibration.direction != -1) ||
        calibration.min_tick > calibration.max_tick)
    {
        return std::nullopt;
    }

    const double delta_ticks =
        static_cast<double>(calibration.direction) *
        (radians - calibration.ros_home) *
        kSts3215TicksPerRevolution / kTwoPi;
    const int tick = static_cast<int>(std::lround(calibration.home_tick + delta_ticks));

    if (tick < calibration.min_tick || tick > calibration.max_tick)
    {
        return std::nullopt;
    }
    return tick;
}

inline double ticks_to_radians(int tick, const JointCalibration &calibration)
{
    const double delta_ticks = static_cast<double>(tick - calibration.home_tick);
    return calibration.ros_home +
           static_cast<double>(calibration.direction) *
               delta_ticks * kTwoPi / kSts3215TicksPerRevolution;
}

}
