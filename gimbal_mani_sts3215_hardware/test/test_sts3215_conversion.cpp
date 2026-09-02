#include <gtest/gtest.h>

#include <cmath>

#include "gimbal_mani/hardware/sts3215_conversion.hpp"

namespace
{

using gimbal_mani::hardware::JointCalibration;
using gimbal_mani::hardware::radians_to_ticks;
using gimbal_mani::hardware::ticks_to_radians;

TEST(Sts3215Conversion, HomeRadianMapsToHomeTick)
{
    const JointCalibration calibration{1, 2048, 1, 1000, 3000, -0.5 * M_PI};
    ASSERT_EQ(radians_to_ticks(-0.5 * M_PI, calibration), 2048);
}

TEST(Sts3215Conversion, DirectionChangesTickSign)
{
    const JointCalibration positive{1, 2048, 1, 0, 4095, 0.0};
    const JointCalibration negative{1, 2048, -1, 0, 4095, 0.0};

    ASSERT_EQ(radians_to_ticks(0.1, positive), 2113);
    ASSERT_EQ(radians_to_ticks(0.1, negative), 1983);
}

TEST(Sts3215Conversion, RoundTripErrorIsWithinOneTick)
{
    const JointCalibration calibration{1, 1800, -1, 500, 3500, 0.5};
    constexpr double command = -0.35;
    const auto tick = radians_to_ticks(command, calibration);
    ASSERT_TRUE(tick.has_value());

    const double restored = ticks_to_radians(*tick, calibration);
    EXPECT_NEAR(command, restored, 2.0 * M_PI / 4096.0);
}

TEST(Sts3215Conversion, RejectsUnsafeCommand)
{
    const JointCalibration calibration{1, 2048, 1, 1900, 2200, 0.0};
    EXPECT_FALSE(radians_to_ticks(1.0, calibration).has_value());
    EXPECT_FALSE(radians_to_ticks(std::nan(""), calibration).has_value());
}

}  // namespace
