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

TEST(Sts3215Conversion, GripperCrossesZeroContinuously)
{
    const JointCalibration c{6, 4008, 1, 4008, 300, 0.0};
    const double step = 2.0 * M_PI / 4096.0;
    ASSERT_EQ(radians_to_ticks(0.0, c), 4008);
    ASSERT_EQ(radians_to_ticks(87 * step, c), 4095);
    ASSERT_EQ(radians_to_ticks(88 * step, c), 0);
    ASSERT_EQ(radians_to_ticks(388 * step, c), 300);
    EXPECT_NEAR(ticks_to_radians(0, c), 88 * step, 1e-12);
    EXPECT_NEAR(ticks_to_radians(300, c), 388 * step, 1e-12);
    EXPECT_FALSE(radians_to_ticks(-step, c));
    EXPECT_FALSE(radians_to_ticks(389 * step, c));
    EXPECT_FALSE(radians_to_ticks(2 * M_PI, c));
    EXPECT_FALSE(gimbal_mani::hardware::tick_in_range(301, c));
    EXPECT_FALSE(gimbal_mani::hardware::tick_in_range(4007, c));
    EXPECT_TRUE(std::isnan(ticks_to_radians(1000, c)));
}

TEST(Sts3215Conversion, WrappedRangeSupportsNegativeDirectionAndHomeAfterZero)
{
    const JointCalibration c{6, 100, -1, 4008, 300, 0.2};
    const double step = 2.0 * M_PI / 4096.0;
    ASSERT_EQ(radians_to_ticks(0.2 + 188 * step, c), 4008);
    EXPECT_NEAR(ticks_to_radians(4008, c), 0.2 + 188 * step, 1e-12);
    for (int offset = 0; offset <= 388; ++offset)
    {
        const int tick = (4008 + offset) % 4096;
        ASSERT_EQ(radians_to_ticks(ticks_to_radians(tick, c), c), tick);
    }
}

TEST(Sts3215Conversion, LatestGripperHomeAndSafetyMargin)
{
    const JointCalibration c{6, 4080, 1, 4000, 300, 0.0};
    const double step = 2.0 * M_PI / 4096.0;
    ASSERT_EQ(radians_to_ticks(0.0, c), 4080);
    ASSERT_EQ(radians_to_ticks(316 * step, c), 300);
    for (int offset = 0; offset <= 396; ++offset)
    {
        const int tick = (4000 + offset) % 4096;
        ASSERT_EQ(radians_to_ticks(ticks_to_radians(tick, c), c), tick);
    }
    EXPECT_FALSE(gimbal_mani::hardware::tick_in_range(3999, c));
    EXPECT_FALSE(gimbal_mani::hardware::tick_in_range(301, c));
}

TEST(Sts3215Conversion, ElbowHomeHasTenTickUpperMargin)
{
    const JointCalibration c{3, 2097, 1, 0, 2107, 0.5 * M_PI};
    const double step = 2.0 * M_PI / 4096.0;
    ASSERT_EQ(radians_to_ticks(c.ros_home, c), 2097);
    ASSERT_EQ(radians_to_ticks(c.ros_home + 10 * step, c), 2107);
    EXPECT_FALSE(radians_to_ticks(c.ros_home + 11 * step, c));
    EXPECT_TRUE(gimbal_mani::hardware::tick_in_range(2107, c));
    EXPECT_FALSE(gimbal_mani::hardware::tick_in_range(2108, c));
}

}  // namespace
