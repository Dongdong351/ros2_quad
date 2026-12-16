#include <cmath>

#include <gtest/gtest.h>

#include "quad_sim/mit_torque.hpp"

using quad_sim::mit_torque;

TEST(MitTorque, MatchesMotorFormula) { EXPECT_DOUBLE_EQ(mit_torque(1.0, 0, 0, 100, 2, 0.9, 0.5, 60), 9.0); }
TEST(MitTorque, AddsFeedForward)     { EXPECT_DOUBLE_EQ(mit_torque(0, 0, 3.0, 0, 0, 0, 0, 60), 3.0); }
TEST(MitTorque, ClampsToLimit)       { EXPECT_DOUBLE_EQ(mit_torque(2.0, 0, 0, 500, 0, 0, 0, 60), 60.0);
                                       EXPECT_DOUBLE_EQ(mit_torque(-2.0, 0, 0, 500, 0, 0, 0, 60), -60.0); }
TEST(MitTorque, NonFiniteGivesZero)  { EXPECT_DOUBLE_EQ(mit_torque(std::nan(""), 0, 0, 100, 2, 0, 0, 60), 0.0); }
TEST(MitTorque, PureDamping)         { EXPECT_DOUBLE_EQ(mit_torque(0, 0, 0, 0, 5, 0.3, 2.0, 60), -10.0); }
TEST(MitTorque, BadStateOrLimitGivesZero) { EXPECT_DOUBLE_EQ(mit_torque(1.0, 0, 0, 100, 2, NAN, 0, 60), 0.0);
                                            EXPECT_DOUBLE_EQ(mit_torque(1.0, 0, 0, 100, 2, 0, 0, INFINITY), 0.0); }
