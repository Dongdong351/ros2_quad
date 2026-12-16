#include <gtest/gtest.h>

#include "quad_controller/quad_controller.hpp"

using quad_controller::is_loop_overrun;

TEST(LoopOverrun, ExactlyOneAndAHalfPeriodsIsNotAnOverrun) {
  // Simulation time moves in whole physics steps of 1 ms: a 500 Hz tick sees 2 or 3 ms, plus a nanosecond of rounding.
  EXPECT_FALSE(is_loop_overrun(2'000'000, 0.002));
  EXPECT_FALSE(is_loop_overrun(3'000'000, 0.002));
  EXPECT_FALSE(is_loop_overrun(3'000'001, 0.002));
  EXPECT_FALSE(is_loop_overrun(2'999'999, 0.002));
}

TEST(LoopOverrun, LongerPeriodIsAnOverrun) {
  EXPECT_TRUE(is_loop_overrun(3'001'001, 0.002));
  EXPECT_TRUE(is_loop_overrun(4'000'000, 0.002));
  EXPECT_TRUE(is_loop_overrun(18'000'000, 0.002));
}
