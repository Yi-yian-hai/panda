#include <gtest/gtest.h>

#include "production_line_control/outfeed_stop_state.hpp"

using production_line_control::OutfeedStopState;

TEST(OutfeedStopState, TriggersAfterThreeDetectedFrames)
{
  OutfeedStopState state;

  EXPECT_FALSE(state.observe(true));
  EXPECT_FALSE(state.observe(true));
  EXPECT_TRUE(state.observe(true));
  EXPECT_TRUE(state.triggered());
  EXPECT_EQ(state.detectedFrames(), 3U);
}

TEST(OutfeedStopState, MissingDetectionClearsFrameCount)
{
  OutfeedStopState state;

  EXPECT_FALSE(state.observe(true));
  EXPECT_FALSE(state.observe(true));
  EXPECT_EQ(state.detectedFrames(), 2U);

  EXPECT_FALSE(state.observe(false));
  EXPECT_EQ(state.detectedFrames(), 0U);
  EXPECT_FALSE(state.triggered());
}

TEST(OutfeedStopState, ResetAllowsSecondTrigger)
{
  OutfeedStopState state;

  EXPECT_FALSE(state.observe(true));
  EXPECT_FALSE(state.observe(true));
  EXPECT_TRUE(state.observe(true));

  state.reset();

  EXPECT_FALSE(state.triggered());
  EXPECT_EQ(state.detectedFrames(), 0U);
  EXPECT_FALSE(state.observe(true));
  EXPECT_FALSE(state.observe(true));
  EXPECT_TRUE(state.observe(true));
}
