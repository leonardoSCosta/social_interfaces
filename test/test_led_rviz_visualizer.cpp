#include <gtest/gtest.h>

#include "builtin_interfaces/msg/time.hpp"
#include "sd_msgs/msg/led_command.hpp"
#include "social_interfaces/led/led_rviz_visualizer.hpp"

using sd_msgs::msg::LEDCommand;
using social_interfaces::led::LedRvizVisualizer;

TEST(LedRvizVisualizerTest, PerimeterGeometryMatchesSlinkyProOrientation)
{
  LedRvizVisualizer viz("base_footprint", -0.12, 0.0, 0.08);
  const auto & pts = viz.positions();
  ASSERT_EQ(pts.size(), 90u);

  // All points must lie inside the 46cm x 38cm rectangle centered at (-0.12, 0.0).
  for (const auto & p : pts) {
    EXPECT_GE(p.x, -0.36);
    EXPECT_LE(p.x, 0.12);
    EXPECT_GE(p.y, -0.20);
    EXPECT_LE(p.y, 0.20);
    EXPECT_NEAR(p.z, 0.08, 1e-6);
  }

  // FRONT zone (indices 39..50) must be at positive +X in base_footprint.
  EXPECT_GT(pts[44].x, 0.09);
  // LEFT zone (indices 15..28) must be at positive +Y in base_footprint.
  EXPECT_GT(pts[22].y, 0.17);
  // RIGHT zone (indices 61..74) must be at negative -Y in base_footprint.
  EXPECT_LT(pts[67].y, -0.17);

  builtin_interfaces::msg::Time stamp;
  auto markers = viz.buildMarkerArray(stamp);
  ASSERT_EQ(markers.markers.size(), 1u);
  EXPECT_EQ(markers.markers[0].points.size(), 90u);
  EXPECT_EQ(markers.markers[0].colors.size(), 90u);
}

TEST(LedRvizVisualizerTest, RendersExpectedZonesForSocialSigns)
{
  LedRvizVisualizer viz;

  // Side alert yellow (24) should only light LEFT (15..28) and RIGHT (61..74), not FRONT (39..50).
  viz.setSign(LEDCommand::LED_SIGN_SOCIAL_SIDE_ALERT_YELLOW);
  viz.stepAnimation();
  const auto & side_cols = viz.colors();
  EXPECT_GT(side_cols[20].r, 0u);
  EXPECT_GT(side_cols[20].g, 0u);
  EXPECT_GT(side_cols[65].r, 0u);
  EXPECT_EQ(side_cols[44].r, 0u);
  EXPECT_EQ(side_cols[44].g, 0u);

  // Forced passage (23) should emit symmetric progress bars starting from front indices 39 and 50.
  viz.setSign(LEDCommand::LED_SIGN_SOCIAL_FORCED_PASSAGE);
  viz.stepAnimation();
  viz.stepAnimation();
  const auto & bar_cols = viz.colors();
  EXPECT_GT(bar_cols[39].r, 0u);
  EXPECT_GT(bar_cols[50].r, 0u);
  EXPECT_EQ(bar_cols[0].r, 0u);

  // Verify every sign ID 10..32 renders non-black frames cleanly.
  for (uint8_t s = LEDCommand::LED_SIGN_RELOCALIZATION;
    s <= LEDCommand::LED_SIGN_SOCIAL_PERCEPTION_FAILURE; ++s)
  {
    viz.setSign(s);
    bool any_lit = false;
    for (int tick = 0; tick < 12; ++tick) {
      viz.stepAnimation();
      for (const auto & c : viz.colors()) {
        if (c.r > 0 || c.g > 0 || c.b > 0) {
          any_lit = true;
          break;
        }
      }
      if (any_lit) {
        break;
      }
    }
    EXPECT_TRUE(any_lit) << "Sign ID " << static_cast<int>(s) << " rendered all-black";
  }
}

