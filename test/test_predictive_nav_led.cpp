#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "sd_msgs/msg/led_command.hpp"
#include "social_interfaces/led/predictive_nav_led.hpp"

using sd_msgs::msg::LEDCommand;
using social_interfaces::led::PathPoint2D;
using social_interfaces::led::Pose2D;
using social_interfaces::led::PredictiveNavConfig;
using social_interfaces::led::PredictiveNavLed;
using social_interfaces::led::PredictiveTriggerMode;

TEST(PredictiveNavLedTest, StraightPathForward)
{
  PredictiveNavLed pred;
  Pose2D pose{0.0, 0.0, 0.0};
  std::vector<PathPoint2D> path;
  for (int i = 0; i <= 10; ++i) {
    path.push_back({0.5 * i, 0.0});
  }
  EXPECT_EQ(pred.classify(pose, 0.35, 0.0, path), LEDCommand::LED_SIGN_MOVE_FORWARD);
}

TEST(PredictiveNavLedTest, ProactiveRightTurnByDistanceLookahead)
{
  PredictiveNavConfig cfg;
  cfg.trigger_mode = PredictiveTriggerMode::kDistance;
  cfg.lookahead_dist_m = 3.0;
  PredictiveNavLed pred(cfg);

  Pose2D pose{0.0, 0.0, 0.0};
  // Straight for 2.4 m, then sharp 90 deg right turn (-Y).
  std::vector<PathPoint2D> path = {
    {0.0, 0.0}, {1.2, 0.0}, {2.4, 0.0}, {2.4, -0.8}, {2.4, -1.6}
  };
  EXPECT_EQ(pred.classify(pose, 0.25, 0.0, path), LEDCommand::LED_SIGN_TURN_RIGHT);

  // Shorter lookahead (1.5 m) must NOT trigger the turn at 2.4 m yet.
  cfg.lookahead_dist_m = 1.5;
  pred.setConfig(cfg);
  EXPECT_EQ(pred.classify(pose, 0.25, 0.0, path), LEDCommand::LED_SIGN_MOVE_FORWARD);
}

TEST(PredictiveNavLedTest, ProactiveTurnByTimeLookahead)
{
  PredictiveNavConfig cfg;
  cfg.trigger_mode = PredictiveTriggerMode::kTime;
  cfg.lookahead_time_sec = 3.0;
  PredictiveNavLed pred(cfg);

  Pose2D pose{0.0, 0.0, 0.0};
  // Straight for 2.0 m, then 90 deg left turn (+Y).
  std::vector<PathPoint2D> path = {
    {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {2.0, 0.8}, {2.0, 1.6}
  };
  // At 0.8 m/s * 3.0 s = 2.4 m > 2.0 m -> triggers TURN_LEFT proactively.
  EXPECT_EQ(pred.classify(pose, 0.8, 0.0, path), LEDCommand::LED_SIGN_TURN_LEFT);

  // At 0.3 m/s * 3.0 s = 0.9 m < 2.0 m -> stays MOVE_FORWARD.
  EXPECT_EQ(pred.classify(pose, 0.3, 0.0, path), LEDCommand::LED_SIGN_MOVE_FORWARD);
}

TEST(PredictiveNavLedTest, GentleDiagonalLeftAndReverseAndIdle)
{
  PredictiveNavLed pred;
  Pose2D pose{0.0, 0.0, 0.0};

  // ~25 deg left bend
  const double ang = 25.0 * M_PI / 180.0;
  std::vector<PathPoint2D> diag_path = {
    {0.0, 0.0}, {0.5, 0.0},
    {0.5 + 1.0 * std::cos(ang), 1.0 * std::sin(ang)}
  };
  EXPECT_EQ(pred.classify(pose, 0.3, 0.0, diag_path), LEDCommand::LED_SIGN_MOVE_FW_LEFT);

  // Reverse straight
  EXPECT_EQ(pred.classify(pose, -0.2, 0.0, {}), LEDCommand::LED_SIGN_MOVE_BACKWARD);

  // Stationary with no path
  EXPECT_EQ(pred.classify(pose, 0.0, 0.0, {}), LEDCommand::LED_SIGN_UNSPECIFIED);
}

