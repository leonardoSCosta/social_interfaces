#include <gtest/gtest.h>

#include "social_interfaces/sim/care_catalog.hpp"
#include "social_interfaces/sim/media_channel_arbiter.hpp"

using social_interfaces::sim::CareSignSpec;
using social_interfaces::sim::MediaChannel;
using social_interfaces::sim::MediaChannelArbiter;

TEST(MediaChannelArbiterTest, OrthogonalParallelismAcrossDisjointMedia)
{
  MediaChannelArbiter arbiter(0.40);

  CareSignSpec audio_only;
  audio_only.id = "audio_only";
  audio_only.audio = social_interfaces::sim::AudioChannelSpec{"proximity_indication"};

  CareSignSpec led_only;
  led_only.id = "led_only";
  led_only.led = social_interfaces::sim::LedChannelSpec{
    "pass_green", "solid", 0, 255, 0, 0.0, 0, true};

  auto r1 = arbiter.acquire("routine_a", 2, audio_only);
  auto r2 = arbiter.acquire("routine_b", 2, led_only);

  EXPECT_TRUE(r1.audio_granted);
  EXPECT_FALSE(r1.led_granted);
  EXPECT_TRUE(r2.led_granted);
  EXPECT_TRUE(arbiter.hasChannelOwner(MediaChannel::kAudio, "routine_a"));
  EXPECT_TRUE(arbiter.hasChannelOwner(MediaChannel::kLed, "routine_b"));
}

TEST(MediaChannelArbiterTest, DiscretePreemptionAndConservativeMinVelocity)
{
  MediaChannelArbiter arbiter(0.40);

  CareSignSpec normal;
  normal.id = "corridor_normal";
  normal.audio = social_interfaces::sim::AudioChannelSpec{"proximity_indication"};
  normal.kinematic = social_interfaces::sim::KinematicSpec{0.35};

  CareSignSpec narrow;
  narrow.id = "corridor_narrow";
  narrow.audio = social_interfaces::sim::AudioChannelSpec{"failure_light"};
  narrow.kinematic = social_interfaces::sim::KinematicSpec{0.20};

  auto r_normal = arbiter.acquire("normal", 2, normal);
  EXPECT_TRUE(r_normal.audio_granted);
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.35);

  auto r_narrow = arbiter.acquire("narrow", 1, narrow);
  EXPECT_TRUE(r_narrow.audio_granted);
  EXPECT_TRUE(arbiter.hasChannelOwner(MediaChannel::kAudio, "narrow"));
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.20);

  // Lower-priority request must NOT raise v_max or steal audio.
  CareSignSpec passive;
  passive.id = "passive";
  passive.audio = social_interfaces::sim::AudioChannelSpec{"interaction_success"};
  passive.kinematic = social_interfaces::sim::KinematicSpec{0.50};

  auto r_passive = arbiter.acquire("passive", 3, passive);
  EXPECT_FALSE(r_passive.audio_granted);
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.20);

  // Release narrow -> restores min of remaining leases (0.35).
  arbiter.release("narrow");
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.35);

  // Release all -> restores nominal max velocity (0.40).
  arbiter.release("normal");
  arbiter.release("passive");
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.40);
}

TEST(MediaChannelArbiterTest, UnconditionalP0Override)
{
  MediaChannelArbiter arbiter(0.40);

  CareSignSpec p2;
  p2.id = "corridor_normal";
  p2.audio = social_interfaces::sim::AudioChannelSpec{"proximity_indication"};
  p2.led = social_interfaces::sim::LedChannelSpec{
    "corridor", "solid", 0, 180, 255, 0.0, 0, true};
  p2.display = social_interfaces::sim::DisplayChannelSpec{"text", "T", "M", "", 0.0};
  p2.kinematic = social_interfaces::sim::KinematicSpec{0.30};

  arbiter.acquire("p2_owner", 2, p2);
  EXPECT_FALSE(arbiter.isP0OverrideActive());

  CareSignSpec emergency;
  emergency.id = "emergency_stop";
  emergency.audio = social_interfaces::sim::AudioChannelSpec{"heavy_vehicle_alert"};
  emergency.kinematic = social_interfaces::sim::KinematicSpec{0.0};

  auto r0 = arbiter.acquire("safety_p0", 0, emergency);
  EXPECT_TRUE(r0.p0_override_active);
  EXPECT_TRUE(r0.audio_granted);
  EXPECT_DOUBLE_EQ(r0.effective_max_vel_mps, 0.0);
  EXPECT_TRUE(arbiter.hasChannelOwner(MediaChannel::kAudio, "safety_p0"));
  EXPECT_TRUE(arbiter.hasChannelOwner(MediaChannel::kLed, "safety_p0"));
  EXPECT_TRUE(arbiter.hasChannelOwner(MediaChannel::kDisplay, "safety_p0"));

  // Lower-priority request while P0 is active is blocked on discrete channels.
  auto r2_blocked = arbiter.acquire("p2_other", 1, p2);
  EXPECT_FALSE(r2_blocked.audio_granted);
  EXPECT_FALSE(r2_blocked.led_granted);
  EXPECT_FALSE(r2_blocked.display_granted);
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.0);

  // Release P0 -> restores remaining active kinematic constraint (0.30).
  arbiter.release("safety_p0");
  EXPECT_FALSE(arbiter.isP0OverrideActive());
  EXPECT_DOUBLE_EQ(arbiter.effectiveMaxVelMps(), 0.30);
}

