#include <gtest/gtest.h>

#include <fstream>
#include <filesystem>
#include <optional>
#include <string>

#include "social_interfaces/audio/audio_arbiter.hpp"
#include "social_interfaces/audio/audio_catalog.hpp"
#include "social_interfaces/audio/audio_player.hpp"

using social_interfaces::audio::AudioArbiter;
using social_interfaces::audio::AudioCatalog;
using social_interfaces::audio::AudioDecision;
using social_interfaces::audio::AudioEvent;
using social_interfaces::audio::AudioRequest;
using social_interfaces::audio::NullAudioBackend;
using social_interfaces::audio::PlaybackMode;

class AudioArbiterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    tmp_yaml_ = std::filesystem::temp_directory_path() / "test_audio_catalog.yaml";
    std::ofstream out(tmp_yaml_);
    out << "signs:\n"
        << "  interaction_success:\n"
        << "    file: interaction_success.wav\n"
        << "    default_mode: one_shot\n"
        << "    volume: 0.8\n"
        << "  failure_light:\n"
        << "    file: failure_light.wav\n"
        << "    default_mode: one_shot\n"
        << "    volume: 0.8\n"
        << "  failure_medium:\n"
        << "    file: failure_medium.wav\n"
        << "    default_mode: one_shot\n"
        << "    volume: 0.9\n"
        << "  failure_severe:\n"
        << "    file: failure_severe.wav\n"
        << "    default_mode: one_shot\n"
        << "    volume: 1.0\n"
        << "  proximity_indication:\n"
        << "    file: proximity_indication.wav\n"
        << "    default_mode: periodic\n"
        << "    period_sec: 5.0\n"
        << "    volume: 0.7\n"
        << "  heavy_vehicle_alert:\n"
        << "    file: heavy_vehicle_alert.wav\n"
        << "    default_mode: periodic\n"
        << "    period_sec: 2.0\n"
        << "    volume: 0.95\n";
    out.close();

    std::string err;
    ASSERT_TRUE(catalog_.loadFromFile(tmp_yaml_.string(), "/tmp", &err)) << err;
    ASSERT_TRUE(backend_.initialize("null", &err)) << err;
    for (const auto & kv : catalog_.entries()) {
      ASSERT_TRUE(backend_.preload(kv.first, kv.second.file_path, &err));
    }
    arbiter_ = std::make_unique<AudioArbiter>(catalog_, backend_);
  }

  void TearDown() override
  {
    std::error_code ec;
    std::filesystem::remove(tmp_yaml_, ec);
  }

  std::filesystem::path tmp_yaml_;
  AudioCatalog catalog_;
  NullAudioBackend backend_;
  std::unique_ptr<AudioArbiter> arbiter_;
};

TEST_F(AudioArbiterTest, StrictPriorityPreemptionAndRejection)
{
  AudioRequest p2;
  p2.sign_id = "proximity_indication";
  p2.source_id = "sim_p2";
  p2.priority = 2;
  p2.mode = PlaybackMode::kPeriodic;
  p2.request_id = 10;

  EXPECT_EQ(arbiter_->submit(p2, 1.0), AudioDecision::kAccepted);
  EXPECT_EQ(arbiter_->activeState().sign_id, "proximity_indication");
  EXPECT_EQ(backend_.lastSignId(), "proximity_indication");

  // Lower priority (P3) must be rejected.
  AudioRequest p3;
  p3.sign_id = "interaction_success";
  p3.source_id = "sim_p3";
  p3.priority = 3;
  p3.mode = PlaybackMode::kOneShot;
  EXPECT_EQ(arbiter_->submit(p3, 1.5), AudioDecision::kRejectedLowerPriority);
  EXPECT_EQ(arbiter_->activeState().sign_id, "proximity_indication");

  // Higher priority (P0) must immediately preempt.
  AudioRequest p0;
  p0.sign_id = "heavy_vehicle_alert";
  p0.source_id = "safety_layer";
  p0.priority = 0;
  p0.mode = PlaybackMode::kLoop;
  p0.request_id = 20;

  std::optional<AudioEvent> displaced;
  EXPECT_EQ(arbiter_->submit(p0, 2.0, &displaced), AudioDecision::kPreemptedAndAccepted);
  ASSERT_TRUE(displaced.has_value());
  EXPECT_EQ(displaced->request_id, 10u);
  EXPECT_TRUE(displaced->preempted);
  EXPECT_EQ(arbiter_->activeState().sign_id, "heavy_vehicle_alert");
  EXPECT_EQ(backend_.lastSignId(), "heavy_vehicle_alert");
  EXPECT_TRUE(backend_.lastLoop());
  EXPECT_EQ(backend_.stopCount(), 1);
}

TEST_F(AudioArbiterTest, PeriodicFiveSecondInterval)
{
  AudioRequest req;
  req.sign_id = "proximity_indication";
  req.source_id = "sim_bt";
  req.priority = 2;
  req.mode = PlaybackMode::kPeriodic;
  req.period_sec = 0.0;  // Use catalog default (5.0 s)

  EXPECT_EQ(arbiter_->submit(req, 0.0), AudioDecision::kAccepted);
  EXPECT_EQ(backend_.playCount(), 1);

  // Simulate one-shot finishing before next period.
  backend_.setPlaying(false);
  EXPECT_FALSE(arbiter_->update(4.9).has_value());
  EXPECT_EQ(backend_.playCount(), 1);

  EXPECT_FALSE(arbiter_->update(5.0).has_value());
  EXPECT_EQ(backend_.playCount(), 2);
  EXPECT_EQ(arbiter_->activeState().play_count, 2u);

  EXPECT_FALSE(arbiter_->update(10.0).has_value());
  EXPECT_EQ(backend_.playCount(), 3);
}

TEST_F(AudioArbiterTest, OneShotCompletesAndStopRespectsPriority)
{
  AudioRequest req;
  req.sign_id = "failure_severe";
  req.source_id = "sim_p1";
  req.priority = 1;
  req.mode = PlaybackMode::kOneShot;
  req.request_id = 42;

  EXPECT_EQ(arbiter_->submit(req, 0.0), AudioDecision::kAccepted);

  // Lower-priority STOP cannot silence P1.
  AudioRequest stop_p2;
  stop_p2.sign_id = "failure_severe";
  stop_p2.source_id = "other";
  stop_p2.priority = 2;
  stop_p2.mode = PlaybackMode::kStop;
  EXPECT_EQ(arbiter_->submit(stop_p2, 0.2), AudioDecision::kRejectedLowerPriority);
  EXPECT_TRUE(arbiter_->isActive());

  // Completion detected when backend reports finished.
  backend_.setPlaying(false);
  auto ev = arbiter_->update(1.5);
  ASSERT_TRUE(ev.has_value());
  EXPECT_EQ(ev->request_id, 42u);
  EXPECT_TRUE(ev->completed);
  EXPECT_FALSE(ev->preempted);
  EXPECT_FALSE(arbiter_->isActive());
}

TEST_F(AudioArbiterTest, UnknownSignRejected)
{
  AudioRequest req;
  req.sign_id = "nonexistent";
  req.priority = 0;
  EXPECT_EQ(arbiter_->submit(req, 0.0), AudioDecision::kRejectedUnknownSign);
}

