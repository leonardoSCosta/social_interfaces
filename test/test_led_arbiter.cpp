#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>

#include "social_interfaces/led/led_arbiter.hpp"
#include "social_interfaces/led/led_catalog.hpp"
#include "social_interfaces/led/led_driver.hpp"

using social_interfaces::led::LedArbiter;
using social_interfaces::led::LedCatalog;
using social_interfaces::led::LedDecision;
using social_interfaces::led::LedEvent;
using social_interfaces::led::LedMode;
using social_interfaces::led::LedRequest;
using social_interfaces::led::NullLedBackend;
using social_interfaces::led::PassiveLedMode;

class LedArbiterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    tmp_yaml_ = std::filesystem::temp_directory_path() / "test_led_catalog.yaml";
    std::ofstream out(tmp_yaml_);
    out << "signs:\n"
        << "  violation_severe:\n"
        << "    ecu_sign_id: 20\n"
        << "    fallback_ecu_sign_id: 11\n"
        << "    default_mode: sustained\n"
        << "  side_alert_yellow:\n"
        << "    ecu_sign_id: 24\n"
        << "    fallback_ecu_sign_id: 10\n"
        << "    default_mode: sustained\n"
        << "  thank_green:\n"
        << "    ecu_sign_id: 31\n"
        << "    fallback_ecu_sign_id: 18\n"
        << "    default_mode: one_shot\n"
        << "    duration_sec: 1.2\n"
        << "  perception_failure:\n"
        << "    ecu_sign_id: 32\n"
        << "    fallback_ecu_sign_id: 11\n"
        << "    default_mode: sustained\n"
        << "  passive_navigation:\n"
        << "    ecu_sign_id: 0\n"
        << "    fallback_ecu_sign_id: 0\n"
        << "    default_mode: sustained\n";
    out.close();

    std::string err;
    ASSERT_TRUE(catalog_.loadFromFile(tmp_yaml_.string(), &err)) << err;
    arbiter_ = std::make_unique<LedArbiter>(catalog_, backend_);
  }

  void TearDown() override
  {
    std::error_code ec;
    std::filesystem::remove(tmp_yaml_, ec);
  }

  std::filesystem::path tmp_yaml_;
  LedCatalog catalog_;
  NullLedBackend backend_;
  std::unique_ptr<LedArbiter> arbiter_;
};

TEST_F(LedArbiterTest, StrictPriorityAndBitmaskHygiene)
{
  LedRequest p2{"side_alert_yellow", "sim_p2", 2, LedMode::kSustained, 0.0, 0, 10};
  EXPECT_EQ(arbiter_->submit(p2, 0.0), LedDecision::kAccepted);
  EXPECT_EQ(backend_.currentEcuSign(), 24);
  ASSERT_EQ(backend_.history().size(), 1u);
  EXPECT_EQ(backend_.history()[0], (std::pair<uint8_t, bool>{24, true}));

  // Lower priority (P3) must be rejected.
  LedRequest p3{"passive_navigation", "sim_p3", 3, LedMode::kSustained, 0.0, 0, 11};
  EXPECT_EQ(arbiter_->submit(p3, 0.5), LedDecision::kRejectedLowerPriority);
  EXPECT_EQ(backend_.currentEcuSign(), 24);

  // Higher priority (P1) must explicitly clear 24 before activating 32.
  LedRequest p1{"perception_failure", "sim_p1", 1, LedMode::kSustained, 0.0, 0, 12};
  std::optional<LedEvent> displaced;
  EXPECT_EQ(arbiter_->submit(p1, 1.0, &displaced), LedDecision::kPreemptedAndAccepted);
  ASSERT_TRUE(displaced.has_value());
  EXPECT_EQ(displaced->request_id, 10u);
  EXPECT_TRUE(displaced->preempted);
  EXPECT_EQ(backend_.currentEcuSign(), 32);

  const auto hist = backend_.history();
  ASSERT_EQ(hist.size(), 3u);
  EXPECT_EQ(hist[1], (std::pair<uint8_t, bool>{24, false}));
  EXPECT_EQ(hist[2], (std::pair<uint8_t, bool>{32, true}));
}

TEST_F(LedArbiterTest, OneShotCompletesAndReturnsToPassiveMode)
{
  arbiter_->setPassiveMode(PassiveLedMode::kStandard);
  LedRequest req{"thank_green", "sim_p2", 2, LedMode::kOneShot, 0.0, 0, 77};
  EXPECT_EQ(arbiter_->submit(req, 0.0), LedDecision::kAccepted);
  EXPECT_EQ(backend_.currentEcuSign(), 31);

  EXPECT_FALSE(arbiter_->update(1.1, 18).has_value());
  EXPECT_EQ(backend_.currentEcuSign(), 31);

  // Expires at 1.2s -> releases to native ECU control in standard mode.
  auto ev = arbiter_->update(1.25, 18);
  ASSERT_TRUE(ev.has_value());
  EXPECT_EQ(ev->request_id, 77u);
  EXPECT_TRUE(ev->completed);
  EXPECT_FALSE(backend_.externalControlActive());
  EXPECT_EQ(backend_.currentEcuSign(), 0);
}

TEST_F(LedArbiterTest, PredictivePassiveModeDrivesDirectionalSign)
{
  arbiter_->setPassiveMode(PassiveLedMode::kPredictive);
  LedRequest p3{"passive_navigation", "sim_p3", 3, LedMode::kSustained, 0.0, 0, 1};
  EXPECT_EQ(arbiter_->submit(p3, 0.0), LedDecision::kAccepted);

  // Update with predictive sign TURN_RIGHT (13)
  EXPECT_FALSE(arbiter_->update(0.1, 13).has_value());
  EXPECT_EQ(backend_.currentEcuSign(), 13);
  EXPECT_TRUE(backend_.externalControlActive());

  // Predictive returns 0 -> releases back to native ECU
  EXPECT_FALSE(arbiter_->update(0.2, 0).has_value());
  EXPECT_EQ(backend_.currentEcuSign(), 0);
  EXPECT_FALSE(backend_.externalControlActive());
}

TEST_F(LedArbiterTest, LegacyFirmwareFallbackMapsToTenToNineteen)
{
  arbiter_->setUseLegacyFallback(true);
  LedRequest p1{"perception_failure", "sim_p1", 1, LedMode::kSustained, 0.0, 0, 5};
  EXPECT_EQ(arbiter_->submit(p1, 0.0), LedDecision::kAccepted);
  EXPECT_EQ(backend_.currentEcuSign(), 11);
}

