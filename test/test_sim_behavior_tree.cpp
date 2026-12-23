#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>

#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "social_interfaces/sim/bt_nodes.hpp"
#include "social_interfaces/sim/care_catalog.hpp"
#include "social_interfaces/sim/media_channel_arbiter.hpp"
#include "social_interfaces/sim/world_state_bridge.hpp"

using namespace social_interfaces::sim;

class SimBehaviorTreeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const std::string share = ament_index_cpp::get_package_share_directory("social_interfaces");
    care_path_ = share + "/config/care_signs.yaml";
    bt_path_ = share + "/behavior_trees/default_sim_tree.xml";

    std::string err;
    ASSERT_TRUE(care_.loadFromFile(care_path_, &err)) << err;
    arbiter_ = std::make_unique<MediaChannelArbiter>(0.40);
    world_ = std::make_unique<WorldStateBridge>(nullptr);

    ctx_.world = world_.get();
    ctx_.care_catalog = &care_;
    ctx_.arbiter = arbiter_.get();
    ctx_.param_modulator = nullptr;
    ctx_.callbacks.now_sec = [this]() { return sim_time_; };
    ctx_.callbacks.on_acquire = [this](
      const std::string & owner_id,
      uint8_t priority,
      const CareSignSpec & spec,
      const ArbitrationResult &) {
        (void)owner_id;
        last_sign_ = spec.id;
        last_priority_ = priority;
        acquire_events_.push_back(spec.id);
      };
    ctx_.callbacks.on_release = [this](
      const std::string & owner_id,
      bool stop_audio,
      uint8_t priority) {
        (void)owner_id;
        (void)stop_audio;
        (void)priority;
        release_count_++;
      };

    registerSimBtNodes(factory_, &ctx_);
  }

  std::string care_path_;
  std::string bt_path_;
  CareCatalog care_;
  std::unique_ptr<MediaChannelArbiter> arbiter_;
  std::unique_ptr<WorldStateBridge> world_;
  SimBtContext ctx_;
  BT::BehaviorTreeFactory factory_;

  double sim_time_{0.0};
  std::string last_sign_;
  uint8_t last_priority_{255};
  std::vector<std::string> acquire_events_;
  int release_count_{0};
};

TEST_F(SimBehaviorTreeTest, DefaultTreePriorityTransitionsAndPerloc)
{
  auto tree = factory_.createTreeFromFile(bt_path_);

  // 1. Idle -> P3 passive navigation.
  tree.tickOnce();
  EXPECT_EQ(last_sign_, "passive_navigation");
  EXPECT_EQ(last_priority_, 3);
  EXPECT_DOUBLE_EQ(arbiter_->effectiveMaxVelMps(), 0.40);

  // 2. Pedestrian in narrow corridor -> P2 corridor_narrow (vmax = 0.20 m/s per corredor.care).
  world_->setPredicate("pedestrian_detected", "true");
  world_->setPredicate("local", "corridor");
  world_->setPredicate("corridor_width_m", "1.2");
  tree.tickOnce();
  EXPECT_EQ(last_sign_, "corridor_narrow");
  EXPECT_EQ(last_priority_, 2);
  EXPECT_DOUBLE_EQ(arbiter_->effectiveMaxVelMps(), 0.20);
  EXPECT_GE(release_count_, 1);  // P3 halted cleanly

  // 3. Severe social violation -> P1 violation_severe, perloc updated, vmax = 0.0.
  world_->setPredicate("social_rule_violated", "true");
  world_->setPredicate("infraction_level", "grave");
  tree.tickOnce();
  EXPECT_EQ(last_sign_, "violation_severe");
  EXPECT_EQ(last_priority_, 1);
  EXPECT_EQ(world_->getPredicate("perloc_infraction").value_or(""), "grave");
  EXPECT_DOUBLE_EQ(arbiter_->effectiveMaxVelMps(), 0.0);

  // 4. Safety P0 -> P0 emergency_stop preempts P1 unconditionally.
  world_->setPredicate("safety_p0_active", "true");
  tree.tickOnce();
  EXPECT_EQ(last_sign_, "emergency_stop");
  EXPECT_EQ(last_priority_, 0);
  EXPECT_TRUE(arbiter_->isP0OverrideActive());
  EXPECT_DOUBLE_EQ(arbiter_->effectiveMaxVelMps(), 0.0);

  // 5. Clear all conditions -> returns cleanly to P3 passive navigation.
  world_->setPredicate("safety_p0_active", "false");
  world_->setPredicate("social_rule_violated", "false");
  world_->setPredicate("infraction_level", "none");
  world_->setPredicate("pedestrian_detected", "false");
  world_->setPredicate("proximity_active", "false");
  tree.tickOnce();
  EXPECT_FALSE(arbiter_->isP0OverrideActive());
  EXPECT_EQ(last_sign_, "passive_navigation");
  EXPECT_EQ(last_priority_, 3);
  EXPECT_DOUBLE_EQ(arbiter_->effectiveMaxVelMps(), 0.40);
}

TEST_F(SimBehaviorTreeTest, TimeWindowConditionDecorator)
{
  const std::string xml = R"(
    <root BTCPP_format="4" main_tree_to_execute="TWTest">
      <BehaviorTree ID="TWTest">
        <TimeWindowCondition window_sec="1.0">
          <CheckSocialPredicate key="passage_clear" op="==" value="true"/>
        </TimeWindowCondition>
      </BehaviorTree>
    </root>
  )";
  auto tree = factory_.createTreeFromText(xml);

  world_->setPredicate("passage_clear", "true");
  sim_time_ = 0.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);

  sim_time_ = 0.6;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);

  // Momentary failure resets the window.
  world_->setPredicate("passage_clear", "false");
  sim_time_ = 0.8;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);

  world_->setPredicate("passage_clear", "true");
  sim_time_ = 1.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);

  sim_time_ = 1.9;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);

  sim_time_ = 2.05;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

