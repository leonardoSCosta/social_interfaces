#include <gtest/gtest.h>
#include <sqlite3.h>

#include <behaviortree_cpp/bt_factory.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "social_interfaces/sim/bt_nodes.hpp"
#include "social_interfaces/sim/care_catalog.hpp"
#include "social_interfaces/sim/media_channel_arbiter.hpp"
#include "social_interfaces/sim/sim_bt_monitor.hpp"
#include "social_interfaces/sim/world_state_bridge.hpp"

using namespace social_interfaces::sim;

class SimBtMonitorTest : public ::testing::Test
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
    ctx_.callbacks.on_acquire = [](
      const std::string &, uint8_t, const CareSignSpec &, const ArbitrationResult &) {};
    ctx_.callbacks.on_release = [](const std::string &, bool, uint8_t) {};

    registerSimBtNodes(factory_, &ctx_);

    std::ifstream ifs(bt_path_);
    std::ostringstream oss;
    oss << ifs.rdbuf();
    xml_text_ = oss.str();

    temp_dir_ = std::filesystem::temp_directory_path() / "social_interfaces_bt_monitor_test";
    std::filesystem::remove_all(temp_dir_);
    std::filesystem::create_directories(temp_dir_);
  }

  void TearDown() override
  {
    std::filesystem::remove_all(temp_dir_);
  }

  static int countRows(sqlite3 * db, const char * table)
  {
    const std::string sql = std::string("SELECT COUNT(*) FROM ") + table + ";";
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db, sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) {
      return -1;
    }
    int count = -1;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
      count = sqlite3_column_int(stmt, 0);
    }
    sqlite3_finalize(stmt);
    return count;
  }

  std::string care_path_;
  std::string bt_path_;
  std::string xml_text_;
  std::filesystem::path temp_dir_;
  CareCatalog care_;
  std::unique_ptr<MediaChannelArbiter> arbiter_;
  std::unique_ptr<WorldStateBridge> world_;
  SimBtContext ctx_;
  BT::BehaviorTreeFactory factory_;
  double sim_time_{0.0};
};

TEST_F(SimBtMonitorTest, TopologyExtractionCoversSubtrees)
{
  auto tree = factory_.createTreeFromFile(bt_path_);
  auto topo = extractTreeTopology(
    tree, "test_session", "SocialInterfaceArbitration", xml_text_, "/tmp/fake.db3");

  EXPECT_GT(topo.nodes.size(), 20u);
  EXPECT_EQ(topo.root_uid, tree.rootNode()->UID());
  EXPECT_EQ(topo.sqlite_log_path, "/tmp/fake.db3");

  std::unordered_set<uint16_t> uids;
  bool found_subtree = false;
  bool found_sign_port = false;
  bool found_key_port = false;
  for (const auto & n : topo.nodes) {
    uids.insert(n.uid);
    if (n.node_type == social_signs_msgs::msg::BtNodeDescriptor::TYPE_SUBTREE) {
      found_subtree = true;
    }
    for (const auto & pk : n.port_keys) {
      if (pk == "sign") {
        found_sign_port = true;
      }
      if (pk == "key") {
        found_key_port = true;
      }
    }
  }

  EXPECT_TRUE(found_subtree);
  EXPECT_TRUE(found_sign_port);
  EXPECT_TRUE(found_key_port);

  for (const auto & n : topo.nodes) {
    if (n.uid != topo.root_uid) {
      EXPECT_TRUE(uids.count(n.parent_uid) == 1u)
        << "Orphan node " << n.name << " with parent_uid=" << n.parent_uid;
    }
  }
}

TEST_F(SimBtMonitorTest, StatusLoggerCapturesPreemptionAndIdleReset)
{
  auto tree = factory_.createTreeFromFile(bt_path_);
  SimBtStatusLogger logger(tree);

  // Tick 1: Idle -> P3 passive_navigation running.
  tree.tickOnce();
  auto tr1 = logger.drainTransitions();
  EXPECT_FALSE(tr1.empty());

  // Tick 2: Corridor pedestrian -> P2 preempts P3.
  world_->setPredicate("pedestrian_detected", "true");
  world_->setPredicate("local", "corridor");
  world_->setPredicate("corridor_width_m", "1.2");
  tree.tickOnce();
  auto tr2 = logger.drainTransitions();
  EXPECT_FALSE(tr2.empty());

  // Tick 3: Social rupture (grave) -> P1 preempts P2.
  world_->setPredicate("social_rule_violated", "true");
  world_->setPredicate("infraction_level", "grave");
  tree.tickOnce();
  auto tr3 = logger.drainTransitions();

  // Tick 4: Safety P0 -> P0 preempts P1.
  world_->setPredicate("safety_p0_active", "true");
  tree.tickOnce();
  auto tr4 = logger.drainTransitions();

  // Tick 5: Clear -> back to P3.
  world_->setPredicate("safety_p0_active", "false");
  world_->setPredicate("social_rule_violated", "false");
  world_->setPredicate("infraction_level", "none");
  world_->setPredicate("pedestrian_detected", "false");
  tree.tickOnce();
  auto tr5 = logger.drainTransitions();

  bool saw_running = false;
  bool saw_success = false;
  bool saw_failure = false;
  bool saw_idle_reset = false;
  for (const auto * vec : {&tr1, &tr2, &tr3, &tr4, &tr5}) {
    for (const auto & t : *vec) {
      if (t.current_status == social_signs_msgs::msg::BtNodeTransition::STATUS_RUNNING) {
        saw_running = true;
      } else if (t.current_status == social_signs_msgs::msg::BtNodeTransition::STATUS_SUCCESS) {
        saw_success = true;
      } else if (t.current_status == social_signs_msgs::msg::BtNodeTransition::STATUS_FAILURE) {
        saw_failure = true;
      } else if (t.current_status == social_signs_msgs::msg::BtNodeTransition::STATUS_IDLE) {
        saw_idle_reset = true;
      }
    }
  }
  EXPECT_TRUE(saw_running);
  EXPECT_TRUE(saw_success);
  EXPECT_TRUE(saw_failure);
  EXPECT_TRUE(saw_idle_reset);

  auto snap = logger.snapshotStatuses();
  EXPECT_GT(snap.first.size(), 20u);
  EXPECT_EQ(snap.first.size(), snap.second.size());
}

TEST_F(SimBtMonitorTest, SqliteRecorderWritesEnrichedWalDatabase)
{
  auto tree = factory_.createTreeFromFile(bt_path_);
  auto topo = extractTreeTopology(
    tree, "sqlite_unit_test", "SocialInterfaceArbitration", xml_text_, "");

  SqliteRecorderConfig cfg;
  cfg.log_dir = temp_dir_.string();
  cfg.session_tag = "unit";
  cfg.bt_xml_file = bt_path_;
  cfg.tick_rate_hz = 10.0;
  cfg.nominal_max_vel_mps = 0.40;

  std::string db_path;
  {
    SimSqliteRecorder recorder(tree, topo, cfg);
    db_path = recorder.dbPath();
    ASSERT_TRUE(std::filesystem::exists(db_path));

    // Tick 1: full snapshot + sign acquire.
    recorder.setCurrentTick(1);
    tree.tickOnce();
    recorder.recordBlackboardDelta(
      highResEpochMicros(), 1, true,
      {{"local", "open"}, {"safety_p0_active", "false"}, {"active_speed_limit_mps", "0.400"}});
    SignEventRecord ev;
    ev.timestamp_us = highResEpochMicros();
    ev.tick_index = 1;
    ev.event_type = "acquire";
    ev.owner_id = "P3_PassiveNavigation";
    ev.priority = 3;
    ev.sign_id = "passive_navigation";
    ev.channel = "led";
    ev.speed_limit_mps = 0.40;
    ev.led_sign = "passive_navigation";
    ev.led_r = 138;
    ev.led_g = 43;
    ev.led_b = 226;
    ev.led_pattern = "solid";
    recorder.recordSignEvent(ev);

    // Tick 2: delta only + P0 override.
    recorder.setCurrentTick(2);
    world_->setPredicate("safety_p0_active", "true");
    tree.tickOnce();
    recorder.recordBlackboardDelta(
      highResEpochMicros(), 2, false,
      {{"safety_p0_active", "true"}, {"active_speed_limit_mps", "0.000"}});

    SignEventRecord ev2;
    ev2.timestamp_us = highResEpochMicros();
    ev2.tick_index = 2;
    ev2.event_type = "acquire";
    ev2.owner_id = "P0_EmergencyStop";
    ev2.priority = 0;
    ev2.sign_id = "emergency_stop";
    ev2.channel = "multimodal";
    ev2.speed_limit_mps = 0.0;
    ev2.audio_sign = "heavy_vehicle_alert";
    ev2.led_sign = "emergency_stop";
    ev2.led_r = 255;
    ev2.led_pattern = "blink";
    ev2.led_freq_hz = 4.0f;
    ev2.led_ecu_id = 20;
    recorder.recordSignEvent(ev2);

    // Verify concurrent read-only access while recorder is still open (WAL mode).
    sqlite3 * ro_db = nullptr;
    ASSERT_EQ(sqlite3_open_v2(db_path.c_str(), &ro_db, SQLITE_OPEN_READONLY, nullptr), SQLITE_OK);
    EXPECT_EQ(countRows(ro_db, "SimTopology"), static_cast<int>(topo.nodes.size()));
    EXPECT_EQ(countRows(ro_db, "SimBlackboard"), 5);  // 3 initial + 2 deltas
    EXPECT_EQ(countRows(ro_db, "SimSignEvents"), 2);
    sqlite3_close(ro_db);

    recorder.flush();
  }

  // Reopen after clean shutdown and confirm all BT.CPP + enriched tables.
  sqlite3 * db = nullptr;
  ASSERT_EQ(sqlite3_open_v2(db_path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr), SQLITE_OK);
  EXPECT_GE(countRows(db, "Definitions"), 1);
  EXPECT_GT(countRows(db, "Nodes"), 20);
  EXPECT_GT(countRows(db, "Transitions"), 5);
  EXPECT_GE(countRows(db, "SimSessionMeta"), 5);
  EXPECT_EQ(countRows(db, "SimTopology"), static_cast<int>(topo.nodes.size()));
  EXPECT_EQ(countRows(db, "SimBlackboard"), 5);
  EXPECT_EQ(countRows(db, "SimSignEvents"), 2);
  sqlite3_close(db);
}

