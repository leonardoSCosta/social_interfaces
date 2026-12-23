#ifndef SOCIAL_INTERFACES__SIM__SIM_BT_MONITOR_HPP_
#define SOCIAL_INTERFACES__SIM__SIM_BT_MONITOR_HPP_

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <behaviortree_cpp/loggers/bt_sqlite_logger.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "social_signs_msgs/msg/bt_node_descriptor.hpp"
#include "social_signs_msgs/msg/bt_node_transition.hpp"
#include "social_signs_msgs/msg/bt_topology.hpp"

struct sqlite3;
struct sqlite3_stmt;

namespace social_interfaces::sim
{

int64_t highResEpochMicros();

std::string expandUserPath(const std::string & path);

std::string sanitizeSessionTag(const std::string & tag);

std::string makeSessionId(const std::string & tag);

uint8_t toMsgNodeType(BT::NodeType type);

uint8_t toMsgNodeStatus(BT::NodeStatus status);

social_signs_msgs::msg::BtTopology extractTreeTopology(
  const BT::Tree & tree,
  const std::string & session_id,
  const std::string & tree_id,
  const std::string & xml_source,
  const std::string & sqlite_log_path);

struct SignEventRecord
{
  int64_t timestamp_us{0};
  uint64_t tick_index{0};
  std::string event_type;      // "acquire" | "release" | "speed_limit"
  std::string owner_id;
  uint8_t priority{3};
  std::string sign_id;
  std::string channel;         // "audio" | "led" | "display" | "multimodal" | "speed"
  std::string mode;
  double speed_limit_mps{0.0};
  std::string audio_sign;
  std::string led_sign;
  uint8_t led_r{0};
  uint8_t led_g{0};
  uint8_t led_b{0};
  std::string led_pattern;
  float led_freq_hz{0.0f};
  uint8_t led_ecu_id{0};
  std::string display_title;
  std::string display_message;
  std::string display_expression;
};

struct SqliteRecorderConfig
{
  std::string log_dir{"~/.ros/social_interfaces/logs"};
  std::string session_tag;
  std::string bt_xml_file;
  double tick_rate_hz{10.0};
  double nominal_max_vel_mps{0.40};
};

class SimBtStatusLogger : public BT::StatusChangeLogger
{
public:
  explicit SimBtStatusLogger(const BT::Tree & tree);
  ~SimBtStatusLogger() override;

  SimBtStatusLogger(const SimBtStatusLogger &) = delete;
  SimBtStatusLogger & operator=(const SimBtStatusLogger &) = delete;

  void callback(
    BT::Duration timestamp,
    const BT::TreeNode & node,
    BT::NodeStatus prev_status,
    BT::NodeStatus status) override;

  void flush() override;

  std::vector<social_signs_msgs::msg::BtNodeTransition> drainTransitions();

  std::pair<std::vector<uint16_t>, std::vector<uint8_t>> snapshotStatuses() const;

private:
  mutable std::mutex mutex_;
  std::vector<social_signs_msgs::msg::BtNodeTransition> pending_;
  std::unordered_map<uint16_t, int64_t> last_change_us_;
  std::unordered_map<uint16_t, uint8_t> current_statuses_;
};

class SimSqliteRecorder
{
public:
  SimSqliteRecorder(
    const BT::Tree & tree,
    const social_signs_msgs::msg::BtTopology & topology,
    const SqliteRecorderConfig & config);
  ~SimSqliteRecorder();

  SimSqliteRecorder(const SimSqliteRecorder &) = delete;
  SimSqliteRecorder & operator=(const SimSqliteRecorder &) = delete;

  void setCurrentTick(uint64_t tick);

  void recordBlackboardDelta(
    int64_t timestamp_us,
    uint64_t tick_index,
    bool is_full_snapshot,
    const std::vector<std::pair<std::string, std::string>> & deltas);

  void recordSignEvent(const SignEventRecord & ev);

  void flush();

  const std::string & dbPath() const { return db_path_; }
  const std::string & sessionId() const { return session_id_; }

private:
  void initSchemaAndMetadata(
    const social_signs_msgs::msg::BtTopology & topology,
    const SqliteRecorderConfig & config);
  void prepareStatements();
  void closeStatementsAndDb();

  std::string db_path_;
  std::string session_id_;
  std::atomic<uint64_t> current_tick_{0};

  std::unique_ptr<BT::SqliteLogger> sqlite_logger_;

  // Dedicated WAL SQLite handle for SimBlackboard / SimSignEvents to avoid
  // transaction conflicts with BT::SqliteLogger's internal writer thread.
  std::mutex db_mutex_;
  sqlite3 * db_{nullptr};
  sqlite3_stmt * insert_bb_stmt_{nullptr};
  sqlite3_stmt * insert_sign_stmt_{nullptr};
};

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__SIM_BT_MONITOR_HPP_

