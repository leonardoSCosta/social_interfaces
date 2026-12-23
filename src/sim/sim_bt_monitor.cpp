#include "social_interfaces/sim/sim_bt_monitor.hpp"

#include <behaviortree_cpp/control_node.h>
#include <behaviortree_cpp/decorator_node.h>
#include <sqlite3.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace social_interfaces::sim
{

namespace
{

std::string jsonEscape(const std::string & input)
{
  std::ostringstream oss;
  for (unsigned char c : input) {
    switch (c) {
      case '"': oss << "\\\""; break;
      case '\\': oss << "\\\\"; break;
      case '\b': oss << "\\b"; break;
      case '\f': oss << "\\f"; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      case '\t': oss << "\\t"; break;
      default:
        if (c < 0x20) {
          oss << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(c) << std::dec;
        } else {
          oss << static_cast<char>(c);
        }
        break;
    }
  }
  return oss.str();
}

std::string formatPortsJson(
  const std::vector<std::string> & keys,
  const std::vector<std::string> & values)
{
  std::ostringstream oss;
  oss << "{";
  const size_t n = std::min(keys.size(), values.size());
  for (size_t i = 0; i < n; ++i) {
    if (i > 0) {
      oss << ",";
    }
    oss << "\"" << jsonEscape(keys[i]) << "\":\"" << jsonEscape(values[i]) << "\"";
  }
  oss << "}";
  return oss.str();
}

std::string formatTimestampCompact()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm tm_buf{};
  localtime_r(&tt, &tm_buf);
  std::ostringstream oss;
  oss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
  return oss.str();
}

std::string formatTimestampIso()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm tm_buf{};
  localtime_r(&tt, &tm_buf);
  std::ostringstream oss;
  oss << std::put_time(&tm_buf, "%Y-%m-%dT%H:%M:%S");
  return oss.str();
}

void collectTopologyRecursive(
  const BT::TreeNode * node,
  uint16_t parent_uid,
  uint16_t child_index,
  std::vector<social_signs_msgs::msg::BtNodeDescriptor> & out_nodes)
{
  if (node == nullptr) {
    return;
  }

  social_signs_msgs::msg::BtNodeDescriptor desc;
  desc.uid = node->UID();
  desc.parent_uid = parent_uid;
  desc.child_index = child_index;
  desc.name = node->name();
  desc.registration_name = node->registrationName();
  desc.full_path = node->fullPath();
  desc.node_type = toMsgNodeType(node->type());

  const auto & cfg = node->config();
  std::vector<std::pair<std::string, std::string>> ports;
  ports.reserve(cfg.input_ports.size() + cfg.output_ports.size());
  for (const auto & kv : cfg.input_ports) {
    ports.emplace_back(kv.first, kv.second);
  }
  for (const auto & kv : cfg.output_ports) {
    ports.emplace_back(kv.first, kv.second);
  }
  std::sort(ports.begin(), ports.end());
  desc.port_keys.reserve(ports.size());
  desc.port_values.reserve(ports.size());
  for (const auto & kv : ports) {
    desc.port_keys.push_back(kv.first);
    desc.port_values.push_back(kv.second);
  }

  out_nodes.push_back(std::move(desc));

  if (const auto * ctrl = dynamic_cast<const BT::ControlNode *>(node)) {
    const auto & children = ctrl->children();
    for (size_t i = 0; i < children.size(); ++i) {
      collectTopologyRecursive(children[i], node->UID(), static_cast<uint16_t>(i), out_nodes);
    }
  } else if (const auto * deco = dynamic_cast<const BT::DecoratorNode *>(node)) {
    if (const auto * child = deco->child()) {
      collectTopologyRecursive(child, node->UID(), 0, out_nodes);
    }
  }
}

void execChecked(sqlite3 * db, const char * sql)
{
  char * err_msg = nullptr;
  const int rc = sqlite3_exec(db, sql, nullptr, nullptr, &err_msg);
  if (rc != SQLITE_OK) {
    std::string msg = err_msg != nullptr ? err_msg : sqlite3_errmsg(db);
    sqlite3_free(err_msg);
    throw std::runtime_error("SQLite error: " + msg + " while executing: " + sql);
  }
}

void bindText(sqlite3_stmt * stmt, int idx, const std::string & val)
{
  sqlite3_bind_text(stmt, idx, val.c_str(), static_cast<int>(val.size()), SQLITE_TRANSIENT);
}

}  // namespace

int64_t highResEpochMicros()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::high_resolution_clock::now().time_since_epoch()).count();
}

std::string expandUserPath(const std::string & path)
{
  if (path.empty() || path[0] != '~') {
    return path;
  }
  const char * home = std::getenv("HOME");
  if (home == nullptr || *home == '\0') {
    return path;
  }
  if (path.size() == 1) {
    return std::string(home);
  }
  if (path[1] == '/') {
    return std::string(home) + path.substr(1);
  }
  return path;
}

std::string sanitizeSessionTag(const std::string & tag)
{
  std::string out;
  out.reserve(tag.size());
  for (unsigned char c : tag) {
    if (std::isalnum(c) || c == '_' || c == '-') {
      out.push_back(static_cast<char>(c));
    } else if (c == ' ' || c == '/' || c == '.') {
      out.push_back('_');
    }
  }
  return out;
}

std::string makeSessionId(const std::string & tag)
{
  const std::string clean_tag = sanitizeSessionTag(tag);
  const std::string ts = formatTimestampCompact();
  if (clean_tag.empty()) {
    return "sim_bt_" + ts;
  }
  return "sim_bt_" + clean_tag + "_" + ts;
}

uint8_t toMsgNodeType(BT::NodeType type)
{
  switch (type) {
    case BT::NodeType::ACTION:
      return social_signs_msgs::msg::BtNodeDescriptor::TYPE_ACTION;
    case BT::NodeType::CONDITION:
      return social_signs_msgs::msg::BtNodeDescriptor::TYPE_CONDITION;
    case BT::NodeType::CONTROL:
      return social_signs_msgs::msg::BtNodeDescriptor::TYPE_CONTROL;
    case BT::NodeType::DECORATOR:
      return social_signs_msgs::msg::BtNodeDescriptor::TYPE_DECORATOR;
    case BT::NodeType::SUBTREE:
      return social_signs_msgs::msg::BtNodeDescriptor::TYPE_SUBTREE;
    case BT::NodeType::UNDEFINED:
    default:
      return social_signs_msgs::msg::BtNodeDescriptor::TYPE_UNDEFINED;
  }
}

uint8_t toMsgNodeStatus(BT::NodeStatus status)
{
  switch (status) {
    case BT::NodeStatus::RUNNING:
      return social_signs_msgs::msg::BtNodeTransition::STATUS_RUNNING;
    case BT::NodeStatus::SUCCESS:
      return social_signs_msgs::msg::BtNodeTransition::STATUS_SUCCESS;
    case BT::NodeStatus::FAILURE:
      return social_signs_msgs::msg::BtNodeTransition::STATUS_FAILURE;
    case BT::NodeStatus::SKIPPED:
      return social_signs_msgs::msg::BtNodeTransition::STATUS_SKIPPED;
    case BT::NodeStatus::IDLE:
    default:
      return social_signs_msgs::msg::BtNodeTransition::STATUS_IDLE;
  }
}

social_signs_msgs::msg::BtTopology extractTreeTopology(
  const BT::Tree & tree,
  const std::string & session_id,
  const std::string & tree_id,
  const std::string & xml_source,
  const std::string & sqlite_log_path)
{
  social_signs_msgs::msg::BtTopology topo;
  topo.session_id = session_id;
  topo.tree_id = tree_id;
  topo.xml_source = xml_source;
  topo.sqlite_log_path = sqlite_log_path;

  const BT::TreeNode * root = tree.rootNode();
  if (root != nullptr) {
    topo.root_uid = root->UID();
    collectTopologyRecursive(root, 0, 0, topo.nodes);
  }
  return topo;
}

// --- SimBtStatusLogger ---

SimBtStatusLogger::SimBtStatusLogger(const BT::Tree & tree)
: BT::StatusChangeLogger()
{
  setTimestampType(BT::TimestampType::absolute);
  enableTransitionToIdle(true);

  if (tree.rootNode() != nullptr) {
    std::vector<social_signs_msgs::msg::BtNodeDescriptor> nodes;
    collectTopologyRecursive(tree.rootNode(), 0, 0, nodes);
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & n : nodes) {
      current_statuses_[n.uid] = social_signs_msgs::msg::BtNodeTransition::STATUS_IDLE;
    }
    subscribeToTreeChanges(tree.rootNode());
  }
}

SimBtStatusLogger::~SimBtStatusLogger()
{
  unsubscribeFromTreeChanges();
}

void SimBtStatusLogger::callback(
  BT::Duration timestamp,
  const BT::TreeNode & node,
  BT::NodeStatus prev_status,
  BT::NodeStatus status)
{
  const int64_t ts_us = std::chrono::duration_cast<std::chrono::microseconds>(timestamp).count();
  const uint16_t uid = node.UID();
  const uint8_t prev_msg = toMsgNodeStatus(prev_status);
  const uint8_t curr_msg = toMsgNodeStatus(status);

  std::lock_guard<std::mutex> lock(mutex_);
  int64_t duration_us = 0;
  auto it = last_change_us_.find(uid);
  if (it != last_change_us_.end() && ts_us >= it->second) {
    duration_us = ts_us - it->second;
  }
  last_change_us_[uid] = ts_us;
  current_statuses_[uid] = curr_msg;

  social_signs_msgs::msg::BtNodeTransition tr;
  tr.timestamp_us = ts_us;
  tr.node_uid = uid;
  tr.prev_status = prev_msg;
  tr.current_status = curr_msg;
  tr.duration_us = duration_us;
  pending_.push_back(std::move(tr));
}

void SimBtStatusLogger::flush()
{
  // Buffered transitions are drained every tick by SocialInterfaceManagerNode.
}

std::vector<social_signs_msgs::msg::BtNodeTransition> SimBtStatusLogger::drainTransitions()
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<social_signs_msgs::msg::BtNodeTransition> out;
  out.swap(pending_);
  return out;
}

std::pair<std::vector<uint16_t>, std::vector<uint8_t>> SimBtStatusLogger::snapshotStatuses() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::pair<uint16_t, uint8_t>> items;
  items.reserve(current_statuses_.size());
  for (const auto & kv : current_statuses_) {
    items.emplace_back(kv.first, kv.second);
  }
  std::sort(items.begin(), items.end());

  std::vector<uint16_t> uids;
  std::vector<uint8_t> statuses;
  uids.reserve(items.size());
  statuses.reserve(items.size());
  for (const auto & kv : items) {
    uids.push_back(kv.first);
    statuses.push_back(kv.second);
  }
  return {std::move(uids), std::move(statuses)};
}

// --- SimSqliteRecorder ---

SimSqliteRecorder::SimSqliteRecorder(
  const BT::Tree & tree,
  const social_signs_msgs::msg::BtTopology & topology,
  const SqliteRecorderConfig & config)
: session_id_(topology.session_id.empty() ? makeSessionId(config.session_tag) : topology.session_id)
{
  const std::string dir_str = expandUserPath(config.log_dir);
  std::filesystem::path dir_path(dir_str.empty() ? "." : dir_str);
  std::filesystem::create_directories(dir_path);

  std::filesystem::path file_path = dir_path / (session_id_ + ".db3");
  int suffix = 1;
  while (std::filesystem::exists(file_path)) {
    file_path = dir_path / (session_id_ + "_" + std::to_string(suffix++) + ".db3");
  }
  db_path_ = file_path.string();

  sqlite_logger_ = std::make_unique<BT::SqliteLogger>(tree, file_path, /*append=*/false);
  sqlite_logger_->enableTransitionToIdle(true);
  sqlite_logger_->setAdditionalCallback(
    [this](
      BT::Duration,
      const BT::TreeNode &,
      BT::NodeStatus,
      BT::NodeStatus) -> std::string {
      return "tick=" + std::to_string(current_tick_.load(std::memory_order_relaxed));
    });

  // Enable WAL and create additive tables before any ticking begins.
  sqlite_logger_->execSqlStatement("PRAGMA journal_mode=WAL; PRAGMA busy_timeout=5000;");
  sqlite_logger_->execSqlStatement(
    "CREATE TABLE IF NOT EXISTS SimSessionMeta ("
    "  key TEXT PRIMARY KEY,"
    "  value TEXT"
    ");"
    "CREATE TABLE IF NOT EXISTS SimTopology ("
    "  node_uid INTEGER PRIMARY KEY,"
    "  parent_uid INTEGER,"
    "  child_index INTEGER,"
    "  name TEXT,"
    "  registration_name TEXT,"
    "  full_path TEXT,"
    "  node_type INTEGER,"
    "  ports_json TEXT"
    ");"
    "CREATE TABLE IF NOT EXISTS SimBlackboard ("
    "  id INTEGER PRIMARY KEY AUTOINCREMENT,"
    "  timestamp_us INTEGER NOT NULL,"
    "  tick_index INTEGER NOT NULL,"
    "  is_full_snapshot INTEGER NOT NULL,"
    "  key TEXT NOT NULL,"
    "  value TEXT NOT NULL"
    ");"
    "CREATE INDEX IF NOT EXISTS idx_sim_bb_ts ON SimBlackboard(timestamp_us);"
    "CREATE INDEX IF NOT EXISTS idx_sim_bb_tick ON SimBlackboard(tick_index);"
    "CREATE TABLE IF NOT EXISTS SimSignEvents ("
    "  id INTEGER PRIMARY KEY AUTOINCREMENT,"
    "  timestamp_us INTEGER NOT NULL,"
    "  tick_index INTEGER NOT NULL,"
    "  event_type TEXT NOT NULL,"
    "  owner_id TEXT,"
    "  priority INTEGER,"
    "  sign_id TEXT,"
    "  channel TEXT,"
    "  mode TEXT,"
    "  speed_limit_mps REAL,"
    "  audio_sign TEXT,"
    "  led_sign TEXT,"
    "  led_r INTEGER,"
    "  led_g INTEGER,"
    "  led_b INTEGER,"
    "  led_pattern TEXT,"
    "  led_freq_hz REAL,"
    "  led_ecu_id INTEGER,"
    "  display_title TEXT,"
    "  display_message TEXT,"
    "  display_expression TEXT"
    ");"
    "CREATE INDEX IF NOT EXISTS idx_sim_sign_ts ON SimSignEvents(timestamp_us);");

  const int rc = sqlite3_open_v2(db_path_.c_str(), &db_, SQLITE_OPEN_READWRITE, nullptr);
  if (rc != SQLITE_OK) {
    const std::string err = db_ != nullptr ? sqlite3_errmsg(db_) : "unknown error";
    if (db_ != nullptr) {
      sqlite3_close(db_);
      db_ = nullptr;
    }
    throw std::runtime_error("Failed to open SQLite DB '" + db_path_ + "': " + err);
  }
  sqlite3_busy_timeout(db_, 5000);
  execChecked(db_, "PRAGMA journal_mode=WAL; PRAGMA synchronous=NORMAL;");

  initSchemaAndMetadata(topology, config);
  prepareStatements();
}

SimSqliteRecorder::~SimSqliteRecorder()
{
  closeStatementsAndDb();
  if (sqlite_logger_) {
    sqlite_logger_->flush();
    sqlite_logger_.reset();
  }
}

void SimSqliteRecorder::initSchemaAndMetadata(
  const social_signs_msgs::msg::BtTopology & topology,
  const SqliteRecorderConfig & config)
{
  std::lock_guard<std::mutex> lock(db_mutex_);
  execChecked(db_, "BEGIN TRANSACTION;");
  try {
    sqlite3_stmt * meta_stmt = nullptr;
    if (sqlite3_prepare_v2(
        db_,
        "INSERT OR REPLACE INTO SimSessionMeta(key, value) VALUES (?, ?);",
        -1, &meta_stmt, nullptr) != SQLITE_OK)
    {
      throw std::runtime_error(sqlite3_errmsg(db_));
    }

    auto put_meta = [&](const std::string & k, const std::string & v) {
      sqlite3_reset(meta_stmt);
      sqlite3_clear_bindings(meta_stmt);
      bindText(meta_stmt, 1, k);
      bindText(meta_stmt, 2, v);
      if (sqlite3_step(meta_stmt) != SQLITE_DONE) {
        std::string err = sqlite3_errmsg(db_);
        sqlite3_finalize(meta_stmt);
        throw std::runtime_error("Failed to insert SimSessionMeta: " + err);
      }
    };

    put_meta("schema_version", "1");
    put_meta("session_id", session_id_);
    put_meta("session_tag", config.session_tag);
    put_meta("tree_id", topology.tree_id);
    put_meta("root_uid", std::to_string(topology.root_uid));
    put_meta("bt_xml_file", config.bt_xml_file);
    put_meta("created_iso", formatTimestampIso());
    put_meta("start_timestamp_us", std::to_string(highResEpochMicros()));
    put_meta("tick_rate_hz", std::to_string(config.tick_rate_hz));
    put_meta("nominal_max_vel_mps", std::to_string(config.nominal_max_vel_mps));
    sqlite3_finalize(meta_stmt);

    sqlite3_stmt * topo_stmt = nullptr;
    if (sqlite3_prepare_v2(
        db_,
        "INSERT OR REPLACE INTO SimTopology("
        "  node_uid, parent_uid, child_index, name, registration_name, full_path, node_type, ports_json"
        ") VALUES (?, ?, ?, ?, ?, ?, ?, ?);",
        -1, &topo_stmt, nullptr) != SQLITE_OK)
    {
      throw std::runtime_error(sqlite3_errmsg(db_));
    }

    for (const auto & n : topology.nodes) {
      sqlite3_reset(topo_stmt);
      sqlite3_clear_bindings(topo_stmt);
      sqlite3_bind_int(topo_stmt, 1, static_cast<int>(n.uid));
      sqlite3_bind_int(topo_stmt, 2, static_cast<int>(n.parent_uid));
      sqlite3_bind_int(topo_stmt, 3, static_cast<int>(n.child_index));
      bindText(topo_stmt, 4, n.name);
      bindText(topo_stmt, 5, n.registration_name);
      bindText(topo_stmt, 6, n.full_path);
      sqlite3_bind_int(topo_stmt, 7, static_cast<int>(n.node_type));
      bindText(topo_stmt, 8, formatPortsJson(n.port_keys, n.port_values));
      if (sqlite3_step(topo_stmt) != SQLITE_DONE) {
        std::string err = sqlite3_errmsg(db_);
        sqlite3_finalize(topo_stmt);
        throw std::runtime_error("Failed to insert SimTopology: " + err);
      }
    }
    sqlite3_finalize(topo_stmt);

    execChecked(db_, "COMMIT;");
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK;", nullptr, nullptr, nullptr);
    throw;
  }
}

void SimSqliteRecorder::prepareStatements()
{
  std::lock_guard<std::mutex> lock(db_mutex_);
  if (sqlite3_prepare_v2(
      db_,
      "INSERT INTO SimBlackboard(timestamp_us, tick_index, is_full_snapshot, key, value) "
      "VALUES (?, ?, ?, ?, ?);",
      -1, &insert_bb_stmt_, nullptr) != SQLITE_OK)
  {
    throw std::runtime_error(sqlite3_errmsg(db_));
  }

  if (sqlite3_prepare_v2(
      db_,
      "INSERT INTO SimSignEvents("
      "  timestamp_us, tick_index, event_type, owner_id, priority, sign_id, channel, mode, "
      "  speed_limit_mps, audio_sign, led_sign, led_r, led_g, led_b, led_pattern, led_freq_hz, "
      "  led_ecu_id, display_title, display_message, display_expression"
      ") VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);",
      -1, &insert_sign_stmt_, nullptr) != SQLITE_OK)
  {
    throw std::runtime_error(sqlite3_errmsg(db_));
  }
}

void SimSqliteRecorder::closeStatementsAndDb()
{
  std::lock_guard<std::mutex> lock(db_mutex_);
  if (insert_bb_stmt_ != nullptr) {
    sqlite3_finalize(insert_bb_stmt_);
    insert_bb_stmt_ = nullptr;
  }
  if (insert_sign_stmt_ != nullptr) {
    sqlite3_finalize(insert_sign_stmt_);
    insert_sign_stmt_ = nullptr;
  }
  if (db_ != nullptr) {
    sqlite3_close(db_);
    db_ = nullptr;
  }
}

void SimSqliteRecorder::setCurrentTick(uint64_t tick)
{
  current_tick_.store(tick, std::memory_order_relaxed);
}

void SimSqliteRecorder::recordBlackboardDelta(
  int64_t timestamp_us,
  uint64_t tick_index,
  bool is_full_snapshot,
  const std::vector<std::pair<std::string, std::string>> & deltas)
{
  if (deltas.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(db_mutex_);
  if (db_ == nullptr || insert_bb_stmt_ == nullptr) {
    return;
  }

  if (sqlite3_exec(db_, "BEGIN TRANSACTION;", nullptr, nullptr, nullptr) != SQLITE_OK) {
    return;
  }
  for (const auto & kv : deltas) {
    sqlite3_reset(insert_bb_stmt_);
    sqlite3_clear_bindings(insert_bb_stmt_);
    sqlite3_bind_int64(insert_bb_stmt_, 1, timestamp_us);
    sqlite3_bind_int64(insert_bb_stmt_, 2, static_cast<int64_t>(tick_index));
    sqlite3_bind_int(insert_bb_stmt_, 3, is_full_snapshot ? 1 : 0);
    bindText(insert_bb_stmt_, 4, kv.first);
    bindText(insert_bb_stmt_, 5, kv.second);
    if (sqlite3_step(insert_bb_stmt_) != SQLITE_DONE) {
      sqlite3_exec(db_, "ROLLBACK;", nullptr, nullptr, nullptr);
      return;
    }
  }
  sqlite3_exec(db_, "COMMIT;", nullptr, nullptr, nullptr);
}

void SimSqliteRecorder::recordSignEvent(const SignEventRecord & ev)
{
  std::lock_guard<std::mutex> lock(db_mutex_);
  if (db_ == nullptr || insert_sign_stmt_ == nullptr) {
    return;
  }

  sqlite3_reset(insert_sign_stmt_);
  sqlite3_clear_bindings(insert_sign_stmt_);
  sqlite3_bind_int64(insert_sign_stmt_, 1, ev.timestamp_us);
  sqlite3_bind_int64(insert_sign_stmt_, 2, static_cast<int64_t>(ev.tick_index));
  bindText(insert_sign_stmt_, 3, ev.event_type);
  bindText(insert_sign_stmt_, 4, ev.owner_id);
  sqlite3_bind_int(insert_sign_stmt_, 5, static_cast<int>(ev.priority));
  bindText(insert_sign_stmt_, 6, ev.sign_id);
  bindText(insert_sign_stmt_, 7, ev.channel);
  bindText(insert_sign_stmt_, 8, ev.mode);
  sqlite3_bind_double(insert_sign_stmt_, 9, ev.speed_limit_mps);
  bindText(insert_sign_stmt_, 10, ev.audio_sign);
  bindText(insert_sign_stmt_, 11, ev.led_sign);
  sqlite3_bind_int(insert_sign_stmt_, 12, static_cast<int>(ev.led_r));
  sqlite3_bind_int(insert_sign_stmt_, 13, static_cast<int>(ev.led_g));
  sqlite3_bind_int(insert_sign_stmt_, 14, static_cast<int>(ev.led_b));
  bindText(insert_sign_stmt_, 15, ev.led_pattern);
  sqlite3_bind_double(insert_sign_stmt_, 16, static_cast<double>(ev.led_freq_hz));
  sqlite3_bind_int(insert_sign_stmt_, 17, static_cast<int>(ev.led_ecu_id));
  bindText(insert_sign_stmt_, 18, ev.display_title);
  bindText(insert_sign_stmt_, 19, ev.display_message);
  bindText(insert_sign_stmt_, 20, ev.display_expression);
  sqlite3_step(insert_sign_stmt_);
}

void SimSqliteRecorder::flush()
{
  if (sqlite_logger_) {
    sqlite_logger_->flush();
  }
}

}  // namespace social_interfaces::sim

