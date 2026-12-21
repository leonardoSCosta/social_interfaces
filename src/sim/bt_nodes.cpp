#include "social_interfaces/sim/bt_nodes.hpp"

#include <chrono>
#include <cstdlib>
#include <stdexcept>

namespace social_interfaces::sim
{

namespace
{
bool tryParseDouble(const std::string & s, double & out)
{
  if (s.empty()) {
    return false;
  }
  char * end = nullptr;
  out = std::strtod(s.c_str(), &end);
  return end != s.c_str() && *end == '\0';
}

double defaultSteadyNow()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

bool comparePredicateValues(
  const std::string & lhs,
  const std::string & op,
  const std::string & rhs)
{
  double lnum = 0.0;
  double rnum = 0.0;
  const bool numeric = tryParseDouble(lhs, lnum) && tryParseDouble(rhs, rnum);

  if (op == "==" || op == "=") {
    return numeric ? (lnum == rnum) : (lhs == rhs);
  }
  if (op == "!=") {
    return numeric ? (lnum != rnum) : (lhs != rhs);
  }
  if (op == "<") {
    return numeric ? (lnum < rnum) : (lhs < rhs);
  }
  if (op == "<=") {
    return numeric ? (lnum <= rnum) : (lhs <= rhs);
  }
  if (op == ">") {
    return numeric ? (lnum > rnum) : (lhs > rhs);
  }
  if (op == ">=") {
    return numeric ? (lnum >= rnum) : (lhs >= rhs);
  }
  return false;
}

// --- CheckSocialPredicate ---

CheckSocialPredicate::CheckSocialPredicate(
  const std::string & name,
  const BT::NodeConfig & config,
  SimBtContext * ctx)
: BT::ConditionNode(name, config), ctx_(ctx)
{
}

BT::PortsList CheckSocialPredicate::providedPorts()
{
  return {
    BT::InputPort<std::string>("key", "Predicate key in WorldState / Blackboard"),
    BT::InputPort<std::string>("op", "==", "Comparison operator: ==, !=, <, <=, >, >="),
    BT::InputPort<std::string>("value", "Expected value"),
  };
}

BT::NodeStatus CheckSocialPredicate::tick()
{
  if (!ctx_ || !ctx_->world) {
    return BT::NodeStatus::FAILURE;
  }
  const auto key = getInput<std::string>("key");
  const auto expected = getInput<std::string>("value");
  const std::string op = getInput<std::string>("op").value_or("==");
  if (!key || !expected) {
    return BT::NodeStatus::FAILURE;
  }

  const auto actual = ctx_->world->getPredicate(key.value());
  if (!actual.has_value()) {
    return BT::NodeStatus::FAILURE;
  }
  return comparePredicateValues(*actual, op, expected.value())
    ? BT::NodeStatus::SUCCESS
    : BT::NodeStatus::FAILURE;
}

// --- CheckPrecond ---

CheckPrecond::CheckPrecond(
  const std::string & name,
  const BT::NodeConfig & config,
  SimBtContext * ctx)
: BT::ConditionNode(name, config), ctx_(ctx)
{
}

BT::PortsList CheckPrecond::providedPorts()
{
  return {
    BT::InputPort<std::string>("key", "Precondition key (map/internal/perloc)"),
    BT::InputPort<std::string>("op", "==", "Comparison operator: ==, !=, <, <=, >, >="),
    BT::InputPort<std::string>("value", "Expected value"),
  };
}

BT::NodeStatus CheckPrecond::tick()
{
  if (!ctx_ || !ctx_->world) {
    return BT::NodeStatus::FAILURE;
  }
  const auto key = getInput<std::string>("key");
  const auto expected = getInput<std::string>("value");
  const std::string op = getInput<std::string>("op").value_or("==");
  if (!key || !expected) {
    return BT::NodeStatus::FAILURE;
  }

  // First check Blackboard directly (for perloc or tree-local keys), then WorldState.
  std::string actual;
  if (auto bb = config().blackboard; bb && bb->get<std::string>(key.value(), actual)) {
    return comparePredicateValues(actual, op, expected.value())
      ? BT::NodeStatus::SUCCESS
      : BT::NodeStatus::FAILURE;
  }

  const auto ws_val = ctx_->world->getPredicate(key.value());
  if (!ws_val.has_value()) {
    return BT::NodeStatus::FAILURE;
  }
  return comparePredicateValues(*ws_val, op, expected.value())
    ? BT::NodeStatus::SUCCESS
    : BT::NodeStatus::FAILURE;
}

// --- EmitSocialSign ---

EmitSocialSign::EmitSocialSign(
  const std::string & name,
  const BT::NodeConfig & config,
  SimBtContext * ctx)
: BT::StatefulActionNode(name, config), ctx_(ctx), owner_id_("bt:" + name + ":" + std::to_string(UID()))
{
}

BT::PortsList EmitSocialSign::providedPorts()
{
  return {
    BT::InputPort<std::string>("sign", "CARE sign ID from care_signs.yaml"),
    BT::InputPort<int>("priority", 2, "Priority level (0=P0 .. 3=P3)"),
    BT::InputPort<bool>("sustain", true, "If true, stay RUNNING until preempted"),
    BT::InputPort<double>("hold_sec", 0.0, "Optional finite hold time in seconds (when sustain=false)"),
  };
}

BT::NodeStatus EmitSocialSign::onStart()
{
  if (!ctx_ || !ctx_->care_catalog || !ctx_->arbiter) {
    return BT::NodeStatus::FAILURE;
  }

  const auto sign_id = getInput<std::string>("sign");
  if (!sign_id || sign_id.value().empty()) {
    return BT::NodeStatus::FAILURE;
  }

  const int prio_int = getInput<int>("priority").value_or(2);
  const uint8_t priority = static_cast<uint8_t>(std::clamp(prio_int, 0, 3));
  sustain_ = getInput<bool>("sustain").value_or(true);
  hold_sec_ = std::max(0.0, getInput<double>("hold_sec").value_or(0.0));

  const CareSignSpec * spec = ctx_->care_catalog->find(sign_id.value());
  if (spec == nullptr) {
    return BT::NodeStatus::FAILURE;
  }

  active_sign_ = spec->id;
  active_priority_ = priority;
  started_at_sec_ = ctx_->callbacks.now_sec ? ctx_->callbacks.now_sec() : defaultSteadyNow();

  const ArbitrationResult arb = ctx_->arbiter->acquire(owner_id_, priority, *spec);
  active_ = true;

  if (ctx_->callbacks.on_acquire) {
    ctx_->callbacks.on_acquire(owner_id_, priority, *spec, arb);
  }

  if (sustain_ || hold_sec_ > 0.0) {
    return BT::NodeStatus::RUNNING;
  }
  return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus EmitSocialSign::onRunning()
{
  if (sustain_) {
    return BT::NodeStatus::RUNNING;
  }
  const double now = ctx_->callbacks.now_sec ? ctx_->callbacks.now_sec() : defaultSteadyNow();
  if ((now - started_at_sec_) >= hold_sec_) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void EmitSocialSign::releaseOwned()
{
  if (!active_) {
    return;
  }
  active_ = false;
  if (ctx_ && ctx_->arbiter) {
    ctx_->arbiter->release(owner_id_);
  }
  if (ctx_ && ctx_->callbacks.on_release) {
    ctx_->callbacks.on_release(owner_id_, true, active_priority_);
  }
}

void EmitSocialSign::onHalted()
{
  releaseOwned();
}

// --- SetPerlocEffect ---

SetPerlocEffect::SetPerlocEffect(
  const std::string & name,
  const BT::NodeConfig & config,
  SimBtContext * ctx)
: BT::SyncActionNode(name, config), ctx_(ctx)
{
}

BT::PortsList SetPerlocEffect::providedPorts()
{
  return {
    BT::InputPort<std::string>("key", "Perloc attribute name (e.g. infraction, preference)"),
    BT::InputPort<std::string>("value", "Attribute value (e.g. grave, robot, human)"),
  };
}

BT::NodeStatus SetPerlocEffect::tick()
{
  const auto key = getInput<std::string>("key");
  const auto value = getInput<std::string>("value");
  if (!key || !value) {
    return BT::NodeStatus::FAILURE;
  }

  const std::string full_key = "perloc_" + key.value();
  if (auto bb = config().blackboard) {
    bb->set<std::string>(full_key, value.value());
  }
  if (ctx_ && ctx_->world) {
    ctx_->world->setPredicate(full_key, value.value());
  }
  if (ctx_ && ctx_->param_modulator) {
    ctx_->param_modulator->applyPerlocEffect(key.value(), value.value());
  }
  return BT::NodeStatus::SUCCESS;
}

// --- TimeWindowCondition (Decorator tw) ---

TimeWindowCondition::TimeWindowCondition(
  const std::string & name,
  const BT::NodeConfig & config,
  SimBtContext * ctx)
: BT::DecoratorNode(name, config), ctx_(ctx)
{
}

BT::PortsList TimeWindowCondition::providedPorts()
{
  return {
    BT::InputPort<double>("window_sec", 0.5, "Duration (s) child must stay true"),
  };
}

double TimeWindowCondition::currentTime() const
{
  return (ctx_ && ctx_->callbacks.now_sec) ? ctx_->callbacks.now_sec() : defaultSteadyNow();
}

BT::NodeStatus TimeWindowCondition::tick()
{
  const double window_sec = std::max(0.0, getInput<double>("window_sec").value_or(0.5));
  const BT::NodeStatus child_status = child_node_->executeTick();

  if (child_status == BT::NodeStatus::RUNNING) {
    return BT::NodeStatus::RUNNING;
  }
  if (child_status == BT::NodeStatus::FAILURE) {
    tracking_ = false;
    resetChild();
    return BT::NodeStatus::FAILURE;
  }

  const double now = currentTime();
  if (!tracking_) {
    tracking_ = true;
    first_success_sec_ = now;
  }

  if ((now - first_success_sec_) >= window_sec) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void TimeWindowCondition::halt()
{
  tracking_ = false;
  BT::DecoratorNode::halt();
}

void registerSimBtNodes(BT::BehaviorTreeFactory & factory, SimBtContext * ctx)
{
  factory.registerBuilder<CheckSocialPredicate>(
    "CheckSocialPredicate",
    [ctx](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<CheckSocialPredicate>(name, config, ctx);
    });

  factory.registerBuilder<CheckPrecond>(
    "CheckPrecond",
    [ctx](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<CheckPrecond>(name, config, ctx);
    });

  factory.registerBuilder<EmitSocialSign>(
    "EmitSocialSign",
    [ctx](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<EmitSocialSign>(name, config, ctx);
    });

  factory.registerBuilder<SetPerlocEffect>(
    "SetPerlocEffect",
    [ctx](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<SetPerlocEffect>(name, config, ctx);
    });

  factory.registerBuilder<TimeWindowCondition>(
    "TimeWindowCondition",
    [ctx](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<TimeWindowCondition>(name, config, ctx);
    });
}

}  // namespace social_interfaces::sim

