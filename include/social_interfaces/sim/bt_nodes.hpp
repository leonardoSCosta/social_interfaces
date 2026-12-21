#ifndef SOCIAL_INTERFACES__SIM__BT_NODES_HPP_
#define SOCIAL_INTERFACES__SIM__BT_NODES_HPP_

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/condition_node.h>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/action_node.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "social_interfaces/sim/care_catalog.hpp"
#include "social_interfaces/sim/media_channel_arbiter.hpp"
#include "social_interfaces/sim/nav2_param_modulator.hpp"
#include "social_interfaces/sim/world_state_bridge.hpp"

namespace social_interfaces::sim
{

struct SignDispatchCallbacks
{
  std::function<void(const std::string & owner_id, uint8_t priority, const CareSignSpec & spec,
    const ArbitrationResult & arb)> on_acquire;
  std::function<void(const std::string & owner_id, bool stop_audio, uint8_t priority)> on_release;
  std::function<double()> now_sec;
};

struct SimBtContext
{
  WorldStateBridge * world{nullptr};
  const CareCatalog * care_catalog{nullptr};
  MediaChannelArbiter * arbiter{nullptr};
  Nav2ParamModulator * param_modulator{nullptr};
  SignDispatchCallbacks callbacks;
};

bool comparePredicateValues(
  const std::string & lhs,
  const std::string & op,
  const std::string & rhs);

/**
 * @brief BT.CPP v4 ConditionNode evaluating MoLIC-HRI es: predicates.
 */
class CheckSocialPredicate : public BT::ConditionNode
{
public:
  CheckSocialPredicate(
    const std::string & name,
    const BT::NodeConfig & config,
    SimBtContext * ctx);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  SimBtContext * ctx_;
};

/**
 * @brief BT.CPP v4 ConditionNode evaluating deterministic precond expressions.
 */
class CheckPrecond : public BT::ConditionNode
{
public:
  CheckPrecond(
    const std::string & name,
    const BT::NodeConfig & config,
    SimBtContext * ctx);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  SimBtContext * ctx_;
};

/**
 * @brief BT.CPP v4 StatefulActionNode dispatching a CARE multimodal sign via MediaChannelArbiter.
 *
 * Acquires channel leases on start, holds them while sustain=true (returning RUNNING so
 * ReactiveFallback can preempt immediately), and releases leases + cancels audio in onHalted().
 */
class EmitSocialSign : public BT::StatefulActionNode
{
public:
  EmitSocialSign(
    const std::string & name,
    const BT::NodeConfig & config,
    SimBtContext * ctx);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void releaseOwned();

  SimBtContext * ctx_;
  std::string owner_id_;
  std::string active_sign_;
  uint8_t active_priority_{3};
  double started_at_sec_{0.0};
  double hold_sec_{0.0};
  bool sustain_{true};
  bool active_{false};
};

/**
 * @brief BT.CPP v4 SyncActionNode persisting perloc effects on Blackboard/WorldState
 *        and asynchronously modulating Nav2 parameters (ProxemicLayer / SocialPeopleCritic).
 */
class SetPerlocEffect : public BT::SyncActionNode
{
public:
  SetPerlocEffect(
    const std::string & name,
    const BT::NodeConfig & config,
    SimBtContext * ctx);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  SimBtContext * ctx_;
};

/**
 * @brief BT.CPP v4 DecoratorNode implementing the CARE input temporal window `tw`.
 *
 * Returns SUCCESS only when its child succeeds continuously for at least `window_sec`.
 */
class TimeWindowCondition : public BT::DecoratorNode
{
public:
  TimeWindowCondition(
    const std::string & name,
    const BT::NodeConfig & config,
    SimBtContext * ctx);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
  void halt() override;

private:
  double currentTime() const;

  SimBtContext * ctx_;
  bool tracking_{false};
  double first_success_sec_{0.0};
};

void registerSimBtNodes(BT::BehaviorTreeFactory & factory, SimBtContext * ctx);

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__BT_NODES_HPP_

