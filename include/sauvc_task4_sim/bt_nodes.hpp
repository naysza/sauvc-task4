#pragma once
// ─────────────────────────────────────────────────────────────────────────────
//  sauvc_task4_sim  ·  bt_nodes.hpp
//
//  BehaviorTree.CPP v4 nodes for SAUVC 2026 Task 4:
//  Communication & Localization (coloured-flare bump, ordered sequence).
//
//  All nodes are PURE BT — zero ROS 2 code here.
//  ROS ↔ Blackboard bridging lives in bt_executor_main.cpp.
// ─────────────────────────────────────────────────────────────────────────────

#include <behaviortree_cpp/behavior_tree.h>
#include <behaviortree_cpp/bt_factory.h>

#include <string>
#include <array>
#include <chrono>

// ── Blackboard key names (single source-of-truth) ─────────────────────────
namespace BB {
  // Inputs (written by ROS node, read by BT)
  constexpr char DEPTH[]            = "depth";            // double, m +down
  constexpr char FLARE_VISIBLE[]    = "flare_visible";    // bool
  constexpr char FLARE_COLOR[]      = "flare_color";      // string: "R"|"Y"|"B"|""
  constexpr char FLARE_YAW_ERR[]    = "flare_yaw_error";  // double, px +right
  constexpr char FLARE_DIST[]       = "flare_dist";       // double, px (proxy for range)
  constexpr char BALL_DROPPED[]     = "ball_dropped";     // bool (flare bumped → ball fell)
  constexpr char ORDER[]            = "order";            // string e.g. "R-B-Y"

  // Outputs (written by BT, read by ROS node)
  constexpr char CMD_HEAVE[]        = "cmd_heave";        // double -1..+1, +1=down
  constexpr char CMD_SURGE[]        = "cmd_surge";        // double -1..+1, +1=fwd
  constexpr char CMD_SWAY[]         = "cmd_sway";         // double -1..+1, +1=right
  constexpr char CMD_YAW[]          = "cmd_yaw";          // double -1..+1, +1=CW
  constexpr char MISSION_STATUS[]   = "mission_status";   // string

  // Internal state
  constexpr char BUMPED_COUNT[]     = "bumped_count";     // int
  constexpr char CURRENT_TARGET[]   = "current_target";   // string: "R"|"Y"|"B"
  constexpr char IN_ORDER[]         = "in_order";         // bool
}

// ─────────────────────────────────────────────────────────────────────────────
//  ConditionNodes
// ─────────────────────────────────────────────────────────────────────────────

// Returns SUCCESS if depth ≥ target_depth (AUV is deep enough to operate)
class IsAtDepth : public BT::ConditionNode {
public:
  IsAtDepth(const std::string& name, const BT::NodeConfig& cfg)
    : BT::ConditionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("target_depth", 1.0, "metres, positive-down"),
      BT::InputPort<double>(BB::DEPTH)
    };
  }
  BT::NodeStatus tick() override;
};

// Returns SUCCESS if a flare of the expected colour is visible in frame
class IsTargetFlareVisible : public BT::ConditionNode {
public:
  IsTargetFlareVisible(const std::string& name, const BT::NodeConfig& cfg)
    : BT::ConditionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<bool>(BB::FLARE_VISIBLE),
      BT::InputPort<std::string>(BB::FLARE_COLOR),
      BT::InputPort<std::string>(BB::CURRENT_TARGET)
    };
  }
  BT::NodeStatus tick() override;
};

// Returns SUCCESS once all 3 flares have been bumped
class AllFlaresBumped : public BT::ConditionNode {
public:
  AllFlaresBumped(const std::string& name, const BT::NodeConfig& cfg)
    : BT::ConditionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return { BT::InputPort<int>(BB::BUMPED_COUNT) };
  }
  BT::NodeStatus tick() override;
};

// ─────────────────────────────────────────────────────────────────────────────
//  ActionNodes (StatefulActionNode = can return RUNNING)
// ─────────────────────────────────────────────────────────────────────────────

// Dive to operating depth before any task work
class DiveToDepth : public BT::StatefulActionNode {
public:
  DiveToDepth(const std::string& name, const BT::NodeConfig& cfg)
    : BT::StatefulActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>("target_depth", 1.0, "metres"),
      BT::InputPort<double>("depth_tol",    0.1,  "metres"),
      BT::InputPort<double>(BB::DEPTH),
      BT::OutputPort<double>(BB::CMD_HEAVE),
      BT::OutputPort<std::string>(BB::MISSION_STATUS)
    };
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void           onHalted() override;
};

// Parse the order string ("R-B-Y") and set CURRENT_TARGET to the next colour
// to bump, given how many have already been bumped.
class SetNextTarget : public BT::SyncActionNode {
public:
  SetNextTarget(const std::string& name, const BT::NodeConfig& cfg)
    : BT::SyncActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<std::string>(BB::ORDER),
      BT::InputPort<int>(BB::BUMPED_COUNT),
      BT::OutputPort<std::string>(BB::CURRENT_TARGET)
    };
  }
  BT::NodeStatus tick() override;
};

// Search / rotate in place until target flare becomes visible
class SearchForFlare : public BT::StatefulActionNode {
public:
  SearchForFlare(const std::string& name, const BT::NodeConfig& cfg)
    : BT::StatefulActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<bool>(BB::FLARE_VISIBLE),
      BT::InputPort<std::string>(BB::FLARE_COLOR),
      BT::InputPort<std::string>(BB::CURRENT_TARGET),
      BT::InputPort<double>("search_yaw_rate", 0.3, "-1..+1"),
      BT::OutputPort<double>(BB::CMD_YAW),
      BT::OutputPort<double>(BB::CMD_SURGE),
      BT::OutputPort<double>(BB::CMD_SWAY)
    };
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void           onHalted() override;
};

// Align laterally with the visible flare (null yaw error)
class AlignWithFlare : public BT::StatefulActionNode {
public:
  AlignWithFlare(const std::string& name, const BT::NodeConfig& cfg)
    : BT::StatefulActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>(BB::FLARE_YAW_ERR),
      BT::InputPort<double>("yaw_kp",       0.004, "proportional gain px→cmd"),
      BT::InputPort<double>("align_tol_px", 15.0,  "pixels"),
      BT::OutputPort<double>(BB::CMD_YAW),
      BT::OutputPort<double>(BB::CMD_SURGE),
      BT::OutputPort<double>(BB::CMD_SWAY)
    };
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void           onHalted() override;
};

// Surge forward until close enough to bump, then register the bump
class ApproachAndBump : public BT::StatefulActionNode {
public:
  ApproachAndBump(const std::string& name, const BT::NodeConfig& cfg)
    : BT::StatefulActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<double>(BB::FLARE_DIST),
      BT::InputPort<bool>(BB::BALL_DROPPED),
      BT::InputPort<double>("bump_dist_px",   60.0, "px threshold for 'close enough'"),
      BT::InputPort<double>("surge_speed",     0.4,  "-1..+1"),
      BT::InputPort<double>("reverse_sec",     1.5,  "s to back off after bump"),
      BT::InputPort<std::string>(BB::CURRENT_TARGET),
      BT::InputPort<int>(BB::BUMPED_COUNT),
      BT::OutputPort<double>(BB::CMD_SURGE),
      BT::OutputPort<double>(BB::CMD_YAW),
      BT::OutputPort<int>(BB::BUMPED_COUNT),
      BT::OutputPort<bool>(BB::BALL_DROPPED)
    };
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void           onHalted() override;

private:
  enum class Phase { APPROACH, BUMPING, REVERSING };
  Phase  phase_{Phase::APPROACH};
  std::chrono::steady_clock::time_point phase_start_;
};

// Verify whether the bumps happened in the specified order; set IN_ORDER flag
class CheckOrderCompliance : public BT::SyncActionNode {
public:
  CheckOrderCompliance(const std::string& name, const BT::NodeConfig& cfg)
    : BT::SyncActionNode(name, cfg) {}

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<int>(BB::BUMPED_COUNT),
      BT::OutputPort<bool>(BB::IN_ORDER),
      BT::OutputPort<std::string>(BB::MISSION_STATUS)
    };
  }
  BT::NodeStatus tick() override;
};

// ── factory registration helper ───────────────────────────────────────────────
void registerTask4Nodes(BT::BehaviorTreeFactory& factory);
