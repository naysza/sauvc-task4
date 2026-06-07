// ─────────────────────────────────────────────────────────────────────────────
//  sauvc_task4_sim  ·  bt_nodes.cpp
//
//  Implements all BT leaf nodes for SAUVC 2026 Task 4.
//  ZERO ROS 2 code — only BT blackboard reads/writes.
// ─────────────────────────────────────────────────────────────────────────────

#include "sauvc_task4_sim/bt_nodes.hpp"

#include <sstream>
#include <vector>
#include <algorithm>
#include <cmath>
#include <chrono>

using namespace std::chrono_literals;

// ─────────────────────────────────────────────────────────────────────────────
//  Helpers
// ─────────────────────────────────────────────────────────────────────────────

static std::vector<std::string> splitOrder(const std::string& order) {
  // "R-B-Y" → {"R","B","Y"}
  std::vector<std::string> tokens;
  std::stringstream ss(order);
  std::string tok;
  while (std::getline(ss, tok, '-')) {
    if (!tok.empty()) tokens.push_back(tok);
  }
  return tokens;
}

static double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

// ─────────────────────────────────────────────────────────────────────────────
//  IsAtDepth
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus IsAtDepth::tick() {
  double target{1.0}, depth{0.0};
  getInput("target_depth", target);
  getInput(BB::DEPTH, depth);
  return (depth >= target) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ─────────────────────────────────────────────────────────────────────────────
//  IsTargetFlareVisible
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus IsTargetFlareVisible::tick() {
  bool visible{false};
  std::string color{""}, target{""};
  getInput(BB::FLARE_VISIBLE,  visible);
  getInput(BB::FLARE_COLOR,    color);
  getInput(BB::CURRENT_TARGET, target);
  return (visible && color == target) ? BT::NodeStatus::SUCCESS
                                      : BT::NodeStatus::FAILURE;
}

// ─────────────────────────────────────────────────────────────────────────────
//  AllFlaresBumped
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus AllFlaresBumped::tick() {
  int count{0};
  getInput(BB::BUMPED_COUNT, count);
  return (count >= 3) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ─────────────────────────────────────────────────────────────────────────────
//  DiveToDepth
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus DiveToDepth::onStart() {
  setOutput(BB::MISSION_STATUS, std::string("DIVING"));
  setOutput(BB::CMD_HEAVE, 0.6);  // start sinking
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus DiveToDepth::onRunning() {
  double target{1.0}, tol{0.1}, depth{0.0};
  getInput("target_depth", target);
  getInput("depth_tol",    tol);
  getInput(BB::DEPTH,      depth);

  if (depth >= target - tol) {
    setOutput(BB::CMD_HEAVE, 0.0);  // hold
    setOutput(BB::MISSION_STATUS, std::string("DEPTH_OK"));
    return BT::NodeStatus::SUCCESS;
  }
  // proportional control toward target depth
  double err  = target - depth;
  double cmd  = clamp(err * 0.5, 0.2, 0.8);
  setOutput(BB::CMD_HEAVE, cmd);
  return BT::NodeStatus::RUNNING;
}

void DiveToDepth::onHalted() {
  setOutput(BB::CMD_HEAVE, 0.0);
}

// ─────────────────────────────────────────────────────────────────────────────
//  SetNextTarget
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus SetNextTarget::tick() {
  std::string order{""};
  int count{0};
  getInput(BB::ORDER,        order);
  getInput(BB::BUMPED_COUNT, count);

  auto tokens = splitOrder(order);
  if (tokens.empty()) {
    // No order received yet — default to searching R first
    setOutput(BB::CURRENT_TARGET, std::string("R"));
    return BT::NodeStatus::SUCCESS;
  }
  if (count >= static_cast<int>(tokens.size())) {
    // All done
    return BT::NodeStatus::FAILURE;
  }
  setOutput(BB::CURRENT_TARGET, tokens[static_cast<size_t>(count)]);
  return BT::NodeStatus::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
//  SearchForFlare
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus SearchForFlare::onStart() {
  double rate{0.3};
  getInput("search_yaw_rate", rate);
  setOutput(BB::CMD_YAW,   rate);
  setOutput(BB::CMD_SURGE, 0.0);
  setOutput(BB::CMD_SWAY,  0.0);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SearchForFlare::onRunning() {
  bool visible{false};
  std::string color{""}, target{""};
  getInput(BB::FLARE_VISIBLE,  visible);
  getInput(BB::FLARE_COLOR,    color);
  getInput(BB::CURRENT_TARGET, target);

  if (visible && color == target) {
    setOutput(BB::CMD_YAW, 0.0);
    return BT::NodeStatus::SUCCESS;
  }
  // keep rotating
  double rate{0.3};
  getInput("search_yaw_rate", rate);
  setOutput(BB::CMD_YAW, rate);
  return BT::NodeStatus::RUNNING;
}

void SearchForFlare::onHalted() {
  setOutput(BB::CMD_YAW,   0.0);
  setOutput(BB::CMD_SURGE, 0.0);
  setOutput(BB::CMD_SWAY,  0.0);
}

// ─────────────────────────────────────────────────────────────────────────────
//  AlignWithFlare
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus AlignWithFlare::onStart() {
  setOutput(BB::CMD_SURGE, 0.0);
  setOutput(BB::CMD_SWAY,  0.0);
  setOutput(BB::CMD_YAW,   0.0);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AlignWithFlare::onRunning() {
  double yaw_err{0.0}, kp{0.004}, tol{15.0};
  getInput(BB::FLARE_YAW_ERR,  yaw_err);
  getInput("yaw_kp",           kp);
  getInput("align_tol_px",     tol);

  if (std::fabs(yaw_err) <= tol) {
    setOutput(BB::CMD_YAW, 0.0);
    return BT::NodeStatus::SUCCESS;
  }
  double cmd_yaw = clamp(yaw_err * kp, -0.5, 0.5);
  setOutput(BB::CMD_YAW,   cmd_yaw);
  setOutput(BB::CMD_SURGE, 0.0);
  setOutput(BB::CMD_SWAY,  0.0);
  return BT::NodeStatus::RUNNING;
}

void AlignWithFlare::onHalted() {
  setOutput(BB::CMD_YAW,   0.0);
  setOutput(BB::CMD_SURGE, 0.0);
  setOutput(BB::CMD_SWAY,  0.0);
}

// ─────────────────────────────────────────────────────────────────────────────
//  ApproachAndBump
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus ApproachAndBump::onStart() {
  phase_ = Phase::APPROACH;
  phase_start_ = std::chrono::steady_clock::now();
  double spd{0.4};
  getInput("surge_speed", spd);
  setOutput(BB::CMD_SURGE, spd);
  setOutput(BB::CMD_YAW,   0.0);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ApproachAndBump::onRunning() {
  using clk = std::chrono::steady_clock;
  double dist{999.0}, bump_px{60.0}, spd{0.4}, rev_sec{1.5};
  bool ball_dropped{false};
  int count{0};
  std::string target{""};

  getInput(BB::FLARE_DIST,     dist);
  getInput(BB::BALL_DROPPED,   ball_dropped);
  getInput("bump_dist_px",     bump_px);
  getInput("surge_speed",      spd);
  getInput("reverse_sec",      rev_sec);
  getInput(BB::CURRENT_TARGET, target);
  getInput(BB::BUMPED_COUNT,   count);

  if (phase_ == Phase::APPROACH) {
    if (dist <= bump_px || ball_dropped) {
      // ── Contact registered ──────────────────────────────────────────
      phase_ = Phase::BUMPING;
      phase_start_ = clk::now();
      setOutput(BB::CMD_SURGE, 0.0);
      return BT::NodeStatus::RUNNING;
    }
    // small proportional on yaw to keep aligned while approaching
    double yaw_err{0.0};
    getInput(BB::FLARE_YAW_ERR, yaw_err);
    double kp{0.004};
    getInput("yaw_kp", kp);
    setOutput(BB::CMD_YAW,   clamp(yaw_err * kp, -0.3, 0.3));
    setOutput(BB::CMD_SURGE, spd);
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::BUMPING) {
    // Short dwell: mark ball as knocked; then reverse
    auto elapsed = clk::now() - phase_start_;
    if (elapsed >= 300ms) {
      setOutput(BB::BALL_DROPPED, true);
      setOutput(BB::BUMPED_COUNT, count + 1);
      phase_ = Phase::REVERSING;
      phase_start_ = clk::now();
      setOutput(BB::CMD_SURGE, -spd);  // back off
    }
    return BT::NodeStatus::RUNNING;
  }

  if (phase_ == Phase::REVERSING) {
    auto elapsed = clk::now() - phase_start_;
    double rev_dur = rev_sec;
    if (elapsed >= std::chrono::duration<double>(rev_dur)) {
      setOutput(BB::CMD_SURGE, 0.0);
      setOutput(BB::BALL_DROPPED, false);  // reset for next flare
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  return BT::NodeStatus::FAILURE;
}

void ApproachAndBump::onHalted() {
  setOutput(BB::CMD_SURGE, 0.0);
  setOutput(BB::CMD_YAW,   0.0);
}

// ─────────────────────────────────────────────────────────────────────────────
//  CheckOrderCompliance
// ─────────────────────────────────────────────────────────────────────────────
BT::NodeStatus CheckOrderCompliance::tick() {
  int count{0};
  bool in_order{false};
  getInput(BB::BUMPED_COUNT, count);
  // IN_ORDER flag is set incrementally by the executor; here we just freeze it.
  // If all 3 bumped, report final status.
  if (count >= 3) {
    // Read current in-order state (set by executor node)
    // We do NOT compute it here — the executor tracks per-bump ordering.
    setOutput(BB::IN_ORDER, in_order);
    setOutput(BB::MISSION_STATUS, std::string("ALL_FLARES_BUMPED"));
  }
  return BT::NodeStatus::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Factory registration
// ─────────────────────────────────────────────────────────────────────────────
void registerTask4Nodes(BT::BehaviorTreeFactory& factory) {
  factory.registerNodeType<IsAtDepth>           ("IsAtDepth");
  factory.registerNodeType<IsTargetFlareVisible>("IsTargetFlareVisible");
  factory.registerNodeType<AllFlaresBumped>     ("AllFlaresBumped");
  factory.registerNodeType<DiveToDepth>         ("DiveToDepth");
  factory.registerNodeType<SetNextTarget>       ("SetNextTarget");
  factory.registerNodeType<SearchForFlare>      ("SearchForFlare");
  factory.registerNodeType<AlignWithFlare>      ("AlignWithFlare");
  factory.registerNodeType<ApproachAndBump>     ("ApproachAndBump");
  factory.registerNodeType<CheckOrderCompliance>("CheckOrderCompliance");
}
