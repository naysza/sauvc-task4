// ─────────────────────────────────────────────────────────────────────────────
//  sauvc_task4_sim  ·  bt_executor_main.cpp
//
//  ROS 2 Humble node:
//    • subscribes to /mock/* sensor topics
//    • copies data into the shared BT Blackboard
//    • ticks the BT at a configurable rate
//    • publishes /mission/cmd_vel and /mission/status
//    • tracks per-bump order compliance and writes IN_ORDER flag
// ─────────────────────────────────────────────────────────────────────────────

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>

#include "sauvc_task4_sim/bt_nodes.hpp"

#include <string>
#include <vector>
#include <memory>
#include <sstream>

using namespace std::chrono_literals;

// ─────────────────────────────────────────────────────────────────────────────
class Task4Executor : public rclcpp::Node {
public:
  explicit Task4Executor(const std::string& bt_xml_path, double tick_hz)
  : Node("sauvc_task4_executor"),
    bt_xml_path_(bt_xml_path),
    tick_period_ms_(static_cast<int>(1000.0 / tick_hz))
  {
    // ── Blackboard ────────────────────────────────────────────────────────
    blackboard_ = BT::Blackboard::create();

    // Sensor defaults
    blackboard_->set(BB::DEPTH,         0.0);
    blackboard_->set(BB::FLARE_VISIBLE, false);
    blackboard_->set(BB::FLARE_COLOR,   std::string(""));
    blackboard_->set(BB::FLARE_YAW_ERR, 0.0);
    blackboard_->set(BB::FLARE_DIST,    999.0);
    blackboard_->set(BB::BALL_DROPPED,  false);
    blackboard_->set(BB::ORDER,         std::string(""));

    // State defaults
    blackboard_->set(BB::CMD_HEAVE,       0.0);
    blackboard_->set(BB::CMD_SURGE,       0.0);
    blackboard_->set(BB::CMD_SWAY,        0.0);
    blackboard_->set(BB::CMD_YAW,         0.0);
    blackboard_->set(BB::BUMPED_COUNT,    0);
    blackboard_->set(BB::CURRENT_TARGET,  std::string(""));
    blackboard_->set(BB::IN_ORDER,        true);
    blackboard_->set(BB::MISSION_STATUS,  std::string("RUNNING"));

    // ── BT factory ────────────────────────────────────────────────────────
    registerTask4Nodes(factory_);
    tree_ = factory_.createTreeFromFile(bt_xml_path_, blackboard_);
    logger_ = std::make_shared<BT::StdCoutLogger>(tree_);

    // ── Publishers ────────────────────────────────────────────────────────
    pub_cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>(
      "/mission/cmd_vel", 10);
    pub_status_  = create_publisher<std_msgs::msg::String>(
      "/mission/status", 10);

    // ── Subscribers ───────────────────────────────────────────────────────
    sub_depth_ = create_subscription<std_msgs::msg::Float64>(
      "/mock/depth", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        blackboard_->set(BB::DEPTH, msg->data);
      });

    sub_flare_visible_ = create_subscription<std_msgs::msg::Bool>(
      "/mock/flare_visible", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        blackboard_->set(BB::FLARE_VISIBLE, msg->data);
      });

    sub_flare_color_ = create_subscription<std_msgs::msg::String>(
      "/mock/flare_color", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        blackboard_->set(BB::FLARE_COLOR, msg->data);
      });

    sub_flare_yaw_ = create_subscription<std_msgs::msg::Float64>(
      "/mock/flare_yaw_error", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        blackboard_->set(BB::FLARE_YAW_ERR, msg->data);
      });

    sub_flare_dist_ = create_subscription<std_msgs::msg::Float64>(
      "/mock/flare_dist", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        blackboard_->set(BB::FLARE_DIST, msg->data);
      });

    sub_ball_dropped_ = create_subscription<std_msgs::msg::Bool>(
      "/mock/ball_dropped", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        blackboard_->set(BB::BALL_DROPPED, msg->data);
      });

    // Communication order topic — team communicates R-B-Y style string
    sub_order_ = create_subscription<std_msgs::msg::String>(
      "/comms/flare_order", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "[COMMS] Received order: %s", msg->data.c_str());
        blackboard_->set(BB::ORDER, msg->data);
        order_received_ = msg->data;
      });

    // ── Timer (BT tick) ───────────────────────────────────────────────────
    timer_ = create_wall_timer(
      std::chrono::milliseconds(tick_period_ms_),
      std::bind(&Task4Executor::tickBT, this));

    RCLCPP_INFO(get_logger(), "Task4Executor ready. BT: %s  tick: %d ms",
      bt_xml_path_.c_str(), tick_period_ms_);
  }

private:
  // ── Track per-bump order compliance ────────────────────────────────────────
  void updateOrderCompliance() {
    // Compare bumped_count-th bump to order string
    int count = 0;
    blackboard_->get(BB::BUMPED_COUNT, count);
    if (count <= prev_bumped_count_) return;  // no new bump

    // A new bump just occurred
    std::string current_target{""};
    blackboard_->get(BB::CURRENT_TARGET, current_target);

    if (order_received_.empty()) {
      // No order communicated — can't be in-order for bonus
      blackboard_->set(BB::IN_ORDER, false);
    } else {
      auto tokens = splitOrder(order_received_);
      int idx = count - 1;  // 0-based index of this bump
      bool ok = (idx < static_cast<int>(tokens.size()) &&
                 tokens[idx] == current_target);
      if (!ok) {
        blackboard_->set(BB::IN_ORDER, false);
        RCLCPP_WARN(get_logger(), "[ORDER] Out-of-order bump: expected %s got %s",
          (idx < (int)tokens.size() ? tokens[idx].c_str() : "?"),
          current_target.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "[ORDER] Bump %d OK (%s)", count,
          current_target.c_str());
      }
    }
    prev_bumped_count_ = count;
  }

  static std::vector<std::string> splitOrder(const std::string& order) {
    std::vector<std::string> tokens;
    std::stringstream ss(order);
    std::string tok;
    while (std::getline(ss, tok, '-')) {
      if (!tok.empty()) tokens.push_back(tok);
    }
    return tokens;
  }

  // ── BT tick callback ───────────────────────────────────────────────────────
  void tickBT() {
    // Update order compliance before each tick
    updateOrderCompliance();

    auto status = tree_.tickOnce();

    // ── Publish cmd_vel ────────────────────────────────────────────────────
    geometry_msgs::msg::Twist twist;
    double surge{0}, sway{0}, heave{0}, yaw{0};
    blackboard_->get(BB::CMD_SURGE, surge);
    blackboard_->get(BB::CMD_SWAY,  sway);
    blackboard_->get(BB::CMD_HEAVE, heave);
    blackboard_->get(BB::CMD_YAW,   yaw);
    twist.linear.x  = surge;
    twist.linear.y  = sway;
    twist.linear.z  = heave;
    twist.angular.z = yaw;
    pub_cmd_vel_->publish(twist);

    // ── Publish mission status ─────────────────────────────────────────────
    std::string mission_status{};
    blackboard_->get(BB::MISSION_STATUS, mission_status);

    if (status == BT::NodeStatus::SUCCESS) {
      bool in_order{true};
      blackboard_->get(BB::IN_ORDER, in_order);
      int count{0};
      blackboard_->get(BB::BUMPED_COUNT, count);
      mission_status = (in_order && count >= 3)
        ? "SUCCESS_ORDERED"
        : "SUCCESS_UNORDERED";
      blackboard_->set(BB::MISSION_STATUS, mission_status);
      RCLCPP_INFO(get_logger(), "[MISSION] %s", mission_status.c_str());
      timer_->cancel();
    } else if (status == BT::NodeStatus::FAILURE) {
      mission_status = "ABORT";
      blackboard_->set(BB::MISSION_STATUS, mission_status);
      RCLCPP_ERROR(get_logger(), "[MISSION] ABORT");
      timer_->cancel();
    }

    std_msgs::msg::String s;
    s.data = mission_status;
    pub_status_->publish(s);
  }

  // ── Members ────────────────────────────────────────────────────────────────
  std::string  bt_xml_path_;
  int          tick_period_ms_;

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr     blackboard_;
  BT::Tree                tree_;
  std::shared_ptr<BT::StdCoutLogger> logger_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr     pub_status_;

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_depth_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr    sub_flare_visible_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr  sub_flare_color_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_flare_yaw_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_flare_dist_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr    sub_ball_dropped_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr  sub_order_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::string order_received_{""};
  int         prev_bumped_count_{0};
};

// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("_param_loader");
  node->declare_parameter("bt_xml_path", std::string(""));
  node->declare_parameter("tick_rate_hz", 10.0);

  std::string bt_path = node->get_parameter("bt_xml_path").as_string();
  double      tick_hz = node->get_parameter("tick_rate_hz").as_double();

  if (bt_path.empty()) {
    RCLCPP_FATAL(node->get_logger(), "bt_xml_path parameter not set!");
    return 1;
  }

  auto executor_node = std::make_shared<Task4Executor>(bt_path, tick_hz);
  rclcpp::spin(executor_node);
  rclcpp::shutdown();
  return 0;
}
