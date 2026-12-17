#include <chrono>
#include <map>
#include <string>
#include <memory>
#include "lifecycle_msgs/msg/transition.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "yaml-cpp/yaml.h"

using namespace std::chrono_literals;

// nomi più corti, solo per scrivere meno
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

// un punto della mappa: x e y in metri
struct Point
{
  double x;
  double y;
};

class MoveToAction : public plansys2::ActionExecutorClient
{
public:
  MoveToAction()
  : plansys2::ActionExecutorClient("move_to", 500ms)  // do_work() viene chiamata ogni 500 ms
  {
    // 1) Leggo locations.yaml e riempio la mappa nome -> punto
    std::string path =
      ament_index_cpp::get_package_share_directory("treasure_hunt") + "/config/locations.yaml";
    YAML::Node file = YAML::LoadFile(path);
    for (auto it = file.begin(); it != file.end(); ++it) {
      std::string name = it->first.as<std::string>();   // "a", "b", "c"...
      double x = it->second["x"].as<double>();
      double y = it->second["y"].as<double>();
      locations_[name] = {x, y};
    }

    // 2) Mi preparo a parlare con Nav2
    nav2_node_ = rclcpp::Node::make_shared("move_to_nav2_client");
    nav2_client_ = rclcpp_action::create_client<NavigateToPose>(nav2_node_, "navigate_to_pose");
  }

private:

  std::map<std::string, Point> locations_;   // nome -> coordinate
  bool goal_sent_ = false;                   // ho già mandato il goal?
  bool nav_done_ = false;                    // Nav2 ha finito?
  bool nav_ok_ = false;                      // ...e con successo?

  void do_work() override
  {
    // args = {robot, from, to}: la destinazione è l'elemento numero 2
    auto args = get_arguments();
    if (args.size() < 3) {
      finish(false, 0.0, "move_to: not enough arguments");
      return;
    }
    std::string target = args[2];

    // se il nome non è in locations.yaml, l'azione fallisce subito
    if (locations_.count(target) == 0) {
      finish(false, 0.0, "Unknown location: " + target);
      return;
    }

    // Mando il goal a Nav2 solo la prima volta (poi do_work viene richiamata ogni 500 ms)
    if (!goal_sent_) {
      if (!nav2_client_->wait_for_action_server(1s)) {
        return;  // Nav2 non è pronto: riprovo al prossimo giro
      }

      NavigateToPose::Goal goal;
      goal.pose.header.frame_id = "map";
      goal.pose.pose.position.x = locations_[target].x;
      goal.pose.pose.position.y = locations_[target].y;
      goal.pose.pose.orientation.w = 1.0;   // yaw 0

      rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;

      // Nav2 ha rifiutato il goal -> segno "finito, fallito"
      options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
          if (!handle) {
            nav_done_ = true;
            nav_ok_ = false;
          }
        };

      // Nav2 ha finito -> segno "finito" e se è andata bene o no
      options.result_callback = [this](const GoalHandle::WrappedResult & result) {
          nav_done_ = true;
          nav_ok_ = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
        };

      nav_done_ = false;
      nav_ok_ = false;
      nav2_client_->async_send_goal(goal, options);
      goal_sent_ = true;
    }

    // lascio girare il nodo del client, così le due callback sopra possono scattare
    rclcpp::spin_some(nav2_node_);

    // Controllo se Nav2 ha finito
    if (nav_done_) {
      goal_sent_ = false;   // la prossima azione potrà mandare un nuovo goal
      if (nav_ok_) {
        finish(true, 1.0, "move_to completed");
      } else {
        finish(false, 0.0, "Navigation to " + target + " failed");
      }
    } else {
      send_feedback(0.0, "Moving to " + target);
    }
  }

  rclcpp::Node::SharedPtr nav2_node_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveToAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "move_to"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}









// prof--------------------
/*
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include <memory>
#include <chrono>
#include <string>
#include <algorithm>
#include <cmath>

using namespace std::chrono_literals;

class MoveAction : public plansys2::ActionExecutorClient
{
public:
  MoveAction()
  : plansys2::ActionExecutorClient("move", 500ms), goal_sent_(false), progress_(0.0)
  {
    odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&MoveAction::odom_callback, this, std::placeholders::_1)
    );

    nav2_node_ = rclcpp::Node::make_shared("move_action_nav2_client");
    nav2_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      nav2_node_, "navigate_to_pose"
    );
  }

private:
  void do_work() override
  {
    auto args = get_arguments();
    if (args.size() < 3) {
      RCLCPP_ERROR(get_logger(), "Not enough arguments for move action");
      finish(false, 0.0, "Insufficient arguments");
      return;
    }

    std::string wp_to_navigate = args[2];

    double goal_x, goal_y;
    if (wp_to_navigate == "bathroom") {
      goal_x = -5.0;
      goal_y = 2.0;
    } else if (wp_to_navigate == "bedroom") {
      goal_x = 4.0;
      goal_y = -3.0;
    } else {
      RCLCPP_ERROR(get_logger(), "Unknown waypoint: %s", wp_to_navigate.c_str());
      finish(false, 0.0, "Unknown waypoint");
      return;
    }

    if (!goal_sent_) {
      if (!nav2_client_->wait_for_action_server(1s)) {
        RCLCPP_WARN(get_logger(), "NavigateToPose server not ready");
        return;
      }

      geometry_msgs::msg::PoseStamped goal_pose;
      goal_pose.header.frame_id = "map";
      goal_pose.pose.position.x = goal_x;
      goal_pose.pose.position.y = goal_y;
      goal_pose.pose.orientation.w = 1.0;

      auto goal_msg = nav2_msgs::action::NavigateToPose::Goal();
      goal_msg.pose = goal_pose;

      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions send_goal_options;
      send_goal_options.result_callback =
        [this, wp_to_navigate](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result)
        {
          if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_ERROR(get_logger(), "Navigation failed: %s", wp_to_navigate.c_str());
            finish(true, 1.0, "Move failed");
          }
        };

      nav2_client_->async_send_goal(goal_msg, send_goal_options);
      goal_sent_ = true;

      start_x_ = current_x_;
      start_y_ = current_y_;
    }

    double total_dist = std::hypot(goal_x - start_x_, goal_y - start_y_);
    double rem_dist   = std::hypot(goal_x - current_x_, goal_y - current_y_);
    progress_ = total_dist > 0.0 ? 1.0 - std::min(rem_dist / total_dist, 1.0) : 1.0;

    send_feedback(progress_, "Moving to " + wp_to_navigate);

    if (rem_dist < 0.6) {
      goal_sent_= false;
      progress_ = 1.0;
      send_feedback(progress_, "Moving to " + wp_to_navigate);
      RCLCPP_INFO(get_logger(), "Reached waypoint: %s", wp_to_navigate.c_str());
      finish(true, 1.0, "Move completed");
    }

    rclcpp::spin_some(nav2_node_);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
  }

  float progress_;
  bool goal_sent_;
  double start_x_ = 0.0, start_y_ = 0.0;
  double current_x_ = 0.0, current_y_ = 0.0;

  rclcpp::Node::SharedPtr nav2_node_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav2_client_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "move"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
} */