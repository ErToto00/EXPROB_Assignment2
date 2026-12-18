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