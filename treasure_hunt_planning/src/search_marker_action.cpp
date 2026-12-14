#include <chrono>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class SearchMarkerAction : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerAction()
  : plansys2::ActionExecutorClient("search_marker", 500ms)
  {
  }

private:
  void do_work() override
  {
    finish(true, 1.0, "search_marker completed");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SearchMarkerAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "search_marker"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
