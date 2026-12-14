#include <chrono>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class PickKeyAction : public plansys2::ActionExecutorClient
{
public:
  PickKeyAction()
  : plansys2::ActionExecutorClient("pick_key", 500ms)
  {
  }

private:
  void do_work() override
  {
    finish(true, 1.0, "pick_key completed");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PickKeyAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "pick_key"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
