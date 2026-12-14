#include <chrono>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class MoveToAction : public plansys2::ActionExecutorClient
{
public:
  MoveToAction()
  : plansys2::ActionExecutorClient("move_to", 500ms)
  {
  }

private:
  void do_work() override
  {
    finish(true, 1.0, "move_to completed");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveToAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "move_to"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
