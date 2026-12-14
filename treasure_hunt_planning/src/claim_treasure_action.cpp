#include <chrono>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class ClaimTreasureAction : public plansys2::ActionExecutorClient
{
public:
  ClaimTreasureAction()
  : plansys2::ActionExecutorClient("claim_treasure", 500ms)
  {
  }

private:
  void do_work() override
  {
    finish(true, 1.0, "claim_treasure completed");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ClaimTreasureAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "claim_treasure"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
