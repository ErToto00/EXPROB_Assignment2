#include <chrono>
#include <string>
#include <cstdint>
#include <unordered_set>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"

#include "rclcpp/rclcpp.hpp"

#include "treasure_hunt_planning_interfaces/msg/detected_marker.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using namespace std::chrono_literals;
using DetectedMarker = treasure_hunt_planning_interfaces::msg::DetectedMarker;
using GetClue = treasure_hunt_interfaces::srv::GetClue;

class ReadClueAction : public plansys2::ActionExecutorClient
{
  public:
    ReadClueAction()
    : plansys2::ActionExecutorClient("read_clue", 500ms)
    {
      service_response_received_ = false;
      service_request_sent_ = false;
      valid_service_response_ = false;
      location_from_service_ = "";
      location_description_ = "";
      key_location_ = "";
      treasure_location_ = "";
      key_here_ = false;
      treasure_here_ = false;

      detected_marker_ = false;
      marker_id_ = -1;
      location_from_topic_ = "";
      detected_marker_subscription_ = this->create_subscription<DetectedMarker>(
                "/detected_marker",10,std::bind(&ReadClueAction::detected_marker_callback,this,std::placeholders::_1));
      get_clue_client_ = this->create_client<GetClue>("get_clue");
    }

    void on_configure()
    {
      problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    }

  private:
    void do_work() override
    {
      if (detected_marker_) {
        detected_marker_ = false;

        if (possible_location_names_.find(location_from_topic_) != possible_location_names_.end()) {
          //position received is valid (if not keep on listening from topic)

          if (problem_expert_->existPredicate(
              plansys2::Predicate("(robot_at rosbot " + location_from_topic_ + ")"))) {
            // position received is same as current (retreived from pddl problem file)
            
            get_clue_request();// getting clue
          }
          else {
            finish(false,0.0,"Positioned received from topic is different from the current one.");
          }
        }
      }

      if(service_request_sent_ && service_response_received_) {
        service_request_sent_ = false;
        service_response_received_ = false;
        if(!valid_service_response_ || location_from_topic_ != location_from_service_) {
          // non valid response from service, or location from service is different from current location
          finish(false,0.0,"Positioned received from service is invalid or different from the current one.");
        }
        else {
          // updating pddl problem file with information retrieved from the service
          // assumption: all location names received are lower case
          
          // adding target locations
          for(const auto& clue_location : clue_locations_)
          {
            if(possible_location_names_.find(clue_location) != possible_location_names_.end()){
              std::string predicate_string = "(target " + clue_location + ")";
              safe_add_predicate(predicate_string);
            }
          }

          // adding key location if any
          if (key_here_) {
            // current location has the key
            std::string predicate_string = "(key_at " + location_from_topic_ + ")";
            safe_add_predicate(predicate_string);
          }
          else if (possible_location_names_.find(key_location_) != possible_location_names_.end()){
            std::string predicate_string = "(key_at " + key_location_ + ")";
            safe_add_predicate(predicate_string);
            predicate_string = "(target " + key_location_ + ")";
            safe_add_predicate(predicate_string);
          }

          // adding treasure location if any
          if (treasure_here_) {
            // current location has the key
            std::string predicate_string = "(treasure_at " + location_from_topic_ + ")";
            safe_add_predicate(predicate_string);
          }
          else if (possible_location_names_.find(treasure_location_) != possible_location_names_.end()){
            std::string predicate_string = "(treasure_at " + treasure_location_ + ")";
            safe_add_predicate(predicate_string);
            predicate_string = "(target " + treasure_location_ + ")";
            safe_add_predicate(predicate_string);
          }

          finish(true,1.0,"Pddl problem has been updated.");
        }
      }
      //finish(true, 1.0, "read_clue completed");
    }

    // markerCallback definition
    void detected_marker_callback(const DetectedMarker::SharedPtr msg)
    {
      marker_id_ = msg->id;
      location_from_topic_ = msg->location;
      detected_marker_ = true;
    }

    void get_clue_request()
    {
      if (!get_clue_client_->wait_for_service(std::chrono::seconds(1))) {
        RCLCPP_WARN(this->get_logger(), "Waiting for get-clue service...");
        return;
      }

      auto request = std::make_shared<GetClue::Request>();
      request->marker_id = marker_id_;

      get_clue_client_->async_send_request(
        request,[this](rclcpp::Client<GetClue>::SharedFuture future) {
          auto response = future.get();
          valid_service_response_ = response->valid;
          if (response->valid) {
            RCLCPP_INFO(
              this->get_logger(), "Get-clue succeeded; location visited: %s.",
              response->location.c_str());
            location_from_service_ = response->location;
            location_description_ = response->description;
            key_location_ = response->key_location;
            treasure_location_ = response->treasure_location;
            key_here_ = response->key_here;
            treasure_here_ = response->treasure_here;
            int i = 0;
            for(const auto& clue_location : response->clue_locations)
            {
              clue_locations_[i] = clue_location;
              i++;
              if(i == 4)
                break;
            }
          } 
          else {
            RCLCPP_WARN(this->get_logger(), "Get-clue service did not receive a valid ID.");
          }
          service_response_received_ = true;
        }
      );
      service_request_sent_ = true;
    }

    // method to add predicates to pddl problem
    void safe_add_predicate(std::string predicate_string){
      if (problem_expert_->addPredicate(plansys2::Predicate(predicate_string))) {
        RCLCPP_INFO(this->get_logger(), "Predicate added successfully");
      } 
      else {
        RCLCPP_ERROR(this->get_logger(), "Failed to add predicate");
      }
    }

    std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
    rclcpp::Subscription<DetectedMarker>::SharedPtr detected_marker_subscription_;
    rclcpp::Client<GetClue>::SharedPtr get_clue_client_;

    bool service_response_received_;
    bool service_request_sent_;
    bool valid_service_response_;
    std::string location_from_service_;
    std::string location_description_;
    std::string clue_locations_[4] = {"","","",""}; // assumes there are at maximum 4 locations in the map (excluding 'start')
    std::string key_location_;
    std::string treasure_location_;
    bool key_here_;
    bool treasure_here_;

    bool detected_marker_;
    std::int32_t marker_id_;
    std::string location_from_topic_;
    const std::unordered_set <std::string> possible_location_names_ = {"a", "b", "c", "d"};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReadClueAction>();

  node->on_configure();
  node->set_parameter(rclcpp::Parameter("action_name", "read_clue"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
