#include <chrono>
#include <string>
#include <iostream>
#include <cstdint>
#include <unordered_set>
#include <algorithm>
#include <cctype>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"

#include "rclcpp/rclcpp.hpp"

#include "treasure_hunt_planning_interfaces/msg/detected_marker.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using namespace std::chrono_literals;
using DetectedMarker = treasure_hunt_planning_interfaces::msg::DetectedMarker;
using GetClue = treasure_hunt_interfaces::srv::GetClue;
using SteadyClock = std::chrono::steady_clock; // time counter (clock)

constexpr auto kMarkerTimeout = 10s;
constexpr auto kServiceResponseTimeout = 5s;

class ReadClueAction : public plansys2::ActionExecutorClient
{
  public:
    ReadClueAction()
    : plansys2::ActionExecutorClient("read_clue", 500ms)
    {
    }

    // function to initialize action parameters
    plansys2::CallbackReturnT on_configure(
      const rclcpp_lifecycle::State & state) override
    {
      const auto result = plansys2::ActionExecutorClient::on_configure(state);
      if (result != plansys2::CallbackReturnT::SUCCESS) {
        return result;
      }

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
      action_started_ = false;
      action_finished_ = false;
      marker_timeout_active_ = false;
      service_deadline_ = SteadyClock::time_point{};
      marker_deadline_ = SteadyClock::time_point{};
      detected_marker_subscription_ = this->create_subscription<DetectedMarker>(
        "/detected_marker",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        // topic delivery policy is QoS: this way a late subscriber can still receive the last message published on the topic, since it gets retained
        std::bind(&ReadClueAction::detected_marker_callback, this, std::placeholders::_1));
      get_clue_client_ = this->create_client<GetClue>("get_clue");
      problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());

      return plansys2::CallbackReturnT::SUCCESS;
    }

    // function automatically executed when do_work stops cycling
    plansys2::CallbackReturnT on_deactivate(
      const rclcpp_lifecycle::State & state) override
    {
      (void)state;

      // resetting variables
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
      action_started_ = false;
      action_finished_ = false;
      marker_timeout_active_ = false;

      return plansys2::ActionExecutorClient::on_deactivate(state);
    }

  private:

    // function representing the execution of the action read-clue (keeps cycling until a finish() call)
    void do_work() override
    {

      const auto & args = get_arguments();
      if (args.size() < 2) {
        // not enough parameters passed to the pddl action read_clue -> abort

        action_started_ = false;
        action_finished_ = false;
        marker_timeout_active_ = false;
        service_request_sent_ = false;
        service_response_received_ = false;
        return;
      }

      if (!action_started_ || expected_location_ != args[1]) {
        // action not started yet (first cycle) or the current expected location has changed (robot moved)

        action_started_ = true;
        action_finished_ = false;
        expected_location_ = args[1];
        marker_deadline_ = SteadyClock::now() + kMarkerTimeout; // topic timeout (if it expires -> abort)
        marker_timeout_active_ = true;
        service_request_sent_ = false;
        service_response_received_ = false;
      }

      if (action_finished_) {
        // avoiding executing code after a finish() call

        return;
      }

      if (detected_marker_) {
        // message from topic read

        detected_marker_ = false;

        if (location_from_topic_ == expected_location_) {
          // location returned from topic and location in pddl action are the same (if not ignore topic message)

          marker_timeout_active_ = false; // stopping topic timeout
          if (!problem_expert_->existPredicate(
              plansys2::Predicate("(robot_at rosbot " + expected_location_ + ")"))) {
                // location in pddl action is different from location shown in pddl plan

            finish_action(
              false, 0.0, "Detected marker location does not match the robot's current location.");
            return;
          }

          if (!get_clue_request()) {
            finish_action(false, 0.0, "The get-clue service is not available.");
            return;
          }
        }
      }

      const auto now = SteadyClock::now(); // current time from clock
      if (marker_timeout_active_ && now >= marker_deadline_) {
        finish_action(false, 0.0, "Timed out waiting for a marker at the action location.");
        return;
      }

      if (service_request_sent_ && service_response_received_) {
        // response from service is ready

        service_request_sent_ = false;
        service_response_received_ = false;
        if (service_response_received_at_ >= service_deadline_) {
          finish_action(false, 0.0, "Timed out waiting for the get-clue service response.");
          return;
        }

        normalize_clues(); // converting all uppercase letters of the strings received from the service to lowercase
        if (!valid_service_response_ || location_from_service_ != expected_location_) {
          finish_action(
            false, 0.0, "The get-clue response is invalid or does not match the action location.");
          return;
        }
        else {
          // updating pddl problem file with information retrieved from the service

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
            // current location does not have the key

            std::string predicate_string = "(key_at " + key_location_ + ")";
            safe_add_predicate(predicate_string);
            predicate_string = "(target " + key_location_ + ")";
            safe_add_predicate(predicate_string);
          }

          // adding treasure location if any
          if (treasure_here_) {
            // current location has the treasure

            std::string predicate_string = "(treasure_at " + location_from_topic_ + ")";
            safe_add_predicate(predicate_string);
          }
          else if (possible_location_names_.find(treasure_location_) != possible_location_names_.end()){
            // current location does not have the treasure

            std::string predicate_string = "(treasure_at " + treasure_location_ + ")";
            safe_add_predicate(predicate_string);
            predicate_string = "(target " + treasure_location_ + ")";
            safe_add_predicate(predicate_string);
          }

          finish_action(true, 1.0, "Pddl problem has been updated.");
        }
      }
      else if (service_request_sent_ && now >= service_deadline_) {
        finish_action(false, 0.0, "Timed out waiting for the get-clue service response.");
      }
    }

    // markerCallback definition
    void detected_marker_callback(const DetectedMarker::SharedPtr msg) {
      marker_id_ = msg->id;
      location_from_topic_ = msg->location;
      detected_marker_ = true;
    }

    // service request
    bool get_clue_request()
    {
      // non-blocking service readiness check
      if (!get_clue_client_->service_is_ready()) {
        RCLCPP_WARN(this->get_logger(), "Get-clue service is unavailable.");
        return false;
      }

      auto request = std::make_shared<GetClue::Request>();
      request->marker_id = marker_id_;

      service_request_sent_ = true;
      service_response_received_ = false;
      service_deadline_ = SteadyClock::now() + kServiceResponseTimeout; // service response timeout (if it expires -> abort)
      get_clue_client_->async_send_request(
        request, [this](rclcpp::Client<GetClue>::SharedFuture future) {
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
          service_response_received_at_ = SteadyClock::now(); // current time from clock
          service_response_received_ = true;
        }
      );
      return true;
    }

    // function to terminate pddl action
    void finish_action(bool success, float completion, const std::string & status)
    {
      action_finished_ = true;
      marker_timeout_active_ = false;
      service_request_sent_ = false;
      service_response_received_ = false;
      finish(success, completion, status);
    }

    // function to add predicates to the pddl problem safely
    void safe_add_predicate(std::string predicate_string) {
      if (problem_expert_->addPredicate(plansys2::Predicate(predicate_string))) {
        RCLCPP_INFO(this->get_logger(), "Predicate added successfully");
      }
      else {
        RCLCPP_ERROR(this->get_logger(), "Failed to add predicate");
      }
    }

    // function to normalize data received from service
    void normalize_clues() {
      // converting all characters of the strings to lowercase

      std::transform(location_from_service_.begin(), location_from_service_.end(),
                    location_from_service_.begin(),
                    [](unsigned char c) { return std::tolower(c); });
      std::transform(key_location_.begin(), key_location_.end(), key_location_.begin(),
                    [](unsigned char c) { return std::tolower(c); });
      std::transform(treasure_location_.begin(), treasure_location_.end(), treasure_location_.begin(),
                    [](unsigned char c) { return std::tolower(c); });
      for(auto& clue_location : clue_locations_)
      {
        std::transform(clue_location.begin(), clue_location.end(), clue_location.begin(),
                      [](unsigned char c) { return std::tolower(c); });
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
    bool action_started_{false};
    bool action_finished_{false};
    bool marker_timeout_active_{false};
    std::string expected_location_;
    SteadyClock::time_point marker_deadline_{}; // variable to store instant of topic deadline (allows to point at an instant in time)
    SteadyClock::time_point service_deadline_{}; // variable to store instant of service deadline (allows to point at an instant in time)
    SteadyClock::time_point service_response_received_at_{}; // variable to store instant of service response (allows to point at an instant in time)
    const std::unordered_set <std::string> possible_location_names_ = {"a", "b", "c", "d"};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReadClueAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "read_clue"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
