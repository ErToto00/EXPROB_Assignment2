#include <chrono>
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "treasure_hunt_planning_interfaces/msg/detected_marker.hpp"
#include "treasure_hunt_planning_interfaces/msg/marker.hpp"
#include "treasure_hunt_planning_interfaces/msg/marker_array.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using DetectedMarker = treasure_hunt_planning_interfaces::msg::DetectedMarker;
using Marker = treasure_hunt_planning_interfaces::msg::Marker;
using MarkerArray = treasure_hunt_planning_interfaces::msg::MarkerArray;

class SearchMarkerAction : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerAction()
  : plansys2::ActionExecutorClient("search_marker", 100ms)
  {
    angular_speed_ = declare_parameter<double>("angular_speed", 0.3);
    max_rotation_ = declare_parameter<double>("max_rotation", 7.0);
    k_omega_ = declare_parameter<double>("k_omega", 0.002);
    u_tolerance_ = declare_parameter<double>("u_tolerance", 20.0);
    min_side_px_ = declare_parameter<double>("min_side_px", 10.0);
    timeout_ = declare_parameter<double>("timeout", 180.0);

    auto marker_array_topic = declare_parameter<std::string>("marker_array_topic", "/marker_array");
    auto odom_topic = declare_parameter<std::string>("odom_topic", "/odometry/filtered");
    auto camera_info_topic = declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");

    marker_sub_ = create_subscription<MarkerArray>(marker_array_topic, 10, std::bind(&SearchMarkerAction::marker_callback, this, _1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS(), std::bind(&SearchMarkerAction::odom_callback, this, _1));
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(camera_info_topic, rclcpp::SensorDataQoS(), std::bind(&SearchMarkerAction::camera_info_callback, this, _1));

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    detected_marker_pub_ = create_publisher<DetectedMarker>("/detected_marker", rclcpp::QoS(1).transient_local());
  }

private:
  enum class State { SEARCHING, CENTERING };

  // forget the previous run
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    state_ = State::SEARCHING;
    marker_id_ = -1;
    turned_angle_ = 0.0;
    odom_received_ = false;
    new_frame_ = false;

    cmd_vel_pub_->on_activate();
    detected_marker_pub_->on_activate();
    return plansys2::ActionExecutorClient::on_activate(state);
  }

  // called by finish() : stop rotating
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    rotate(0.0);
    return plansys2::ActionExecutorClient::on_deactivate(state);
  }

  void do_work() override
  {
    if ((now() - get_start_time()).seconds() > timeout_) {
      finish(false, 0.0, "search_marker: timeout");
      return;
    }
    if (!odom_received_ || !camera_info_received_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for odometry and camera info");
      return;
    }

    update_turned_angle();

    switch (state_) {
      case State::SEARCHING: search(); break;
      case State::CENTERING: center(); break;
    }
  }

  // turn in place until a marker is in view
  void search()
  {
    const Marker * marker = new_frame_ ? biggest_marker() : nullptr;
    new_frame_ = false;

    if (marker != nullptr) {
      marker_id_ = marker->id;
      state_ = State::CENTERING;
      RCLCPP_INFO(get_logger(), "Marker %d in view, centering", marker_id_);
      return;
    }
    if (std::abs(turned_angle_) > max_rotation_) {
      finish(false, 0.0, "search_marker: full turn, no marker found");
      return;
    }
    rotate(angular_speed_);
    // send_feedback(std::min(1.0, std::abs(turned_angle_) / max_rotation_), "Searching");
  }

  // turn until the marker is in the middle of the image
  void center()
  {
    if (!new_frame_) {
      return;
    }
    new_frame_ = false;

    const Marker * marker = marker_with_id(marker_id_);
    if (marker == nullptr) {
      state_ = State::SEARCHING;
      return;
    }

    double error = marker->u - cx_;
    if (std::abs(error) < u_tolerance_) {
      DetectedMarker msg;
      msg.location = get_arguments()[1];  // search_marker ?r ?l
      msg.id = marker_id_;
      detected_marker_pub_->publish(msg);
      RCLCPP_INFO(get_logger(), "Marker %d centered in %s", msg.id, msg.location.c_str());
      finish(true, 1.0, "search_marker completed");
      return;
    }

    // marker on the right (error > 0) -> turn right (omega < 0) , with saturation
    rotate(std::clamp(-k_omega_ * error, -angular_speed_, angular_speed_));
  }

  // biggest marker in the last frame (nullptr if there isn't)
  const Marker * biggest_marker() const
  {
    const Marker * best = nullptr;
    for (const auto & marker : markers_) {
      if (marker.side >= min_side_px_ && (best == nullptr || marker.side > best->side)) {
        best = &marker;
      }
    }
    return best;
  }

  // marker with the given id in the last frame (nullptr if not in view)
  const Marker * marker_with_id(int id) const
  {
    for (const auto & marker : markers_) {
      if (marker.id == id) {
        return &marker;
      }
    }
    return nullptr;
  }

  // sum the small yaw changes, each one normalized in [-pi, pi]
  void update_turned_angle()
  {
    double delta = yaw_ - last_yaw_;
    turned_angle_ += std::atan2(std::sin(delta), std::cos(delta));
    last_yaw_ = yaw_;
  }

  void rotate(double omega)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = omega;
    cmd_vel_pub_->publish(cmd);
  }

  void marker_callback(const MarkerArray::SharedPtr msg)
  {
    markers_ = msg->markers;
    new_frame_ = true;
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // quaternion -> yaw
    const auto & q = msg->pose.pose.orientation;
    yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (!odom_received_) {
      last_yaw_ = yaw_;
      odom_received_ = true;
    }
  }

  void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    cx_ = msg->k[2];
    camera_info_received_ = true;
  }

  // parameters
  double angular_speed_, max_rotation_, k_omega_, u_tolerance_, min_side_px_, timeout_;

  // state of the action
  State state_ = State::SEARCHING;
  int marker_id_ = -1;
  double turned_angle_ = 0.0;

  // last data received
  std::vector<Marker> markers_;
  bool new_frame_ = false;
  double yaw_ = 0.0, last_yaw_ = 0.0;
  bool odom_received_ = false;
  double cx_ = 0.0;
  bool camera_info_received_ = false;

  rclcpp::Subscription<MarkerArray>::SharedPtr marker_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp_lifecycle::LifecyclePublisher<DetectedMarker>::SharedPtr detected_marker_pub_;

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
