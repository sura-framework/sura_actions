// Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <future>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "interactive_markers/interactive_marker_server.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sura_actions/action/orbit_point.hpp"
#include "sura_actions/srv/set_control_mode.hpp"
#include "sura_msgs/msg/navigator.hpp"
#include "sura_msgs/msg/sura_velocity_command.hpp"
#include "sura_msgs/srv/clear_controller_intents.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"

namespace sura_actions
{
class OrbitPointLifecycleActionServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using Action = sura_actions::action::OrbitPoint;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  using Mode = sura_actions::srv::SetControlMode;

  explicit OrbitPointLifecycleActionServer(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~OrbitPointLifecycleActionServer() override;

private:
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

  void accept(const std::shared_ptr<Handle> & handle);
  void tick();
  void finish(bool success, const std::string & message, bool deactivate_after = true);
  void publish(const geometry_msgs::msg::Twist & velocity);
  void publishOrbitPath();
  void rebuildInteractiveMarkers();
  void handleMarkerFeedback(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);
  void cleanup();
  bool active();
  std::string topic(const std::string & suffix) const;

  rclcpp_action::Server<Action>::SharedPtr server_;
  std::shared_ptr<Handle> goal_;
  rclcpp::Client<Mode>::SharedPtr mode_client_;
  rclcpp::Client<Mode>::SharedFuture mode_future_;
  rclcpp::Client<sura_msgs::srv::ClearControllerIntents>::SharedPtr clear_client_;
  rclcpp::Publisher<sura_msgs::msg::SuraVelocityCommand>::SharedPtr velocity_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> marker_server_;
  rclcpp::Subscription<sura_msgs::msg::Navigator>::SharedPtr navigator_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  sura_msgs::msg::Navigator::ConstSharedPtr navigation_;
  rclcpp::Time navigation_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time started_{0, 0, RCL_ROS_TIME};
  std::string robot_namespace_, frame_id_, controller_, requester_;
  Action::Goal planned_orbit_, current_goal_;
  int priority_{60};
  int64_t mode_request_id_{0};
  bool mode_ready_{false};
  bool orbit_started_{false};
  double last_angle_{0.0}, angle_traveled_{0.0};
  double orbit_speed_{0.2}, max_radial_speed_{0.2}, max_vertical_speed_{0.2};
  double max_yaw_rate_{0.5}, radial_gain_{0.5}, vertical_gain_{0.7}, yaw_gain_{0.8};
  double radial_tolerance_{0.2}, depth_tolerance_{0.1}, yaw_tolerance_{0.1};
  double timeout_{300.0}, navigator_timeout_{2.0}, mode_timeout_{5.0};
};
}  // namespace sura_actions
