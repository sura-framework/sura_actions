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

#include "sura_actions/orbit_point_lifecycle_action_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "lifecycle_msgs/msg/state.hpp"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_control.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace sura_actions
{
namespace
{
constexpr double kFullTurn = 2.0 * M_PI;

double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

template<class T>
T parameter(rclcpp_lifecycle::LifecycleNode & node, const std::string & name, T fallback)
{
  return node.has_parameter(name) ? node.get_parameter(name).get_value<T>() :
         node.declare_parameter<T>(name, fallback);
}

double positive(rclcpp_lifecycle::LifecycleNode & node, const std::string & name, double fallback)
{
  const double value = parameter(node, name, fallback);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(name + " must be finite and positive");
  }
  return value;
}
}  // namespace

OrbitPointLifecycleActionServer::OrbitPointLifecycleActionServer(const rclcpp::NodeOptions & options)
: LifecycleNode("orbit_point_lifecycle_action_node", options) {}

OrbitPointLifecycleActionServer::~OrbitPointLifecycleActionServer() {cleanup();}

OrbitPointLifecycleActionServer::CallbackReturn OrbitPointLifecycleActionServer::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    robot_namespace_ = parameter(*this, "robot_namespace", std::string("sura"));
    frame_id_ = parameter(*this, "frame_id", std::string("world_ned"));
    controller_ = parameter(*this, "body_velocity_controller", std::string("body_velocity"));
    requester_ = parameter(*this, "requester", std::string("orbit_point"));
    priority_ = parameter(*this, "priority", 60);
    if (frame_id_.empty() || controller_.empty() || requester_.empty() ||
      priority_ < 1 || priority_ > 100)
    {
      throw std::invalid_argument("Invalid frame, controller, requester or priority");
    }
    orbit_speed_ = positive(*this, "orbit_speed", 0.2);
    max_radial_speed_ = positive(*this, "max_radial_speed", 0.2);
    max_vertical_speed_ = positive(*this, "max_vertical_speed", 0.2);
    max_yaw_rate_ = positive(*this, "max_yaw_rate", 0.5);
    radial_gain_ = positive(*this, "gains.radial", 0.5);
    vertical_gain_ = positive(*this, "gains.vertical", 0.7);
    yaw_gain_ = positive(*this, "gains.yaw", 0.8);
    radial_tolerance_ = positive(*this, "radial_tolerance", 0.2);
    depth_tolerance_ = positive(*this, "depth_tolerance", 0.1);
    yaw_tolerance_ = positive(*this, "yaw_tolerance", 0.1);
    planned_orbit_.radius = positive(*this, "planned_radius", 2.0);
    timeout_ = positive(*this, "timeout", 300.0);
    navigator_timeout_ = positive(*this, "navigator_timeout", 2.0);
    mode_timeout_ = positive(*this, "mode_request_timeout", 5.0);
    const double rate = positive(*this, "control_loop_rate", 15.0);
    mode_client_ = create_client<Mode>(parameter(*this, "set_control_mode_service",
      topic("control_manager/set_mode")));
    clear_client_ = create_client<sura_msgs::srv::ClearControllerIntents>(parameter(*this,
      "clear_controller_intents_service", topic("controller/arbitrator/clear_controller_intents")));
    velocity_pub_ = create_publisher<sura_msgs::msg::SuraVelocityCommand>(parameter(*this,
      "arbitrator_velocity_topic", topic("controller/arbitrator/velocity")),
      rclcpp::SystemDefaultsQoS());
    path_pub_ = create_publisher<nav_msgs::msg::Path>(parameter(*this,
      "path_topic", topic("actions/orbit_point/path")), rclcpp::QoS(1).transient_local());
    marker_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
      parameter(*this, "interactive_marker_namespace",
      topic("actions/orbit_point/interactive_marker")),
      get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
      get_node_topics_interface(), get_node_services_interface());
    rebuildInteractiveMarkers();
    navigator_sub_ = create_subscription<sura_msgs::msg::Navigator>(parameter(*this,
      "navigator_topic", topic("navigator/navigation")), rclcpp::SystemDefaultsQoS(),
      [this](sura_msgs::msg::Navigator::ConstSharedPtr msg) {
        navigation_ = msg;
        navigation_stamp_ = now();
      });
    server_ = rclcpp_action::create_server<Action>(this,
      parameter(*this, "action_name", topic("actions/orbit_point")),
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        const auto & selected = goal->use_planned_orbit ? planned_orbit_ : *goal;
        const auto & c = selected.center;
        if (!active() || goal_ || !std::isfinite(c.x) || !std::isfinite(c.y) ||
          !std::isfinite(c.z) || !std::isfinite(selected.radius) || selected.radius <= 0.0 ||
          selected.radius <= radial_tolerance_)
        {
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<Handle> handle) {
        return handle == goal_ ? rclcpp_action::CancelResponse::ACCEPT :
               rclcpp_action::CancelResponse::REJECT;
      },
      [this](const std::shared_ptr<Handle> handle) {accept(handle);});
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate)), [this]() {tick();});
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "OrbitPoint configuration failed: %s", e.what());
    cleanup();
    return CallbackReturn::FAILURE;
  }
}

OrbitPointLifecycleActionServer::CallbackReturn OrbitPointLifecycleActionServer::on_activate(
  const rclcpp_lifecycle::State &) {return CallbackReturn::SUCCESS;}

OrbitPointLifecycleActionServer::CallbackReturn OrbitPointLifecycleActionServer::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  if (goal_) {finish(false, "Lifecycle node deactivated", false);}
  return CallbackReturn::SUCCESS;
}

OrbitPointLifecycleActionServer::CallbackReturn OrbitPointLifecycleActionServer::on_cleanup(
  const rclcpp_lifecycle::State &) {cleanup(); return CallbackReturn::SUCCESS;}

OrbitPointLifecycleActionServer::CallbackReturn OrbitPointLifecycleActionServer::on_shutdown(
  const rclcpp_lifecycle::State &) {cleanup(); return CallbackReturn::SUCCESS;}

bool OrbitPointLifecycleActionServer::active()
{
  return get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

std::string OrbitPointLifecycleActionServer::topic(const std::string & suffix) const
{
  std::string ns = robot_namespace_;
  while (!ns.empty() && ns.front() == '/') {ns.erase(0, 1);}
  while (!ns.empty() && ns.back() == '/') {ns.pop_back();}
  return ns.empty() ? "/" + suffix : "/" + ns + "/" + suffix;
}

void OrbitPointLifecycleActionServer::accept(const std::shared_ptr<Handle> & handle)
{
  if (goal_) {
    auto result = std::make_shared<Action::Result>();
    result->message = "Another orbit is executing";
    handle->abort(result);
    return;
  }
  goal_ = handle;
  current_goal_ = handle->get_goal()->use_planned_orbit ? planned_orbit_ : *handle->get_goal();
  RCLCPP_INFO(get_logger(), "OrbitPoint goal: center=(%.3f, %.3f, %.3f), radius=%.3f",
    current_goal_.center.x, current_goal_.center.y, current_goal_.center.z, current_goal_.radius);
  if (navigation_) {
    const auto & start = navigation_->position.position;
    RCLCPP_INFO(get_logger(), "OrbitPoint start: position=(%.3f, %.3f, %.3f)",
      start.x, start.y, start.z);
  }
  planned_orbit_ = current_goal_;
  publishOrbitPath();
  rebuildInteractiveMarkers();
  started_ = now();
  mode_ready_ = false;
  orbit_started_ = false;
  angle_traveled_ = 0.0;
}

void OrbitPointLifecycleActionServer::tick()
{
  if (!goal_) {return;}
  if (goal_->is_canceling()) {finish(false, "Orbit canceled"); return;}
  const double elapsed = (now() - started_).seconds();
  if (elapsed >= timeout_) {finish(false, "Orbit timed out"); return;}
  if (!navigation_ && elapsed >= navigator_timeout_) {
    finish(false, "Navigator data was not received"); return;
  }
  if (navigation_ && (now() - navigation_stamp_).seconds() > navigator_timeout_) {
    finish(false, "Navigator data timed out"); return;
  }
  if (!mode_ready_) {
    if (mode_request_id_ == 0 && mode_client_->service_is_ready()) {
      auto request = std::make_shared<Mode::Request>();
      request->mode = Mode::Request::BODY_VELOCITY;
      request->reason = "OrbitPoint";
      auto pending = mode_client_->async_send_request(request);
      mode_request_id_ = pending.request_id;
      mode_future_ = pending.share();
    }
    if (mode_request_id_ != 0 &&
      mode_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
      auto response = mode_future_.get();
      mode_request_id_ = 0;
      if (!response->success) {finish(false, "Control mode failed: " + response->message); return;}
      mode_ready_ = true;
    } else {
      if (elapsed >= mode_timeout_) {finish(false, "Control mode request timed out");}
      return;
    }
  }
  if (!navigation_) {return;}
  const auto & pose = navigation_->position;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  const double qnorm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(qnorm) || qnorm < 1e-6)
  {
    finish(false, "Navigator pose is invalid"); return;
  }
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  const auto & center = current_goal_.center;
  const double dx = p.x - center.x, dy = p.y - center.y;
  const double radius = std::hypot(dx, dy);
  // At the center the inward heading and tangent are undefined: move out along +X.
  const double angle = radius > 1e-6 ? std::atan2(dy, dx) : 0.0;
  const double radial_error = radius - current_goal_.radius;
  const double depth_error = center.z - p.z;
  const double yaw_error = wrap(angle + M_PI - yaw);
  const bool on_circle = std::abs(radial_error) <= radial_tolerance_ &&
    std::abs(depth_error) <= depth_tolerance_ && std::abs(yaw_error) <= yaw_tolerance_;
  if (!orbit_started_ && on_circle) {orbit_started_ = true; last_angle_ = angle;}
  if (orbit_started_) {
    if (on_circle) {angle_traveled_ = std::max(0.0, angle_traveled_ + wrap(angle - last_angle_));}
    last_angle_ = angle;
  }
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->progress = std::clamp(angle_traveled_ / kFullTurn, 0.0, 1.0);
  feedback->radial_error = radial_error;
  feedback->yaw_error = yaw_error;
  feedback->state = orbit_started_ ? "orbiting" : "approaching_orbit";
  goal_->publish_feedback(feedback);
  if (angle_traveled_ >= kFullTurn && on_circle) {
    finish(true, "One revolution completed"); return;
  }
  const bool heading_aligned = std::abs(yaw_error) <= yaw_tolerance_;
  const double radial_speed =
    std::clamp(-radial_gain_ * radial_error, -max_radial_speed_, max_radial_speed_);
  const double tangent_speed = orbit_started_ &&
    heading_aligned ? orbit_speed_ : 0.0;
  const double world_x = radial_speed * std::cos(angle) - tangent_speed * std::sin(angle);
  const double world_y = radial_speed * std::sin(angle) + tangent_speed * std::cos(angle);
  geometry_msgs::msg::Twist velocity;
  velocity.linear.x = std::cos(yaw) * world_x + std::sin(yaw) * world_y;
  velocity.linear.y = -std::sin(yaw) * world_x + std::cos(yaw) * world_y;
  velocity.linear.z = std::clamp(vertical_gain_ * depth_error,
    -max_vertical_speed_, max_vertical_speed_);
  velocity.angular.z = std::clamp(yaw_gain_ * yaw_error, -max_yaw_rate_, max_yaw_rate_);
  publish(velocity);
}

void OrbitPointLifecycleActionServer::publish(const geometry_msgs::msg::Twist & velocity)
{
  if (!velocity_pub_) {return;}
  sura_msgs::msg::SuraVelocityCommand command;
  command.header.stamp = now();
  command.requester = requester_;
  command.controller = controller_;
  command.priority = static_cast<uint8_t>(priority_);
  command.velocity = velocity;
  velocity_pub_->publish(command);
}

void OrbitPointLifecycleActionServer::publishOrbitPath()
{
  if (!path_pub_) {return;}
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id_;
  path.header.stamp = now();
  const auto & center = current_goal_.center;
  double start_angle = 0.0;
  if (navigation_) {
    const auto & start = navigation_->position.position;
    start_angle = std::atan2(start.y - center.y, start.x - center.x);
    geometry_msgs::msg::PoseStamped start_pose;
    start_pose.header = path.header;
    start_pose.pose.position = start;
    start_pose.pose.orientation.w = 1.0;
    path.poses.push_back(start_pose);
  }
  constexpr int segments = 72;
  for (int i = 0; i <= segments; ++i) {
    const double angle = start_angle + kFullTurn * static_cast<double>(i) / segments;
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = center.x + current_goal_.radius * std::cos(angle);
    pose.pose.position.y = center.y + current_goal_.radius * std::sin(angle);
    pose.pose.position.z = center.z;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  path_pub_->publish(path);
}

void OrbitPointLifecycleActionServer::handleMarkerFeedback(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  if (!feedback || active() || goal_ ||
    feedback->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP)
  {
    return;
  }
  const auto & p = feedback->pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {return;}
  if (feedback->marker_name == "orbit_center") {
    planned_orbit_.center = p;
  } else if (feedback->marker_name == "orbit_radius") {
    const double radius = p.x - planned_orbit_.center.x;
    if (radius > radial_tolerance_) {planned_orbit_.radius = radius;}
  } else {
    return;
  }
  rebuildInteractiveMarkers();
}

void OrbitPointLifecycleActionServer::rebuildInteractiveMarkers()
{
  if (!marker_server_) {return;}
  marker_server_->clear();
  visualization_msgs::msg::InteractiveMarker center;
  center.header.frame_id = frame_id_;
  center.header.stamp = now();
  center.name = "orbit_center";
  center.description = "Orbit center";
  center.scale = 0.7;
  center.pose.position = planned_orbit_.center;
  center.pose.orientation.w = 1.0;

  visualization_msgs::msg::InteractiveMarkerControl visual;
  visual.always_visible = true;
  visualization_msgs::msg::Marker circle;
  circle.type = visualization_msgs::msg::Marker::LINE_STRIP;
  circle.pose.orientation.w = 1.0;
  circle.scale.x = 0.05;
  circle.color.r = 0.1F;
  circle.color.g = 0.8F;
  circle.color.b = 1.0F;
  circle.color.a = 1.0F;
  constexpr int segments = 72;
  for (int i = 0; i <= segments; ++i) {
    const double angle = kFullTurn * static_cast<double>(i) / segments;
    geometry_msgs::msg::Point point;
    point.x = planned_orbit_.radius * std::cos(angle);
    point.y = planned_orbit_.radius * std::sin(angle);
    point.z = 0.0;
    circle.points.push_back(point);
  }
  visual.markers.push_back(circle);
  visualization_msgs::msg::Marker sphere;
  sphere.type = visualization_msgs::msg::Marker::SPHERE;
  sphere.pose.orientation.w = 1.0;
  sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.18;
  sphere.color.r = 1.0F;
  sphere.color.g = 0.6F;
  sphere.color.b = 0.1F;
  sphere.color.a = 1.0F;
  visual.markers.push_back(sphere);
  center.controls.push_back(visual);

  auto move_axis = [](const std::string & name, double x, double y, double z) {
      visualization_msgs::msg::InteractiveMarkerControl control;
      control.name = name;
      control.orientation.w = 1.0;
      control.orientation.x = x;
      control.orientation.y = y;
      control.orientation.z = z;
      control.orientation_mode = visualization_msgs::msg::InteractiveMarkerControl::FIXED;
      control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
      return control;
    };
  center.controls.push_back(move_axis("move_x", 1.0, 0.0, 0.0));
  center.controls.push_back(move_axis("move_y", 0.0, 0.0, 1.0));
  center.controls.push_back(move_axis("move_z", 0.0, 1.0, 0.0));
  marker_server_->insert(center,
    std::bind(&OrbitPointLifecycleActionServer::handleMarkerFeedback, this, std::placeholders::_1));

  visualization_msgs::msg::InteractiveMarker radius;
  radius.header = center.header;
  radius.name = "orbit_radius";
  radius.description = "Orbit radius";
  radius.scale = 0.5;
  radius.pose.orientation.w = 1.0;
  radius.pose.position = planned_orbit_.center;
  radius.pose.position.x += planned_orbit_.radius;
  visualization_msgs::msg::InteractiveMarkerControl radius_visual;
  radius_visual.always_visible = true;
  sphere.color.r = 0.1F;
  sphere.color.g = 0.8F;
  sphere.color.b = 1.0F;
  radius_visual.markers.push_back(sphere);
  radius.controls.push_back(radius_visual);
  radius.controls.push_back(move_axis("resize", 1.0, 0.0, 0.0));
  marker_server_->insert(radius,
    std::bind(&OrbitPointLifecycleActionServer::handleMarkerFeedback, this, std::placeholders::_1));
  marker_server_->applyChanges();
}

void OrbitPointLifecycleActionServer::finish(
  bool success, const std::string & message, bool deactivate_after)
{
  publish(geometry_msgs::msg::Twist{});
  if (clear_client_ && clear_client_->service_is_ready()) {
    auto request = std::make_shared<sura_msgs::srv::ClearControllerIntents::Request>();
    request->controller = controller_;
    clear_client_->async_send_request(request,
      [](rclcpp::Client<sura_msgs::srv::ClearControllerIntents>::SharedFuture) {});
  }
  if (mode_request_id_ != 0 && mode_client_) {
    mode_client_->remove_pending_request(mode_request_id_);
    mode_request_id_ = 0;
  }
  mode_future_ = {};
  if (goal_ && goal_->is_active()) {
    auto result = std::make_shared<Action::Result>();
    result->success = success;
    result->message = message;
    if (goal_->is_canceling()) {goal_->canceled(result);} else if (success) {
      goal_->succeed(result);
    } else {goal_->abort(result);}
  }
  goal_.reset();
  if (deactivate_after && active()) {deactivate();}
}

void OrbitPointLifecycleActionServer::cleanup()
{
  if (goal_) {finish(false, "Orbit server shutting down", false);}
  timer_.reset(); server_.reset(); navigator_sub_.reset(); velocity_pub_.reset(); path_pub_.reset();
  if (marker_server_) {marker_server_->clear(); marker_server_->applyChanges();}
  marker_server_.reset();
  mode_client_.reset(); clear_client_.reset(); navigation_.reset();
}
}  // namespace sura_actions

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_actions::OrbitPointLifecycleActionServer>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
