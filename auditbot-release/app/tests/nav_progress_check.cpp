// Exercise the installed Nav2 plugin with synthetic poses, never robot topics.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "rcl/time.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_controller/plugins/pose_progress_checker.hpp"
#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "nav2_controller/plugins/position_goal_checker.hpp"
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"

class RotationProbe : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController {
  nav2_regulated_pure_pursuit_controller::Parameters parameters_{};
public:
  RotationProbe(double accel, double speed, double frequency) {
    params_ = &parameters_;
    parameters_.max_angular_accel = accel;
    parameters_.rotate_to_heading_angular_vel = speed;
    control_duration_ = 1.0 / frequency;
  }
  double command(double angle) {
    geometry_msgs::msg::Twist stationary;
    double linear = 0, angular = 0;
    rotateToHeading(linear, angular, angle, stationary);
    if (linear != 0) throw std::runtime_error("turn must stay in place");
    return angular;
  }
};

int main(int argc, char **argv) {
  if (argc != 8) return 2;
  const double radius = std::stod(argv[1]);
  const double angle = std::stod(argv[2]);
  const double allowance = std::stod(argv[3]);
  const double goal_tolerance = std::stod(argv[4]);
  const double turn_accel = std::stod(argv[5]);
  const double turn_speed = std::stod(argv[6]);
  const double frequency = std::stod(argv[7]);
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("progress_regression");
  auto clock = node->get_clock()->get_clock_handle();
  auto tick = [&](double t) {
    if (rcl_set_ros_time_override(clock, static_cast<int64_t>(t * 1e9)) != RCL_RET_OK)
      throw std::runtime_error("clock override failed");
  };
  if (rcl_enable_ros_time_override(clock) != RCL_RET_OK) return 3;
  for (auto name : {"old", "fixed"}) {
    node->declare_parameter(std::string(name) + ".required_movement_radius", radius);
    node->declare_parameter(std::string(name) + ".movement_time_allowance", allowance);
  }
  node->declare_parameter("fixed.required_movement_angle", angle);
  nav2_controller::SimpleProgressChecker old;
  nav2_controller::PoseProgressChecker fixed;
  old.initialize(node, "old");
  fixed.initialize(node, "fixed");
  geometry_msgs::msg::PoseStamped pose;
  auto yaw = [&](double a) {
    pose.pose.orientation.z = std::sin(a / 2);
    pose.pose.orientation.w = std::cos(a / 2);
  };
  auto require = [](bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
  };
  yaw(0); tick(1);
  require(old.check(pose) && fixed.check(pose), "baseline rejected");
  for (int i = 1; i <= 3; ++i) {
    tick(1 + i * allowance * .7); yaw(i * angle * 1.2);
    require(fixed.check(pose), "valid stationary rotation rejected");
  }
  require(!old.check(pose), "old translation-only failure not reproduced");
  tick(1 + allowance * 3.2);
  require(!fixed.check(pose), "stationary robot must still time out");
  fixed.reset(); tick(100); yaw(0); pose.pose.position.x = 0;
  require(fixed.check(pose), "translation baseline rejected");
  tick(100 + allowance * .7); pose.pose.position.x = radius * 1.2;
  require(fixed.check(pose), "valid translation rejected");
  tick(100 + allowance * 1.8);
  require(!fixed.check(pose), "translation followed by stall must time out");
  fixed.reset(); tick(200); pose.pose.position.x = 0; yaw(0);
  require(fixed.check(pose), "jitter baseline rejected");
  tick(200 + allowance * 1.1); yaw(angle * .2);
  require(!fixed.check(pose), "small yaw jitter must not hide a stall");
  node->declare_parameter("position.xy_goal_tolerance", goal_tolerance);
  node->declare_parameter("position.stateful", false);
  node->declare_parameter("heading.xy_goal_tolerance", goal_tolerance);
  node->declare_parameter("heading.yaw_goal_tolerance", .15);
  nav2_controller::PositionGoalChecker position;
  nav2_controller::SimpleGoalChecker heading;
  position.initialize(node, "position", nullptr);
  heading.initialize(node, "heading", nullptr);
  geometry_msgs::msg::Pose query, goal;
  geometry_msgs::msg::Twist velocity;
  goal.orientation.w = 1;
  query.position.x = goal_tolerance - .01;
  query.orientation.z = 1;  // Opposite heading must not prevent this waypoint.
  require(position.isGoalReached(query, goal, velocity), "position goal rejected due to yaw");
  require(!heading.isGoalReached(query, goal, velocity), "old heading requirement not reproduced");
  query.position.x = goal_tolerance + .01;
  require(!position.isGoalReached(query, goal, velocity), "outside position accepted after previous hit");
  std::cout << "rotation accepted; old failure reproduced; stalls and jitter rejected\n";
  std::cout << "position reached without final heading; outside goal rejected\n";
  RotationProbe previous(.5, turn_speed, frequency), updated(turn_accel, turn_speed, frequency);
  for (int i=0;i<20;i++) {
    require(std::abs(previous.command(.4)-.5/frequency)<1e-8, "old startup deadlock not reproduced");
    require(std::abs(updated.command(.4)-turn_speed)<1e-8, "new bounded turn target not available from rest");
  }
  require(std::abs(updated.command(-.4)+turn_speed)<1e-8, "right turn target invalid");
  require(updated.command(0)==0, "zero heading must not rotate");
  std::cout << "RPP stationary startup reproduced and fixed; zero and right turns checked\n";
  rclcpp::shutdown();
}
