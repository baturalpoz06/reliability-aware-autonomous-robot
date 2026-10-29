// Task 8.1: black-box probe of the INSTALLED Nav2 progress-checker plugins (pluginlib, /opt/ros/jazzy).
// Drives check() with synthetic pose sequences on an overridden ROS clock and prints, per case, the times at which
// check() returned false. Read-only use of the installed binaries; nothing under /opt/ros is modified.
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/progress_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "rcl/time.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using Pose = std::function<void(double t, double & x, double & y, double & yaw)>;

static geometry_msgs::msg::PoseStamped make(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2);
  p.pose.orientation.w = std::cos(yaw / 2);
  return p;
}

static void run(const std::string & type, const std::string & name, Pose f, double T, double reset_at = -1.0)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("probe_" + std::to_string(rand()));
  node->declare_parameter("pc.required_movement_radius", 0.5);
  node->declare_parameter("pc.required_movement_angle", 0.5);
  node->declare_parameter("pc.movement_time_allowance", 10.0);
  pluginlib::ClassLoader<nav2_core::ProgressChecker> loader("nav2_core", "nav2_core::ProgressChecker");
  auto pc = loader.createSharedInstance(type);
  rcl_clock_t * clk = node->get_clock()->get_clock_handle();
  rcl_enable_ros_time_override(clk);
  rcl_set_ros_time_override(clk, RCUTILS_S_TO_NS(1000));
  pc->initialize(node, "pc");
  std::vector<double> fails;
  bool did_reset = false;
  for (int k = 0; k <= static_cast<int>(T / 0.05); ++k) {   // 20 Hz, the controller frequency
    double t = k * 0.05, x, y, yaw;
    rcl_set_ros_time_override(clk, RCUTILS_S_TO_NS(1000) + static_cast<int64_t>(t * 1e9));
    if (reset_at >= 0 && !did_reset && t >= reset_at) {
      pc->reset();
      did_reset = true;
    }
    f(t, x, y, yaw);
    auto p = make(x, y, yaw);
    if (!pc->check(p)) {
      fails.push_back(t);
      pc->reset();   // like the BT re-sending the goal after a progress failure
    }
  }
  std::printf("%-40s %-38s fails at:", name.c_str(), type.c_str());
  for (double t : fails) {std::printf(" %.2f", t);}
  std::printf("%s\n", fails.empty() ? " none" : "");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const double PI = M_PI;
  struct Case {std::string name; Pose f; double T; double reset_at;};
  std::vector<Case> cases = {
    {"1 stationary", [](double, double & x, double & y, double & a) {x = y = a = 0;}, 30, -1},
    {"2 rotate in place 0.5 rad/s", [](double t, double & x, double & y, double & a) {
        x = y = 0; a = std::remainder(0.5 * t, 2 * M_PI);}, 30, -1},
    {"3 translate 0.15 m/s", [](double t, double & x, double & y, double & a) {x = 0.15 * t; y = a = 0;}, 30, -1},
    {"4 translate 0.04 m/s (slow)", [](double t, double & x, double & y, double & a) {x = 0.04 * t; y = a = 0;}, 30, -1},
    {"5 yaw oscillation p-p 0.6 rad", [](double t, double & x, double & y, double & a) {
        x = y = 0; a = 0.3 * std::sin(2 * M_PI * t / 5.0);}, 60, -1},
    {"6 yaw oscillation p-p 0.4 rad", [](double t, double & x, double & y, double & a) {
        x = y = 0; a = 0.2 * std::sin(2 * M_PI * t / 5.0);}, 60, -1},
    {"7 yaw oscillation p-p 2.4 rad (heldout-like)", [](double t, double & x, double & y, double & a) {
        x = y = 0; a = -0.95 + 1.2 * std::sin(2 * M_PI * t / 10.0);}, 120, -1},
    {"8 back-and-forth translation p-p 0.6 m", [](double t, double & x, double & y, double & a) {
        x = 0.3 * std::sin(2 * M_PI * t / 8.0); y = a = 0;}, 60, -1},
    {"9 yaw near +-pi, p-p 0.4 rad across the wrap", [&](double t, double & x, double & y, double & a) {
        x = y = 0; a = std::remainder(PI + 0.2 * std::sin(2 * M_PI * t / 5.0), 2 * PI);}, 60, -1},
    {"10 stationary, reset() at 8 s", [](double, double & x, double & y, double & a) {x = y = a = 0;}, 30, 8.0},
  };
  for (auto & c : cases) {
    for (auto type : {"nav2_controller::SimpleProgressChecker", "nav2_controller::PoseProgressChecker"}) {
      run(type, c.name, c.f, c.T, c.reset_at);
    }
  }
  rclcpp::shutdown();
  return 0;
}
