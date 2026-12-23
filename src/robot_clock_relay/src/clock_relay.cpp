// Copyright 2026 Zach Gaier
// Licensed under the Apache License, Version 2.0.
//
// Republish Gazebo's simulation clock at a lower rate. Gazebo steps every 5 ms in the
// lab, and every step otherwise reaches each sim-time node as a /clock message. This
// forwards the latest clock message unchanged once simulation time has advanced by one
// period, so time is never invented or advanced early; it only arrives in coarser steps.
// Simulation only: hardware nodes run on the wall clock and never use this.
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "robot_clock_relay/throttle.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

class ClockRelay : public rclcpp::Node
{
public:
  ClockRelay()
  : Node("clock_relay"),
    throttle_(declare_parameter("rate", 100.0))
  {
    const auto in = declare_parameter("input_topic", std::string("/clock_raw"));
    const auto out = declare_parameter("output_topic", std::string("/clock"));
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>(out, rclcpp::QoS(10));
    // Best effort matches a publisher of either reliability.
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      in, rclcpp::QoS(10).best_effort(),
      [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
        const int64_t ns = static_cast<int64_t>(msg->clock.sec) * 1000000000LL +
        msg->clock.nanosec;
        if (throttle_.accept(ns)) {pub_->publish(*msg);}
      });
  }

private:
  robot_clock_relay::ClockThrottle throttle_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockRelay>());
  rclcpp::shutdown();
  return 0;
}
