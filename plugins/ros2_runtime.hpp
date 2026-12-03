#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace drone_sim
{

// Thread-safe shared rclcpp runtime for all Gazebo plugins in the gzserver process.
class Ros2Runtime
{
public:
  static Ros2Runtime & Instance();

  void AddNode(const rclcpp::Node::SharedPtr & node);
  void RemoveNode(const rclcpp::Node::SharedPtr & node);

private:
  Ros2Runtime();
  ~Ros2Runtime();

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace drone_sim
