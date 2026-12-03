#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ros2_runtime.hpp"

namespace gazebo
{

class DroneVelocityPlugin : public ModelPlugin
{
public:
  DroneVelocityPlugin() = default;

  ~DroneVelocityPlugin() override
  {
    update_connection_.reset();
    if (ros_node_) {
      drone_sim::Ros2Runtime::Instance().RemoveNode(ros_node_);
    }
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model_->GetWorld();

    std::string ns = model_->GetName();
    cmd_vel_topic_ = "/" + ns + "/cmd_vel";
    odom_topic_ = "/" + ns + "/odom";
    reset_pose_topic_ = "/" + ns + "/reset_pose";

    if (sdf->HasElement("cmd_vel_topic")) {
      cmd_vel_topic_ = sdf->Get<std::string>("cmd_vel_topic");
    }
    if (sdf->HasElement("odom_topic")) {
      odom_topic_ = sdf->Get<std::string>("odom_topic");
    }
    if (sdf->HasElement("reset_pose_topic")) {
      reset_pose_topic_ = sdf->Get<std::string>("reset_pose_topic");
    }
    if (sdf->HasElement("max_speed")) {
      max_speed_ = sdf->Get<double>("max_speed");
    }
    if (sdf->HasElement("odom_rate")) {
      odom_rate_ = sdf->Get<double>("odom_rate");
    }

    // Disable gravity for smooth 3D hovering without complex flight controller
    for (auto & link : model_->GetLinks()) {
      link->SetGravityMode(false);
    }

    // Initialize shared ROS 2 runtime & node
    drone_sim::Ros2Runtime::Instance();
    ros_node_ = std::make_shared<rclcpp::Node>(model_->GetName() + "_gz_vel_plugin");

    odom_pub_ = ros_node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);

    cmd_vel_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        cmd_lin_.Set(msg->linear.x, msg->linear.y, msg->linear.z);
        cmd_yaw_rate_ = msg->angular.z;
        last_cmd_time_ = world_->SimTime();
      });

    reset_pose_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Pose>(
      reset_pose_topic_, 10,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_reset_pose_.Pos().Set(msg->position.x, msg->position.y, msg->position.z);
        pending_reset_pose_.Rot().Set(
          msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
        const double qnorm2 =
          msg->orientation.w * msg->orientation.w +
          msg->orientation.x * msg->orientation.x +
          msg->orientation.y * msg->orientation.y +
          msg->orientation.z * msg->orientation.z;
        if (qnorm2 < 1e-12) {
          pending_reset_pose_.Rot() = ignition::math::Quaterniond::Identity;
        } else {
          pending_reset_pose_.Rot().Normalize();
        }
        has_pending_reset_ = true;
        cmd_lin_.Set(0, 0, 0);
        cmd_yaw_rate_ = 0.0;
      });

    drone_sim::Ros2Runtime::Instance().AddNode(ros_node_);

    last_odom_time_ = world_->SimTime();
    last_cmd_time_ = world_->SimTime();

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&DroneVelocityPlugin::OnUpdate, this));

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "DroneVelocityPlugin loaded for '%s' (cmd_vel: %s, odom: %s, max_speed: %.1f m/s)",
      model_->GetName().c_str(), cmd_vel_topic_.c_str(), odom_topic_.c_str(), max_speed_);
  }

private:
  void OnUpdate()
  {
    const common::Time now = world_->SimTime();

    // Ensure gravity stays disabled
    for (auto & link : model_->GetLinks()) {
      link->SetGravityMode(false);
    }

    ignition::math::Vector3d lin_vel;
    double yaw_rate = 0.0;
    bool do_reset = false;
    ignition::math::Pose3d reset_pose;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_pending_reset_) {
        do_reset = true;
        reset_pose = pending_reset_pose_;
        has_pending_reset_ = false;
      }
      // Safety timeout: hover in place if no cmd_vel received for > 1.0s
      if ((now - last_cmd_time_).Double() > 1.0) {
        lin_vel.Set(0.0, 0.0, 0.0);
        yaw_rate = 0.0;
      } else {
        lin_vel = cmd_lin_;
        yaw_rate = cmd_yaw_rate_;
      }
    }

    if (do_reset) {
      model_->SetLinearVel(ignition::math::Vector3d::Zero);
      model_->SetAngularVel(ignition::math::Vector3d::Zero);
      model_->SetWorldPose(reset_pose);
    } else {
      // Clamp 3D speed to max_speed_
      const double speed = lin_vel.Length();
      if (speed > max_speed_ && speed > 1e-6) {
        lin_vel *= (max_speed_ / speed);
      }

      const auto pose = model_->WorldPose();
      // Keep roll and pitch upright; face velocity direction if yaw_rate == 0 and moving horizontally
      double target_yaw_rate = yaw_rate;
      const double horiz_speed = std::hypot(lin_vel.X(), lin_vel.Y());
      if (std::abs(yaw_rate) < 1e-4 && horiz_speed > 0.3) {
        double desired_yaw = std::atan2(lin_vel.Y(), lin_vel.X());
        double yaw_err = desired_yaw - pose.Rot().Yaw();
        while (yaw_err > M_PI) { yaw_err -= 2.0 * M_PI; }
        while (yaw_err < -M_PI) { yaw_err += 2.0 * M_PI; }
        target_yaw_rate = std::clamp(4.0 * yaw_err, -4.0, 4.0);
      }

      model_->SetLinearVel(lin_vel);
      model_->SetAngularVel(
        ignition::math::Vector3d(
          -8.0 * pose.Rot().Roll(),
          -8.0 * pose.Rot().Pitch(),
          target_yaw_rate));
    }

    // Publish ground-truth 3D Odometry at odom_rate_ Hz
    const double period = (odom_rate_ > 0.0) ? (1.0 / odom_rate_) : 0.02;
    if ((now - last_odom_time_).Double() >= period) {
      last_odom_time_ = now;
      PublishOdometry();
    }
  }

  void PublishOdometry()
  {
    const auto pose = model_->WorldPose();
    const auto lin_vel = model_->WorldLinearVel();
    const auto ang_vel = model_->WorldAngularVel();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = ros_node_->now();
    odom.header.frame_id = "world";
    odom.child_frame_id = model_->GetName();

    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();

    odom.twist.twist.linear.x = lin_vel.X();
    odom.twist.twist.linear.y = lin_vel.Y();
    odom.twist.twist.linear.z = lin_vel.Z();
    odom.twist.twist.angular.x = ang_vel.X();
    odom.twist.twist.angular.y = ang_vel.Y();
    odom.twist.twist.angular.z = ang_vel.Z();

    odom_pub_->publish(odom);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr reset_pose_sub_;

  std::string cmd_vel_topic_;
  std::string odom_topic_;
  std::string reset_pose_topic_;
  double max_speed_{20.0};
  double odom_rate_{50.0};

  std::mutex mutex_;
  ignition::math::Vector3d cmd_lin_{0.0, 0.0, 0.0};
  double cmd_yaw_rate_{0.0};
  bool has_pending_reset_{false};
  ignition::math::Pose3d pending_reset_pose_;

  common::Time last_odom_time_;
  common::Time last_cmd_time_;
};

GZ_REGISTER_MODEL_PLUGIN(DroneVelocityPlugin)

}  // namespace gazebo
