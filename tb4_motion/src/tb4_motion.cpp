// ros2 param set /motion_control safety_override full

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>

auto clamp = [](double value, double min_val, double max_val) {
  return std::max(min_val, std::min(value, max_val));
};

class TurtlebotMover : public rclcpp::Node
{
public:
  TurtlebotMover() : Node("tb4_motion")
  {
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/robot2/cmd_vel", 10);
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/robot2/odom", 1, std::bind(&TurtlebotMover::odom_callback, this, std::placeholders::_1));

    // Set target pose
    target_x_ = 10.0; // meters
    target_y_ = 0.0; // meters
    target_yaw_ = 0;

    // Control parameters
    kp_linear_ = 2.0;
    kp_angular_ = 2.0;
    yaw_tolerance_ = 0.001;
    position_tolerance_ = 0.001;
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;

    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    double dx = target_x_ - x;
    double dy = target_y_ - y;
    double distance = std::sqrt(dx * dx + dy * dy);
    double angle_to_target = std::atan2(dy, dx);
    double angle_diff = angle_to_target - yaw;

    // Normalize angle to [-pi, pi]
    angle_diff = std::atan2(std::sin(angle_diff), std::cos(angle_diff));

    geometry_msgs::msg::Twist cmd_vel;

    if (distance > position_tolerance_)
    {
      // Rotate toward target
      if (std::fabs(angle_diff) > yaw_tolerance_)
      {
        cmd_vel.angular.z = kp_angular_ * angle_diff;
        cmd_vel.linear.x = 0.0;
        RCLCPP_INFO(this->get_logger(), "ROBOT2 ROTATING");
      }
      else
      {
        cmd_vel.linear.x = kp_linear_ * distance;
        cmd_vel.angular.z = kp_angular_ * angle_diff;
        RCLCPP_INFO(this->get_logger(), "ROBOT2 MOVING");
      }
      RCLCPP_INFO(this->get_logger(), "Position -> x: %.2f, y: %.2f, yaw: %.2f", x, y, yaw);
    }
    else
    {
      // At target position, align orientation
      double yaw_error = target_yaw_ - yaw;
      yaw_error = std::atan2(std::sin(yaw_error), std::cos(yaw_error));
      if (std::fabs(yaw_error) > yaw_tolerance_)
      {
        cmd_vel.angular.z = kp_angular_ * yaw_error;
        RCLCPP_INFO(this->get_logger(), "ROBOT2 ROTATING");
        RCLCPP_INFO(this->get_logger(), "Position -> x: %.2f, y: %.2f, yaw: %.2f", x, y, yaw);
      }
      else
      {
        cmd_vel.angular.z = 0.0;
        cmd_vel.linear.x = 0.0;
        RCLCPP_INFO(this->get_logger(), "Reached target!");
      }
    }
    cmd_vel.linear.x = clamp(cmd_vel.linear.x, -0.26, 0.26);
    cmd_vel.angular.z = clamp(cmd_vel.angular.z, -1, 1);
    cmd_pub_->publish(cmd_vel);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

  double target_x_, target_y_, target_yaw_;
  double kp_linear_, kp_angular_;
  double position_tolerance_, yaw_tolerance_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtlebotMover>());
  rclcpp::shutdown();
  return 0;
}
