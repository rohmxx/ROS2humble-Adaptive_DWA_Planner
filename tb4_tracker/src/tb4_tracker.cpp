#include <chrono>
#include <memory>
#include <cmath>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "action_msgs/msg/goal_status_array.hpp"

using std::placeholders::_1;

class RobotMovementTracker : public rclcpp::Node
{
public:
    RobotMovementTracker()
        : Node("robot_movement_tracker"), tracking_(false), total_distance_(0.0)
    {
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&RobotMovementTracker::odom_callback, this, _1));

        goal_status_sub_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
            "/navigate_to_pose/_action/status", 10, std::bind(&RobotMovementTracker::goal_status_callback, this, _1));

        RCLCPP_INFO(this->get_logger(), "Robot Movement Tracker node initialized.");
    }

private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr goal_status_sub_;

    geometry_msgs::msg::Point last_position_;
    rclcpp::Time start_time_;
    bool tracking_;
    double total_distance_;
    double xr = 0, yr = 0;

    void goal_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
    {
        if (msg->status_list.empty())
            return;

        for (const auto &status : msg->status_list)
        {
            // Start tracking when a goal becomes active
            if (!tracking_ && status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING)
            {
                tracking_ = true;
                total_distance_ = 0.0;
                start_time_ = this->get_clock()->now();
                last_position_.x = std::numeric_limits<double>::quiet_NaN(); // reset
                RCLCPP_INFO(this->get_logger(), "Goal activated. Started tracking movement.");
                return;
            }

            // Stop tracking when goal is succeeded
            if (tracking_ && status.status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
            {
                auto elapsed = this->get_clock()->now() - start_time_;
                RCLCPP_INFO(this->get_logger(), "Goal succeeded.");
                RCLCPP_INFO(this->get_logger(), "Robot reached at: (%.2f,%.2f)", xr, yr);
                RCLCPP_INFO(this->get_logger(), "Total distance traveled: %.2f meters. Time taken: %.2f seconds", total_distance_, elapsed.seconds());
                tracking_ = false;
                return;
            }
        }
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        if (!tracking_)
            return;

        auto current_position = msg->pose.pose.position;
        xr = msg->pose.pose.position.x;
        yr = msg->pose.pose.position.y;

        if (!std::isnan(last_position_.x))
        {
            double dx = current_position.x - last_position_.x;
            double dy = current_position.y - last_position_.y;
            total_distance_ += std::sqrt(dx * dx + dy * dy);
        }

        last_position_ = current_position;
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotMovementTracker>());
    rclcpp::shutdown();
    return 0;
}