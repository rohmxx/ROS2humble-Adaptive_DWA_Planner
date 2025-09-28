#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <fstream>
#include <sstream>
#include <string>

class PathReplayer : public rclcpp::Node
{
public:
    PathReplayer() : Node("path_publish")
    {
        pub_ = this->create_publisher<nav_msgs::msg::Path>("/captured_path", 10);

        timer_ = this->create_wall_timer(
            std::chrono::seconds(2), std::bind(&PathReplayer::publish_path, this));

        RCLCPP_INFO(this->get_logger(), "PathReplayer node started. Will publish /captured_path...");
    }

private:
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void publish_path()
    {
        std::ifstream file("/home/rohmxx/Documents/dwa_nonholonomic/captured_path.csv");
        if (!file.is_open())
        {
            RCLCPP_ERROR(this->get_logger(), "Could not open captured_path.csv");
            return;
        }

        std::string line;
        std::getline(file, line); // skip header

        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = "map"; // or "odom"

        while (std::getline(file, line))
        {
            std::stringstream ss(line);
            double x, y, yaw;
            char comma;

            ss >> x >> comma >> y >> comma >> yaw;

            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = path_msg.header;
            pose_stamped.pose.position.x = x;
            pose_stamped.pose.position.y = y;
            pose_stamped.pose.position.z = 0.0;

            tf2::Quaternion q;
            q.setRPY(0, 0, yaw);
            pose_stamped.pose.orientation.x = q.x();
            pose_stamped.pose.orientation.y = q.y();
            pose_stamped.pose.orientation.z = q.z();
            pose_stamped.pose.orientation.w = q.w();

            path_msg.poses.push_back(pose_stamped);
        }

        file.close();

        pub_->publish(path_msg);
        RCLCPP_INFO(this->get_logger(), "Published captured_path with %zu points", path_msg.poses.size());
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathReplayer>());
    rclcpp::shutdown();
    return 0;
}
