#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <fstream>
#include <iomanip>

using std::placeholders::_1;

class PathCapturer : public rclcpp::Node
{
public:
    PathCapturer() : Node("path_capture")
    {
        sub_ = this->create_subscription<nav_msgs::msg::Path>(
            "/plan", 10, std::bind(&PathCapturer::path_callback, this, _1));

        RCLCPP_INFO(this->get_logger(), "PathCapturer node started. Subscribing to /plan...");
    }

private:
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_;

    void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        std::ofstream file("/home/rohmxx/Documents/dwa_nonholonomic/captured_path.csv", std::ios::out);
        file << "x,y,yaw\n"; // header

        for (const auto &pose_stamped : msg->poses)
        {
            double x = pose_stamped.pose.position.x;
            double y = pose_stamped.pose.position.y;

            // Convert quaternion to yaw
            tf2::Quaternion q(
                pose_stamped.pose.orientation.x,
                pose_stamped.pose.orientation.y,
                pose_stamped.pose.orientation.z,
                pose_stamped.pose.orientation.w);
            tf2::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);

            file << std::fixed << std::setprecision(6)
                 << x << "," << y << "," << yaw << "\n";
        }

        file.close();
        RCLCPP_INFO(this->get_logger(), "Saved path with %zu points to captured_path.csv", msg->poses.size());
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathCapturer>());
    rclcpp::shutdown();
    return 0;
}
