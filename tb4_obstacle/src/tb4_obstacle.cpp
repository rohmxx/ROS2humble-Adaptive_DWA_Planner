#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class LidarListener : public rclcpp::Node
{
public:
  LidarListener() : Node("lidar_listener")
  {
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&LidarListener::scan_callback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Lidar listener node has started.");
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    std::ostringstream ss;
    ss << "Ranges [m] = [";

    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
      ss << msg->ranges[i];
      if (i < msg->ranges.size() - 1)
        ss << ", ";
    }

    ss << "]";

    RCLCPP_INFO(this->get_logger(), "%s\n\n", ss.str().c_str());
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarListener>());
  rclcpp::shutdown();
  return 0;
}
