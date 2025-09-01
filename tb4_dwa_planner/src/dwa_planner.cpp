#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <action_msgs/msg/goal_status_array.hpp>

#include <utility>
#include <cmath>
#include <vector>
#include <random>
#include <fstream>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <iomanip>
#include <sstream>

using namespace std;

class DWALocalPlanner : public rclcpp::Node
{
public:
    double heading_weight = 0.0;
    double distance_weight = 0.0;
    double speed_weight = 0.0;
    // double avoidcollision_weight = 10000.0;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr goal_status_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    nav_msgs::msg::Odometry::SharedPtr odom_data_;
    sensor_msgs::msg::LaserScan::SharedPtr scan_data_;
    vector<pair<double, double>> obstacle_points_;
    double robot_posx = 0.0, robot_posy = 0.0, robot_yaw = 0.0, goal_x_ = 0.0, goal_y_ = 0.0;
    bool goal_reached_ = false;
    double min_speed_ = 0.1, max_speed_ = 0.46, max_turn_ = 2.0, step_time_ = 0.05;
    struct Pose2D
    {
        double x;
        double y;
        double yaw;
    };

    double time_start = 0;

    // --- Tracking members ---
    bool tracking_ = false;            // true when a goal is active/executing
    double total_distance_ = 0.0;      // accumulated distance while tracking
    rclcpp::Time start_time_;          // start time for tracking
    bool last_position_valid_ = false; // whether last_position_x_/y_ is valid
    double last_position_x_ = 0.0;
    double last_position_y_ = 0.0;
    // ------------------------

    // Triangular membership function
    double triangular(double x, double a, double b, double c)
    {
        if (x <= a || x >= c)
            return 0.0;
        else if (x == b)
            return 1.0;
        else if (x < b)
            return (x - a) / (b - a);
        else
            return (c - x) / (c - b);
    }

    // ---------------- FUZZY INPUTS ----------------
    struct FuzzyOD
    {
        double O, PS, PM, PB, PH;
    };

    struct FuzzyGD
    {
        double O, PS, PM, PB, PH;
    };

    // Fuzzification for Obstacle Distance (0–10 m)
    FuzzyOD fuzzifyOD(double od)
    {
        FuzzyOD m;
        m.O = triangular(od, 0.0, 0.0, 2.0);
        m.PS = triangular(od, 1.0, 2.5, 4.0);
        m.PM = triangular(od, 3.0, 5.0, 7.0);
        m.PB = triangular(od, 6.0, 7.5, 9.0);
        m.PH = triangular(od, 8.0, 10.0, 10.0);
        return m;
    }

    // Fuzzification for Goal Distance (0–20 m)
    FuzzyGD fuzzifyGD(double gd)
    {
        FuzzyGD m;
        m.O = triangular(gd, 0.0, 0.0, 2.0);
        m.PS = triangular(gd, 2.0, 4.0, 6.0);
        m.PM = triangular(gd, 6.0, 8.0, 10.0);
        m.PB = triangular(gd, 10.0, 13.0, 15.0);
        m.PH = triangular(gd, 15.0, 20.0, 20.0);
        return m;
    }

    // ---------------- FUZZY OUTPUTS ----------------
    // Output linguistic terms for Beta & Gamma
    map<string, double> outputValues = {
        {"O", 0.0},   // Zero
        {"PS", 0.25}, // Positive Small
        {"PM", 0.5},  // Positive Medium
        {"PB", 0.75}, // Positive Big
        {"PH", 1.0}   // Positive High
    };

    DWALocalPlanner() : Node("dwa_planner")
    {
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, bind(&DWALocalPlanner::odom_callback, this, placeholders::_1));
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, bind(&DWALocalPlanner::scan_callback, this, placeholders::_1));
        goal_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
            "/navigate_to_pose/_action/status", 10, bind(&DWALocalPlanner::goal_status_callback, this, placeholders::_1));

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        step_time_ = 0.1;

        ask_for_goal();

        ofstream log_file("/home/rohmxx/Documents/dwa_nonholonomic/output.csv", ios::out);
        log_file << "time(s),speed(m/s),turn(rad/s),robot_x,robot_y\n";
        log_file.close();

        rclcpp::Time now = this->now();
        time_start = now.seconds();

        timer_ = create_wall_timer(chrono::milliseconds(static_cast<int>(step_time_ * 1000)),
                                   bind(&DWALocalPlanner::movement_loop, this));
    }

private:
    void ask_for_goal()
    {
        cout << "Enter goal X: ";
        cin >> goal_x_;
        cout << "Enter goal Y: ";
        cin >> goal_y_;
        goal_reached_ = false;
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_data_ = msg;

        double prev_x = robot_posx;
        double prev_y = robot_posy;

        robot_posx = msg->pose.pose.position.x;
        robot_posy = msg->pose.pose.position.y;

        double qx = msg->pose.pose.orientation.x;
        double qy = msg->pose.pose.orientation.y;
        double qz = msg->pose.pose.orientation.z;
        double qw = msg->pose.pose.orientation.w;

        tf2::Quaternion q(qx, qy, qz, qw);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        robot_yaw = yaw;

        // --- Tracking distance accumulation ---
        if (tracking_)
        {
            if (last_position_valid_)
            {
                double dx = robot_posx - last_position_x_;
                double dy = robot_posy - last_position_y_;
                double step_dist = sqrt(dx * dx + dy * dy);
                total_distance_ += step_dist;
            }
            // update last position
            last_position_x_ = robot_posx;
            last_position_y_ = robot_posy;
            last_position_valid_ = true;
        }
        // RCLCPP_INFO(rclcpp::get_logger("odom_callback"), "Position: (%.2f, %.2f), Yaw: %.2f", robot_posx, robot_posy, yaw);
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        scan_data_ = msg;
        obstacle_points_.clear(); // Clear previous scan

        double angle = msg->angle_min;

        for (size_t i = 0; i < msg->ranges.size(); ++i, angle += msg->angle_increment)
        {
            float range = msg->ranges[i];

            if (isfinite(range) && range >= 0.2 && range <= msg->range_max)
            {
                double x = range * cos(angle);
                double y = range * sin(angle);

                // Rotate by +1.57 rad
                double x_rot = cos(1.57) * x - sin(1.57) * y;
                double y_rot = sin(1.57) * x + cos(1.57) * y;

                obstacle_points_.emplace_back(x_rot, y_rot);
            }
        }
    }

    // Goal status callback: start tracking on status==2, stop/report on status==4
    void goal_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
    {
        if (!msg || msg->status_list.empty())
            return;

        // iterate status_list; we only react to status codes 2 and 4
        for (const auto &status : msg->status_list)
        {
            // 2 -> executing / active (start tracking)
            if (!tracking_ && status.status == 2)
            {
                tracking_ = true;
                total_distance_ = 0.0;
                start_time_ = this->now();
                last_position_valid_ = false; // will be set on next odom callback
                RCLCPP_INFO(get_logger(), "Goal active detected. Tracking started.");
                // early return to avoid immediate SUCCEEDED handling in same message
                return;
            }

            // 4 -> succeeded (stop tracking and report)
            if (tracking_ && status.status == 4)
            {
                rclcpp::Time now = this->now();
                auto elapsed = now - start_time_;
                double xr = robot_posx;
                double yr = robot_posy;

                RCLCPP_INFO(get_logger(), "Goal succeeded.");
                RCLCPP_INFO(get_logger(), "Robot reached at: (%.2f, %.2f)", xr, yr);
                RCLCPP_INFO(get_logger(), "Total distance traveled: %.2f meters. Time taken: %.2f seconds",
                            total_distance_, elapsed.seconds());

                // Optionally log to CSV as in your movement_loop
                ofstream log_file("/home/rohmxx/Documents/dwa_nonholonomic/output.csv", ios::app);
                if (log_file.is_open())
                {
                    double time_sec = now.seconds();
                    log_file << fixed << setprecision(2)
                             << time_sec - time_start << ","
                             << "GOAL_SUCCEEDED,,"
                             << xr << "," << yr << "\n";
                    log_file.close();
                }
                else
                {
                    RCLCPP_WARN(get_logger(), "Failed to open output.csv for logging.");
                }

                // reset tracking flags
                tracking_ = false;
                last_position_valid_ = false;
                total_distance_ = 0.0;
                // Do not return; break may allow handling other statuses but it's safe to return here
                return;
            }
        }
    }

    vector<Pose2D> simulate_trajectory(double v, double w, int steps = 50)
    {
        vector<Pose2D> trajectory;
        double x = robot_posx;
        double y = robot_posy;
        double yaw = robot_yaw;

        for (int i = 0; i < steps; ++i)
        {
            yaw += w * step_time_;
            x += v * cos(yaw) * step_time_;
            y += v * sin(yaw) * step_time_;
            trajectory.push_back({x, y, yaw});
        }

        return trajectory;
    }

    double adaptive_heading_weight(const vector<pair<double, double>> &obstacles)
    {
        const double lambda1 = 1.0;
        const double rho1 = 10.0;
        const double safe_distance = 1.0;

        double min_dist = numeric_limits<double>::max();
        for (const auto &[ox, oy] : obstacles)
        {
            double dx = robot_posx - ox;
            double dy = robot_posy - oy;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist < min_dist)
                min_dist = dist;
        }

        double ratio = max(min_dist / safe_distance, 1e-3);
        double adaptive_weight = lambda1 * (log(ratio) / log(rho1));

        if (adaptive_weight < 0)
            adaptive_weight = 0;
        else if (adaptive_weight > lambda1)
            adaptive_weight = lambda1;

        return adaptive_weight;
    }

    double heading_to_goal(const vector<Pose2D> &trajectory)
    {
        const auto &final_pose = trajectory.back();

        double dx = goal_x_ - final_pose.x;
        double dy = goal_y_ - final_pose.y;
        double heading_to_goal = atan2(dy, dx);
        double heading_error = heading_to_goal - final_pose.yaw;

        heading_error = atan2(sin(heading_error), cos(heading_error));
        double normalized_error = heading_error / M_PI;

        return normalized_error;
    }

    double distance_to_goal(const vector<Pose2D> &trajectory)
    {
        const auto &final_pose = trajectory.back();

        double dx = goal_x_ - final_pose.x;
        double dy = goal_y_ - final_pose.y;
        double distance = sqrt(dx * dx + dy * dy);

        const double max_distance = 5.0;

        double normalized_distance = 1.0 - min(distance / max_distance, 1.0);

        return normalized_distance;
    }

    double distance_to_obs(const vector<Pose2D> &trajectory)
    {
        const double collision_radius = 1.0;

        for (const auto &pose : trajectory)
        {
            double dx = pose.x - robot_posx;
            double dy = pose.y - robot_posy;

            double rel_x = cos(-robot_yaw) * dx - sin(-robot_yaw) * dy;
            double rel_y = sin(-robot_yaw) * dx + cos(-robot_yaw) * dy;

            for (const auto &[ox, oy] : obstacle_points_)
            {
                double dist = hypot(rel_x - ox, rel_y - oy);
                if (dist < collision_radius)
                {
                    // RCLCPP_INFO(get_logger(), "Collision in (%.2f, %.2f) near obs (%.2f, %.2f)", rel_x, rel_y, ox, oy);
                    return -0.1; // Penalty for collision
                }
            }
        }

        return 0.0; // Safe
    }

    pair<double, double> get_best_path()
    {
        double best_speed = 0.0, best_turn = 0.0;
        double best_score = -10000.0;

        // Calculate distance to goal
        double error = hypot(goal_x_ - robot_posx, goal_y_ - robot_posy);

        // Use pure pursuit when close to goal (within 0.5m)
        if (error < 0.5)
        {
            // Calculate heading to goal
            double goal_heading = atan2(goal_y_ - robot_posy, goal_x_ - robot_posx);

            // Calculate heading error
            double heading_error = goal_heading - robot_yaw;
            heading_error = atan2(sin(heading_error), cos(heading_error)); // Normalize angle

            // Calculate linear velocity based on distance (slow down as we get closer)
            double speed = std::min(0.3, 0.26 * (error / 0.5));

            // Set minimum speed to ensure we keep moving
            if (error > 0.1)
            {
                speed = std::max(speed, 0.1);
            }
            else
            {
                speed = std::max(speed, 0.02); // Very slow final approach
            }

            // Calculate angular velocity proportional to heading error
            double turn_rate = 1.5 * heading_error;

            // Limit maximum turn rate
            turn_rate = std::min(std::max(turn_rate, -max_turn_), max_turn_);

            return make_pair(speed, turn_rate);
        }

        // Otherwise, use DWA as normal
        double heading_eval = 0;
        double distance_eval = 0;
        double speed_eval = 0;
        double score = 0;
        for (double turn_rate = -max_turn_; turn_rate <= max_turn_; turn_rate += 0.1)
        {
            for (double speed = min_speed_; speed <= max_speed_; speed += 0.01)
            {
                auto trajectory = simulate_trajectory(speed, turn_rate);

                heading_weight = adaptive_heading_weight(obstacle_points_);

                heading_eval = heading_to_goal(trajectory) * heading_weight;
                // distance_eval = distance_to_goal(trajectory) * distance_weight;
                distance_eval = distance_to_obs(trajectory) * distance_weight;
                speed_eval = (speed / max_speed_) * speed_weight;

                score = heading_eval +
                        distance_eval +
                        speed_eval;

                if (score > best_score)
                {
                    best_score = score;
                    best_speed = speed;
                    best_turn = turn_rate;
                }
            }
        }
        RCLCPP_INFO(get_logger(), "v: %.2f, w: %.2f | (%5.2f)(%5.2f)(%5.2f)(%5.2f)", best_speed, best_turn, best_score, heading_eval, distance_eval, speed_eval);

        return make_pair(best_speed, best_turn);
    }

    void movement_loop()
    {
        if (goal_reached_ || !odom_data_ || !scan_data_)
        {
            // Avoid flooding logs: only log occasionally or remove this line if noisy
            // RCLCPP_INFO(get_logger(), "no data!");
            return;
        }

        if (hypot(goal_x_ - robot_posx, goal_y_ - robot_posy) < 0.05 && !goal_reached_)
        {
            goal_reached_ = true;
            RCLCPP_INFO(get_logger(), "Goal reached at (%.2f, %.2f)!", robot_posx, robot_posy);

            // Stop the robot
            geometry_msgs::msg::Twist move_cmd;
            move_cmd.linear.x = 0;
            move_cmd.angular.z = 0;
            cmd_pub_->publish(move_cmd);

            // Log goal reached to CSV
            // ofstream log_file("/home/rohmxx/Documents/dwa_nonholonomic/output.csv", ios::app);
            // if (log_file.is_open())
            // {
            //     rclcpp::Time now = this->now();
            //     double time_sec = now.seconds();

            //     log_file << fixed << setprecision(2)
            //              << time_sec - time_start << "," // time(s)
            //              << "GOAL_REACHED,,"
            //              << robot_posx << "," << robot_posy << "\n";
            //     log_file.close();
            // }
            // else
            // {
            //     RCLCPP_WARN(get_logger(), "Failed to open output.csv for logging.");
            // }

            ask_for_goal();
        }
        else
        {
            auto [speed, turn] = get_best_path();

            geometry_msgs::msg::Twist move_cmd;
            move_cmd.linear.x = speed;
            move_cmd.angular.z = turn;
            cmd_pub_->publish(move_cmd);

            // Append log to CSV
            // ofstream log_file("/home/rohmxx/Documents/dwa_nonholonomic/output.csv", ios::app);
            // if (log_file.is_open())
            // {
            //     rclcpp::Time now = this->now();
            //     double time_sec = now.seconds();

            //     log_file << fixed << setprecision(2)
            //              << time_sec - time_start << ","     // time(s)
            //              << speed << ","        // m/s
            //              << turn << ","         // rad/s
            //              << robot_posx << ","   // x
            //              << robot_posy << "\n"; // y
            //     log_file.close();
            // }
            // else
            // {
            //     RCLCPP_WARN(get_logger(), "Failed to open output.csv for logging.");
            // }
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(make_shared<DWALocalPlanner>());
    rclcpp::shutdown();
    return 0;
}
