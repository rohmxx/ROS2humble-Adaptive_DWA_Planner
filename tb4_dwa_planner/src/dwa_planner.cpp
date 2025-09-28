#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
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
#include <algorithm>

using namespace std;

class DWALocalPlanner : public rclcpp::Node
{
public:
    double heading_weight = 0.0;
    double distance_weight = 1.0;
    double speed_weight = 0.0;
    // double avoidcollision_weight = 10000.0;

    struct Pose2D
    {
        double x;
        double y;
        double yaw;
    };

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr goal_status_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    nav_msgs::msg::Odometry::SharedPtr odom_data_;
    sensor_msgs::msg::LaserScan::SharedPtr scan_data_;
    vector<pair<double, double>> obstacle_points_;
    std::vector<Pose2D> global_path_;

    double robot_posx = 0.0, robot_posy = 0.0, robot_yaw = 0.0, goal_x_ = 0.0, goal_y_ = 0.0;
    bool goal_reached_ = false;
    double min_speed_ = 0.0, max_speed_ = 0.46, max_turn_ = 1.0, step_time_ = 0.01;

    double time_start = 0;
    double target_time_ = 0.0;         // Target time to reach goal in seconds
    rclcpp::Time goal_start_time_;     // When the current goal started
    bool tracking_ = false;            // true when a goal is active/executing
    double total_distance_ = 0.0;      // accumulated distance while tracking
    rclcpp::Time start_time_;          // start time for tracking
    bool last_position_valid_ = false; // whether last_position_x_/y_ is valid
    double last_position_x_ = 0.0;
    double last_position_y_ = 0.0;
    // ------------------------

    DWALocalPlanner() : Node("dwa_planner")
    {
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, bind(&DWALocalPlanner::odom_callback, this, placeholders::_1));
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, bind(&DWALocalPlanner::scan_callback, this, placeholders::_1));
        goal_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
            "/navigate_to_pose/_action/status", 10, bind(&DWALocalPlanner::goal_status_callback, this, placeholders::_1));
        path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            "/captured_path", 10, std::bind(&DWALocalPlanner::path_callback, this, std::placeholders::_1));

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        step_time_ = 0.05;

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
        // cout << "Enter goal X: ";
        // cin >> goal_x_;
        // cout << "Enter goal Y: ";
        // cin >> goal_y_;
        // cout << "Enter target time (seconds): ";
        // cin >> target_time_;
        // goal_reached_ = false;
        // goal_start_time_ = this->now();
        // RCLCPP_INFO(get_logger(), "Goal set: (%.2f, %.2f) with target time %.2f seconds",
        //             goal_x_, goal_y_, target_time_);

        if (global_path_.empty())
        {
            return;
        }

        const Pose2D &goal_pose = global_path_.back();

        goal_x_ = goal_pose.x;
        goal_y_ = goal_pose.y;
        goal_reached_ = false;
        goal_start_time_ = this->now();
        tracking_ = true;

        RCLCPP_INFO(get_logger(), "Goal set from global path: (%.2f, %.2f)",
                    goal_x_, goal_y_);
    }

    // Calculate time remaining to reach goal
    double get_time_remaining()
    {
        if (target_time_ <= 0.0)
            return 0.0;

        rclcpp::Time now = this->now();
        double elapsed = 0;
        // double elapsed = (now - goal_start_time_).seconds();
        double remaining = target_time_ - elapsed;

        return (remaining > 0.0) ? remaining : 0.0;
    }

    void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        global_path_.clear();

        for (const auto &pose_stamped : msg->poses)
        {
            Pose2D p;
            p.x = pose_stamped.pose.position.x;
            p.y = pose_stamped.pose.position.y;

            // Convert quaternion to yaw
            tf2::Quaternion q(
                pose_stamped.pose.orientation.x,
                pose_stamped.pose.orientation.y,
                pose_stamped.pose.orientation.z,
                pose_stamped.pose.orientation.w);
            tf2::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);
            p.yaw = yaw;

            global_path_.push_back(p);
        }

        RCLCPP_INFO(this->get_logger(), "Received path with %zu points", global_path_.size());
        // for (size_t i = 0; i < global_path_.size(); ++i)
        // {
        //     RCLCPP_INFO(this->get_logger(), "Point %zu: (x=%.2f, y=%.2f, yaw=%.2f rad)",
        //                 i, global_path_[i].x, global_path_[i].y, global_path_[i].yaw);
        // }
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

    // ---------------- Triangular Membership ----------------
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

    // ---------------- Fuzzification ----------------
    void fuzzifyGD(double gd, double *O, double *PS, double *PM, double *PB, double *PH)
    {
        *O = triangular(gd, 0.0, 0.0, 2.0);
        *PS = triangular(gd, 1.0, 3.0, 5.0);
        *PM = triangular(gd, 2.0, 5.0, 8.0);
        *PB = triangular(gd, 5.0, 7.0, 9.0);
        *PH = triangular(gd, 8.0, 10.0, 10.0);
    }

    void fuzzifyOD(double od, double *O, double *PS, double *PM, double *PB, double *PH)
    {
        *O = triangular(od, 0.0, 0.0, 1.0);
        *PS = triangular(od, 0.0, 1.0, 2.0);
        *PM = triangular(od, 1.0, 1.0, 3.0);
        *PB = triangular(od, 2.0, 3.5, 5.0);
        *PH = triangular(od, 4.0, 6.0, 6.0);
    }

    // ---------------- Linguistic to crisp value ----------------
    double fuzzyOutputValue(const char *label)
    {
        if (strcmp(label, "O") == 0)
            return 0.0;
        if (strcmp(label, "PS") == 0)
            return 0.25;
        if (strcmp(label, "PM") == 0)
            return 0.5;
        if (strcmp(label, "PB") == 0)
            return 0.75;
        if (strcmp(label, "PH") == 0)
            return 1.0;
        return 0.0; // default
    }

    // ---------------- Rule Base (Beta) ----------------
    const char *betaRule(const char *gd, const char *od)
    {
        static const char *labels[] = {"O", "PS", "PM", "PB", "PH"};

        // Rule table for β (from Table 1)
        static const char *betaTable[5][5] = {
            {"PS", "PS", "O", "O", "O"},    // Gd=O
            {"PM", "PS", "PS", "O", "O"},   // Gd=PS
            {"PB", "PM", "PS", "PS", "O"},  // Gd=PM
            {"PH", "PB", "PM", "PS", "PS"}, // Gd=PB
            {"PH", "PH", "PB", "PM", "PS"}  // Gd=PH
        };

        int i = -1, j = -1;
        for (int k = 0; k < 5; k++)
        {
            if (strcmp(gd, labels[k]) == 0)
                i = k;
            if (strcmp(od, labels[k]) == 0)
                j = k;
        }
        if (i == -1 || j == -1)
            return "O"; // default safe
        return betaTable[i][j];
    }

    // ---------------- Rule Base (Gamma) ----------------
    const char *gammaRule(const char *gd, const char *od)
    {
        static const char *labels[] = {"O", "PS", "PM", "PB", "PH"};

        // Rule table for γ (from Table 2)
        static const char *gammaTable[5][5] = {
            {"O", "O", "O", "O", "PS"},    // Gd=O
            {"O", "O", "O", "PS", "PM"},   // Gd=PS
            {"O", "O", "PS", "PM", "PB"},  // Gd=PM
            {"O", "PS", "PM", "PB", "PH"}, // Gd=PB
            {"PS", "PS", "PM", "PB", "PH"} // Gd=PH
        };

        int i = -1, j = -1;
        for (int k = 0; k < 5; k++)
        {
            if (strcmp(gd, labels[k]) == 0)
                i = k;
            if (strcmp(od, labels[k]) == 0)
                j = k;
        }
        if (i == -1 || j == -1)
            return "O"; // default safe
        return gammaTable[i][j];
    }

    // ---------------- Main fuzzy evaluation ----------------
    void fuzzyEvaluate(double gd, double od, double *beta, double *gamma)
    {
        double gdO, gdPS, gdPM, gdPB, gdPH;
        double odO, odPS, odPM, odPB, odPH;

        fuzzifyGD(gd, &gdO, &gdPS, &gdPM, &gdPB, &gdPH);
        fuzzifyOD(od, &odO, &odPS, &odPM, &odPB, &odPH);

        // pick max membership label for GD
        const char *gdLabel = "O";
        double maxGD = gdO;
        if (gdPS > maxGD)
        {
            gdLabel = "PS";
            maxGD = gdPS;
        }
        if (gdPM > maxGD)
        {
            gdLabel = "PM";
            maxGD = gdPM;
        }
        if (gdPB > maxGD)
        {
            gdLabel = "PB";
            maxGD = gdPB;
        }
        if (gdPH > maxGD)
        {
            gdLabel = "PH";
            maxGD = gdPH;
        }

        // pick max membership label for OD
        const char *odLabel = "O";
        double maxOD = odO;
        if (odPS > maxOD)
        {
            odLabel = "PS";
            maxOD = odPS;
        }
        if (odPM > maxOD)
        {
            odLabel = "PM";
            maxOD = odPM;
        }
        if (odPB > maxOD)
        {
            odLabel = "PB";
            maxOD = odPB;
        }
        if (odPH > maxOD)
        {
            odLabel = "PH";
            maxOD = odPH;
        }

        // apply rules
        const char *betaLabel = betaRule(gdLabel, odLabel);
        const char *gammaLabel = gammaRule(gdLabel, odLabel);

        *beta = fuzzyOutputValue(betaLabel);
        *gamma = fuzzyOutputValue(gammaLabel);
    }

    double compute_near_obs_distance()
    {
        double min_dist = std::numeric_limits<double>::max();

        for (const auto &[ox, oy] : obstacle_points_)
        {
            double dx = robot_posx - ox;
            double dy = robot_posy - oy;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist < min_dist)
                min_dist = dist;
        }

        return min_dist;
    }

    double compute_remaining_path_length()
    {
        // Step 1: find nearest point index in path
        size_t closest_idx = 0;
        double min_dist = std::numeric_limits<double>::max();

        for (size_t i = 0; i < global_path_.size(); i++)
        {
            double dx = robot_posx - global_path_[i].x;
            double dy = robot_posy - global_path_[i].y;
            double dist = std::hypot(dx, dy);
            if (dist < min_dist)
            {
                min_dist = dist;
                closest_idx = i;
            }
        }

        // Step 2: accumulate distance from closest point to goal
        double length = 0.0;
        for (size_t i = closest_idx; i + 1 < global_path_.size(); i++)
        {
            double dx = global_path_[i + 1].x - global_path_[i].x;
            double dy = global_path_[i + 1].y - global_path_[i].y;
            length += std::hypot(dx, dy);
        }

        return length;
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
        const double rho1 = 5.0;
        const double safe_distance = 0.5;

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

    int find_closest_path_point(const Pose2D &pose)
    {
        int closest_idx = 0;
        double min_dist = std::numeric_limits<double>::max();

        for (int i = 0; i < (int)global_path_.size(); i++)
        {
            double dx = pose.x - global_path_[i].x;
            double dy = pose.y - global_path_[i].y;
            double dist = std::hypot(dx, dy);
            if (dist < min_dist)
            {
                min_dist = dist;
                closest_idx = i;
            }
        }
        return closest_idx;
    }

    double heading_to_path(const Pose2D &end_pose, int path_idx)
    {
        // Desired direction along the path
        double dx = global_path_[path_idx + 1].x - global_path_[path_idx].x;
        double dy = global_path_[path_idx + 1].y - global_path_[path_idx].y;
        double path_heading = std::atan2(dy, dx);

        // Heading error
        double heading_error = path_heading - end_pose.yaw;
        heading_error = std::atan2(std::sin(heading_error), std::cos(heading_error)); // normalize to [-pi,pi]

        double normalized_error = std::fabs(heading_error) / M_PI;

        // ---- Debug print ----
        // RCLCPP_INFO(this->get_logger(),
        //             "PathIdx=%d | Path(x=%.2f, y=%.2f, yaw=%.2f rad) "
        //             "EndPoseYaw=%.2f rad | HeadingErr=%.2f rad | Norm=%.2f",
        //             path_idx,
        //             global_path_[path_idx].x, global_path_[path_idx].y, global_path_[path_idx].yaw,
        //             end_pose.yaw,
        //             heading_error,
        //             normalized_error);

        return normalized_error;
    }

    double distance_to_path(const Pose2D &end_pose, int path_idx)
    {
        double dx = end_pose.x - global_path_[path_idx].x;
        double dy = end_pose.y - global_path_[path_idx].y;
        return std::hypot(dx, dy);
    }

    double distance_to_obs(const vector<Pose2D> &trajectory)
    {
        const double collision_radius = 0.5;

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
                    return -1.0; // Penalty for collision
                }
            }
        }
        return 0.0; // Safe
    }

    double compute_time_factor(double t_total, double t_remaining, double c)
    {
        if (t_total <= 0.0)
            return 0.0;

        double x = (t_total - t_remaining) / t_total; // progress ratio
        double exponent = -c * x;
        double value = 1.0 * (1.0 / (1.0 + std::exp(exponent)));
        return value;
    }

    pair<double, double> get_best_path()
    {
        double best_speed = 0.0, best_turn = 0.0;
        double best_score = -numeric_limits<double>::infinity();

        double error = hypot(goal_x_ - robot_posx, goal_y_ - robot_posy);
        double time_remaining = get_time_remaining();

        static double alpha = 0;
        static double beta = 0;
        static double gamma = 0;
        static double heading_eval = 0;
        static double distance_eval = 0;
        static double speed_eval = 0;
        static double collision_eval = 0;
        static double time_factor = 0;
        static double score = 0;

        double gd = compute_remaining_path_length();
        double od = compute_near_obs_distance();

        // constrain to safe ranges
        if (gd < 0.0001)
            gd = 0.0001;
        else if (gd > 9.999)
            gd = 9.999;

        if (od < 0.0001)
            od = 0.0001;
        else if (od > 5.999)
            od = 5.999;

        fuzzyEvaluate(gd, od, &beta, &gamma);

        if (error < 0.5)
        {
            double goal_heading = atan2(goal_y_ - robot_posy, goal_x_ - robot_posx);
            double heading_error = goal_heading - robot_yaw;
            heading_error = atan2(sin(heading_error), cos(heading_error));

            double speed = std::min(0.3, 0.26 * (error / 0.5));
            best_speed = (error > 0.1) ? std::max(speed, 0.1) : std::max(speed, 0.02);

            double turn_rate = 1.0 * heading_error;
            // Manual implementation of clamp to avoid std::clamp compatibility issues
            best_turn = std::min(std::max(turn_rate, -max_turn_), max_turn_);
        }
        else
        {
            alpha = 0;
            heading_eval = 0;
            distance_eval = 0;
            speed_eval = 0;
            collision_eval = 0;
            time_factor = 0;
            score = 0;
            for (double turn_rate = -max_turn_; turn_rate <= max_turn_; turn_rate += 0.1)
            {
                for (double speed = min_speed_; speed <= max_speed_; speed += 0.01)
                {
                    auto trajectory = simulate_trajectory(speed, turn_rate);
                    int path_idx = find_closest_path_point(trajectory.back());

                    alpha = adaptive_heading_weight(obstacle_points_);
                    heading_eval = -heading_to_path(trajectory.back(), path_idx) * alpha;
                    distance_eval = -distance_to_path(trajectory.back(), path_idx) * beta;
                    speed_eval = (speed / max_speed_) * gamma;
                    collision_eval = distance_to_obs(trajectory) * 1000.0;
                    if(collision_eval < 0)
                    {
                        break;
                    }
                    // time_factor = compute_time_factor(target_time_, time_remaining, 1);

                    score = heading_eval +
                            distance_eval +
                            collision_eval +
                            speed_eval;

                    if (score > best_score)
                    {
                        best_score = score;
                        best_speed = speed;
                        best_turn = turn_rate;
                    }
                }
            }
        }
        RCLCPP_INFO(get_logger(), "v:%5.2f, w:%5.2f\nGD (%6.2f) - OD (%6.2f)\nAlpha (%5.2f)\nBeta (%5.2f)\nGamma (%5.2f)",
                    best_speed, best_turn,
                    gd, od,
                    alpha,
                    beta,
                    gamma);

        return make_pair(best_speed, best_turn);
    }

    void movement_loop()
    {
        if (goal_reached_ || !odom_data_ || !scan_data_ || global_path_.empty())
        {
            return;
        }

        if (hypot(goal_x_ - robot_posx, goal_y_ - robot_posy) < 0.05 && !goal_reached_)
        {
            goal_reached_ = true;
            rclcpp::Time now = this->now();
            // double time_taken = (now - goal_start_time_).seconds();
            double time_taken = 0;

            RCLCPP_INFO(get_logger(), "Goal reached at (%.2f, %.2f)!", robot_posx, robot_posy);
            RCLCPP_INFO(get_logger(), "Time taken: %.2f seconds (target: %.2f seconds)",
                        time_taken, target_time_);

            geometry_msgs::msg::Twist move_cmd;
            move_cmd.linear.x = 0;
            move_cmd.angular.z = 0;
            cmd_pub_->publish(move_cmd);

            ask_for_goal();
        }
        else
        {
            auto [speed, turn] = get_best_path();
            geometry_msgs::msg::Twist move_cmd;
            move_cmd.linear.x = speed;
            move_cmd.angular.z = turn;
            cmd_pub_->publish(move_cmd);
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