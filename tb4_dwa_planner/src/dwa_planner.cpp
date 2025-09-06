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
#include <algorithm>

using namespace std;

class DWALocalPlanner : public rclcpp::Node
{
public:
    double heading_weight = 0.0;
    double distance_weight = 1.0;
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
    double min_speed_ = 0.0, max_speed_ = 0.46, max_turn_ = 2.0, step_time_ = 0.05;
    struct Pose2D
    {
        double x;
        double y;
        double yaw;
    };

    double time_start = 0;
    double target_time_ = 0.0;     // Target time to reach goal in seconds
    rclcpp::Time goal_start_time_; // When the current goal started

    // --- Tracking members ---
    bool tracking_ = false;            // true when a goal is active/executing
    double total_distance_ = 0.0;      // accumulated distance while tracking
    rclcpp::Time start_time_;          // start time for tracking
    bool last_position_valid_ = false; // whether last_position_x_/y_ is valid
    double last_position_x_ = 0.0;
    double last_position_y_ = 0.0;
    // ------------------------

    // --- FUZZY LOGIC DEFINITIONS ---

    // FIXED #1: Replaced triangular with gaussian to match the images.
    // A Gaussian membership function defined by its center (c) and standard deviation (sigma).
    double gaussian(double x, double c, double sigma)
    {
        return exp(-0.5 * pow((x - c) / sigma, 2));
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
    // FIXED #1: Updated to use gaussian functions with parameters estimated from the plot.
    FuzzyOD fuzzifyOD(double od)
    {
        FuzzyOD m;
        m.O = gaussian(od, 0.0, 0.9);
        m.PS = gaussian(od, 2.5, 0.6);
        m.PM = gaussian(od, 5.0, 0.7);
        m.PB = gaussian(od, 7.5, 0.6);
        m.PH = gaussian(od, 10.0, 0.9);
        return m;
    }

    // Fuzzification for Goal Distance (0–20 m)
    // FIXED #1: Updated to use gaussian functions with parameters estimated from the plot.
    // Note: The plot for GD labels the second term "NS", but the rule tables use "PS".
    // We will stick with "PS" to match the rules.
    FuzzyGD fuzzifyGD(double gd)
    {
        FuzzyGD m;
        m.O = gaussian(gd, 0.0, 1.5);
        m.PS = gaussian(gd, 5.0, 1.2);  // Peak is at 5.0 in the diagram
        m.PM = gaussian(gd, 10.0, 1.2); // Peak is at 10.0 in the diagram
        m.PB = gaussian(gd, 15.0, 1.2); // Peak is at 15.0 in the diagram
        m.PH = gaussian(gd, 20.0, 1.5);
        return m;
    }

    // ---------------- FUZZY OUTPUTS ----------------
    // FIXED #3: Added a comment to clarify the output method.
    // These are singleton output values for defuzzification using the Weighted Average method.
    // This is a practical simplification of the full fuzzy output sets shown in the diagrams.
    map<string, double> outputValues = {
        {"O", 0.0},   // Zero
        {"PS", 0.25}, // Positive Small
        {"PM", 0.5},  // Positive Medium
        {"PB", 0.75}, // Positive Big
        {"PH", 1.0}   // Positive High
    };

    // ---------------- RULE BASE ----------------
    // Rule bases for Beta (distance weight) and Gamma (speed weight)
    // The betaRuleBase was already correct.
    map<pair<string, string>, string> betaRuleBase = {
        // Rules with OD="O" (very close obstacle)
        {{"O", "O"}, "PS"},  // Was "O", changed to "PS"
        {{"O", "PS"}, "PS"}, // Was "O", changed to "PS"
        {{"O", "PM"}, "PM"}, // Was "O", changed to "PM"
        {{"O", "PB"}, "PM"}, // Was "O", changed to "PM"
        {{"O", "PH"}, "PB"}, // Was "PS", changed to "PB"
        // Rules with OD="PS" (somewhat close obstacle)
        {{"PS", "O"}, "PS"},  // Was "O", changed to "PS"
        {{"PS", "PS"}, "PS"}, // Was "O", changed to "PS"
        {{"PS", "PM"}, "PM"}, // Was "O", changed to "PM"
        {{"PS", "PB"}, "PB"}, // Was "PS", changed to "PB"
        {{"PS", "PH"}, "PH"}, // Was "PM", changed to "PH"
        // Rules with OD="PM" (medium distance obstacle)
        {{"PM", "O"}, "O"},   // Keep as "O"
        {{"PM", "PS"}, "PS"}, // Was "O", changed to "PS"
        {{"PM", "PM"}, "PM"}, // Was "PS", changed to "PM"
        {{"PM", "PB"}, "PB"}, // Was "PM", changed to "PB"
        {{"PM", "PH"}, "PH"}, // Was "PB", changed to "PH"
        // Rules with OD="PB" (far obstacle)
        {{"PB", "O"}, "O"},   // Keep as "O"
        {{"PB", "PS"}, "PS"}, // Keep as "PS"
        {{"PB", "PM"}, "PM"}, // Keep as "PM"
        {{"PB", "PB"}, "PB"}, // Keep as "PB"
        {{"PB", "PH"}, "PH"}, // Keep as "PH"
        // Rules with OD="PH" (very far obstacle)
        {{"PH", "O"}, "PS"},  // Keep as "PS"
        {{"PH", "PS"}, "PM"}, // Keep as "PM"
        {{"PH", "PM"}, "PB"}, // Keep as "PB"
        {{"PH", "PB"}, "PH"}, // Keep as "PH"
        {{"PH", "PH"}, "PH"}  // Keep as "PH"
    };

    // FIXED #2: Corrected the entire gammaRuleBase to match Tabel 3.3
    // The key is in the format {Od, Gd}
    map<pair<string, string>, string> gammaRuleBase = {
        // Column Od = O
        {{"O", "O"}, "PS"},
        {{"O", "PS"}, "PM"},
        {{"O", "PM"}, "PB"},
        {{"O", "PB"}, "PH"},
        {{"O", "PH"}, "PH"},
        // Column Od = PS
        {{"PS", "O"}, "PS"},
        {{"PS", "PS"}, "PS"},
        {{"PS", "PM"}, "PM"},
        {{"PS", "PB"}, "PB"},
        {{"PS", "PH"}, "PH"},
        // Column Od = PM
        {{"PM", "O"}, "O"},
        {{"PM", "PS"}, "PS"},
        {{"PM", "PM"}, "PS"},
        {{"PM", "PB"}, "PM"},
        {{"PM", "PH"}, "PB"},
        // Column Od = PB
        {{"PB", "O"}, "O"},
        {{"PB", "PS"}, "O"},
        {{"PB", "PM"}, "PS"},
        {{"PB", "PB"}, "PS"},
        {{"PB", "PH"}, "PM"},
        // Column Od = PH
        {{"PH", "O"}, "O"},
        {{"PH", "PS"}, "O"},
        {{"PH", "PM"}, "O"},
        {{"PH", "PB"}, "PS"},
        {{"PH", "PH"}, "PS"}};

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
        cout << "Enter target time (seconds): ";
        cin >> target_time_;
        goal_reached_ = false;
        goal_start_time_ = this->now();
        RCLCPP_INFO(get_logger(), "Goal set: (%.2f, %.2f) with target time %.2f seconds",
                    goal_x_, goal_y_, target_time_);
    }

    // Calculate time remaining to reach goal
    double get_time_remaining()
    {
        if (target_time_ <= 0.0)
            return 0.0;

        rclcpp::Time now = this->now();
        double elapsed = (now - goal_start_time_).seconds();
        double remaining = target_time_ - elapsed;

        return (remaining > 0.0) ? remaining : 0.0;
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

    pair<double, double> fuzzyInference(double od, double gd)
    {
        FuzzyOD odM = fuzzifyOD(od);
        FuzzyGD gdM = fuzzifyGD(gd);

        // Collect all memberships
        map<string, double> odSet = {{"O", odM.O}, {"PS", odM.PS}, {"PM", odM.PM}, {"PB", odM.PB}, {"PH", odM.PH}};
        map<string, double> gdSet = {{"O", gdM.O}, {"PS", gdM.PS}, {"PM", gdM.PM}, {"PB", gdM.PB}, {"PH", gdM.PH}};

        vector<pair<double, string>> beta_results;
        vector<pair<double, string>> gamma_results;

        // Iterate over all combinations (25 rules each)
        for (auto const &[od_key, od_val] : odSet)
        {
            for (auto const &[gd_key, gd_val] : gdSet)
            {
                double mu = min(od_val, gd_val); // AND operator
                if (mu > 0)
                {
                    // Apply Beta rule
                    auto betaKey = make_pair(od_key, gd_key);
                    if (betaRuleBase.count(betaKey))
                        beta_results.push_back({mu, betaRuleBase.at(betaKey)});

                    // Apply Gamma rule
                    auto gammaKey = make_pair(od_key, gd_key);
                    if (gammaRuleBase.count(gammaKey))
                        gamma_results.push_back({mu, gammaRuleBase.at(gammaKey)});
                }
            }
        }

        // Defuzzification (weighted average)
        double numB = 0, denB = 0, numG = 0, denG = 0;
        for (auto const &b : beta_results)
        {
            numB += b.first * outputValues.at(b.second);
            denB += b.first;
        }
        for (auto const &g : gamma_results)
        {
            numG += g.first * outputValues.at(g.second);
            denG += g.first;
        }

        double beta = (denB == 0 ? 0 : numB / denB);
        double gamma = (denG == 0 ? 0 : numG / denG);

        return {beta, gamma};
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
        double distance = hypot(goal_x_ - final_pose.x, goal_y_ - final_pose.y);
        const double max_distance = 5.0;
        double normalized_distance = 1.0 - min(distance / max_distance, 1.0);
        return distance;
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
        static double heading_eval = 0;
        static double distance_eval = 0;
        static double speed_eval = 0;
        static double collision_eval = 0;
        static double time_factor = 0;
        static double score = 0;

        double od = 10.0;
        if (!obstacle_points_.empty())
        {
            for (const auto &[ox, oy] : obstacle_points_)
            {
                double dist = hypot(ox, oy);
                if (dist < od)
                {
                    od = dist;
                }
            }
        }

        double gd = hypot(goal_x_ - robot_posx, goal_y_ - robot_posy);

        auto [beta, gamma] = fuzzyInference(od, gd);

        if (error < 1)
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

                    alpha = adaptive_heading_weight(obstacle_points_);
                    heading_eval = -heading_to_goal(trajectory) * alpha;
                    distance_eval = -distance_to_goal(trajectory) * 1.0;
                    collision_eval = distance_to_obs(trajectory) * 1000.0;
                    speed_eval = (speed / max_speed_) * gamma;
                    time_factor = compute_time_factor(target_time_, time_remaining, 1);

                    score = heading_eval +
                            distance_eval +
                            collision_eval +
                            speed_eval +
                            time_factor;

                    if (score > best_score)
                    {
                        best_score = score;
                        best_speed = speed;
                        best_turn = turn_rate;
                    }
                }
            }
        }
        RCLCPP_INFO(get_logger(), "v:%.2f, w:%.2f \nScore (%5.2f)\nAlpha (%5.2f) Heading (%5.2f)\nBeta (%5.2f) Dist (%5.2f)\nGamma (%5.2f) Speed (%5.2f)\nTime Factor (%5.2f) Remaining %.2f s",
                    best_speed, best_turn,
                    best_score,
                    alpha, -heading_eval,
                    beta, -distance_eval,
                    gamma, speed_eval,
                    time_factor, time_remaining);

        return make_pair(best_speed, best_turn);
    }

    void movement_loop()
    {
        if (goal_reached_ || !odom_data_ || !scan_data_)
        {
            return;
        }

        if (hypot(goal_x_ - robot_posx, goal_y_ - robot_posy) < 0.05 && !goal_reached_)
        {
            goal_reached_ = true;
            rclcpp::Time now = this->now();
            double time_taken = (now - goal_start_time_).seconds();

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