#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <vector>
#include "utils.hpp"  // wrapToPi

// RTR (Rotate-Translate-Rotate) PID controller.
// Follows a queue of 2D waypoints. Call computeVelocityCommands() at 20 Hz (every 50 ms).
//
// For each waypoint the controller runs a small state machine:
//   ROTATE_TO_TARGET : turn in place until the robot faces the waypoint
//   TRANSLATE        : drive forward (PID on distance) while correcting heading (PID on bearing)
//   ROTATE_TO_FINAL  : turn in place to the waypoint's theta (only for the last waypoint,
//                      intermediate waypoints hand over directly to the next ROTATE_TO_TARGET)
class RTRController
{
public:
    RTRController() = default;

    // Load new waypoints; skips any already within reach of (current_x, current_y)
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y);

    // Compute and return cmd_vel for the current goal given the robot's current pose.
    // Returns zero twist when there is no active plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta);

    // Runtime tunables (set from controller_node ROS parameters)
    void setSpeedLimits(double max_linear, double max_angular)
    {
        max_linear_speed_  = max_linear;
        max_angular_speed_ = max_angular;
    }
    void setAccelLimits(double max_linear_accel, double max_angular_accel)
    {
        max_linear_accel_  = max_linear_accel;
        max_angular_accel_ = max_angular_accel;
    }
    // If false, every intermediate waypoint is also rotated to its own theta.
    void setRotateOnlyAtFinal(bool v) { rotate_only_at_final_ = v; }

    bool isIdle() const { return !goal_received_; }

private:
    enum class State { ROTATE_TO_TARGET, TRANSLATE, ROTATE_TO_FINAL };

    double goal_x_{0}, goal_y_{0}, goal_theta_{0};
    double segment_start_x_{0}, segment_start_y_{0};
    bool   goal_received_{false};
    State  state_{State::ROTATE_TO_TARGET};
    std::vector<geometry_msgs::msg::Pose2D> goal_queue_;

    static constexpr double dist_thresh_          = 0.03;  // m, position tolerance
    static constexpr double angle_thresh_         = 0.05;  // rad, heading tolerance in place
    static constexpr double realign_thresh_       = 0.60;  // rad, fall back to rotate-in-place
    static constexpr double heading_lock_dist_    = 0.10;  // m, stop steering at the goal this close
    static constexpr double dt_                   = 0.05;  // 50 ms control period
    static constexpr double integral_limit_       = 1.0;
    static constexpr double min_rotate_speed_     = 0.25;  // rad/s, overcomes static friction
    static constexpr double min_translate_speed_  = 0.05;  // m/s

    // PID gains
    static constexpr double Kp_lin = 1.5, Ki_lin = 0.05, Kd_lin = 0.05;
    static constexpr double Kp_ang = 2.5, Ki_ang = 0.05, Kd_ang = 0.10;
    static constexpr double Kp_heading = 2.0;  // heading correction while translating

    // Limits
    double max_linear_speed_{0.3};
    double max_angular_speed_{1.0};
    double max_linear_accel_{0.8};   // m/s^2
    double max_angular_accel_{4.0};  // rad/s^2
    bool   rotate_only_at_final_{true};

    // PID state
    double lin_error_sum_{0}, lin_error_last_{0};
    double ang_error_sum_{0}, ang_error_last_{0};
    bool   first_lin_step_{true}, first_ang_step_{true};

    // Last command (for acceleration limiting)
    double last_v_{0}, last_w_{0};

    double linearPID(double error);
    double angularPID(double error);
    void resetPID();
    void loadNextGoal(double x, double y);
    void startGoal(const geometry_msgs::msg::Pose2D& p, double x, double y);
};
