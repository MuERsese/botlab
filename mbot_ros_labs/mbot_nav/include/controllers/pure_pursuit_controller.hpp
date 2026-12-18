#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <vector>
#include "utils.hpp"

// Pure Pursuit controller — geometric path tracker.
// Call computeVelocityCommands() at ~20 Hz. All waypoints are in the world frame.
class PurePursuitController
{
public:
    PurePursuitController() = default;

    // Load the full path. Unlike RTR, Pure Pursuit needs the entire path at once.
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y);

    // Compute and return cmd_vel toward the lookahead point on the path.
    // Returns zero twist when there is no active plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta);

    void setSpeedLimits(double max_linear, double max_angular)
    {
        linear_speed        = max_linear;
        angular_speed_limit = max_angular;
    }
    void setAccelLimits(double max_linear_accel, double max_angular_accel)
    {
        linear_accel_limit  = max_linear_accel;
        angular_accel_limit = max_angular_accel;
    }
    void setRotateOnlyAtFinal(bool) {}
    bool isIdle() const { return path_.empty(); }

    // Tunable parameters
    double lookahead_distance  = 0.3;   // meters — how far ahead to steer toward
    double linear_speed        = 0.15;  // m/s — constant forward speed
    double angular_speed_limit = 1.0;   // rad/s — cap on angular velocity
    double goal_threshold      = 0.05;   // meters — position tolerance for final goal
    double heading_threshold   = 0.1;   // rad   — heading tolerance for final goal
    double angular_gain        = 2.0;   // P gain for final heading correction
    double slowdown_distance   = 0.4;   // m — start slowing down this close to the final goal
    double min_linear_speed    = 0.05;  // m/s
    double max_curvature_speed = 1.5;   // rad/s budget used to slow down in tight turns
    double linear_accel_limit  = 0.8;   // m/s^2
    double angular_accel_limit = 4.0;   // rad/s^2

private:
    std::vector<geometry_msgs::msg::Pose2D> path_;
    double prev_x_{0}, prev_y_{0};   // start of the segment currently tracked
    bool   final_rotate_{false};
    double last_v_{0}, last_w_{0};

    static constexpr double dt_ = 0.05;

    // Find and return the lookahead point; pops passed waypoints from path_.
    // Returns false only when one waypoint remains (handled by goal check).
    bool findLookaheadPoint(double x, double y, double& lx, double& ly);
};
