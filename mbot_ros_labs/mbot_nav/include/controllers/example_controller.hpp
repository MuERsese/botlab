#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <vector>
#include "utils.hpp"

// ExampleController — starter template for implementing a custom controller.
// TODO: Replace the placeholder bodies in example_controller.cpp with your algorithm.
class ExampleController
{
public:
    ExampleController() = default;

    // Load the waypoints for this controller to follow.
    // current_x, current_y: the robot's position at the time the plan is received.
    void setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                 double current_x, double current_y);

    // Compute and return cmd_vel given the robot's current pose.
    // Returns zero twist when there is no active plan.
    geometry_msgs::msg::Twist computeVelocityCommands(double x, double y, double theta);

    // Common interface used by controller_node
    void setSpeedLimits(double max_linear, double max_angular) { max_v_ = max_linear; max_w_ = max_angular; }
    void setAccelLimits(double, double) {}
    void setRotateOnlyAtFinal(bool) {}
    bool isIdle() const { return !has_plan_; }

private:
    std::vector<geometry_msgs::msg::Pose2D> waypoints_;
    bool has_plan_{false};

    double max_v_{0.3}, max_w_{1.0};
    // TODO: Add your controller state variables here.
};
