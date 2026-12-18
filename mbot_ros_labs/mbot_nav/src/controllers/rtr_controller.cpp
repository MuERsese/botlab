#include "controllers/rtr_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>  // std::clamp
#include <cmath>

namespace {
inline double sign(double v) { return (v > 0.0) - (v < 0.0); }

// Limit how fast |cmd| may grow; slowing down is always allowed immediately.
inline double rampLimit(double target, double last, double max_step)
{
    if (std::fabs(target) <= std::fabs(last) || sign(target) != sign(last)) {
        // decelerating or reversing: allow the decrease, but limit any growth past zero
        if (sign(target) != sign(last) && std::fabs(target) > max_step) {
            return sign(target) * max_step;
        }
        return target;
    }
    return std::clamp(target, last - max_step, last + max_step);
}
}  // namespace

void RTRController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                            double current_x, double current_y)
{
    if (waypoints.empty()) {
        goal_queue_.clear();
        goal_received_ = false;
        return;
    }

    goal_queue_.clear();
    for (const auto& p : waypoints) goal_queue_.push_back(p);

    // Skip waypoints already within reach (but always keep the last one so that the
    // final heading is still honored)
    while (goal_queue_.size() > 1) {
        const auto& front = goal_queue_.front();
        double dx = front.x - current_x;
        double dy = front.y - current_y;
        if (std::sqrt(dx*dx + dy*dy) < dist_thresh_) {
            goal_queue_.erase(goal_queue_.begin());
        } else {
            break;
        }
    }

    auto first = goal_queue_.front();
    goal_queue_.erase(goal_queue_.begin());
    startGoal(first, current_x, current_y);
}

void RTRController::startGoal(const geometry_msgs::msg::Pose2D& p, double x, double y)
{
    goal_x_          = p.x;
    goal_y_          = p.y;
    goal_theta_      = p.theta;
    segment_start_x_ = x;
    segment_start_y_ = y;
    goal_received_   = true;
    state_           = State::ROTATE_TO_TARGET;
    resetPID();
}

double RTRController::linearPID(double error)
{
    lin_error_sum_ = std::clamp(lin_error_sum_ + error * dt_, -integral_limit_, integral_limit_);
    double deriv = first_lin_step_ ? 0.0 : (error - lin_error_last_) / dt_;
    first_lin_step_ = false;
    lin_error_last_ = error;
    return Kp_lin * error + Ki_lin * lin_error_sum_ + Kd_lin * deriv;
}

double RTRController::angularPID(double error)
{
    ang_error_sum_ = std::clamp(ang_error_sum_ + error * dt_, -integral_limit_, integral_limit_);
    double deriv = first_ang_step_ ? 0.0 : wrapToPi(error - ang_error_last_) / dt_;
    first_ang_step_ = false;
    ang_error_last_ = error;
    return Kp_ang * error + Ki_ang * ang_error_sum_ + Kd_ang * deriv;
}

geometry_msgs::msg::Twist RTRController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (!goal_received_) {
        last_v_ = last_w_ = 0.0;
        return cmd;
    }

    double dx           = goal_x_ - x;
    double dy           = goal_y_ - y;
    double target_angle = std::atan2(dy, dx);
    double dist_error   = std::sqrt(dx*dx + dy*dy);
    double angle_error  = wrapToPi(target_angle - theta);

    double v = 0.0, w = 0.0;

    // Called when the robot reached the waypoint position.
    auto onPositionReached = [&]() {
        if (rotate_only_at_final_ && !goal_queue_.empty()) {
            loadNextGoal(x, y);
        } else {
            state_ = State::ROTATE_TO_FINAL;
            resetPID();
        }
    };

    if (state_ == State::ROTATE_TO_TARGET) {
        // STATE 1: rotate toward target
        if (dist_error < dist_thresh_) {
            onPositionReached();
        } else if (std::fabs(angle_error) < angle_thresh_) {
            state_ = State::TRANSLATE;
            segment_start_x_ = x;
            segment_start_y_ = y;
            resetPID();
        } else {
            w = angularPID(angle_error);
            if (std::fabs(w) < min_rotate_speed_) w = sign(angle_error) * min_rotate_speed_;
        }
    }

    if (state_ == State::TRANSLATE) {
        // STATE 2: drive forward with heading correction
        // Progress is measured along the segment direction so that a small lateral
        // offset does not make the robot circle around the goal.
        double sx = goal_x_ - segment_start_x_;
        double sy = goal_y_ - segment_start_y_;
        double seg_len = std::hypot(sx, sy);
        double along = dist_error;
        if (seg_len > 1e-6) along = (dx * sx + dy * sy) / seg_len;

        if (dist_error < dist_thresh_ || along < dist_thresh_) {
            onPositionReached();
        } else if (std::fabs(angle_error) > realign_thresh_ && dist_error > heading_lock_dist_) {
            // Drifted too far off course: stop and re-align
            state_ = State::ROTATE_TO_TARGET;
            resetPID();
            w = angularPID(angle_error);
        } else {
            v = linearPID(along);
            // Slow down when not well aligned
            v *= std::max(0.0, std::cos(angle_error));
            if (v < min_translate_speed_) v = min_translate_speed_;
            // Heading correction only when the bearing is still well defined
            if (dist_error > heading_lock_dist_) {
                w = Kp_heading * angle_error;
            }
        }
    }

    if (state_ == State::ROTATE_TO_FINAL) {
        // STATE 3: rotate to final orientation
        double final_error = wrapToPi(goal_theta_ - theta);
        if (std::fabs(final_error) < angle_thresh_) {
            v = 0.0;
            w = 0.0;
            loadNextGoal(x, y);
        } else {
            v = 0.0;
            w = angularPID(final_error);
            if (std::fabs(w) < min_rotate_speed_) w = sign(final_error) * min_rotate_speed_;
        }
    }

    // Acceleration limits (smooth starts reduce wheel slip, which keeps odometry accurate)
    v = rampLimit(v, last_v_, max_linear_accel_ * dt_);
    w = rampLimit(w, last_w_, max_angular_accel_ * dt_);

    // Safety limits
    cmd.linear.x  = std::clamp(v, -max_linear_speed_, max_linear_speed_);
    cmd.angular.z = std::clamp(w, -max_angular_speed_, max_angular_speed_);
    last_v_ = cmd.linear.x;
    last_w_ = cmd.angular.z;
    return cmd;
}

void RTRController::resetPID()
{
    lin_error_sum_ = lin_error_last_ = 0.0;
    ang_error_sum_ = ang_error_last_ = 0.0;
    first_lin_step_ = first_ang_step_ = true;
}

void RTRController::loadNextGoal(double x, double y)
{
    if (!goal_queue_.empty()) {
        auto next = goal_queue_.front();
        goal_queue_.erase(goal_queue_.begin());
        startGoal(next, x, y);
        RCLCPP_DEBUG(rclcpp::get_logger("rtr_controller"), "Moving to next goal at %.2f %.2f", goal_x_, goal_y_);
    } else {
        goal_received_ = false;
        resetPID();
        RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Reached final goal (%.2f, %.2f, %.2f)",
                    goal_x_, goal_y_, goal_theta_);
    }
}
