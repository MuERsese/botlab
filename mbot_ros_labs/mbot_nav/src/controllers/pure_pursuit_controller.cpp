#include "controllers/pure_pursuit_controller.hpp"
#include <algorithm>
#include <cmath>

void PurePursuitController::setPlan(
    const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
    double current_x, double current_y)
{
    path_         = waypoints;
    prev_x_       = current_x;
    prev_y_       = current_y;
    final_rotate_ = false;
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (path_.empty()) {
        last_v_ = last_w_ = 0.0;
        return cmd;
    }

    const auto& goal = path_.back();
    double goal_dist = std::hypot(goal.x - x, goal.y - y);

    double v = 0.0, w = 0.0;

    // Final goal: position reached -> rotate in place to the final heading
    if (final_rotate_ || (path_.size() == 1 && goal_dist < goal_threshold)) {
        final_rotate_ = true;
        double herr = wrapToPi(goal.theta - theta);
        if (std::fabs(herr) < heading_threshold) {
            path_.clear();
            final_rotate_ = false;
            last_v_ = last_w_ = 0.0;
            return cmd;
        }
        w = angular_gain * herr;
        if (std::fabs(w) < 0.25) w = std::copysign(0.25, herr);
    } else {
        double tx, ty;
        if (!findLookaheadPoint(x, y, tx, ty)) {
            // Only the final point is left inside the lookahead circle: aim straight at it
            tx = goal.x;
            ty = goal.y;
        }

        // Transform the lookahead point into the robot frame
        double dx = tx - x, dy = ty - y;
        double lx =  std::cos(theta) * dx + std::sin(theta) * dy;
        double ly = -std::sin(theta) * dx + std::cos(theta) * dy;
        double L2 = lx * lx + ly * ly;
        double alpha = std::atan2(ly, lx);

        if (std::fabs(alpha) > M_PI / 2.0) {
            // Target is behind us: turn in place first
            v = 0.0;
            w = std::copysign(angular_speed_limit, alpha);
        } else {
            double curvature = (L2 > 1e-9) ? 2.0 * ly / L2 : 0.0;

            v = linear_speed;
            // Slow down close to the final goal
            if (goal_dist < slowdown_distance) {
                v = std::max(min_linear_speed, linear_speed * goal_dist / slowdown_distance);
            }
            // Slow down in tight turns so that |w| stays achievable
            if (std::fabs(curvature) > 1e-6) {
                v = std::min(v, max_curvature_speed / std::fabs(curvature));
            }
            v = std::max(v, min_linear_speed);
            w = curvature * v;
        }
    }

    // Acceleration limits
    double dv = linear_accel_limit * dt_;
    double dw = angular_accel_limit * dt_;
    if (v > last_v_) v = std::min(v, last_v_ + dv);
    if (std::fabs(w) > std::fabs(last_w_)) w = std::clamp(w, last_w_ - dw, last_w_ + dw);

    cmd.linear.x  = std::clamp(v, -linear_speed, linear_speed);
    cmd.angular.z = std::clamp(w, -angular_speed_limit, angular_speed_limit);
    last_v_ = cmd.linear.x;
    last_w_ = cmd.angular.z;
    return cmd;
}

bool PurePursuitController::findLookaheadPoint(
    double x, double y, double& target_x, double& target_y)
{
    // Pop waypoints that are already inside the lookahead circle, remembering the last
    // one popped as the start of the current segment.
    while (path_.size() > 1 &&
           std::hypot(path_.front().x - x, path_.front().y - y) < lookahead_distance) {
        prev_x_ = path_.front().x;
        prev_y_ = path_.front().y;
        path_.erase(path_.begin());
    }

    if (path_.size() == 1 &&
        std::hypot(path_.front().x - x, path_.front().y - y) < lookahead_distance) {
        return false;
    }

    // Intersect the lookahead circle with the segment prev -> path_.front().
    double ax = prev_x_ - x, ay = prev_y_ - y;
    double bx = path_.front().x - prev_x_, by = path_.front().y - prev_y_;
    double a = bx * bx + by * by;
    double b = 2.0 * (ax * bx + ay * by);
    double c = ax * ax + ay * ay - lookahead_distance * lookahead_distance;
    double disc = b * b - 4.0 * a * c;

    if (a > 1e-9 && disc >= 0.0) {
        double sq = std::sqrt(disc);
        double t = (-b + sq) / (2.0 * a);   // furthest intersection along the segment
        if (t >= 0.0 && t <= 1.0) {
            target_x = prev_x_ + t * bx;
            target_y = prev_y_ + t * by;
            return true;
        }
    }

    // No intersection (robot far from path): steer to the next waypoint directly
    target_x = path_.front().x;
    target_y = path_.front().y;
    return true;
}
