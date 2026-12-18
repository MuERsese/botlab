#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/empty.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

// Both planners are compiled in; select one at runtime with the `planner` parameter
// ("astar" (default) or "theta_star").
#include "planners/astar_planner.hpp"
#include "planners/theta_star_planner.hpp"
// #include "planners/example_planner.hpp"

// Publishes on /nav_status (std_msgs/String):
//   "ACTIVE"     a goal is being followed
//   "SUCCEEDED"  the robot is within goal_reached_threshold of the goal
//   "FAILED"     no path could be found (after several attempts)
//   "CANCELED"   goal canceled through /nav_cancel
class NavigationNode : public rclcpp::Node
{
public:
    NavigationNode()
        : Node("navigation_node")
    {
        // Declare and get pose_source parameter
        this->declare_parameter<std::string>("pose_source", "manual");
        pose_source_ = this->get_parameter("pose_source").as_string();

        planner_type_            = declare_parameter<std::string>("planner", "astar");
        goal_reached_threshold_  = declare_parameter<double>("goal_reached_threshold", 0.08);
        replan_period_           = declare_parameter<double>("replan_period", 1.0);
        max_plan_failures_       = declare_parameter<int>("max_plan_failures", 5);
        path_deviation_replan_   = declare_parameter<double>("path_deviation_replan", 0.25);

        PlannerParams pp;
        pp.robot_radius       = declare_parameter<double>("robot_radius", 0.12);
        pp.safe_distance      = declare_parameter<double>("safe_distance", 0.25);
        pp.obstacle_weight    = declare_parameter<double>("obstacle_weight", 8.0);
        pp.line_clearance     = declare_parameter<double>("line_clearance", 0.15);
        pp.allow_unknown      = declare_parameter<bool>("allow_unknown", false);
        pp.goal_search_radius = declare_parameter<double>("goal_search_radius", 0.40);
        astar_.setParams(pp);
        theta_star_.setParams(pp);
        params_ = pp;

        RCLCPP_INFO(this->get_logger(), "Pose source: %s, planner: %s",
                    pose_source_.c_str(), planner_type_.c_str());

        // Publishers
        waypoints_pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "/planned_path", 10);

        status_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/nav_status", rclcpp::QoS(10).transient_local());

        // Setup TF listener if using TF mode
        if (pose_source_ == "tf") {
            tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // Create a timer to periodically update robot pose from TF
            tf_update_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100),
                std::bind(&NavigationNode::updateRobotPose, this));

            RCLCPP_INFO(this->get_logger(), "Using TF-based pose lookup");
        } else {
            // Subscribe to /initialpose topic in manual mode
            initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/initialpose",
                rclcpp::QoS(10),
                std::bind(&NavigationNode::initialPoseCallback, this, std::placeholders::_1));

            RCLCPP_INFO(this->get_logger(), "Using manual pose from RViz");
        }

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&NavigationNode::mapCallback, this, std::placeholders::_1));

        goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose",
            rclcpp::QoS(10),
            std::bind(&NavigationNode::goalPoseCallback, this, std::placeholders::_1));

        cancel_sub_ = this->create_subscription<std_msgs::msg::Empty>(
            "/nav_cancel", 10,
            [this](const std_msgs::msg::Empty::SharedPtr) { cancelGoal(); });
    }

private:
    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;

    // Publishers
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr waypoints_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> robot_pose_;
    std::optional<geometry_msgs::msg::Pose2D> goal_pose_;
    mbot_interfaces::msg::Pose2DArray current_path_;
    double goal_reached_threshold_ = 0.08;
    double replan_period_ = 1.0;
    double path_deviation_replan_ = 0.25;
    int    max_plan_failures_ = 5;
    int    plan_failures_ = 0;
    rclcpp::Time last_plan_time_{0, 0, RCL_ROS_TIME};

    // Planners
    std::string planner_type_;
    AStarPlanner astar_;
    ThetaStarPlanner theta_star_;
    PlannerParams params_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Configuration
    std::string pose_source_;  // "manual" or "tf"
    rclcpp::TimerBase::SharedPtr tf_update_timer_;

    void publishStatus(const std::string& s)
    {
        std_msgs::msg::String msg;
        msg.data = s;
        status_pub_->publish(msg);
    }

    // Subscribers callbacks
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
    }

    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        // This callback is used for visualizing planned path, for testing only
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.pose.position.x;
        pose2d.y     = msg->pose.pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.pose.orientation);

        robot_pose_ = pose2d;
        RCLCPP_INFO(this->get_logger(), "Received initial pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);

        // If we already have a goal, replan
        if (goal_pose_) {
            planPath();
        }
    }

    void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        // Extract Pose2D from PoseStamped
        geometry_msgs::msg::Pose2D pose2d;
        pose2d.x     = msg->pose.position.x;
        pose2d.y     = msg->pose.position.y;
        pose2d.theta = yawFromQuaternion(msg->pose.orientation);

        goal_pose_ = pose2d;
        plan_failures_ = 0;
        current_path_.poses.clear();
        RCLCPP_INFO(this->get_logger(), "Received goal pose: (%.2f, %.2f, %.2f)",
                    pose2d.x, pose2d.y, pose2d.theta);
        publishStatus("ACTIVE");

        // Plan path immediately if we have robot pose
        if (robot_pose_) {
            planPath();
        }
    }

    void cancelGoal()
    {
        goal_pose_.reset();
        current_path_.poses.clear();
        mbot_interfaces::msg::Pose2DArray empty;
        waypoints_pub_->publish(empty);
        publishStatus("CANCELED");
        RCLCPP_INFO(this->get_logger(), "Goal canceled.");
    }

    void updateRobotPose()
    {
        geometry_msgs::msg::Pose2D pose;
        try {
            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);

            // Extract position
            pose.x     = transform.transform.translation.x;
            pose.y     = transform.transform.translation.y;
            pose.theta = yawFromQuaternion(transform.transform.rotation);
            robot_pose_ = pose;
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "Robot pose TF map->base_footprint look up error: %s", ex.what());
            return;
        }

        if (!goal_pose_) return;

        // Check if goal has been reached
        double dist = std::hypot(pose.x - goal_pose_->x, pose.y - goal_pose_->y);
        if (dist <= goal_reached_threshold_) {
            RCLCPP_INFO(this->get_logger(), "Goal reached.");
            goal_pose_.reset();  // Clear goal so we stop replanning (controller finishes the final heading)
            publishStatus("SUCCEEDED");
            return;
        }

        // Still navigating: replan only when needed, at most every replan_period_
        if ((this->now() - last_plan_time_).seconds() < replan_period_) return;
        if (current_path_.poses.empty() || !pathStillValid(pose)) {
            planPath();
        }
    }

    // A path stays valid while every remaining segment is collision free in the latest
    // map and the robot has not drifted far away from it.
    bool pathStillValid(const geometry_msgs::msg::Pose2D& pose)
    {
        if (!latest_map_ || current_path_.poses.size() < 2) return false;

        // Closest segment to the robot
        double best = std::numeric_limits<double>::max();
        size_t best_seg = 0;
        for (size_t i = 0; i + 1 < current_path_.poses.size(); ++i) {
            const auto& a = current_path_.poses[i];
            const auto& b = current_path_.poses[i + 1];
            double vx = b.x - a.x, vy = b.y - a.y;
            double L2 = vx * vx + vy * vy;
            double t = L2 > 1e-9 ? ((pose.x - a.x) * vx + (pose.y - a.y) * vy) / L2 : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            double d = std::hypot(pose.x - (a.x + t * vx), pose.y - (a.y + t * vy));
            if (d < best) { best = d; best_seg = i; }
        }
        if (best > path_deviation_replan_) return false;

        // Remaining segments must still be free (use the hard robot radius here so small
        // map changes do not cause constant replanning)
        for (size_t i = best_seg; i + 1 < current_path_.poses.size(); ++i) {
            const auto& a = current_path_.poses[i];
            const auto& b = current_path_.poses[i + 1];
            if (!planner_utils::isLineFree(dist_grid_, a.x, a.y, b.x, b.y, params_.robot_radius)) {
                return false;
            }
        }
        return true;
    }

    bool runPlanner(const geometry_msgs::msg::Pose2D& start,
                    const geometry_msgs::msg::Pose2D& goal,
                    mbot_interfaces::msg::Pose2DArray& path)
    {
        if (planner_type_ == "theta_star") return theta_star_.planPath(dist_grid_, start, goal, path);
        return astar_.planPath(dist_grid_, start, goal, path);
    }

    // Planning
    void planPath()
    {
        last_plan_time_ = this->now();

        if (!latest_map_) {
            RCLCPP_WARN(this->get_logger(), "No map available yet");
            return;
        }

        if (!robot_pose_ || !goal_pose_) {
            RCLCPP_WARN(this->get_logger(), "Missing robot_pose or goal_pose");
            return;
        }

        mbot_interfaces::msg::Pose2DArray path;
        auto t0 = std::chrono::steady_clock::now();
        bool success = runPlanner(robot_pose_.value(), goal_pose_.value(), path);
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

        if (!success || path.poses.empty()) {
            plan_failures_++;
            RCLCPP_WARN(this->get_logger(), "Failed to plan path from (%.2f, %.2f) to (%.2f, %.2f) [%d/%d]",
                        robot_pose_->x, robot_pose_->y, goal_pose_->x, goal_pose_->y,
                        plan_failures_, max_plan_failures_);
            if (plan_failures_ >= max_plan_failures_) {
                goal_pose_.reset();
                current_path_.poses.clear();
                mbot_interfaces::msg::Pose2DArray empty;
                waypoints_pub_->publish(empty);
                publishStatus("FAILED");
            }
            return;
        }

        plan_failures_ = 0;
        current_path_ = path;
        RCLCPP_INFO(this->get_logger(), "Planned %zu waypoints in %.1f ms", path.poses.size(), ms);
        publishWaypoints(path);
        publishPath(path);
    }

    void publishWaypoints(const mbot_interfaces::msg::Pose2DArray& path)
    {
        waypoints_pub_->publish(path);
    }

    void publishPath(const mbot_interfaces::msg::Pose2DArray& path)
    {
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = "map";

        for (const auto& pose2d : path.poses) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.stamp = this->now();
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose.position.x = pose2d.x;
            pose_stamped.pose.position.y = pose2d.y;
            pose_stamped.pose.position.z = 0.0;
            pose_stamped.pose.orientation = quaternionFromYaw(pose2d.theta);

            path_msg.poses.push_back(pose_stamped);
        }

        path_pub_->publish(path_msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
