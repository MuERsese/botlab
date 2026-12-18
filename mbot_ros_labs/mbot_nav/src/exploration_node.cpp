#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "frontier_explorer.hpp"
#include "obstacle_distance_grid.hpp"
#include "utils.hpp"

#include <memory>
#include <optional>
#include <cmath>

// Autonomous frontier exploration.
//
//   EXPLORING : repeatedly pick the best reachable frontier and send it to navigation_node
//   RETURNING : no frontiers left -> drive back to the starting pose (incl. heading)
//   DONE      : back at the start, /exploration_complete is latched to true
//
// Robustness:
//   - goals that fail to plan (/nav_status == FAILED) or time out are blacklisted
//   - while driving, the goal is dropped early if its frontier has already been mapped
class ExplorationNode : public rclcpp::Node
{
public:
    ExplorationNode()
    : Node("exploration_node")
    {
        goal_reached_threshold_ = declare_parameter<double>("goal_reached_threshold", 0.15);
        goal_timeout_           = declare_parameter<double>("goal_timeout", 40.0);
        no_frontier_retry_      = declare_parameter<int>("no_frontier_retry", 5);
        return_to_origin_       = declare_parameter<bool>("return_to_origin", true);
        frontier_explorer_.robot_clearance           = declare_parameter<double>("robot_clearance", 0.15);
        frontier_explorer_.min_frontier_distance     = declare_parameter<double>("min_frontier_distance", 0.10);
        frontier_explorer_.max_cluster_link_distance = declare_parameter<double>("cluster_link_distance", 0.15);
        frontier_explorer_.min_cluster_length        = declare_parameter<double>("min_cluster_length", 0.10);

        // Publishers
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        done_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/exploration_complete", rclcpp::QoS(1).transient_local());

        // Subscriptions
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            std::bind(&ExplorationNode::mapCallback, this, std::placeholders::_1));

        nav_status_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/nav_status", rclcpp::QoS(10).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg) { nav_status_ = msg->data; });

        idle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/controller_idle", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) { controller_idle_ = msg->data; });

        // Timer to run frontier selection
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0),
            std::bind(&ExplorationNode::timerCallback, this));

        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        std_msgs::msg::Bool done;
        done.data = false;
        done_pub_->publish(done);
    }

private:
    enum class State { EXPLORING, RETURNING, DONE };

    // Subscriptions
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr idle_sub_;

    // Timer for periodic frontier selection
    rclcpp::TimerBase::SharedPtr timer_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;

    // Data
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    std::optional<geometry_msgs::msg::Pose2D> current_goal_;
    std::string nav_status_;
    bool controller_idle_{true};

    // Frontier detection
    FrontierExplorer frontier_explorer_;
    ObstacleDistanceGrid dist_grid_;

    // TF support
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Exploration state
    State state_{State::EXPLORING};
    std::optional<geometry_msgs::msg::Pose2D> origin_pose_;
    int no_frontier_count_ = 0;       // Counter for consecutive "no frontier" results
    int no_frontier_retry_ = 5;       // Give it N retries before returning to origin
    int return_attempts_ = 0;
    bool return_to_origin_ = true;
    double goal_reached_threshold_ = 0.15;
    double goal_timeout_ = 40.0;
    rclcpp::Time goal_start_time_{0, 0, RCL_ROS_TIME};

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        latest_map_ = msg;
        dist_grid_.computeDistFromMap(*msg);
    }

    void timerCallback()
    {
        if (state_ == State::DONE) return;

        if (!latest_map_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for map...");
            return;
        }

        geometry_msgs::msg::Pose2D robot_pose;
        try {
            geometry_msgs::msg::TransformStamped tf = tf_buffer_->lookupTransform(
                "map", "base_footprint", tf2::TimePointZero);

            robot_pose.x     = tf.transform.translation.x;
            robot_pose.y     = tf.transform.translation.y;
            robot_pose.theta = yawFromQuaternion(tf.transform.rotation);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
            return;
        }

        // Latch origin on first successful pose
        if (!origin_pose_) {
            origin_pose_ = robot_pose;
            RCLCPP_INFO(this->get_logger(), "Origin: (%.2f, %.2f, %.2f)",
                        origin_pose_->x, origin_pose_->y, origin_pose_->theta);
            return;
        }

        if (state_ == State::RETURNING) {
            handleReturning(robot_pose);
            return;
        }

        // ---- EXPLORING ----
        if (current_goal_) {
            double dist = std::hypot(robot_pose.x - current_goal_->x, robot_pose.y - current_goal_->y);
            double elapsed = (this->now() - goal_start_time_).seconds();

            if (dist <= goal_reached_threshold_ || nav_status_ == "SUCCEEDED") {
                RCLCPP_INFO(this->get_logger(), "Frontier goal reached.");
                current_goal_.reset();
            } else if (nav_status_ == "FAILED") {
                RCLCPP_WARN(this->get_logger(), "Navigation failed, blacklisting (%.2f, %.2f)",
                            current_goal_->x, current_goal_->y);
                frontier_explorer_.blacklist(current_goal_->x, current_goal_->y);
                current_goal_.reset();
            } else if (elapsed > goal_timeout_) {
                RCLCPP_WARN(this->get_logger(), "Goal timed out, blacklisting (%.2f, %.2f)",
                            current_goal_->x, current_goal_->y);
                frontier_explorer_.blacklist(current_goal_->x, current_goal_->y);
                current_goal_.reset();
            } else {
                // Refresh frontiers; if the one we are heading to is already mapped, move on
                frontier_explorer_.selectGoal(robot_pose, dist_grid_);
                if (elapsed > 3.0 && !frontier_explorer_.frontierNear(current_goal_->x, current_goal_->y, 0.35)) {
                    RCLCPP_INFO(this->get_logger(), "Frontier at goal already explored, selecting a new one.");
                    current_goal_.reset();
                } else {
                    return;  // Still navigating — navigation_node replans on its own timer
                }
            }
        }

        // Select the next frontier goal
        auto goal = frontier_explorer_.selectGoal(robot_pose, dist_grid_);
        if (!goal) {
            no_frontier_count_++;
            RCLCPP_WARN(this->get_logger(), "No frontier found (%d/%d).",
                        no_frontier_count_, no_frontier_retry_);
            if (no_frontier_count_ >= no_frontier_retry_) {
                no_frontier_count_ = 0;
                if (return_to_origin_) {
                    RCLCPP_INFO(this->get_logger(), "Exploration done. Returning to origin.");
                    state_ = State::RETURNING;
                    sendGoal(origin_pose_.value());
                } else {
                    finish();
                }
            }
            return;
        }

        no_frontier_count_ = 0;
        RCLCPP_INFO(this->get_logger(), "New goal: (%.2f, %.2f)", goal->x, goal->y);
        sendGoal(goal.value());
    }

    void handleReturning(const geometry_msgs::msg::Pose2D& robot_pose)
    {
        double dist = std::hypot(robot_pose.x - origin_pose_->x, robot_pose.y - origin_pose_->y);
        double elapsed = (this->now() - goal_start_time_).seconds();

        // Done once the controller has also finished the final in-place rotation
        if ((nav_status_ == "SUCCEEDED" || dist <= 0.05) && controller_idle_ && elapsed > 1.0) {
            RCLCPP_INFO(this->get_logger(), "Returned to origin (err %.3f m). Exploration complete.", dist);
            finish();
            return;
        }

        if (nav_status_ == "FAILED" || elapsed > 2.0 * goal_timeout_) {
            if (++return_attempts_ > 5) {
                RCLCPP_ERROR(this->get_logger(), "Could not return to origin.");
                finish();
                return;
            }
            RCLCPP_WARN(this->get_logger(), "Retrying return to origin (%d)", return_attempts_);
            sendGoal(origin_pose_.value());
        }
    }

    void finish()
    {
        state_ = State::DONE;
        std_msgs::msg::Bool done;
        done.data = true;
        done_pub_->publish(done);
    }

    void sendGoal(const geometry_msgs::msg::Pose2D& goal)
    {
        current_goal_ = goal;
        goal_start_time_ = this->now();
        nav_status_ = "ACTIVE";
        publishGoal(goal);
    }

    void publishGoal(const geometry_msgs::msg::Pose2D& goal)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp    = this->now();
        msg.header.frame_id = "map";
        msg.pose.position.x = goal.x;
        msg.pose.position.y = goal.y;
        msg.pose.position.z = 0.0;
        msg.pose.orientation = quaternionFromYaw(goal.theta);
        goal_pub_->publish(msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExplorationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
