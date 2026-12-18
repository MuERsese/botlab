#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mbot_interfaces/msg/pose2_d_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>

// Both controllers are compiled in. Select at runtime with the `controller` parameter:
//   ros2 run mbot_nav controller_node --ros-args -p controller:=rtr            (default)
//   ros2 run mbot_nav controller_node --ros-args -p controller:=pure_pursuit
#include "controllers/rtr_controller.hpp"
#include "controllers/pure_pursuit_controller.hpp"
// #include "controllers/example_controller.hpp"

// Parameters
//   use_localization   : read the pose from TF map->base_footprint instead of /odom
//   controller         : "rtr" | "pure_pursuit"
//   max_linear_speed   : m/s
//   max_angular_speed  : rad/s
//   max_linear_accel   : m/s^2
//   max_angular_accel  : rad/s^2
//   lookahead_distance : m (pure pursuit only)
//
// Topics
//   sub /waypoints        (mbot_interfaces/Pose2DArray)  an empty array stops the robot
//   pub /cmd_vel          (geometry_msgs/Twist)          only while a plan is active
//   pub /controller_idle  (std_msgs/Bool)                true when there is no active plan
class ControllerNode : public rclcpp::Node
{
public:
    ControllerNode() : Node("controller_node")
    {
        this->declare_parameter<bool>("use_localization", false);
        use_localization_ = this->get_parameter("use_localization").as_bool();

        controller_type_ = declare_parameter<std::string>("controller", "rtr");
        double max_v  = declare_parameter<double>("max_linear_speed", 0.3);
        double max_w  = declare_parameter<double>("max_angular_speed", 1.5);
        double max_a  = declare_parameter<double>("max_linear_accel", 0.8);
        double max_aw = declare_parameter<double>("max_angular_accel", 4.0);
        double look   = declare_parameter<double>("lookahead_distance", 0.25);

        rtr_.setSpeedLimits(max_v, max_w);
        rtr_.setAccelLimits(max_a, max_aw);
        pp_.setSpeedLimits(max_v, max_w);
        pp_.setAccelLimits(max_a, max_aw);
        pp_.lookahead_distance = look;
        use_pp_ = (controller_type_ == "pure_pursuit");

        RCLCPP_INFO(get_logger(), "Controller: %s  (v_max=%.2f m/s, w_max=%.2f rad/s)",
                    use_pp_ ? "pure_pursuit" : "rtr", max_v, max_w);

        if (use_localization_) {
            RCLCPP_INFO(get_logger(), "Using LOCALIZATION mode (TF map->base_footprint)");
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        } else {
            RCLCPP_INFO(get_logger(), "Using ODOMETRY mode (/odom topic)");
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "/odom", rclcpp::SensorDataQoS(),
                [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                    current_x_     = msg->pose.pose.position.x;
                    current_y_     = msg->pose.pose.position.y;
                    current_theta_ = yawFromQuaternion(msg->pose.pose.orientation);
                    have_pose_     = true;
                });
        }

        waypoints_sub_ = create_subscription<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local(),
            [this](const mbot_interfaces::msg::Pose2DArray::SharedPtr msg) {
                if (use_localization_) updatePoseFromTF();
                if (use_pp_) pp_.setPlan(msg->poses, current_x_, current_y_);
                else         rtr_.setPlan(msg->poses, current_x_, current_y_);
                RCLCPP_INFO(get_logger(), "Received %zu waypoints", msg->poses.size());
            });

        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        idle_pub_    = create_publisher<std_msgs::msg::Bool>("/controller_idle", 10);

        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { timerCallback(); });

        RCLCPP_INFO(get_logger(), "ControllerNode initialized");
    }

private:
    bool   use_localization_{false};
    bool   have_pose_{false};
    double current_x_{0}, current_y_{0}, current_theta_{0};

    std::string           controller_type_;
    bool                  use_pp_{false};
    RTRController         rtr_;
    PurePursuitController pp_;
    bool                  was_idle_{true};
    int                   idle_pub_counter_{0};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr            odom_sub_;
    rclcpp::Subscription<mbot_interfaces::msg::Pose2DArray>::SharedPtr  waypoints_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr             cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr                   idle_pub_;
    rclcpp::TimerBase::SharedPtr                                        timer_;

    std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    bool updatePoseFromTF()
    {
        try {
            auto tf = tf_buffer_->lookupTransform("map", "base_footprint", rclcpp::Time(0));
            current_x_     = tf.transform.translation.x;
            current_y_     = tf.transform.translation.y;
            current_theta_ = yawFromQuaternion(tf.transform.rotation);
            have_pose_     = true;
            return true;
        } catch (tf2::TransformException& ex) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                "Cannot get map->base_footprint: %s", ex.what());
            return false;
        }
    }

    bool isIdle() const { return use_pp_ ? pp_.isIdle() : rtr_.isIdle(); }

    void timerCallback()
    {
        if (use_localization_ && !updatePoseFromTF()) {
            // Lost the pose: stop instead of driving blind
            if (!isIdle()) cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            return;
        }

        bool idle = isIdle();
        if (!idle && have_pose_) {
            auto cmd = use_pp_ ? pp_.computeVelocityCommands(current_x_, current_y_, current_theta_)
                               : rtr_.computeVelocityCommands(current_x_, current_y_, current_theta_);
            cmd_vel_pub_->publish(cmd);
            idle = isIdle();
        }

        // On the transition to idle send one zero command, then stay silent so other
        // nodes (teleop, mission scripts doing in-place spins) can use /cmd_vel.
        if (idle && !was_idle_) {
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
        }

        // Publish the idle flag on change and at 2 Hz
        if (idle != was_idle_ || ++idle_pub_counter_ >= 10) {
            std_msgs::msg::Bool msg;
            msg.data = idle;
            idle_pub_->publish(msg);
            idle_pub_counter_ = 0;
        }
        was_idle_ = idle;
    }

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
