#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>

#include "common/particle_filter.hpp"
#include "common/utils.hpp"

class LocalizationNode final : public rclcpp::Node
{
public:
    LocalizationNode()
    : Node("mbot_localization_node"),
      tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
      tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_))
    {
        // Declare parameter for tf publishing
        // When using ros bag data, set to false to avoid tf conflicts
        this->declare_parameter("publish_tf", true);
        publish_tf_ = this->get_parameter("publish_tf").as_bool();

        if (publish_tf_) {
            RCLCPP_INFO(get_logger(), "TF publishing ENABLED. Set initial pose in RViz using '2D Pose Estimate' tool");
        } else {
            RCLCPP_INFO(get_logger(), "TF publishing DISABLED (bag playback mode)");
        }

        // Extra parameters
        //   num_particles        : particles used while tracking
        //   global_particles     : particles used for global localization
        //   global_localization  : start with global localization (unknown start pose)
        //   reinvigorate         : augmented-MCL random particle injection
        //   init_xy_std / init_theta_std : default spread for /initialpose when its
        //                          covariance is zero
        num_particles_    = declare_parameter<int>("num_particles", ParticleFilter::NUM_PARTICLES);
        global_particles_ = declare_parameter<int>("global_particles", ParticleFilter::NUM_GLOBAL_PARTICLES);
        global_on_start_  = declare_parameter<bool>("global_localization", false);
        init_xy_std_      = declare_parameter<double>("init_xy_std", 0.05);
        init_theta_std_   = declare_parameter<double>("init_theta_std", 0.05);
        bool reinvigorate = declare_parameter<bool>("reinvigorate", false);

        // Particle filter
        particle_filter_ = std::make_unique<ParticleFilter>();
        particle_filter_->setNumParticles(num_particles_);
        particle_filter_->setReinvigoration(reinvigorate);

        // Transform broadcaster for map -> odom
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Publishers
        pose_pub_  = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/estimated_pose", 10);
        cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/particle_cloud", 10);
        est_path_pub_ = create_publisher<nav_msgs::msg::Path>("/estimated_path", 10);
        reference_path_pub_ = create_publisher<nav_msgs::msg::Path>("/reference_path", 10);
        odom_path_pub_ = create_publisher<nav_msgs::msg::Path>("/odom_path", 10);
        converged_pub_ = create_publisher<std_msgs::msg::Bool>("/localization_converged",
                                                              rclcpp::QoS(1).transient_local());
        {
            std_msgs::msg::Bool msg;
            msg.data = false;
            converged_pub_->publish(msg);
        }

        // Subscriptions
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", rclcpp::QoS(1).transient_local(),
            std::bind(&LocalizationNode::mapCallback, this, std::placeholders::_1));

        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 20,
            std::bind(&LocalizationNode::scanCallback, this, std::placeholders::_1));

        init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 1,
            std::bind(&LocalizationNode::initialPoseCallback, this, std::placeholders::_1));

        // Trigger global localization (unknown start pose) at runtime
        global_sub_ = create_subscription<std_msgs::msg::Empty>(
            "/global_localization", 1,
            [this](const std_msgs::msg::Empty::SharedPtr) { pending_global_ = true; });
        pending_global_ = global_on_start_;

        // Here we use nav2_acml as ground truth pose for comparison
        reference_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/amcl_pose", 10,
            std::bind(&LocalizationNode::amclCallback, this, std::placeholders::_1));
    }

private:
    std::unique_ptr<ParticleFilter> particle_filter_;
    std::unique_ptr<tf2_ros::TransformBroadcaster>     tf_broadcaster_;
    std::shared_ptr<tf2_ros::Buffer>                   tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener>        tf_listener_;

    nav_msgs::msg::OccupancyGrid   map_;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr est_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_path_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr converged_pub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr global_sub_;

    int    num_particles_{ParticleFilter::NUM_PARTICLES};
    int    global_particles_{ParticleFilter::NUM_GLOBAL_PARTICLES};
    bool   global_on_start_{false};
    bool   pending_global_{false};
    bool   last_converged_{false};
    double init_xy_std_{0.05};
    double init_theta_std_{0.05};

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr             map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr              scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr reference_sub_;

    nav_msgs::msg::Path est_path_;
    nav_msgs::msg::Path amcl_path_;
    nav_msgs::msg::Path odom_path_;

    bool have_map_{false};
    bool have_initial_pose_{false};
    bool publish_tf_{true};

    // Map callback
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        map_ = *msg;
        have_map_ = true;

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Map received (%ux%u)", map_.info.width, map_.info.height);
    }

    // Initial-pose callback
    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        // Lookup current odometry to set the action model baseline
        try {
            geometry_msgs::msg::TransformStamped tf_odom_base =
                tf_buffer_->lookupTransform("odom", "base_footprint", msg->header.stamp,
                                            rclcpp::Duration::from_seconds(0.1));

            nav_msgs::msg::Odometry odom_msg;
            odom_msg.header = tf_odom_base.header;
            odom_msg.pose.pose.position.x = tf_odom_base.transform.translation.x;
            odom_msg.pose.pose.position.y = tf_odom_base.transform.translation.y;
            odom_msg.pose.pose.position.z = tf_odom_base.transform.translation.z;
            odom_msg.pose.pose.orientation = tf_odom_base.transform.rotation;

            // Initialize the particles around 'pose' (spread from the message covariance,
            // or the default spread) and set the action model odometry baseline.
            double xy_std = std::sqrt(std::max(0.0, 0.5 * (msg->pose.covariance[0] + msg->pose.covariance[7])));
            double th_std = std::sqrt(std::max(0.0, msg->pose.covariance[35]));
            if (xy_std <= 1e-6) xy_std = init_xy_std_;
            if (th_std <= 1e-6) th_std = init_theta_std_;
            // RViz sends a large default covariance (0.5 m, ~0.26 rad); keep it sensible
            // for a 400 particle tracking filter
            xy_std = std::min(xy_std, 0.15);
            th_std = std::min(th_std, 0.15);
            particle_filter_->setNumParticles(num_particles_);
            particle_filter_->initialize(msg->pose.pose, odom_msg, xy_std, th_std);
            have_initial_pose_ = true;
            pending_global_ = false;

            RCLCPP_INFO(get_logger(), "Particles are initialized at (%.2f, %.2f)",
                        msg->pose.pose.position.x, msg->pose.pose.position.y);
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(get_logger(), "Failed to lookup odom transform at init time: %s", ex.what());
        }
    }

    // Scan callback
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
    {
        if (!have_map_) return;

        if (pending_global_) {
            startGlobalLocalization(scan->header.stamp);
        }

        if (!have_initial_pose_) {
            if (publish_tf_) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 3000,
                    "Waiting for initial pose. Please set it in RViz using '2D Pose Estimate' tool");
            }
            return;
        }

        nav_msgs::msg::Odometry odom_msg;
        try {
            const rclcpp::Time scan_end_time = scan->header.stamp + rclcpp::Duration::from_seconds(scan->scan_time);
            geometry_msgs::msg::TransformStamped tf_odom_base =
                tf_buffer_->lookupTransform("odom", "base_footprint", scan_end_time,
                                            rclcpp::Duration::from_seconds(0.1));

            odom_msg.header = tf_odom_base.header;
            odom_msg.pose.pose.position.x = tf_odom_base.transform.translation.x;
            odom_msg.pose.pose.position.y = tf_odom_base.transform.translation.y;
            odom_msg.pose.pose.position.z = tf_odom_base.transform.translation.z;
            odom_msg.pose.pose.orientation = tf_odom_base.transform.rotation;
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(get_logger(), "Failed to lookup odom transform: %s", ex.what());
            return;
        }

        const auto est_pose = particle_filter_->update(odom_msg, *scan, map_);

        publishEstPose(est_pose, scan->header.stamp);
        publishCloud(scan->header.stamp);
        publishEstPath(est_pose, scan->header.stamp);
        publishOdomPath(odom_msg.pose.pose, scan->header.stamp);

        if (publish_tf_) {
            broadcastTf(est_pose, odom_msg.pose.pose, scan->header.stamp);
        }

        publishConvergence();
    }

    void startGlobalLocalization(const rclcpp::Time& stamp)
    {
        try {
            geometry_msgs::msg::TransformStamped tf_odom_base =
                tf_buffer_->lookupTransform("odom", "base_footprint", stamp,
                                            rclcpp::Duration::from_seconds(0.1));
            nav_msgs::msg::Odometry odom_msg;
            odom_msg.header = tf_odom_base.header;
            odom_msg.pose.pose.position.x = tf_odom_base.transform.translation.x;
            odom_msg.pose.pose.position.y = tf_odom_base.transform.translation.y;
            odom_msg.pose.pose.position.z = tf_odom_base.transform.translation.z;
            odom_msg.pose.pose.orientation = tf_odom_base.transform.rotation;

            particle_filter_->setNumParticles(num_particles_);
            particle_filter_->initializeGlobal(map_, odom_msg, global_particles_);
            have_initial_pose_ = true;
            pending_global_ = false;
            last_converged_ = true;  // force a "false" publication below
            publishConvergence();
            RCLCPP_INFO(get_logger(), "Global localization started. Rotate / drive the robot to converge.");
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Global localization waiting for odom TF: %s", ex.what());
        }
    }

    void publishConvergence()
    {
        bool converged = !particle_filter_->inGlobalMode() && particle_filter_->isConverged(0.15, 0.25);
        if (converged != last_converged_) {
            std_msgs::msg::Bool msg;
            msg.data = converged;
            converged_pub_->publish(msg);
            last_converged_ = converged;
        }
    }

    void amclCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        amcl_path_.header.frame_id = msg->header.frame_id;
        amcl_path_.header.stamp = msg->header.stamp;

        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg->header;
        pose.pose = msg->pose.pose;
        amcl_path_.poses.push_back(pose);

        reference_path_pub_->publish(amcl_path_);
    }

    void publishEstPose(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp) const
    {
        geometry_msgs::msg::PoseWithCovarianceStamped msg;
        msg.header.stamp    = stamp;
        msg.header.frame_id = map_.header.frame_id;
        msg.pose.pose       = pose;

        pose_pub_->publish(msg);
    }

    void publishCloud(const rclcpp::Time &stamp) const
    {
        const auto &particles = particle_filter_->particleCloud().particles;

        // Downsample: show only every Nth particle
        static constexpr int DOWNSAMPLE = 2;

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.frame_id = map_.header.frame_id;
        cloud.header.stamp = stamp;
        cloud.height = 1;
        cloud.width = (particles.size() + DOWNSAMPLE - 1) / DOWNSAMPLE;

        // Set fields: X, Y, Z
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2Fields(3,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32);
        modifier.resize(cloud.width);

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

        for (size_t i = 0; i < particles.size(); i += DOWNSAMPLE) {
            *iter_x = particles[i].pose.position.x;
            *iter_y = particles[i].pose.position.y;
            *iter_z = particles[i].pose.position.z + 0.02;  // slight offset for visibility
            ++iter_x; ++iter_y; ++iter_z;
        }

        cloud_pub_->publish(cloud);
    }

    void publishEstPath(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp)
    {
        est_path_.header.frame_id = map_.header.frame_id;
        est_path_.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = map_.header.frame_id;
        pose_stamped.header.stamp = stamp;
        pose_stamped.pose = pose;
        est_path_.poses.push_back(pose_stamped);

        est_path_pub_->publish(est_path_);
    }

    void publishOdomPath(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp)
    {
        odom_path_.header.frame_id = "odom";
        odom_path_.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "odom";
        pose_stamped.header.stamp = stamp;
        pose_stamped.pose = pose;
        odom_path_.poses.push_back(pose_stamped);

        odom_path_pub_->publish(odom_path_);
    }

    void broadcastTf(const geometry_msgs::msg::Pose  &map_base,
                     const geometry_msgs::msg::Pose  &odom_base,
                     const rclcpp::Time              &stamp) const
    {
        tf2::Transform tf_map_base;
        tf2::fromMsg(map_base, tf_map_base);

        tf2::Transform tf_odom_base;
        tf2::fromMsg(odom_base, tf_odom_base);

        const tf2::Transform tf_map_odom = tf_map_base * tf_odom_base.inverse();

        geometry_msgs::msg::TransformStamped out;
        out.header.stamp    = stamp;
        out.header.frame_id = "map";
        out.child_frame_id  = "odom";
        out.transform       = tf2::toMsg(tf_map_odom);

        tf_broadcaster_->sendTransform(out);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LocalizationNode>());
    rclcpp::shutdown();
    return 0;
}
