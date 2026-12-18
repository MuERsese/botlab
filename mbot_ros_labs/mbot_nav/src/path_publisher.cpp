// Publishes a predefined waypoint path on /waypoints (transient local) for the
// motion controller.
//
// Parameters
//   path    : "square"                 1 m square
//             "checkpoint1"            Checkpoint 1 / Event 1 maze path, Start -> End
//             "checkpoint1_round_trip" Start -> End -> Start (Event 1 accuracy & speed runs)
//             "custom"                 use xs / ys / thetas
//   repeat  : number of times the path is repeated (e.g. 4 for the 4x square test)
//   scale   : multiply all coordinates (default 1.0)
//   xs, ys, thetas : custom waypoints (meters / radians), same length
//
// Example
//   ros2 run mbot_nav path_publisher --ros-args -p path:=checkpoint1_round_trip
#include <cmath>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"

namespace {

using Pose = geometry_msgs::msg::Pose2D;

Pose makePose(double x, double y, double theta)
{
    Pose p;
    p.x = x;
    p.y = y;
    p.theta = theta;
    return p;
}

// Corner points of the Checkpoint 1 maze path (tile = 61 cm), robot starts at the origin
// facing +x.
std::vector<std::pair<double, double>> checkpoint1Points()
{
    const double t = 0.61;
    return {
        {1 * t,  0.0},
        {1 * t, -1 * t},
        {2 * t, -1 * t},
        {2 * t,  1 * t},
        {3 * t,  1 * t},
        {3 * t, -1 * t},
        {4 * t, -1 * t},
        {4 * t,  0.0},
        {5 * t,  0.0},   // End
    };
}

// Give each waypoint the heading of the segment that arrives at it
std::vector<Pose> withHeadings(const std::vector<std::pair<double, double>>& pts,
                               double start_x, double start_y, double final_theta)
{
    std::vector<Pose> out;
    double px = start_x, py = start_y;
    for (size_t i = 0; i < pts.size(); ++i) {
        double th = std::atan2(pts[i].second - py, pts[i].first - px);
        out.push_back(makePose(pts[i].first, pts[i].second, th));
        px = pts[i].first;
        py = pts[i].second;
    }
    if (!out.empty()) out.back().theta = final_theta;
    return out;
}

}  // namespace

class PathPublisher : public rclcpp::Node {
public:
    PathPublisher() : Node("path_publisher") {
        std::string path_name = declare_parameter<std::string>("path", "checkpoint1");
        int repeat            = declare_parameter<int>("repeat", 1);
        double scale          = declare_parameter<double>("scale", 1.0);
        auto xs               = declare_parameter<std::vector<double>>("xs", std::vector<double>{});
        auto ys               = declare_parameter<std::vector<double>>("ys", std::vector<double>{});
        auto thetas           = declare_parameter<std::vector<double>>("thetas", std::vector<double>{});

        pub_ = this->create_publisher<mbot_interfaces::msg::Pose2DArray>(
            "/waypoints", rclcpp::QoS(1).transient_local());

        std::vector<Pose> one_loop;
        if (path_name == "square") {
            one_loop = {
                makePose(1.0, 0.0, M_PI_2),
                makePose(1.0, 1.0, M_PI),
                makePose(0.0, 1.0, -M_PI_2),
                makePose(0.0, 0.0, 0.0)
            };
        } else if (path_name == "checkpoint1") {
            auto pts = checkpoint1Points();
            one_loop = withHeadings(pts, 0.0, 0.0, 0.0);
        } else if (path_name == "checkpoint1_round_trip") {
            auto pts = checkpoint1Points();
            std::vector<std::pair<double, double>> all = pts;
            // Back along the same corners, ending at the start
            for (int i = static_cast<int>(pts.size()) - 2; i >= 0; --i) all.push_back(pts[i]);
            all.push_back({0.0, 0.0});
            one_loop = withHeadings(all, 0.0, 0.0, 0.0);
        } else if (path_name == "custom") {
            if (xs.size() != ys.size() || (!thetas.empty() && thetas.size() != xs.size())) {
                RCLCPP_ERROR(get_logger(), "xs, ys (and thetas) must have the same length");
                return;
            }
            std::vector<std::pair<double, double>> pts;
            for (size_t i = 0; i < xs.size(); ++i) pts.push_back({xs[i], ys[i]});
            one_loop = withHeadings(pts, 0.0, 0.0, 0.0);
            for (size_t i = 0; i < thetas.size(); ++i) one_loop[i].theta = thetas[i];
        } else {
            RCLCPP_ERROR(get_logger(), "Unknown path '%s'", path_name.c_str());
            return;
        }

        mbot_interfaces::msg::Pose2DArray goal_array;
        for (int r = 0; r < std::max(1, repeat); ++r) {
            for (auto p : one_loop) {
                p.x *= scale;
                p.y *= scale;
                goal_array.poses.push_back(p);
            }
        }

        // Publish once — transient_local QoS delivers the cached message to late subscribers
        pub_->publish(goal_array);
        RCLCPP_INFO(get_logger(), "Published '%s' path (x%d) with %zu poses.",
                    path_name.c_str(), repeat, goal_array.poses.size());
        for (const auto& p : goal_array.poses) {
            RCLCPP_DEBUG(get_logger(), "  (%.3f, %.3f, %.3f)", p.x, p.y, p.theta);
        }
    }

private:
    rclcpp::Publisher<mbot_interfaces::msg::Pose2DArray>::SharedPtr pub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathPublisher>());
    rclcpp::shutdown();
    return 0;
}
