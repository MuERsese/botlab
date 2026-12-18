#pragma once

#include <vector>
#include <optional>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include "obstacle_distance_grid.hpp"

// Frontier-based exploration.
//
// 1) A wavefront (breadth-first search) is grown from the robot through free cells that the
//    robot can physically occupy (clearance >= robot_clearance). The BFS depth gives the
//    travel distance to every reachable cell.
// 2) Every reached free cell that touches an unknown cell is a frontier cell.
// 3) Frontier cells are clustered (single-link, max_cluster_link_distance) and tiny clusters
//    are discarded as noise.
// 4) For each cluster the goal is the reachable cell of the cluster closest to its centroid.
//    The cluster with the smallest travel cost (BFS distance minus a small size bonus) wins.
//    Goals that previously failed are blacklisted.
class FrontierExplorer
{
public:
    FrontierExplorer() = default;

    std::optional<geometry_msgs::msg::Pose2D> selectGoal(
        const geometry_msgs::msg::Pose2D &robot_pose,
        const ObstacleDistanceGrid &dist_grid);

    // True if there is still a frontier cluster within `radius` of (x, y)
    bool frontierNear(double x, double y, double radius) const;

    // Remember an unreachable goal so it is not selected again
    void blacklist(double x, double y) { blacklist_.push_back({x, y}); }
    void clearBlacklist() { blacklist_.clear(); }

    const std::vector<geometry_msgs::msg::Point>& lastCentroids() const { return last_centroids_; }

    // Minimum distance (meters) to consider a frontier
    double min_frontier_distance = 0.1;

    // Clearance (meters) required around robot positions from obstacles
    double robot_clearance = 0.15;

    // Distance (meters) for clustering nearby frontiers
    double max_cluster_link_distance = 0.15;

    // Clusters shorter than this (meters of frontier) are ignored
    double min_cluster_length = 0.10;

    // Radius (meters) around blacklisted goals
    double blacklist_radius = 0.25;

    // Bonus (meters of travel) per meter of frontier length
    double size_bonus = 0.5;

private:
    struct Cluster {
        std::vector<int> cells;   // grid indices of frontier cells
        double cx{0}, cy{0};      // centroid (world)
    };

    // Detects frontier cells and returns their world coordinates
    std::vector<geometry_msgs::msg::Point> detectFrontiers(
        int robot_gx, int robot_gy,
        const ObstacleDistanceGrid &dist_grid);

    // Clusters frontier points by distance threshold, returns centroids
    std::vector<geometry_msgs::msg::Point> clusterFrontiers(
        const std::vector<geometry_msgs::msg::Point> &frontiers);

    bool isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid);

    geometry_msgs::msg::Point gridToWorld(
        int x, int y,
        const ObstacleDistanceGrid &dist_grid);

    bool isFree(int x, int y, const ObstacleDistanceGrid &g) const;
    bool isBlacklisted(double x, double y) const;

    // Results of the last BFS
    std::vector<int>   bfs_dist_;          // BFS depth (cells), -1 = unreached
    std::vector<int>   frontier_idx_;      // grid index of each detected frontier point
    std::vector<Cluster> clusters_;
    std::vector<geometry_msgs::msg::Point> last_centroids_;
    std::vector<std::pair<double, double>> blacklist_;
    int width_{0};
    double res_{0.05};
};
