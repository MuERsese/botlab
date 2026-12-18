#include "frontier_explorer.hpp"
#include <queue>
#include <map>
#include <limits>
#include <unordered_map>
#include "rclcpp/rclcpp.hpp"

namespace {
const int kDx8[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
const int kDy8[8] = {0, 0, -1, 1, -1, 1, -1, 1};
}

bool FrontierExplorer::isFree(int x, int y, const ObstacleDistanceGrid &g) const
{
    if (!g.isCellInGrid(x, y)) return false;
    int8_t occ = g.getOccupancy(x, y);
    return occ >= 0 && occ < 50;
}

bool FrontierExplorer::isBlacklisted(double x, double y) const
{
    for (const auto& [bx, by] : blacklist_) {
        if (std::hypot(x - bx, y - by) < blacklist_radius) return true;
    }
    return false;
}

bool FrontierExplorer::frontierNear(double x, double y, double radius) const
{
    for (const auto& c : clusters_) {
        if (std::hypot(c.cx - x, c.cy - y) < radius) return true;
    }
    return false;
}

std::optional<geometry_msgs::msg::Pose2D> FrontierExplorer::selectGoal(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid)
{
    // Convert robot pose to grid coordinates
    int robot_gx = static_cast<int>(std::floor((robot_pose.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution()));
    int robot_gy = static_cast<int>(std::floor((robot_pose.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution()));

    // Detect frontier cells
    auto raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid);

    if (raw_frontiers.empty()) {
        clusters_.clear();
        last_centroids_.clear();
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No frontiers found");
        return std::nullopt;
    }

    RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "Found %zu frontier points", raw_frontiers.size());

    // Cluster frontiers by distance
    auto clustered = clusterFrontiers(raw_frontiers);
    last_centroids_ = clustered;

    // Pick the cluster with the lowest travel cost
    const double res = dist_grid.getResolution();
    double best_score = std::numeric_limits<double>::max();
    geometry_msgs::msg::Point best_frontier;

    for (const auto& cluster : clusters_) {
        // Reachable cell of this cluster closest to the centroid
        int best_cell = -1;
        double best_d = std::numeric_limits<double>::max();
        for (int idx : cluster.cells) {
            auto p = gridToWorld(idx % width_, idx / width_, dist_grid);
            double d = std::hypot(p.x - cluster.cx, p.y - cluster.cy);
            if (d < best_d) { best_d = d; best_cell = idx; }
        }
        if (best_cell < 0) continue;

        auto target = gridToWorld(best_cell % width_, best_cell / width_, dist_grid);
        double straight = std::hypot(target.x - robot_pose.x, target.y - robot_pose.y);

        // Skip if too close to robot
        if (straight < min_frontier_distance) continue;
        if (isBlacklisted(target.x, target.y)) continue;

        double travel = bfs_dist_[best_cell] * res;
        double length = cluster.cells.size() * res;
        double score  = travel - size_bonus * std::min(length, 1.0);

        if (score < best_score) {
            best_score = score;
            best_frontier = target;
        }
    }

    // Check if we found a valid frontier
    if (best_score == std::numeric_limits<double>::max()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No valid frontiers (all too close or blacklisted)");
        return std::nullopt;
    }

    // Calculate heading toward the frontier
    double dx = best_frontier.x - robot_pose.x;
    double dy = best_frontier.y - robot_pose.y;
    double approach_angle = std::atan2(dy, dx);

    geometry_msgs::msg::Pose2D goal;
    goal.x = best_frontier.x;
    goal.y = best_frontier.y;
    goal.theta = approach_angle;

    return goal;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::detectFrontiers(
    int robot_gx, int robot_gy,
    const ObstacleDistanceGrid &dist_grid)
{
    int width = dist_grid.getWidth();
    int height = dist_grid.getHeight();
    width_ = width;
    res_ = dist_grid.getResolution();
    std::vector<geometry_msgs::msg::Point> frontier_points;
    frontier_idx_.clear();
    if (width <= 0 || height <= 0) return frontier_points;

    bfs_dist_.assign(static_cast<size_t>(width) * height, -1);

    // If the robot cell itself is not free (e.g. right at start-up, or pose slightly
    // inside an inflated wall), seed the search from the closest free cell.
    int sx = robot_gx, sy = robot_gy;
    if (!isFree(sx, sy, dist_grid)) {
        bool found = false;
        for (int r = 1; r <= 20 && !found; ++r) {
            for (int dy = -r; dy <= r && !found; ++dy) {
                for (int dx = -r; dx <= r && !found; ++dx) {
                    if (isFree(robot_gx + dx, robot_gy + dy, dist_grid)) {
                        sx = robot_gx + dx; sy = robot_gy + dy; found = true;
                    }
                }
            }
        }
        if (!found) return frontier_points;
    }

    // Wavefront BFS through free space.
    //  - every free cell reached is checked for being a frontier
    //  - the wave only continues through cells the robot fits in (clearance), except
    //    around the start cell so that a robot close to a wall can still get out
    std::queue<int> q;
    int start_idx = sy * width + sx;
    bfs_dist_[start_idx] = 0;
    q.push(start_idx);

    while (!q.empty()) {
        int idx = q.front();
        q.pop();
        int x = idx % width, y = idx / width;

        if (isFrontierCell(x, y, dist_grid)) {
            frontier_points.push_back(gridToWorld(x, y, dist_grid));
            frontier_idx_.push_back(idx);
        }

        bool can_expand = dist_grid.getDistance(x, y) >= robot_clearance ||
                          bfs_dist_[idx] * dist_grid.getResolution() < robot_clearance;
        if (!can_expand) continue;

        for (int k = 0; k < 8; ++k) {
            int nx = x + kDx8[k], ny = y + kDy8[k];
            if (!isFree(nx, ny, dist_grid)) continue;
            int nidx = ny * width + nx;
            if (bfs_dist_[nidx] >= 0) continue;
            bfs_dist_[nidx] = bfs_dist_[idx] + 1;
            q.push(nidx);
        }
    }

    return frontier_points;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::clusterFrontiers(
    const std::vector<geometry_msgs::msg::Point> &frontiers)
{
    clusters_.clear();
    if (frontiers.empty()) return {};

    std::vector<geometry_msgs::msg::Point> centroids;

    // Single-link clustering accelerated with a spatial hash (bucket = link distance)
    const double link = max_cluster_link_distance;
    auto bucketKey = [](long long bx, long long by) {
        return (static_cast<unsigned long long>(bx) << 32) ^
               (static_cast<unsigned long long>(by) & 0xffffffffULL);
    };
    auto key = [&](double x, double y) {
        return bucketKey(static_cast<long long>(std::floor(x / link)),
                         static_cast<long long>(std::floor(y / link)));
    };
    std::unordered_map<unsigned long long, std::vector<int>> buckets;
    for (size_t i = 0; i < frontiers.size(); ++i) {
        buckets[key(frontiers[i].x, frontiers[i].y)].push_back(static_cast<int>(i));
    }

    std::vector<char> assigned(frontiers.size(), 0);
    for (size_t seed = 0; seed < frontiers.size(); ++seed) {
        if (assigned[seed]) continue;
        Cluster cluster;
        std::queue<int> q;
        q.push(static_cast<int>(seed));
        assigned[seed] = 1;
        double sum_x = 0, sum_y = 0;

        while (!q.empty()) {
            int i = q.front();
            q.pop();
            cluster.cells.push_back(frontier_idx_[i]);
            sum_x += frontiers[i].x;
            sum_y += frontiers[i].y;

            long long bx = static_cast<long long>(std::floor(frontiers[i].x / link));
            long long by = static_cast<long long>(std::floor(frontiers[i].y / link));
            for (long long ox = -1; ox <= 1; ++ox) {
                for (long long oy = -1; oy <= 1; ++oy) {
                    auto it = buckets.find(bucketKey(bx + ox, by + oy));
                    if (it == buckets.end()) continue;
                    for (int j : it->second) {
                        if (assigned[j]) continue;
                        if (std::hypot(frontiers[j].x - frontiers[i].x,
                                       frontiers[j].y - frontiers[i].y) <= link) {
                            assigned[j] = 1;
                            q.push(j);
                        }
                    }
                }
            }
        }

        cluster.cx = sum_x / cluster.cells.size();
        cluster.cy = sum_y / cluster.cells.size();
        clusters_.push_back(cluster);
    }

    // Remove clusters that are too small to be real frontiers (sensor noise)
    {
        size_t min_cells = static_cast<size_t>(std::max(1.0, min_cluster_length / res_));
        std::vector<Cluster> kept;
        for (auto& c : clusters_) {
            if (c.cells.size() >= min_cells) kept.push_back(std::move(c));
        }
        clusters_.swap(kept);
    }

    for (const auto& c : clusters_) {
        geometry_msgs::msg::Point centroid;
        centroid.x = c.cx;
        centroid.y = c.cy;
        centroid.z = 0.0;
        centroids.push_back(centroid);
    }

    return centroids;
}

bool FrontierExplorer::isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid)
{
    // Must be in bounds
    if (!dist_grid.isCellInGrid(x, y)) {
        return false;
    }

    // Must be a free cell (known and below the occupied threshold)
    if (!isFree(x, y, dist_grid)) {
        return false;
    }

    // Must be adjacent to unknown cell (8-connectivity)
    for (int i = 0; i < 8; ++i) {
        int nx = x + kDx8[i];
        int ny = y + kDy8[i];
        if (dist_grid.isCellInGrid(nx, ny)) {
            if (dist_grid.getOccupancy(nx, ny) == -1) {
                return true;  // Adjacent to unknown
            }
        }
    }

    return false;
}

geometry_msgs::msg::Point FrontierExplorer::gridToWorld(
    int x, int y,
    const ObstacleDistanceGrid &dist_grid)
{
    geometry_msgs::msg::Point pt;
    pt.x = dist_grid.getOrigin().position.x + (x + 0.5) * dist_grid.getResolution();
    pt.y = dist_grid.getOrigin().position.y + (y + 0.5) * dist_grid.getResolution();
    pt.z = 0.0;
    return pt;
}
