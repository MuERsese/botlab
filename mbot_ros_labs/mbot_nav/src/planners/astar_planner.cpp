#include "planners/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace planner_utils;

float AStarPlanner::heuristic(int x1, int y1, int x2, int y2) {
    // Euclidean distance in cells: admissible for an 8-connected grid with
    // step costs >= the geometric step length.
    return std::hypot(x2 - x1, y2 - y1);
}

bool AStarPlanner::isLineFree(const ObstacleDistanceGrid& dist_grid, float x0, float y0, float x1, float y1)
{
    return planner_utils::isLineFree(dist_grid, x0, y0, x1, y1, params_.line_clearance);
}

std::vector<std::pair<int, int>> AStarPlanner::backtraceWaypoints(
    const std::unordered_map<int, int>& came_from, int goal_idx, int width)
{
    std::vector<std::pair<int, int>> path;
    int current = goal_idx;

    while (true) {
        path.emplace_back(current % width, current / width);
        int next = came_from.at(current);
        if (next == current) break; // We found the start node!
        current = next;
    }

    std::reverse(path.begin(), path.end());
    return path;
}

bool AStarPlanner::planPath(const ObstacleDistanceGrid& dist_grid,
                            const geometry_msgs::msg::Pose2D& start,
                            const geometry_msgs::msg::Pose2D& goal,
                            mbot_interfaces::msg::Pose2DArray& path) {
    path.poses.clear();

    mbot_interfaces::msg::Pose2DArray raw_path;

    const int width = dist_grid.getWidth();
    if (width <= 0 || dist_grid.getHeight() <= 0) return false;

    // start and goal in grid coordinates
    int start_x = worldToGridX(dist_grid, start.x);
    int start_y = worldToGridY(dist_grid, start.y);
    int goal_x  = worldToGridX(dist_grid, goal.x);
    int goal_y  = worldToGridY(dist_grid, goal.y);

    if (!dist_grid.isCellInGrid(start_x, start_y)) return false;

    // If the goal is inside an obstacle / too close to a wall, snap it to the closest
    // valid cell. The exact goal is only used when it is valid.
    bool goal_exact = isTraversable(dist_grid, goal_x, goal_y, params_);
    if (!goal_exact) {
        int gx, gy;
        if (!findNearestTraversable(dist_grid, goal_x, goal_y, params_, gx, gy)) return false;
        goal_x = gx;
        goal_y = gy;
    }

    // Min-priority queue
    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<>> open;
    // Hash tables, similar to python's dict
    std::unordered_map<int, float> cost_so_far;
    std::unordered_map<int, int> came_from;

    int start_idx = toIndex(start_x, start_y, width);
    int goal_idx = toIndex(goal_x, goal_y, width);

    open.push({start_x, start_y, 0.0f, heuristic(start_x, start_y, goal_x, goal_y)});
    cost_so_far[start_idx] = 0.0f;
    came_from[start_idx] = start_idx;

    struct Offset { int x; int y; };
    const std::vector<Offset> connected_neighbors = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},  // Cardinal directions
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1} // Diagonals
    };

    while (!open.empty()) {
        AStarNode current = open.top();
        open.pop();

        int curr_idx = toIndex(current.x, current.y, width);

        // Skip stale queue entries (a cheaper route to this cell was found later)
        auto it = cost_so_far.find(curr_idx);
        if (it != cost_so_far.end() && current.cost > it->second + 1e-4f) continue;

        if (curr_idx == goal_idx) {
            // goal reached, generate the path
            auto waypoints_idx = backtraceWaypoints(came_from, goal_idx, width);
            for (size_t i = 0; i < waypoints_idx.size(); ++i) {
                const auto& [x, y] = waypoints_idx[i];
                // generate world frame pose (cell center)
                geometry_msgs::msg::Pose2D pose;
                pose.x = gridToWorldX(dist_grid, x);
                pose.y = gridToWorldY(dist_grid, y);
                raw_path.poses.push_back(pose);
            }
            // Use the exact continuous start / goal positions at the ends
            raw_path.poses.front().x = start.x;
            raw_path.poses.front().y = start.y;
            if (goal_exact) {
                raw_path.poses.back().x = goal.x;
                raw_path.poses.back().y = goal.y;
            }
            // Heading: each waypoint faces the next one, the last one keeps the goal heading
            assignHeadings(raw_path, goal.theta);

            path = smoothPath(dist_grid, raw_path);
            return true;
        }

        const bool current_in_collision = !isTraversable(dist_grid, current.x, current.y, params_);
        const float current_dist = dist_grid.getDistance(current.x, current.y);

        for (const auto& offset : connected_neighbors) {
            int nx = current.x + offset.x;
            int ny = current.y + offset.y;

            if (!dist_grid.isCellInGrid(nx, ny)) continue;
            if (dist_grid.getOccupancy(nx, ny) >= 50) continue;

            if (!isTraversable(dist_grid, nx, ny, params_)) {
                // Allow the robot to escape when it starts too close to a wall: moving
                // to a cell that is further from obstacles is permitted.
                bool escaping = current_in_collision &&
                                dist_grid.getDistance(nx, ny) >= current_dist &&
                                (dist_grid.getOccupancy(nx, ny) >= 0 || params_.allow_unknown);
                if (!escaping) continue;
            }

            // Diagonal corner cutting: both orthogonal neighbors must be free
            if (offset.x != 0 && offset.y != 0) {
                if (dist_grid.getOccupancy(current.x + offset.x, current.y) >= 50 ||
                    dist_grid.getOccupancy(current.x, current.y + offset.y) >= 50) {
                    continue;
                }
            }

            const float step = (offset.x != 0 && offset.y != 0) ? static_cast<float>(M_SQRT2) : 1.0f;
            const float new_cost = current.cost +
                                   step * (1.0f + obstaclePenalty(dist_grid, nx, ny, params_));

            int n_idx = toIndex(nx, ny, width);
            auto found = cost_so_far.find(n_idx);
            if (found == cost_so_far.end() || new_cost < found->second) {
                cost_so_far[n_idx] = new_cost;
                came_from[n_idx]   = curr_idx;
                open.push({nx, ny, new_cost, new_cost + heuristic(nx, ny, goal_x, goal_y)});
            }
        }
    }

    return false;
}

mbot_interfaces::msg::Pose2DArray AStarPlanner::smoothPath(
    const ObstacleDistanceGrid& dist_grid, const mbot_interfaces::msg::Pose2DArray& raw_path)
{
    mbot_interfaces::msg::Pose2DArray pruned;
    if (raw_path.poses.empty()) return pruned;

    // Greedy line-of-sight pruning: from the current anchor, jump to the furthest waypoint
    // that can be reached in a straight, collision-free line. All waypoints in between
    // are dropped.
    const size_t n = raw_path.poses.size();
    size_t anchor = 0;
    pruned.poses.push_back(raw_path.poses.front());

    while (anchor < n - 1) {
        size_t next = anchor + 1;  // always make progress
        // Walk forward while the straight line stays free; stop at the first blocked one.
        for (size_t j = anchor + 2; j < n; ++j) {
            if (isLineFree(dist_grid,
                           raw_path.poses[anchor].x, raw_path.poses[anchor].y,
                           raw_path.poses[j].x, raw_path.poses[j].y)) {
                next = j;
            } else {
                break;
            }
        }
        pruned.poses.push_back(raw_path.poses[next]);
        anchor = next;
    }

    // Drop a near-duplicate first waypoint (the robot is already there)
    if (pruned.poses.size() > 2) {
        const auto& a = pruned.poses[0];
        const auto& b = pruned.poses[1];
        if (std::hypot(a.x - b.x, a.y - b.y) < 0.02) pruned.poses.erase(pruned.poses.begin() + 1);
    }

    assignHeadings(pruned, raw_path.poses.back().theta);
    return pruned;
}
