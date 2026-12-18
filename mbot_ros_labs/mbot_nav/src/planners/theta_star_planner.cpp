#include "planners/theta_star_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

float ThetaStarPlanner::heuristic(int x1, int y1, int x2, int y2) {
    return std::hypot(x2 - x1, y2 - y1);
}

bool ThetaStarPlanner::isLineFree(const ObstacleDistanceGrid& dist_grid,
                                   float x0, float y0, float x1, float y1)
{
    return planner_utils::isLineFree(dist_grid, x0, y0, x1, y1, params_.line_clearance);
}

std::vector<std::pair<int, int>> ThetaStarPlanner::backtraceWaypoints(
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

bool ThetaStarPlanner::planPath(const ObstacleDistanceGrid& dist_grid,
                                 const geometry_msgs::msg::Pose2D& start,
                                 const geometry_msgs::msg::Pose2D& goal,
                                 mbot_interfaces::msg::Pose2DArray& path)
{
    using namespace planner_utils;
    path.poses.clear();

    const int width = dist_grid.getWidth();
    if (width <= 0 || dist_grid.getHeight() <= 0) return false;

    int start_x = worldToGridX(dist_grid, start.x);
    int start_y = worldToGridY(dist_grid, start.y);
    int goal_x  = worldToGridX(dist_grid, goal.x);
    int goal_y  = worldToGridY(dist_grid, goal.y);
    if (!dist_grid.isCellInGrid(start_x, start_y)) return false;

    bool goal_exact = isTraversable(dist_grid, goal_x, goal_y, params_);
    if (!goal_exact) {
        int gx, gy;
        if (!findNearestTraversable(dist_grid, goal_x, goal_y, params_, gx, gy)) return false;
        goal_x = gx;
        goal_y = gy;
    }

    // Min-priority queue
    std::priority_queue<ThetaStarNode, std::vector<ThetaStarNode>, std::greater<>> open;
    // Hash tables, similar to python's dict
    std::unordered_map<int, float> cost_so_far;
    std::unordered_map<int, int> came_from;
    std::unordered_map<int, char> closed;

    int start_idx = toIndex(start_x, start_y, width);
    int goal_idx  = toIndex(goal_x, goal_y, width);

    open.push({start_x, start_y, 0.0f, heuristic(start_x, start_y, goal_x, goal_y)});
    cost_so_far[start_idx] = 0.0f;
    came_from[start_idx]   = start_idx;

    struct Offset { int x; int y; };
    const std::vector<Offset> connected_neighbors = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},  // Cardinal directions
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1} // Diagonals
    };

    auto cellX = [&](int idx) { return idx % width; };
    auto cellY = [&](int idx) { return idx / width; };
    auto lineFreeCells = [&](int ax, int ay, int bx, int by) {
        return isLineFree(dist_grid,
                          gridToWorldX(dist_grid, ax), gridToWorldY(dist_grid, ay),
                          gridToWorldX(dist_grid, bx), gridToWorldY(dist_grid, by));
    };
    // Cost of a straight segment: length plus the average obstacle penalty at its ends
    auto segmentCost = [&](int ax, int ay, int bx, int by) {
        float len = std::hypot(static_cast<float>(bx - ax), static_cast<float>(by - ay));
        float pen = 0.5f * (obstaclePenalty(dist_grid, ax, ay, params_) +
                            obstaclePenalty(dist_grid, bx, by, params_));
        return len * (1.0f + pen);
    };

    while (!open.empty()) {
        ThetaStarNode current = open.top();
        open.pop();

        int curr_idx = toIndex(current.x, current.y, width);
        if (closed.count(curr_idx)) continue;
        closed[curr_idx] = 1;

        if (curr_idx == goal_idx) {
            // goal reached, generate the path
            auto waypoints_idx = backtraceWaypoints(came_from, goal_idx, width);
            for (size_t i = 0; i < waypoints_idx.size(); ++i) {
                const auto& [x, y] = waypoints_idx[i];
                // generate world frame pose
                geometry_msgs::msg::Pose2D pose;
                pose.x = gridToWorldX(dist_grid, x);
                pose.y = gridToWorldY(dist_grid, y);
                path.poses.push_back(pose);
            }
            path.poses.front().x = start.x;
            path.poses.front().y = start.y;
            if (goal_exact) {
                path.poses.back().x = goal.x;
                path.poses.back().y = goal.y;
            }
            // Heading: face the next waypoint; final waypoint keeps the goal heading
            assignHeadings(path, goal.theta);
            return true;
        }

        // Theta*: the parent of the current node is a candidate "grandparent" for its
        // neighbors. If a neighbor can see it directly we skip the current node.
        const int parent_idx = came_from[curr_idx];
        const int px = cellX(parent_idx), py = cellY(parent_idx);
        const bool current_in_collision = !isTraversable(dist_grid, current.x, current.y, params_);

        // Check 8 neighbors
        for (const auto& offset : connected_neighbors) {
            int nx = current.x + offset.x;
            int ny = current.y + offset.y;

            if (!dist_grid.isCellInGrid(nx, ny)) continue;
            if (dist_grid.getOccupancy(nx, ny) >= 50) continue;
            if (!isTraversable(dist_grid, nx, ny, params_)) {
                bool escaping = current_in_collision &&
                                dist_grid.getDistance(nx, ny) >= dist_grid.getDistance(current.x, current.y);
                if (!escaping) continue;
            }

            int n_idx = toIndex(nx, ny, width);
            if (closed.count(n_idx)) continue;

            int   new_parent;
            float new_cost;
            if (parent_idx != curr_idx && lineFreeCells(px, py, nx, ny)) {
                // Path 2: straight from the grandparent
                new_parent = parent_idx;
                new_cost   = cost_so_far[parent_idx] + segmentCost(px, py, nx, ny);
            } else {
                // Path 1: regular A* step through the current node
                new_parent = curr_idx;
                new_cost   = current.cost + segmentCost(current.x, current.y, nx, ny);
            }

            auto found = cost_so_far.find(n_idx);
            if (found == cost_so_far.end() || new_cost < found->second) {
                cost_so_far[n_idx] = new_cost;
                came_from[n_idx]   = new_parent;
                open.push({nx, ny, new_cost, new_cost + heuristic(nx, ny, goal_x, goal_y)});
            }
        }
    }

    return false;
}
