#pragma once

// Helpers shared by the grid planners (A*, Theta*).

#include "obstacle_distance_grid.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

struct PlannerParams {
    float robot_radius     = 0.12f;  // m, cells closer than this to an obstacle are forbidden
    float safe_distance    = 0.25f;  // m, cells closer than this get an extra cost
    float obstacle_weight  = 8.0f;   // scale of the soft obstacle cost
    float line_clearance   = 0.15f;  // m, clearance required for straight-line shortcuts
    bool  allow_unknown    = false;  // allow planning through unknown (-1) cells
    float goal_search_radius = 0.40f;  // m, snap an invalid goal to the closest valid cell
};

namespace planner_utils {

inline int worldToGridX(const ObstacleDistanceGrid& g, double x)
{
    return static_cast<int>(std::floor((x - g.getOrigin().position.x) / g.getResolution()));
}

inline int worldToGridY(const ObstacleDistanceGrid& g, double y)
{
    return static_cast<int>(std::floor((y - g.getOrigin().position.y) / g.getResolution()));
}

// World coordinates of a cell center
inline double gridToWorldX(const ObstacleDistanceGrid& g, int x)
{
    return (x + 0.5) * g.getResolution() + g.getOrigin().position.x;
}

inline double gridToWorldY(const ObstacleDistanceGrid& g, int y)
{
    return (y + 0.5) * g.getResolution() + g.getOrigin().position.y;
}

inline bool isTraversable(const ObstacleDistanceGrid& g, int x, int y, const PlannerParams& p)
{
    if (!g.isCellInGrid(x, y)) return false;
    int8_t occ = g.getOccupancy(x, y);
    if (occ >= 50) return false;
    if (occ < 0 && !p.allow_unknown) return false;
    return g.getDistance(x, y) >= p.robot_radius;
}

// Extra cost (per meter travelled) of being close to obstacles
inline float obstaclePenalty(const ObstacleDistanceGrid& g, int x, int y, const PlannerParams& p)
{
    float d = g.getDistance(x, y);
    if (d >= p.safe_distance) return 0.0f;
    float span = std::max(1e-3f, p.safe_distance - p.robot_radius);
    float r = std::clamp((p.safe_distance - d) / span, 0.0f, 1.0f);
    return p.obstacle_weight * r * r;
}

// Breadth-first search for the closest traversable cell around (gx, gy).
inline bool findNearestTraversable(const ObstacleDistanceGrid& g, int gx, int gy,
                                   const PlannerParams& p, int& ox, int& oy)
{
    if (isTraversable(g, gx, gy, p)) { ox = gx; oy = gy; return true; }
    const int w = g.getWidth(), h = g.getHeight();
    if (w <= 0 || h <= 0) return false;
    const int max_r = static_cast<int>(p.goal_search_radius / g.getResolution());

    std::vector<char> seen(static_cast<size_t>(w) * h, 0);
    std::queue<std::pair<int, int>> q;
    auto push = [&](int x, int y) {
        if (!g.isCellInGrid(x, y)) return;
        size_t i = static_cast<size_t>(y) * w + x;
        if (seen[i]) return;
        seen[i] = 1;
        q.emplace(x, y);
    };
    push(std::clamp(gx, 0, w - 1), std::clamp(gy, 0, h - 1));
    while (!q.empty()) {
        auto [x, y] = q.front();
        q.pop();
        if (std::abs(x - gx) > max_r || std::abs(y - gy) > max_r) continue;
        if (isTraversable(g, x, y, p)) { ox = x; oy = y; return true; }
        push(x + 1, y); push(x - 1, y); push(x, y + 1); push(x, y - 1);
    }
    return false;
}

// Straight-line clearance check in world coordinates
inline bool isLineFree(const ObstacleDistanceGrid& g, float x0, float y0, float x1, float y1,
                       float clearance)
{
    const float step = g.getResolution() * 0.5f;
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float dist = std::hypot(dx, dy);
    if (dist < 1e-6f) return true;
    const int n = static_cast<int>(std::ceil(dist / step));
    for (int i = 0; i <= n; ++i) {
        float t = static_cast<float>(i) / n;
        int gx = worldToGridX(g, x0 + t * dx);
        int gy = worldToGridY(g, y0 + t * dy);
        if (!g.isCellInGrid(gx, gy)) return false;
        if (g.getOccupancy(gx, gy) >= 50) return false;
        if (g.getDistance(gx, gy) < clearance) return false;
    }
    return true;
}

// Each waypoint faces the next one; the last waypoint keeps the goal heading.
inline void assignHeadings(mbot_interfaces::msg::Pose2DArray& path, double goal_theta)
{
    const size_t n = path.poses.size();
    for (size_t i = 0; i + 1 < n; ++i) {
        path.poses[i].theta = std::atan2(path.poses[i + 1].y - path.poses[i].y,
                                         path.poses[i + 1].x - path.poses[i].x);
    }
    if (n > 0) path.poses[n - 1].theta = goal_theta;
}

}  // namespace planner_utils
