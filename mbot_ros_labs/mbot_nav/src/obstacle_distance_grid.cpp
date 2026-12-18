#include "obstacle_distance_grid.hpp"
#include <limits>
#include <cmath>

ObstacleDistanceGrid::ObstacleDistanceGrid()
: width_(0), height_(0), resolution_(0.05f)
{}

void ObstacleDistanceGrid::computeDistFromMap(const nav_msgs::msg::OccupancyGrid &map)
{
    width_ = map.info.width;
    height_ = map.info.height;
    resolution_ = map.info.resolution;
    origin_ = map.info.origin;

    occupancy_ = map.data;
    distances_.assign(width_ * height_, std::numeric_limits<float>::max());

    computeDistances();
}

bool ObstacleDistanceGrid::isCellInGrid(int x, int y) const
{
    return (x >= 0 && x < width_ && y >= 0 && y < height_);
}

float ObstacleDistanceGrid::getDistance(int x, int y) const
{
    if (!isCellInGrid(x, y)) return std::numeric_limits<float>::max();
    return distances_[y * width_ + x];
}

int8_t ObstacleDistanceGrid::getOccupancy(int x, int y) const
{
    if (!isCellInGrid(x, y)) return -1;  // unknown if out of bounds
    return occupancy_[y * width_ + x];
}

void ObstacleDistanceGrid::computeDistances()
{
    std::queue<GridCell> queue;

    // Step 1: Initialize queue with all occupied cells (value >= 50)
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            int idx = y * width_ + x;
            if (occupancy_[idx] >= 50) {
                distances_[idx] = 0.0f;
                queue.emplace(x, y);
            }
        }
    }

    // Brushfire / wavefront expansion that also carries the coordinates of the closest
    // obstacle cell. Every cell stores the Euclidean distance (in meters) to its nearest
    // obstacle. A cell is re-queued whenever a closer obstacle is found, so the result is
    // a very close approximation of the exact Euclidean distance transform.
    //
    // Unknown cells (-1) are not treated as obstacles here; the planners decide how to
    // handle them.
    if (width_ <= 0 || height_ <= 0) return;

    std::vector<int> nearest(width_ * height_, -1);  // index of closest obstacle
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            int idx = y * width_ + x;
            if (occupancy_[idx] >= 50) nearest[idx] = idx;
        }
    }

    static const int dx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    while (!queue.empty()) {
        GridCell cell = queue.front();
        queue.pop();
        int idx = cell.y * width_ + cell.x;
        int src = nearest[idx];
        int sx = src % width_;
        int sy = src / width_;

        for (int k = 0; k < 8; ++k) {
            int nx = cell.x + dx8[k];
            int ny = cell.y + dy8[k];
            if (!isCellInGrid(nx, ny)) continue;
            int nidx = ny * width_ + nx;
            float d = resolution_ * std::hypot(static_cast<float>(nx - sx), static_cast<float>(ny - sy));
            if (d + 1e-6f < distances_[nidx]) {
                distances_[nidx] = d;
                nearest[nidx] = src;
                queue.emplace(nx, ny);
            }
        }
    }
}
