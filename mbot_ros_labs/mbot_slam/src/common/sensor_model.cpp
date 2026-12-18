#include "common/sensor_model.hpp"
#include "common/utils.hpp"

#include <algorithm>
#include <cmath>

SensorModel::SensorModel()
    : ray_stride_{RAY_STRIDE}
{}

double SensorModel::occupancyToLogOdds(int8_t occupancy) const
{
    if (occupancy < 0) return 0.0;  // Unknown cell
    double p = std::clamp(occupancy / 100.0, 0.01, 0.99);
    return std::log(p / (1.0 - p));
}

bool SensorModel::isCellInGrid(int x, int y, const nav_msgs::msg::OccupancyGrid& map) const
{
    return (x >= 0 && x < static_cast<int>(map.info.width) &&
            y >= 0 && y < static_cast<int>(map.info.height));
}

int8_t SensorModel::getOccupancy(int x, int y, const nav_msgs::msg::OccupancyGrid& map) const
{
    if (!isCellInGrid(x, y, map)) return -1;
    return map.data[y * map.info.width + x];
}

bool SensorModel::worldToGrid(double world_x, double world_y,
                              const nav_msgs::msg::OccupancyGrid& map,
                              int& grid_x, int& grid_y) const
{
    const auto& origin = map.info.origin;
    const float res = map.info.resolution;
    grid_x = static_cast<int>(std::floor((world_x - origin.position.x) / res));
    grid_y = static_cast<int>(std::floor((world_y - origin.position.y) / res));
    return isCellInGrid(grid_x, grid_y, map);
}

double SensorModel::likelihood(const MovingLaserScan& scan,
                               const nav_msgs::msg::OccupancyGrid& map) const
{
    double score = 0.0;
    int ray_count = 0;
    const float res = map.info.resolution;

    for (const auto& ray : scan) {
        if ((ray_count++ % ray_stride_) != 0) continue;

        // Lidar is mounted backward (180 degree offset)
        double angle = wrapToPi(ray.theta + M_PI);
        double dx = std::cos(angle);
        double dy = std::sin(angle);

        // Ray endpoint
        double end_x = ray.origin.x + ray.range * dx;
        double end_y = ray.origin.y + ray.range * dy;

        int gx, gy;
        if (!worldToGrid(end_x, end_y, map, gx, gy)) continue;

        // Check endpoint cell
        double log_odds = occupancyToLogOdds(getOccupancy(gx, gy, map));
        if (log_odds > 0) { 
            // The endpoint is a hit: the beam ended in an occupied cell
            score += log_odds;
            continue;
        }

        // Not a hit: the wall may be one cell further along the beam ...
        int ax, ay;
        if (worldToGrid(end_x + res * dx, end_y + res * dy, map, ax, ay)) {
            double lo_after = occupancyToLogOdds(getOccupancy(ax, ay, map));
            if (lo_after > 0) {
                score += ADJACENT_FRACTION * lo_after;
                continue;
            }
        }
        // ... or one cell before it
        int bx, by;
        if (worldToGrid(end_x - res * dx, end_y - res * dy, map, bx, by)) {
            double lo_before = occupancyToLogOdds(getOccupancy(bx, by, map));
            if (lo_before > 0) {
                score += ADJACENT_FRACTION * lo_before;
            }
        }
    }

    return score;
}

nav2_msgs::msg::ParticleCloud SensorModel::weightParticles(const nav2_msgs::msg::ParticleCloud& proposal,
                                                           const nav2_msgs::msg::ParticleCloud& parent_cloud,
                                                           const sensor_msgs::msg::LaserScan&   scan,
                                                           const nav_msgs::msg::OccupancyGrid&  map) const
{
    nav2_msgs::msg::ParticleCloud posterior = proposal;
    double sum_w = 0.0;
    double max_w = 0.0;

    for (size_t i = 0; i < posterior.particles.size(); ++i) {
        MovingLaserScan deskewed_scan(scan, parent_cloud.particles[i].pose, proposal.particles[i].pose);
        posterior.particles[i].weight = likelihood(deskewed_scan, map);
        sum_w += posterior.particles[i].weight;
        max_w = std::max(max_w, posterior.particles[i].weight);
    }

    last_mean_score_ = posterior.particles.empty() ? 0.0 : sum_w / posterior.particles.size();

    if (score_exponent_ > 1.0 && max_w > 0.0) {
        sum_w = 0.0;
        for (auto& p : posterior.particles) {
            p.weight = std::pow(p.weight / max_w, score_exponent_);
            sum_w += p.weight;
        }
    }

    // Avoid division by zero
    if (sum_w <= 0.0) {
        const double w = 1.0 / static_cast<double>(posterior.particles.size());
        for (auto& p : posterior.particles) p.weight = w;
        return posterior;
    }

    // Normalize
    for (auto& p : posterior.particles) p.weight /= sum_w;

    return posterior;
}
