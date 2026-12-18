#pragma once

#include "common/action_model.hpp"
#include "common/sensor_model.hpp"
#include "common/mapping.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>

#include <algorithm>
#include <vector>
#include <random>

// ParticleFilter class
class ParticleFilter
{
public:
    // Configuration constants
    static constexpr int NUM_PARTICLES = 400;          // tracking mode
    static constexpr int NUM_GLOBAL_PARTICLES = 4000;  // global (unknown start) localization

    ParticleFilter();

    // Initialize all particles at 'pose' and set the action model odometry baseline.
    // With non-zero std values the particles are drawn from a Gaussian around 'pose'.
    void initialize(const geometry_msgs::msg::Pose& pose, const nav_msgs::msg::Odometry& odom,
                    double xy_std = 0.0, double theta_std = 0.0);

    // Global localization: spread particles uniformly over the free space of 'map'
    // with random headings. The filter shrinks back to num_particles_ after it converged.
    void initializeGlobal(const nav_msgs::msg::OccupancyGrid& map, const nav_msgs::msg::Odometry& odom,
                          int num_particles = NUM_GLOBAL_PARTICLES);

    // Main update cycle
    // Full MCL step: prediction + measurement + resample
    // Returns best-estimate pose in the map frame
    geometry_msgs::msg::Pose update(const nav_msgs::msg::Odometry&      odom,
                                    const sensor_msgs::msg::LaserScan&  scan,
                                    const nav_msgs::msg::OccupancyGrid& map);

    // Getters
    const geometry_msgs::msg::Pose&       poseEstimate() const { return pose_estimate_; }
    const nav2_msgs::msg::ParticleCloud&  particleCloud() const { return particle_cloud_; }
    SensorModel&                          sensorModel()        { return sensor_model_; }

    void setNumParticles(int n) { num_particles_ = std::max(10, n); }
    int  numParticles() const { return static_cast<int>(particle_cloud_.particles.size()); }

    // Enable augmented-MCL random particle injection (kidnapped robot recovery)
    void setReinvigoration(bool enable) { reinvigorate_ = enable; }

    // Spread of the particle cloud (position std in m, heading std in rad)
    void spread(double& xy_std, double& theta_std) const;
    bool isConverged(double xy_thresh = 0.10, double theta_thresh = 0.15) const;
    bool inGlobalMode() const { return global_mode_; }

private:
    nav2_msgs::msg::ParticleCloud resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const;
    geometry_msgs::msg::Pose computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const;

    // (Optional) Replace a fraction of low-quality particles with random poses
    void reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud);

    geometry_msgs::msg::Pose randomFreePose(const nav_msgs::msg::OccupancyGrid& map) const;
    void cacheFreeCells(const nav_msgs::msg::OccupancyGrid& map);

    // Data members
    int                           num_particles_;   // number of particles
    nav2_msgs::msg::ParticleCloud particle_cloud_;  // particle cloud with header (frame_id, timestamp) and particles array
    geometry_msgs::msg::Pose      pose_estimate_;   // single best guess

    ActionModel               action_model_;    // motion model
    SensorModel               sensor_model_;    // laser likelihood

    mutable std::mt19937      random_gen;       // pseudo-random generator for resampling

    // Global localization / reinvigoration
    bool   global_mode_{false};
    bool   reinvigorate_{false};
    double w_slow_{0.0}, w_fast_{0.0};
    double alpha_slow_{0.001}, alpha_fast_{0.1};
    double inject_fraction_{0.0};
    std::vector<int> free_cells_;
    const nav_msgs::msg::OccupancyGrid* map_ptr_{nullptr};
};
