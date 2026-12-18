#include "common/particle_filter.hpp"
#include "common/utils.hpp"
#include "common/moving_laser_scan.hpp"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <rclcpp/rclcpp.hpp>

// Constructor
ParticleFilter::ParticleFilter()
: num_particles_(NUM_PARTICLES),
  action_model_(),
  sensor_model_()
{
    particle_cloud_.particles.resize(num_particles_);

    std::random_device seed_source;
    random_gen = std::mt19937(seed_source());
}

void ParticleFilter::initialize(const geometry_msgs::msg::Pose& pose,
                                const nav_msgs::msg::Odometry& odom,
                                double xy_std, double theta_std)
{
    particle_cloud_.particles.resize(num_particles_);
    const double w = 1.0 / static_cast<double>(num_particles_);
    RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                "uniform weight initialization %f", w);

    const double yaw = yawFromQuaternion(pose.orientation);
    std::normal_distribution<double> nx(0.0, std::max(xy_std, 1e-9));
    std::normal_distribution<double> nt(0.0, std::max(theta_std, 1e-9));

    for (auto& p : particle_cloud_.particles) {
        p.pose   = pose;
        if (xy_std > 0.0) {
            p.pose.position.x += nx(random_gen);
            p.pose.position.y += nx(random_gen);
        }
        if (theta_std > 0.0) {
            p.pose.orientation = quaternionFromYaw(wrapToPi(yaw + nt(random_gen)));
        }
        p.weight = w;
    }
    pose_estimate_ = pose;
    global_mode_   = false;
    w_slow_ = w_fast_ = 0.0;
    action_model_.initialize(odom);
}

void ParticleFilter::cacheFreeCells(const nav_msgs::msg::OccupancyGrid& map)
{
    free_cells_.clear();
    for (size_t i = 0; i < map.data.size(); ++i) {
        if (map.data[i] >= 0 && map.data[i] < 20) free_cells_.push_back(static_cast<int>(i));
    }
}

geometry_msgs::msg::Pose ParticleFilter::randomFreePose(const nav_msgs::msg::OccupancyGrid& map) const
{
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    if (free_cells_.empty()) return pose;

    std::uniform_int_distribution<size_t> pick(0, free_cells_.size() - 1);
    std::uniform_real_distribution<double> jitter(0.0, 1.0);
    std::uniform_real_distribution<double> heading(-M_PI, M_PI);

    const int idx = free_cells_[pick(random_gen)];
    const int w   = static_cast<int>(map.info.width);
    const double res = map.info.resolution;
    pose.position.x = map.info.origin.position.x + (idx % w + jitter(random_gen)) * res;
    pose.position.y = map.info.origin.position.y + (idx / w + jitter(random_gen)) * res;
    pose.orientation = quaternionFromYaw(heading(random_gen));
    return pose;
}

void ParticleFilter::initializeGlobal(const nav_msgs::msg::OccupancyGrid& map,
                                      const nav_msgs::msg::Odometry& odom,
                                      int num_particles)
{
    cacheFreeCells(map);
    particle_cloud_.particles.resize(std::max(10, num_particles));
    const double w = 1.0 / particle_cloud_.particles.size();
    for (auto& p : particle_cloud_.particles) {
        p.pose   = randomFreePose(map);
        p.weight = w;
    }
    pose_estimate_ = computeEstimatePose(particle_cloud_);
    global_mode_   = true;
    w_slow_ = w_fast_ = 0.0;
    action_model_.initialize(odom);
    RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                "Global localization: %zu particles over %zu free cells",
                particle_cloud_.particles.size(), free_cells_.size());
}

// Main update cycle
geometry_msgs::msg::Pose ParticleFilter::update(const nav_msgs::msg::Odometry&     odom,
                                                const sensor_msgs::msg::LaserScan& scan,
                                                const nav_msgs::msg::OccupancyGrid& map)
{
    map_ptr_ = &map;
    sensor_model_.setScoreExponent(global_mode_ ? 4.0 : 1.0);
    bool moved = action_model_.processOdometry(odom);
    if (moved) {
        // only update estimate pose if the robot has moved
        const nav2_msgs::msg::ParticleCloud parent_cloud = particle_cloud_;
        nav2_msgs::msg::ParticleCloud proposal  = action_model_.propagateParticles(particle_cloud_);
        nav2_msgs::msg::ParticleCloud posterior = sensor_model_.weightParticles(proposal, parent_cloud, scan, map);
        pose_estimate_  = computeEstimatePose(posterior);

        // Augmented MCL bookkeeping (short / long term average of the scan likelihood)
        const double w_avg = sensor_model_.lastMeanScore();
        if (w_slow_ <= 0.0) w_slow_ = w_avg;
        if (w_fast_ <= 0.0) w_fast_ = w_avg;
        w_slow_ += alpha_slow_ * (w_avg - w_slow_);
        w_fast_ += alpha_fast_ * (w_avg - w_fast_);

        particle_cloud_ = resampleParticles(posterior);

        // Leave global mode once the cloud has collapsed onto a single pose
        if (global_mode_ && isConverged(0.15, 0.25)) {
            global_mode_ = false;
            RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                        "Global localization converged at (%.2f, %.2f, %.2f)",
                        pose_estimate_.position.x, pose_estimate_.position.y,
                        yawFromQuaternion(pose_estimate_.orientation));
        }

        if (reinvigorate_) reinvigorateParticles(particle_cloud_);
    }

    return pose_estimate_;
}

nav2_msgs::msg::ParticleCloud ParticleFilter::resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    nav2_msgs::msg::ParticleCloud resampled;
    resampled.header = cloud.header;
    if (cloud.particles.empty()) return resampled;

    // In global mode keep the large cloud, otherwise (re)sample down to num_particles_
    const int n_out = global_mode_ ? static_cast<int>(cloud.particles.size()) : num_particles_;
    resampled.particles.reserve(n_out);

    std::uniform_real_distribution<double> unif(0.0, 1.0 / n_out);
    double random_offset = unif(random_gen);

    // Low-variance (systematic) resampling: one random number, then n_out equally
    // spaced pointers through the cumulative weight distribution.
    double cumulative = cloud.particles[0].weight;
    size_t i = 0;
    const double w_new = 1.0 / static_cast<double>(n_out);
    for (int m = 0; m < n_out; ++m) {
        const double u = random_offset + static_cast<double>(m) / n_out;
        while (u > cumulative && i + 1 < cloud.particles.size()) {
            ++i;
            cumulative += cloud.particles[i].weight;
        }
        nav2_msgs::msg::Particle p = cloud.particles[i];
        p.weight = w_new;
        resampled.particles.push_back(p);
    }

    return resampled;
}

// (Optional) Replace a fraction of low-quality particles with random poses
// to recover from catastrophic localization failure ("kidnapped robot").
void ParticleFilter::reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud)
{
    if (!map_ptr_ || w_slow_ <= 0.0) return;
    if (free_cells_.empty()) cacheFreeCells(*map_ptr_);
    if (free_cells_.empty()) return;

    // Inject random particles with probability max(0, 1 - w_fast / w_slow), capped
    inject_fraction_ = std::clamp(1.0 - w_fast_ / w_slow_, 0.0, 0.2);
    if (inject_fraction_ <= 0.0) return;

    std::uniform_real_distribution<double> unif(0.0, 1.0);
    for (auto& p : cloud.particles) {
        if (unif(random_gen) < inject_fraction_) p.pose = randomFreePose(*map_ptr_);
    }
}

geometry_msgs::msg::Pose ParticleFilter::computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    double x=0.0, y=0.0, cos_sum=0.0, sin_sum=0.0;
    double w_sum = 0.0;

    for (const auto& p : cloud.particles) {
        const double w = p.weight;
        const double theta = yawFromQuaternion(p.pose.orientation);

        // Weighted mean position, circular mean heading
        x       += w * p.pose.position.x;
        y       += w * p.pose.position.y;
        cos_sum += w * std::cos(theta);
        sin_sum += w * std::sin(theta);
        w_sum   += w;
    }

    geometry_msgs::msg::Pose est;
    if (w_sum <= 0.0) return pose_estimate_;
    est.position.x = x / w_sum;
    est.position.y = y / w_sum;
    est.position.z = 0.0;
    est.orientation = quaternionFromYaw(std::atan2(sin_sum, cos_sum));
    return est;
}

void ParticleFilter::spread(double& xy_std, double& theta_std) const
{
    const auto& ps = particle_cloud_.particles;
    if (ps.empty()) { xy_std = theta_std = 0.0; return; }
    double mx = 0, my = 0, c = 0, s = 0;
    for (const auto& p : ps) {
        mx += p.pose.position.x;
        my += p.pose.position.y;
        double th = yawFromQuaternion(p.pose.orientation);
        c += std::cos(th);
        s += std::sin(th);
    }
    const double n = static_cast<double>(ps.size());
    mx /= n; my /= n;
    double var = 0;
    for (const auto& p : ps) {
        double dx = p.pose.position.x - mx, dy = p.pose.position.y - my;
        var += dx * dx + dy * dy;
    }
    xy_std = std::sqrt(var / n);
    // Circular standard deviation
    double R = std::clamp(std::hypot(c, s) / n, 1e-9, 1.0);
    theta_std = std::sqrt(-2.0 * std::log(R));
}

bool ParticleFilter::isConverged(double xy_thresh, double theta_thresh) const
{
    double xy, th;
    spread(xy, th);
    return xy < xy_thresh && th < theta_thresh;
}
