#ifndef SLAM_PARTICLE_FILTER_HPP
#define SLAM_PARTICLE_FILTER_HPP

#include <vector>
#include <algorithm>

#include <mbot_lcm_msgs/lidar_t.hpp>
#include <mbot_lcm_msgs/particle_t.hpp>
#include <mbot_lcm_msgs/particles_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>

#include <slam/occupancy_grid.hpp>
#include <slam/sensor_model.hpp>
#include <slam/action_model.hpp>

typedef std::vector<mbot_lcm_msgs::particle_t> ParticleList;

static ParticleList importanceSample(const int num_particles, const ParticleList& particles) {
    ParticleList samples;

    if (num_particles < 1 || particles.size() < 1) return samples;

    std::random_device rd{};
    std::mt19937 gen{rd()};
    std::uniform_real_distribution<float> distribution(0.0, 1.0);

    while (samples.size() < num_particles) {
        float r = distribution(gen);
        int idx = 0;
        float sum = particles[idx].weight;
        while ((sum < r) && (idx < (num_particles - 1))) {
            ++idx;
            sum += particles[idx].weight;
        }
        samples.push_back(particles[idx]);
    }

    return samples;
};

// One random offset places N samples 1/N apart on the cumulative weight
// distribution, so a single forward pass selects their parents.
static ParticleList lowVarianceSample(const int num_particles, const ParticleList& particles) {
    ParticleList samples;

    if (num_particles < 1 || particles.size() < 1) return samples;

    std::random_device rd{};
    std::mt19937 gen{rd()};
    std::uniform_real_distribution<float> distribution(0.0, 1.0 / num_particles);

    float r = distribution(gen);
    size_t idx = 0;
    float s = particles[idx].weight;

    for (int i = 0; i < num_particles; ++i) {
        float u = r + i * 1. / num_particles;
        while ((u > s) && (idx < (num_particles - 1))) {
            ++idx;
            s += particles[idx].weight;
        }
        samples.push_back(particles[idx]);
    }

    return samples;
};

class SamplingAugmentation {
public:
    SamplingAugmentation(float slow_rate, float fast_rate, int num_particles, float max_rate = 1.0)
        : slow_rate_(slow_rate), fast_rate_(fast_rate), slow_average_weight_(1 / num_particles),
          fast_average_weight_(1 / num_particles), max_rate_(max_rate),
          generator(std::random_device()()), uniform_distribution(0.0, 1.0), rand_sample_prob_(0) {}

    bool sample_randomly() { return uniform_distribution(generator) < rand_sample_prob_; }

    void insert_average_weight(float avg_w) {
        slow_average_weight_ += slow_rate_ * (avg_w - slow_average_weight_);
        fast_average_weight_ += fast_rate_ * (avg_w - fast_average_weight_);
        rand_sample_prob_ = std::max<float>(0.0, 1 - fast_average_weight_ / slow_average_weight_);
        rand_sample_prob_ = std::min<float>(rand_sample_prob_, max_rate_);
    }

private:
    float slow_average_weight_, fast_average_weight_;
    float slow_rate_, fast_rate_, max_rate_;
    float rand_sample_prob_;
    std::default_random_engine generator;
    std::uniform_real_distribution<double> uniform_distribution;
};

class RandomPoseSampler {
public:
    RandomPoseSampler() : max_attempts_(1000), start_x_(0), end_x_(1), start_y_(0), end_y_(1) {}

    RandomPoseSampler(const std::vector<float>& map_bounds, const int max_attempts = 1000)
        : max_attempts_(max_attempts) {
        if (map_bounds.size() != 4) {
            std::cout << "RandomPoseSampler: WARNING! Bounds should have length 4." << std::endl;
        }
        start_x_ = map_bounds[0];
        end_x_ = map_bounds[1];
        start_y_ = map_bounds[2];
        end_y_ = map_bounds[3];

        distr_x = std::uniform_real_distribution<double>(start_x_, end_x_);
        distr_y = std::uniform_real_distribution<double>(start_y_, end_y_);
        distr_theta = std::uniform_real_distribution<double>(-M_PI, M_PI);
    }

    mbot_lcm_msgs::pose2D_t get_pose() {
        std::random_device random_device;
        std::default_random_engine random_engine(random_device());

        mbot_lcm_msgs::pose2D_t pose;
        pose.x = distr_x(random_engine);
        pose.y = distr_y(random_engine);
        pose.theta = distr_theta(random_engine);
        pose.utime = 0;
        return pose;
    }

    mbot_lcm_msgs::pose2D_t get_pose(const OccupancyGrid& map) {
        for (int i; i < max_attempts_; i++) {
            mbot_lcm_msgs::pose2D_t pose = get_pose();

            auto cell = global_position_to_grid_cell(Point<double>(pose.x, pose.y), map);

            if (!map.isCellOccupied(cell.x, cell.y)) {
                return pose;
            }
        }

        return get_pose();
    }

    mbot_lcm_msgs::particle_t get_particle() {
        mbot_lcm_msgs::particle_t p;
        p.pose = p.parent_pose = get_pose();
        p.weight = 0;
        return p;
    }

    mbot_lcm_msgs::particle_t get_particle(const OccupancyGrid& map) {
        mbot_lcm_msgs::particle_t p;
        p.pose = p.parent_pose = get_pose(map);
        p.weight = 0;
        return p;
    }

private:
    int max_attempts_;
    float start_x_, end_x_, start_y_, end_y_;
    std::uniform_real_distribution<double> distr_x, distr_y, distr_theta;
};

// Estimate position and heading from a weighted set of poses.
class ParticleFilter {
public:
    ParticleFilter(int numParticles);

    void initializeFilterAtPose(const mbot_lcm_msgs::pose2D_t& pose);

    // The map must contain free cells for rejection sampling.
    void initializeFilterRandomly(const OccupancyGrid& map);

    mbot_lcm_msgs::pose2D_t updateFilter(const mbot_lcm_msgs::pose2D_t& odometry,
                                         const mbot_lcm_msgs::lidar_t& laser, const OccupancyGrid& map);

    // Propagate particles from odometry without scoring a lidar scan.
    mbot_lcm_msgs::pose2D_t updateFilterActionOnly(const mbot_lcm_msgs::pose2D_t& odometry);

    mbot_lcm_msgs::pose2D_t poseEstimate(void) const;

    mbot_lcm_msgs::particles_t particles(void) const;

    void resetOdometry(const mbot_lcm_msgs::pose2D_t& odometry);

private:
    ParticleList posterior_;
    mbot_lcm_msgs::pose2D_t posteriorPose_;

    ActionModel actionModel_;
    SensorModel sensorModel_;
    float distribution_quality;
    float quality_reinvigoration_percentage;

    int kNumParticles_;

    ParticleList resamplePosteriorDistribution(const bool keep_best = true,
                                               const bool reinvigorate = true);
    ParticleList resamplePosteriorDistribution(const OccupancyGrid& map, const bool keep_best = true,
                                               const bool reinvigorate = true);
    void reinvigoratePriorDistribution(ParticleList& prior);
    ParticleList computeProposalDistribution(const ParticleList& prior);
    ParticleList computeNormalizedPosterior(const ParticleList& proposal,
                                            const mbot_lcm_msgs::lidar_t& laser,
                                            const OccupancyGrid& map);
    mbot_lcm_msgs::pose2D_t estimatePosteriorPose(const ParticleList& posterior);
    mbot_lcm_msgs::pose2D_t computeParticlesAverage(const ParticleList& particles_to_average);

    SamplingAugmentation samplingAugmentation_;
    RandomPoseSampler randomPoseGen_;
};

#endif
