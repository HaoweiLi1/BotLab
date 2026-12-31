#include <utils/grid_utils.hpp>
#include <slam/particle_filter.hpp>
#include <slam/occupancy_grid.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/particle_t.hpp>
#include <cassert>
#include <utils/geometric/angle_functions.hpp>

ParticleFilter::ParticleFilter(int numParticles)
    : kNumParticles_(numParticles), samplingAugmentation_(0.5, 0.9, numParticles),
      distribution_quality(1), quality_reinvigoration_percentage(0.1) {
    assert(kNumParticles_ > 1);
    posterior_.resize(kNumParticles_);
}

void ParticleFilter::initializeFilterAtPose(const mbot_lcm_msgs::pose2D_t& pose) {
    double sampleWeight = 1.0 / kNumParticles_;
    posteriorPose_ = pose;

    for (auto& p : posterior_) {
        p.pose.x = posteriorPose_.x;
        p.pose.y = posteriorPose_.y;
        p.pose.theta = wrap_to_pi(posteriorPose_.theta);
        p.pose.utime = pose.utime;
        p.parent_pose = p.pose;
        p.weight = sampleWeight;
    }
}

void ParticleFilter::initializeFilterRandomly(const OccupancyGrid& map) {
    // A global reset samples all headings. The rejection loop requires at
    // least one free cell in the saved map.
    double sampleWeight = 1.0 / kNumParticles_;
    std::random_device rd;
    std::mt19937 generator(rd());
    std::uniform_real_distribution<> xDist(map.originInGlobalFrame().x,
                                           map.originInGlobalFrame().x + map.widthInMeters());
    std::uniform_real_distribution<> yDist(map.originInGlobalFrame().y,
                                           map.originInGlobalFrame().y + map.heightInMeters());
    std::uniform_real_distribution<> thetaDist(-M_PI, M_PI);

    for (auto& p : posterior_) {
        bool validSample = false;
        while (!validSample) {
            p.pose.x = xDist(generator);
            p.pose.y = yDist(generator);
            p.pose.theta = thetaDist(generator);
            p.pose.utime = 0;
            p.parent_pose = p.pose;
            p.weight = sampleWeight;

            Point<float> point_global(p.pose.x, p.pose.y);
            Point<int> point_cell = global_position_to_grid_cell(point_global, map);

            if (map.logOdds(point_cell.x, point_cell.y) < 0) {
                validSample = true;
            }
        }
    }
}

void ParticleFilter::resetOdometry(const mbot_lcm_msgs::pose2D_t& odometry) {
    actionModel_.resetPrevious(odometry);
}

mbot_lcm_msgs::pose2D_t ParticleFilter::updateFilter(const mbot_lcm_msgs::pose2D_t& odometry,
                                                     const mbot_lcm_msgs::lidar_t& laser,
                                                     const OccupancyGrid& map) {
    bool hasRobotMoved = actionModel_.updateAction(odometry);
    // Resample the previous posterior before applying the odometry increment.
    auto prior = resamplePosteriorDistribution(map);
    auto proposal = computeProposalDistribution(prior);
    if (hasRobotMoved) {
        posterior_ = computeNormalizedPosterior(proposal, laser, map);
    }
    posteriorPose_ = estimatePosteriorPose(posterior_);
    posteriorPose_.utime = odometry.utime;

    return posteriorPose_;
}

mbot_lcm_msgs::pose2D_t ParticleFilter::updateFilterActionOnly(const mbot_lcm_msgs::pose2D_t& odometry) {
    bool hasRobotMoved = actionModel_.updateAction(odometry);

    if (hasRobotMoved) {
        auto prior = resamplePosteriorDistribution();
        auto proposal = computeProposalDistribution(prior);
        posterior_ = proposal;
    }

    posteriorPose_ = odometry;

    return posteriorPose_;
}

mbot_lcm_msgs::pose2D_t ParticleFilter::poseEstimate(void) const { return posteriorPose_; }

mbot_lcm_msgs::particles_t ParticleFilter::particles(void) const {
    mbot_lcm_msgs::particles_t particles;
    particles.num_particles = posterior_.size();
    particles.particles = posterior_;
    return particles;
}

ParticleList ParticleFilter::resamplePosteriorDistribution(const OccupancyGrid& map,
                                                           const bool keep_best,
                                                           const bool reinvigorate) {
    ParticleList prior = lowVarianceSample(kNumParticles_, posterior_);

    return prior;
}

ParticleList ParticleFilter::resamplePosteriorDistribution(const bool keep_best,
                                                           const bool reinvigorate) {
    return posterior_;

    ParticleList prior = posterior_;
    double sampleWeight = 1.0 / kNumParticles_;
    std::random_device rd;
    std::mt19937 generator(rd());
    std::normal_distribution<> dist(0.0, 0.01);

    for (auto& p : prior) {
        p.pose.x = posteriorPose_.x + dist(generator);
        p.pose.y = posteriorPose_.y + dist(generator);
        p.pose.theta = posteriorPose_.theta + dist(generator);
        p.pose.utime = posteriorPose_.utime;
        p.parent_pose = posteriorPose_;
        p.weight = sampleWeight;
    }

    return prior;
}

void ParticleFilter::reinvigoratePriorDistribution(ParticleList& prior) {
    if (distribution_quality < 0.15) {
        int count = 0;
        int max_count = floor(quality_reinvigoration_percentage * prior.size());

        std::random_device rd;
        std::default_random_engine generator(rd());
        auto ud01 = std::uniform_real_distribution<double>(0.0, 1.0);
        int step = std::max<int>(1, floor(ud01(generator) * prior.size() / max_count));

        for (int i = 0; i < max_count; i++) {
            prior[i * step] = randomPoseGen_.get_particle();
        }
    }
}

ParticleList ParticleFilter::computeProposalDistribution(const ParticleList& prior) {
    ParticleList proposal;
    for (auto& p : prior) {
        proposal.push_back(actionModel_.applyAction(p));
    }

    return proposal;
}

ParticleList ParticleFilter::computeNormalizedPosterior(const ParticleList& proposal,
                                                        const mbot_lcm_msgs::lidar_t& laser,
                                                        const OccupancyGrid& map) {
    ParticleList posterior;
    double sumWeights = 0.0;
    for (auto& p : proposal) {
        mbot_lcm_msgs::particle_t weighted = p;
        weighted.weight = sensorModel_.likelihood(weighted, laser, map);
        sumWeights += weighted.weight;
        posterior.push_back(weighted);
    }

    // Normalization assumes that at least one particle scored a positive likelihood.
    for (auto& p : posterior) {
        p.weight /= sumWeights;
    }

    return posterior;
}

mbot_lcm_msgs::pose2D_t ParticleFilter::estimatePosteriorPose(const ParticleList& posterior) {
    mbot_lcm_msgs::pose2D_t pose;
    double xMean = 0.0;
    double yMean = 0.0;
    // Average headings on the unit circle so that angles near ±pi stay close.
    double cosThetaMean = 0.0;
    double sinThetaMean = 0.0;
    for (auto& p : posterior) {
        xMean += p.weight * p.pose.x;
        yMean += p.weight * p.pose.y;
        cosThetaMean += p.weight * std::cos(p.pose.theta);
        sinThetaMean += p.weight * std::sin(p.pose.theta);
    }

    pose.x = xMean;
    pose.y = yMean;
    pose.theta = std::atan2(sinThetaMean, cosThetaMean);

    return pose;
}

mbot_lcm_msgs::pose2D_t
ParticleFilter::computeParticlesAverage(const ParticleList& particles_to_average) {
    mbot_lcm_msgs::pose2D_t avg_pose;
    avg_pose.x = 0.0;
    avg_pose.y = 0.0;
    avg_pose.theta = 0.0;
    double sum_weight = 0.0;

    double theta_x = 0.0;
    double theta_y = 0.0;
    for (auto&& p : particles_to_average) {
        avg_pose.x += p.weight * p.pose.x;
        avg_pose.y += p.weight * p.pose.y;
        theta_x += p.weight * std::cos(p.pose.theta);
        theta_y += p.weight * std::sin(p.pose.theta);

        sum_weight += p.weight;
    }
    avg_pose.x /= sum_weight;
    avg_pose.y /= sum_weight;
    theta_x /= sum_weight;
    theta_y /= sum_weight;
    avg_pose.theta = std::atan2(theta_y, theta_x);

    return avg_pose;
}
