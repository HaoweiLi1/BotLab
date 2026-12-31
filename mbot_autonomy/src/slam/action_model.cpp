#include <slam/action_model.hpp>
#include <mbot_lcm_msgs/particle_t.hpp>
#include <utils/geometric/angle_functions.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <algorithm>

ActionModel::ActionModel(void)
    : k1_(0.02f), k2_(0.005f), min_dist_(0.00), min_theta_(0.00), initialized_(false) {
    std::random_device rd;
    numberGenerator_ = std::mt19937(rd());
}

void ActionModel::resetPrevious(const mbot_lcm_msgs::pose2D_t& odometry) { previousPose_ = odometry; }

bool ActionModel::updateAction(const mbot_lcm_msgs::pose2D_t& odometry) {
    if (!initialized_) {
        previousPose_ = odometry;
        initialized_ = true;
    }

    float deltaX = odometry.x - previousPose_.x;
    float deltaY = odometry.y - previousPose_.y;
    float deltaTheta = odometry.theta - previousPose_.theta;
    rot1_ = angle_diff(std::atan2(deltaY, deltaX), previousPose_.theta);
    trans_ = std::sqrt(deltaX * deltaX + deltaY * deltaY);

    // Represent backward travel with a shorter turn and a signed translation.
    float direction = 1.0;
    if (std::abs(rot1_) > M_PI_2) {
        rot1_ = angle_diff(M_PI, rot1_);
        direction = -1.0;
    }
    rot2_ = angle_diff(deltaTheta, rot1_);

    bool moved_ = (deltaX != 0.0) || (deltaY != 0.0) || (deltaTheta != 0.0);

    if (moved_) {
        // k1 scales variance per radian of turn and k2 per metre of travel.
        // The Gaussian sampler takes standard deviations.
        rot1Std_ = std::sqrt(k1_ * std::abs(rot1_));
        transStd_ = std::sqrt(k2_ * std::abs(trans_));
        rot2Std_ = std::sqrt(k1_ * std::abs(rot2_));
    }

    trans_ *= direction;
    previousPose_ = odometry;
    utime_ = odometry.utime;

    return moved_;
}

mbot_lcm_msgs::particle_t ActionModel::applyAction(const mbot_lcm_msgs::particle_t& sample) {
    mbot_lcm_msgs::particle_t newSample = sample;

    float sampledRot1 = std::normal_distribution<>(rot1_, rot1Std_)(numberGenerator_);
    float sampledTrans = std::normal_distribution<>(trans_, transStd_)(numberGenerator_);
    float sampledRot2 = std::normal_distribution<>(rot2_, rot2Std_)(numberGenerator_);

    newSample.pose.x += sampledTrans * std::cos(sample.pose.theta + sampledRot1);
    newSample.pose.y += sampledTrans * std::sin(sample.pose.theta + sampledRot1);
    newSample.pose.theta = wrap_to_pi(sample.pose.theta + sampledRot1 + sampledRot2);
    newSample.pose.utime = utime_;
    // The scan spans the motion from the parent pose to the sampled pose.
    newSample.parent_pose = sample.pose;

    return newSample;
}
