#ifndef SLAM_ACTION_MODEL_HPP
#define SLAM_ACTION_MODEL_HPP

#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/particle_t.hpp>
#include <random>

// Estimate a rotation, a signed translation and a final rotation from consecutive odometry poses.
class ActionModel {
public:
    ActionModel(void);

    // Return whether the odometry changed since the previous update.
    bool updateAction(const mbot_lcm_msgs::pose2D_t& odometry);

    // Sample a new pose and retain its parent for lidar interpolation.
    mbot_lcm_msgs::particle_t applyAction(const mbot_lcm_msgs::particle_t& sample);

    void resetPrevious(const mbot_lcm_msgs::pose2D_t& odometry);

private:
    const float k1_;
    const float k2_;
    double min_dist_;
    double min_theta_;

    mbot_lcm_msgs::pose2D_t previousPose_;
    double dx_;
    double dy_;
    double dtheta_;
    uint64_t utime_;

    bool initialized_;

    double rot1_;
    double trans_;
    double rot2_;

    double rot1Std_;
    double transStd_;
    double rot2Std_;

    std::mt19937 numberGenerator_;

    float xStd_;
    float yStd_;
    float thetaStd_;
};

#endif
