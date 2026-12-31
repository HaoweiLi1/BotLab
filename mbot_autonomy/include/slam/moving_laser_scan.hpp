#ifndef SLAM_MOVING_LASER_SCAN_HPP
#define SLAM_MOVING_LASER_SCAN_HPP

#include <vector>
#include <utils/geometric/point.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/lidar_t.hpp>

// Origin and heading in the global frame, with range in metres.
struct adjusted_ray_t {
    Point<float> origin; // Position of the robot when the ray was measured
    float range;         // Range of the measurement
    float theta;         // Angle of the measurement in global frame, not robot frame
};

// Interpolate between the two robot poses at the timestamp of every sampled ray.
class MovingLaserScan {
public:
    typedef std::vector<adjusted_ray_t>::const_iterator Iter;

    MovingLaserScan(const mbot_lcm_msgs::lidar_t& scan, const mbot_lcm_msgs::pose2D_t& beginPose,
                    const mbot_lcm_msgs::pose2D_t& endPose, int rayStride = 1);

    std::size_t size(void) const { return adjustedRays_.size(); }
    Iter begin(void) const { return adjustedRays_.begin(); }
    Iter end(void) const { return adjustedRays_.end(); }
    adjusted_ray_t at(int index) const { return adjustedRays_.at(index); }
    const adjusted_ray_t& operator[](int index) const { return adjustedRays_[index]; }

private:
    std::vector<adjusted_ray_t> adjustedRays_;
};

#endif
