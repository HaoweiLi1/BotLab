#ifndef SLAM_MAPPING_HPP
#define SLAM_MAPPING_HPP

#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/lidar_t.hpp>
#include <slam/moving_laser_scan.hpp>
#include <slam/occupancy_grid.hpp>
#include <cstdint>
#include <vector>
#include <tuple>

// Integrate motion-compensated lidar returns into a signed log-odds grid.
class Mapping {
public:
    Mapping(float maxLaserDistance, int8_t hitOdds, int8_t missOdds);

    // The pose corresponds to the final ray in the scan.
    void updateMap(const mbot_lcm_msgs::lidar_t& scan, const mbot_lcm_msgs::pose2D_t& pose,
                   OccupancyGrid& map);

private:
    const float kMaxLaserDistance_;
    const int8_t kHitOdds_;
    const int8_t kMissOdds_;

    bool initialized_;
    mbot_lcm_msgs::pose2D_t previousPose_;

    void scoreEndpoint(const adjusted_ray_t& ray, OccupancyGrid& map);
    void scoreRay(const adjusted_ray_t& ray, OccupancyGrid& map);
    std::vector<Point<int>> bresenham(const adjusted_ray_t& ray, const OccupancyGrid& map);
    std::vector<Point<int>> divideAndStepAlongRay(const adjusted_ray_t& ray, const OccupancyGrid& map);

    void increaseCellOdds(int x, int y, OccupancyGrid& map);
    void decreaseCellOdds(int x, int y, OccupancyGrid& map);
};

#endif
