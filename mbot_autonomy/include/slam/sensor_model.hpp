#ifndef SLAM_SENSOR_MODEL_HPP
#define SLAM_SENSOR_MODEL_HPP

class lidar_t;
class OccupancyGrid;
struct particle_t;

#include <utils/geometric/point.hpp>
#include <mbot_lcm_msgs/particle_t.hpp>
#include <slam/moving_laser_scan.hpp>
#include <slam/occupancy_grid.hpp>
#include <utils/grid_utils.hpp>
#include <list>
#include <numeric>
#include <random>
#include <planning/obstacle_distance_grid.hpp>

// Score a proposed pose from distances between beam endpoints and occupied cells.
class SensorModel {
    using pose_offset_vector_t = std::vector<Point<int>>;

public:
    SensorModel(void);

    // Return the unnormalized score for one particle.
    double likelihood(const mbot_lcm_msgs::particle_t& particle, const mbot_lcm_msgs::lidar_t& scan,
                      const OccupancyGrid& map);

    float max_scan_score;

private:
    const float sigma_hit_;
    const int occupancy_threshold_;
    const int ray_stride_;
    const int max_ray_range_;

    pose_offset_vector_t bfs_offsets_;
    const int search_range;
    float max_offset_norm;
    float offset_quality_weight;

    double NormalPdf(const double& x);
    double scoreRay(const adjusted_ray_t& ray, const OccupancyGrid& map);
    Point<float> getRayEndPointOnMap(const adjusted_ray_t& ray, const OccupancyGrid& map);
    Point<int> gridBFS(const Point<int> endPoint, const OccupancyGrid& map);
    void initialize_bfs_offsets();
};

#endif
