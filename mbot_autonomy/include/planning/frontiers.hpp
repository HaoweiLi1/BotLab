#ifndef PLANNING_FRONTIERS_HPP
#define PLANNING_FRONTIERS_HPP

#include <utils/geometric/point.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/path2D_t.hpp>
#include <vector>

class MotionPlanner;
class OccupancyGrid;

// Connected unknown cells bordering observed free space.
struct frontier_t {
    std::vector<Point<float>> cells;
};

struct frontier_processing_t {
    frontier_processing_t(mbot_lcm_msgs::path2D_t path, int unreachable_frontiers) {
        this->path_selected = path;
        this->num_unreachable_frontiers = unreachable_frontiers;
    }
    mbot_lcm_msgs::path2D_t path_selected;
    int num_unreachable_frontiers;
};

// Flood free space from the robot and group adjacent frontier cells.
std::vector<frontier_t> find_map_frontiers(const OccupancyGrid& map,
                                           const mbot_lcm_msgs::pose2D_t& robotPose,
                                           double minFrontierLength = 0.35);

// Try candidate goals near each frontier until a path has more than one pose.
frontier_processing_t plan_path_to_frontier(const std::vector<frontier_t>& frontiers,
                                            const mbot_lcm_msgs::pose2D_t& robotPose,
                                            const OccupancyGrid& map, const MotionPlanner& planner);

Point<double> find_frontier_centroid(const frontier_t& frontier);

bool is_centroid_reachable(const Point<double>& centroid, const mbot_lcm_msgs::pose2D_t& robotPose,
                           const OccupancyGrid& map, const MotionPlanner& planner);

#endif
