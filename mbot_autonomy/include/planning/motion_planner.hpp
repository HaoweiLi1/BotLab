#ifndef PLANNING_MOTION_PLANNER_HPP
#define PLANNING_MOTION_PLANNER_HPP

#include <mbot_lcm_msgs/path2D_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <planning/astar.hpp>
#include <planning/obstacle_distance_grid.hpp>

#include <vector>
#include <utils/geometric/point.hpp>

struct MotionPlannerParams {
    // Required clearance in metres.
    double robotRadius;

    MotionPlannerParams(void) : robotRadius(0.2) {}
};

// Refresh the distance field with setMap before planning on a new occupancy grid.
class MotionPlanner {
public:
    explicit MotionPlanner(const MotionPlannerParams& params = MotionPlannerParams());

    MotionPlanner(const MotionPlannerParams& params, const SearchParams& searchParams);

    mbot_lcm_msgs::path2D_t planPath(const mbot_lcm_msgs::pose2D_t& start,
                                     const mbot_lcm_msgs::pose2D_t& goal,
                                     const SearchParams& searchParams) const;

    mbot_lcm_msgs::path2D_t planPath(const mbot_lcm_msgs::pose2D_t& start,
                                     const mbot_lcm_msgs::pose2D_t& goal) const;

    // A goal can have enough clearance and still be unreachable.
    bool isValidGoal(const mbot_lcm_msgs::pose2D_t& goal) const;

    bool isValidGoal(const Point<int>& goalCell) const;

    // Reserved course interface. The implementation always returns true.
    bool isPathSafe(const mbot_lcm_msgs::path2D_t& path) const;

    void setMap(const OccupancyGrid& map);

    void setParams(const MotionPlannerParams& params);

    void setPrevGoal(const mbot_lcm_msgs::pose2D_t& goal) { prev_goal = goal; }

    void setNumFrontiers(const size_t& num_f) { num_frontiers = num_f; }

    ObstacleDistanceGrid obstacleDistances(void) const { return distances_; }

private:
    ObstacleDistanceGrid distances_;
    MotionPlannerParams params_;
    SearchParams searchParams_;

    size_t num_frontiers;
    mbot_lcm_msgs::pose2D_t prev_goal;
};

#endif
