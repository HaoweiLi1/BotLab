#include <planning/motion_planner.hpp>
#include <planning/astar.hpp>
#include <utils/grid_utils.hpp>
#include <utils/timestamp.h>
#include <mbot_lcm_msgs/path2D_t.hpp>
#include <cmath>

MotionPlanner::MotionPlanner(const MotionPlannerParams& params) : params_(params) { setParams(params); }

MotionPlanner::MotionPlanner(const MotionPlannerParams& params, const SearchParams& searchParams)
    : params_(params), searchParams_(searchParams) {}

mbot_lcm_msgs::path2D_t MotionPlanner::planPath(const mbot_lcm_msgs::pose2D_t& start,
                                                const mbot_lcm_msgs::pose2D_t& goal,
                                                const SearchParams& searchParams) const {
    if (!isValidGoal(goal)) {
        mbot_lcm_msgs::path2D_t failedPath;
        failedPath.utime = utime_now();
        failedPath.path_length = 1;
        failedPath.path.push_back(start);

        std::cout << "INFO: path rejected due to invalid goal\n";

        return failedPath;
    }

    return search_for_path(start, goal, distances_, searchParams);
}

mbot_lcm_msgs::path2D_t MotionPlanner::planPath(const mbot_lcm_msgs::pose2D_t& start,
                                                const mbot_lcm_msgs::pose2D_t& goal) const {
    return planPath(start, goal, searchParams_);
}

bool MotionPlanner::isValidGoal(const mbot_lcm_msgs::pose2D_t& goal) const {
    float dx = goal.x - prev_goal.x, dy = goal.y - prev_goal.y;
    float distanceFromPrev = std::sqrt(dx * dx + dy * dy);

    auto goalCell = global_position_to_grid_cell(Point<double>(goal.x, goal.y), distances_);

    if (distances_.isCellInGrid(goalCell.x, goalCell.y)) {
        return distances_(goalCell.x, goalCell.y) > params_.robotRadius;
    }

    return false;
}

bool MotionPlanner::isValidGoal(const Point<int>& goalCell) const {
    if (distances_.isCellInGrid(goalCell.x, goalCell.y)) {
        return distances_(goalCell.x, goalCell.y) > params_.robotRadius;
    }
    return false;
}

// This unused course hook returns true without checking the updated map.
bool MotionPlanner::isPathSafe(const mbot_lcm_msgs::path2D_t& path) const { return true; }

void MotionPlanner::setMap(const OccupancyGrid& map) { distances_.setDistances(map); }

void MotionPlanner::setParams(const MotionPlannerParams& params) {
    searchParams_.minDistanceToObstacle = params_.robotRadius;
    searchParams_.maxDistanceWithCost = 10.0 * searchParams_.minDistanceToObstacle;
    searchParams_.distanceCostExponent = 1.0;
}
