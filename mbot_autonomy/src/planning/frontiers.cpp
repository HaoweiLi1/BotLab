#include <planning/frontiers.hpp>
#include <planning/motion_planner.hpp>
#include <utils/grid_utils.hpp>
#include <utils/timestamp.h>
#include <slam/occupancy_grid.hpp>
#include <mbot_lcm_msgs/path2D_t.hpp>
#include <queue>
#include <set>
#include <cassert>

bool is_frontier_cell(int x, int y, const OccupancyGrid& map);
frontier_t grow_frontier(Point<int> cell, const OccupancyGrid& map,
                         std::set<Point<int>>& visitedFrontiers);
mbot_lcm_msgs::path2D_t path_to_frontier(const frontier_t& frontier, const mbot_lcm_msgs::pose2D_t& pose,
                                         const OccupancyGrid& map, const MotionPlanner& planner);
mbot_lcm_msgs::pose2D_t nearest_navigable_cell(mbot_lcm_msgs::pose2D_t pose,
                                               Point<float> desiredPosition, const OccupancyGrid& map,
                                               const MotionPlanner& planner);
mbot_lcm_msgs::pose2D_t search_to_nearest_free_space(Point<float> position, const OccupancyGrid& map,
                                                     const MotionPlanner& planner);
double path_length(const mbot_lcm_msgs::path2D_t& path);

std::vector<frontier_t> find_map_frontiers(const OccupancyGrid& map,
                                           const mbot_lcm_msgs::pose2D_t& robotPose,
                                           double minFrontierLength) {
    std::vector<frontier_t> frontiers;
    std::set<Point<int>> visitedCells;

    Point<int> robotCell = global_position_to_grid_cell(Point<float>(robotPose.x, robotPose.y), map);
    std::queue<Point<int>> cellQueue;
    cellQueue.push(robotCell);
    visitedCells.insert(robotCell);

    // Follow free space through shared edges. Frontier growth also permits diagonals.
    const int kNumNeighbors = 4;
    const int xDeltas[] = {-1, 1, 0, 0};
    const int yDeltas[] = {0, 0, 1, -1};

    while (!cellQueue.empty()) {
        Point<int> nextCell = cellQueue.front();
        cellQueue.pop();

        for (int n = 0; n < kNumNeighbors; ++n) {
            Point<int> neighbor(nextCell.x + xDeltas[n], nextCell.y + yDeltas[n]);

            if (visitedCells.find(neighbor) != visitedCells.end() ||
                !map.isCellInGrid(neighbor.x, neighbor.y)) {
                continue;
            } else if (is_frontier_cell(neighbor.x, neighbor.y, map)) {
                frontier_t f = grow_frontier(neighbor, map, visitedCells);

                if (f.cells.size() * map.metersPerCell() >= minFrontierLength) {
                    frontiers.push_back(f);
                }
            } else if (map(neighbor.x, neighbor.y) < 0) {
                visitedCells.insert(neighbor);
                cellQueue.push(neighbor);
            }
        }
    }
    return frontiers;
}

struct CompareCentroids {
    CompareCentroids(mbot_lcm_msgs::pose2D_t robotPose) { this->robotPose = robotPose; }
    inline bool operator()(const Point<double>& centr_1, const Point<double>& centr_2) {
        float diff_1_x = robotPose.x - centr_1.x;
        float diff_1_y = robotPose.y - centr_1.y;
        float diff_1 = diff_1_x * diff_1_x + diff_1_y * diff_1_y;
        float diff_2_x = robotPose.x - centr_2.x;
        float diff_2_y = robotPose.y - centr_2.y;
        float diff_2 = diff_2_x * diff_2_x + diff_2_y * diff_2_y;

        return (diff_1 < diff_2);
    }
    mbot_lcm_msgs::pose2D_t robotPose;
};

frontier_processing_t plan_path_to_frontier(const std::vector<frontier_t>& frontiers,
                                            const mbot_lcm_msgs::pose2D_t& robotPose,
                                            const OccupancyGrid& map, const MotionPlanner& planner) {
    mbot_lcm_msgs::path2D_t path;
    path.utime = utime_now();
    path.path_length = 1;
    path.path.push_back(robotPose);

    int unreachable_frontiers = 0;

    frontier_t chosen_frontier;
    std::vector<Point<double>> centroids;
    for (auto&& frontier : frontiers) {
        auto centroid = find_frontier_centroid(frontier);
        centroids.push_back(centroid);
    }
    // Try the nearest frontier first. Each representative is the middle cell in traversal order.
    std::sort(centroids.begin(), centroids.end(), CompareCentroids(robotPose));
    Point<double> goal;
    bool found_valid_cell = false;

    int max_counter_dist = 40;
    int num_directions = 36;
    std::vector<std::pair<float, float>> directions;
    for (size_t i = 0; i < num_directions; i++) {
        float curr_angle = 2.0 * M_PI / num_directions * i;
        directions.push_back(std::pair<float, float>(std::cos(curr_angle), std::sin(curr_angle)));
    }

    for (auto&& c : centroids) {
        Point<int> centr_cell = global_position_to_grid_cell(c, map);

        int counter_dist = 1;
        int distance_step = 1;

        Point<int> goal_cell;
        // Search outwards along 36 rays. A wall blocks further candidates on that ray.
        auto centr_directions = directions;

        while (!found_valid_cell && counter_dist <= max_counter_dist) {
            for (auto&& dir : centr_directions) {
                if (dir.first == 0.0 && dir.second == 0.0) continue;

                cell_t new_cell(centr_cell.x + dir.first * counter_dist,
                                centr_cell.y + dir.second * counter_dist);
                if (map.isCellInGrid(new_cell.x, new_cell.y) &&
                    map.logOdds(new_cell.x, new_cell.y) > 0) {
                    dir = std::pair<float, float>(0.0, 0.0);
                    continue;
                }

                if (planner.isValidGoal(new_cell)) {
                    goal_cell = new_cell;
                    found_valid_cell = true;
                    goal = grid_position_to_global_position(goal_cell, map);
                    mbot_lcm_msgs::pose2D_t goal_pose;
                    goal_pose.x = goal.x;
                    goal_pose.y = goal.y;
                    goal_pose.theta = 0.0;
                    goal_pose.utime = utime_now();

                    path = planner.planPath(robotPose, goal_pose);
                    if (path.path_length > 1)
                        break;
                    else
                        found_valid_cell = false;
                }
            }

            counter_dist++;
        }
        if (found_valid_cell) {
            break;
        }
        if (!found_valid_cell) {
            unreachable_frontiers++;
        }
    }

    return frontier_processing_t(path, unreachable_frontiers);
}

bool is_frontier_cell(int x, int y, const OccupancyGrid& map) {
    if (!map.isCellInGrid(x, y) || (map(x, y) != 0)) {
        return false;
    }

    const int kNumNeighbors = 4;
    const int xDeltas[] = {-1, 1, 0, 0};
    const int yDeltas[] = {0, 0, 1, -1};

    for (int n = 0; n < kNumNeighbors; ++n) {
        if (map.logOdds(x + xDeltas[n], y + yDeltas[n]) < 0) {
            return true;
        }
    }

    return false;
}

frontier_t grow_frontier(Point<int> cell, const OccupancyGrid& map,
                         std::set<Point<int>>& visitedFrontiers) {
    std::queue<Point<int>> cellQueue;
    cellQueue.push(cell);
    visitedFrontiers.insert(cell);

    const int kNumNeighbors = 8;
    const int xDeltas[] = {-1, -1, -1, 1, 1, 1, 0, 0};
    const int yDeltas[] = {0, 1, -1, 0, 1, -1, 1, -1};

    frontier_t frontier;

    while (!cellQueue.empty()) {
        Point<int> nextCell = cellQueue.front();
        cellQueue.pop();

        frontier.cells.push_back(grid_position_to_global_position(nextCell, map));

        for (int n = 0; n < kNumNeighbors; ++n) {
            Point<int> neighbor(nextCell.x + xDeltas[n], nextCell.y + yDeltas[n]);
            if ((visitedFrontiers.find(neighbor) == visitedFrontiers.end()) &&
                (is_frontier_cell(neighbor.x, neighbor.y, map))) {
                visitedFrontiers.insert(neighbor);
                cellQueue.push(neighbor);
            }
        }
    }

    return frontier;
}

Point<double> find_frontier_centroid(const frontier_t& frontier) {
    Point<double> mid_point;
    int index = (int)(frontier.cells.size() / 2.0);
    mid_point = frontier.cells[index];
    printf("Mid point of frontier: (%f,%f)\n", mid_point.x, mid_point.y);

    return mid_point;
}
