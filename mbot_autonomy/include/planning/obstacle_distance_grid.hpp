#ifndef PLANNING_OBSTACLE_DISTANCE_GRID_HPP
#define PLANNING_OBSTACLE_DISTANCE_GRID_HPP

#include <utils/geometric/point.hpp>
#include <vector>
#include <queue>

typedef Point<int> cell_t;

struct DistanceNode {
    cell_t cell;
    float distance;

    bool operator<(const DistanceNode rhs) const { return distance > rhs.distance; }

    DistanceNode(cell_t cell, float distance) : cell(cell), distance(distance) {}
};

class OccupancyGrid;

// Clearance in metres on the occupancy grid. Unknown and occupied cells have zero clearance.
class ObstacleDistanceGrid {
public:
    ObstacleDistanceGrid(void);

    int widthInCells(void) const { return width_; }
    float widthInMeters(void) const { return width_ * metersPerCell_; }

    int heightInCells(void) const { return height_; }
    float heightInMeters(void) const { return height_ * metersPerCell_; }

    float metersPerCell(void) const { return metersPerCell_; }
    float cellsPerMeter(void) const { return cellsPerMeter_; }

    Point<float> originInGlobalFrame(void) const { return globalOrigin_; }

    void setDistances(const OccupancyGrid& map);

    bool isCellInGrid(int x, int y) const;

    // Unchecked access requires an in-bounds cell.
    float operator()(int x, int y) const { return cells_[cellIndex(x, y)]; }
    float& operator()(int x, int y) { return cells_[cellIndex(x, y)]; }

private:
    std::vector<float> cells_; // The actual grid -- stored in row-major order

    int width_;           // Width of the grid in cells
    int height_;          // Height of the grid in cells
    float metersPerCell_; // Side length of a cell
    float cellsPerMeter_; // Number of cells in a meter

    Point<float> globalOrigin_; // Origin of the grid in global coordinates

    void resetGrid(const OccupancyGrid& map);

    int cellIndex(int x, int y) const { return y * width_ + x; }

    float& distance(int x, int y) { return cells_[cellIndex(x, y)]; }

    void initializeDistances(const OccupancyGrid& map);
};

void enqueue_obstacle_cells(const OccupancyGrid& map, ObstacleDistanceGrid& grid,
                            std::priority_queue<DistanceNode>& search_queue);

void expand_node(const DistanceNode& node, ObstacleDistanceGrid& grid,
                 std::priority_queue<DistanceNode>& search_queue);

bool is_cell_free(cell_t cell, const OccupancyGrid& map);
bool is_cell_occupied(cell_t cell, const OccupancyGrid& map);

#endif
