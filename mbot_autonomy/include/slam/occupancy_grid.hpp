#ifndef MAPPING_OCCUPANCY_GRID_HPP
#define MAPPING_OCCUPANCY_GRID_HPP

#include <algorithm>
#include <cstdint>
#include <vector>

#include <utils/geometric/point.hpp>
#include <mbot_lcm_msgs/occupancy_grid_t.hpp>

typedef int8_t CellOdds; // Type used to represent the data in a cell

// Row-major log odds. Positive cells are occupied, negative cells are free, and zero is unknown.
class OccupancyGrid {
public:
    OccupancyGrid(void);

    OccupancyGrid(float widthInMeters, float heightInMeters, float metersPerCell);

    int widthInCells(void) const { return width_; }
    float widthInMeters(void) const { return width_ * metersPerCell_; }

    int heightInCells(void) const { return height_; }
    float heightInMeters(void) const { return height_ * metersPerCell_; }

    float metersPerCell(void) const { return metersPerCell_; }
    float cellsPerMeter(void) const { return cellsPerMeter_; }

    std::vector<float> bounds() const {
        float end_x = globalOrigin_.x + widthInMeters();
        float end_y = globalOrigin_.y + heightInMeters();
        std::vector<float> b = {globalOrigin_.x, end_x, globalOrigin_.y, end_y};
        return b;
    }

    bool isCellOccupied(const int x, const int y) const { return logOdds(x, y) > occupiedThreshold_; }

    Point<float> originInGlobalFrame(void) const { return globalOrigin_; }

    void setOrigin(float x, float y);

    void reset(void);

    bool isCellInGrid(int x, int y) const;

    // Out-of-bounds reads return zero.
    CellOdds logOdds(int x, int y) const;

    void setLogOdds(int x, int y, CellOdds logOdds);

    // Use these unchecked accessors only for cells inside the grid.
    CellOdds& operator()(int x, int y) { return cells_[cellIndex(x, y)]; }

    CellOdds operator()(int x, int y) const { return cells_[cellIndex(x, y)]; }

    mbot_lcm_msgs::occupancy_grid_t toLCM(void) const;

    void fromLCM(const mbot_lcm_msgs::occupancy_grid_t& gridMessage);

    bool saveToFile(const std::string& filename) const;

    bool loadFromFile(const std::string& filename);

private:
    std::vector<CellOdds> cells_; // The actual grid -- stored in row-column order

    int width_;  // Width of the grid in cells
    int height_; // Height of the grid in cells
    float metersPerCell_;
    float cellsPerMeter_;
    float occupiedThreshold_;

    Point<float> globalOrigin_; // Origin of the grid in global coordinates

    int cellIndex(int x, int y) const { return y * width_ + x; }
};

#endif
