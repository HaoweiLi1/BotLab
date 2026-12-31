#ifndef PLANNING_EXPLORATION_HPP
#define PLANNING_EXPLORATION_HPP

#include <utils/lcm_config.h>
#include <planning/planning_channels.h>
#include <planning/motion_planner.hpp>
#include <planning/frontiers.hpp>
#include <slam/occupancy_grid.hpp>
#include <mbot_lcm_msgs/exploration_status_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/path2D_t.hpp>
#include <mbot_lcm_msgs/mbot_message_received_t.hpp>
#include <lcm/lcm-cpp.hpp>
#include <mutex>
#include <set>
#include <iostream>

// Consume map and pose updates, visit frontiers and return to the map origin.
class Exploration {
public:
    Exploration(lcm::LCM* lcmInstance);

    // Run until exploration finishes or no route can be found.
    bool exploreEnvironment(void);

    void handleMap(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                   const mbot_lcm_msgs::occupancy_grid_t* map);
    void handlePose(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                    const mbot_lcm_msgs::pose2D_t* pose);
    void handleConfirmation(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                            const mbot_lcm_msgs::mbot_message_received_t* confirm);

private:
    double minFrontierLength_ = 0.5;
    int8_t state_;
    bool shouldAttemptEscape_;
    mbot_lcm_msgs::pose2D_t currentPose_;
    OccupancyGrid currentMap_;
    MotionPlanner planner_;

    mbot_lcm_msgs::pose2D_t homePose_;

    mbot_lcm_msgs::path2D_t currentPath_;
    std::vector<frontier_t> frontiers_;

    // LCM callbacks write the incoming data while the exploration thread works on a copy.
    mbot_lcm_msgs::pose2D_t incomingPose_;
    OccupancyGrid incomingMap_;

    bool haveNewPose_;
    bool haveNewMap_;
    bool haveHomePose_;

    lcm::LCM* lcmInstance_;
    std::mutex dataLock_;

    mbot_lcm_msgs::pose2D_t currentTarget_;
    OccupancyGrid exploredMap_;

    size_t prev_frontier_size;
    bool pathReceived_;
    int64_t most_recent_path_time;

    bool initialized_;

    bool isReadyToUpdate(void);
    void runExploration(void);
    void copyDataForUpdate(void);

    void executeStateMachine(void);
    int8_t executeInitializing(void);
    int8_t executeExploringMap(bool initialize);
    int8_t executeReturningHome(bool initialize);
    int8_t executeCompleted(bool initialize);
    int8_t executeFailed(bool initialize);
};

#endif
