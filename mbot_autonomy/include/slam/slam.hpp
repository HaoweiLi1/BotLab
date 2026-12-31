#ifndef SLAM_OCCUPANCY_GRID_SLAM_HPP
#define SLAM_OCCUPANCY_GRID_SLAM_HPP

#include <deque>
#include <mutex>

#include <lcm/lcm-cpp.hpp>
#include <mbot_lcm_msgs/lidar_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>

#include <utils/geometric/pose_trace.hpp>
#include <utils/lcm_config.h>
#include <slam/mapping.hpp>
#include <slam/occupancy_grid.hpp>
#include <slam/particle_filter.hpp>

// LCM callbacks buffer measurements while a worker thread updates the pose and map.
class OccupancyGridSLAM {
public:
    OccupancyGridSLAM(int numParticles, int8_t hitOddsIncrease, int8_t missOddsDecrease,
                      lcm::LCM& lcmComm, bool waitForOptitrack, bool mappingOnlyMode = false,
                      bool localizationOnlyMode = false, bool actionOnlyMode = false,
                      const std::string mapFile = std::string("current.map"),
                      bool randomInitialPos = false, mbot_lcm_msgs::pose2D_t initialPose = {0, 0, 0, 0});

    ~OccupancyGridSLAM();

    // Process scans until stopSLAM requests shutdown.
    void runSLAM(void);
    void stopSLAM(void);

    void handleLaser(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                     const mbot_lcm_msgs::lidar_t* scan);
    void handleOdometry(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                        const mbot_lcm_msgs::pose2D_t* odometry);
    void handlePose(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                    const mbot_lcm_msgs::pose2D_t* pose);
    void handleOptitrack(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                         const mbot_lcm_msgs::pose2D_t* pose);

    mbot_lcm_msgs::pose2D_t getCurrentPose() const { return currentPose_; };

    enum Mode {
        INVALID = -1,
        mapping_only = 0,
        action_only = 1,
        localization_only = 2,
        full_slam = 3,
        idle = 99,
    };

private:
    Mode mode_;
    bool haveInitializedPoses_;
    bool waitingForOptitrack_;
    bool haveMap_;
    bool running_;
    int numIgnoredScans_;
    int iters_;
    std::string mapFile_;

    std::deque<mbot_lcm_msgs::lidar_t> incomingScans_;
    PoseTrace groundTruthPoses_;
    PoseTrace odometryPoses_;

    mbot_lcm_msgs::lidar_t currentScan_;
    mbot_lcm_msgs::pose2D_t currentOdometry_;

    mbot_lcm_msgs::pose2D_t initialPose_;
    mbot_lcm_msgs::pose2D_t previousPose_;
    mbot_lcm_msgs::pose2D_t currentPose_;
    mbot_lcm_msgs::occupancy_grid_t map_obj;

    ParticleFilter filter_;
    OccupancyGrid map_;
    Mapping mapper_;

    lcm::LCM& lcm_;
    std::vector<lcm::Subscription*> lcm_subscriptions_;
    int mapUpdateCount_;

    std::mutex dataMutex_;
    std::mutex stopMutex_;

    bool isReadyToUpdate(void);
    void runSLAMIteration(void);
    void copyDataForSLAMUpdate(void);
    void initializePosesIfNeeded(void);
    void updateLocalization(void);
    void updateMap(void);
    bool updateOdometry(const mbot_lcm_msgs::pose2D_t& odomPose,
                        const mbot_lcm_msgs::pose2D_t& slamPose);

    bool randomInitialPos_;
    float odomResetThreshDist_, odomResetThreshAng_;
};

#endif
