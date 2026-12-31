#include <unistd.h>
#include <cassert>
#include <chrono>
#include <fstream>

#include <mbot_lcm_msgs/pose2D_t.hpp>

#include <slam/slam.hpp>
#include <slam/slam_channels.h>
#include <mbot/mbot_channels.h>
#include <utils/geometric/angle_functions.hpp>

#define LOG_HEADER "[SLAM] "

OccupancyGridSLAM::OccupancyGridSLAM(int numParticles, int8_t hitOddsIncrease, int8_t missOddsDecrease,
                                     lcm::LCM& lcmComm, bool waitForOptitrack, bool mappingOnlyMode,
                                     bool localizationOnlyMode, bool actionOnlyMode,
                                     const std::string mapFile, bool randomInitialPos,
                                     mbot_lcm_msgs::pose2D_t initialPose)
    : mode_(full_slam), haveInitializedPoses_(false), waitingForOptitrack_(waitForOptitrack),
      haveMap_(false), running_(true), numIgnoredScans_(0), iters_(0), filter_(numParticles),
      map_(20.0f, 20.0f, 0.025f), mapper_(5.0f, hitOddsIncrease, missOddsDecrease), lcm_(lcmComm),
      mapUpdateCount_(0), randomInitialPos_(randomInitialPos), odomResetThreshDist_(0.05),
      odomResetThreshAng_(0.08), mapFile_(mapFile), initialPose_(initialPose) {
    assert(!(mappingOnlyMode && localizationOnlyMode));
    if (mappingOnlyMode)
        mode_ = mapping_only;
    else {
        if (localizationOnlyMode) {
            haveMap_ = map_.loadFromFile(mapFile_);
            assert(haveMap_);
            mode_ = localization_only;
            if (!haveMap_)
                std::cout << LOG_HEADER << "WARNING! Map is bad: " << mapFile_ << std::endl;
            else
                std::cout << LOG_HEADER << "Localization only mode. Using map: " << mapFile_
                          << std::endl;
        }
        if (actionOnlyMode)
            mode_ = action_only;
        else if (!haveMap_)
            mode_ = full_slam;
    }

    currentOdometry_.utime = 0;
    currentScan_.utime = 0;

    lcm_subscriptions_.push_back(lcm_.subscribe(LIDAR_CHANNEL, &OccupancyGridSLAM::handleLaser, this));
    lcm_subscriptions_.push_back(
        lcm_.subscribe(ODOMETRY_CHANNEL, &OccupancyGridSLAM::handleOdometry, this));

    if (mode_ == mapping_only) {
        lcm_subscriptions_.push_back(
            lcm_.subscribe(SLAM_POSE_CHANNEL, &OccupancyGridSLAM::handlePose, this));
    }

    previousPose_.x = previousPose_.y = previousPose_.theta = 0.0f;
    currentPose_.x = currentPose_.y = currentPose_.theta = 0.0f;

    mbot_lcm_msgs::pose2D_t reset;
    reset.x = initialPose.x;
    reset.y = initialPose.y;
    reset.theta = initialPose.theta;
    lcm_.publish(ODOMETRY_RESET_CHANNEL, &reset);

    std::cout << LOG_HEADER << "SLAM initialized in mode " << mode_ << std::endl;
}

void OccupancyGridSLAM::runSLAM(void) {
    iters_ = 0;
    while (true) {
        if (isReadyToUpdate()) {
            runSLAMIteration();
            iters_++;
        } else {
            usleep(1000);
        }

        std::lock_guard<std::mutex> autoLock(stopMutex_);
        if (!running_) break;
    }

    if (mode_ != localization_only) {
        if (map_.saveToFile(mapFile_)) {
            std::cout << LOG_HEADER << "Map saved to " << mapFile_ << std::endl;
        }
    }

    std::cout << LOG_HEADER << "SLAM completed." << std::endl;
}

void OccupancyGridSLAM::stopSLAM() {
    std::lock_guard<std::mutex> autoLock(stopMutex_);
    running_ = false;
}

void OccupancyGridSLAM::handleLaser(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                                    const mbot_lcm_msgs::lidar_t* scan) {
    const int kNumIgnoredForMessage = 10;
    std::lock_guard<std::mutex> autoLock(dataMutex_);
    bool haveOdom = (mode_ != mapping_only) && !odometryPoses_.empty() &&
                    (odometryPoses_.front().utime <= scan->times.front());
    bool havePose = (mode_ == mapping_only) && !groundTruthPoses_.empty() &&
                    (groundTruthPoses_.front().utime <= scan->times.front());

    if (haveOdom || havePose) {
        incomingScans_.push_back(*scan);

        if (numIgnoredScans_ >= kNumIgnoredForMessage) {
            std::cout << LOG_HEADER
                      << "INFO: OccupancyGridSLAM: Received odometry or pose data, "
                         "so laser scans are now being saved.\n";
            numIgnoredScans_ = 0;
        }
    } else {
        ++numIgnoredScans_;
    }

    if (numIgnoredScans_ == kNumIgnoredForMessage) {
        std::cout
            << LOG_HEADER
            << "WARNING: OccupancyGridSLAM: Ignoring scan because no odometry data "
               "is available. Please start the odometry module or use a log with ground-truth poses.\n";
    }
}

void OccupancyGridSLAM::handleOdometry(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                                       const mbot_lcm_msgs::pose2D_t* odometry) {
    std::lock_guard<std::mutex> autoLock(dataMutex_);

    mbot_lcm_msgs::pose2D_t odomPose;
    odomPose.utime = odometry->utime;
    odomPose.x = odometry->x;
    odomPose.y = odometry->y;
    odomPose.theta = odometry->theta;
    odometryPoses_.addPose(odomPose);
}

void OccupancyGridSLAM::handlePose(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                                   const mbot_lcm_msgs::pose2D_t* pose) {
    std::lock_guard<std::mutex> autoLock(dataMutex_);
    groundTruthPoses_.addPose(*pose);
}

void OccupancyGridSLAM::handleOptitrack(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                                        const mbot_lcm_msgs::pose2D_t* pose) {
    std::lock_guard<std::mutex> autoLock(dataMutex_);

    if (waitingForOptitrack_) {
        initialPose_ = *pose;
        waitingForOptitrack_ = false;
    }
}

bool OccupancyGridSLAM::isReadyToUpdate(void) {
    std::lock_guard<std::mutex> autoLock(dataMutex_);

    bool haveData = false;

    if (!incomingScans_.empty()) {
        const mbot_lcm_msgs::lidar_t& nextScan = incomingScans_.front();

        // Readiness uses the first ray. PoseTrace can clamp the end pose to its newest sample.
        bool haveNewOdom =
            (mode_ != mapping_only) && (odometryPoses_.containsPoseAtTime(nextScan.times.front()));
        bool haveNewPose =
            (mode_ == mapping_only) && (groundTruthPoses_.containsPoseAtTime(nextScan.times.front()));

        haveData = haveNewOdom || haveNewPose;
    }

    return haveData && !waitingForOptitrack_;
}

void OccupancyGridSLAM::runSLAMIteration(void) {
    copyDataForSLAMUpdate();
    initializePosesIfNeeded();

    if (currentScan_.num_ranges > 100)
    {
        // In full SLAM, score this scan against the previous map before adding its hits.
        updateLocalization();
        updateMap();
    } else {
        std::cerr << "ERROR: OccupancyGridSLAM: Detected invalid laser scan with "
                  << currentScan_.num_ranges << " ranges.\n";
    }
}

void OccupancyGridSLAM::copyDataForSLAMUpdate(void) {
    std::lock_guard<std::mutex> autoLock(dataMutex_);

    currentScan_ = incomingScans_.front();
    incomingScans_.pop_front();

    if (mode_ == mapping_only) {
        // Mapping-only runs use an external pose at the final ray timestamp.
        previousPose_ = currentPose_;
        currentPose_ = groundTruthPoses_.poseAt(currentScan_.times.back());
    } else {
        currentOdometry_ = odometryPoses_.poseAt(currentScan_.times.back());
    }
}

void OccupancyGridSLAM::initializePosesIfNeeded(void) {
    if (!haveInitializedPoses_) {
        previousPose_ = initialPose_;
        // Anchor the initial poses to the first and last rays of this scan.
        previousPose_.utime = currentScan_.times.front();

        currentPose_ = previousPose_;
        currentPose_.utime = currentScan_.times.back();
        haveInitializedPoses_ = true;

        if (randomInitialPos_)
            filter_.initializeFilterRandomly(map_);
        else
            filter_.initializeFilterAtPose(previousPose_);
    }

    assert(haveInitializedPoses_);
}

void OccupancyGridSLAM::updateLocalization(void) {
    if (haveMap_ && (mode_ != mapping_only)) {
        previousPose_ = currentPose_;
        if (mode_ == action_only) {
            currentPose_ = filter_.updateFilterActionOnly(currentOdometry_);
        } else {
            currentPose_ = filter_.updateFilter(currentOdometry_, currentScan_, map_);
        }

        auto particles = filter_.particles();

        lcm_.publish(SLAM_POSE_CHANNEL, &currentPose_);
        lcm_.publish(SLAM_PARTICLES_CHANNEL, &particles);
    }
}

bool OccupancyGridSLAM::updateOdometry(const mbot_lcm_msgs::pose2D_t& odomPose,
                                       const mbot_lcm_msgs::pose2D_t& slamPose) {
    float dist = sqrt(pow(odomPose.x - slamPose.x, 2) + pow(odomPose.y - slamPose.y, 2));
    float theta = fabs(wrap_to_pi(odomPose.theta - slamPose.theta));

    if (dist > odomResetThreshDist_ || theta > odomResetThreshAng_) {
        mbot_lcm_msgs::pose2D_t newOdom;
        newOdom.x = slamPose.x;
        newOdom.y = slamPose.y;
        newOdom.theta = slamPose.theta;

        lcm_.publish(ODOMETRY_RESET_CHANNEL, &newOdom);

        currentOdometry_ = currentPose_;
        filter_.resetOdometry(currentOdometry_);

        return true;
    }

    return false;
}

void OccupancyGridSLAM::updateMap(void) {
    if (mode_ != localization_only && mode_ != action_only) {
        mapper_.updateMap(currentScan_, currentPose_, map_);
        haveMap_ = true;
    }

    // Publish one map per five updates to limit LCM traffic.
    if (mapUpdateCount_ % 5 == 0) {
        auto mapMessage = map_.toLCM();

        lcm_.publish(SLAM_MAP_CHANNEL, &mapMessage);
        if (mode_ != localization_only) {
            map_.saveToFile(mapFile_);
        }
    }

    ++mapUpdateCount_;
}

OccupancyGridSLAM::~OccupancyGridSLAM() {
    for (auto sub : lcm_subscriptions_) {
        lcm_.unsubscribe(sub);
    }
};
