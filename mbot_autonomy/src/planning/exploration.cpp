#include <planning/exploration.hpp>
#include <planning/frontiers.hpp>
#include <utils/lcm_config.h>
#include <utils/grid_utils.hpp>
#include <utils/timestamp.h>
#include <mbot/mbot_channels.h>
#include <slam/slam_channels.h>
#include <fstream>
#include <iostream>
#include <queue>
#include <unistd.h>
#include <cassert>
#include <mbot_lcm_msgs/mbot_message_received_t.hpp>
#include <mbot_lcm_msgs/occupancy_grid_t.hpp>
#include <mbot_lcm_msgs/path2D_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <mbot_lcm_msgs/exploration_status_t.hpp>
#include <mbot_lcm_msgs/twist2D_t.hpp>

const float kReachedPositionThreshold = 0.05f;

bool are_equal(const mbot_lcm_msgs::pose2D_t& lhs, const mbot_lcm_msgs::pose2D_t& rhs) {
    return (lhs.x == rhs.x) && (lhs.y == rhs.y) && (lhs.theta == rhs.theta);
}

using pose_t = mbot_lcm_msgs::pose2D_t;
using pose_vec_t = std::vector<pose_t>;
bool are_equal(const pose_vec_t& lhs, const pose_vec_t& rhs) {
    if (lhs.size() != rhs.size()) return false;
    for (int i = 0; i < rhs.size(); i++) {
        if (!are_equal(lhs[i], rhs[i])) return false;
    }
    return true;
}

Exploration::Exploration(lcm::LCM* lcmInstance)
    : state_(mbot_lcm_msgs::exploration_status_t::STATE_INITIALIZING), haveNewPose_(false),
      haveNewMap_(false), haveHomePose_(false), lcmInstance_(lcmInstance), pathReceived_(false) {
    assert(lcmInstance_);

    lcmInstance_->subscribe(SLAM_MAP_CHANNEL, &Exploration::handleMap, this);
    lcmInstance_->subscribe(SLAM_POSE_CHANNEL, &Exploration::handlePose, this);
    lcmInstance_->subscribe(MESSAGE_CONFIRMATION_CHANNEL, &Exploration::handleConfirmation, this);

    mbot_lcm_msgs::exploration_status_t status;
    status.utime = utime_now();
    status.state = mbot_lcm_msgs::exploration_status_t::STATE_INITIALIZING;
    status.status = mbot_lcm_msgs::exploration_status_t::STATUS_IN_PROGRESS;

    lcmInstance_->publish(EXPLORATION_STATUS_CHANNEL, &status);

    MotionPlannerParams params;
    params.robotRadius = 0.2;
    planner_.setParams(params);

    initialized_ = false;
}

bool Exploration::exploreEnvironment() {
    while ((state_ != mbot_lcm_msgs::exploration_status_t::STATE_COMPLETED_EXPLORATION) &&
           (state_ != mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION)) {
        if (isReadyToUpdate()) {
            runExploration();
        } else {
            usleep(10000);
        }
    }

    return state_ == mbot_lcm_msgs::exploration_status_t::STATE_COMPLETED_EXPLORATION;
}

void Exploration::handleMap(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                            const mbot_lcm_msgs::occupancy_grid_t* map) {
    std::lock_guard<std::mutex> autoLock(dataLock_);
    incomingMap_.fromLCM(*map);
    haveNewMap_ = true;
}

void Exploration::handlePose(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                             const mbot_lcm_msgs::pose2D_t* pose) {
    std::lock_guard<std::mutex> autoLock(dataLock_);
    incomingPose_ = *pose;
    haveNewPose_ = true;
}

void Exploration::handleConfirmation(const lcm::ReceiveBuffer* rbuf, const std::string& channel,
                                     const mbot_lcm_msgs::mbot_message_received_t* confirm) {
    std::lock_guard<std::mutex> autoLock(dataLock_);
    if (confirm->channel == CONTROLLER_PATH_CHANNEL && confirm->creation_time == most_recent_path_time)
        pathReceived_ = true;
}

bool Exploration::isReadyToUpdate(void) {
    std::lock_guard<std::mutex> autoLock(dataLock_);
    return haveNewMap_ && haveNewPose_;
}

void Exploration::runExploration(void) {
    assert(isReadyToUpdate());
    copyDataForUpdate();
    executeStateMachine();
}

void Exploration::copyDataForUpdate(void) {
    std::lock_guard<std::mutex> autoLock(dataLock_);

    if (haveNewMap_) {
        currentMap_ = incomingMap_;
        haveNewMap_ = false;
        planner_.setMap(currentMap_);
    }

    currentPose_ = incomingPose_;
    haveNewPose_ = false;

    if (!haveHomePose_) {
        homePose_ = incomingPose_;
        haveHomePose_ = true;
    }
}

void Exploration::executeStateMachine(void) {
    bool stateChanged = false;
    int8_t nextState = state_;

    mbot_lcm_msgs::path2D_t previousPath = currentPath_;

    do {
        switch (state_) {
        case mbot_lcm_msgs::exploration_status_t::STATE_INITIALIZING:
            nextState = executeInitializing();
            break;
        case mbot_lcm_msgs::exploration_status_t::STATE_EXPLORING_MAP:
            nextState = executeExploringMap(stateChanged);
            break;

        case mbot_lcm_msgs::exploration_status_t::STATE_RETURNING_HOME:
            nextState = executeReturningHome(stateChanged);
            break;

        case mbot_lcm_msgs::exploration_status_t::STATE_COMPLETED_EXPLORATION:
            nextState = executeCompleted(stateChanged);
            break;

        case mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION:
            nextState = executeFailed(stateChanged);
            break;
        }

        stateChanged = nextState != state_;
        state_ = nextState;
    } while (stateChanged);

    // Retry until MSG_CONFIRM matches the path timestamp. The robot's pose
    // determines arrival independently of this acknowledgement.
    if (!pathReceived_) {
        if (currentPath_.path_length > 0) lcmInstance_->publish(CONTROLLER_PATH_CHANNEL, &currentPath_);
    }

    if (!are_equal(previousPath.path, currentPath_.path)) {
        if (currentPath_.path_length > 0) lcmInstance_->publish(CONTROLLER_PATH_CHANNEL, &currentPath_);

        pathReceived_ = false;
        most_recent_path_time = currentPath_.utime;
    }
}

int8_t Exploration::executeInitializing(void) {
    mbot_lcm_msgs::exploration_status_t status;
    status.utime = utime_now();
    status.state = mbot_lcm_msgs::exploration_status_t::STATE_INITIALIZING;
    status.status = mbot_lcm_msgs::exploration_status_t::STATUS_COMPLETE;

    lcmInstance_->publish(EXPLORATION_STATUS_CHANNEL, &status);

    frontier_processing_t result =
        plan_path_to_frontier(frontiers_, currentPose_, currentMap_, planner_);
    currentPath_ = result.path_selected;

    return mbot_lcm_msgs::exploration_status_t::STATE_EXPLORING_MAP;
}

int8_t Exploration::executeExploringMap(bool initialize) {
    mbot_lcm_msgs::exploration_status_t status;
    status.utime = utime_now();
    status.state = mbot_lcm_msgs::exploration_status_t::STATE_EXPLORING_MAP;

    mbot_lcm_msgs::twist2D_t vel_limits_;
    vel_limits_.vx = 0.2;
    vel_limits_.vy = 0;
    vel_limits_.wz = M_PI / 2.0;
    lcmInstance_->publish(MBOT_MAX_VEL_CHANNEL, &vel_limits_);

    // Replan after reaching the current goal, using the latest map and pose.
    frontiers_ = find_map_frontiers(currentMap_, currentPose_, minFrontierLength_);
    if (frontiers_.empty()) {
        // STATUS_COMPLETE ends this phase and starts the trip home.
        sleep(10);
        status.status = mbot_lcm_msgs::exploration_status_t::STATUS_COMPLETE;
        currentPath_.path_length = 0;
        currentPath_.path.clear();
    } else {
        mbot_lcm_msgs::pose2D_t goal_pose;
        mbot_lcm_msgs::path2D_t previousPath = currentPath_;
        goal_pose.x = previousPath.path.back().x;
        goal_pose.y = previousPath.path.back().y;
        if (fabs(goal_pose.x - currentPose_.x) < kReachedPositionThreshold &&
            fabs(goal_pose.y - currentPose_.y) < kReachedPositionThreshold) {
            sleep(10);
            frontier_processing_t result =
                plan_path_to_frontier(frontiers_, currentPose_, currentMap_, planner_);
            currentPath_ = result.path_selected;
        } else {
            currentPath_ = previousPath;
        }

        if (currentPath_.path_length > 1) {
            status.status = mbot_lcm_msgs::exploration_status_t::STATUS_IN_PROGRESS;
        } else {
            status.status = mbot_lcm_msgs::exploration_status_t::STATE_RETURNING_HOME;
        }
    }

    lcmInstance_->publish(EXPLORATION_STATUS_CHANNEL, &status);

    switch (status.status) {
    case mbot_lcm_msgs::exploration_status_t::STATUS_IN_PROGRESS:
        return mbot_lcm_msgs::exploration_status_t::STATE_EXPLORING_MAP;

    case mbot_lcm_msgs::exploration_status_t::STATUS_COMPLETE:
        return mbot_lcm_msgs::exploration_status_t::STATE_RETURNING_HOME;

    case mbot_lcm_msgs::exploration_status_t::STATUS_FAILED:
        return mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION;

    default:
        std::cerr
            << "ERROR: Exploration::executeExploringMap: Set an invalid exploration status. Exploration failed!";
        return mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION;
    }
}

int8_t Exploration::executeReturningHome(bool initialize) {
    printf("Returning home\n");

    mbot_lcm_msgs::exploration_status_t status;
    status.utime = utime_now();
    status.state = mbot_lcm_msgs::exploration_status_t::STATE_RETURNING_HOME;

    // The competition course uses the map origin as home.
    homePose_.x = 0.0;
    homePose_.y = 0.0;
    homePose_.theta = 0.0;

    double distToHome = distance_between_points(Point<float>(homePose_.x, homePose_.y),
                                                Point<float>(currentPose_.x, currentPose_.y));

    currentPath_ = planner_.planPath(currentPose_, homePose_);

    if (distToHome <= kReachedPositionThreshold) {
        status.status = mbot_lcm_msgs::exploration_status_t::STATUS_COMPLETE;
    } else if (currentPath_.path.size() > 1) {
        status.status = mbot_lcm_msgs::exploration_status_t::STATUS_IN_PROGRESS;
    } else {
        status.status = mbot_lcm_msgs::exploration_status_t::STATUS_FAILED;
    }

    lcmInstance_->publish(EXPLORATION_STATUS_CHANNEL, &status);

    if (status.status == mbot_lcm_msgs::exploration_status_t::STATUS_IN_PROGRESS) {
        return mbot_lcm_msgs::exploration_status_t::STATE_RETURNING_HOME;
    } else if (status.status == mbot_lcm_msgs::exploration_status_t::STATUS_FAILED) {
        return mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION;
    } else
        return mbot_lcm_msgs::exploration_status_t::STATE_COMPLETED_EXPLORATION;
}

int8_t Exploration::executeCompleted(bool initialize) {
    mbot_lcm_msgs::exploration_status_t msg;
    msg.utime = utime_now();
    msg.state = mbot_lcm_msgs::exploration_status_t::STATE_COMPLETED_EXPLORATION;
    msg.status = mbot_lcm_msgs::exploration_status_t::STATUS_COMPLETE;

    lcmInstance_->publish(EXPLORATION_STATUS_CHANNEL, &msg);

    return mbot_lcm_msgs::exploration_status_t::STATE_COMPLETED_EXPLORATION;
}

int8_t Exploration::executeFailed(bool initialize) {
    mbot_lcm_msgs::exploration_status_t msg;
    msg.utime = utime_now();
    msg.state = mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION;
    msg.status = mbot_lcm_msgs::exploration_status_t::STATUS_FAILED;

    lcmInstance_->publish(EXPLORATION_STATUS_CHANNEL, &msg);

    return mbot_lcm_msgs::exploration_status_t::STATE_FAILED_EXPLORATION;
}
