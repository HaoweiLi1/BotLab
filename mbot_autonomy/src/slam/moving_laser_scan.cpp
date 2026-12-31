#include <slam/moving_laser_scan.hpp>
#include <utils/geometric/interpolation.hpp>
#include <mbot_lcm_msgs/lidar_t.hpp>
#include <mbot_lcm_msgs/pose2D_t.hpp>
#include <utils/geometric/angle_functions.hpp>
#include <cassert>

MovingLaserScan::MovingLaserScan(const mbot_lcm_msgs::lidar_t& scan,
                                 const mbot_lcm_msgs::pose2D_t& beginPose,
                                 const mbot_lcm_msgs::pose2D_t& endPose, int rayStride) {
    if (scan.num_ranges > 0) {
        if (rayStride < 1) {
            rayStride = 1;
        }

        for (int n = 0; n < scan.num_ranges; n += rayStride) {
            if (scan.ranges[n] > 0.1f) {
                // Each lidar return has its own timestamp and sensor origin.
                mbot_lcm_msgs::pose2D_t rayPose =
                    interpolate_pose_by_time(scan.times[n], beginPose, endPose);

                adjusted_ray_t ray;

                ray.origin.x = rayPose.x;
                ray.origin.y = rayPose.y;
                ray.range = scan.ranges[n];
                ray.theta = wrap_to_pi(rayPose.theta + scan.thetas[n]);

                // Discard returns beyond five metres.
                if (ray.range > 5) {
                } else {
                    adjustedRays_.push_back(ray);
                }
            }
        }
    }
}
