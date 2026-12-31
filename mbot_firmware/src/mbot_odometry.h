#include <mbot_lcm_msgs_serial.h>
#include <mbot/defs/mbot_params.h>
#include <math.h>

// Integrate body velocity over dt seconds. The pose uses metres and radians.
int mbot_calculate_odometry(serial_twist2D_t mbot_vel, float dt, serial_pose2D_t* odometry);
