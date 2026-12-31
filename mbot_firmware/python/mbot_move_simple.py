"""Reset odometry and command a five-second turn on the MBot."""

import time
import lcm
import sys
from mbot_lcm_msgs.twist2D_t import twist2D_t
from mbot_lcm_msgs.pose2D_t import pose2D_t

lc = lcm.LCM("udpm://239.255.76.67:7667?ttl=0")

init_odometry = pose2D_t()
init_odometry.x = 0
init_odometry.y = 0
init_odometry.theta = 0

lc.publish("MBOT_ODOMETRY_RESET", init_odometry.encode())

fwd_vel = 0  # m/s
turn_vel = 3.3  # rad/s

command = twist2D_t()
command.vx = fwd_vel
command.wz = turn_vel

lc.publish("MBOT_VEL_CMD", command.encode())
# The stop command follows the five-second turn.
time.sleep(5)
print("Finished")

command.vx = 0
command.wz = 0
lc.publish("MBOT_VEL_CMD", command.encode())
