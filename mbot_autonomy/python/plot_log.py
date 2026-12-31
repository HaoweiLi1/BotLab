"""Append SLAM_POSE messages from an LCM event log to a text file."""

import sys
import lcm
import matplotlib.pyplot as plt
from exlcm import example_t  # type: ignore

if len(sys.argv) < 2:
    sys.stderr.write("usage: read-log <logfile>\n")
    sys.exit(1)

log = lcm.EventLog(sys.argv[1], "r")

timestamps = []
x_positions = []
y_positions = []
orientations = []
lin_vel = []
rot_vel = []

for event in log:
    if event.channel == "SLAM_POSE":
        # Decoding requires a generated type matching the recorded channel.
        msg = example_t.decode(event.data)

        timestamps.append(msg.utime)
        x_positions.append(msg.x)
        y_positions.append(msg.y)
        orientations.append(msg.theta)

        print("Message:")
        print(" timestamp = %s" % str(msg.utime))
        print(" position = %s" % str(msg.x))
        print(" orientation = %s" % str(msg.y))
        print(" ranges: %s" % str(msg.theta))
        print("")

        with open("slam_pose_log_messages.txt", "a") as file:
            file.write(f"Message:\n")
            file.write(f" timestamp = {msg.utime}\n")
            file.write(f" x = {msg.x}\n")
            file.write(f" y = {msg.y}\n")
            file.write(f" theta = {msg.theta}\n")
            file.write("\n")
