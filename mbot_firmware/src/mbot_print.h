#ifndef MBOT_PRINT_H
#define MBOT_PRINT_H

#include "mbot_comms.h"

extern uint64_t global_utime;

// Both table formatters write readings into the caller's terminal buffer.
void generateTableInt(char* buf, int rows, int cols, const char* title, const char* headings[],
                      int data[rows][cols]);

void generateTableFloat(char* buf, int rows, int cols, const char* title, const char* headings[],
                        float data[rows][cols]);

void generateBottomLine(char* buf, int cols);

void mbot_print_state(serial_mbot_imu_t imu, serial_mbot_encoders_t encoders, serial_pose2D_t odometry,
                      serial_mbot_motor_vel_t motor_vel);
#endif /* MBOT_PRINT_H */
