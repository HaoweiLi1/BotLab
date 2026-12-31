#ifndef MBOT_CLASSIC_H
#define MBOT_CLASSIC_H

#include <pico/stdlib.h>
#include <pico/mutex.h>
#include <pico/time.h>
#include <hardware/gpio.h>
#include <mbot/motor/motor.h>
#include <mbot/encoder/encoder.h>
#include <mbot/motor/motor.h>
#include <mbot/defs/mbot_pins.h>
#include <mbot/defs/mbot_params.h>
#include <mbot/fram/fram.h>
#include <mbot/imu/imu.h>
#include <mbot/utils/utils.h>
#include <rc/math/filter.h>
#include <rc/mpu/mpu.h>
#include <math.h>
#include <inttypes.h>
#include "mbot_print.h"
#include "mbot_comms.h"
#include "mbot_odometry.h"
#include "mbot_controller.h"

#include "config/mbot_classic_config.h"

// Wheel rates are in rad/s. Body velocity uses m/s and rad/s.
int mbot_calculate_diff_body_vel(float wheel_left_vel, float wheel_right_vel,
                                 serial_twist2D_t* mbot_vel);

int mbot_calculate_diff_body_vel_imu(float wheel_left_vel, float wheel_right_vel, serial_mbot_imu_t imu,
                                     serial_twist2D_t* mbot_vel);

#endif /*MBOT_CLASSIC_H*/
