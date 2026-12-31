#include "mbot_controller.h"

rc_filter_t left_wheel_pid;
rc_filter_t right_wheel_pid;
rc_filter_t back_wheel_pid;
rc_filter_t mbot_vx_pid;
rc_filter_t mbot_vy_pid;
rc_filter_t mbot_wz_pid;
rc_filter_t low_pass;

int mbot_init_ctlr(mbot_ctlr_cfg_t ctlr_cfg) {
    left_wheel_pid = rc_filter_empty();
    right_wheel_pid = rc_filter_empty();
    mbot_wz_pid = rc_filter_empty();

    rc_filter_pid(&left_wheel_pid, ctlr_cfg.left.kp, ctlr_cfg.left.ki, ctlr_cfg.left.kd,
                  ctlr_cfg.left.Tf, MAIN_LOOP_PERIOD);
    rc_filter_pid(&right_wheel_pid, ctlr_cfg.right.kp, ctlr_cfg.right.ki, ctlr_cfg.right.kd,
                  ctlr_cfg.right.Tf, MAIN_LOOP_PERIOD);
    rc_filter_pid(&mbot_wz_pid, ctlr_cfg.wz.kp, ctlr_cfg.wz.ki, ctlr_cfg.wz.kd, ctlr_cfg.wz.Tf,
                  MAIN_LOOP_PERIOD);

    return 0;
}

// The caller adds these feedback corrections to the calibrated feedforward duty.
int mbot_motor_vel_ctlr(serial_mbot_motor_vel_t vel_cmd, serial_mbot_motor_vel_t vel,
                        serial_mbot_motor_pwm_t* mbot_motor_pwm) {
    float left_error = vel_cmd.velocity[MOT_L] - vel.velocity[MOT_L];
    float right_error = vel_cmd.velocity[MOT_R] - vel.velocity[MOT_R];

    printf("right err is: %f", right_error);
    printf("left err is: %f \n", left_error);

    float left_cmd = rc_filter_march(&left_wheel_pid, left_error);
    float right_cmd = rc_filter_march(&right_wheel_pid, right_error);

    left_cmd = fmaxf(fminf(left_cmd, 10.0f), -10.0f);
    right_cmd = fmaxf(fminf(right_cmd, 10.0f), -10.0f);

    mbot_motor_pwm->pwm[MOT_L] = left_cmd;
    mbot_motor_pwm->pwm[MOT_R] = right_cmd;

#ifdef MBOT_TYPE_OMNI
    float back_error = vel_cmd.velocity[MOT_B] - vel.velocity[MOT_B];
    float back_cmd = rc_filter_march(&back_wheel_pid, back_error);
    mbot_motor_pwm->pwm[MOT_B] = back_cmd;
#endif

    return 0;
}

int mbot_ctlr(serial_twist2D_t vel_cmd, serial_twist2D_t vel,
              serial_mbot_motor_vel_t* mbot_motor_vel_cmd) {
    // Apply the yaw correction before computing the signed wheel targets.
    float wz_error = vel_cmd.wz - vel.wz;
    float az_cmd = rc_filter_march(&mbot_wz_pid, wz_error);
    float wz_cmd = vel_cmd.wz + az_cmd;

    if (fabs(wz_cmd) < 0.01) {
        wz_cmd = 0.0;
    }

    // In the Classic wheel convention, forward motion has opposite signs
    // on the two motors. A pure turn has the same sign on both.
    mbot_motor_vel_cmd->velocity[MOT_L] = (vel_cmd.vx - DIFF_BASE_RADIUS * wz_cmd) / DIFF_BASE_RADIUS;
    mbot_motor_vel_cmd->velocity[MOT_R] = (-vel_cmd.vx - DIFF_BASE_RADIUS * wz_cmd) / DIFF_BASE_RADIUS;
    return 0;
}
