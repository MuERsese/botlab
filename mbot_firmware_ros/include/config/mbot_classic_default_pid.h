#ifndef CONFIG_MBOT_CLASSIC_DEFAULT_PID_H
#define CONFIG_MBOT_CLASSIC_DEFAULT_PID_H

#include "../../src/mbot_controller.h"

// Default PID gains (mirrors mbot_classic_pid.yaml)
static const mbot_pid_config_t MBOT_DEFAULT_PID_GAINS = {
    .left_wheel  = { .kp = 0.05f, .ki = 0.5f, .kd = 0.0f, .tf = 0.05f },
    .right_wheel = { .kp = 0.05f, .ki = 0.5f, .kd = 0.0f, .tf = 0.05f },
};

static const int MBOT_DEFAULT_CONTROL_MODE = 2; // # 0=FF only, 1=PID only, 2=FF+PID

#endif /* CONFIG_MBOT_CLASSIC_DEFAULT_PID_H */ 