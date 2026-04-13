#pragma once

#include <AC_PID/AC_PID.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Param/AP_Param.h>

class AP_Fly_Wheel_Leg_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_Params(void);
};

class AP_Fly_Wheel_Leg_CHANNEL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_CHANNEL_Params(void);

    AP_Int8 arm_channel;
    AP_Int8 height_channel;
    AP_Int8 throttle_channel;
    AP_Int8 yaw_channel;
    AP_Int8 mode_channel;
    AP_Int8 fly_mode_channel;
    AP_Float throttle_pitch_max;
    AP_Float speed_max;
    AP_Float turn_command_max;
    AP_Float pwm_min;
    AP_Float pwm_max;
};

class AP_Fly_Wheel_Leg_Damiao_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_Damiao_Params(void);

    AP_Int8 enable;
    AP_Int8 left_id;
    AP_Int8 right_id;
    AP_Float vel_max;
    AP_Int16 feedback_timeout_ms;
};

class AP_Fly_Wheel_Leg_SYS_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_SYS_Params(void);

    /* 左侧驱动舵机方向 (1 或 -1) */
    AP_Int8 SERVO_L_DIR;

    /* 右侧驱动舵机方向 (1 或 -1) */
    AP_Int8 SERVO_R_DIR;

    /* 左侧驱动舵机PWM偏移 (us) */
    AP_Int16 SERVO_L_OFS;

    /* 右侧驱动舵机PWM偏移 (us) */
    AP_Int16 SERVO_R_OFS;

    /* 左轮扭矩方向 (1 或 -1) */
    AP_Int8 TIRE_L_DIR;

    /* 右轮扭矩方向 (1 或 -1) */
    AP_Int8 TIRE_R_DIR;

    /* 飞行模式腿部收拢 PWM (us) */
    AP_Int16 FLY_PWM;

    /* 降落准备腿部姿态 PWM (us) */
    AP_Int16 FLY_LAND_PWM;

};

class AP_Fly_Wheel_Leg_CTRL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_CTRL_Params(void);

    AC_PID speed_pid {
        AC_PID::Defaults {
            .p         = 0.5f,
            .i         = 0.0f,
            .d         = 0.0f,
            .ff        = 0.0f,
            .imax      = radians(10.0f),
            .filt_T_hz = 10.0f,
            .filt_E_hz = 10.0f,
            .filt_D_hz = 10.0f,
            .srmax     = 0,
            .srtau     = 1.0f,
            .dff       = 0.0f }
    };

    AC_PID pitch_pid {
        AC_PID::Defaults {
            .p         = 4.0f,
            .i         = 0.0f,
            .d         = 0.8f,
            .ff        = 0.0f,
            .imax      = 30.0f,
            .filt_T_hz = 10.0f,
            .filt_E_hz = 10.0f,
            .filt_D_hz = 10.0f,
            .srmax     = 0,
            .srtau     = 1.0f,
            .dff       = 0.0f }
    };

    AP_Float pitch_limit_deg;

    AP_Float pitch_kd_rate;

    AP_Int8 airborne_detect_enable;
    AP_Float airborne_z_g_max;
    AP_Float touchdown_z_g_trigger;
    AP_Float touchdown_z_g_min;
    AP_Float touchdown_z_g_max;
    AP_Float touchdown_stable_ms;

};
