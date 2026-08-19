#pragma once

#include <AC_PID/AC_PID.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Param/AP_Param.h>

class AP_Fly_Wheel_Leg_CHANNEL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_CHANNEL_Params(void);

    AP_Int8  emergency_lock_channel;
    AP_Int8  pitch_target_channel;
    AP_Int8  speed_target_channel;
    AP_Int8  speed_target_dir;
    AP_Int8  height_channel;
    AP_Int8  turn_channel;
    AP_Int8  balance_mix_channel;
    AP_Int8  roll_target_channel;
    AP_Int8  right_leg_lift_channel;
};

class AP_Fly_Wheel_Leg_Damiao_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_Damiao_Params(void);

    AP_Int8  left_id;
    AP_Int8  right_id;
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

    /* 左后主动杆PWM偏移 (us) */
    AP_Int16 SERVO_LB_OFS;

    /* 左前主动杆PWM偏移 (us) */
    AP_Int16 SERVO_LF_OFS;

    /* 右后主动杆PWM偏移 (us) */
    AP_Int16 SERVO_RB_OFS;

    /* 右前主动杆PWM偏移 (us) */
    AP_Int16 SERVO_RF_OFS;

    /* 左轮速度方向 (1 或 -1) */
    AP_Int8 TIRE_L_DIR;

    /* 右轮速度方向 (1 或 -1) */
    AP_Int8 TIRE_R_DIR;

    /* 轮子直径 (mm) */
    AP_Float WHEEL_DIAMETER;

};

class AP_Fly_Wheel_Leg_BAL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_BAL_Params(void);

    AP_Float pitch_p;
    AP_Float pitch_limit_deg;
    AP_Float speed_limit;
    AP_Float speed_slew_rate;

    AC_PID pitch_rate_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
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

    AC_PID speed_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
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
};

class AP_Fly_Wheel_Leg_ASSIST_PITCH_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ASSIST_PITCH_Params(void);

    AP_Float pitch_p;
    AP_Float pitch_limit_deg;

    AC_PID pitch_rate_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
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
};

class AP_Fly_Wheel_Leg_XPOS_POS_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_XPOS_POS_Params(void);

    AP_Float pos_p;
    AP_Float pos_i;
    AP_Float pos_d;
    AP_Float speed_max;
};

class AP_Fly_Wheel_Leg_XPOS_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_XPOS_Params(void);

    AP_Int8 enable;
    AP_Fly_Wheel_Leg_XPOS_POS_Params position;

    // 前向速度误差输出 pitch 命令，控制方向在调用处统一取反。
    AC_PID velocity_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
            .i         = 0.0f,
            .d         = 0.0f,
            .ff        = 0.0f,
            .imax      = 0.174533f,
            .filt_T_hz = 0.0f,
            .filt_E_hz = 0.0f,
            .filt_D_hz = 10.0f,
            .srmax     = 0,
            .srtau     = 1.0f,
            .dff       = 0.0f }
    };
};

class AP_Fly_Wheel_Leg_LEG_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_LEG_Params(void);

    AP_Float balance_pwm_max;
    AP_Float mix_ratio;
    AP_Int8  balance_dir;
    AP_Int8  right_lift_dir;

    AC_PID leg_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
            .i         = 0.0f,
            .d         = 0.0f,
            .ff        = 0.0f,
            .imax      = 200.0f,
            .filt_T_hz = 10.0f,
            .filt_E_hz = 10.0f,
            .filt_D_hz = 10.0f,
            .srmax     = 0,
            .srtau     = 1.0f,
            .dff       = 0.0f }
    };
};

class AP_Fly_Wheel_Leg_ROLL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ROLL_Params(void);

    AP_Float limit_deg;
    AP_Float balance_pwm_max;
    AP_Int8  balance_dir;

    AC_PID roll_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
            .i         = 0.0f,
            .d         = 0.0f,
            .ff        = 0.0f,
            .imax      = 200.0f,
            .filt_T_hz = 10.0f,
            .filt_E_hz = 10.0f,
            .filt_D_hz = 10.0f,
            .srmax     = 0,
            .srtau     = 1.0f,
            .dff       = 0.0f }
    };
};

class AP_Fly_Wheel_Leg_YAW_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_YAW_Params(void);

    AP_Float turn_speed_limit;
    AP_Float yaw_p;
    AP_Float yaw_d;
};

class AP_Fly_Wheel_Leg_ASSIST_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ASSIST_Params(void);

    // Ground 档旋翼油门输入映射：油门满杆对应的最大基础油门
    AP_Float max_stand_throttle;
    AP_Float pitch_error_gain;
    AP_Float pitch_rate_d;
    AP_Float pitch_limit_deg;
};

class AP_Fly_Wheel_Leg_FLIGHT_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_FLIGHT_Params(void);

    AP_Float flight_wheel_rf_cm;
    AP_Int8  airborne_detect_enable;
    AP_Float airborne_z_g_max;
    AP_Float touchdown_z_g_trigger;
    AP_Float airborne_latch_rf_cm;
    AP_Float touchdown_az_up_ms2;
    AP_Int16 touchdown_integrator_hold_ms;
    AP_Int16 unlock_integrator_hold_ms;
    AP_Float rf_lpf_hz;
};

class AP_Fly_Wheel_Leg_JUMP_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_JUMP_Params(void);

    AP_Int8  enable;
    AP_Int8  trigger_channel;
    AP_Float preload_pwm;
    AP_Float extend_pwm;
    AP_Int16 preload_ms;
    AP_Int16 extend_ms;
    AP_Int16 return_ms;
    AP_Int8  extend_throttle_enable;
    AP_Float extend_throttle;
    AP_Int16 extend_throttle_ms;
    AP_Float hold_pwm;
    AP_Float trajectory_distance_m;
    AP_Float trajectory_height_m;
    AP_Int16 throttle_ramp_down_ms;
    AP_Float trajectory_accel_z_cmss;
    AP_Float throttle_ramp_trigger_descent_speed_cms;
    AP_Int8  step_trigger_channel;
    AP_Float step_height_trigger_cm;
};

class AP_Fly_Wheel_Leg_CTRL_Params {
public:
    AP_Fly_Wheel_Leg_BAL_Params    balance;
    AP_Fly_Wheel_Leg_ASSIST_PITCH_Params assist_pitch;
    AP_Fly_Wheel_Leg_XPOS_Params   xpos;
    AP_Fly_Wheel_Leg_LEG_Params    leg;
    AP_Fly_Wheel_Leg_ROLL_Params   roll;
    AP_Fly_Wheel_Leg_YAW_Params    yaw;
    AP_Fly_Wheel_Leg_ASSIST_Params assist;
    AP_Fly_Wheel_Leg_FLIGHT_Params flight;
    AP_Fly_Wheel_Leg_JUMP_Params   jump;
};
