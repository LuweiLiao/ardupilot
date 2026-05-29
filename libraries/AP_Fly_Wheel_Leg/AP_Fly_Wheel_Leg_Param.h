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
    AP_Int8  height_channel;
    AP_Int8  turn_channel;
    AP_Int8  balance_mix_channel;
    AP_Int8  roll_target_channel;
    AP_Int8  x_pos_hold_channel;

    AP_Float pwm_min;
    AP_Float pwm_max;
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

    /* 左轮速度方向 (1 或 -1) */
    AP_Int8 TIRE_L_DIR;

    /* 右轮速度方向 (1 或 -1) */
    AP_Int8 TIRE_R_DIR;
};

class AP_Fly_Wheel_Leg_CTRL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_CTRL_Params(void);

    AP_Float pitch_p;
    AP_Float speed_p;
    AP_Float speed_i;

    AP_Float pitch_limit_deg;
    AP_Float speed_limit;
    AP_Float turn_speed_limit;
    AP_Float flight_wheel_rf_cm;
    AP_Int8  airborne_detect_enable;
    AP_Float airborne_z_g_max;
    AP_Float touchdown_z_g_trigger;
    AP_Float airborne_latch_rf_cm;
    AP_Float touchdown_az_up_ms2;
    AP_Int16 touchdown_integrator_hold_ms;
    AP_Float rf_lpf_hz;
    AP_Float leg_balance_pwm_max;
    AP_Float balance_mix_ratio;
    AP_Int8  leg_balance_dir;
    AP_Int16 unlock_integrator_hold_ms;
    AP_Float roll_limit_deg;
    AP_Float roll_balance_pwm_max;
    AP_Int8  roll_balance_dir;

    // Ground 档摇杆基础油门上限 = 该比例 × MOT_THST_HOVER；0=不限制
    AP_Float assist_hover_limit;
    // Ground 档混控后单电机输出上限 = 该比例 × MOT_THST_HOVER；0=不限制
    AP_Float assist_output_limit;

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
