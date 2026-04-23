#pragma once

#include <AC_PID/AC_PID.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Param/AP_Param.h>

class AP_Fly_Wheel_Leg_CHANNEL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_CHANNEL_Params(void);

    AP_Int8 arm_channel;
    AP_Int8 height_channel;
    AP_Int8 throttle_channel;
    AP_Int8 yaw_channel;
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
    AP_Float speed_target_filt_hz;
    // 目标轮速的硬性斜率限幅 (rad/s^2)：限制 wheel_speed_target 的最大变化率，防止杆量阶跃导致姿态目标瞬间顶满。
    // 0 表示关闭该限幅，此时只有 speed_target_filt_hz 的一阶低通在平滑。
    AP_Float speed_target_accel_max;
    // 触地检测高度阈值 (cm)，同时决定轮子开转高度（旋翼 disarm 后才开转，所以高度对齐 = 触地阈值）。
    AP_Float flight_balance_rf_cm;

    // 离地锁存阈值 (cm)：测距滤后高度 > 该值时，在 FULL 档下锁存 _wheel_air_inhibit=true。
    // 该值应明显高于机器人自然站立时下视测距读数（典型 15~25cm），避免地面静止误锁存；
    // 以及高于 flight_balance_rf_cm + 冲击瞬时抖动幅度，形成迟滞，防止地面起桨时瞬时触发触地 disarm。
    AP_Float airborne_latch_rf_cm;

    AP_Int8 airborne_detect_enable;
    AP_Float airborne_z_g_max;
    AP_Float touchdown_z_g_trigger;

    // 触地路径的方向判据：地理系 Z 向比力的"向上硬冲击"绝对阈值 (m/s^2)。
    // NED 下静止时 accel_ef.z ≈ -g，真正触地冲击会把该值拉得更负。
    // 当 accel_ef.z < -touchdown_az_up_ms2 且测距低时，判为硬撞地面，立即解除 _wheel_air_inhibit。
    // 该阈值应 > 9.8，例如 15 表示向上 15 m/s^2 以上才算触地。
    AP_Float touchdown_az_up_ms2;

    // 测距原始值（get_backend(0)->distance_cm()）送入的一阶低通截止频率 (Hz)，<=0 表示关闭滤波
    AP_Float rf_lpf_hz;

    // 飞行档触地后，姿态/速度 PID 积分继续冻结的时间 (ms)；>=该值后放开积分累积
    AP_Int16 touchdown_integrator_hold_ms;

};
