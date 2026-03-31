#pragma once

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

    AP_Int8 throttle_channel;
    AP_Int8 roll_channel;
    AP_Int8 pitch_channel;
    AP_Int8 yaw_channel;

    AP_Float throttle_x_max;
    AP_Float throttle_y_max;

    AP_Float throttle_roll_max;
    AP_Float throttle_pitch_max;
    AP_Float throttle_yaw_max;

    AP_Float body_height;
    AP_Float left_lift;

    AP_Int8 mode_channel;
    AP_Int8 walk_mode_channel; // 陆地模式通道
    AP_Int8 fly_mode_channel;  // 飞行模式通道

    AP_Float k_turn;
    AP_Float torque_max;
    AP_Float wheel_radius;    
    AP_Float pwm_min;
    AP_Float pwm_max;
    AP_Float use_encoder;
    AP_Float encoder_ppr;
};

class AP_Fly_Wheel_Leg_SYS_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_SYS_Params(void);

    /* COXA的长度 */
    AP_Float LONG_LEG;

    /* FEMUR的长度 */
    AP_Float SHORT_LEG1;

    /* TIBIA的长度 */
    AP_Float SHORT_LEG2;

    /* 机身的X长度 */
    AP_Float FRAME_LEN;

    /* 机身的Y长度 */
    AP_Float FRAME_WIDTH;

    /* 左侧驱动舵机方向 (1 或 -1) */
    AP_Int8 SERVO_L_DIR;

    /* 右侧驱动舵机方向 (1 或 -1) */
    AP_Int8 SERVO_R_DIR;

    /* 左侧驱动舵机PWM偏移 (us) */
    AP_Int16 SERVO_L_OFS;

    /* 右侧驱动舵机PWM偏移 (us) */
    AP_Int16 SERVO_R_OFS;

    /* 两个舵机轴中心间距 (mm) */
    AP_Float BASE_DIST;

    /* 左侧主动连杆长度 (mm) */
    AP_Float ACT_LEN_L;

    /* 右侧主动连杆长度 (mm) */
    AP_Float ACT_LEN_R;

    /* 左侧从动连杆长度 (mm) */
    AP_Float PAS_LEN_L;

    /* 右侧从动连杆长度 (mm) */
    AP_Float PAS_LEN_R;

    /* 足端X方向偏移 (mm) */
    AP_Float FOOT_X_OFS;

    /* 左轮扭矩方向 (1 或 -1) */
    AP_Int8 TIRE_L_DIR;

    /* 右轮扭矩方向 (1 或 -1) */
    AP_Int8 TIRE_R_DIR;

};

class AP_Fly_Wheel_Leg_CTRL_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_CTRL_Params(void);

    AP_Float K_lqr_0;
    AP_Float K_lqr_1;
    AP_Float K_lqr_2;
    AP_Float K_lqr_3;
};
