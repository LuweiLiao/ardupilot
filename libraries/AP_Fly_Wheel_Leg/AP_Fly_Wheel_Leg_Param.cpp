#include "AP_Fly_Wheel_Leg_Param.h"
// 参数组定义
const AP_Param::GroupInfo AP_Fly_Wheel_Leg_Params::var_info[] = {
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_SYS_Params::var_info[] = {
    AP_GROUPINFO("LONG", 1, AP_Fly_Wheel_Leg_SYS_Params, LONG_LEG, 0),
    AP_GROUPINFO("SHORT1", 2, AP_Fly_Wheel_Leg_SYS_Params, SHORT_LEG1, 0),
    AP_GROUPINFO("SHORT2", 3, AP_Fly_Wheel_Leg_SYS_Params, SHORT_LEG2, 0),
    AP_GROUPINFO("FLEN", 4, AP_Fly_Wheel_Leg_SYS_Params, FRAME_LEN, 0),
    AP_GROUPINFO("FWID", 5, AP_Fly_Wheel_Leg_SYS_Params, FRAME_WIDTH, 0),
    // @Description: 左侧驱动舵机方向 (1 或 -1)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("S_L_DIR", 6, AP_Fly_Wheel_Leg_SYS_Params, SERVO_L_DIR, 1),
    // @Description: 右侧驱动舵机方向 (1 或 -1)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("S_R_DIR", 7, AP_Fly_Wheel_Leg_SYS_Params, SERVO_R_DIR, 1),
    // @Description: 左侧驱动舵机PWM偏移 (us)
    // @Units: us
    AP_GROUPINFO("S_L_OFS", 8, AP_Fly_Wheel_Leg_SYS_Params, SERVO_L_OFS, 0),
    // @Description: 右侧驱动舵机PWM偏移 (us)
    // @Units: us
    AP_GROUPINFO("S_R_OFS", 9, AP_Fly_Wheel_Leg_SYS_Params, SERVO_R_OFS, 0),
    // @Description: 两个舵机轴中心间距 (mm)
    // @Range: 10 400
    // @Units: mm
    AP_GROUPINFO("BASE_D", 10, AP_Fly_Wheel_Leg_SYS_Params, BASE_DIST, 60.8f),
    // @Description: 左侧主动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("ACT_L", 11, AP_Fly_Wheel_Leg_SYS_Params, ACT_LEN_L, 120.0f),
    // @Description: 右侧主动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("ACT_R", 12, AP_Fly_Wheel_Leg_SYS_Params, ACT_LEN_R, 120.0f),
    // @Description: 左侧从动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("PAS_L", 13, AP_Fly_Wheel_Leg_SYS_Params, PAS_LEN_L, 180.0f),
    // @Description: 右侧从动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("PAS_R", 14, AP_Fly_Wheel_Leg_SYS_Params, PAS_LEN_R, 180.0f),
    // @Description: 轮轴中心X方向偏移 (mm)，正值向前
    // @Range: -150 150
    // @Units: mm
    AP_GROUPINFO("FOOT_X", 15, AP_Fly_Wheel_Leg_SYS_Params, FOOT_X_OFS, 0.0f),
    // @Description: 左轮扭矩方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_L_DIR", 16, AP_Fly_Wheel_Leg_SYS_Params, TIRE_L_DIR, 1),
    // @Description: 右轮扭矩方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_R_DIR", 17, AP_Fly_Wheel_Leg_SYS_Params, TIRE_R_DIR, -1),
    AP_GROUPEND

};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CTRL_Params::var_info[] = {
    // @Description: LQR 控制器的俯仰角误差增益
    // @Range: -10000 -1000
    AP_GROUPINFO("LQR_K0", 1, AP_Fly_Wheel_Leg_CTRL_Params, K_lqr_0, -8000.6570f),
    // @Description: LQR 控制器的俯仰角速率增益
    // @Range: -100 -10
    AP_GROUPINFO("LQR_K1", 2, AP_Fly_Wheel_Leg_CTRL_Params, K_lqr_1, -60.3917f),
    // @Description: LQR 控制器的轮子位置增益
    // @Range: -200 -10
    AP_GROUPINFO("LQR_K2", 3, AP_Fly_Wheel_Leg_CTRL_Params, K_lqr_2, -100.0f),
    // @Description: LQR 控制器的轮子速度增益
    // @Range: -50 -5
    AP_GROUPINFO("LQR_K3", 4, AP_Fly_Wheel_Leg_CTRL_Params, K_lqr_3, -20.3838f),

    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CHANNEL_Params::var_info[] = {
    AP_GROUPINFO("THR", 1, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_channel, -1),
    // @Description: 基准腿长(mm)，对应机体到轮轴中心的距离
    // @Units: mm
    AP_GROUPINFO("HGH", 2, AP_Fly_Wheel_Leg_CHANNEL_Params, body_height, 97.8f),
    // @Description: 静态横滚偏置(mm)，正值会让右腿更长、左腿更短
    // @Units: mm
    AP_GROUPINFO("LIFT", 3, AP_Fly_Wheel_Leg_CHANNEL_Params, left_lift, 0.0f),

    AP_GROUPINFO("ROL", 4, AP_Fly_Wheel_Leg_CHANNEL_Params, roll_channel, -1),
    AP_GROUPINFO("PIT", 5, AP_Fly_Wheel_Leg_CHANNEL_Params, pitch_channel, -1),
    AP_GROUPINFO("YAW", 6, AP_Fly_Wheel_Leg_CHANNEL_Params, yaw_channel, -1),

    AP_GROUPINFO("THR_XMX", 9, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_x_max, 100),
    AP_GROUPINFO("THR_YMX", 10, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_y_max, 100),

    AP_GROUPINFO("MODE", 11, AP_Fly_Wheel_Leg_CHANNEL_Params, mode_channel, -1),
    AP_GROUPINFO("FLY", 12, AP_Fly_Wheel_Leg_CHANNEL_Params, fly_mode_channel, -1),
    AP_GROUPINFO("WAK", 13, AP_Fly_Wheel_Leg_CHANNEL_Params, walk_mode_channel, -1),

    AP_GROUPINFO("RLL_MX", 15, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_roll_max, 40),
    // @Description: 油门通道对腿长的最大动态调节范围(mm)
    // @Units: mm
    AP_GROUPINFO("PIT_MX", 16, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_pitch_max, 25),
    // @Description: 偏航通道对横滚偏置的最大动态调节范围(mm)
    // @Units: mm
    AP_GROUPINFO("YAW_MX", 17, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_yaw_max, 12),

    // @Description: 转向控制的比例增益
    // @Range: 0 100
    AP_GROUPINFO("TURN_K", 18, AP_Fly_Wheel_Leg_CHANNEL_Params, k_turn, 50.0f),
    // @Description: 最大输出扭矩限制 (Nm)
    // @Range: 1 20
    // @Units: Nm
    AP_GROUPINFO("T_MAX", 19, AP_Fly_Wheel_Leg_CHANNEL_Params, torque_max, 10.0f),
    // @Description: 轮子半径 (米)
    // @Range: 0.01 0.2
    // @Units: m
    AP_GROUPINFO("W_RAD", 20, AP_Fly_Wheel_Leg_CHANNEL_Params, wheel_radius, 0.0625f),
    // @Description: 最小PWM输出值 (μs)
    // @Range: 900 1100
    // @Units: us
    AP_GROUPINFO("PWM_MIN", 21, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_min, 1000.0f),
    // @Description: 最大PWM输出值 (μs)
    // @Range: 1900 2100
    // @Units: us
    AP_GROUPINFO("PWM_MAX", 22, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_max, 2000.0f),
    // @Description: 是否使用轮子编码器反馈 (0=禁用, 1=启用)
    // @Values: 0:Disabled 1:Enabled
    AP_GROUPINFO("ENC_EN", 23, AP_Fly_Wheel_Leg_CHANNEL_Params, use_encoder, 1),
    // @Description: 编码器每转脉冲数 (M3508霍尔编码器: 56, 通用增量编码器: 根据规格)
    // @Range: 1 20000
    AP_GROUPINFO("ENC_PPR", 24, AP_Fly_Wheel_Leg_CHANNEL_Params, encoder_ppr, 56),
    AP_GROUPEND
};

AP_Fly_Wheel_Leg_Params::AP_Fly_Wheel_Leg_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_CHANNEL_Params::AP_Fly_Wheel_Leg_CHANNEL_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_SYS_Params::AP_Fly_Wheel_Leg_SYS_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_CTRL_Params::AP_Fly_Wheel_Leg_CTRL_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}
