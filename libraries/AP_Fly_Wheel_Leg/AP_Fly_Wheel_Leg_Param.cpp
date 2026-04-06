#include "AP_Fly_Wheel_Leg_Param.h"
// 参数组定义
const AP_Param::GroupInfo AP_Fly_Wheel_Leg_Params::var_info[] = {
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_SYS_Params::var_info[] = {
    // @Description: 左侧驱动舵机方向 (1 或 -1)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("S_L_DIR", 1, AP_Fly_Wheel_Leg_SYS_Params, SERVO_L_DIR, 1),
    // @Description: 右侧驱动舵机方向 (1 或 -1)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("S_R_DIR", 2, AP_Fly_Wheel_Leg_SYS_Params, SERVO_R_DIR, 1),
    // @Description: 左侧驱动舵机PWM偏移 (us)
    // @Units: us
    AP_GROUPINFO("S_L_OFS", 3, AP_Fly_Wheel_Leg_SYS_Params, SERVO_L_OFS, 0),
    // @Description: 右侧驱动舵机PWM偏移 (us)
    // @Units: us
    AP_GROUPINFO("S_R_OFS", 4, AP_Fly_Wheel_Leg_SYS_Params, SERVO_R_OFS, 0),
    // @Description: 两个舵机轴中心间距 (mm)
    // @Range: 10 400
    // @Units: mm
    AP_GROUPINFO("BASE_D", 5, AP_Fly_Wheel_Leg_SYS_Params, BASE_DIST, 60.8f),
    // @Description: 左侧主动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("ACT_L", 6, AP_Fly_Wheel_Leg_SYS_Params, ACT_LEN_L, 120.0f),
    // @Description: 右侧主动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("ACT_R", 7, AP_Fly_Wheel_Leg_SYS_Params, ACT_LEN_R, 120.0f),
    // @Description: 左侧从动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("PAS_L", 8, AP_Fly_Wheel_Leg_SYS_Params, PAS_LEN_L, 180.0f),
    // @Description: 右侧从动连杆长度 (mm)
    // @Range: 1 300
    // @Units: mm
    AP_GROUPINFO("PAS_R", 9, AP_Fly_Wheel_Leg_SYS_Params, PAS_LEN_R, 180.0f),
    // @Description: 轮轴中心X方向偏移 (mm)，正值向前
    // @Range: -150 150
    // @Units: mm
    AP_GROUPINFO("FOOT_X", 10, AP_Fly_Wheel_Leg_SYS_Params, FOOT_X_OFS, 0.0f),
    // @Description: 左轮扭矩方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_L_DIR", 11, AP_Fly_Wheel_Leg_SYS_Params, TIRE_L_DIR, 1),
    // @Description: 右轮扭矩方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_R_DIR", 12, AP_Fly_Wheel_Leg_SYS_Params, TIRE_R_DIR, -1),
    AP_GROUPEND

};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CTRL_Params::var_info[] = {
    // @Description: 内环姿态 PID 的俯仰角比例增益
    // @Range: 0 100
    AP_GROUPINFO("PD_P", 1, AP_Fly_Wheel_Leg_CTRL_Params, pitch_kp, 4.0f),
    // @Description: 内环姿态 PID 的俯仰角积分增益
    // @Range: 0 50
    AP_GROUPINFO("PD_I", 2, AP_Fly_Wheel_Leg_CTRL_Params, pitch_ki, 0.0f),
    // @Description: 内环姿态 PID 的俯仰角速度微分增益
    // @Range: 0 20
    AP_GROUPINFO("PD_D", 3, AP_Fly_Wheel_Leg_CTRL_Params, pitch_kd, 0.8f),
    // @Description: 外环速度 PID 的比例增益
    // @Range: 0 20
    AP_GROUPINFO("SPD_P", 4, AP_Fly_Wheel_Leg_CTRL_Params, speed_kp, 0.5f),
    // @Description: 外环速度 PID 的积分增益
    // @Range: 0 20
    AP_GROUPINFO("SPD_I", 5, AP_Fly_Wheel_Leg_CTRL_Params, speed_ki, 0.0f),
    // @Description: 外环速度 PID 的微分增益
    // @Range: 0 20
    AP_GROUPINFO("SPD_D", 6, AP_Fly_Wheel_Leg_CTRL_Params, speed_kd, 0.0f),
    // @Description: 外环速度环输出的最大俯仰目标角
    // @Range: 1 30
    // @Units: deg
    AP_GROUPINFO("ANG_LIM", 7, AP_Fly_Wheel_Leg_CTRL_Params, pitch_limit_deg, 10.0f),

    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CHANNEL_Params::var_info[] = {
    AP_GROUPINFO("THR", 1, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_channel, -1),
    // @Description: 基准机体高度(mm)，定义为轮轴中心相对机体参考原点的z轴投影绝对值
    // @Units: mm
    AP_GROUPINFO("HGH", 2, AP_Fly_Wheel_Leg_CHANNEL_Params, body_height, 80.0f),
    // @Description: 静态横滚高度偏置(mm)，正值会让右侧更高、左侧更低
    // @Units: mm
    AP_GROUPINFO("LIFT", 3, AP_Fly_Wheel_Leg_CHANNEL_Params, left_lift, 0.0f),
    AP_GROUPINFO("PIT", 4, AP_Fly_Wheel_Leg_CHANNEL_Params, pitch_channel, -1),
    AP_GROUPINFO("YAW", 5, AP_Fly_Wheel_Leg_CHANNEL_Params, yaw_channel, -1),
    AP_GROUPINFO("MODE", 6, AP_Fly_Wheel_Leg_CHANNEL_Params, mode_channel, -1),
    // @Description: 油门通道对机体高度的最大动态调节范围(mm)
    // @Units: mm
    AP_GROUPINFO("PIT_MX", 7, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_pitch_max, 25),
    // @Description: 俯仰通道对应的最大目标轮速
    // @Units: rad/s
    AP_GROUPINFO("SPD_MX", 8, AP_Fly_Wheel_Leg_CHANNEL_Params, speed_max, 4.0f),
    // @Description: 偏航通道对横滚高度偏置的最大动态调节范围(mm)
    // @Units: mm
    AP_GROUPINFO("YAW_MX", 9, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_yaw_max, 12),
    // @Description: 转向控制的比例增益
    // @Range: 0 100
    AP_GROUPINFO("TURN_K", 10, AP_Fly_Wheel_Leg_CHANNEL_Params, k_turn, 10.0f),
    // @Description: 偏航通道对应的最大目标偏航角速度
    // @Units: rad/s
    AP_GROUPINFO("YAWR_MX", 16, AP_Fly_Wheel_Leg_CHANNEL_Params, yaw_rate_max, 1.5f),
    // @Description: 最大输出扭矩限制 (Nm)
    // @Range: 1 20
    // @Units: Nm
    AP_GROUPINFO("T_MAX", 11, AP_Fly_Wheel_Leg_CHANNEL_Params, torque_max, 10.0f),
    // @Description: 轮子半径 (米)
    // @Range: 0.01 0.2
    // @Units: m
    AP_GROUPINFO("W_RAD", 12, AP_Fly_Wheel_Leg_CHANNEL_Params, wheel_radius, 0.0625f),
    // @Description: 最小PWM输出值 (μs)
    // @Range: 900 1100
    // @Units: us
    AP_GROUPINFO("PWM_MIN", 13, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_min, 1000.0f),
    // @Description: 最大PWM输出值 (μs)
    // @Range: 1900 2100
    // @Units: us
    AP_GROUPINFO("PWM_MAX", 14, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_max, 2000.0f),
    // @Description: 是否使用轮子编码器反馈 (0=禁用, 1=启用)
    // @Values: 0:Disabled 1:Enabled
    AP_GROUPINFO("ENC_EN", 15, AP_Fly_Wheel_Leg_CHANNEL_Params, use_encoder, 1),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_Damiao_Params::var_info[] = {
    // @Description: 是否启用达妙 MIT CAN 轮电机驱动
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("EN", 1, AP_Fly_Wheel_Leg_Damiao_Params, enable, 0),
    // @Description: 左轮达妙电机 CAN ID
    // @Range: 1 127
    AP_GROUPINFO("L_ID", 2, AP_Fly_Wheel_Leg_Damiao_Params, left_id, 1),
    // @Description: 右轮达妙电机 CAN ID
    // @Range: 1 127
    AP_GROUPINFO("R_ID", 3, AP_Fly_Wheel_Leg_Damiao_Params, right_id, 2),
    // @Description: MIT 协议位置量程绝对值
    // @Units: rad
    AP_GROUPINFO("POS_MX", 4, AP_Fly_Wheel_Leg_Damiao_Params, pos_max, 12.5f),
    // @Description: MIT 协议速度量程绝对值
    // @Units: rad/s
    AP_GROUPINFO("VEL_MX", 5, AP_Fly_Wheel_Leg_Damiao_Params, vel_max, 30.0f),
    // @Description: MIT 协议 Kp 量程上限
    AP_GROUPINFO("KP_MX", 6, AP_Fly_Wheel_Leg_Damiao_Params, kp_max, 500.0f),
    // @Description: MIT 协议 Kd 量程上限
    AP_GROUPINFO("KD_MX", 7, AP_Fly_Wheel_Leg_Damiao_Params, kd_max, 5.0f),
    // @Description: MIT 协议扭矩量程绝对值
    // @Units: Nm
    AP_GROUPINFO("T_MX", 8, AP_Fly_Wheel_Leg_Damiao_Params, torque_max, 18.0f),
    // @Description: 发送 MIT 命令时使用的固定 Kp
    AP_GROUPINFO("CMD_KP", 9, AP_Fly_Wheel_Leg_Damiao_Params, cmd_kp, 0.0f),
    // @Description: 发送 MIT 命令时使用的固定 Kd
    AP_GROUPINFO("CMD_KD", 10, AP_Fly_Wheel_Leg_Damiao_Params, cmd_kd, 0.3f),
    // @Description: 电机输出轴到轮子的减速比；轮速反馈会除以该值
    AP_GROUPINFO("GEAR", 11, AP_Fly_Wheel_Leg_Damiao_Params, gear_ratio, 1.0f),
    // @Description: 达妙反馈超时时间
    // @Units: ms
    AP_GROUPINFO("FB_TO", 12, AP_Fly_Wheel_Leg_Damiao_Params, feedback_timeout_ms, 100),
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

AP_Fly_Wheel_Leg_Damiao_Params::AP_Fly_Wheel_Leg_Damiao_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_CTRL_Params::AP_Fly_Wheel_Leg_CTRL_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}
