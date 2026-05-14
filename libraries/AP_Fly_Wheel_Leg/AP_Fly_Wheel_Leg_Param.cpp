#include "AP_Fly_Wheel_Leg_Param.h"

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_SYS_Params::var_info[] = {
    // @Description: 左侧驱动舵机方向 (1 或 -1)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("S_DIR", 1, AP_Fly_Wheel_Leg_SYS_Params, SERVO_L_DIR, 1),
    // @Description: 右侧驱动舵机方向 (1 或 -1)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("S_R_DIR", 2, AP_Fly_Wheel_Leg_SYS_Params, SERVO_R_DIR, 1),
    // @Description: 左侧驱动舵机PWM偏移 (us)
    // @Units: us
    AP_GROUPINFO("S_L_OFS", 3, AP_Fly_Wheel_Leg_SYS_Params, SERVO_L_OFS, 0),
    // @Description: 右侧驱动舵机PWM偏移 (us)
    // @Units: us
    AP_GROUPINFO("S_R_OFS", 4, AP_Fly_Wheel_Leg_SYS_Params, SERVO_R_OFS, 0),
    // @Description: 左轮速度方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_L_DIR", 5, AP_Fly_Wheel_Leg_SYS_Params, TIRE_L_DIR, 1),
    // @Description: 右轮速度方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_R_DIR", 6, AP_Fly_Wheel_Leg_SYS_Params, TIRE_R_DIR, -1),
    AP_GROUPEND

};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CTRL_Params::var_info[] = {

    AP_SUBGROUPINFO(pitch_rate_pid, "RAT_", 25, AP_Fly_Wheel_Leg_CTRL_Params, AC_PID),
    AP_SUBGROUPINFO(speed_pid, "SPD_", 26, AP_Fly_Wheel_Leg_CTRL_Params, AC_PID),

    // @Description: 俯仰角度环比例增益，输出目标俯仰角速度
    AP_GROUPINFO("PIT_P", 21, AP_Fly_Wheel_Leg_CTRL_Params, pitch_p, 1.0f),
    // @Description: 遥控通道映射到 pitch_target 的最大目标俯仰角
    // @Range: 1 30
    // @Units: deg
    AP_GROUPINFO("PIT_LIM", 23, AP_Fly_Wheel_Leg_CTRL_Params, pitch_limit_deg, 10.0f),
    // @Description: 遥控通道映射到 wheel_speed_target 的最大目标轮速
    // @Range: 0 100
    // @Units: rad/s
    AP_GROUPINFO("SPD_LIM", 24, AP_Fly_Wheel_Leg_CTRL_Params, speed_limit, 30.0f),
    AP_GROUPINFO("TUN_LIM", 22, AP_Fly_Wheel_Leg_CTRL_Params, turn_speed_limit, 10.0f),

    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CHANNEL_Params::var_info[] = {
    // @Description: 轮部紧急上锁通道号；设为-1时禁用。通道低位(<=1300us)停轮并复位控制器，中位/高位允许自平衡输出
    AP_GROUPINFO("LOCK_CH", 1, AP_Fly_Wheel_Leg_CHANNEL_Params, emergency_lock_channel, -1),
    // 索引 2-8 原为腿高/油门/偏航/速度/转向相关参数；极简模式下不再复用。
    // @Description: 最小PWM输出值 (μs)
    // @Range: 900 1100
    // @Units: us
    AP_GROUPINFO("PWM_MIN", 9, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_min, 1000.0f),
    // @Description: 最大PWM输出值 (μs)
    // @Range: 1900 2100
    // @Units: us
    AP_GROUPINFO("PWM_MAX", 10, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_max, 2000.0f),
    // @Description: pitch_target 遥控输入通道号；设为-1时使用速度环生成 pitch_target
    AP_GROUPINFO("PIT_CH", 11, AP_Fly_Wheel_Leg_CHANNEL_Params, pitch_target_channel, -1),
    AP_GROUPINFO("SPD_CH", 12, AP_Fly_Wheel_Leg_CHANNEL_Params, speed_target_channel, -1),
    AP_GROUPINFO("HEG_CH", 13, AP_Fly_Wheel_Leg_CHANNEL_Params, height_channel, -1),
    AP_GROUPINFO("TUN_CH", 14, AP_Fly_Wheel_Leg_CHANNEL_Params, turn_channel, -1),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_Damiao_Params::var_info[] = {
    // 索引 1 原为 EN；轮部现在固定使用达妙 CAN 速度协议驱动，为避免与既有 eeprom 存储冲突，该索引不再复用。
    // @Description: 左轮达妙电机 CAN ID
    // @Range: 1 127
    AP_GROUPINFO("L_ID", 2, AP_Fly_Wheel_Leg_Damiao_Params, left_id, 1),
    // @Description: 右轮达妙电机 CAN ID
    // @Range: 1 127
    AP_GROUPINFO("R_ID", 3, AP_Fly_Wheel_Leg_Damiao_Params, right_id, 2),
    // @Description: 速度协议命令速度绝对值上限
    // @Units: rad/s
    AP_GROUPINFO("VEL_MX", 4, AP_Fly_Wheel_Leg_Damiao_Params, vel_max, 30.0f),
    // @Description: 达妙反馈超时时间
    // @Units: ms
    AP_GROUPINFO("FB_TO", 5, AP_Fly_Wheel_Leg_Damiao_Params, feedback_timeout_ms, 100),
    AP_GROUPEND
};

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
