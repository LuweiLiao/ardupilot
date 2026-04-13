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
    // @Description: 左轮扭矩方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_L_DIR", 5, AP_Fly_Wheel_Leg_SYS_Params, TIRE_L_DIR, 1),
    // @Description: 右轮扭矩方向 (1=正常, -1=反向)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("T_R_DIR", 6, AP_Fly_Wheel_Leg_SYS_Params, TIRE_R_DIR, -1),
    // @Description: 飞行模式下腿部固定收拢姿态对应的主动杆PWM
    // @Units: us
    AP_GROUPINFO("FLY_PWM", 7, AP_Fly_Wheel_Leg_SYS_Params, FLY_PWM, 1700),
    // @Description: 降落准备模式下腿部固定姿态对应的主动杆PWM
    // @Units: us
    AP_GROUPINFO("FLY_LND", 8, AP_Fly_Wheel_Leg_SYS_Params, FLY_LAND_PWM, 1550),
    AP_GROUPEND

};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CTRL_Params::var_info[] = {
    AP_SUBGROUPINFO(speed_pid, "SPD_", 1, AP_Fly_Wheel_Leg_CTRL_Params, AC_PID),
    AP_SUBGROUPINFO(pitch_pid, "PIT_", 2, AP_Fly_Wheel_Leg_CTRL_Params, AC_PID),
    // @Description: 外环速度环输出的最大俯仰目标角
    // @Range: 1 30
    // @Units: deg
    AP_GROUPINFO("ANG_LIM", 3, AP_Fly_Wheel_Leg_CTRL_Params, pitch_limit_deg, 10.0f),
    AP_GROUPINFO("DS", 4, AP_Fly_Wheel_Leg_CTRL_Params, pitch_kd_rate, 0.0f),
    // @Description: 离地检测使能。置0后关闭“接近失重+速度环积分饱和”的离地停轮与触地恢复逻辑
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("AIR_EN", 5, AP_Fly_Wheel_Leg_CTRL_Params, airborne_detect_enable, 1),
    // @Description: 判定接近失重的 Z 向加速度上限，单位 g
    // @Units: g
    AP_GROUPINFO("AIR_ZMAX", 6, AP_Fly_Wheel_Leg_CTRL_Params, airborne_z_g_max, 0.30f),
    // @Description: 判定落地冲击已出现的 Z 向加速度阈值，单位 g
    // @Units: g
    AP_GROUPINFO("AIR_TD_G", 7, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_z_g_trigger, 1.10f),
    // @Description: 落地后恢复平衡时 Z 向稳定区间下界，单位 g
    // @Units: g
    AP_GROUPINFO("AIR_OKMN", 8, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_z_g_min, 0.80f),
    // @Description: 落地后恢复平衡时 Z 向稳定区间上界，单位 g
    // @Units: g
    AP_GROUPINFO("AIR_OKMX", 9, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_z_g_max, 1.20f),
    // @Description: 检测到落地冲击后，Z 向回稳到约 1g 所需持续时间
    // @Units: ms
    AP_GROUPINFO("AIR_OKMS", 10, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_stable_ms, 50.0f),

    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CHANNEL_Params::var_info[] = {
    // @Description: 自平衡解锁开关对应的遥控通道号；高位解锁、低位上锁；设为-1时始终允许自平衡
    AP_GROUPINFO("ARM_CH", 1, AP_Fly_Wheel_Leg_CHANNEL_Params, arm_channel, -1),
    // @Description: 腿部主动杆基准PWM控制对应的遥控通道号；设为-1时固定使用1500us中位
    AP_GROUPINFO("HGH_CH", 2, AP_Fly_Wheel_Leg_CHANNEL_Params, height_channel, -1),
    AP_GROUPINFO("THR", 3, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_channel, -1),
    AP_GROUPINFO("YAW", 4, AP_Fly_Wheel_Leg_CHANNEL_Params, yaw_channel, -1),
    // @Description: 地面/飞行主模式切换通道；高位进入飞行模式，低位保持地面模式
    AP_GROUPINFO("MODE_CH", 11, AP_Fly_Wheel_Leg_CHANNEL_Params, mode_channel, -1),
    // @Description: 飞行子模式选择通道；高位为降落准备姿态，低位为飞行收拢姿态
    AP_GROUPINFO("FLY_CH", 12, AP_Fly_Wheel_Leg_CHANNEL_Params, fly_mode_channel, -1),
    // @Description: SITL下油门通道对主动杆基准PWM的最大动态调节范围
    // @Units: us
    AP_GROUPINFO("PIT_MX", 5, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_pitch_max, 25),
    // @Description: 俯仰通道对应的最大目标轮速
    // @Units: rad/s
    AP_GROUPINFO("SPD_MX", 6, AP_Fly_Wheel_Leg_CHANNEL_Params, speed_max, 4.0f),
    // @Description: 偏航通道对应的最大开环转向指令幅值
    // @Units: rad/s
    AP_GROUPINFO("TURN_MX", 8, AP_Fly_Wheel_Leg_CHANNEL_Params, turn_command_max, 3.0f),
    // @Description: 最小PWM输出值 (μs)
    // @Range: 900 1100
    // @Units: us
    AP_GROUPINFO("PWM_MIN", 9, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_min, 1000.0f),
    // @Description: 最大PWM输出值 (μs)
    // @Range: 1900 2100
    // @Units: us
    AP_GROUPINFO("PWM_MAX", 10, AP_Fly_Wheel_Leg_CHANNEL_Params, pwm_max, 2000.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_Damiao_Params::var_info[] = {
    // @Description: 是否启用达妙轮电机 CAN 速度协议驱动
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("EN", 1, AP_Fly_Wheel_Leg_Damiao_Params, enable, 0),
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
