#include "AP_Fly_Wheel_Leg_Param.h"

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
    // @Description: 目标轮速一阶低通滤波截止频率，0=关闭滤波直接跟随
    // @Units: Hz
    // @Range: 0 5
    AP_GROUPINFO("SPD_HZ", 12, AP_Fly_Wheel_Leg_CTRL_Params, speed_target_filt_hz, 1.0f),
    // @Description: 触地高度阈值。测距滤后高度 < 该值 && 冲击命中 → 触发触地 disarm；
    //               旋翼 disarm 后（_motors.armed()==false）轮子才启动转动，保证"先停旋翼后启轮子"。
    //               因此该值同时决定"触地 disarm 高度"和"轮子开转高度"。
    // @Units: cm
    // 参数名必须 <= 8 字符（加前缀 FWL_CTL_ 共 16 字符上限），否则启动时 AP_Param 会 FATAL
    AP_GROUPINFO("FL_RF_CM", 11, AP_Fly_Wheel_Leg_CTRL_Params, flight_balance_rf_cm, 20.0f),
    // @Description: 离地检测使能。置0后关闭“接近失重 + 姿态环积分接近饱和 + 轮速命令较大”的离地停轮与触地恢复逻辑
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("AIR_EN", 5, AP_Fly_Wheel_Leg_CTRL_Params, airborne_detect_enable, 1),
    // @Description: 判定接近失重的 Z 向加速度上限，单位 g
    // @Units: g
    AP_GROUPINFO("AIR_ZMAX", 6, AP_Fly_Wheel_Leg_CTRL_Params, airborne_z_g_max, 0.30f),
    // @Description: 判定落地冲击已出现的 Z 向加速度阈值，单位 g
    // @Units: g
    AP_GROUPINFO("AIR_TD_G", 7, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_z_g_trigger, 1.10f),
    // 索引 8/9/10 原为 AIR_OKMN / AIR_OKMX / AIR_OKMS（慢速触地确认路径），已随慢路径一并移除；
    // 为避免与既有 eeprom 存储冲突，这些索引不再复用。
    // @Description: 测距原始值送入的一阶低通截止频率，<=0 关闭滤波
    // @Units: Hz
    // @Range: 0 20
    // 参数名必须 <= 8 字符（加前缀 FWL_CTL_ 共 16 字符上限），否则启动时 AP_Param 会 FATAL
    AP_GROUPINFO("RF_LPF", 15, AP_Fly_Wheel_Leg_CTRL_Params, rf_lpf_hz, 5.0f),
    // @Description: 飞行档触地（_wheel_air_inhibit 清除）后，姿态/速度 PID 积分继续冻结的时间
    // @Units: ms
    // @Range: 0 10000
    AP_GROUPINFO("TD_I_MS", 14, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_integrator_hold_ms, 3000),
    // @Description: 目标轮速硬性斜率限幅，限制 wheel_speed_target 的最大变化率；0 表示关闭限幅
    // @Units: rad/s/s
    // @Range: 0 200
    AP_GROUPINFO("SPD_ACC", 16, AP_Fly_Wheel_Leg_CTRL_Params, speed_target_accel_max, 20.0f),
    // @Description: 触地快路径 B：地理系 Z 向比力向上冲击阈值，accel_ef.z < -该值且测距低时判为硬撞地面
    // @Units: m/s/s
    // @Range: 9.8 50
    AP_GROUPINFO("TD_AZ_M", 17, AP_Fly_Wheel_Leg_CTRL_Params, touchdown_az_up_ms2, 15.0f),
    // @Description: 离地锁存阈值（仅用于 _wheel_air_inhibit 判定）。应明显大于机器人站立时的下视测距值与 FL_RF_CM，
    //               避免地面起桨时由于推力/振动导致滤波高度抖动穿越 FL_RF_CM 造成 disarm 误触发。
    // @Units: cm
    // @Range: 20 200
    AP_GROUPINFO("AIR_CM", 18, AP_Fly_Wheel_Leg_CTRL_Params, airborne_latch_rf_cm, 60.0f),

    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CHANNEL_Params::var_info[] = {
    // @Description: 轮部三段模式通道号；低位=轮部全停并禁飞，中位=正常轮腿地面模式(可前进/后退/转向)并禁飞，高位=零速自平衡并允许进入四旋翼飞行；设为-1时默认使用中档逻辑
    AP_GROUPINFO("ARM_CH", 1, AP_Fly_Wheel_Leg_CHANNEL_Params, arm_channel, -1),
    // @Description: 腿部主动杆基准PWM控制对应的遥控通道号；设为-1时固定使用1500us中位
    AP_GROUPINFO("HGH_CH", 2, AP_Fly_Wheel_Leg_CHANNEL_Params, height_channel, -1),
    AP_GROUPINFO("THR", 3, AP_Fly_Wheel_Leg_CHANNEL_Params, throttle_channel, -1),
    AP_GROUPINFO("YAW", 4, AP_Fly_Wheel_Leg_CHANNEL_Params, yaw_channel, -1),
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
