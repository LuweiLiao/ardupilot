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
    // 索引 7~9 原为 ACT_LEN/PAS_LEN/SRV_HALF；高度链路已改为直接 PWM，不再使用五连杆几何参数。
    // @Description: 轮子直径
    // @Units: mm
    // @Range: 0 1000
    AP_GROUPINFO("WHL_DIA", 10, AP_Fly_Wheel_Leg_SYS_Params, WHEEL_DIAMETER, 125.0f),
    // 索引 11 原为 RNG_OFS；Z 高度闭环已移除，不再使用激光高度偏移。
    // @Description: 左后主动杆PWM独立偏移
    // @Units: us
    AP_GROUPINFO("LB_OFS", 12, AP_Fly_Wheel_Leg_SYS_Params, SERVO_LB_OFS, 0),
    // @Description: 左前主动杆PWM独立偏移
    // @Units: us
    AP_GROUPINFO("LF_OFS", 13, AP_Fly_Wheel_Leg_SYS_Params, SERVO_LF_OFS, 0),
    // @Description: 右后主动杆PWM独立偏移
    // @Units: us
    AP_GROUPINFO("RB_OFS", 14, AP_Fly_Wheel_Leg_SYS_Params, SERVO_RB_OFS, 0),
    // @Description: 右前主动杆PWM独立偏移
    // @Units: us
    AP_GROUPINFO("RF_OFS", 15, AP_Fly_Wheel_Leg_SYS_Params, SERVO_RF_OFS, 0),
    AP_GROUPEND

};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_BAL_Params::var_info[] = {
    AP_SUBGROUPINFO(pitch_rate_pid, "RAT_", 1, AP_Fly_Wheel_Leg_BAL_Params, AC_PID),
    AP_SUBGROUPINFO(speed_pid, "SPD_", 2, AP_Fly_Wheel_Leg_BAL_Params, AC_PID),

    // @Description: 俯仰角度环比例增益，输出目标俯仰角速度
    AP_GROUPINFO("PIT_P", 3, AP_Fly_Wheel_Leg_BAL_Params, pitch_p, 1.0f),
    // @Description: 遥控通道映射到 pitch_target 的最大目标俯仰角
    // @Range: 1 30
    // @Units: deg
    AP_GROUPINFO("PIT_LIM", 4, AP_Fly_Wheel_Leg_BAL_Params, pitch_limit_deg, 10.0f),
    // @Description: 遥控通道映射到 wheel_speed_target 的最大目标轮速
    // @Range: 0 100
    // @Units: rad/s
    AP_GROUPINFO("SPD_LIM", 5, AP_Fly_Wheel_Leg_BAL_Params, speed_limit, 30.0f),
    // @Description: 遥控速度请求到实际轮速目标的斜率限制，避免换向时轮部和旋翼目标同时阶跃
    // @Range: 0.1 100
    // @Units: rad/s/s
    AP_GROUPINFO("SPD_SLEW", 6, AP_Fly_Wheel_Leg_BAL_Params, speed_slew_rate, 8.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_ASSIST_PITCH_Params::var_info[] = {
    AP_SUBGROUPINFO(pitch_rate_pid, "RAT_", 1, AP_Fly_Wheel_Leg_ASSIST_PITCH_Params, AC_PID),

    // @Description: Ground 旋翼辅助 pitch-only 下的轮腿俯仰角度环比例增益，输出目标俯仰角速度
    AP_GROUPINFO("PIT_P", 2, AP_Fly_Wheel_Leg_ASSIST_PITCH_Params, pitch_p, 1.0f),
    // @Description: Ground 旋翼辅助 pitch-only 下遥控通道映射到 pitch_target 的最大目标俯仰角
    // @Range: 1 30
    // @Units: deg
    AP_GROUPINFO("PIT_LIM", 3, AP_Fly_Wheel_Leg_ASSIST_PITCH_Params, pitch_limit_deg, 10.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_XPOS_POS_Params::var_info[] = {
    // @Description: 前进方向位置误差到目标速度的比例增益
    // @Units: 1/s
    AP_GROUPINFO("P", 1, AP_Fly_Wheel_Leg_XPOS_POS_Params, pos_p, 0.0f),
    // @Description: 前进方向位置误差到目标速度修正量的积分增益；0=关闭积分
    // @Units: 1/s/s
    AP_GROUPINFO("I", 2, AP_Fly_Wheel_Leg_XPOS_POS_Params, pos_i, 0.0f),
    // @Description: 前进方向位置误差变化率到目标速度修正量的微分增益；0=关闭微分
    // @Range: 0 10
    AP_GROUPINFO("D", 3, AP_Fly_Wheel_Leg_XPOS_POS_Params, pos_d, 0.0f),
    // @Description: 前后杆满量程对应的前进方向位置目标移动速度
    // @Units: m/s
    AP_GROUPINFO("SPD", 4, AP_Fly_Wheel_Leg_XPOS_POS_Params, speed_max, 0.5f),
    // 索引 5 原为 DEC；停车减速约束已移除，索引不再复用。
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_XPOS_Params::var_info[] = {
    // @Description: Ground 旋翼辅助 pitch-only 下前进方向位置闭环开关
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("EN", 1, AP_Fly_Wheel_Leg_XPOS_Params, enable, 0),

    // @Group: POS_
    // @Path: AP_Fly_Wheel_Leg_Param.cpp
    AP_SUBGROUPINFO(position, "POS_", 2, AP_Fly_Wheel_Leg_XPOS_Params, AP_Fly_Wheel_Leg_XPOS_POS_Params),

    // @Group: VEL_
    // @Path: ../AC_PID/AC_PID.cpp
    AP_SUBGROUPINFO(velocity_pid, "VEL_", 3, AP_Fly_Wheel_Leg_XPOS_Params, AC_PID),

    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_LEG_Params::var_info[] = {
    AP_SUBGROUPINFO(leg_pid, "PIT_", 1, AP_Fly_Wheel_Leg_LEG_Params, AC_PID),

    // @Description: 混控开启时腿部平衡 PWM 修正量绝对值上限
    // @Units: us
    AP_GROUPINFO("PWM", 2, AP_Fly_Wheel_Leg_LEG_Params, balance_pwm_max, 200.0f),
    // @Description: 混控开启时腿部平衡幅度系数，轮部俯仰控制保持完整输出
    // @Range: 0 1
    AP_GROUPINFO("MIX", 3, AP_Fly_Wheel_Leg_LEG_Params, mix_ratio, 0.5f),
    // @Description: 混控开启时腿部平衡方向
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("DIR", 4, AP_Fly_Wheel_Leg_LEG_Params, balance_dir, 1),
    // @Description: 右腿抬高 PWM 偏移方向(Stop/Ground/Flight)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("RLFT_DIR", 5, AP_Fly_Wheel_Leg_LEG_Params, right_lift_dir, 1),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_ROLL_Params::var_info[] = {
    AP_SUBGROUPINFO(roll_pid, "P_", 1, AP_Fly_Wheel_Leg_ROLL_Params, AC_PID),

    // @Description: 遥控通道映射到 roll_target 的最大目标滚转角
    // @Range: 1 30
    // @Units: deg
    AP_GROUPINFO("LIM", 2, AP_Fly_Wheel_Leg_ROLL_Params, limit_deg, 10.0f),
    // @Description: 滚转腿控 PWM 修正量绝对值上限
    // @Units: us
    AP_GROUPINFO("PWM", 3, AP_Fly_Wheel_Leg_ROLL_Params, balance_pwm_max, 200.0f),
    // @Description: 滚转腿控方向
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("DIR", 4, AP_Fly_Wheel_Leg_ROLL_Params, balance_dir, 1),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_YAW_Params::var_info[] = {
    // @Description: 转向遥控通道满量程对应的目标航向角移动速度，也是轮部航向闭环输出限幅
    // @Units: deg/s
    AP_GROUPINFO("SPD_LIM", 1, AP_Fly_Wheel_Leg_YAW_Params, turn_speed_limit, 10.0f),
    // @Description: 轮部航向角误差到左右轮差速输出的比例增益
    // @Units: rad/s/rad
    AP_GROUPINFO("P", 2, AP_Fly_Wheel_Leg_YAW_Params, yaw_p, 1.0f),
    // @Description: 轮部航向角速度阻尼增益
    // @Units: s
    AP_GROUPINFO("D", 3, AP_Fly_Wheel_Leg_YAW_Params, yaw_d, 0.0f),
    // 索引 4 原为 LIM；当前使用 SPD_LIM 同时限制目标航向移动速度和差速输出。
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_ASSIST_Params::var_info[] = {
    // 索引 43 原为 THR_ASST；Ground 档现在默认启用旋翼辅助，不再需要独立开关。
    // 索引 1 原为 THR_MID；辅助油门现在跟随 Stabilize 油门曲线，不再需要独立中位油门。
    // @Description: Ground 档旋翼油门输入映射；按 Stabilize 油门曲线输入后允许的最大基础油门，0=无油门，1=满推力
    // @Range: 0 1
    AP_GROUPINFO("THR_MAX", 2, AP_Fly_Wheel_Leg_ASSIST_Params, max_stand_throttle, 0.35f),
    // @Description: Ground 旋翼辅助对轮腿 pitch 误差的比例，限制旋翼抢占轮部平衡控制权
    // @Range: 0 1
    AP_GROUPINFO("PIT_ERR", 3, AP_Fly_Wheel_Leg_ASSIST_Params, pitch_error_gain, 0.3f),
    // @Description: Ground 旋翼辅助的 pitch 角速度阻尼，抑制换向时的倾角过冲
    // @Range: 0 1
    // @Units: s
    AP_GROUPINFO("PIT_DMP", 4, AP_Fly_Wheel_Leg_ASSIST_Params, pitch_rate_d, 0.08f),
    // @Description: Ground 旋翼目标相对当前 pitch 的最大修正角，避免换向时旋翼姿态目标阶跃
    // @Range: 0 30
    // @Units: deg
    AP_GROUPINFO("PIT_LIM", 5, AP_Fly_Wheel_Leg_ASSIST_Params, pitch_limit_deg, 5.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_FLIGHT_Params::var_info[] = {
    // @Description: 飞行模式下允许轮部零速平衡输出的最大下视测距高度
    // @Units: cm
    AP_GROUPINFO("RF_CM", 1, AP_Fly_Wheel_Leg_FLIGHT_Params, flight_wheel_rf_cm, 20.0f),
    // @Description: 飞行档离地/触地检测开关
    AP_GROUPINFO("AIR_EN", 2, AP_Fly_Wheel_Leg_FLIGHT_Params, airborne_detect_enable, 1),
    // @Description: 离地锁存所需的最大 Z 向比力，低于该值视为接近失重
    AP_GROUPINFO("AIR_Z", 3, AP_Fly_Wheel_Leg_FLIGHT_Params, airborne_z_g_max, 0.30f),
    // @Description: 触地判定的 Z 向比力冲击阈值
    AP_GROUPINFO("TD_G", 4, AP_Fly_Wheel_Leg_FLIGHT_Params, touchdown_z_g_trigger, 1.10f),
    // @Description: 飞行档判定已离地的下视测距高度
    // @Units: cm
    AP_GROUPINFO("AIR_CM", 5, AP_Fly_Wheel_Leg_FLIGHT_Params, airborne_latch_rf_cm, 60.0f),
    // @Description: 飞行档及跳平台触地判定的向上加速度阈值
    // @Units: m/s/s
    AP_GROUPINFO("TD_AZ", 6, AP_Fly_Wheel_Leg_FLIGHT_Params, touchdown_az_up_ms2, 15.0f),
    // @Description: 触地后冻结轮部积分项的时间
    // @Units: ms
    AP_GROUPINFO("TDI_MS", 7, AP_Fly_Wheel_Leg_FLIGHT_Params, touchdown_integrator_hold_ms, 3000),
    // @Description: 从上锁切到解锁后冻结轮腿积分项的时间
    // @Units: ms
    AP_GROUPINFO("UNL_MS", 8, AP_Fly_Wheel_Leg_FLIGHT_Params, unlock_integrator_hold_ms, 3000),
    // @Description: 下视测距一阶低通滤波频率
    // @Units: Hz
    AP_GROUPINFO("RF_HZ", 9, AP_Fly_Wheel_Leg_FLIGHT_Params, rf_lpf_hz, 0.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_JUMP_Params::var_info[] = {
    // @Description: Ground 档原地起跳功能开关
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("EN", 1, AP_Fly_Wheel_Leg_JUMP_Params, enable, 0),
    // @Description: Ground 档原地起跳触发通道，高位边沿触发一次起跳，关闭拨杆后恢复跳跃前腿部 PWM
    AP_GROUPINFO("CH", 2, AP_Fly_Wheel_Leg_JUMP_Params, trigger_channel, -1),
    // @Description: 原地起跳预压腿部高度 PWM
    // @Units: us
    AP_GROUPINFO("PRE_PWM", 3, AP_Fly_Wheel_Leg_JUMP_Params, preload_pwm, 1450.0f),
    // @Description: 原地起跳伸腿高度 PWM
    // @Units: us
    AP_GROUPINFO("EXT_PWM", 4, AP_Fly_Wheel_Leg_JUMP_Params, extend_pwm, 1900.0f),
    // @Description: 原地起跳预压保持时间
    // @Units: ms
    // @Range: 0 3000
    AP_GROUPINFO("PRE_MS", 5, AP_Fly_Wheel_Leg_JUMP_Params, preload_ms, 120),
    // @Description: 原地起跳伸腿保持时间
    // @Units: ms
    // @Range: 0 3000
    AP_GROUPINFO("EXT_MS", 6, AP_Fly_Wheel_Leg_JUMP_Params, extend_ms, 600),
    // @Description: 关闭跳跃拨杆后恢复跳跃前腿部 PWM 的保持时间
    // @Units: ms
    // @Range: 0 3000
    AP_GROUPINFO("RET_MS", 7, AP_Fly_Wheel_Leg_JUMP_Params, return_ms, 250),
    // @Description: 原地起跳伸腿阶段旋翼辅助油门覆盖开关
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("THR_EN", 8, AP_Fly_Wheel_Leg_JUMP_Params, extend_throttle_enable, 0),
    // @Description: 原地起跳伸腿阶段的旋翼辅助最大油门；需要 THR_EN=1 才生效
    // @Range: 0 1
    AP_GROUPINFO("EXT_THR", 9, AP_Fly_Wheel_Leg_JUMP_Params, extend_throttle, 0.0f),
    // @Description: 从进入伸腿阶段开始的旋翼辅助油门覆盖持续时间；0=整个 Extend 阶段
    // @Units: ms
    // @Range: 0 3000
    AP_GROUPINFO("THR_MS", 10, AP_Fly_Wheel_Leg_JUMP_Params, extend_throttle_ms, 0),
    // @Description: 原地起跳伸腿结束后持续保持的腿部 PWM，关闭跳跃拨杆后退出保持
    // @Units: us
    AP_GROUPINFO("HLD_PWM", 11, AP_Fly_Wheel_Leg_JUMP_Params, hold_pwm, 1500.0f),
    // 索引 12 原为 HLD_MS，现由跳跃拨杆控制保持阶段退出，不再复用。
    // 索引 13 原为 TD_AZ；现在由抛物线轨迹末端统一结束跳跃，索引不再复用。
    // 索引 14/15 原为 APP_SPD/APP_MS；跳跃已取消助跑阶段，索引不再复用。
    // 索引 16~19 原为 TD_RF/TD_MS/TD_BAZ/TD_THR；测距反冲已删除，索引不再复用。
    // @Description: 最高点前受控水平轨迹的距离尺度；最高点后退出水平闭环并依靠惯性运动，最终落点不严格保证；正值沿起跳航向前进，负值向后
    // @Units: m
    // @Range: -10 10
    AP_GROUPINFO("DIST", 20, AP_Fly_Wheel_Leg_JUMP_Params, trajectory_distance_m, 1.0f),
    // @Description: 普通跳跃相对起跳点的抛物线最高高度；跳平台时为检测到台面前单调上升的最大相对高度
    // @Units: m
    // @Range: 0 5
    AP_GROUPINFO("HGT", 21, AP_Fly_Wheel_Leg_JUMP_Params, trajectory_height_m, 1.0f),
    // @Description: 达到下降油门触发速度后，旋翼油门平滑回落到起跳前 Ground 辅助油门的时间
    // @Units: ms
    // @Range: 50 5000
    AP_GROUPINFO("DN_MS", 22, AP_Fly_Wheel_Leg_JUMP_Params, throttle_ramp_down_ms, 500),
    // @Description: 跳跃轨迹使用的最大竖直加速度；数值越大，上升和下降越快
    // @Units: cm/s/s
    // @Range: 50 750
    AP_GROUPINFO("ACC_Z", 23, AP_Fly_Wheel_Leg_JUMP_Params, trajectory_accel_z_cmss, 500.0f),
    // @Description: 普通跳跃中开始减小旋翼油门的下降速度阈值；跳平台中为检测到台面后的最大下降速度
    // @Units: cm/s
    // @Range: 0 100
    AP_GROUPINFO("DN_VZ", 24, AP_Fly_Wheel_Leg_JUMP_Params, throttle_ramp_trigger_descent_speed_cms, 10.0f),
    // @Description: Ground 档跳平台独立触发通道；高位边沿触发，不改变 CH 对应的普通跳跃逻辑
    AP_GROUPINFO("STP_CH", 25, AP_Fly_Wheel_Leg_JUMP_Params, step_trigger_channel, -1),
    // @Description: 跳平台过程中判定下方表面高度发生突变的最小高度
    // @Units: cm
    // @Range: 2 200
    AP_GROUPINFO("STP_DH", 26, AP_Fly_Wheel_Leg_JUMP_Params, step_height_trigger_cm, 10.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_CHANNEL_Params::var_info[] = {
    // @Description: 三段模式通道号；设为-1时默认轮腿控制。低位(<=1300us)上锁停轮并禁飞，中位(1300~1700us)轮腿控制，高位(>1700us)飞行模式
    AP_GROUPINFO("LOCK_CH", 1, AP_Fly_Wheel_Leg_CHANNEL_Params, emergency_lock_channel, -1),
    // 索引 2~10 原为腿高/油门/偏航/速度/转向/PWM限幅相关参数；极简模式下不再复用。
    // @Description: 独立 pitch_target 遥控输入通道号；设为-1时由速度/位置闭环生成 pitch_target
    AP_GROUPINFO("PIT_CH", 11, AP_Fly_Wheel_Leg_CHANNEL_Params, pitch_target_channel, -1),
    // @Description: 位置闭环速度目标通道
    AP_GROUPINFO("SPD_CH", 12, AP_Fly_Wheel_Leg_CHANNEL_Params, speed_target_channel, -1),
    // @Description: 速度目标通道输入方向；复用 ArduPilot pitch 等通道时若前后相反设为 -1
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("SPD_DIR", 19, AP_Fly_Wheel_Leg_CHANNEL_Params, speed_target_dir, -1),
    // @Description: 总高度通道；PWM 限幅 1400~2000us 直接对应 lb/rf，lf/rb=3000-H（关于1500us镜像）
    AP_GROUPINFO("HEG_CH", 13, AP_Fly_Wheel_Leg_CHANNEL_Params, height_channel, -1),
    AP_GROUPINFO("TUN_CH", 14, AP_Fly_Wheel_Leg_CHANNEL_Params, turn_channel, -1),
    // @Description: 腿轮平衡混控开关通道；高位(>1700us)开启，低/中位关闭
    AP_GROUPINFO("MIX_CH", 15, AP_Fly_Wheel_Leg_CHANNEL_Params, balance_mix_channel, -1),
    // @Description: roll_target 遥控输入通道号；设为-1时保持目标滚转角为 0
    AP_GROUPINFO("ROL_CH", 16, AP_Fly_Wheel_Leg_CHANNEL_Params, roll_target_channel, -1),
    // 索引 17 原为 XPOS_CH；Ground Loiter 已移除 X 位置闭环。
    // @Description: 右腿单腿抬起旋钮(三档)；通道1000~2000线性映射为有效1000~1500后算偏移；rf减偏移，rb与rf关于1500镜像
    AP_GROUPINFO("RLFT_CH", 18, AP_Fly_Wheel_Leg_CHANNEL_Params, right_leg_lift_channel, -1),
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

AP_Fly_Wheel_Leg_BAL_Params::AP_Fly_Wheel_Leg_BAL_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_ASSIST_PITCH_Params::AP_Fly_Wheel_Leg_ASSIST_PITCH_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_XPOS_POS_Params::AP_Fly_Wheel_Leg_XPOS_POS_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_XPOS_Params::AP_Fly_Wheel_Leg_XPOS_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_LEG_Params::AP_Fly_Wheel_Leg_LEG_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_ROLL_Params::AP_Fly_Wheel_Leg_ROLL_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_YAW_Params::AP_Fly_Wheel_Leg_YAW_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_ASSIST_Params::AP_Fly_Wheel_Leg_ASSIST_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_FLIGHT_Params::AP_Fly_Wheel_Leg_FLIGHT_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_JUMP_Params::AP_Fly_Wheel_Leg_JUMP_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}
