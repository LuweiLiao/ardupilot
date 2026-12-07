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
    AP_GROUPINFO("SPD_SLEW", 6, AP_Fly_Wheel_Leg_BAL_Params, speed_slew_rate, 15.0f),
    // @Description: 目标轮速加速度到俯仰目标的前馈增益。打杆加减速时直接给出所需倾角，
    // @Description: 不必等速度误差积累后再前倾，缩短起步和刹车滞后；0=关闭。腿部协同平衡下实车 0.1
    // @Range: 0 2
    // @Units: deg/(rad/s/s)
    AP_GROUPINFO("ACC_FF", 7, AP_Fly_Wheel_Leg_BAL_Params, accel_pitch_ff, 0.1f),
    // @Description: 加速度前馈低通截止频率。斜坡起止时前馈是阶跃，直接给到俯仰目标会激起前后摆，
    // @Description: 低通后倾角目标平滑建立和撤除；0=不滤波
    // @Range: 0 20
    // @Units: Hz
    AP_GROUPINFO("ACC_FHZ", 8, AP_Fly_Wheel_Leg_BAL_Params, accel_ff_lpf_hz, 2.0f),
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
    AP_GROUPINFO("PWM", 2, AP_Fly_Wheel_Leg_LEG_Params, balance_pwm_max, 120.0f),
    // @Description: 混控开启时腿部平衡幅度系数，轮部俯仰控制保持完整输出
    // @Range: 0 1
    AP_GROUPINFO("MIX", 3, AP_Fly_Wheel_Leg_LEG_Params, mix_ratio, 0.5f),
    // @Description: 混控开启时腿部平衡方向
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("DIR", 4, AP_Fly_Wheel_Leg_LEG_Params, balance_dir, -1),
    // @Description: 右腿抬高 PWM 偏移方向(Stop/Ground/Flight)
    // @Values: -1:Reverse, 1:Normal
    AP_GROUPINFO("RLFT_DIR", 5, AP_Fly_Wheel_Leg_LEG_Params, right_lift_dir, 1),
    // @Description: 目标轮速加速度到腿部摆动的前馈增益；打杆加减速瞬间主动摆腿移重心，0=关闭
    // @Units: us/(rad/s/s)
    // @Range: 0 30
    AP_GROUPINFO("ACC_FF", 6, AP_Fly_Wheel_Leg_LEG_Params, accel_ff, 0.0f),
    // @Description: 轮速误差(实际-目标)到腿部摆动的前馈增益；加速与 LQR 刹车阶段主动摆腿辅助，0=关闭
    // @Units: us/(rad/s)
    // @Range: 0 50
    AP_GROUPINFO("SPD_FF", 7, AP_Fly_Wheel_Leg_LEG_Params, speed_err_ff, 4.0f),
    // @Description: 腿部俯仰输出低通截止频率，平滑舵机动作防抖动；0=不滤波
    // @Units: Hz
    // @Range: 0 30
    AP_GROUPINFO("LPF_HZ", 8, AP_Fly_Wheel_Leg_LEG_Params, out_lpf_hz, 5.5f),
    // @Description: 腿部俯仰输出斜率限制，避免切换或扰动时舵机急甩顿挫；0=不限速
    // @Units: us/s
    // @Range: 0 2000
    AP_GROUPINFO("SLEW", 9, AP_Fly_Wheel_Leg_LEG_Params, slew_rate, 300.0f),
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
    // @Description: 站立(仅俯仰辅助)时启用旋翼航向角闭环保持，0=仅跳跃时保持
    // @Values: 0:JumpOnly,1:StandAndJump
    AP_GROUPINFO("ROT_EN", 5, AP_Fly_Wheel_Leg_YAW_Params, rotor_hold_enable, 0),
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
    // @Description: 飞行档及统一跳跃触地判定的向上加速度阈值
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
    // @Description: 原地起跳伸腿阶段旋翼辅助油门覆盖开关；MODE=0 最简跳跃时无需此开关，蹬腿窗口固定输出 EXT_THR
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("THR_EN", 8, AP_Fly_Wheel_Leg_JUMP_Params, extend_throttle_enable, 0),
    // @Description: 原地起跳伸腿阶段的旋翼油门；MODE=0 时为蹬腿窗口直接输出的固定油门，其余模式为辅助油门上限（需 THR_EN=1）
    // @Range: 0 1
    AP_GROUPINFO("EXT_THR", 9, AP_Fly_Wheel_Leg_JUMP_Params, extend_throttle, 0.0f),
    // @Description: 从进入伸腿阶段开始的旋翼油门覆盖持续时间；0=整个 Extend 阶段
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
    // @Description: 跳跃相对起跳点的抛物线最高高度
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
    // @Description: 跳跃开始减小旋翼油门的下降速度阈值
    // @Units: cm/s
    // @Range: 0 100
    AP_GROUPINFO("DN_VZ", 24, AP_Fly_Wheel_Leg_JUMP_Params, throttle_ramp_trigger_descent_speed_cms, 10.0f),
    // @Description: 统一跳跃轨迹模式；0=最简跳跃（无轨迹跟踪，蹬腿窗口直接输出 EXT_THR 固定油门），1=越障，2=跳高台，3=跳坑
    // @Values: 0:SimpleBoost,1:Obstacle,2:Platform,3:Pit
    AP_GROUPINFO("MODE", 25, AP_Fly_Wheel_Leg_JUMP_Params, trajectory_mode, 1),
    // @Description: 统一跳跃过程中判定下方表面高度发生变化的最小高度
    // @Units: cm
    // @Range: 2 200
    AP_GROUPINFO("SURF_DH", 26, AP_Fly_Wheel_Leg_JUMP_Params, surface_height_trigger_cm, 10.0f),
    // @Description: 测距确认越过障碍/到达新表面后，允许下降和刹车前继续前飞的安全余量距离；
    // 用于补偿测距仪只代表机身下方一点、机身尾部尚未完全越过的情况
    // @Units: cm
    // @Range: 0 200
    AP_GROUPINFO("CLR_CM", 27, AP_Fly_Wheel_Leg_JUMP_Params, clearance_forward_cm, 25.0f),
    // @Description: 跳跃参数组选择开关通道；-1=固定用第一组(HGT/DIST)。
    // 高位(>1700us)选用第二组(HGT2/DST2)，其余位置用第一组；预压瞬间锁存，空中拨动不影响本跳
    AP_GROUPINFO("SEL_CH", 28, AP_Fly_Wheel_Leg_JUMP_Params, set_select_channel, -1),
    // @Description: 第二组跳跃抛物线最高高度；SEL_CH 高位时替代 HGT
    // @Units: m
    // @Range: 0 5
    AP_GROUPINFO("HGT2", 29, AP_Fly_Wheel_Leg_JUMP_Params, trajectory_height2_m, 1.0f),
    // @Description: 第二组受控水平轨迹距离尺度；SEL_CH 高位时替代 DIST
    // @Units: m
    // @Range: -10 10
    AP_GROUPINFO("DST2", 30, AP_Fly_Wheel_Leg_JUMP_Params, trajectory_distance2_m, 1.0f),
    // @Description: 触地轮扭矩判据阈值；下降阶段任一轮反馈扭矩持续超过该值(约60ms)即判定
    // 轮子已承重触地，立即交还地面平衡控制。软着陆无冲击加速度、机身未静止时该判据
    // 最先触发(383 号日志：轮子已接地但两条旧判据均未满足，0.4s 无控倒地)。0=禁用
    // @Units: N.m
    // @Range: 0 5
    AP_GROUPINFO("TD_TQ", 31, AP_Fly_Wheel_Leg_JUMP_Params, touchdown_torque_nm, 0.8f),
    // @Description: 最简跳跃（MODE=0）满杆俯仰对应的起跳前倾角上限；蹬腿瞬间按俯仰杆量比例锁存前倾角并在蹬腿窗口保持，实现轻微向前/向后跳跃；0=固定垂直起跳
    // @Units: deg
    // @Range: 0 30
    AP_GROUPINFO("PIT_DEG", 32, AP_Fly_Wheel_Leg_JUMP_Params, takeoff_pitch_deg, 8.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_QP_Params::var_info[] = {
    // @Description: QP 板载基准开关；只求解和记录，不向轮子、旋翼或腿部执行器输出命令
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("BEN", 1, AP_Fly_Wheel_Leg_QP_Params, benchmark_enable, 0),
    // @Description: 每个 400Hz 周期重复执行的 QP 次数，用于评估批量计算余量
    // @Range: 1 20
    AP_GROUPINFO("RUN", 2, AP_Fly_Wheel_Leg_QP_Params, benchmark_runs, 1),
    // @Description: QP 力控接入模式。0=关闭；1=影子模式，只求解和记日志不驱动执行器；2=力控接管，轮子按扭矩、旋翼按推力+俯仰力矩输出(当前仅 SITL 支持轮扭矩下发)
    // @Values: 0:Disabled,1:Shadow,2:Active
    AP_GROUPINFO("MODE", 3, AP_Fly_Wheel_Leg_QP_Params, control_mode, 0),
    // @Description: 整机质量，用于由竖直加速度推导法向力
    // @Units: kg
    AP_GROUPINFO("MASS", 4, AP_Fly_Wheel_Leg_QP_Params, mass_kg, 5.2f),
    // @Description: 轮地接触点到质心的俯仰力臂，接触点在质心下方时为负
    // @Units: m
    AP_GROUPINFO("ARM", 5, AP_Fly_Wheel_Leg_QP_Params, contact_arm_m, -0.22f),
    // @Description: 轮胎与地面的摩擦系数
    AP_GROUPINFO("MU", 6, AP_Fly_Wheel_Leg_QP_Params, friction_mu, 0.8f),
    // @Description: 牵引利用率上限 rho_max，摩擦锥收缩系数
    // @Range: 0.1 1.0
    AP_GROUPINFO("RHO", 7, AP_Fly_Wheel_Leg_QP_Params, traction_margin, 0.7f),
    // @Description: 地面模式接触保持的最小法向力
    // @Units: N
    AP_GROUPINFO("NMIN", 8, AP_Fly_Wheel_Leg_QP_Params, normal_min_n, 15.0f),
    // @Description: 跳跃接触段结束(离地)时刻法向力约束的松弛终值
    // @Units: N
    AP_GROUPINFO("EPSN", 9, AP_Fly_Wheel_Leg_QP_Params, normal_eps_n, 2.5f),
    // @Description: 接触阶段允许的总推力上限
    // @Units: N
    AP_GROUPINFO("TCMX", 10, AP_Fly_Wheel_Leg_QP_Params, thrust_contact_max_n, 150.9f),
    // @Description: 旋翼差动可提供的俯仰力矩上限
    // @Units: N.m
    AP_GROUPINFO("MRMX", 11, AP_Fly_Wheel_Leg_QP_Params, pitch_moment_max_nm, 2.8f),
    // @Description: 轮牵引力上限，= 2*单轮扭矩上限/轮半径
    // @Units: N
    AP_GROUPINFO("FTMX", 12, AP_Fly_Wheel_Leg_QP_Params, traction_max_n, 200.0f),
    // @Description: 满油门整机总推力，用于 QP 推力与归一化油门互换
    // @Units: N
    AP_GROUPINFO("TFUL", 13, AP_Fly_Wheel_Leg_QP_Params, thrust_full_n, 150.9f),
    // @Description: 旋翼俯仰力臂，机臂长在机体 X 轴上的投影
    // @Units: m
    AP_GROUPINFO("DXR", 14, AP_Fly_Wheel_Leg_QP_Params, rotor_arm_x_m, 0.141f),
    // @Description: SITL 轮扭矩满量程，PWM 2000us 对应的单轮扭矩，须与 Gazebo tire_force_max 一致
    // @Units: N.m
    AP_GROUPINFO("WTQMX", 15, AP_Fly_Wheel_Leg_QP_Params, wheel_torque_full_nm, 12.5f),
    // @Description: QP 力控下的偏航差动扭矩增益，0=关闭差动
    // @Units: N.m
    AP_GROUPINFO("YTQ", 16, AP_Fly_Wheel_Leg_QP_Params, yaw_torque_gain, 0.1f),
    // @Description: 期望前向力的位置误差增益 K_PX
    AP_GROUPINFO("K_PX", 17, AP_Fly_Wheel_Leg_QP_Params, wrench_px, 6.0f),
    // @Description: 期望前向力的速度误差增益 K_DX
    AP_GROUPINFO("K_DX", 18, AP_Fly_Wheel_Leg_QP_Params, wrench_dx, 14.0f),
    // @Description: 期望俯仰力矩的角度误差增益 K_PT
    AP_GROUPINFO("K_PT", 19, AP_Fly_Wheel_Leg_QP_Params, wrench_pt, 30.0f),
    // @Description: 期望俯仰力矩的角速度阻尼增益 K_DT
    AP_GROUPINFO("K_DT", 20, AP_Fly_Wheel_Leg_QP_Params, wrench_dt, 3.0f),
    AP_GROUPEND
};

const AP_Param::GroupInfo AP_Fly_Wheel_Leg_ATC_Params::var_info[] = {
    // @Description: 旋翼辅助/跳跃专用滚转角度环比例增益
    AP_GROUPINFO("RLL_P", 1, AP_Fly_Wheel_Leg_ATC_Params, angle_roll_p, 4.5f),
    // @Description: 旋翼辅助/跳跃专用俯仰角度环比例增益
    AP_GROUPINFO("PIT_P", 2, AP_Fly_Wheel_Leg_ATC_Params, angle_pitch_p, 3.2f),
    // @Description: 旋翼辅助/跳跃专用偏航角度环比例增益
    AP_GROUPINFO("YAW_P", 3, AP_Fly_Wheel_Leg_ATC_Params, angle_yaw_p, 4.8f),
    // @Description: 旋翼辅助/跳跃专用滚转最大角加速度
    AP_GROUPINFO("RACC", 4, AP_Fly_Wheel_Leg_ATC_Params, accel_roll_max, 125900.0f),
    // @Description: 旋翼辅助/跳跃专用俯仰最大角加速度
    AP_GROUPINFO("PACC", 5, AP_Fly_Wheel_Leg_ATC_Params, accel_pitch_max, 125900.0f),
    // @Description: 旋翼辅助/跳跃专用偏航最大角加速度
    AP_GROUPINFO("YACC", 6, AP_Fly_Wheel_Leg_ATC_Params, accel_yaw_max, 27900.0f),
    // @Description: 旋翼辅助/跳跃专用姿态输入时间常数
    AP_GROUPINFO("TC", 7, AP_Fly_Wheel_Leg_ATC_Params, input_tc, 0.15f),
    AP_SUBGROUPINFO(rate_roll_pid, "RP_", 8, AP_Fly_Wheel_Leg_ATC_Params, AC_PID),
    AP_SUBGROUPINFO(rate_pitch_pid, "PP_", 9, AP_Fly_Wheel_Leg_ATC_Params, AC_PID),
    AP_SUBGROUPINFO(rate_yaw_pid, "YP_", 10, AP_Fly_Wheel_Leg_ATC_Params, AC_PID),
    // @Description: 旋翼辅助/跳跃专用陀螺仪滤波频率
    AP_GROUPINFO("GF_HZ", 11, AP_Fly_Wheel_Leg_ATC_Params, gyro_filter_hz, 50),
    // @Description: 旋翼辅助/跳跃专用加速度计滤波频率
    AP_GROUPINFO("AF_HZ", 12, AP_Fly_Wheel_Leg_ATC_Params, accel_filter_hz, 30),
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
    // @Description: 腿轮平衡混控开关通道；-1=关闭，0=Ground档常开，>0时该通道高位(>1700us)开启
    AP_GROUPINFO("MIX_CH", 15, AP_Fly_Wheel_Leg_CHANNEL_Params, balance_mix_channel, 0),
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
    // @Description: 达妙反馈扭矩量程；反馈帧 12 位扭矩按 ±T_MX 反量化，需与电机上位机配置的 TMAX 一致
    // @Units: N.m
    // @Range: 1 60
    AP_GROUPINFO("T_MX", 6, AP_Fly_Wheel_Leg_Damiao_Params, torque_max, 10.0f),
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

AP_Fly_Wheel_Leg_QP_Params::AP_Fly_Wheel_Leg_QP_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

// 默认增益来自速度伺服倒立摆模型的 LQR 设计（L 约 0.15~0.4m、轮半径 0.0625m 下仿真稳健）
const AP_Param::GroupInfo AP_Fly_Wheel_Leg_LQR_Params::var_info[] = {
    // @Description: 平衡控制模式；0=串级 PID，1=LQR 全状态反馈，2=混合（打杆行驶用串级 PID，杆回中后用 LQR 刹停定点）。仅未解锁 Ground 档生效，其它情况仍用串级 PID
    // @Values: 0:Cascade,1:LQR,2:Hybrid
    AP_GROUPINFO("MODE", 1, AP_Fly_Wheel_Leg_LQR_Params, mode, 2),
    // @Description: 俯仰增益，必须大于 g/轮半径（约 157）才能稳住
    // @Units: rad/s/s/rad
    AP_GROUPINFO("K_TH", 2, AP_Fly_Wheel_Leg_LQR_Params, k_th, 651.5f),
    // @Description: 俯仰角速度增益
    AP_GROUPINFO("K_THD", 3, AP_Fly_Wheel_Leg_LQR_Params, k_thd, 115.0f),
    // @Description: 轮速误差增益（LQR 结果为负值：减速前需先短暂加速让车身后仰）
    AP_GROUPINFO("K_W", 4, AP_Fly_Wheel_Leg_LQR_Params, k_w, -6.38f),
    // @Description: 轮转角位置误差增益（负值）
    AP_GROUPINFO("K_X", 5, AP_Fly_Wheel_Leg_LQR_Params, k_x, -2.5f),
    // @Description: 轮角加速度命令限幅
    // @Units: rad/s/s
    AP_GROUPINFO("A_MAX", 6, AP_Fly_Wheel_Leg_LQR_Params, accel_max, 60.0f),
    // @Description: 位置误差限幅（轮转角），限制长时间被推动后的回位力度
    // @Units: rad
    AP_GROUPINFO("X_MAX", 7, AP_Fly_Wheel_Leg_LQR_Params, x_max, 3.0f),
    // @Description: 平衡点俯仰偏置，质心不在轮轴正上方时设置
    // @Units: deg
    AP_GROUPINFO("PIT_OFS", 8, AP_Fly_Wheel_Leg_LQR_Params, pitch_ofs, 0.0f),
    // @Description: LQR 俯仰角速度低通截止频率，0=不滤波
    // @Units: Hz
    AP_GROUPINFO("RATE_HZ", 9, AP_Fly_Wheel_Leg_LQR_Params, rate_lpf_hz, 20.0f),
    AP_GROUPEND
};

AP_Fly_Wheel_Leg_LQR_Params::AP_Fly_Wheel_Leg_LQR_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_Fly_Wheel_Leg_ATC_Params::AP_Fly_Wheel_Leg_ATC_Params(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}
