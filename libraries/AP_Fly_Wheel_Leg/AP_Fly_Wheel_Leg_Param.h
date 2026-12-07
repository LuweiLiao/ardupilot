#pragma once

#include <AC_PID/AC_PID.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Param/AP_Param.h>

class AP_Fly_Wheel_Leg_CHANNEL_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_CHANNEL_Params(void);

    AP_Int8  emergency_lock_channel;
    AP_Int8  pitch_target_channel;
    AP_Int8  speed_target_channel;
    AP_Int8  speed_target_dir;
    AP_Int8  height_channel;
    AP_Int8  turn_channel;
    AP_Int8  balance_mix_channel;
    AP_Int8  roll_target_channel;
    AP_Int8  right_leg_lift_channel;
};

class AP_Fly_Wheel_Leg_Damiao_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Fly_Wheel_Leg_Damiao_Params(void);

    AP_Int8  left_id;
    AP_Int8  right_id;
    AP_Float vel_max;
    AP_Int16 feedback_timeout_ms;
    AP_Float torque_max;
};

class AP_Fly_Wheel_Leg_SYS_Params
{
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

    /* 左后主动杆PWM偏移 (us) */
    AP_Int16 SERVO_LB_OFS;

    /* 左前主动杆PWM偏移 (us) */
    AP_Int16 SERVO_LF_OFS;

    /* 右后主动杆PWM偏移 (us) */
    AP_Int16 SERVO_RB_OFS;

    /* 右前主动杆PWM偏移 (us) */
    AP_Int16 SERVO_RF_OFS;

    /* 左轮速度方向 (1 或 -1) */
    AP_Int8 TIRE_L_DIR;

    /* 右轮速度方向 (1 或 -1) */
    AP_Int8 TIRE_R_DIR;

    /* 轮子直径 (mm) */
    AP_Float WHEEL_DIAMETER;

};

class AP_Fly_Wheel_Leg_BAL_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_BAL_Params(void);

    AP_Float pitch_p;
    AP_Float pitch_limit_deg;
    AP_Float speed_limit;
    AP_Float speed_slew_rate;
    AP_Float accel_pitch_ff;   // 目标轮速加速度 -> 俯仰目标前馈 (deg per rad/s^2)
    AP_Float accel_ff_lpf_hz;  // 加速度前馈低通截止频率 (Hz)，0=不滤波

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
};

class AP_Fly_Wheel_Leg_ASSIST_PITCH_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ASSIST_PITCH_Params(void);

    AP_Float pitch_p;
    AP_Float pitch_limit_deg;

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
};

class AP_Fly_Wheel_Leg_XPOS_POS_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_XPOS_POS_Params(void);

    AP_Float pos_p;
    AP_Float pos_i;
    AP_Float pos_d;
    AP_Float speed_max;
};

class AP_Fly_Wheel_Leg_XPOS_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_XPOS_Params(void);

    AP_Int8 enable;
    AP_Fly_Wheel_Leg_XPOS_POS_Params position;

    // 前向速度误差输出 pitch 命令，控制方向在调用处统一取反。
    AC_PID velocity_pid {
        AC_PID::Defaults {
            .p         = 0.0f,
            .i         = 0.0f,
            .d         = 0.0f,
            .ff        = 0.0f,
            .imax      = 0.174533f,
            .filt_T_hz = 0.0f,
            .filt_E_hz = 0.0f,
            .filt_D_hz = 10.0f,
            .srmax     = 0,
            .srtau     = 1.0f,
            .dff       = 0.0f }
    };
};

class AP_Fly_Wheel_Leg_LEG_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_LEG_Params(void);

    AP_Float balance_pwm_max;
    AP_Float mix_ratio;
    AP_Int8  balance_dir;
    AP_Int8  right_lift_dir;
    AP_Float accel_ff;      // 目标轮速加速度 -> 摆腿移重心前馈 (us per rad/s^2)
    AP_Float speed_err_ff;  // 轮速误差 (ω - ω_t) -> 摆腿前馈，辅助加速和 LQR 刹车 (us per rad/s)
    AP_Float out_lpf_hz;    // 腿部俯仰输出低通截止频率 (Hz)，0=不滤波
    AP_Float slew_rate;     // 腿部俯仰输出斜率限制 (us/s)，防舵机瞬时猛甩，0=不限速

    AC_PID leg_pid {
        AC_PID::Defaults {
            .p         = 1000.0f,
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

class AP_Fly_Wheel_Leg_ROLL_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ROLL_Params(void);

    AP_Float limit_deg;
    AP_Float balance_pwm_max;
    AP_Int8  balance_dir;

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

class AP_Fly_Wheel_Leg_YAW_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_YAW_Params(void);

    AP_Float turn_speed_limit;
    AP_Float yaw_p;
    AP_Float yaw_d;
    AP_Int8  rotor_hold_enable;   // 站立时是否用旋翼闭环保持航向
};

class AP_Fly_Wheel_Leg_ASSIST_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ASSIST_Params(void);

    // Ground 档旋翼油门输入映射：油门满杆对应的最大基础油门
    AP_Float max_stand_throttle;
    AP_Float pitch_error_gain;
    AP_Float pitch_rate_d;
    AP_Float pitch_limit_deg;
};

class AP_Fly_Wheel_Leg_FLIGHT_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_FLIGHT_Params(void);

    AP_Float flight_wheel_rf_cm;
    AP_Int8  airborne_detect_enable;
    AP_Float airborne_z_g_max;
    AP_Float touchdown_z_g_trigger;
    AP_Float airborne_latch_rf_cm;
    AP_Float touchdown_az_up_ms2;
    AP_Int16 touchdown_integrator_hold_ms;
    AP_Int16 unlock_integrator_hold_ms;
    AP_Float rf_lpf_hz;
};

class AP_Fly_Wheel_Leg_JUMP_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_JUMP_Params(void);

    AP_Int8  enable;
    AP_Int8  trigger_channel;
    AP_Float preload_pwm;
    AP_Float extend_pwm;
    AP_Int16 preload_ms;
    AP_Int16 extend_ms;
    AP_Int16 return_ms;
    AP_Int8  extend_throttle_enable;
    AP_Float extend_throttle;
    AP_Int16 extend_throttle_ms;
    AP_Float hold_pwm;
    AP_Float trajectory_distance_m;
    AP_Float trajectory_height_m;
    AP_Int16 throttle_ramp_down_ms;
    AP_Float trajectory_accel_z_cmss;
    AP_Float throttle_ramp_trigger_descent_speed_cms;
    AP_Int8  trajectory_mode;
    AP_Float surface_height_trigger_cm;
    AP_Float clearance_forward_cm;

    // 第二组跳跃轨迹参数（HGT2/DST2）：由 SEL_CH 开关高位选用，用于连续两跳(如地面→矮箱→高箱)
    // 不开地面站切换参数；模式等其余参数两组共用。
    AP_Int8  set_select_channel;
    AP_Float trajectory_height2_m;
    AP_Float trajectory_distance2_m;

    // 触地轮扭矩判据阈值：下降阶段任一轮反馈扭矩持续超过该值即认定轮子已承重触地。
    AP_Float touchdown_torque_nm;

    // 最简跳跃（MODE=0）满杆俯仰对应的起跳前倾角上限：蹬腿瞬间按俯仰杆量比例锁存前倾角，
    // 蹬腿窗口内保持该倾角弹射，实现向前/向后跳；0=固定垂直起跳。
    AP_Float takeoff_pitch_deg;
};

// 速度伺服 LQR 全状态反馈平衡参数（替代串级 PID 的可选模式）
// 轮角加速度命令 a = -(K_TH*俯仰 + K_THD*俯仰角速度 + K_W*(轮速-目标轮速) + K_X*位置误差)，积分为轮速命令
class AP_Fly_Wheel_Leg_LQR_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_LQR_Params(void);

    AP_Int8  mode;         // 0=串级 PID（原行为），1=LQR，2=混合：行驶串级、回中 LQR（仅未解锁 Ground 档）
    AP_Float k_th;         // 俯仰增益 (rad/s^2 per rad)
    AP_Float k_thd;        // 俯仰角速度增益 (rad/s^2 per rad/s)
    AP_Float k_w;          // 轮速误差增益 (rad/s^2 per rad/s)
    AP_Float k_x;          // 轮转角位置误差增益 (rad/s^2 per rad)
    AP_Float accel_max;    // 轮角加速度命令限幅 (rad/s^2)
    AP_Float x_max;        // 位置误差限幅 (轮转角 rad)
    AP_Float pitch_ofs;    // 平衡点俯仰偏置 (deg)
    AP_Float rate_lpf_hz;  // 俯仰角速度低通截止频率 (Hz)，0=不滤波
};

class AP_Fly_Wheel_Leg_QP_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_QP_Params(void);

    AP_Int8 benchmark_enable;
    AP_Int8 benchmark_runs;

    // QP 力控接入：0=关闭 1=影子(只算只记) 2=力控接管(轮扭矩+旋翼推力/俯仰力矩)
    AP_Int8  control_mode;
    AP_Float mass_kg;              // 整机质量
    AP_Float contact_arm_m;        // 接触点到质心的俯仰力臂(通常为负)
    AP_Float friction_mu;          // 轮胎-地面摩擦系数
    AP_Float traction_margin;      // 牵引利用率上限 rho_max
    AP_Float normal_min_n;         // 地面模式最小法向力
    AP_Float normal_eps_n;         // 跳跃离地时刻的法向力松弛终值
    AP_Float thrust_contact_max_n; // 接触阶段总推力上限
    AP_Float pitch_moment_max_nm;  // 旋翼差动俯仰力矩上限
    AP_Float traction_max_n;       // 轮牵引力上限(= 2*轮扭矩上限/轮半径)
    AP_Float thrust_full_n;        // 满油门整机总推力，用于推力归一化
    AP_Float rotor_arm_x_m;        // 旋翼俯仰力臂(机臂长在 X 轴投影)
    AP_Float wheel_torque_full_nm; // SITL 轮 PWM 满量程对应扭矩(须与 Gazebo tire_force_max 一致)
    AP_Float yaw_torque_gain;      // 偏航差动扭矩增益 (N·m 每 rad/s 航向环输出)
    AP_Float wrench_px;            // 期望力旋量: 前向位置误差增益 K_PX
    AP_Float wrench_dx;            // 期望力旋量: 前向速度误差增益 K_DX
    AP_Float wrench_pt;            // 期望力旋量: 俯仰角误差增益 K_Pθ
    AP_Float wrench_dt;            // 期望力旋量: 俯仰角速度阻尼增益 K_Dθ
};

// 旋翼辅助平衡和跳跃专用姿态参数。
// 标准 ATC_* 参数保留给普通飞行；本组参数默认值为当前轮腿调参值。
class AP_Fly_Wheel_Leg_ATC_Params
{
public:
    static const struct AP_Param::GroupInfo var_info[];
    AP_Fly_Wheel_Leg_ATC_Params(void);

    AP_Float angle_roll_p;
    AP_Float angle_pitch_p;
    AP_Float angle_yaw_p;
    AP_Float accel_roll_max;
    AP_Float accel_pitch_max;
    AP_Float accel_yaw_max;
    AP_Float input_tc;
    AP_Int16 gyro_filter_hz;
    AP_Int16 accel_filter_hz;

    AC_PID rate_roll_pid {
        AC_PID::Defaults{ .p = 0.15f, .i = 0.15f, .d = 0.001f, .ff = 0.0f,
                          .imax = 0.5f, .filt_T_hz = 23.0f, .filt_E_hz = 0.0f,
                          .filt_D_hz = 23.0f, .srmax = 0.0f, .srtau = 1.0f, .dff = 0.0f }
    };
    AC_PID rate_pitch_pid {
        AC_PID::Defaults{ .p = 0.16f, .i = 0.15f, .d = 0.0f, .ff = 0.0f,
                          .imax = 0.5f, .filt_T_hz = 23.0f, .filt_E_hz = 0.0f,
                          .filt_D_hz = 23.0f, .srmax = 0.0f, .srtau = 1.0f, .dff = 0.0f }
    };
    AC_PID rate_yaw_pid {
        AC_PID::Defaults{ .p = 0.32f, .i = 0.018f, .d = 0.0f, .ff = 0.0f,
                          .imax = 0.5f, .filt_T_hz = 23.0f, .filt_E_hz = 2.0f,
                          .filt_D_hz = 0.0f, .srmax = 0.0f, .srtau = 1.0f, .dff = 0.0f }
    };
};

class AP_Fly_Wheel_Leg_CTRL_Params
{
public:
    AP_Fly_Wheel_Leg_ATC_Params   atc;
    AP_Fly_Wheel_Leg_BAL_Params    balance;
    AP_Fly_Wheel_Leg_ASSIST_PITCH_Params assist_pitch;
    AP_Fly_Wheel_Leg_XPOS_Params   xpos;
    AP_Fly_Wheel_Leg_LEG_Params    leg;
    AP_Fly_Wheel_Leg_ROLL_Params   roll;
    AP_Fly_Wheel_Leg_YAW_Params    yaw;
    AP_Fly_Wheel_Leg_ASSIST_Params assist;
    AP_Fly_Wheel_Leg_FLIGHT_Params flight;
    AP_Fly_Wheel_Leg_JUMP_Params   jump;
    AP_Fly_Wheel_Leg_QP_Params     qp;
    AP_Fly_Wheel_Leg_LQR_Params    lqr;
};
