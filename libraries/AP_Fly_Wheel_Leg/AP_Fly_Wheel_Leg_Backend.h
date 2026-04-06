#pragma once

// Backend.h 反向 include 前端头文件（仿照 AP_QuadRuped_Backend.h 的模式）
// 前端头文件（AP_Fly_Wheel_Leg.h）只做前向声明，不再 include 本文件
#include "AP_Fly_Wheel_Leg.h"
#include "AP_Fly_Wheel_Leg_Defines.h"
#include "AP_Fly_Wheel_Leg_Param.h"
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Math/AP_Math.h>
#include <AP_WheelEncoder/AP_WheelEncoder.h>
#include <SRV_Channel/SRV_Channel.h>

class AP_Fly_Wheel_Leg_DamiaoCAN;

// 飞轮腿参数定义
#define FWL_MAX_TORQUE_Nm                (10.0f) // 最大扭矩限制 (Nm)
#define FWL_PWM_MIN                      (1000)  // 最小PWM值
#define FWL_PWM_MIDDLE                   (1500)  // 中间PWM值
#define FWL_PWM_MAX                      (2000)  // 最大PWM值

// PWM 范围对应的扭矩范围
#define FWL_TORQUE_MIN                   (-10.0f) // 最小扭矩
#define FWL_TORQUE_MAX                   (10.0f)  // 最大扭矩

// 关节数量定义（与仿真模型保持一致）
#define FWL_SHORT_LEG1_JOINT_COUNT       (4)
#define FWL_LONG_LEG_OUTSIDE_JOINT_COUNT (4)
#define FWL_TIRE_JOINT_COUNT             (2)

/**
 * @brief 飞轮腿平衡+转向控制器后端类（双环 PID）
 *
 * 仿照 AP_QuadRuped_Backend 的前后端分离模式：
 * - 构造函数接收前端引用、状态引用、AHRS引用、电机引用
 * - 通过 _frontend 访问前端参数和硬件接口
 */
class AP_Fly_Wheel_Leg_Backend {
public:
    // 构造函数（仿照 AP_QuadRuped_Backend 的签名）
    AP_Fly_Wheel_Leg_Backend(AP_Fly_Wheel_Leg&                   frontend,
                             AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& state,
                              AP_AHRS_View&                        ahrs,
                              AP_Motors&                           motors);

    virtual ~AP_Fly_Wheel_Leg_Backend() { }

    /**
     * @brief 初始化控制器
     * @return true 初始化成功, false 初始化失败
     */
    virtual bool init();

    // 设置外部参数引用
    void set_params(const AP_Fly_Wheel_Leg_CTRL_Params*    ctrl_params,
                    const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params);

    // 设置控制目标
    void set_targets(float wheel_speed_target_rad_s, float yaw_rate_target_rad_s);

    // 停止轮电机输出，用于失能或未解锁状态
    void stop();

    /**
     * @brief 控制循环：读取传感器 → 计算扭矩 → 输出PWM
     */
    void update();

private:
    // ====== 前端与状态引用（仿照 AP_QuadRuped_Backend） ======
    AP_Fly_Wheel_Leg&                    _frontend;
    AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& _state;

    // ====== 参数引用 ======
    const AP_Fly_Wheel_Leg_CTRL_Params*    _ctrl_params;
    const AP_Fly_Wheel_Leg_CHANNEL_Params* _channel_params;

    // ====== 内部状态变量 ======
    float wheel_speed_target; // 目标轮速 (rad/s)
    float pitch_target;       // 速度环输出的目标俯仰角 (弧度)
    float yaw_target;         // 目标偏航角速率 (弧度/秒)

    // ====== AHRS 引用（引用类型，不可为空） ======
    AP_AHRS_View& _ahrs;

    // ====== 传感器数据 ======
    float pitch;           // 当前俯仰角 (弧度)
    float pitch_rate;      // 当前俯仰角速率 (弧度/秒)
    float yaw_rate;        // 当前偏航角速率 (弧度/秒)
    float wheel_speed;     // 机体前进方向平均轮速 (rad/s)
    // ====== 控制输出 ======
    float torque_left;  // 左轮扭矩 (Nm)
    float torque_right; // 右轮扭矩 (Nm)

    // ====== 初始化标志 ======
    bool     initialised;
    uint32_t _init_ms;          // 初始化时间戳，用于启动稳定延迟
    uint32_t _last_log_ms;      // 上次日志输出时间
    float    _speed_i_term;     // 外环速度积分项（输出单位：rad）
    float    _pitch_i_term;     // 内环姿态积分项（输出单位：Nm）
    float    _last_wheel_speed; // 上一次轮速，用于外环微分项
    float    _speed_error;      // 当前速度误差 (rad/s)
    float    _balance_torque_cmd; // 姿态内环输出扭矩 (Nm)
    float    _turn_torque_cmd;    // 偏航差动输出扭矩 (Nm)
    float    _left_wheel_speed_raw;   // 左编码器原始轮速 (rad/s)
    float    _right_wheel_speed_raw;  // 右编码器原始轮速 (rad/s)
    float    _left_wheel_speed_body;  // 左轮换算到机体前进方向后的轮速 (rad/s)
    float    _right_wheel_speed_body; // 右轮换算到机体前进方向后的轮速 (rad/s)
    float    _left_balance_torque_cmd;  // 平衡器输出的左轮扭矩命令 (Nm)
    float    _right_balance_torque_cmd; // 平衡器输出的右轮扭矩命令 (Nm)
    AP_Fly_Wheel_Leg_DamiaoCAN *_damiao_can;

    // ====== 关节初始位姿 ======
    // 主动杆: 相对机体；从动杆: 相对主动杆；轮子: 相对从动杆
    Vector3f _active_rod_joint_pos[FWL_SHORT_LEG1_JOINT_COUNT];
    Vector3f _active_rod_joint_rot[FWL_SHORT_LEG1_JOINT_COUNT];
    Vector3f _passive_rod_joint_pos[FWL_LONG_LEG_OUTSIDE_JOINT_COUNT];
    Vector3f _passive_rod_joint_rot[FWL_LONG_LEG_OUTSIDE_JOINT_COUNT];
    Vector3f _tire_joint_pos[FWL_TIRE_JOINT_COUNT];
    Vector3f _tire_joint_rot[FWL_TIRE_JOINT_COUNT];

    // ====== 内部函数 ======
    float clip(float v, float lo, float hi) const;
    void  reset_controllers();
    float get_pitch_limit_rad() const;

    float turnPID(float yaw_rate_rad_s);

    void dualPIDBalance(float pitch_rad, float pitch_rate_rad_s, float yaw_rate_rad_s,
                        float wheel_speed_rad_s, float dt_s,
                        float& T_left, float& T_right);
    void update_leg_pose(float& right_leg_angle_rad, float& left_leg_angle_rad,
                         uint16_t& rb_pwm, uint16_t& rf_pwm,
                         uint16_t& lb_pwm, uint16_t& lf_pwm);

    uint16_t torque_to_pwm(float torque);
    uint16_t leg_angle_to_pwm(float angle_rad, int8_t dir, int16_t offset_us) const;
    float    get_wheel_velocity(uint8_t encoder_index) const;
    float    get_body_wheel_speed() const;

    bool     solve_leg_angle_from_length(float target_length_m, float foot_x_target_m,
                                         float active_len_m, float passive_len_m,
                                         float& angle_rad) const;
    bool     solve_leg_angle_from_height(float target_height_m, float foot_x_target_m,
                                         float active_len_m, float passive_len_m,
                                         float& angle_rad) const;
    bool     leg_endpoint_from_angle(float angle_rad, float active_len_m, float passive_len_m,
                                     float& foot_x_m, float& foot_z_m,
                                     float& leg_length_m) const;
    bool     encoder_enabled() const;
    bool     damiao_enabled() const;
    bool     wheel_feedback_healthy(uint8_t index) const;
    float    get_torque_max() const;
    float    get_wheel_radius() const;
    uint16_t get_pwm_min() const;
    uint16_t get_pwm_max() const;
};
