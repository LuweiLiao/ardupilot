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

// 飞轮腿参数定义
#define FWL_MAX_TORQUE_Nm                (10.0f) // 最大扭矩限制 (Nm)
#define FWL_WHEEL_RADIUS_M               (0.05f) // 轮子半径 (米)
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
 * @brief 飞轮腿平衡+转向控制器后端类（基于 LQR + PID）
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
    void set_targets(float pitch_target_rad, float yaw_rate_target_rad_s);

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
    float pitch_target; // 目标俯仰角 (弧度)
    float yaw_target;   // 目标偏航角速率 (弧度/秒)

    // ====== AHRS 引用（引用类型，不可为空） ======
    AP_AHRS_View& _ahrs;

    // ====== 传感器数据 ======
    float pitch;           // 当前俯仰角 (弧度)
    float pitch_rate;      // 当前俯仰角速率 (弧度/秒)
    float yaw_rate;        // 当前偏航角速率 (弧度/秒)
    float left_wheel_vel;  // 左轮角速度 (弧度/秒)
    float right_wheel_vel; // 右轮角速度 (弧度/秒)
    float left_wheel_pos;  // 左轮位置 (弧度)
    float right_wheel_pos; // 右轮位置 (弧度)

    // ====== 无编码器时的估计值 ======
    float    est_left_wheel_vel;  // 估计的左轮速度
    float    est_right_wheel_vel; // 估计的右轮速度
    float    est_left_wheel_pos;  // 估计的左轮位置
    float    est_right_wheel_pos; // 估计的右轮位置
    uint32_t last_update_us;      // 上次更新时间

    // ====== 控制输出 ======
    float torque_left;  // 左轮扭矩 (Nm)
    float torque_right; // 右轮扭矩 (Nm)

    // ====== 初始化标志 ======
    bool     initialised;
    uint32_t _init_ms;          // 初始化时间戳，用于启动稳定延迟
    uint32_t _last_log_ms;      // 上次日志输出时间

    // ====== 关节初始位姿 ======
    // short_leg1: 相对机体；long_leg_outside: 相对 short_leg1；tire: 相对 long_leg_outside
    Vector3f _short_leg1_joint_pos[FWL_SHORT_LEG1_JOINT_COUNT];
    Vector3f _short_leg1_joint_rot[FWL_SHORT_LEG1_JOINT_COUNT];
    Vector3f _long_leg_outside_joint_pos[FWL_LONG_LEG_OUTSIDE_JOINT_COUNT];
    Vector3f _long_leg_outside_joint_rot[FWL_LONG_LEG_OUTSIDE_JOINT_COUNT];
    Vector3f _tire_joint_pos[FWL_TIRE_JOINT_COUNT];
    Vector3f _tire_joint_rot[FWL_TIRE_JOINT_COUNT];

    // ====== 内部函数 ======
    float clip(float v, float lo, float hi) const;

    float turnPID(float yaw_rate_rad_s);

    void lqrBalance(float pitch_rad, float pitch_rate_rad_s,
                    float left_vel_rad_s, float right_vel_rad_s,
                    float left_pos_rad, float right_pos_rad,
                    float& T_left, float& T_right);

    uint16_t torque_to_pwm(float torque);
    uint16_t leg_angle_to_pwm(float angle_rad, int8_t dir, int16_t offset_us) const;
    float    get_wheel_velocity(uint8_t encoder_index);
    float    get_wheel_position(uint8_t encoder_index);

    bool     solve_leg_angle_from_length(float target_length_m, float foot_x_target_m,
                                         float active_len_m, float passive_len_m,
                                         float& angle_rad) const;
    bool     leg_endpoint_from_angle(float angle_rad, float active_len_m, float passive_len_m,
                                     float& foot_x_m, float& foot_z_m,
                                     float& leg_length_m) const;

    bool     encoder_enabled() const;
    float    get_torque_max() const;
    float    get_wheel_radius() const;
    uint16_t get_pwm_min() const;
    uint16_t get_pwm_max() const;
};
