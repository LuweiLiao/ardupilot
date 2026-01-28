#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_WheelEncoder/AP_WheelEncoder.h>
#include <SRV_Channel/SRV_Channel.h>
#include <AP_Param/AP_Param.h>

// 飞轮腿参数定义
#define FWL_MAX_TORQUE_Nm      (10.0f)  // 最大扭矩限制 (Nm)
#define FWL_WHEEL_RADIUS_M     (0.05f)  // 轮子半径 (米)
#define FWL_PWM_MIN            (1000)   // 最小PWM值
#define FWL_PWM_MIDDLE         (1500)   // 中间PWM值
#define FWL_PWM_MAX            (2000)   // 最大PWM值

// PWM 范围对应的扭矩范围
#define FWL_TORQUE_MIN         (-10.0f) // 最小扭矩
#define FWL_TORQUE_MAX         (10.0f)  // 最大扭矩

/**
 * @brief 飞轮腿平衡+转向控制器类（基于 LQR + PID）
 */
class AP_FlyWheelLeg_Backend {
public:
    // 构造函数
    AP_FlyWheelLeg_Backend();

    /**
     * @brief 初始化控制器
     * @param ahrs_view AHRS视图引用
     * @return true 初始化成功, false 初始化失败
     */
    bool init(AP_AHRS_View& ahrs_view);

    /**
     * @brief 控制循环：读取传感器 → 计算扭矩 → 输出PWM
     */
    void update();

private:
    // ====== 控制参数 (可通过参数调整) ======
    AP_Float K_lqr_0;      // LQR增益 K[0] - 俯仰角误差增益
    AP_Float K_lqr_1;      // LQR增益 K[1] - 俯仰角速率增益
    AP_Float K_lqr_2;      // LQR增益 K[2] - 轮子位置增益
    AP_Float K_lqr_3;      // LQR增益 K[3] - 轮子速度增益
    AP_Float k_turn;       // 转向比例增益
    AP_Float torque_max;   // 最大扭矩限制 (Nm)
    AP_Float wheel_radius; // 轮子半径 (米)
    AP_Float pwm_min;      // 最小PWM值
    AP_Float pwm_max;      // 最大PWM值

    // ====== 内部状态变量 ======
    float pitch_target;   // 目标俯仰角 (弧度)
    float yaw_target;     // 目标偏航角速率 (弧度/秒)

    // ====== AHRS 和轮子编码器引用 ======
    AP_AHRS_View* _ahrs_view;

    // ====== 传感器数据 ======
    float pitch;          // 当前俯仰角 (弧度)
    float pitch_rate;     // 当前俯仰角速率 (弧度/秒)
    float yaw_rate;       // 当前偏航角速率 (弧度/秒)
    float left_wheel_vel; // 左轮角速度 (弧度/秒)
    float right_wheel_vel;// 右轮角速度 (弧度/秒)
    float left_wheel_pos; // 左轮位置 (弧度)
    float right_wheel_pos;// 右轮位置 (弧度)

    // ====== 编码器配置 ======
    AP_Int16 encoder_ppr; // 每转脉冲数 (M3508: 14线霍尔 = 56 PPR)
    AP_Int8 use_encoder;     // 是否使用编码器反馈

    // ====== 无编码器时的估计值 ======
    float est_left_wheel_vel;   // 估计的左轮速度
    float est_right_wheel_vel;  // 估计的右轮速度
    float est_left_wheel_pos;  // 估计的左轮位置
    float est_right_wheel_pos; // 估计的右轮位置
    uint32_t last_update_us;   // 上次更新时间

    // ====== 控制输出 ======
    float torque_left;    // 左轮扭矩 (Nm)
    float torque_right;   // 右轮扭矩 (Nm)

    // ====== 初始化标志 ======
    bool initialised;

    // ====== 内部函数 ======
    float clip(float v, float lo, float hi);

    float turnPID(float yaw_rate);

    void lqrBalance(float pitch, float pitch_rate,
                    float left_vel, float right_vel,
                    float left_pos, float right_pos,
                    float& T_left, float& T_right);

    float torque_to_pwm(float torque);
    float get_wheel_velocity(uint8_t encoder_index);
    float get_wheel_position(uint8_t encoder_index);

    static const struct AP_Param::GroupInfo var_info[];
};
