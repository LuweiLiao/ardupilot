#pragma once

#include "AP_Fly_Wheel_Leg_Defines.h"
#include "AP_Fly_Wheel_Leg_Param.h"
#include <AP_Math/AP_Math.h>
#include <SRV_Channel/SRV_Channel.h>

/**
 * @brief 五连杆腿机构控制（双舵机）
 *
 * 该类负责根据目标高度计算两路舵机角度，并输出PWM。
 * 当前实现提供可运行的框架，真实五连杆逆解可在此替换。
 */
class AP_FlyWheelLeg_Leg {
public:
    AP_FlyWheelLeg_Leg();

    void set_params(const AP_Fly_Wheel_Leg_SYS_Params* sys_params,
                    const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params);

    // ====== 逆运动学接口（暂时注释） ======
    // void set_target_height(float body_height_mm, float lift_mm);

    // ====== 直接控制接口 ======
    void set_servo_angle(float angle_deg);      // 直接设置舵机角度（度）
    void set_servo_pwm(uint16_t pwm);           // 直接设置PWM值

    void update();

private:
    const AP_Fly_Wheel_Leg_SYS_Params*    _sys_params;
    const AP_Fly_Wheel_Leg_CHANNEL_Params* _channel_params;

    // ====== 逆运动学相关（暂时注释） ======
    // float _target_height_mm;
    // float _target_lift_mm;
    // float _servo_left_deg;
    // float _servo_right_deg;
    // void compute_servo_angles();
    // bool solve_single_side(float base_x_mm,
    //                        float foot_x_mm,
    //                        float foot_y_mm,
    //                        float active_len_mm,
    //                        float passive_len_mm,
    //                        bool left_side,
    //                        float& servo_deg) const;

    // ====== 直接控制变量 ======
    float    _servo_angle_deg;   // 目标舵机角度
    uint16_t _servo_pwm;         // 直接PWM值
    bool     _use_direct_pwm;    // 是否使用直接PWM模式

    uint16_t angle_to_pwm(float angle_deg, int8_t dir, int16_t offset_us) const;

    SRV_Channel::Aux_servo_function_t servo_function_left() const;
    // SRV_Channel::Aux_servo_function_t servo_function_right() const;

    float get_pwm_min() const;
    float get_pwm_max() const;
};
