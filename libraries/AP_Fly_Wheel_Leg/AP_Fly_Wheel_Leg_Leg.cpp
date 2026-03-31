#include "AP_Fly_Wheel_Leg_Leg.h"

AP_FlyWheelLeg_Leg::AP_FlyWheelLeg_Leg()
    : _sys_params(nullptr)
    , _channel_params(nullptr)
    , _servo_angle_deg(0.0f)
    , _servo_pwm(1500)
    , _use_direct_pwm(false)
{
}

void AP_FlyWheelLeg_Leg::set_params(const AP_Fly_Wheel_Leg_SYS_Params* sys_params,
                                    const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params)
{
    _sys_params     = sys_params;
    _channel_params = channel_params;
}

// ====== 逆运动学接口（暂时注释） ======
// void AP_FlyWheelLeg_Leg::set_target_height(float body_height_mm, float lift_mm)
// {
//     _target_height_mm = body_height_mm;
//     _target_lift_mm   = lift_mm;
// }

// ====== 直接控制接口实现 ======
void AP_FlyWheelLeg_Leg::set_servo_angle(float angle_deg)
{
    _servo_angle_deg = angle_deg;
    _use_direct_pwm = false;
}

void AP_FlyWheelLeg_Leg::set_servo_pwm(uint16_t pwm)
{
    _servo_pwm = pwm;
    _use_direct_pwm = true;
}

void AP_FlyWheelLeg_Leg::update()
{
    // ====== 最小实现：单关节舵机直接控制 ======
    if (_sys_params == nullptr || _channel_params == nullptr) {
        return;
    }

    uint16_t pwm_output;

    if (_use_direct_pwm) {
        // 直接使用 PWM 值
        pwm_output = _servo_pwm;
    } else {
        // 角度转 PWM
        pwm_output = angle_to_pwm(_servo_angle_deg,
                                  _sys_params->SERVO_L_DIR.get(),
                                  _sys_params->SERVO_L_OFS.get());
    }

    // 输出到左侧舵机
    SRV_Channels::set_output_pwm(servo_function_left(), pwm_output);
}



uint16_t AP_FlyWheelLeg_Leg::angle_to_pwm(float angle_deg, int8_t dir, int16_t offset_us) const
{
    const float pwm_min = get_pwm_min();
    const float pwm_max = get_pwm_max();
    const float pwm_mid = 0.5f * (pwm_min + pwm_max);
    const float pwm_half = 0.5f * (pwm_max - pwm_min);

    float angle = angle_deg * (float)dir;
    float pwm = pwm_mid + (angle / 90.0f) * pwm_half;
    pwm += (float)offset_us;

    return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
}

SRV_Channel::Aux_servo_function_t AP_FlyWheelLeg_Leg::servo_function_left() const
{
    return SRV_Channel::k_flywheel_leg_lf;
}



float AP_FlyWheelLeg_Leg::get_pwm_min() const
{
    const float pwm_min = _channel_params->pwm_min.get();
    return (pwm_min > 0.0f) ? pwm_min : 1000.0f;
}

float AP_FlyWheelLeg_Leg::get_pwm_max() const
{
    const float pwm_max = _channel_params->pwm_max.get();
    return (pwm_max > 0.0f) ? pwm_max : 2000.0f;
}
