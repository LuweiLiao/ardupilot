#include "AP_Fly_Wheel_Leg_Leg.h"

AP_FlyWheelLeg_Leg::AP_FlyWheelLeg_Leg()
    : _sys_params(nullptr)
    , _channel_params(nullptr)
    , _target_height_mm(0.0f)
    , _target_lift_mm(0.0f)
    , _servo_left_deg(0.0f)
    , _servo_right_deg(0.0f)
{
}

void AP_FlyWheelLeg_Leg::set_params(const AP_Fly_Wheel_Leg_SYS_Params* sys_params,
                                    const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params)
{
    _sys_params     = sys_params;
    _channel_params = channel_params;
}

void AP_FlyWheelLeg_Leg::set_target_height(float body_height_mm, float lift_mm)
{
    _target_height_mm = body_height_mm;
    _target_lift_mm   = lift_mm;
}

void AP_FlyWheelLeg_Leg::update()
{
    if (_sys_params == nullptr || _channel_params == nullptr) {
        return;
    }

    compute_servo_angles();

    const uint16_t pwm_left = angle_to_pwm(_servo_left_deg, _sys_params->SERVO_L_DIR.get(), _sys_params->SERVO_L_OFS.get());
    const uint16_t pwm_right = angle_to_pwm(_servo_right_deg, _sys_params->SERVO_R_DIR.get(), _sys_params->SERVO_R_OFS.get());

    SRV_Channels::set_output_pwm(servo_function_left(), pwm_left);
    SRV_Channels::set_output_pwm(servo_function_right(), pwm_right);
}

void AP_FlyWheelLeg_Leg::compute_servo_angles()
{
    const float long_leg  = _sys_params->LONG_LEG.get();
    const float short_leg1 = _sys_params->SHORT_LEG1.get();
    const float short_leg2 = _sys_params->SHORT_LEG2.get();

    float max_len = long_leg + short_leg1 + short_leg2;
    if (max_len <= 1.0f) {
        max_len = 1.0f;
    }

    float height = _target_height_mm + _target_lift_mm;
    height = constrain_float(height, 0.0f, max_len);

    // TODO: 使用真实五连杆逆解替换该线性近似
    const float ratio = height / max_len;
    const float base_angle = 90.0f - ratio * 60.0f;

    _servo_left_deg = base_angle;
    _servo_right_deg = base_angle;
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

SRV_Channel::Aux_servo_function_t AP_FlyWheelLeg_Leg::servo_function_right() const
{
    return SRV_Channel::k_flywheel_leg_rf;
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
