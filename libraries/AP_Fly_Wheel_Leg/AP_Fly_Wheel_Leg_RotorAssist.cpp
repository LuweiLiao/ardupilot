// Ground 模式旋翼辅助和旋翼输出限制。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

namespace {

constexpr uint8_t FWL_ROTOR_MOTOR_COUNT = 4;

}

float AP_Fly_Wheel_Leg::map_ground_rotor_throttle(float throttle_in)
{
    if (!ground_rotor_assist_active()) {
        _ground_rotor_assist_pitch_only_active = false;
        return throttle_in;
    }

    const float throttle = constrain_float(throttle_in, 0.0f, 1.0f);
    float max_throttle = _ctrl_params.assist.max_stand_throttle.get();
    const bool jump_throttle_active = _ground_jump_control_active
                                      && _ground_jump_state == GroundJumpState::Extend;
    if (jump_throttle_active && _ground_jump_throttle_start_ms != 0U && _ctrl_params.jump.extend_throttle_enable.get() > 0) {
        const uint32_t throttle_ms = (uint32_t)MAX(0, (int)_ctrl_params.jump.extend_throttle_ms.get());
        if (throttle_ms == 0U || AP_HAL::millis() - _ground_jump_throttle_start_ms < throttle_ms) {
            max_throttle = _ctrl_params.jump.extend_throttle.get();
        }
    }
    max_throttle = constrain_float(max_throttle, 0.0f, 1.0f);
    return throttle * max_throttle;
}

float AP_Fly_Wheel_Leg::ground_rotor_pitch_target_cd() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return 0.0f;
    }

    const float error_gain = constrain_float(_ctrl_params.assist.pitch_error_gain.get(), 0.0f, 1.0f);
    const float rate_d = MAX(0.0f, _ctrl_params.assist.pitch_rate_d.get());
    const float assist_limit = radians(MAX(0.0f, _ctrl_params.assist.pitch_limit_deg.get()));
    const float pitch_error = pitch_target - pitch;
    const float assist_pitch = constrain_float(error_gain * pitch_error - rate_d * pitch_rate,
                                               -assist_limit,
                                               assist_limit);
    const float rotor_pitch_target = pitch + assist_pitch;
    return degrees(rotor_pitch_target) * 100.0f;
}

void AP_Fly_Wheel_Leg::apply_rotor_ground_assist()
{
    if (_motors == nullptr) {
        return;
    }

    if (_motors->get_throttle() > 0.0f) {
        _motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }
}

void AP_Fly_Wheel_Leg::limit_rotor_ground_thrust(float *thrust, uint8_t num_motors)
{
    _rotor_thrust_sum_raw = 0.0f;
    _rotor_thrust_sum_limited = 0.0f;
    _rotor_thrust_scale = 1.0f;
    for (uint8_t i = 0; i < ARRAY_SIZE(_rotor_thrust_raw); i++) {
        _rotor_thrust_raw[i] = 0.0f;
        _rotor_thrust_limited[i] = 0.0f;
    }

    if (_wheel_control_mode != WheelControlMode_Ground
        || thrust == nullptr
        || num_motors == 0) {
        return;
    }

    const uint8_t rotor_count = MIN(num_motors, FWL_ROTOR_MOTOR_COUNT);
    float thrust_sum = 0.0f;
    for (uint8_t i = 0; i < rotor_count; i++) {
        const float raw_thrust = MAX(0.0f, thrust[i]);
        thrust_sum += raw_thrust;
        if (i < ARRAY_SIZE(_rotor_thrust_raw)) {
            _rotor_thrust_raw[i] = raw_thrust;
        }
    }
    _rotor_thrust_sum_raw = thrust_sum;
    for (uint8_t i = 0; i < rotor_count; i++) {
        if (i < ARRAY_SIZE(_rotor_thrust_limited)) {
            _rotor_thrust_limited[i] = _rotor_thrust_raw[i];
        }
    }
    _rotor_thrust_sum_limited = thrust_sum;
}

void AP_Fly_Wheel_Leg::inhibit_rotor_outputs()
{
    if (_motors == nullptr) {
        return;
    }

    _motors->set_throttle(0.0f);
    _motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
}
