// Ground 跳跃状态机和腿高阶段目标。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>

namespace
{

constexpr uint16_t FWL_PWM_MIN = 1000;
constexpr uint16_t FWL_PWM_MAX = 2000;

}

void AP_Fly_Wheel_Leg::update_ground_jump(uint32_t now_ms)
{
    const bool ground_mode = _wheel_control_mode == WheelControlMode_Ground;
    const bool rotors_armed = _motors != nullptr && _motors->armed();
    const int8_t jump_channel = _ctrl_params.jump.trigger_channel.get();
    const int8_t step_channel = _ctrl_params.jump.step_trigger_channel.get();
    const bool jump_enabled = _ctrl_params.jump.enable.get() > 0 && !rc().in_rc_failsafe();
    const bool jump_input_available = jump_enabled && (jump_channel > 0 || step_channel > 0);
    if (!ground_mode || !rotors_armed || !jump_input_available) {
        if (_ground_jump_control_active || _ground_jump_state != GroundJumpState::Idle) {
            reset_ground_jump_wheel_pitch_integrators();
            _ground_jump_rotor_integrator_reset_pending = true;
        }
        _ground_jump_state = GroundJumpState::Idle;
        _ground_jump_throttle_start_ms = 0;
        _ground_jump_trigger_high = jump_enabled && jump_channel > 0 && hal.rcin->read(jump_channel - 1) > 1700;
        _ground_jump_step_trigger_high = jump_enabled && step_channel > 0 && hal.rcin->read(step_channel - 1) > 1700;
        _ground_jump_step_mode = false;
        _ground_jump_control_active = false;
        _ground_jump_rotor_boost_active = false;
        _ground_jump_takeoff_pitch_rad = 0.0f;
        _jump_energy_capture_active = false;
        yaw_target_valid = false;
        return;
    }

    const bool jump_trigger_high = jump_channel > 0 && hal.rcin->read(jump_channel - 1) > 1700;
    const bool step_trigger_high = step_channel > 0 && hal.rcin->read(step_channel - 1) > 1700;
    const bool jump_trigger_rising = jump_trigger_high && !_ground_jump_trigger_high;
    const bool step_trigger_rising = step_trigger_high && !_ground_jump_step_trigger_high;
    _ground_jump_trigger_high = jump_trigger_high;
    _ground_jump_step_trigger_high = step_trigger_high;
    const bool active_trigger_high = _ground_jump_step_mode ? step_trigger_high : jump_trigger_high;

    if (!active_trigger_high && _ground_jump_state == GroundJumpState::Preload) {
        _ground_jump_state = GroundJumpState::Idle;
        _ground_jump_step_mode = false;
        _ground_jump_control_active = false;
        _ground_jump_takeoff_pitch_rad = 0.0f;
        _forward_pos_target_valid = false;
        _jump_energy_capture_active = false;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump preload cancel");
        return;
    }

    switch (_ground_jump_state) {
    case GroundJumpState::Idle:
        if (jump_trigger_rising || step_trigger_rising) {
            reset_ground_jump_wheel_pitch_integrators();
            _ground_jump_step_mode = step_trigger_rising;
            _ground_jump_control_active = false;
            _ground_jump_rotor_boost_active = false;
            _ground_jump_takeoff_pitch_rad = 0.0f;
            _ground_jump_return_pwm = get_radio_height_target();
            _ground_jump_state = GroundJumpState::Preload;
            _ground_jump_state_start_ms = now_ms;
            _ground_jump_throttle_start_ms = 0;
            _forward_pos_target_valid = false;
            yaw_target_valid = false;
            _jump_energy_j = 0.0f;
            _jump_energy_peak_power_w = 0.0f;
            _jump_energy_capture_active = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          _ground_jump_step_mode ? "[FWL] step preload" : "[FWL] jump preload");
        }
        break;

    case GroundJumpState::Preload: {
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.preload_ms.get())) {
            Vector2f pos_ne_m;
            Vector2f vel_ne_m_s;
            float pos_d_m;
            if (!get_position_velocity_ne_m(pos_ne_m, vel_ne_m_s)
                || !_ahrs->get_relative_position_D_origin(pos_d_m)) {
                _ground_jump_state = GroundJumpState::Idle;
                _ground_jump_step_mode = false;
                _forward_pos_target_valid = false;
                _jump_energy_capture_active = false;
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] jump trajectory EKF invalid");
                break;
            }
            _ground_jump_state = GroundJumpState::Extend;
            _ground_jump_state_start_ms = now_ms;
            _ground_jump_throttle_start_ms = now_ms;
            _ground_jump_control_active = true;
            _ground_jump_rotor_gain_start = _rotor_pitch_gain;
            _ground_jump_rotor_boost_active = true;
            _ground_jump_takeoff_pitch_rad = _ahrs->pitch;
            _forward_pos_target_valid = false;
            yaw_target = _ahrs->yaw;
            yaw_target_valid = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          _ground_jump_step_mode ? "[FWL] step extend" : "[FWL] jump extend");
        }
        break;
    }

    case GroundJumpState::Extend:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.extend_ms.get())) {
            _ground_jump_state = GroundJumpState::Hold;
            _ground_jump_state_start_ms = now_ms;
            yaw_target_valid = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump hold");
        }
        break;

    case GroundJumpState::Hold:
        if (!active_trigger_high && !_ground_jump_rotor_boost_active) {
            _ground_jump_state = GroundJumpState::Return;
            _ground_jump_state_start_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump return");
        }
        break;

    case GroundJumpState::Return:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.return_ms.get())) {
            _ground_jump_state = GroundJumpState::Idle;
            _ground_jump_throttle_start_ms = 0;
            _ground_jump_step_mode = false;
            _ground_jump_takeoff_pitch_rad = 0.0f;
            yaw_target_valid = false;
            _jump_energy_capture_active = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] jump done E=%.1fJ Pk=%.1fW",
                          (double)_jump_energy_j,
                          (double)_jump_energy_peak_power_w);
        }
        break;
    }
}

void AP_Fly_Wheel_Leg::reset_ground_jump_wheel_pitch_integrators()
{
    _ctrl_params.balance.pitch_rate_pid.reset_I();
    _ctrl_params.assist_pitch.pitch_rate_pid.reset_I();
}

void AP_Fly_Wheel_Leg::complete_ground_jump_trajectory()
{
    if (!ground_jump_trajectory_active()) {
        return;
    }

    _ground_jump_control_active = false;
    _ground_jump_rotor_boost_active = false;
    _ground_jump_takeoff_pitch_rad = 0.0f;
    reset_controllers();
    _ground_jump_rotor_integrator_reset_pending = true;
    yaw_target_valid = false;
    _ground_jump_state = GroundJumpState::Hold;
    _ground_jump_state_start_ms = AP_HAL::millis();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump trajectory complete");
}

float AP_Fly_Wheel_Leg::get_ground_jump_height_target(float radio_height_pwm) const
{
    switch (_ground_jump_state) {
    case GroundJumpState::Preload:
        return constrain_float(_ctrl_params.jump.preload_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Extend:
        return constrain_float(_ctrl_params.jump.extend_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Hold:
        return constrain_float(_ctrl_params.jump.hold_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Return:
        return constrain_float(_ground_jump_return_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Idle:
        return constrain_float(radio_height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    }

    return constrain_float(radio_height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
}
