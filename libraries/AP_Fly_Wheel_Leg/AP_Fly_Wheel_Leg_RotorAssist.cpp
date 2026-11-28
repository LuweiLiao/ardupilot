// Ground 模式旋翼辅助和旋翼输出限制。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

namespace
{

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
    if (jump_throttle_active && _ground_jump_throttle_start_ms != 0U) {
        const uint32_t throttle_ms = (uint32_t)MAX(0, (int)_ctrl_params.jump.extend_throttle_ms.get());
        const bool in_boost_window = throttle_ms == 0U
                                     || AP_HAL::millis() - _ground_jump_throttle_start_ms < throttle_ms;
        if (in_boost_window && ground_jump_trajectory_mode() == 0) {
            // 最简跳跃（模式 0）：蹬腿窗口内直接输出固定油门 EXT_THR，不依赖油门杆。
            const float boost_throttle = constrain_float(_ctrl_params.jump.extend_throttle.get(), 0.0f, 1.0f);
            _qp_pilot_thrust_n = boost_throttle * MAX(0.0f, _ctrl_params.qp.thrust_full_n.get());
            return boost_throttle;
        }
        if (in_boost_window && _ctrl_params.jump.extend_throttle_enable.get() > 0) {
            max_throttle = _ctrl_params.jump.extend_throttle.get();
        }
    }
    max_throttle = constrain_float(max_throttle, 0.0f, 1.0f);
    const float mapped_throttle = throttle * max_throttle;
    // 捕获驾驶员油门对应的物理推力，作为 QP 的推力参考（旋翼卸载量由油门杆决定）
    _qp_pilot_thrust_n = mapped_throttle * MAX(0.0f, _ctrl_params.qp.thrust_full_n.get());
    if (_qp_force_control_engaged) {
        // QP 接管：总油门直接由 QP 推力解归一化生成
        const float thrust_full_n = MAX(1.0f, _ctrl_params.qp.thrust_full_n.get());
        return constrain_float(_qp_last_output.thrust_n / thrust_full_n, 0.0f, 1.0f);
    }
    return mapped_throttle;
}

float AP_Fly_Wheel_Leg::ground_rotor_pitch_target_cd() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return 0.0f;
    }

    if (_qp_force_control_engaged) {
        // QP 接管：俯仰力矩由 Mr 直接注入混控，姿态环目标锁当前俯仰角使其误差归零
        return degrees(_ekf_pitch) * 100.0f;
    }

    const float error_gain = constrain_float(_ctrl_params.assist.pitch_error_gain.get(), 0.0f, 1.0f);
    const float rate_d = MAX(0.0f, _ctrl_params.assist.pitch_rate_d.get());
    const float assist_limit = radians(MAX(0.0f, _ctrl_params.assist.pitch_limit_deg.get()));
    const float pitch_error = pitch_target - pitch;
    const float assist_pitch = constrain_float(error_gain * pitch_error - rate_d * pitch_rate,
                               -assist_limit,
                               assist_limit);
    // 辅助量由平衡姿态误差算出，叠加到 EKF 俯仰上，保证与姿态控制器的反馈量一致
    const float rotor_pitch_target = _ekf_pitch + assist_pitch;
    return degrees(rotor_pitch_target) * 100.0f;
}

void AP_Fly_Wheel_Leg::apply_rotor_ground_assist()
{
    if (_motors == nullptr) {
        return;
    }

    const bool qp_thrust_pending = _qp_force_control_engaged
                                   && (_qp_thrust_reference_n > 0.1f || _qp_last_output.thrust_n > 0.1f);
    if (_motors->get_throttle() > 0.0f || qp_thrust_pending) {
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

    // QP 力控接管：俯仰力矩 Mr 按混控俯仰因子直接注入每桨推力。
    // 归一化推力 1.0 对应单桨物理推力 T_full/4，注入量 p 满足
    // Mr = p * (T_full/4) * d_x * SUM|pitch_factor|。
    if (_qp_force_control_engaged && _motors != nullptr) {
        const float thrust_full_n = MAX(1.0f, _ctrl_params.qp.thrust_full_n.get());
        const float rotor_arm_x_m = MAX(0.01f, _ctrl_params.qp.rotor_arm_x_m.get());
        float pitch_factor_abs_sum = 0.0f;
        for (uint8_t i = 0; i < rotor_count; i++) {
            pitch_factor_abs_sum += fabsf(_motors->get_pitch_factor(i));
        }
        if (pitch_factor_abs_sum > 0.01f) {
            const float moment_per_unit = (thrust_full_n / (float)rotor_count)
                                          * rotor_arm_x_m * pitch_factor_abs_sum;
            const float pitch_cmd = _qp_last_output.pitch_moment_nm / moment_per_unit;
            for (uint8_t i = 0; i < rotor_count; i++) {
                thrust[i] = constrain_float(thrust[i] + _motors->get_pitch_factor(i) * pitch_cmd,
                                            0.0f, 1.0f);
            }
        }
    }

    float thrust_sum_limited = 0.0f;
    for (uint8_t i = 0; i < rotor_count; i++) {
        const float limited_thrust = MAX(0.0f, thrust[i]);
        thrust_sum_limited += limited_thrust;
        if (i < ARRAY_SIZE(_rotor_thrust_limited)) {
            _rotor_thrust_limited[i] = limited_thrust;
        }
    }
    _rotor_thrust_sum_limited = thrust_sum_limited;
}

void AP_Fly_Wheel_Leg::inhibit_rotor_outputs()
{
    if (_motors == nullptr) {
        return;
    }

    _motors->set_throttle(0.0f);
    _motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
}
