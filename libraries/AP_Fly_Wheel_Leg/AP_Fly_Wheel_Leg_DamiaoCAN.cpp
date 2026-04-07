#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"

#if HAL_MAX_CAN_PROTOCOL_DRIVERS

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL& hal;

AP_Fly_Wheel_Leg_DamiaoCAN::AP_Fly_Wheel_Leg_DamiaoCAN(const AP_Fly_Wheel_Leg_Damiao_Params &params) :
    CANSensor("DamiaoMIT"),
    _params(params)
{
}

void AP_Fly_Wheel_Leg_DamiaoCAN::begin()
{
    if (_started) {
        return;
    }
    _started = true;
    register_driver(AP_CAN::Protocol::DamiaoMIT);
}

uint8_t AP_Fly_Wheel_Leg_DamiaoCAN::motor_id(uint8_t motor_index) const
{
    if (motor_index == 0) {
        return MAX(1, (int)_params.left_id.get());
    }
    return MAX(1, (int)_params.right_id.get());
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::send_special(uint8_t id, SpecialCommand cmd)
{
    uint8_t payload[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, (uint8_t)cmd};
    AP_HAL::CANFrame frame(id & AP_HAL::CANFrame::MaskStdID, payload, sizeof(payload), false);
    return write_frame(frame, 10000);
}

uint32_t AP_Fly_Wheel_Leg_DamiaoCAN::float_to_uint(float value, float value_min, float value_max, uint8_t bits)
{
    const float clamped = constrain_float(value, value_min, value_max);
    const float span = value_max - value_min;
    if (bits == 0 || span <= 0.0f) {
        return 0;
    }
    const uint32_t max_int = (1U << bits) - 1U;
    return (uint32_t)lrintf((clamped - value_min) * (float)max_int / span);
}

float AP_Fly_Wheel_Leg_DamiaoCAN::uint_to_float(uint32_t value, float value_min, float value_max, uint8_t bits)
{
    const float span = value_max - value_min;
    if (bits == 0 || span <= 0.0f) {
        return value_min;
    }
    const uint32_t max_int = (1U << bits) - 1U;
    return ((float)value * span / (float)max_int) + value_min;
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::send_mit_command(uint8_t id, float position_rad,
                                                  float velocity_rad_s, float kp, float kd,
                                                  float torque_nm)
{
    const float pos_max = MAX(0.01f, _params.pos_max.get());
    const float vel_max = MAX(0.01f, _params.vel_max.get());
    const float kp_max = MAX(0.01f, _params.kp_max.get());
    const float kd_max = MAX(0.01f, _params.kd_max.get());
    const float torque_max = MAX(0.01f, _params.torque_max.get());

    const uint32_t pos_u = float_to_uint(position_rad, -pos_max, pos_max, 16);
    const uint32_t vel_u = float_to_uint(velocity_rad_s, -vel_max, vel_max, 12);
    const uint32_t kp_u = float_to_uint(kp, 0.0f, kp_max, 12);
    const uint32_t kd_u = float_to_uint(kd, 0.0f, kd_max, 12);
    const uint32_t torque_u = float_to_uint(torque_nm, -torque_max, torque_max, 12);

    uint8_t payload[8] {};
    payload[0] = pos_u >> 8;
    payload[1] = pos_u & 0xFF;
    payload[2] = vel_u >> 4;
    payload[3] = ((vel_u & 0x0F) << 4) | (kp_u >> 8);
    payload[4] = kp_u & 0xFF;
    payload[5] = kd_u >> 4;
    payload[6] = ((kd_u & 0x0F) << 4) | (torque_u >> 8);
    payload[7] = torque_u & 0xFF;

    AP_HAL::CANFrame frame(id & AP_HAL::CANFrame::MaskStdID, payload, sizeof(payload), false);
    return write_frame(frame, 10000);
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::send_torque_for_index(uint8_t motor_index, float torque_nm)
{
    const float torque_limit = MAX(0.01f, _params.torque_max.get());
    const float command_kp = MAX(0.0f, _params.cmd_kp.get());
    const float command_kd = MAX(0.0f, _params.cmd_kd.get());
    return send_mit_command(motor_id(motor_index),
                            0.0f,
                            0.0f,
                            command_kp,
                            command_kd,
                            constrain_float(torque_nm, -torque_limit, torque_limit));
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::send_torque_for_index_openloop(uint8_t motor_index, float torque_nm)
{
    const float torque_limit = MAX(0.01f, _params.torque_max.get());
    return send_mit_command(motor_id(motor_index),
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f,
                            constrain_float(torque_nm, -torque_limit, torque_limit));
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::ensure_enabled()
{
    if (_motors_enabled) {
        return true;
    }

    _motors_enabled = send_special(motor_id(0), SpecialCommand::Enable) &&
                      send_special(motor_id(1), SpecialCommand::Enable);
    if (_motors_enabled) {
        hal.scheduler->delay_microseconds(2000);
    }
    return _motors_enabled;
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::send_torque(float left_torque_nm, float right_torque_nm)
{
    if (!ensure_enabled()) {
        return false;
    }
    const bool left_ok = send_torque_for_index(0, left_torque_nm);
    const bool right_ok = send_torque_for_index(1, right_torque_nm);
    return left_ok && right_ok;
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::send_torque_openloop(float left_torque_nm, float right_torque_nm)
{
    if (!ensure_enabled()) {
        return false;
    }
    const bool left_ok = send_torque_for_index_openloop(0, left_torque_nm);
    const bool right_ok = send_torque_for_index_openloop(1, right_torque_nm);
    return left_ok && right_ok;
}

void AP_Fly_Wheel_Leg_DamiaoCAN::stop()
{
    if (!_motors_enabled) {
        return;
    }

    send_torque_for_index(0, 0.0f);
    send_torque_for_index(1, 0.0f);
    send_special(motor_id(0), SpecialCommand::Disable);
    send_special(motor_id(1), SpecialCommand::Disable);
    _motors_enabled = false;
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::healthy(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return false;
    }
    WITH_SEMAPHORE(_state_sem);
    if (!_state[motor_index].seen) {
        return false;
    }
    const uint32_t timeout_ms = MAX(10, (int)_params.feedback_timeout_ms.get());
    return AP_HAL::millis() - _state[motor_index].last_update_ms <= timeout_ms;
}

float AP_Fly_Wheel_Leg_DamiaoCAN::get_velocity(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return 0.0f;
    }
    WITH_SEMAPHORE(_state_sem);
    return _state[motor_index].velocity_rad_s;
}

float AP_Fly_Wheel_Leg_DamiaoCAN::get_position(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return 0.0f;
    }
    WITH_SEMAPHORE(_state_sem);
    return _state[motor_index].position_rad;
}

float AP_Fly_Wheel_Leg_DamiaoCAN::get_torque(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return 0.0f;
    }
    WITH_SEMAPHORE(_state_sem);
    return _state[motor_index].torque_nm;
}

void AP_Fly_Wheel_Leg_DamiaoCAN::handle_frame(AP_HAL::CANFrame &frame)
{
    if (frame.dlc < 6 || frame.isExtended() || frame.isErrorFrame() || frame.isRemoteTransmissionRequest()) {
        return;
    }

    const uint16_t frame_id = frame.id & AP_HAL::CANFrame::MaskStdID;
    const uint8_t feedback_id = frame.data[0] & 0x0F;
    int8_t motor_index = -1;
    for (uint8_t i = 0; i < motor_count; i++) {
        if (frame_id == motor_id(i) || feedback_id == motor_id(i)) {
            motor_index = i;
            break;
        }
    }
    if (motor_index < 0) {
        return;
    }

    const float pos_max = MAX(0.01f, _params.pos_max.get());
    const float vel_max = MAX(0.01f, _params.vel_max.get());
    const float torque_max = MAX(0.01f, _params.torque_max.get());
    const float gear_ratio = MAX(1.0f, _params.gear_ratio.get());

    const uint32_t pos_u = ((uint32_t)frame.data[1] << 8) | frame.data[2];
    const uint32_t vel_u = ((uint32_t)frame.data[3] << 4) | (frame.data[4] >> 4);
    const uint32_t torque_u = (((uint32_t)frame.data[4] & 0x0F) << 8) | frame.data[5];

    WITH_SEMAPHORE(_state_sem);
    _state[motor_index].position_rad = uint_to_float(pos_u, -pos_max, pos_max, 16) / gear_ratio;
    _state[motor_index].velocity_rad_s = uint_to_float(vel_u, -vel_max, vel_max, 12) / gear_ratio;
    _state[motor_index].torque_nm = uint_to_float(torque_u, -torque_max, torque_max, 12);
    _state[motor_index].last_update_ms = AP_HAL::millis();
    _state[motor_index].seen = true;
}

#endif // HAL_MAX_CAN_PROTOCOL_DRIVERS
