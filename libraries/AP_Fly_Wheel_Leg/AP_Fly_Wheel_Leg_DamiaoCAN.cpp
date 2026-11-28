#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"

#if HAL_MAX_CAN_PROTOCOL_DRIVERS

# include <AP_HAL/AP_HAL.h>
# include <AP_Math/AP_Math.h>
# include <cstring>

extern const AP_HAL::HAL& hal;

// 构造达妙 CAN 驱动对象，保存参数引用并初始化基类 CANSensor 名称。
AP_Fly_Wheel_Leg_DamiaoCAN::AP_Fly_Wheel_Leg_DamiaoCAN(const AP_Fly_Wheel_Leg_Damiao_Params& params)
    : CANSensor("DamiaoSpeed")
    , _params(params)
{
}

// 注册达妙 CAN 驱动。
// 当前仍复用 AP_CAN 中现有的达妙协议入口编号，只是发送链已经改成速度模式协议。
void AP_Fly_Wheel_Leg_DamiaoCAN::begin()
{
    if (_started) {
        return;
    }
    _started = true;
    register_driver(AP_CAN::Protocol::DamiaoMIT);
}

// 根据内部左右电机索引返回用户配置的 CAN ID。
uint8_t AP_Fly_Wheel_Leg_DamiaoCAN::motor_id(uint8_t motor_index) const
{
    if (motor_index == 0) {
        return MAX(1, (int)_params.left_id.get());
    }
    return MAX(1, (int)_params.right_id.get());
}

// 发送达妙电机特殊命令帧，用于使能和失能。
bool AP_Fly_Wheel_Leg_DamiaoCAN::send_special(uint8_t id, SpecialCommand cmd)
{
    uint8_t          payload[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, (uint8_t)cmd };
    AP_HAL::CANFrame frame(id & AP_HAL::CANFrame::MaskStdID, payload, sizeof(payload));
    return write_frame(frame, 10000);
}

// 按达妙速度模式协议发送一帧速度命令：
// 帧 ID = 电机 CAN ID + 0x200，数据区 D[0..3] = float 速度目标的小端字节序。
bool AP_Fly_Wheel_Leg_DamiaoCAN::send_speed_for_index(uint8_t motor_index, float velocity_rad_s)
{
    const float vel_limit    = MAX(0.01f, _params.vel_max.get());
    const float velocity_cmd = constrain_float(velocity_rad_s, -vel_limit, vel_limit);
    uint8_t     payload[4] {};
    static_assert(sizeof(float) == 4, "Damiao speed frame requires 32-bit float");
    memcpy(payload, &velocity_cmd, sizeof(float));

    const uint16_t   frame_id = (uint16_t)motor_id(motor_index) + 0x200U;
    AP_HAL::CANFrame frame(frame_id & AP_HAL::CANFrame::MaskStdID, payload, sizeof(payload));
    return write_frame(frame, 10000);
}

// 将量化反馈中的无符号整数还原为浮点值。
float AP_Fly_Wheel_Leg_DamiaoCAN::uint_to_float(uint32_t value, float value_min, float value_max, uint8_t bits)
{
    const float span = value_max - value_min;
    if (bits == 0 || span <= 0.0f) {
        return value_min;
    }
    const uint32_t max_int = (1U << bits) - 1U;
    return ((float)value * span / (float)max_int) + value_min;
}

// 确保左右轮电机已经发送过 Enable 命令；未使能时先统一使能一次。
bool AP_Fly_Wheel_Leg_DamiaoCAN::ensure_enabled()
{
    if (_motors_enabled) {
        return true;
    }

    _motors_enabled = send_special(motor_id(0), SpecialCommand::Enable) && send_special(motor_id(1), SpecialCommand::Enable);
    if (_motors_enabled) {
        hal.scheduler->delay_microseconds(2000);
    }
    return _motors_enabled;
}

// 对左右轮同时发送速度模式命令，供当前轮部速度协议控制使用。
// 每次发送前检查电机状态：反馈超时、失能或报故障时自动清错并重新使能，
// 避免电机掉电复位或进入保护后一直不响应速度命令。
bool AP_Fly_Wheel_Leg_DamiaoCAN::send_speed(float left_velocity_rad_s, float right_velocity_rad_s)
{
    if (!ensure_enabled()) {
        return false;
    }
    const uint32_t now_ms = AP_HAL::millis();
    for (uint8_t i = 0; i < motor_count; i++) {
        recover_if_needed(i, now_ms);
    }
    const bool left_ok  = send_speed_for_index(0, left_velocity_rad_s);
    const bool right_ok = send_speed_for_index(1, right_velocity_rad_s);
    return left_ok && right_ok;
}

// 单个电机的自动恢复：按 RECOVER_INTERVAL_MS 限频，故障态先发清错再发使能。
void AP_Fly_Wheel_Leg_DamiaoCAN::recover_if_needed(uint8_t motor_index, uint32_t now_ms)
{
    if (motor_ok(motor_index)) {
        return;
    }
    if (now_ms - _last_recover_ms[motor_index] < RECOVER_INTERVAL_MS) {
        return;
    }
    _last_recover_ms[motor_index] = now_ms;

    const uint8_t status = get_status(motor_index);
    const uint8_t id     = motor_id(motor_index);
    if (status != STATUS_UNKNOWN && status >= STATUS_FAULT_MIN) {
        send_special(id, SpecialCommand::ClearError);
    }
    send_special(id, SpecialCommand::Enable);
    if (_recover_count[motor_index] < UINT16_MAX) {
        _recover_count[motor_index]++;
    }
}

// 停止电机输出：先发零速度，再发送 Disable 命令，并清除本地使能状态。
void AP_Fly_Wheel_Leg_DamiaoCAN::stop()
{
    if (!_motors_enabled) {
        return;
    }

    send_speed_for_index(0, 0.0f);
    send_speed_for_index(1, 0.0f);
    send_special(motor_id(0), SpecialCommand::Disable);
    send_special(motor_id(1), SpecialCommand::Disable);
    _motors_enabled = false;
}

// 判断指定电机的反馈是否健康，即是否收到过报文且距离最近一次反馈未超时。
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

// 读取指定电机最近一次反馈的转速，单位 rad/s。
float AP_Fly_Wheel_Leg_DamiaoCAN::get_velocity(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return 0.0f;
    }
    WITH_SEMAPHORE(_state_sem);
    return _state[motor_index].velocity_rad_s;
}

// 读取指定电机最近一次反馈的输出扭矩，单位 N·m。
float AP_Fly_Wheel_Leg_DamiaoCAN::get_torque(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return 0.0f;
    }
    WITH_SEMAPHORE(_state_sem);
    return _state[motor_index].torque_nm;
}

// 处理收到的达妙反馈帧。
// 反馈帧格式：D[0]=ID|ERR<<4, D[1..2]=POS[15:0], D[3]=VEL[11:4],
// D[4]=VEL[3:0]|T[11:8], D[5]=T[7:0], D[6]=T_MOS, D[7]=T_Rotor。
// 这里提取状态码、速度和扭矩并刷新最近更新时间。
void AP_Fly_Wheel_Leg_DamiaoCAN::handle_frame(AP_HAL::CANFrame& frame)
{
    if (frame.dlc < 6 || frame.isExtended() || frame.isErrorFrame() || frame.isRemoteTransmissionRequest()) {
        return;
    }

    const uint16_t frame_id    = frame.id & AP_HAL::CANFrame::MaskStdID;
    const uint8_t  feedback_id = frame.data[0] & 0x0F;
    int8_t         motor_index = -1;
    for (uint8_t i = 0; i < motor_count; i++) {
        if (frame_id == motor_id(i) || feedback_id == motor_id(i)) {
            motor_index = i;
            break;
        }
    }
    if (motor_index < 0) {
        return;
    }

    const float    vel_max    = MAX(0.01f, _params.vel_max.get());
    const uint32_t vel_u      = ((uint32_t)frame.data[3] << 4) | (frame.data[4] >> 4);
    // 扭矩 12 位量化：高 4 位在 D[4] 低半字节，低 8 位在 D[5]，量程 ±FWL_DM_T_MX。
    const float    torque_max = MAX(0.01f, _params.torque_max.get());
    const uint32_t torque_u   = (((uint32_t)frame.data[4] & 0x0FU) << 8) | frame.data[5];

    WITH_SEMAPHORE(_state_sem);
    _state[motor_index].velocity_rad_s = uint_to_float(vel_u, -vel_max, vel_max, 12);
    _state[motor_index].torque_nm      = uint_to_float(torque_u, -torque_max, torque_max, 12);
    _state[motor_index].status         = frame.data[0] >> 4;
    _state[motor_index].last_update_ms = AP_HAL::millis();
    _state[motor_index].seen           = true;
}

// 读取指定电机最近一次反馈的状态码；反馈超时视为未知。
uint8_t AP_Fly_Wheel_Leg_DamiaoCAN::get_status(uint8_t motor_index) const
{
    if (motor_index >= motor_count || !healthy(motor_index)) {
        return STATUS_UNKNOWN;
    }
    WITH_SEMAPHORE(_state_sem);
    return _state[motor_index].status;
}

bool AP_Fly_Wheel_Leg_DamiaoCAN::motor_ok(uint8_t motor_index) const
{
    return get_status(motor_index) == STATUS_ENABLED;
}

uint16_t AP_Fly_Wheel_Leg_DamiaoCAN::recover_count(uint8_t motor_index) const
{
    if (motor_index >= motor_count) {
        return 0;
    }
    return _recover_count[motor_index];
}

#endif // HAL_MAX_CAN_PROTOCOL_DRIVERS
