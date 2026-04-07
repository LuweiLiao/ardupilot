#pragma once

#include "AP_Fly_Wheel_Leg_Param.h"

#if HAL_MAX_CAN_PROTOCOL_DRIVERS

#include <AP_CANManager/AP_CANSensor.h>

class AP_Fly_Wheel_Leg_DamiaoCAN : public CANSensor
{
public:
    struct MotorState {
        float position_rad = 0.0f;
        float velocity_rad_s = 0.0f;
        float torque_nm = 0.0f;
        uint32_t last_update_ms = 0;
        bool seen = false;
    };

    explicit AP_Fly_Wheel_Leg_DamiaoCAN(const AP_Fly_Wheel_Leg_Damiao_Params &params);

    void begin();
    void handle_frame(AP_HAL::CANFrame &frame) override;

    bool send_torque(float left_torque_nm, float right_torque_nm);
    bool send_torque_openloop(float left_torque_nm, float right_torque_nm);
    void stop();

    bool healthy(uint8_t motor_index) const;
    float get_velocity(uint8_t motor_index) const;
    float get_position(uint8_t motor_index) const;
    float get_torque(uint8_t motor_index) const;

private:
    static constexpr uint8_t motor_count = 2;

    enum class SpecialCommand : uint8_t {
        Enable = 0xFC,
        Disable = 0xFD,
        Zero = 0xFE,
    };

    uint8_t motor_id(uint8_t motor_index) const;
    bool ensure_enabled();
    bool send_special(uint8_t motor_id, SpecialCommand cmd);
    bool send_mit_command(uint8_t motor_id, float position_rad, float velocity_rad_s,
                          float kp, float kd, float torque_nm);
    bool send_torque_for_index(uint8_t motor_index, float torque_nm);
    bool send_torque_for_index_openloop(uint8_t motor_index, float torque_nm);
    static uint32_t float_to_uint(float value, float value_min, float value_max, uint8_t bits);
    static float uint_to_float(uint32_t value, float value_min, float value_max, uint8_t bits);

    const AP_Fly_Wheel_Leg_Damiao_Params &_params;
    mutable HAL_Semaphore _state_sem;
    MotorState _state[motor_count];
    bool _started = false;
    bool _motors_enabled = false;
};

#endif // HAL_MAX_CAN_PROTOCOL_DRIVERS
