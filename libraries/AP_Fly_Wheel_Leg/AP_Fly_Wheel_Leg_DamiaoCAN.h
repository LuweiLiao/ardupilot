#pragma once

#include "AP_Fly_Wheel_Leg_Param.h"

#if HAL_MAX_CAN_PROTOCOL_DRIVERS

# include <AP_CANManager/AP_CANSensor.h>

class AP_Fly_Wheel_Leg_DamiaoCAN : public CANSensor {
public:
    // 反馈帧 D[0] 高 4 位的电机状态码（达妙协议定义）
    static constexpr uint8_t STATUS_DISABLED = 0x0;  // 失能
    static constexpr uint8_t STATUS_ENABLED  = 0x1;  // 使能
    static constexpr uint8_t STATUS_FAULT_MIN = 0x8; // 8=过压 9=欠压 A=过流 B=MOS过温 C=线圈过温 D=通讯丢失 E=过载
    static constexpr uint8_t STATUS_UNKNOWN  = 0xFF; // 尚未收到反馈

    struct MotorState {
        float    velocity_rad_s = 0.0f;
        float    torque_nm      = 0.0f;
        uint32_t last_update_ms = 0;
        uint8_t  status         = STATUS_UNKNOWN;
        bool     seen           = false;
    };

    explicit AP_Fly_Wheel_Leg_DamiaoCAN(const AP_Fly_Wheel_Leg_Damiao_Params& params);

    void begin();
    void handle_frame(AP_HAL::CANFrame& frame) override;

    bool send_speed(float left_velocity_rad_s, float right_velocity_rad_s);
    void stop();

    bool    healthy(uint8_t motor_index) const;
    float   get_velocity(uint8_t motor_index) const;
    float   get_torque(uint8_t motor_index) const;
    uint8_t get_status(uint8_t motor_index) const;
    // 反馈未超时且状态码为使能，才认为电机在正常执行命令
    bool    motor_ok(uint8_t motor_index) const;
    // 累计自动恢复（清错/重新使能）次数，用于日志和地面站诊断
    uint16_t recover_count(uint8_t motor_index) const;

private:
    static constexpr uint8_t  motor_count         = 2;
    static constexpr uint32_t RECOVER_INTERVAL_MS = 100;

    enum class SpecialCommand : uint8_t {
        ClearError = 0xFB,
        Enable     = 0xFC,
        Disable    = 0xFD,
    };

    uint8_t      motor_id(uint8_t motor_index) const;
    bool         ensure_enabled();
    void         recover_if_needed(uint8_t motor_index, uint32_t now_ms);
    bool         send_special(uint8_t motor_id, SpecialCommand cmd);
    bool         send_speed_for_index(uint8_t motor_index, float velocity_rad_s);
    static float uint_to_float(uint32_t value, float value_min, float value_max, uint8_t bits);

    const AP_Fly_Wheel_Leg_Damiao_Params& _params;
    mutable HAL_Semaphore                 _state_sem;
    MotorState                            _state[motor_count];
    uint32_t                              _last_recover_ms[motor_count] {};
    uint16_t                              _recover_count[motor_count] {};
    bool                                  _started        = false;
    bool                                  _motors_enabled = false;
};

#endif // HAL_MAX_CAN_PROTOCOL_DRIVERS
