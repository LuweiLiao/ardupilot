#pragma once

#include "AP_VESC_CAN_config.h"

#if AP_VESC_CAN_ENABLED

#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>

class AP_LKJoint_Driver;
class AP_MotorsTri_M22;

class AP_VESC_CAN
#if HAL_WITH_ESC_TELEM
    : public AP_ESC_Telem_Backend
#endif
{
public:
    AP_VESC_CAN();
    CLASS_NO_COPY(AP_VESC_CAN);

    static const AP_Param::GroupInfo var_info[];
    static AP_VESC_CAN *get_singleton() { return _singleton; }

    void init(AP_LKJoint_Driver *driver);
    void set_motors(const AP_MotorsTri_M22 *motors) { _motors = motors; }
    void update();
    bool pre_arm_check(char *fail_msg, uint8_t fail_msg_len) const;

    // Thread-safe rear VESC telemetry snapshot (returns false if not registered)
    bool get_rear_telem(float &signed_rpm, float &cmd_duty, float &meas_duty, bool &healthy) const;

private:
    void handle_frame(const AP_HAL::CANFrame &frame);
    bool get_tx_frame(AP_HAL::CANFrame &frame, uint32_t &interval_us);
    bool status1_fresh(uint32_t now_ms) const; // caller holds _sem

    static AP_VESC_CAN *_singleton;
    static constexpr uint8_t ESC_INDEX = 4;
    static constexpr uint32_t STATUS_TIMEOUT_MS = 500;

    AP_Int16 _id;
    AP_Int8 _reverse;
    AP_Float _max_duty;
    AP_Int16 _timeout_ms;
    AP_Int16 _rate_hz;
    AP_Int8 _pole_pairs;

    const AP_MotorsTri_M22 *_motors;
    int16_t _can_id;
    bool _registered;
    bool _reported_loss;
    bool _reported_output_fault;
    bool _logged_unhealthy;
    uint32_t _output_fault_start_ms;

    // The main loop publishes the command, and the CAN transmit thread applies its age limit.
    // The CAN receive thread updates the telemetry used by the arming checks.
    mutable HAL_Semaphore _sem;
    float _cmd_duty;
    uint32_t _cmd_update_ms;
    uint32_t _status1_ms;
    float _status1_signed_rpm;
    int16_t _status1_current_da;
    int16_t _status1_duty_milli;
    uint32_t _last_log_ms;
    bool _have_status1;
    bool _have_status4;
    bool _have_status5;
    int16_t _fet_temp_ddeg;
    int16_t _input_voltage_dv;
};

namespace AP {
    AP_VESC_CAN *vesc_can();
}

#endif // AP_VESC_CAN_ENABLED
