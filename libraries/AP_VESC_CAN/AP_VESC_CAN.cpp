#include "AP_VESC_CAN.h"

#if AP_VESC_CAN_ENABLED

#include <AP_HAL/utility/sparse-endian.h>
#include <AP_LKJoint/AP_LKJoint.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_MotorsTri_M22.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL& hal;

namespace {
constexpr uint8_t SET_DUTY = 0;
constexpr uint8_t SET_CURRENT = 1;
constexpr uint8_t STATUS1 = 9;
constexpr uint8_t STATUS4 = 16;
constexpr uint8_t STATUS5 = 27;
constexpr uint32_t STATUS1_FRESH_MS = 50U; // 2.5 periods at 50 Hz
constexpr float OUTPUT_FAULT_CMD_DUTY = 0.10f;
constexpr int16_t OUTPUT_FAULT_MIN_CURRENT_DA = 3;
constexpr int16_t OUTPUT_FAULT_MIN_DUTY_MILLI = 10;
constexpr uint32_t OUTPUT_FAULT_MS = 80U;

bool output_allowed()
{
    return hal.util->get_soft_armed() &&
           hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED &&
           !SRV_Channels::get_emergency_stop();
}
}

AP_VESC_CAN *AP_VESC_CAN::_singleton;

const AP_Param::GroupInfo AP_VESC_CAN::var_info[] = {
    // @Param: ID
    // @DisplayName: Rear VESC CAN ID
    // @Description: Node ID of the rear VESC on the joint CAN bus. Set to -1 to disable.
    // @Range: -1 253
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("ID", 1, AP_VESC_CAN, _id, -1),

    // @Param: REV
    // @DisplayName: Rear VESC reverse direction
    // @Description: Reverse the sign of the duty command sent to the rear VESC.
    // @Values: 0:Normal,1:Reversed
    // @User: Advanced
    AP_GROUPINFO("REV", 2, AP_VESC_CAN, _reverse, 0),

    // @Param: MAX
    // @DisplayName: Rear VESC maximum duty
    // @Description: Duty cycle at full-scale rear motor command. A 100% rear thrust command maps to this duty magnitude.
    // @Range: 0.05 0.95
    // @User: Advanced
    AP_GROUPINFO("MAX", 3, AP_VESC_CAN, _max_duty, 0.95f),

    // @Param: TO_MS
    // @DisplayName: Rear VESC command timeout
    // @Description: Maximum age of the motor output command before sending zero current.
    // @Units: ms
    // @Range: 20 500
    // @User: Advanced
    AP_GROUPINFO("TO_MS", 4, AP_VESC_CAN, _timeout_ms, 100),

    // @Param: RATE
    // @DisplayName: Rear VESC command rate
    // @Description: Frequency of CAN commands to the rear VESC.
    // @Units: Hz
    // @Range: 20 250
    // @User: Advanced
    AP_GROUPINFO("RATE", 5, AP_VESC_CAN, _rate_hz, 100),

    // @Param: POLES
    // @DisplayName: Rear motor pole pairs
    // @Description: Number of magnetic pole pairs used to convert electrical RPM to mechanical RPM.
    // @Range: 1 127
    // @User: Advanced
    AP_GROUPINFO("POLES", 6, AP_VESC_CAN, _pole_pairs, 7),

    AP_GROUPEND
};

AP_VESC_CAN::AP_VESC_CAN()
{
    AP_Param::setup_object_defaults(this, var_info);
    _singleton = this;
}

void AP_VESC_CAN::init(AP_LKJoint_Driver *driver)
{
    _can_id = _id.get();
    if (_can_id < 0 || _can_id > 253 || driver == nullptr) {
        return;
    }
    _registered = driver->register_ext_handler(
        FUNCTOR_BIND_MEMBER(&AP_VESC_CAN::handle_frame, void, const AP_HAL::CANFrame &),
        FUNCTOR_BIND_MEMBER(&AP_VESC_CAN::get_tx_frame, bool, AP_HAL::CANFrame &, uint32_t &));
}

void AP_VESC_CAN::update()
{
    if (!_registered) {
        return;
    }

    const bool armed = hal.util->get_soft_armed();
    const bool assigned = SRV_Channels::function_assigned(SRV_Channel::k_motor5);
    uint16_t pwm;
    const bool has_pwm = SRV_Channels::get_output_pwm(SRV_Channel::k_motor5, pwm);
    const int16_t pwm_min = _motors != nullptr ? _motors->get_pwm_output_min() : 1000;
    const int16_t pwm_max = _motors != nullptr ? _motors->get_pwm_output_max() : 2000;
    const int16_t mid = (int32_t(pwm_min) + pwm_max) / 2;
    float duty = 0.0f;
    if (output_allowed() && assigned && has_pwm && _motors != nullptr &&
        _motors->rear_reversible() && _motors->get_interlock() &&
        pwm_min < mid && mid < pwm_max && int32_t(pwm) >= pwm_min && int32_t(pwm) <= pwm_max &&
        (_motors->get_spool_state() != AP_Motors::SpoolState::SHUT_DOWN ||
         (int32_t(pwm) > mid && _motors->rear_motor_test_active(pwm)))) {
        const int16_t delta = int16_t(pwm) - mid;
        if (abs(delta) >= 3) {
            const float half_range = delta > 0 ? pwm_max - mid : mid - pwm_min;
            const float limit = constrain_float(_max_duty.get(), 0.05f, 0.95f);
            const float direction = _reverse.get() != 0 ? -1.0f : 1.0f;
            const float norm = constrain_float(float(delta) / half_range, -1.0f, 1.0f);
            duty = constrain_float(direction * limit * norm, -limit, limit);
        }
    }

    uint32_t now_ms;
    bool online;
    uint32_t status1_ms;
    int16_t current_da;
    int16_t duty_milli;
    {
        WITH_SEMAPHORE(_sem);
        now_ms = AP_HAL::millis();
        _cmd_update_ms = now_ms;
        _cmd_duty = duty;
        online = status1_fresh(now_ms);
        status1_ms = _status1_ms;
        current_da = _status1_current_da;
        duty_milli = _status1_duty_milli;
    }
    const bool sample_fresh = online && (now_ms - status1_ms <= STATUS1_FRESH_MS);

    // The rear motor supplies pitch torque. Report telemetry loss without commanding a mode change.
    if (armed && !online && !_reported_loss) {
        _reported_loss = true;
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC: rear ESC %d STATUS1 lost", int(_can_id));
    } else if (_reported_loss && online) {
        _reported_loss = false;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VESC: rear ESC %d STATUS1 restored", int(_can_id));
    } else if (!armed) {
        _reported_loss = false;
    }

    if (!armed || !sample_fresh || _motors == nullptr ||
        _motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN ||
        fabsf(duty) <= OUTPUT_FAULT_CMD_DUTY) {
        _output_fault_start_ms = 0;
        if (!armed) {
            _reported_output_fault = false;
        }
    } else if (abs(current_da) >= OUTPUT_FAULT_MIN_CURRENT_DA &&
               abs(duty_milli) >= OUTPUT_FAULT_MIN_DUTY_MILLI) {
        _output_fault_start_ms = 0;
        if (_reported_output_fault) {
            _reported_output_fault = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VESC: rear ESC %d output fault cleared", int(_can_id));
        }
    } else if (_output_fault_start_ms == 0) {
        // A coasting motor can still report duty after the ESC has cut motor current.
        _output_fault_start_ms = now_ms;
    } else if (!_reported_output_fault && now_ms - _output_fault_start_ms >= OUTPUT_FAULT_MS) {
        _reported_output_fault = true;
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC: rear ESC %d output fault", int(_can_id));
    }

    const bool any_fault = _reported_loss || _reported_output_fault;
    if (armed && any_fault && !_logged_unhealthy) {
        _logged_unhealthy = true;
#if HAL_LOGGING_ENABLED
        AP::logger().Write_Error(LogErrorSubsystem::THRUST_LOSS_CHECK, LogErrorCode::UNHEALTHY);
#endif
    } else if (armed && !any_fault && _logged_unhealthy) {
        _logged_unhealthy = false;
#if HAL_LOGGING_ENABLED
        AP::logger().Write_Error(LogErrorSubsystem::THRUST_LOSS_CHECK, LogErrorCode::ERROR_RESOLVED);
#endif
    } else if (!armed) {
        _logged_unhealthy = false;
    }

#if HAL_LOGGING_ENABLED
    if (now_ms - _last_log_ms >= 50U) {
        _last_log_ms = now_ms;
        float s_rpm = 0.0f;
        float m_duty = 0.0f;
        float curr_a = 0.0f;
        float temp_c = 0.0f;
        float volt_v = 0.0f;
        uint8_t st_flags = 0;
        {
            WITH_SEMAPHORE(_sem);
            s_rpm = _status1_signed_rpm;
            m_duty = _status1_duty_milli * 0.001f;
            curr_a = _status1_current_da * 0.1f;
            temp_c = _fet_temp_ddeg * 0.1f;
            volt_v = _input_voltage_dv * 0.1f;
            if (online) { st_flags |= (1U << 0); }
            if (status1_fresh(now_ms)) { st_flags |= (1U << 1); }
            if (_reported_output_fault) { st_flags |= (1U << 2); }
        }
        // @LoggerMessage: M22V
        // @Description: M22 rear VESC CAN telemetry with signed RPM
        // @Field: TimeUS: Time since system startup
        // @Field: RPM: Signed mechanical RPM (negative = reverse)
        // @Field: CDty: Commanded duty cycle (-1..1)
        // @Field: MDty: Measured duty cycle (-1..1)
        // @Field: Curr: Motor current from STATUS1 (A)
        // @Field: Temp: FET temperature (degC)
        // @Field: Volt: Input voltage (V)
        // @Field: St: Bitmask: bit0=online, bit1=status1_fresh, bit2=output_fault
        AP::logger().WriteStreaming("M22V", "TimeUS,RPM,CDty,MDty,Curr,Temp,Volt,St", "QffffffB",
                                    AP_HAL::micros64(), s_rpm, duty, m_duty, curr_a, temp_c, volt_v, st_flags);
    }
#endif
}

bool AP_VESC_CAN::get_rear_telem(float &signed_rpm, float &cmd_duty, float &meas_duty, bool &healthy) const
{
    if (!_registered) {
        return false;
    }
    WITH_SEMAPHORE(_sem);
    const uint32_t now_ms = AP_HAL::millis();
    signed_rpm = _status1_signed_rpm;
    cmd_duty = _cmd_duty;
    meas_duty = _status1_duty_milli * 0.001f;
    healthy = _have_status1 && (now_ms - _status1_ms <= STATUS_TIMEOUT_MS) && !_reported_output_fault;
    return true;
}

bool AP_VESC_CAN::get_tx_frame(AP_HAL::CANFrame &frame, uint32_t &interval_us)
{
    const uint16_t rate = constrain_int16(_rate_hz.get(), 20, 250);
    interval_us = (1000000U + rate - 1U) / rate;
    const uint16_t timeout_ms = constrain_int16(_timeout_ms.get(), 20, 500);
    float duty = 0.0f;
    {
        WITH_SEMAPHORE(_sem);
        if (AP_HAL::millis() - _cmd_update_ms <= timeout_ms) {
            duty = _cmd_duty;
        }
    }
    // Safety and arming can change between two motor output updates.
    const int32_t scaled = output_allowed() ? lrintf(duty * 100000.0f) : 0;
    const uint8_t packet = scaled != 0 ? SET_DUTY : SET_CURRENT;
    uint8_t payload[4];
    put_be32_ptr(payload, uint32_t(scaled));
    const uint32_t id = AP_HAL::CANFrame::FlagEFF | (uint32_t(packet) << 8) | uint32_t(_can_id);
    frame = AP_HAL::CANFrame(id, payload, sizeof(payload), false);
    return true;
}

void AP_VESC_CAN::handle_frame(const AP_HAL::CANFrame &frame)
{
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
    if ((id & 0xffU) != uint32_t(_can_id)) {
        return;
    }

#if HAL_WITH_ESC_TELEM
    TelemetryData telemetry {};
    uint16_t telemetry_mask = 0;
#endif
    switch (id >> 8) {
    case STATUS1: {
        if (frame.dlc != 8) {
            return;
        }
        const float signed_rpm = float(int32_t(be32toh_ptr(frame.data))) / MAX(1, _pole_pairs.get());
        {
            WITH_SEMAPHORE(_sem);
            _status1_ms = AP_HAL::millis();
            _have_status1 = true;
            _status1_signed_rpm = signed_rpm;
            _status1_current_da = int16_t(be16toh_ptr(&frame.data[4]));
            _status1_duty_milli = int16_t(be16toh_ptr(&frame.data[6]));
        }
#if HAL_WITH_ESC_TELEM
        // The notch filter needs rotational speed in both directions.
        update_rpm(ESC_INDEX, fabsf(signed_rpm));
#endif
        return;
    }

    case STATUS4: {
        if (frame.dlc != 8) {
            return;
        }
        const int16_t temp = int16_t(be16toh_ptr(frame.data));
        {
            WITH_SEMAPHORE(_sem);
            _fet_temp_ddeg = temp;
            _have_status4 = true;
        }
#if HAL_WITH_ESC_TELEM
        telemetry.temperature_cdeg = constrain_int32(int32_t(temp) * 10, INT16_MIN, INT16_MAX);
        // STATUS4 reports DC input current, which the battery monitor can use.
        telemetry.current = int16_t(be16toh_ptr(&frame.data[4])) * 0.1f;
        telemetry_mask = TelemetryType::TEMPERATURE | TelemetryType::CURRENT;
#endif
        break;
    }

    case STATUS5: {
        if (frame.dlc < 6 || frame.dlc > 8) {
            return;
        }
        const int16_t voltage = int16_t(be16toh_ptr(&frame.data[4]));
        {
            WITH_SEMAPHORE(_sem);
            _input_voltage_dv = voltage;
            _have_status5 = true;
        }
#if HAL_WITH_ESC_TELEM
        telemetry.voltage = voltage * 0.1f;
        telemetry_mask = TelemetryType::VOLTAGE;
#endif
        break;
    }

    default:
        return;
    }
#if HAL_WITH_ESC_TELEM
    update_telem_data(ESC_INDEX, telemetry, telemetry_mask);
#endif
}

bool AP_VESC_CAN::status1_fresh(uint32_t now_ms) const
{
    return _have_status1 && now_ms - _status1_ms < STATUS_TIMEOUT_MS;
}

bool AP_VESC_CAN::pre_arm_check(char *fail_msg, uint8_t fail_msg_len) const
{
    const char *reason;
    if (_id.get() < -1 || _id.get() > 253) {
        reason = "invalid CAN ID";
    } else if (_id.get() != _can_id) {
        reason = "reboot after changing VESC_ID";
    } else if (_can_id == -1) {
        return true;
    } else if (!_registered) {
        reason = "joint CAN bus unavailable";
    } else if (!SRV_Channels::function_assigned(SRV_Channel::k_motor5)) {
        reason = "Motor5 not assigned";
    } else if (_motors == nullptr || !_motors->rear_reversible()) {
        reason = "M22 MOT_REAR_REV required";
    } else {
        WITH_SEMAPHORE(_sem);
        if (!status1_fresh(AP_HAL::millis())) {
            reason = "no recent STATUS1";
        } else if (_have_status4 && (_fet_temp_ddeg < -400 || _fet_temp_ddeg >= 850)) {
            reason = "FET temperature out of range";
        } else if (_have_status5 && _input_voltage_dv <= 0) {
            reason = "invalid input voltage";
        } else {
            return true;
        }
    }
    hal.util->snprintf(fail_msg, fail_msg_len, "VESC: %s", reason);
    return false;
}

AP_VESC_CAN *AP::vesc_can()
{
    return AP_VESC_CAN::get_singleton();
}

#endif // AP_VESC_CAN_ENABLED
