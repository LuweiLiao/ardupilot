#include "Copter.h"

#if AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)

// Send a GCS warning message at most once per second.
static void throttled_warn(uint32_t &last_ms, const char *msg)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_ms >= 1000U) {
        last_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_WARNING, "%s", msg);
    }
}

void Copter::tritilt_update()
{
    using State = TriTiltState::State;

    // Early exit: only run for TriTilt frames with tilt enabled
    const auto ft = (AP_Motors::motor_frame_type)g.frame_type.get();
    if ((AP_Motors::motor_frame_class)g2.frame_class.get() != AP_Motors::MOTOR_FRAME_TRI ||
        (ft != AP_Motors::MOTOR_FRAME_TYPE_TRI_TILT && ft != AP_Motors::MOTOR_FRAME_TYPE_QUAD_TILT && ft != AP_Motors::MOTOR_FRAME_TYPE_TRI_M22) ||
        !motors->get_tilt_enable()) {
        return;
    }

    // Read RC inputs
    RC_Channel *pitch_ctrl_ch  = rc().find_channel_for_option(RC_Channel::AUX_FUNC::TRITILT_PITCH_CTRL);
    RC_Channel *return_zero_ch = rc().find_channel_for_option(RC_Channel::AUX_FUNC::TRITILT_RETURN_TO_ZERO);
    const uint16_t pwm_return_zero = (return_zero_ch != nullptr) ? return_zero_ch->get_radio_in() : 0U;

    const uint32_t now_ms = AP_HAL::millis();
    const float    dt     = G_Dt;

    // Normalised pitch stick: 0.0 in deadzone, ±1.0 at full deflection.
    // norm_input_dz() respects RC calibration, trim and deadzone parameters.
    const float pitch_norm = (pitch_ctrl_ch != nullptr) ? pitch_ctrl_ch->norm_input_dz() : 0.0f;

    // Derived booleans
    const bool pitch_ctrl_valid    = (pitch_ctrl_ch != nullptr) && (uint16_t)pitch_ctrl_ch->get_radio_in() >= 900U;
    const bool pitch_in_mid_dz     = pitch_ctrl_valid && is_zero(pitch_norm);
    const bool pitch_manual_active = pitch_ctrl_valid && !is_zero(pitch_norm);
    const bool return_zero_valid   = (pwm_return_zero >= 900U && pwm_return_zero <= 2100U);
    const bool return_zero_is_low  = return_zero_valid && (pwm_return_zero < 1500U);
    const bool rtz_trigger         = return_zero_valid && (pwm_return_zero > 1800U && pwm_return_zero < 2100U);
    // Invalid signal or switch low both reset RTZ
    const bool rtz_reset           = !return_zero_valid || (pwm_return_zero < 1500U);

    // Clear RTZ-needs-reset latch as soon as the switch goes back low
    if (rtz_reset) {
        _tritilt.rtz_needs_reset = false;
    }

    // Angle limits
    const float max_pitch_off = MIN(MAX(0.0f, motors->get_tilt_max_deg()), 90.0f);
    const float min_pitch_off = -max_pitch_off;

    float& pitch_off_deg = _tritilt.pitch_off_deg;
    float  pitch_rate    = 0.0f;

    // -----------------------------------------------------------------------
    // MAVLink command pre-processing
    //   Lowest priority: only accepted when RTZ low + stick centred +
    //   current state is HOLD, IDLE or GOTO_TARGET.
    // -----------------------------------------------------------------------
    if (_tritilt.cmd_pending) {
        _tritilt.cmd_pending = false;
        if (return_zero_is_low && pitch_in_mid_dz &&
            (_tritilt.state == State::HOLD || _tritilt.state == State::IDLE ||
             _tritilt.state == State::GOTO_TARGET)) {
            _tritilt.state = State::GOTO_TARGET;
        }
    }

    // -----------------------------------------------------------------------
    // Global preemption (checked every frame, priority high → low)
    //   0. RC lost          → RTZ_ACTIVE  (safety fallback)
    //   1. RTZ switch high  → RTZ_WAIT    (overrides MANUAL & GOTO_TARGET)
    //   2. Stick deflected  → MANUAL      (overrides GOTO_TARGET; needs RTZ low)
    // -----------------------------------------------------------------------
    if (!pitch_ctrl_valid) {
        if (_tritilt.state != State::IDLE) {
            _tritilt.state = State::RTZ_ACTIVE;
        }
    } else if (rtz_trigger && !_tritilt.rtz_needs_reset) {
        if (_tritilt.state == State::MANUAL || _tritilt.state == State::GOTO_TARGET) {
            _tritilt.state = State::RTZ_WAIT;
        }
    } else if (pitch_manual_active && _tritilt.pitch_stick_armed && return_zero_is_low) {
        if (_tritilt.state == State::GOTO_TARGET) {
            _tritilt.state = State::MANUAL;
        }
    }

    // -----------------------------------------------------------------------
    // FSM: state transitions + rate output
    // -----------------------------------------------------------------------
    switch (_tritilt.state) {

    case State::IDLE:
        if (pitch_ctrl_valid) {
            if (pitch_in_mid_dz) {
                _tritilt.pitch_stick_armed = true;
            }
            _tritilt.state = State::HOLD;
        }
        break;

    case State::HOLD:
        if (!pitch_ctrl_valid) {
            _tritilt.state = State::IDLE;
        } else if (rtz_trigger && !_tritilt.rtz_needs_reset) {
            _tritilt.state = State::RTZ_WAIT;
        } else if (pitch_manual_active) {
            if (!_tritilt.pitch_stick_armed) {
                throttled_warn(_tritilt.warn_stick_not_armed_ms,
                               "Tilt servo center pitch stick to enable");
            } else if (return_zero_is_low) {
                _tritilt.state = State::MANUAL;
            } else {
                throttled_warn(_tritilt.warn_switch_low_ms,
                               "Tilt servo lower return switch for manual pitch");
            }
        } else if (pitch_in_mid_dz) {
            _tritilt.pitch_stick_armed = true;
        }
        break;

    case State::MANUAL:
        if (!pitch_manual_active) {
            _tritilt.state = State::HOLD;
        } else if (!return_zero_is_low) {
            throttled_warn(_tritilt.warn_switch_low_ms,
                           "Tilt servo lower return switch for manual pitch");
        } else {
            pitch_rate = pitch_norm * _tritilt.rate_max.get();
        }
        break;

    case State::RTZ_WAIT:
        if (rtz_reset) {
            _tritilt.state = State::HOLD;
            gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo return to zero cancelled");
            _tritilt.warn_center_stick_ms = 0;
        } else if (pitch_in_mid_dz) {
            _tritilt.state = State::RTZ_ACTIVE;
            gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo returning to zero");
            _tritilt.warn_center_stick_ms = 0;
        } else {
            throttled_warn(_tritilt.warn_center_stick_ms,
                           "Tilt servo center pitch stick first");
        }
        break;

    case State::RTZ_ACTIVE:
        if (rtz_reset) {
            _tritilt.state = State::HOLD;
            gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo return to zero cancelled");
        } else if (is_zero(pitch_off_deg)) {
            _tritilt.state                  = State::HOLD;
            _tritilt.rtz_needs_reset        = true;
            _tritilt.zero_position_reported = true;
            gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo pitch at zero");
        } else {
            pitch_rate = (pitch_off_deg > 0.0f) ? -_tritilt.rtz_rate.get() : _tritilt.rtz_rate.get();
        }
        break;

    case State::GOTO_TARGET: {
        const float target = constrain_float(_tritilt.cmd_value, min_pitch_off, max_pitch_off);
        const float goto_rate = is_positive(_tritilt.cmd_rate)
                                ? constrain_float(_tritilt.cmd_rate, 0.1f, _tritilt.rate_max.get())
                                : _tritilt.rate_max.get();
        const float err = target - pitch_off_deg;
        if (fabsf(err) <= goto_rate * dt) {
            pitch_off_deg  = target;
            _tritilt.state = State::HOLD;
            _tritilt.zero_position_reported = is_zero(target);
        } else {
            pitch_rate = (err > 0.0f) ? goto_rate : -goto_rate;
        }
        break;
    }
    }

    // -----------------------------------------------------------------------
    // Integrate rate → angle, with clamping and RTZ snap-to-zero
    // -----------------------------------------------------------------------
    if ((pitch_off_deg >= max_pitch_off && pitch_rate > 0.0f) ||
        (pitch_off_deg <= min_pitch_off && pitch_rate < 0.0f)) {
        pitch_rate = 0.0f;
    } else if (_tritilt.state == State::RTZ_ACTIVE && !is_zero(pitch_rate)) {
        const float next = pitch_off_deg + pitch_rate * dt;
        if ((pitch_off_deg > 0.0f && next <= 0.0f) ||
            (pitch_off_deg < 0.0f && next >= 0.0f)) {
            // Snap to zero on crossover
            pitch_off_deg = 0.0f;
            pitch_rate    = 0.0f;
        } else {
            pitch_off_deg = constrain_float(next, min_pitch_off, max_pitch_off);
        }
    } else {
        pitch_off_deg += pitch_rate * dt;
        pitch_off_deg  = constrain_float(pitch_off_deg, min_pitch_off, max_pitch_off);
    }

    // -----------------------------------------------------------------------
    // Apply the pitch offset
    //   TTLT_EST=0: rotate INS and compass, the EKF estimates the virtual attitude
    //   TTLT_EST=1 (M22 only): the EKF estimates the true attitude and the offset
    //   is applied as a pitch trim on the AHRS view used by the controllers
    // -----------------------------------------------------------------------
    if (!motors->armed()) {
        _tritilt.est_view = (_tritilt.est_mode.get() == 1) && (ft == AP_Motors::MOTOR_FRAME_TYPE_TRI_M22);
    }
    if (_tritilt.est_view) {
        AP::ins().set_imu_pitch_rot_rate_deg_per_sec(0.0f);
        AP::ins().set_imu_pitch_rot_deg(0.0f);
        AP::compass().set_imu_pitch_rot_deg(0.0f);
        ahrs_view->set_pitch_trim(pitch_off_deg);
        ahrs_view->set_pitch_trim_rate(pitch_rate);
    } else {
        AP::ins().set_imu_pitch_rot_rate_deg_per_sec(pitch_rate);
        AP::ins().set_imu_pitch_rot_deg(pitch_off_deg);
        AP::compass().set_imu_pitch_rot_deg(pitch_off_deg);
        ahrs_view->set_pitch_trim(0.0f);
        ahrs_view->set_pitch_trim_rate(0.0f);
    }

    // 控制系（虚拟系）俯仰和真实俯仰，两种方式下含义相同
    const float pit_rot  = _tritilt.est_view ? ahrs_view->get_pitch_trim() : AP::ins().get_imu_pitch_rot_deg();
    const float pit_ctrl = _tritilt.est_view ? degrees(ahrs_view->get_pitch_rad()) : degrees(ahrs.get_pitch());
    const float pit_true = _tritilt.est_view ? degrees(ahrs.get_pitch()) : pit_ctrl + pit_rot;

    // -----------------------------------------------------------------------
    // Logging (TTLT)
    // -----------------------------------------------------------------------
#if HAL_LOGGING_ENABLED
    Log_Write_TriTilt(pitch_off_deg, pit_rot, pit_ctrl, pit_true, pitch_rate,
                      degrees(ahrs_view->get_gyro().y));
#endif

    // -----------------------------------------------------------------------
    // MAVLink telemetry: PitOff / PitTrue / RTZCh at 5 Hz
    // -----------------------------------------------------------------------
    if (now_ms - _tritilt.named_float_send_ms >= 200U) {
        _tritilt.named_float_send_ms = now_ms;
        gcs().send_named_float("PitOff",  pitch_off_deg);
        gcs().send_named_float("PitTrue", pit_true);
        gcs().send_named_float("RTZCh",   return_zero_is_low ? 0.0f : 1.0f);
    }

#if AP_CONTACT_SENSOR_ENABLED
    // Contact telemetry at 10 Hz.
    if (now_ms - _tritilt.contact_float_send_ms >= 100U) {
        _tritilt.contact_float_send_ms = now_ms;
        const bool contact_healthy = contact_sensor.healthy();
        AP_ContactSensor::ForceSample sample;
        const bool have_sample = contact_sensor.get_force_sample(sample);
        const float contact_g = have_sample ? float(sample.raw_value) : 0.0f;
        const float contact_n = have_sample ? sample.tool_force_n : 0.0f;
        float force_ref_n = mode_impedance.get_force_ref_n();
#if MODE_IMPEDANCE_ATTITUDE_ENABLED
        if (flightmode == &mode_impedance_attitude) {
            force_ref_n = mode_impedance_attitude.get_force_ref_g() * GRAVITY_MSS * 0.001f;
        }
#endif
        gcs().send_named_float("ContactG", contact_g);
        gcs().send_named_float("ForceN", contact_n);
        gcs().send_named_float("ContactOn", contact_healthy ? 1.0f : 0.0f);
        gcs().send_named_float("ForceRef", force_ref_n);
        gcs().send_named_float("ContactCal", float(uint8_t(contact_sensor.calibration_state())));
        gcs().send_named_float("CalAction", float(uint8_t(contact_sensor.calibration_action())));
    }
#endif  // AP_CONTACT_SENSOR_ENABLED

    // -----------------------------------------------------------------------
    // Boundary notifications (one-shot per crossing; flag cleared when condition lifts)
    // -----------------------------------------------------------------------
    const float epsilon        = 0.01f;
    const bool  at_upper_limit = (pitch_off_deg >= max_pitch_off - epsilon);
    const bool  at_lower_limit = (pitch_off_deg <= min_pitch_off + epsilon);
    const bool  at_zero        = is_zero(pitch_off_deg);

    if (at_upper_limit && !_tritilt.upper_limit_reported) {
        _tritilt.upper_limit_reported = true;
        gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo pitch upper limit reached");
    } else if (!at_upper_limit) {
        _tritilt.upper_limit_reported = false;
    }

    if (at_lower_limit && !_tritilt.lower_limit_reported) {
        _tritilt.lower_limit_reported = true;
        gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo pitch lower limit reached");
    } else if (!at_lower_limit) {
        _tritilt.lower_limit_reported = false;
    }

    if (at_zero && !_tritilt.zero_position_reported) {
        _tritilt.zero_position_reported = true;
        gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo pitch at zero");
    } else if (!at_zero) {
        _tritilt.zero_position_reported = false;
    }
}

#endif  // AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)
