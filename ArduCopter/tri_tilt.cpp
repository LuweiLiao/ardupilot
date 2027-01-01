#include "Copter.h"
#include <AP_InertialSensor/AP_InertialSensor_rate_config.h>
#include <AP_Math/m22_route2_math.h>

#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED

// Send a GCS warning message at most once per second.
static void throttled_warn(uint32_t &last_ms, const char *msg)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_ms >= 1000U) {
        last_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_WARNING, "%s", msg);
    }
}

bool Copter::tritilt_request_align_goto(float target_deg, float rate_dps)
{
    if (!motors->armed() || ap.land_complete || !isfinite(target_deg) || !isfinite(rate_dps)) {
        return false;
    }
    if (_tritilt.state != TriTiltState::State::IDLE &&
        _tritilt.state != TriTiltState::State::HOLD &&
        _tritilt.state != TriTiltState::State::GOTO_TARGET) {
        return false;
    }
    const float max_pitch_off = MIN(MAX(0.0f, motors->get_tilt_max_deg()), TRITILT_PITCH_LIMIT_DEG);
    _tritilt.cmd_value = constrain_float(target_deg, -max_pitch_off, max_pitch_off);
    _tritilt.cmd_rate = constrain_float(rate_dps, 0.2f, MAX(_tritilt.rate_max.get(), 0.2f));
    _tritilt.cmd_pending = true;
    _tritilt.align_goto_active = true;
    return true;
}

void Copter::tritilt_cancel_align_goto()
{
    if (!_tritilt.align_goto_active) {
        return;
    }
    _tritilt.align_goto_active = false;
    _tritilt.cmd_pending = false;
    if (_tritilt.state == TriTiltState::State::GOTO_TARGET) {
        _tritilt.state = TriTiltState::State::HOLD;
    }
}

void Copter::tritilt_update_frame_latch()
{
    // Only refresh frame mode while disarmed on the ground; locked once armed.
    if (!motors->armed() && ap.land_complete) {
        const bool want_body = (_tritilt.frame_mode.get() == 1);
        _tritilt.body_frame_active = want_body;
#if defined(AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED) && AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
        _tritilt.fstrate_compiled = true;
        _tritilt.fstrate_latched = g2.att_enable.get();
#else
        _tritilt.fstrate_compiled = false;
        _tritilt.fstrate_latched = 0;
#endif
        if (_tritilt.body_frame_active != _tritilt.body_frame_prev) {
            _tritilt.body_frame_prev = _tritilt.body_frame_active;
            // Clear any residual virtual rotation and filter states on 0 <-> 1 transition
            AP::ins().set_imu_pitch_rot_rate_deg_per_sec(0.0f);
            AP::ins().set_imu_pitch_rot_deg(0.0f);
            AP::compass().set_imu_pitch_rot_deg(0.0f);
            _tritilt.bias_rot_prev_deg = 0.0f;
            if (ahrs_view != nullptr) {
                ahrs_view->set_pitch_trim(0.0f);
            }
#if AP_M22_FORCE_SENSOR_ENABLED
            force_sensor.reset_lpf();
#endif
            attitude_control->reset_target_and_rate(true);
        }
        // P1-V3-7: propagate atomically to AP_AHRS, NavEKF3, 6DoF attitude controller, and M22 motors
        ahrs.set_body_frame_euler312_only(_tritilt.body_frame_active);
        AC_AttitudeControl_Multi_6DoF *att6 = AC_AttitudeControl_Multi_6DoF::get_singleton();
        if (att6 != nullptr) {
            att6->set_body_frame_active(_tritilt.body_frame_active);
        }
        AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
        if (m22 != nullptr) {
            m22->set_body_frame_active(_tritilt.body_frame_active);
        }
    }
}

bool Copter::tritilt_mode_allowed_body_frame(Mode::Number mode) const
{
    switch (mode) {
    case Mode::Number::STABILIZE:
    case Mode::Number::ALT_HOLD:
    case Mode::Number::LOITER:
    case Mode::Number::GUIDED:
    case Mode::Number::RTL:
    case Mode::Number::LAND:
    case Mode::Number::BRAKE:
#if MODE_TILTPOS_ENABLED
    case Mode::Number::TILTPOS:
#endif
#if MODE_TILTCONTACT_ENABLED
    case Mode::Number::TILTCONTACT:
#endif
        return true;
    default:
        return false;
    }
}

void Copter::tritilt_update()
{
    tritilt_update_frame_latch();
    using State = TriTiltState::State;

    // Early exit if not M22 frame
    const auto ft = (AP_Motors::motor_frame_type)g.frame_type.get();
    if ((AP_Motors::motor_frame_class)g2.frame_class.get() != AP_Motors::MOTOR_FRAME_TRI ||
        ft != AP_Motors::MOTOR_FRAME_TYPE_TRI_M22) {
        return;
    }

    // Always broadcast M22Frm (including to UNICAST/NO_FORWARD companion links, R1-C P0-2)
    // and run LIO2 failover even if TTLT_ENABLE=0!
    {
        const uint32_t now_ms_early = AP_HAL::millis();
        tritilt_update_lio2_failover(now_ms_early);
        const int8_t cur_frm = _tritilt.body_frame_active ? 1 : 0;
        if (cur_frm != _tritilt.last_frame_sent || (now_ms_early - _tritilt.frame_float_send_ms >= 1000U)) {
            _tritilt.last_frame_sent = cur_frm;
            _tritilt.frame_float_send_ms = now_ms_early;
            gcs().send_named_float_all_active("M22Frm", static_cast<float>(cur_frm));
        }
    }

    if (!motors->get_tilt_enable()) {
        return;
    }

#if MODE_TILTPOS_ENABLED || MODE_TILTCONTACT_ENABLED
    // TiltPos and TiltContact need 6DoF translation whatever the switch position. When left at a large tilt
    // (also by a failsafe) keep translating the same way, and give control back to the switch near level.
    AC_AttitudeControl_Multi_6DoF *att6 = AC_AttitudeControl_Multi_6DoF::get_singleton();
    if (att6 != nullptr) {
        bool need_trans = false;
#if MODE_TILTPOS_ENABLED
        need_trans = need_trans || (flightmode == &mode_tiltpos);
#endif
#if MODE_TILTCONTACT_ENABLED
        need_trans = need_trans || (flightmode == &mode_tiltcontact);
#endif
        if (need_trans) {
            _tritilt.trans_forced = true;
            att6->set_forward_enable(true);
            att6->set_lateral_enable(true);
        } else if (_tritilt.trans_forced && (_tritilt.trans_req || fabsf(_tritilt.pitch_off_deg) < 5.0f)) {
            _tritilt.trans_forced = false;
            att6->set_forward_enable(_tritilt.trans_req);
            att6->set_lateral_enable(_tritilt.trans_req);
        }
    }
#endif

    // Read RC inputs
    RC_Channel *pitch_ctrl_ch  = rc().find_channel_for_option(RC_Channel::AUX_FUNC::TRITILT_PITCH_CTRL);
    RC_Channel *return_zero_ch = rc().find_channel_for_option(RC_Channel::AUX_FUNC::TRITILT_RETURN_TO_ZERO);
    const uint16_t pwm_return_zero = (return_zero_ch != nullptr) ? return_zero_ch->get_radio_in() : 0U;

    const uint32_t now_ms = AP_HAL::millis();
    // Measured loop time, not the nominal one: the gyro correction below removes pitch_rate in real time, so the
    // angle has to advance in real time as well. With the nominal time a loop running at 381 instead of 400 Hz
    // turned the frame 5% too slowly, which tilted the EKF velocity and moved the vehicle 4 cm while tilting.
    const float    dt     = constrain_float(AP::scheduler().get_last_loop_time_s(), 0.5f * G_Dt, 0.05f);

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
    const float max_pitch_off = MIN(MAX(0.0f, motors->get_tilt_max_deg()), TRITILT_PITCH_LIMIT_DEG);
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
            _tritilt.align_goto_active = false;
        }
    }
    if (_tritilt.state != State::GOTO_TARGET && !_tritilt.cmd_pending) {
        _tritilt.align_goto_active = false;
    }

    // Land, RTL and landings in other modes touch down on the gear, so return to level first. The descent is
    // paused meanwhile, see tritilt_level_before_landing(). EKF/LIO2 failsafe into AltHold also latches
    // fs_level_active so a tilted airframe automatically returns to 0 deg for safe pilot takeover.
    if (!motors->armed() || ap.land_complete || is_zero(pitch_off_deg)) {
        _tritilt.fs_level_active = false;
    }
    if (!motors->armed() || ap.land_complete) {
        m22_safety_shield.clear_contact_exit_protect();
        _tritilt.exit_slow_level = false;
    }
    const bool on_land_path = motors->armed() && !ap.land_complete &&
                              (flightmode->is_landing() || flightmode->mode_number() == Mode::Number::LAND ||
                               flightmode->mode_number() == Mode::Number::RTL || flightmode->mode_number() == Mode::Number::SMART_RTL);
#if MODE_TILTCONTACT_ENABLED
    // T1-1 / P0-1: loaded Mode 30 exit tilt lock, evaluated once per loop with the pilot's override inputs.
    bool contact_exit_protect = false;
    if (motors->armed() && !ap.land_complete && m22_safety_shield.contact_exit_protect_pending()) {
        M22ShieldMath::ExitProtectInput xin {};
        xin.now_ms = now_ms;
        xin.rtz_valid = return_zero_valid;
        xin.rtz_high = rtz_trigger;
        const bool r_mid = (channel_roll == nullptr) || fabsf(channel_roll->norm_input_dz()) < 0.10f;
        const bool p_mid = (channel_pitch == nullptr) || fabsf(channel_pitch->norm_input_dz()) < 0.10f;
        const bool y_mid = (channel_yaw == nullptr) || fabsf(channel_yaw->norm_input_dz()) < 0.10f;
        xin.sticks_centred = r_mid && p_mid && y_mid;
        xin.lever_valid = pitch_ctrl_valid;
        xin.lever_norm = pitch_norm;
        xin.land_path = on_land_path;
        xin.pitch_off_deg = pitch_off_deg;
        using M22ShieldMath::ExitProtectDecision;
        const ExitProtectDecision xdec = m22_safety_shield.step_contact_exit_protect(xin);
        contact_exit_protect = (xdec == ExitProtectDecision::HOLD);
        if ((xdec == ExitProtectDecision::RELEASE_PILOT || xdec == ExitProtectDecision::RELEASE_LAND) &&
            !is_zero(pitch_off_deg)) {
            // explicit override / forced level: slow (<= 10 deg/s) return to 0 deg
            _tritilt.exit_slow_level = true;
            _tritilt.exit_slow_level_ms = MAX(now_ms, 1U);
            _tritilt.cmd_pending = false;
            _tritilt.state = State::RTZ_ACTIVE;
        }
    }
#else
    const bool contact_exit_protect = false;
#endif
    if (_tritilt.exit_slow_level && (is_zero(pitch_off_deg) || _tritilt.state != State::RTZ_ACTIVE)) {
        _tritilt.exit_slow_level = false;
    }
    const bool landing_level = on_land_path && !is_zero(pitch_off_deg);
    const bool fs_level = motors->armed() && !ap.land_complete && !is_zero(pitch_off_deg) && _tritilt.fs_level_active;
    const bool auto_level = landing_level || fs_level;
    if (landing_level) {
        if (_tritilt.level_start_ms == 0) {
            _tritilt.level_start_ms = MAX(now_ms, 1U);
            gcs().send_text(MAV_SEVERITY_WARNING, "M22: levelling before landing");
        }
    } else {
        _tritilt.level_start_ms = 0;
    }
    // T1-1: on a loaded Mode 30 exit, hold tilt (no auto-level / RTZ) while the healthy force sensor reads >= 0.5 N,
    // so the 0.68 m boom never pries under load. Released by F < 0.5 N for 60 ms, 350 ms of sensor fault, a
    // >= 0.15 m retreat along -xT(exit), a pilot override (RTZ high 2 s / double flick with sticks centred, or the
    // tilt lever > 30 % for 1.5 s), a landing path after MAX(M22O_EXIT_MAX_MS, 5 s), disarm or touchdown.
    if (auto_level && !contact_exit_protect) {
        _tritilt.cmd_pending = false;
        _tritilt.state = State::RTZ_ACTIVE;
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
        } else if (pitch_in_mid_dz && !contact_exit_protect) {
            _tritilt.state = State::RTZ_ACTIVE;
            gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo returning to zero");
            _tritilt.warn_center_stick_ms = 0;
        } else {
            throttled_warn(_tritilt.warn_center_stick_ms,
                           "Tilt servo center pitch stick first");
        }
        break;

    case State::RTZ_ACTIVE:
        if (is_zero(pitch_off_deg)) {
            _tritilt.state           = State::HOLD;
            _tritilt.rtz_needs_reset = true;
            if (!_tritilt.zero_position_reported) {
                _tritilt.zero_position_reported = true;
                gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo pitch at zero");
            }
        } else if (rtz_reset && !auto_level && !_tritilt.exit_slow_level) {
            _tritilt.state = State::HOLD;
            gcs().send_text(MAV_SEVERITY_NOTICE, "Tilt servo return to zero cancelled");
        } else {
            float rate = auto_level ? MAX(_tritilt.rtz_rate.get(), MAX(_tritilt.rate_max.get(), 5.0f)) : _tritilt.rtz_rate.get();
            if (_tritilt.exit_slow_level) {
                rate = MIN(rate, M22ShieldMath::EXIT_SLOW_LEVEL_DPS);
            }
            pitch_rate = (pitch_off_deg > 0.0f) ? -rate : rate;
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

    // Guard rear-prop pitch authority across >20 deg (protects uncalibrated CG_Z and >90 deg reverse).
    // Uses hysteresis (latch >0.60, clear <0.50 or |pitch_off|<=15 deg), resets on ground/disarm,
    // fail-closes on non-finite telemetry, and ALWAYS allows tilting back toward 0 deg!
    if (!motors->armed() || ap.land_complete) {
        _tritilt.rear_thrust_lpf = 0.0f;
        _tritilt.rear_limit_latched = false;
    } else {
        const float rear = motors->get_rear_thrust_ratio();
        if (!isfinite(rear)) {
            _tritilt.rear_limit_latched = true;
        } else {
            _tritilt.rear_thrust_lpf += (rear - _tritilt.rear_thrust_lpf) * calc_lowpass_alpha_dt(dt, 1.0f);
            if (!isfinite(_tritilt.rear_thrust_lpf)) {
                _tritilt.rear_thrust_lpf = 0.0f;
                _tritilt.rear_limit_latched = true;
            } else if (fabsf(_tritilt.rear_thrust_lpf) > TRITILT_REAR_THRUST_MAX) {
                _tritilt.rear_limit_latched = true;
            } else if (fabsf(_tritilt.rear_thrust_lpf) < TRITILT_REAR_THRUST_CLEAR || fabsf(pitch_off_deg) <= 15.0f) {
                _tritilt.rear_limit_latched = false;
            }
        }
        if (_tritilt.rear_limit_latched && fabsf(pitch_off_deg) > TRITILT_REAR_GUARD_MIN_DEG &&
            pitch_rate * pitch_off_deg > 0.0f) {
            pitch_rate = 0.0f;
            if (_tritilt.state == State::GOTO_TARGET) {
                _tritilt.state = State::HOLD;
            }
            char rear_msg[80];
            hal.util->snprintf(rear_msg, sizeof(rear_msg),
                               "M22: rear prop limit %.0f%% @ %.1f deg, tilt stopped",
                               double(fabsf(_tritilt.rear_thrust_lpf) * 100.0f),
                               double(pitch_off_deg));
            throttled_warn(_tritilt.warn_rear_ms, rear_msg);
        }
    }

#if MODE_TILTCONTACT_ENABLED
    // Lock pitch-tilt changes while actively pressing a surface in Mode 30 (TiltContact)
    // or during the brief loaded-exit unload protection window (prevents 0.68 m boom lever prying).
    if (contact_exit_protect || (!auto_level && flightmode == &mode_tiltcontact && mode_tiltcontact.tilt_locked())) {
        // P0-11 fix: cancel any pending/active MAVLink GOTO_TARGET so it never fires unexpectedly on detach.
        _tritilt.cmd_pending = false;
        if (_tritilt.state == State::GOTO_TARGET || (contact_exit_protect && _tritilt.state == State::RTZ_ACTIVE)) {
            _tritilt.state = State::HOLD;
        }
        if (!is_zero(pitch_rate)) {
            static uint32_t warn_contact_tilt_ms;
            pitch_rate = 0.0f;
            throttled_warn(warn_contact_tilt_ms, contact_exit_protect ? "M22 Contact: unloading before tilting"
                                                                     : "M22 Contact: detach before tilting");
        }
    }
#endif

    // P1-3: low-altitude HMIN tilt gate (Mode 29 / 30 in flight). Tilting changes which part of the airframe is
    // lowest (at +90 deg the tail-rotor disc rim is 0.436 m below the level-hover gear reference). Do not keep
    // tilting in a direction that lowers the airframe below TTLT_BF_HMIN; tilting back toward 0 deg is always allowed.
    {
        bool hmin_mode = false;
#if MODE_TILTPOS_ENABLED
        hmin_mode = hmin_mode || (flightmode == &mode_tiltpos);
#endif
#if MODE_TILTCONTACT_ENABLED
        hmin_mode = hmin_mode || (flightmode == &mode_tiltcontact);
#endif
        const float hmin = _tritilt.bf_hmin.get();
        bool limited = false;
        if (hmin_mode && motors->armed() && !ap.land_complete && is_positive(hmin) && !is_zero(pitch_rate)) {
            const float th_next = constrain_float(pitch_off_deg + pitch_rate * dt, min_pitch_off, max_pitch_off);
            const bool away_from_zero = fabsf(th_next) > fabsf(pitch_off_deg);
            if (away_from_zero) {
                Matrix3f R_cur, R_next;
                R_cur.from_euler312(0.0f, radians(pitch_off_deg), 0.0f);
                R_next.from_euler312(0.0f, radians(th_next), 0.0f);
                const float drop_cur = M22Route2::hmin_extra_drop_m(R_cur);
                const float drop_next = M22Route2::hmin_extra_drop_m(R_next);
                float d_home = 0.0f;
                ahrs.get_relative_position_D_home(d_home);
                const float h_cg = -d_home;
                if (isfinite(h_cg) && drop_next > drop_cur + 1.0e-5f && (h_cg - drop_next) < hmin) {
                    limited = true;
                    pitch_rate = 0.0f;
                    if (_tritilt.state == State::GOTO_TARGET) {
                        _tritilt.state = State::HOLD;
                    }
                    if (now_ms - _tritilt.warn_hmin_tilt_ms >= 1000U) {
                        _tritilt.warn_hmin_tilt_ms = now_ms;
                        gcs().send_text(MAV_SEVERITY_WARNING, "M22: Tilt limited by low alt HMIN (%.2fm)",
                                        (double)(h_cg - drop_next));
                    }
                }
            }
        }
        _tritilt.hmin_tilt_limited = limited;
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

    _tritilt.last_pitch_rate_dps = pitch_rate;

    // -----------------------------------------------------------------------
    // Write to INS/compass (legacy) OR pass morph pitch to 6DoF body-frame controller
    // -----------------------------------------------------------------------
    if (_tritilt.body_frame_active) {
        // Route-2: ZERO virtual rotation on IMU, compass, bias states, or ahrs_view
        AP::ins().set_imu_pitch_rot_rate_deg_per_sec(0.0f);
        AP::ins().set_imu_pitch_rot_deg(0.0f);
        AP::compass().set_imu_pitch_rot_deg(0.0f);
        _tritilt.bias_rot_prev_deg = 0.0f;
        if (AC_AttitudeControl_Multi_6DoF *att6_bf = AC_AttitudeControl_Multi_6DoF::get_singleton()) {
            att6_bf->set_body_frame_active(true);
            att6_bf->set_morph_pitch_deg_rate(pitch_off_deg, pitch_rate);
        }
    } else {
        AP::ins().set_imu_pitch_rot_rate_deg_per_sec(pitch_rate);
        AP::ins().set_imu_pitch_rot_deg(pitch_off_deg);
        AP::compass().set_imu_pitch_rot_deg(pitch_off_deg);
#if AP_AHRS_NAVEKF3_ENABLED
        if (_tritilt.bias_rot.get() != 0) {
            const float dtheta_deg = pitch_off_deg - _tritilt.bias_rot_prev_deg;
            if (!is_zero(dtheta_deg)) {
                ahrs.ekf3.EKF3.rotateBiasStatesPitch(radians(dtheta_deg));
            }
        }
#endif
        _tritilt.bias_rot_prev_deg = pitch_off_deg;
    }

    // -----------------------------------------------------------------------
    // Logging (TTLT + M22B)
    // -----------------------------------------------------------------------
#if HAL_LOGGING_ENABLED
    {
        const float pit_virt = AP::ins().get_imu_pitch_rot_deg();
        const float pit_ahrs = _tritilt.body_frame_active ? degrees(ahrs.get_euler312_rad().y) : degrees(ahrs.get_pitch());
        Log_Write_TriTilt(pitch_off_deg, pit_virt, pit_ahrs,
                          pit_ahrs + pit_virt,
                          pitch_rate,
                          degrees(ahrs.get_gyro().y));
        if (_tritilt.body_frame_active) {
            const Vector3f e312 = ahrs.get_euler312_rad();
            const AC_AttitudeControl_Multi_6DoF *att6_log = AC_AttitudeControl_Multi_6DoF::get_singleton();
            const uint8_t in_upset = (att6_log != nullptr && att6_log->is_body_frame_in_upset()) ? 1U : 0U;
            const float tilt_err_deg = (att6_log != nullptr) ? degrees(att6_log->get_body_frame_tilt_err_rad()) : 0.0f;
            AP_MotorsTri_M22::BodyDiag bd {};
            if (const AP_MotorsTri_M22 *m22_log = AP_MotorsTri_M22::get_singleton()) {
                m22_log->get_body_diag(bd);
            }
            Log_Write_M22Body(1U, _tritilt.fstrate_latched, in_upset,
                              degrees(e312.x), degrees(e312.y), degrees(e312.z), tilt_err_deg,
                              bd.k_tot, bd.thr_out, bd.sigma_min,
                              bd.tau_des, bd.tau_ach,
                              bd.meas_ang_ok, bd.sat_mask);
        }
    }
#endif

    // (tritilt_update_lio2_failover and M22Frm now run at top of tritilt_update before TTLT_ENABLE check)

    // -----------------------------------------------------------------------
    // MAVLink telemetry: PitOff / PitTrue / RTZCh at 5 Hz (PitOff boosted to 20 Hz while tilting)
    // + M22EkfSrc at 1 Hz (or on change)
    // -----------------------------------------------------------------------
    static uint32_t pitoff_fast_send_ms;
    if (!is_zero(pitch_rate) && (now_ms - pitoff_fast_send_ms >= 50U)) {
        pitoff_fast_send_ms = now_ms;
        gcs().send_named_float("PitOff", pitch_off_deg);
    }
    if (now_ms - _tritilt.named_float_send_ms >= 200U) {
        _tritilt.named_float_send_ms = now_ms;
        pitoff_fast_send_ms = now_ms;
        const float pit_true = _tritilt.body_frame_active
            ? degrees(ahrs.get_euler312_rad().y)
            : (degrees(ahrs.get_pitch()) + AP::ins().get_imu_pitch_rot_deg());
        gcs().send_named_float("PitOff",  pitch_off_deg);
        gcs().send_named_float("PitTrue", pit_true);
        gcs().send_named_float("RTZCh",   return_zero_is_low ? 0.0f : 1.0f);
        uint32_t ekf_mask = ahrs.get_m22_ekf_src_mask();
        if (tritilt_lidar_cal_locked()) {
            ekf_mask |= (1UL << 23);
        }
        if (ekf_mask != _tritilt.last_ekf_src_mask || (now_ms - _tritilt.ekf_src_send_ms >= 1000U)) {
            _tritilt.last_ekf_src_mask = ekf_mask;
            _tritilt.ekf_src_send_ms = now_ms;
            gcs().send_named_float("M22EkfSrc", static_cast<float>(ekf_mask));
        }
        // M22Frm emitted unconditionally at top of tritilt_update() via send_named_float_all_active()
    }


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

// True while a landing should hold its height because the airframe is still returning to level.
bool Copter::tritilt_level_before_landing() const
{
    const uint32_t now_ms = AP_HAL::millis();
    if (!motors->armed() || ap.land_complete || ap.land_complete_maybe) {
        return false;
    }
#if MODE_TILTCONTACT_ENABLED
    // P0-1: pause the descent while the loaded-exit tilt lock holds. With |pitch| > 10 deg the lock itself is
    // force-released after MAX(M22O_EXIT_MAX_MS, 5 s) on a landing path (tritilt_update()), so a stuck force
    // reading can never make the airframe touch down tilted (tail rotor first at +90, probe first at -50).
    // The 40 s cap only remains for the small-tilt case (1..10 deg), where touching down is safe.
    if (fabsf(_tritilt.pitch_off_deg) > 1.0f && m22_safety_shield.contact_exit_protect_pending() &&
        (fabsf(_tritilt.pitch_off_deg) > M22ShieldMath::EXIT_LAND_PITCH_DEG ||
         m22_safety_shield.contact_exit_protect_age_ms(now_ms) < 40000U)) {
        return true;
    }
#endif
    // Slow (<= 10 deg/s) level after a pilot override or a forced release: never descend until level
    if (_tritilt.exit_slow_level && fabsf(_tritilt.pitch_off_deg) > 1.0f) {
        return true;
    }
    return _tritilt.level_start_ms != 0 && fabsf(_tritilt.pitch_off_deg) > 1.0f &&
           now_ms - _tritilt.level_start_ms < 40000U;
}

// Handle companion NAMED_VALUE_FLOAT (compid == LIO2_COMPID) to maintain FCU-level calibration arming interlock.
void Copter::tritilt_handle_named_float(const mavlink_message_t &msg)
{
    uint8_t expect_cid = MAV_COMP_ID_ONBOARD_COMPUTER;
#if HAL_VISUALODOM_ENABLED
    const AP_VisualOdom *lio2 = AP::visualodom(1);
    if (lio2 != nullptr && lio2->get_compid() > 0 && lio2->get_compid() <= 255) {
        expect_cid = static_cast<uint8_t>(lio2->get_compid());
    }
#endif
    if (msg.compid != expect_cid) {
        return;
    }
    mavlink_named_value_float_t nv{};
    mavlink_msg_named_value_float_decode(&msg, &nv);
    if (!isfinite(nv.value)) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (strncmp(nv.name, "LdrCalS", sizeof(nv.name)) == 0) {
        const int code = static_cast<int>(lroundf(nv.value));
        const bool active = ((code >= 1 && code <= 6) || (code >= 11 && code <= 14) || code == 19);
        if (active && !motors->armed()) {
            _tritilt.lidar_cal_lock = true;
            _tritilt.lidar_cal_lock_ms = now_ms;
        } else if (code == 0 || code == 20 || code == 21) {
            _tritilt.lidar_cal_lock = false;
        }
    } else if (strncmp(nv.name, "RKSysSt", sizeof(nv.name)) == 0 && nv.value >= 0.0f && nv.value < 16777216.0f) {
        const uint32_t st = static_cast<uint32_t>(lroundf(nv.value));
        _tritilt.rk_sys_st = st;
        _tritilt.rk_sys_st_ms = now_ms;
        _tritilt.rk_sys_st_seq++;
        const uint32_t rk_mode = (st >> 6) & 0x7U;
        const bool cal_interlock = (rk_mode == 4U) || ((st & (1UL << 19)) != 0U);
        if (cal_interlock && !motors->armed()) {
            _tritilt.lidar_cal_lock = true;
            _tritilt.lidar_cal_lock_ms = now_ms;
        } else if (rk_mode == 3U && _tritilt.lidar_cal_lock) {
            _tritilt.lidar_cal_lock = false;
        }
    }
}

bool Copter::tritilt_lidar_cal_locked() const
{
    return _tritilt.lidar_cal_lock && (AP_HAL::millis() - _tritilt.lidar_cal_lock_ms < 30000U);
}

bool Copter::tritilt_lio2_active_lost(uint32_t min_ms) const
{
#if AP_AHRS_NAVEKF3_ENABLED && HAL_VISUALODOM_ENABLED
    if (ahrs.get_posvelyaw_source_set() != 0U || _tritilt.lio2_loss_since_ms == 0U) {
        return false;
    }
    return (AP_HAL::millis() - _tritilt.lio2_loss_since_ms) >= min_ms;
#else
    (void)min_ms;
    return false;
#endif
}

void Copter::tritilt_on_ekf_failsafe(bool from_lio2_loss)
{
    if (!motors->armed()) {
        return;
    }

    // Cancel any pending MAVLink tilt command, disarm manual tilt stick until re-centered,
    // and automatically level the airframe to 0 deg so the pilot takes over a level craft in AltHold.
    _tritilt.cmd_pending = false;
    _tritilt.pitch_stick_armed = false;
    if (_tritilt.state == TriTiltState::State::GOTO_TARGET ||
        _tritilt.state == TriTiltState::State::MANUAL) {
        _tritilt.state = TriTiltState::State::HOLD;
    }
    if (!ap.land_complete && !is_zero(_tritilt.pitch_off_deg) && !_tritilt.fs_level_active) {
        _tritilt.fs_level_active = true;
        gcs().send_text(MAV_SEVERITY_WARNING, "M22: levelling to zero (EKF failsafe)");
    }

#if AP_AHRS_NAVEKF3_ENABLED && HAL_VISUALODOM_ENABLED
    // Immediately switch EKF3 to SRC3 (Baro height + pure gyro yaw, no ExtNav/LIO2)
    // so AltHold uses clean barometer altitude instead of dead or corrupted LiDAR Z.
    const uint8_t active_set = ahrs.get_posvelyaw_source_set();
    const bool src3_non_extnav = !ahrs.ext_nav_in_source_set(2, 1) && !ahrs.ext_nav_in_source_set(2, 0);
    const bool active_uses_extnav = ahrs.ext_nav_in_source_set(active_set, 1) || ahrs.ext_nav_in_source_set(active_set, 0);
    if (active_set != 2U && src3_non_extnav && (from_lio2_loss || active_uses_extnav)) {
        if (ahrs.set_posvelyaw_source_set(AP_NavEKF_Source::SourceSetSelection::TERTIARY)) {
            _tritilt.lio2_failover_latched = true;
            _tritilt.lio2_failover_was_ekf = !from_lio2_loss;
            _tritilt.lio2_bad_since_ms = 0U;
            _tritilt.lio2_loss_since_ms = 0U;
            _tritilt.ekf_src_send_ms = 0U;
            gcs().send_text(MAV_SEVERITY_CRITICAL, "M22 EKF: switched to SRC3 Baro+Gyro");
        }
    }
#else
    (void)from_lio2_loss;
#endif
}

void Copter::tritilt_update_lio2_failover(uint32_t now_ms)
{
#if AP_AHRS_NAVEKF3_ENABLED && HAL_VISUALODOM_ENABLED
    if (_tritilt.lio_fail.get() <= 0 ||
        !ahrs.ext_nav_in_source_set(0, 1)) {
        _tritilt.lio2_ready_since_ms = 0U;
        _tritilt.lio2_bad_since_ms = 0U;
        _tritilt.viso_ok_since_ms = 0U;
        _tritilt.lio2_loss_since_ms = 0U;
        _tritilt.lio2_nomocap_fs_sent = false;
        return;
    }

    const AP_VisualOdom *lio2 = AP::visualodom(1);
    const AP_VisualOdom *viso = AP::visualodom(0);
    const bool armed = motors->armed();
    const uint8_t active_set = ahrs.get_posvelyaw_source_set();
    const bool src2_has_mocap = ahrs.ext_nav_in_source_set(1, 0);
    const bool lio2_stream_ok = (lio2 != nullptr && lio2->enabled() && lio2->healthy_pos() && lio2->healthy_vel());
    const bool viso_ok = src2_has_mocap && (viso != nullptr && viso->enabled() && viso->healthy_pos() && viso->healthy_vel());
    if (viso_ok) {
        if (_tritilt.viso_ok_since_ms == 0U) {
            _tritilt.viso_ok_since_ms = MAX(now_ms, 1U);
        }
    } else {
        _tritilt.viso_ok_since_ms = 0U;
    }
    // Lightweight 250 ms MoCap continuity check (prevents failing over onto a single stray/stale packet
    // without imposing any unattainable cross-frame coordinate match gate).
    const bool viso_ready = viso_ok && (_tritilt.viso_ok_since_ms != 0U) && (now_ms - _tritilt.viso_ok_since_ms >= 250U);

    const bool rk_fresh = (_tritilt.rk_sys_st_ms != 0) && (now_ms - _tritilt.rk_sys_st_ms < 3000U);
    const uint32_t rk_mode = (_tritilt.rk_sys_st >> 6) & 0x7U;
    const bool rk_cal = tritilt_lidar_cal_locked() || (rk_fresh && (rk_mode == 4U || ((_tritilt.rk_sys_st & (1UL << 19)) != 0U)));
    // Separate hard RK faults (mode!=3, fault bit20, time_anom bit21) from soft degraded bit16:
    // near-wall TiltContact or brief doorway low-feature frames inflate covariance while staying
    // in mode==3 and should NOT falsely latch SRC2 failover unless EKF3 itself rejects them!
    const bool rk_hard_fault = rk_fresh && ((rk_mode != 3U) || ((_tritilt.rk_sys_st & ((1UL << 20) | (1UL << 21))) != 0U));

    if (active_set != 0U) {
        _tritilt.lio2_bad_since_ms = 0U;
        _tritilt.lio2_loss_since_ms = 0U;
        _tritilt.lio2_nomocap_fs_sent = false;
        // On ground (disarmed): automatically return to SRC1 (LIO2) once LIO2 is healthy again if:
        //  (a) SRC2 (MoCap) failover was caused by a stream/RK restart, OR MoCap is no longer present, OR
        //  (b) SRC3 (Baro+Gyro) was entered by automatic failsafe (never fight a manual pilot SRC3 selection).
        // While armed, never auto-return (strict anti-flap latch in flight).
        const bool can_return_from_src2 = (active_set == 1U) &&
                                          (!viso_ok || (_tritilt.lio2_failover_latched && !_tritilt.lio2_failover_was_ekf));
        const bool can_return_from_src3 = (active_set == 2U) && _tritilt.lio2_failover_latched;
        const bool can_ground_return = !armed && lio2_stream_ok && !rk_hard_fault && !rk_cal &&
                                       (can_return_from_src2 || can_return_from_src3);
        if (can_ground_return) {
            if (_tritilt.lio2_ready_since_ms == 0U) {
                _tritilt.lio2_ready_since_ms = MAX(now_ms, 1U);
            }
            const uint32_t return_ms = (active_set == 2U) ? 1500U : (viso_ok ? 3000U : 500U);
            if (now_ms - _tritilt.lio2_ready_since_ms >= return_ms) {
                if (ahrs.set_posvelyaw_source_set(AP_NavEKF_Source::SourceSetSelection::PRIMARY)) {
                    _tritilt.lio2_failover_latched = false;
                    _tritilt.lio2_failover_was_ekf = false;
                    _tritilt.lio2_ever_ready = false;
                    _tritilt.lio2_ready_since_ms = 0U;
                    _tritilt.ekf_src_send_ms = 0U;
                    gcs().send_text(MAV_SEVERITY_NOTICE, "M22 EKF: LIO2 healthy on ground -> SRC1 LIO2");
                }
            }
        } else {
            _tritilt.lio2_ready_since_ms = 0U;
        }
        return;
    }

    if (_tritilt.lio2_failover_latched) {
        // Pilot/GCS explicitly returned to SRC1; re-arm watchdog.
        _tritilt.lio2_failover_latched = false;
        _tritilt.lio2_failover_was_ekf = false;
        _tritilt.lio2_bad_since_ms = 0U;
        _tritilt.lio2_ready_since_ms = 0U;
        _tritilt.lio2_loss_since_ms = 0U;
        _tritilt.lio2_nomocap_fs_sent = false;
        if (!armed) {
            _tritilt.lio2_ever_ready = false;
        }
    }

    const uint32_t ekf_mask = ahrs.get_m22_ekf_src_mask();
    const bool ekf_fb_or_drop = (ekf_mask != 0U) && ((ekf_mask & 0x3U) == 1U) &&
                                ((((ekf_mask >> 18) & 1U) != 0U) || (((ekf_mask >> 12) & 0x1FU) != 0x1FU));
    const bool ekf_var_bad = ekf_over_threshold();
    const bool lio2_hard_lost = !lio2_stream_ok || rk_hard_fault;
    const bool lio2_ok = !lio2_hard_lost && !ekf_fb_or_drop && !ekf_var_bad;

    if (!lio2_hard_lost || (!armed && !_tritilt.lio2_ever_ready)) {
        _tritilt.lio2_loss_since_ms = 0U;
        _tritilt.lio2_nomocap_fs_sent = false;
    } else if (_tritilt.lio2_loss_since_ms == 0U) {
        _tritilt.lio2_loss_since_ms = MAX(now_ms, 1U);
    }

    if (lio2_ok) {
        if (_tritilt.lio2_ready_since_ms == 0U) {
            _tritilt.lio2_ready_since_ms = MAX(now_ms, 1U);
        }
        if (now_ms - _tritilt.lio2_ready_since_ms >= 1000U) {
            _tritilt.lio2_ever_ready = true;
        }
        _tritilt.lio2_bad_since_ms = 0U;
        return;
    }

    _tritilt.lio2_ready_since_ms = 0U;
    // Never hijack intentional ground LiDAR calibration.
    if (!armed && rk_cal) {
        _tritilt.lio2_bad_since_ms = 0U;
        _tritilt.lio2_loss_since_ms = 0U;
        return;
    }
    // Wait for LIO2 initial boot readiness while disarmed.
    if (!armed && !_tritilt.lio2_ever_ready) {
        _tritilt.lio2_bad_since_ms = 0U;
        return;
    }

    if (_tritilt.lio2_bad_since_ms == 0U) {
        _tritilt.lio2_bad_since_ms = MAX(now_ms, 1U);
        _tritilt.lio2_bad_rk_seq = _tritilt.rk_sys_st_seq;
    }
    const uint32_t bad_ms = now_ms - _tritilt.lio2_bad_since_ms;
    const uint32_t trig_ms = !lio2_stream_ok ? 200U : (rk_hard_fault ? 350U : 500U);
    if (bad_ms < trig_ms) {
        return;
    }
    // P0-01 fix: when triggering solely on rk_hard_fault while stream is still arriving,
    // require either a fresh RKSysSt confirmation (edge-triggered from RK) or 1.1 s persistence
    // so a single transient RKSysSt sample can never falsely latch SRC2 failover.
    if (lio2_stream_ok && rk_hard_fault &&
        _tritilt.rk_sys_st_seq == _tritilt.lio2_bad_rk_seq && bad_ms < 1100U) {
        return;
    }

    const bool is_ekf_fault = lio2_stream_ok && !rk_hard_fault;
    const char *reason = !lio2_stream_ok ? "stream lost" : (rk_hard_fault ? "RK fault" : "EKF fault");
    if (viso_ready) {
        if (ahrs.set_posvelyaw_source_set(AP_NavEKF_Source::SourceSetSelection::SECONDARY)) {
            _tritilt.lio2_failover_latched = true;
            _tritilt.lio2_failover_was_ekf = is_ekf_fault;
            _tritilt.lio2_bad_since_ms = 0U;
            _tritilt.lio2_loss_since_ms = 0U;
            _tritilt.lio2_nomocap_fs_sent = false;
            _tritilt.ekf_src_send_ms = 0U;
            gcs().send_text(MAV_SEVERITY_CRITICAL, "M22 EKF: LIO2 %s -> SRC2 MoCap", reason);
        }
    } else {
        // Outside MoCap: if active LIO2 is completely lost for >=1.5s while armed, OR if EKF3
        // continuously rejects/falls back from LIO2 for >=2.5s while armed, switch EKF3 to SRC3
        // (Baro height + pure gyro yaw), level tilt to 0 deg, and trigger configured EKF failsafe
        // (FS_EKF_ACTION=2 -> AltHold for manual pilot takeover).
        const bool hard_loss_timeout = lio2_hard_lost && _tritilt.lio2_loss_since_ms != 0U &&
                                       (now_ms - _tritilt.lio2_loss_since_ms >= 1500U);
        const bool ekf_reject_timeout = (bad_ms >= 2500U);
        if (armed && (hard_loss_timeout || ekf_reject_timeout) &&
            !_tritilt.lio2_nomocap_fs_sent) {
            _tritilt.lio2_nomocap_fs_sent = true;
            gcs().send_text(MAV_SEVERITY_CRITICAL,
                            hard_loss_timeout ? "M22 EKF: LIO2 lost >1.5s -> SRC3 Baro + AltHold"
                                              : "M22 EKF: LIO2 EKF fault >2.5s -> SRC3 Baro + AltHold");
            tritilt_on_ekf_failsafe(lio2_hard_lost);
            failsafe_ekf_event();
        } else if (_tritilt.warn_lio2_fail_ms == 0U || (now_ms - _tritilt.warn_lio2_fail_ms >= 5000U)) {
            _tritilt.warn_lio2_fail_ms = now_ms;
            gcs().send_text(MAV_SEVERITY_WARNING, "M22 EKF: LIO2 %s, SRC2 MoCap N/A", reason);
        }
    }
#else
    (void)now_ms;
#endif
}

#endif  // AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
