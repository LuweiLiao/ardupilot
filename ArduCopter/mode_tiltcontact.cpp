#include "Copter.h"
#include <AP_Math/m22_route2_math.h>

#if MODE_TILTCONTACT_ENABLED

#include <AP_Math/control.h>
#include <AP_Logger/AP_Logger.h>

/*
 * TiltContact (Mode 30): M22 compliant contact force & velocity-admittance control
 * along the tilted body nose axis xT(theta, psi).
 *
 * Works uniformly for vertical walls (theta = 0 deg), inclined surfaces (theta = 15..60 deg)
 * and ceilings (theta = 90 deg):
 *   - APPROACH:  slow speed-limited approach along xT with pre-contact cushion
 *   - CONTACT:   pitch stick directly commands target contact force (F_min..F_max),
 *                pulling back immediately detaches (F_des = 0). Combines:
 *                  1. Direct axial force feedforward (NE accel + unity-gain vertical D throttle FF)
 *                  2. Horizontal ESO wall-reaction decoupling (subtracts F_meas/m from accel_in)
 *                  3. Integrator freeze (NE velocity I, plus vertical D I when |sin(theta)| > 0.05)
 *                  4. 1D axial velocity admittance (M_v * dv/dt + D_v * v = F_des - F_filt)
 *                     with hard axial position-lead clamp to eliminate stored spring runaway
 *   - DETACH:    clean zero-overshoot unloading and retraction
 *   - LOST_HOLD: sudden wall disappearance / slip-off guard; freezes immediately and requires
 *                centering the pitch stick before approaching again
 *   - FAULT_HOLD: force sensor stale/faulted guard; zeroes FF, blocks forward push, allows retreat
 */

const AP_Param::GroupInfo ModeTiltContact::var_info[] = {

    // @Param: MASS
    // @DisplayName: Vehicle mass for contact force feedforward
    // @Description: Total vehicle mass used to convert axial contact force (N) to acceleration (m/s/s) for feedforward and horizontal ESO decoupling.
    // @Units: kg
    // @Range: 0.5 25.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("MASS", 1, ModeTiltContact, _mass, 4.2f),

    // @Param: F_MIN
    // @DisplayName: Minimum contact hold force
    // @Description: Desired contact force held when the pitch stick is centered in CONTACT state. Set to 0 for pure compliant zero-force holding.
    // @Units: N
    // @Range: 0.0 10.0
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("F_MIN", 2, ModeTiltContact, _f_min, 1.0f),

    // @Param: F_MAX
    // @DisplayName: Maximum desired contact force
    // @Description: Desired contact force commanded at full forward pitch stick in CONTACT state.
    // @Units: N
    // @Range: 1.0 15.0
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("F_MAX", 3, ModeTiltContact, _f_max, 6.0f),

    // @Param: F_TOUCH
    // @DisplayName: Contact engagement force threshold
    // @Description: Measured axial compression force required for 40 ms to transition from APPROACH to CONTACT.
    // @Units: N
    // @Range: 0.1 3.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("F_TOUCH", 4, ModeTiltContact, _f_touch, 0.5f),

    // @Param: F_LOSS
    // @DisplayName: Loss-of-contact force threshold
    // @Description: Measured axial force below which contact loss is timed (while F_des >= F_TOUCH) and detach completion is confirmed.
    // @Units: N
    // @Range: 0.0 2.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("F_LOSS", 5, ModeTiltContact, _f_loss, 0.2f),

    // @Param: F_OVER
    // @DisplayName: Contact force overload limit
    // @Description: Measured axial force above which feedforward is immediately zeroed and admittance yields backward to protect the probe and airframe.
    // @Units: N
    // @Range: 2.0 25.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("F_OVER", 6, ModeTiltContact, _f_over, 12.0f),

    // @Param: F_SLEW
    // @DisplayName: Desired contact force slew rate
    // @Description: Maximum rate of change of desired contact force in CONTACT state (detach and safety resets drop immediately).
    // @Units: N/s
    // @Range: 1.0 40.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("F_SLEW", 7, ModeTiltContact, _f_slew, 8.0f),

    // @Param: F_FILT
    // @DisplayName: Contact force filter cutoff
    // @Description: Low-pass filter cutoff frequency applied to compensated force sensor readings for admittance and ESO decoupling.
    // @Units: Hz
    // @Range: 1.0 20.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("F_FILT", 8, ModeTiltContact, _f_filt_hz, 5.0f),

    // @Param: FF_GAIN
    // @DisplayName: Contact force feedforward fraction
    // @Description: Fraction of desired contact force injected directly as axial thrust feedforward (0..1). Remainder is trimmed by velocity admittance.
    // @Range: 0.0 1.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("FF_GAIN", 9, ModeTiltContact, _ff_gain, 0.95f),

    // @Param: ADM_M
    // @DisplayName: Axial admittance virtual mass
    // @Description: Virtual mass M_v in the 1D axial velocity-admittance law M_v * dv/dt + D_v * v = F_des - F_filt.
    // @Units: kg
    // @Range: 0.2 20.0
    // @Increment: 0.2
    // @User: Advanced
    AP_GROUPINFO("ADM_M", 10, ModeTiltContact, _adm_m, 1.5f),

    // @Param: ADM_D
    // @DisplayName: Axial admittance virtual damping
    // @Description: Virtual damping D_v in the 1D axial velocity-admittance law M_v * dv/dt + D_v * v = F_des - F_filt. Higher values give slower, more damped force tracking.
    // @Units: N.s/m
    // @Range: 2.0 100.0
    // @Increment: 1.0
    // @User: Advanced
    AP_GROUPINFO("ADM_D", 11, ModeTiltContact, _adm_d, 18.0f),

    // @Param: V_APP
    // @DisplayName: Maximum forward approach speed
    // @Description: Maximum forward speed along the tilted nose axis while approaching a surface (retreat speed is up to 2x).
    // @Units: m/s
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("V_APP", 12, ModeTiltContact, _v_app, 0.20f),

    // @Param: V_TANG
    // @DisplayName: Maximum tangential alignment speed
    // @Description: Maximum speed perpendicular to the tilted nose axis in APPROACH/DETACH (halved automatically while actively in CONTACT).
    // @Units: m/s
    // @Range: 0.05 1.5
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("V_TANG", 13, ModeTiltContact, _v_tang, 0.35f),

    // @Param: V_ADM_MAX
    // @DisplayName: Maximum axial admittance velocity
    // @Description: Speed clamp on the virtual position target driven by the axial admittance controller.
    // @Units: m/s
    // @Range: 0.05 0.8
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("V_ADM_MAX", 14, ModeTiltContact, _v_adm_max, 0.25f),

    // @Param: LEAD_MAX
    // @DisplayName: Maximum axial position-target lead
    // @Description: Hard clamp on how far the virtual position target may lead or trail the vehicle along the nose axis during contact, preventing shoot-through if the surface disappears.
    // @Units: m
    // @Range: 0.02 0.30
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("LEAD_MAX", 15, ModeTiltContact, _lead_max, 0.08f),

    // @Param: LOSS_MS
    // @DisplayName: Loss-of-contact debounce time
    // @Description: Continuous duration below TCNT_F_LOSS while commanding push force before declaring loss-of-contact and locking forward approach.
    // @Units: ms
    // @Range: 40 500
    // @Increment: 10
    // @User: Advanced
    AP_GROUPINFO("LOSS_MS", 16, ModeTiltContact, _loss_ms, 100),

    AP_GROUPEND
};

ModeTiltContact::ModeTiltContact() : Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

const char *ModeTiltContact::unavailable_reason() const
{
    if (AC_AttitudeControl_Multi_6DoF::get_singleton() == nullptr) {
        return "M22: TiltContact needs the M22 frame";
    }
    if (!motors->get_tilt_enable() || !motors->get_lateral_enable()) {
        return "M22: TiltContact needs TTLT_ENABLE and TTLT_LAT_EN";
    }
    if (!motors->thrust_dir_supported()) {
        return "M22: TiltContact needs MOT_ALC_EN=1 and MOT_ALC_F3D=1";
    }
    if (!copter.force_sensor.configured()) {
        return "M22: TiltContact needs SERIALn_PROTOCOL=51";
    }
    if (!copter.force_sensor.healthy() || !copter.force_sensor.weight_fresh(250U)) {
        return "M22: TiltContact needs online force sensor";
    }
    if (copter._tritilt.pitch_off_deg < -5.0f) {
        return "M22: TiltContact forbids negative pitch (< -5 deg)";
    }
    return nullptr;
}

bool ModeTiltContact::contact_active() const
{
    return _plan.active && _cnt.state == ContactState::CONTACT;
}

bool ModeTiltContact::tilt_locked() const
{
    if (!_plan.active) {
        return false;
    }
    if (_cnt.state == ContactState::CONTACT) {
        return true;
    }
    // Keep tilt locked during DETACH / LOST_HOLD whenever probe still bears load >= f_loss,
    // and during FAULT_HOLD when sensor dropped while loaded (R1-D P1-3).
    const float f_loss_min = constrain_float(_f_loss.get(), 0.0f, 2.0f);
    if (_cnt.state == ContactState::DETACH || _cnt.state == ContactState::LOST_HOLD) {
        return _cnt.unload_ramping || (copter.force_sensor.healthy() && copter.force_sensor.get_force_n() >= f_loss_min);
    }
    if (_cnt.state == ContactState::FAULT_HOLD) {
        return _cnt.unload_ramping || (_cnt.engage_ms != 0);
    }
    return false;
}

void ModeTiltContact::reset_contact_state()
{
    _cnt.state = ContactState::APPROACH;
    _cnt.f_des = 0.0f;
    _cnt.f_ff = 0.0f;
    _cnt.v_adm = 0.0f;
    _cnt.lead_m = 0.0f;
    _cnt.touch_ms = 0;
    _cnt.touch_seq = 0;
    _cnt.touch_samples = 0;
    _cnt.engage_ms = 0;
    _cnt.loss_ms = 0;
    _cnt.over_ms = 0;
    _cnt.detach_clear_ms = 0;
    _cnt.lost_clear_ms = 0;
    _cnt.warn_lost_load_ms = 0;
    _cnt.sensor_ok_ms = 0;
    _cnt.overload = false;
    _cnt.lead_clamped = false;
    _cnt.unload_ramping = false;
    _cnt.unload_retract_allow = false;
    _cnt.unload_to_lost_hold = false;
    _cnt.unload_start_f = 0.0f;
    _cnt.unload_start_lead = 0.0f;
    _cnt.unload_retract_origin_ned.zero();
    _cnt.unload_retract_start_ms = 0;
    _cnt.filt_init = false;
    _cnt.f_filt = 0.0f;
    _cnt.warn_overload_ms = 0;
}

bool ModeTiltContact::init(bool ignore_checks)
{
    const char *reason = unavailable_reason();
    if (reason != nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s", reason);
        return false;
    }

    loiter_nav->clear_pilot_desired_acceleration();
    loiter_nav->init_target();

    _plan.active = false;
    reset_contact_state();
    copter.m22_safety_shield.clear_contact_live_state();
    copter.m22_safety_shield.clear_contact_exit_protect();
    const float f0 = copter.force_sensor.get_force_n();
    if (isfinite(f0)) {
        _cnt.f_filt = f0;
        _cnt.filt_init = true;
    }

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: approach ready (Fmax %.1fN)", (double)constrain_float(_f_max.get(), 1.0f, 15.0f));
    return true;
}

void ModeTiltContact::exit()
{
    copter.m22_safety_shield.clear_contact_live_state();
    stop_plan();
    reset_contact_state();
    gcs().send_named_float("CntFdes", 0.0f);
    gcs().send_named_float("CntSt", -1.0f);
}

void ModeTiltContact::stop_plan()
{
    if (_plan.active) {
        _plan.active = false;
        loiter_nav->init_target();
    }
    reset_contact_state();
}

void ModeTiltContact::run()
{
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // used by loiter controller during takeoff only
    float target_roll_rad, target_pitch_rad;
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();
    float target_climb_rate_ms = get_pilot_desired_climb_rate_ms();

    if (copter.ap.land_complete_maybe) {
        loiter_nav->soften_for_landing();
    }

    const AltHoldModeState state = get_alt_hold_state_D_ms(target_climb_rate_ms);
    if (state != AltHoldModeState::Flying) {
        stop_plan();
    }

    switch (state) {

    case AltHoldModeState::MotorStopped:
        attitude_control->reset_rate_controller_I_terms();
        attitude_control->reset_yaw_target_and_rate();
        pos_control->D_relax_controller(0.0f);
        loiter_nav->init_target();
        break;

    case AltHoldModeState::Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        FALLTHROUGH;

    case AltHoldModeState::Landed_Pre_Takeoff:
        attitude_control->reset_rate_controller_I_terms_smoothly();
        loiter_nav->init_target();
        pos_control->D_relax_controller(0.0f);
        break;

    case AltHoldModeState::Takeoff:
        if (!takeoff.running()) {
            takeoff.start_m(constrain_float(g2.pilot_takeoff_alt_m, 0.0, 10.0));
        }
        target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);
        takeoff.do_pilot_takeoff_ms(target_climb_rate_ms);
        loiter_nav->update();
        break;

    case AltHoldModeState::Flying:
        update_contact(target_climb_rate_ms);
        if (tilt_locked() || _cnt.unload_ramping) {
            // Limit yaw rate while pressing, unloading, or still bearing probe load so the 0.68 m boom is not pried sideways.
            const float yaw_lim = radians(20.0f);
            target_yaw_rate_rads = constrain_float(target_yaw_rate_rads, -yaw_lim, yaw_lim);
        }
        target_yaw_rate_rads = copter.m22_safety_shield.clamp_yaw_rate_rads(target_yaw_rate_rads);
        break;
    }

    attitude_control->input_thrust_vector_rate_heading_rads(pos_control->get_thrust_vector(), target_yaw_rate_rads, false);
    pos_control->D_update_controller();
}

void ModeTiltContact::update_contact(float climb_rate_ms)
{
    const float dt = pos_control->get_dt_s();
    if (!isfinite(dt) || !is_positive(dt) || dt >= 0.1f) {
        pos_control->NE_update_controller();
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();

    // Tilted body frame T: xT along nose, yT right, zT perpendicular up
    const float th = radians(copter._tritilt.pitch_off_deg);
    const float sth = sinf(th);
    const float psi = attitude_control->is_body_frame_tilt_active()
        ? attitude_control->get_target_heading_312_rad()
        : attitude_control->get_att_target_euler_rad().z;
    // Orthogonal LEFT-HANDED reflection matrix R_ned_from_tfru (det = -1, NOT SO(3)!)
    const Matrix3f R_ned_from_tfru = M22Route2::ned_from_tfru(th, psi);
    const Matrix3f &R = R_ned_from_tfru;
    const Matrix3f Rt = R_ned_from_tfru.transposed();
    const Vector3f down {0.0f, 0.0f, 1.0f};
    const Vector3f right = R_ned_from_tfru.coly();
    const Vector3f xT = R_ned_from_tfru.colx();

    static uint16_t s_d_reset_cnt = 0U;
    if (!_plan.active) {
        _plan.active = true;
        _plan.vel_t_ms = Rt * pos_control->get_vel_desired_NED_ms();
        // Initialize planner FF from desired accel (not total target), avoiding 2x horizontal trim kick on mode entry
        _plan.accel_t_mss = Rt * pos_control->get_accel_desired_NED_mss();
        _plan.th_rad = th;
        _plan.psi_rad = psi;
        _plan.clamp_reported = false;
        _plan.ne_reset_cnt = ahrs.get_position_NE_reset_count();
        s_d_reset_cnt = ahrs.get_position_D_reset_count();
        _plan.accel_d_mss = (R * _plan.accel_t_mss).z;
        _plan.jerk_d_msss = 0.0f;
    }

    // Read sanitized parameters
    const float mass     = constrain_float(_mass.get(), 0.5f, 25.0f);
    const float f_max    = constrain_float(_f_max.get(), 1.0f, 15.0f);
    const float f_min    = constrain_float(_f_min.get(), 0.0f, f_max);
    const float f_touch  = constrain_float(_f_touch.get(), 0.1f, MIN(3.0f, f_max));
    const float f_loss   = constrain_float(_f_loss.get(), 0.0f, f_touch * 0.8f);
    const float f_over   = MAX(constrain_float(_f_over.get(), 2.0f, 25.0f), f_max + 2.0f);
    const float f_slew   = constrain_float(_f_slew.get(), 1.0f, 40.0f);
    const float f_filt_hz = constrain_float(_f_filt_hz.get(), 1.0f, 20.0f);
    const float ff_gain  = constrain_float(_ff_gain.get(), 0.0f, 1.0f);
    const float adm_m    = constrain_float(_adm_m.get(), 0.2f, 20.0f);
    const float adm_d    = constrain_float(_adm_d.get(), 2.0f, 100.0f);
    const float v_app    = constrain_float(_v_app.get(), 0.05f, 1.0f);
    const float v_tang   = constrain_float(_v_tang.get(), 0.05f, 1.5f);
    const float v_adm_max = constrain_float(_v_adm_max.get(), 0.05f, 0.8f);
    const float lead_max = constrain_float(_lead_max.get(), 0.02f, 0.30f);
    const uint32_t loss_ms_cfg = (uint32_t)constrain_int32(_loss_ms.get(), 40, 500);

    // Pilot stick inputs: pitch_fwd > 0 when pushing pitch stick forward (nose direction)
    const float pitch_fwd = -channel_pitch->norm_input_dz();
    const float roll_right = channel_roll->norm_input_dz();

    // Force sensor health and filtering
    const float f_raw_comp = copter.force_sensor.get_force_n();
    const bool sensor_ok = copter.force_sensor.healthy() &&
                           copter.force_sensor.weight_fresh(200U) &&
                           isfinite(f_raw_comp);
    if (sensor_ok) {
        if (!_cnt.filt_init) {
            _cnt.f_filt = f_raw_comp;
            _cnt.filt_init = true;
        } else {
            _cnt.f_filt += (f_raw_comp - _cnt.f_filt) * calc_lowpass_alpha_dt(dt, f_filt_hz);
        }
    }

    // P0-04 fix: synchronize pos_control targets to any pending EKF NE/D reset BEFORE reading
    // pos_ned_m and computing axial lead_m, so a source switch or EKF reset never gets double-applied
    // after the +/-LEAD_MAX clamp!
    pos_control->handle_ekf_resets();

    // Current position target & vehicle estimate
    Vector3p pos_ned_m = pos_control->get_pos_desired_NED_m();
    const Vector3p pos_act_m = pos_control->get_pos_estimate_NED_m();

    auto snap_axial_target = [&]() {
        const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
        pos_ned_m -= (xT * cur_lead).topostype();
        _plan.vel_t_ms.x = 0.0f;
        _plan.accel_t_mss.x = 0.0f;
        _cnt.v_adm = 0.0f;
    };

    // Guard 0: EKF NE/D position reset or localization loss while actively pushing a surface ->
    // immediately unload contact force into LOST_HOLD instead of pushing blindly into the wall!
    const uint16_t cur_ne_reset_cnt = ahrs.get_position_NE_reset_count();
    const uint16_t cur_d_reset_cnt = ahrs.get_position_D_reset_count();
    const bool ne_reset_occurred = (cur_ne_reset_cnt != _plan.ne_reset_cnt);
    const bool d_reset_occurred = (cur_d_reset_cnt != s_d_reset_cnt);
    const bool ekf_reset_occurred = ne_reset_occurred || d_reset_occurred;
    _plan.ne_reset_cnt = cur_ne_reset_cnt;
    s_d_reset_cnt = cur_d_reset_cnt;

    auto start_ramped_unload = [&](bool allow_retract, bool to_lost_hold, const char *reason) {
        _cnt.state = ContactState::DETACH;
        _cnt.unload_ramping = true;
        _cnt.unload_retract_allow = allow_retract;
        _cnt.unload_to_lost_hold = to_lost_hold;
        _cnt.unload_start_f = MAX(_cnt.f_des, 0.1f);
        _cnt.unload_start_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
        _cnt.unload_retract_origin_ned = pos_act_m;
        _cnt.v_adm = 0.0f;
        _plan.vel_t_ms.x = 0.0f;
        _plan.accel_t_mss.x = 0.0f;
        _cnt.detach_clear_ms = 0;
        _cnt.loss_ms = 0;
        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: %s - ramped unload", reason);
    };

    const bool negative_pitch_blocked = (copter._tritilt.pitch_off_deg < -5.0f);
    static uint32_t warn_neg_pit_ms = 0U;

    // Track-2 P1-A3 / AGY Redline #11: tightened 250 ms LIO2/I4 short timeout + DATA64 kFlagEstop/!kFlagImu2oo3Ok.
    // Localization-fault unload NEVER performs closed-loop -xT retract!
    const bool i4_estop = copter.m22_safety_shield.estop_or_i4_active(now_ms);
    const bool pos_lost = (!copter.ekf_has_relative_position() && !copter.ekf_has_absolute_position()) ||
                          copter.tritilt_lio2_active_lost(250U) || i4_estop;
    if (_cnt.state == ContactState::CONTACT && (ekf_reset_occurred || pos_lost || negative_pitch_blocked)) {
        if (ekf_reset_occurred) {
            snap_axial_target();
        }
        start_ramped_unload(false, true,
                            ekf_reset_occurred ? "EKF reset" : (negative_pitch_blocked ? "neg pitch" : (i4_estop ? "I4 estop" : "pos lost")));
    }

    // Guard 1: Force sensor fault / stale mid-flight -> FAULT_HOLD with smooth ramped unload (W1-D P1-3)
    if (!sensor_ok) {
        _cnt.sensor_ok_ms = 0;
        if (_cnt.state != ContactState::FAULT_HOLD) {
            const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
            const bool was_loaded = (_cnt.state == ContactState::CONTACT) ||
                                    (_cnt.f_des > 0.05f) ||
                                    (fabsf(cur_lead) > 0.005f);
            _cnt.state = ContactState::FAULT_HOLD;
            _cnt.overload = false;
            _cnt.unload_retract_allow = false;
            _cnt.unload_to_lost_hold = false;
            _cnt.v_adm = 0.0f;
            _plan.vel_t_ms.x = 0.0f;
            _plan.accel_t_mss.x = 0.0f;
            if (was_loaded) {
                _cnt.unload_ramping = true;
                _cnt.unload_start_f = MAX(_cnt.f_des, 0.1f);
                _cnt.unload_start_lead = cur_lead;
            } else {
                snap_axial_target();
                _cnt.unload_ramping = false;
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
            }
            gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: force sensor fault - hold");
        }
    } else if (_cnt.state == ContactState::FAULT_HOLD) {
        if (_cnt.sensor_ok_ms == 0) {
            _cnt.sensor_ok_ms = MAX(now_ms, 1U);
        }
        if (!_cnt.unload_ramping && int32_t(now_ms - _cnt.sensor_ok_ms) >= 500 && pitch_fwd <= 0.05f) {
            // Always recover via LOST_HOLD so unloaded probe (< f_loss for 200 ms) and centered stick
            // are verified before re-enabling APPROACH (prevents intermittent-fault chatter).
            _cnt.state = ContactState::LOST_HOLD;
            _cnt.touch_ms = 0;
            _cnt.touch_samples = 0;
            _cnt.lost_clear_ms = 0;
            _cnt.sensor_ok_ms = 0;
            gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: sensor recovered");
        }
    }

    // State machine
    _cnt.overload = false;
    _cnt.lead_clamped = false;
    bool detach_retract_cmd = false;

    switch (_cnt.state) {

    case ContactState::APPROACH:
        _cnt.f_des = 0.0f;
        _cnt.f_ff = 0.0f;
        _cnt.v_adm = 0.0f;
        _cnt.over_ms = 0;
        _cnt.floor_detach_ms = 0;
        if (negative_pitch_blocked && (pitch_fwd > 0.05f || (sensor_ok && f_raw_comp >= f_touch))) {
            if (now_ms - warn_neg_pit_ms >= 1000U) {
                warn_neg_pit_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: negative pitch (< -5 deg) blocked");
            }
        }
        if (!pos_lost && !negative_pitch_blocked &&
            !copter.m22_safety_shield.guard_fault_active(now_ms) &&
            sensor_ok && f_raw_comp >= f_touch && pitch_fwd > 0.0f) {
            const uint32_t seq = copter.force_sensor.weight_seq();
            if (_cnt.touch_ms == 0) {
                _cnt.touch_ms = MAX(now_ms, 1U);
                _cnt.touch_seq = seq;
                _cnt.touch_samples = 1U;
            } else if (seq != _cnt.touch_seq) {
                _cnt.touch_seq = seq;
                if (_cnt.touch_samples < 255U) {
                    _cnt.touch_samples++;
                }
            }
            if (int32_t(now_ms - _cnt.touch_ms) >= 25 && _cnt.touch_samples >= 2U) {
                // Engage CONTACT bumplessly: discard any approach lead and seed F_des near measured force
                snap_axial_target();
                _cnt.state = ContactState::CONTACT;
                _cnt.f_des = constrain_float(_cnt.f_filt, f_min, f_max);
                _cnt.engage_ms = MAX(now_ms, 1U);
                _cnt.loss_ms = 0;
                _cnt.over_ms = 0;
                _cnt.floor_detach_ms = 0;
                _cnt.touch_ms = 0;
                _cnt.touch_samples = 0;
                gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: engaged (%.1fN)", (double)f_raw_comp);
            }
        } else {
            _cnt.touch_ms = 0;
            _cnt.touch_samples = 0;
        }
        break;

    case ContactState::CONTACT:
        // Highest pilot priority: large backward pitch stick (>50% pull) immediately exits CONTACT and retreats
        if (pitch_fwd < -0.50f) {
            snap_axial_target();
            _cnt.state = ContactState::DETACH;
            _cnt.unload_ramping = false;
            _cnt.unload_retract_allow = false;
            _cnt.unload_to_lost_hold = false;
            _cnt.f_des = 0.0f;
            _cnt.f_ff = 0.0f;
            _cnt.detach_clear_ms = 0;
            _cnt.loss_ms = 0;
            _cnt.floor_detach_ms = 0;
            gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detaching");
            break;
        }

        // Gentle pull-back exit: once F_des has been dialed down to f_min, holding backward stick
        // (< -0.05) for 350 ms smoothly exits CONTACT into DETACH without requiring a hard yank.
        if (pitch_fwd < -0.05f && _cnt.f_des <= f_min + 0.05f) {
            if (_cnt.floor_detach_ms == 0) {
                _cnt.floor_detach_ms = MAX(now_ms, 1U);
            }
            if (int32_t(now_ms - _cnt.floor_detach_ms) >= 350) {
                snap_axial_target();
                _cnt.state = ContactState::DETACH;
                _cnt.unload_ramping = false;
                _cnt.unload_retract_allow = false;
                _cnt.unload_to_lost_hold = false;
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.detach_clear_ms = 0;
                _cnt.loss_ms = 0;
                _cnt.floor_detach_ms = 0;
                gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detaching");
                break;
            }
        } else {
            _cnt.floor_detach_ms = 0;
        }

        // Loss-of-contact guard: surface slipped or vanished while actively commanding push force.
        // Immediately cut forward feedforward and clamp v_adm <= 0 on the VERY FIRST unloaded tick
        // so a vanishing wall/window frame causes ZERO forward shoot-through during debounce;
        // debounce only confirms true loss before latching LOST_HOLD.
        {
            const bool settling = (_cnt.engage_ms != 0 && int32_t(now_ms - _cnt.engage_ms) < 600);
            const uint32_t eff_loss_ms = settling ? MAX(loss_ms_cfg, 250U) : loss_ms_cfg;
            if (_cnt.f_des >= f_touch && f_raw_comp < f_loss) {
                _cnt.f_ff = 0.0f;
                _cnt.v_adm = 0.0f;
                _cnt.over_ms = 0;
                if (_cnt.loss_ms == 0) {
                    _cnt.loss_ms = MAX(now_ms, 1U);
                }
                if (int32_t(now_ms - _cnt.loss_ms) >= (int32_t)eff_loss_ms) {
                    snap_axial_target();
                    _cnt.f_des = 0.0f;
                    _cnt.f_ff = 0.0f;
                    _cnt.loss_ms = 0;
                    _cnt.over_ms = 0;
                    _cnt.floor_detach_ms = 0;
                    if (pitch_fwd < -0.05f) {
                        // Pilot intentionally pulled back and unloaded off the wall -> smooth DETACH
                        _cnt.state = ContactState::DETACH;
                        _cnt.unload_ramping = false;
                        _cnt.unload_retract_allow = false;
                        _cnt.unload_to_lost_hold = false;
                        _cnt.detach_clear_ms = 0;
                        gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detaching");
                    } else {
                        _cnt.state = ContactState::LOST_HOLD;
                        _cnt.lost_clear_ms = 0;
                        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: lost! Center pitch stick");
                    }
                    break;
                }
                // Hold without forward push while waiting for re-contact or loss timeout
                const float cur_lead_now = (pos_ned_m - pos_act_m).tofloat() * xT;
                if (cur_lead_now > 0.0f) {
                    pos_ned_m -= (xT * cur_lead_now).topostype();
                }
                break;
            } else {
                _cnt.loss_ms = 0;
            }
        }

        // Two-tier overload guard with hysteresis (0.90 * f_over release threshold):
        //   1. Instant hardware protection: zero feedforward immediately, back off f_des toward
        //      <= 0.5*f_max (preventing recovery kick), and actively yield backward on ANY peak > f_over.
        //   2. Hysteresis prevents 1 noisy sample <= f_over from resetting the 200 ms latch timer.
        //   3. Brief (<200 ms) impact spikes yield smoothly and resume force control; sustained
        //      overload (>=200 ms above 0.90*f_over) or extreme impact (>1.5*f_over) latches LOST_HOLD.
        if ((f_raw_comp > f_over) || (_cnt.over_ms != 0 && f_raw_comp > 0.90f * f_over)) {
            _cnt.overload = true;
            _cnt.f_ff = 0.0f;
            const float f_backoff = MAX(f_min, 0.5f * f_max);
            _cnt.f_des = MIN(_cnt.f_des, f_backoff);
            if (_cnt.over_ms == 0) {
                _cnt.over_ms = MAX(now_ms, 1U);
            }
            const bool extreme_over = (f_raw_comp > 1.5f * f_over);
            const bool sustained_over = (int32_t(now_ms - _cnt.over_ms) >= 200);
            if (extreme_over || sustained_over) {
                snap_axial_target();
                _cnt.state = ContactState::LOST_HOLD;
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.lost_clear_ms = 0;
                _cnt.loss_ms = 0;
                _cnt.over_ms = 0;
                _cnt.warn_overload_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: overload %.1fN! Center stick", (double)f_raw_comp);
                break;
            }
            if (int32_t(now_ms - _cnt.warn_overload_ms) >= 1000) {
                _cnt.warn_overload_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: peak %.1fN yielding", (double)f_raw_comp);
            }
            const float f_err = -_cnt.f_filt;
            const float a_adm = (f_err - adm_d * _cnt.v_adm) / adm_m;
            _cnt.v_adm = constrain_float(_cnt.v_adm + a_adm * dt, -v_adm_max, 0.0f);
            break;
        } else {
            _cnt.over_ms = 0;
        }

        {
            // Rate-controlled contact force (human-ergonomic, matching AltHold throttle feel):
            //   pitch_fwd > 0 (push forward):        smoothly increase F_des up to f_max
            //   pitch_fwd == 0 (centered):           HOLD current F_des hands-free
            //   -0.50 <= pitch_fwd < 0 (gentle back): smoothly decrease F_des down to f_min
            //   pitch_fwd < -0.50 (large pull back): handled above -> immediate DETACH & retreat
            const float f_cmd_rate = constrain_float(0.5f * f_slew, 1.0f, 4.0f);
            if (fabsf(pitch_fwd) > 0.0f) {
                _cnt.f_des = constrain_float(_cnt.f_des + pitch_fwd * f_cmd_rate * dt, f_min, f_max);
            } else {
                _cnt.f_des = constrain_float(_cnt.f_des, f_min, f_max);
            }
            // Smooth bumpless feedforward ramp (2*f_slew) so recovery from impact yield/loss-debounce/engage never kicks the probe.
            const float f_ff_tgt = ff_gain * _cnt.f_des;
            const float dff_max = MAX(2.0f * f_slew, 16.0f) * dt;
            _cnt.f_ff += constrain_float(f_ff_tgt - _cnt.f_ff, -dff_max, dff_max);
        }

        // 1D axial velocity-admittance along xT: M_v * dv/dt + D_v * v = F_des - F_filt
        // Note: negative admittance retreat is NEVER hard-blocked at -lead_back_soft so moving walls
        // or 6..12 N over-compression can always yield freely up to -lead_max!
        {
            const float f_err = _cnt.f_des - _cnt.f_filt;
            const float a_adm = (f_err - adm_d * _cnt.v_adm) / adm_m;
            _cnt.v_adm = constrain_float(_cnt.v_adm + a_adm * dt, -v_adm_max, v_adm_max);
            // During the initial 300 ms impact-absorption window, suppress mild negative recoil
            // ONLY while force stays safely <= f_max and pilot is not pulling back; if force exceeds
            // f_max or pilot pulls back, allow immediate backing off!
            if (!_cnt.overload && pitch_fwd >= 0.0f && f_raw_comp <= f_max && _cnt.f_filt <= f_max &&
                _cnt.engage_ms != 0 && int32_t(now_ms - _cnt.engage_ms) < 300) {
                _cnt.v_adm = MAX(_cnt.v_adm, 0.0f);
            }
        }
        break;

    case ContactState::DETACH:
        _cnt.v_adm = 0.0f;
        if (ekf_reset_occurred) {
            _cnt.unload_retract_allow = false;
        }
        if (_cnt.unload_ramping) {
            // Smooth controlled force ramp down at max(2*f_slew, 30 N/s) -> ZERO 1-tick force step! (AGY Redline #9)
            const float unload_rate = MAX(2.0f * f_slew, 30.0f);
            _cnt.f_des = MAX(0.0f, _cnt.f_des - unload_rate * dt);
            _cnt.f_ff = ff_gain * _cnt.f_des;
            // Decay axial lead_m proportionally with f_des so stored position spring unwinds smoothly without jump
            const float frac = constrain_float(_cnt.f_des / MAX(_cnt.unload_start_f, 0.1f), 0.0f, 1.0f);
            const float target_lead = _cnt.unload_start_lead * frac;
            // Symmetric axial lead decay for both positive and negative unload_start_lead (Final-D P2-03)
            const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
            if (fabsf(cur_lead) > fabsf(target_lead)) {
                pos_ned_m -= (xT * (cur_lead - target_lead)).topostype();
            }
            if (_cnt.f_des <= 0.05f) {
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.unload_ramping = false;
                _cnt.unload_retract_origin_ned = pos_act_m;
                _cnt.unload_retract_start_ms = MAX(now_ms, 1U);
                if ((!_cnt.unload_retract_allow || pos_lost || ekf_reset_occurred) && _cnt.unload_to_lost_hold) {
                    _cnt.unload_retract_allow = false;
                    snap_axial_target();
                    _cnt.state = ContactState::LOST_HOLD;
                    _cnt.lost_clear_ms = 0;
                    break;
                }
            }
        } else {
            _cnt.f_des = 0.0f;
            _cnt.f_ff = 0.0f;
            // Bounded safe -xT retract (<= 0.12 m, -0.15 m/s via 3D shaper, <= 1.5 s timeout, aborts live on pos_lost/EKF reset)
            if (_cnt.unload_retract_allow) {
                const float retracted_m = -((pos_act_m - _cnt.unload_retract_origin_ned).tofloat() * xT);
                const bool retract_timed_out = (_cnt.unload_retract_start_ms != 0U) &&
                                               (int32_t(now_ms - _cnt.unload_retract_start_ms) >= 1500);
                if (!pos_lost && !ekf_reset_occurred && !retract_timed_out && retracted_m < 0.12f && (!sensor_ok || f_raw_comp >= f_loss)) {
                    detach_retract_cmd = true;
                } else {
                    _cnt.unload_retract_allow = false;
                    if (_cnt.unload_to_lost_hold) {
                        snap_axial_target();
                        _cnt.state = ContactState::LOST_HOLD;
                        _cnt.lost_clear_ms = 0;
                        break;
                    }
                }
            }
        }
        if (!_cnt.unload_ramping && !_cnt.unload_retract_allow && pos_lost) {
            snap_axial_target();
            _cnt.state = ContactState::LOST_HOLD;
            _cnt.lost_clear_ms = 0;
            _cnt.detach_clear_ms = 0;
            break;
        }
        if (!_cnt.unload_ramping && !_cnt.unload_retract_allow && sensor_ok && f_raw_comp < f_loss) {
            if (_cnt.detach_clear_ms == 0) {
                _cnt.detach_clear_ms = MAX(now_ms, 1U);
            }
            if (int32_t(now_ms - _cnt.detach_clear_ms) >= 150 && pitch_fwd >= -0.05f) {
                _cnt.state = ContactState::APPROACH;
                _cnt.touch_ms = 0;
                _cnt.detach_clear_ms = 0;
                gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detached");
            }
        } else {
            _cnt.detach_clear_ms = 0;
        }
        break;

    case ContactState::LOST_HOLD:
        _cnt.f_des = 0.0f;
        _cnt.f_ff = 0.0f;
        _cnt.v_adm = 0.0f;
        _cnt.over_ms = 0;
        // REAUDIT-2 P0-1 & P1-3: Block re-arming APPROACH while pos_lost, negative pitch, shield fault,
        // probe still loaded, or forward stick (> 0). Never perform blind autonomous -xT retract in
        // LOST_HOLD without rear obstacle clearance; pilot pull-back is always permitted and prompts
        // clearly if residual load remains while stick is centered.
        if (!pos_lost && !negative_pitch_blocked &&
            !copter.m22_safety_shield.guard_fault_active(now_ms) &&
            pitch_fwd <= 0.05f) {
            if (!sensor_ok || f_raw_comp < f_loss) {
                if (_cnt.lost_clear_ms == 0) {
                    _cnt.lost_clear_ms = MAX(now_ms, 1U);
                }
                if (int32_t(now_ms - _cnt.lost_clear_ms) >= 150) {
                    _cnt.state = ContactState::APPROACH;
                    _cnt.touch_ms = 0;
                    _cnt.lost_clear_ms = 0;
                    gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: ready");
                }
            } else {
                _cnt.lost_clear_ms = 0;
                if (int32_t(now_ms - _cnt.warn_lost_load_ms) >= 2000) {
                    _cnt.warn_lost_load_ms = now_ms;
                    gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: loaded %.1fN - pull back to clear", (double)f_raw_comp);
                }
            }
        } else {
            _cnt.lost_clear_ms = 0;
            if (pitch_fwd > 0.05f && int32_t(now_ms - _cnt.warn_lost_stick_ms) >= 2000) {
                _cnt.warn_lost_stick_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: release pitch stick to reset");
            }
        }
        break;

    case ContactState::FAULT_HOLD:
        _cnt.v_adm = 0.0f;
        if (_cnt.unload_ramping) {
            const float unload_rate = MAX(2.0f * f_slew, 30.0f);
            _cnt.f_des = MAX(0.0f, _cnt.f_des - unload_rate * dt);
            _cnt.f_ff = ff_gain * _cnt.f_des;
            const float frac = constrain_float(_cnt.f_des / MAX(_cnt.unload_start_f, 0.1f), 0.0f, 1.0f);
            const float target_lead = _cnt.unload_start_lead * frac;
            const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
            if (fabsf(cur_lead) > fabsf(target_lead)) {
                pos_ned_m -= (xT * (cur_lead - target_lead)).topostype();
            }
            if (_cnt.f_des <= 0.05f) {
                snap_axial_target();
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.unload_ramping = false;
            }
        } else {
            _cnt.f_des = 0.0f;
            _cnt.f_ff = 0.0f;
        }
        break;
    }

    bool in_contact = (_cnt.state == ContactState::CONTACT);

    // Build pilot tangential & free-flight axial velocity command in T frame
    const float tang_lim = in_contact ? (0.5f * v_tang) : v_tang;
    const float v_z_cmd = constrain_float(climb_rate_ms, -tang_lim, tang_lim);
    const float v_y_cmd = roll_right * tang_lim;

    float v_x_cmd = 0.0f;
    if (!in_contact) {
        if (_cnt.state == ContactState::APPROACH) {
            if (pitch_fwd >= 0.0f) {
                if (negative_pitch_blocked) {
                    v_x_cmd = 0.0f;
                } else {
                    float app_scale = 1.0f;
                    // Pre-contact cushion during approach so the probe kisses the surface softly without overshoot
                    if (sensor_ok && f_raw_comp > 0.30f * f_touch) {
                        app_scale = constrain_float((f_touch - f_raw_comp) / MAX(0.70f * f_touch, 0.05f), 0.20f, 1.0f);
                    }
                    v_x_cmd = pitch_fwd * v_app * app_scale;
                }
            } else {
                v_x_cmd = pitch_fwd * (2.0f * v_app);
            }
        } else {
            // DETACH, LOST_HOLD, FAULT_HOLD: block forward approach, allow immediate retreat (and feed bounded -xT retract into shaper)
            v_x_cmd = MIN(pitch_fwd, 0.0f) * (2.0f * v_app);
            if (detach_retract_cmd) {
                v_x_cmd = MIN(v_x_cmd, -0.15f);
            }
        }
    }

    Vector3f vel_cmd {v_x_cmd, v_y_cmd, v_z_cmd};
    // Keep NED vertical component inside pilot climb/descent limits
    const float up_ms = -(R * vel_cmd).z;
    float k_vert = 1.0f;
    if (up_ms > get_pilot_speed_up_ms() && is_positive(up_ms)) {
        k_vert = get_pilot_speed_up_ms() / up_ms;
    } else if (-up_ms > get_pilot_speed_dn_ms() && is_positive(-up_ms)) {
        k_vert = get_pilot_speed_dn_ms() / -up_ms;
    }
    vel_cmd *= k_vert;

    // Jerk-limited shaping for free-flight axes (all 3 axes when not in contact; Y/Z_T only during CONTACT)
    const float acc = MAX(MIN(loiter_nav->get_accel_max_NE_mss(), get_pilot_accel_D_mss()), 0.1f);
    const float jerk = MAX(copter._tritilt.bf_jerk.get(), 0.5f);
    if (in_contact) {
        Vector2f vel_err_yz {vel_cmd.y - _plan.vel_t_ms.y, vel_cmd.z - _plan.vel_t_ms.z};
        const float err_len = vel_err_yz.length();
        Vector2f acc_tgt_yz;
        if (is_positive(err_len)) {
            const float a = MIN(sqrt_controller(err_len, jerk / acc, jerk, dt), acc);
            acc_tgt_yz = vel_err_yz * (a / err_len);
        }
        Vector2f acc_cur_yz {_plan.accel_t_mss.y, _plan.accel_t_mss.z};
        Vector2f acc_step = acc_tgt_yz - acc_cur_yz;
        const float step_len = acc_step.length();
        if (step_len > jerk * dt) {
            acc_step *= (jerk * dt) / step_len;
        }
        acc_cur_yz += acc_step;
        _plan.accel_t_mss.x = 0.0f;
        _plan.accel_t_mss.y = acc_cur_yz.x;
        _plan.accel_t_mss.z = acc_cur_yz.y;
        _plan.vel_t_ms.x = _cnt.v_adm;
        _plan.vel_t_ms.y += _plan.accel_t_mss.y * dt;
        _plan.vel_t_ms.z += _plan.accel_t_mss.z * dt;
    } else {
        const Vector3f vel_err = vel_cmd - _plan.vel_t_ms;
        const float err_len = vel_err.length();
        Vector3f accel_target;
        if (is_positive(err_len)) {
            const float a = MIN(sqrt_controller(err_len, jerk / acc, jerk, dt), acc);
            accel_target = vel_err * (a / err_len);
        }
        Vector3f accel_step = accel_target - _plan.accel_t_mss;
        const float step_len = accel_step.length();
        if (step_len > jerk * dt) {
            accel_step *= (jerk * dt) / step_len;
        }
        _plan.accel_t_mss += accel_step;
        _plan.vel_t_ms += _plan.accel_t_mss * dt;
    }

    // Minimum height floor when tilted (same safety envelope as ModeTiltPos),
    // while allowing bounded +90 deg DETACH peel-off along -xT so overhead contact never pins at HMIN.
    const float hmin = copter._tritilt.bf_hmin;
    const bool hmin_active = is_positive(hmin) && fabsf(th) > radians(5.0f);
    float h_target = 0.0f;
    if (hmin_active) {
        float est_d_home;
        ahrs.get_relative_position_D_home(est_d_home);
        const float origin_to_home_d = pos_act_m.z - est_d_home;
        h_target = -(float)(pos_ned_m.z - origin_to_home_d);
        const Vector3f down_t = Rt * down;
        const float v_down = _plan.vel_t_ms * down_t;
        const float kp = 2.0f;
        float v_down_max = sqrt_controller(MAX(h_target - hmin, 0.0f), kp, acc, 0.0f);
        const bool detach_peel_allow = (_cnt.state == ContactState::DETACH) &&
                                       (detach_retract_cmd || (sensor_ok && f_raw_comp >= f_loss)) &&
                                       (sth > 0.0f) && (h_target > 0.20f);
        if (detach_peel_allow) {
            v_down_max = MAX(v_down_max, 0.20f * sth);
        }
        if (v_down > v_down_max) {
            _plan.vel_t_ms -= down_t * (v_down - v_down_max);
            if (in_contact) {
                _cnt.v_adm = _plan.vel_t_ms.x;
            }
            const float a_down = _plan.accel_t_mss * down_t;
            const float a_down_max = -MIN(kp * v_down_max, acc);
            if (a_down > a_down_max) {
                _plan.accel_t_mss -= down_t * (a_down - a_down_max);
            }
            if (!_plan.clamp_reported && h_target < hmin + 0.1f) {
                _plan.clamp_reported = true;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22: TiltContact at TTLT_BF_HMIN %.2fm", (double)hmin);
            }
        } else if (h_target > hmin + 0.3f) {
            _plan.clamp_reported = false;
        }
    }

    // Track-3 M22SafetyShield post-shaper projection + Mode 30 CONTACT hard-intrusion / GUARD_LOST ramped unload
    {
        const bool is_approach = (_cnt.state == ContactState::APPROACH);
        const bool is_unloading_pre = (_cnt.state == ContactState::DETACH || _cnt.state == ContactState::FAULT_HOLD) && _cnt.unload_ramping;
        const auto sact = copter.m22_safety_shield.apply_shield(
            R, xT, pos_act_m, pos_ned_m, _plan.vel_t_ms, _plan.accel_t_mss, is_approach, in_contact, is_unloading_pre);
        if (in_contact) {
            _cnt.v_adm = _plan.vel_t_ms.x;
            if (sact.enabled && (sact.hard_intrusion || sact.guard_lost)) {
                const bool allow_ret = sact.hard_intrusion && !sact.guard_lost && !pos_lost && sact.rear_clear;
                start_ramped_unload(allow_ret, true, sact.hard_intrusion ? "guard intrusion" : "guard lost");
                in_contact = false;
            }
        }
    }

    const bool contact_or_unloading = in_contact || _cnt.unload_ramping;
    // Virtual target velocity (drives pos_ned_m; includes axial admittance v_adm in CONTACT)
    const Vector3f vel_ned_pos = R * _plan.vel_t_ms;
    // Inner velocity-loop feedforward: zero axial velocity feedforward during CONTACT and unload_ramping
    // so the 400 Hz velocity controller acts as a passive damper during smooth force ramp-down (AGY Redline #9).
    const Vector3f vel_t_ctrl {contact_or_unloading ? 0.0f : _plan.vel_t_ms.x, _plan.vel_t_ms.y, _plan.vel_t_ms.z};
    const Vector3f vel_ned = R * vel_t_ctrl;
    Vector3f accel_ned = R * _plan.accel_t_mss;

    // Horizontal aerodynamic drag feedforward
    const float drag = loiter_nav->get_m22_drag();
    const Vector2f accel_drag_ne = vel_ned.xy() * drag;
    accel_ned.xy() += accel_drag_ne;

    // Rotating frame Coriolis term (yaw stick or tilting in approach)
    const float psi_rate = wrap_PI(psi - _plan.psi_rad) / dt;
    const float th_rate = (th - _plan.th_rad) / dt;
    _plan.psi_rad = psi;
    _plan.th_rad = th;
    if (fabsf(psi_rate) < radians(360.0f) && fabsf(th_rate) < radians(90.0f)) {
        accel_ned += (down * psi_rate + right * th_rate) % vel_ned;
    }

    // Motion vertical feedforward (does NOT include axial contact force yet)
    const float jerk_d = constrain_float((accel_ned.z - _plan.accel_d_mss) / dt, -jerk, jerk);
    _plan.accel_d_mss = accel_ned.z;
    _plan.jerk_d_msss += (jerk_d - _plan.jerk_d_msss) * calc_lowpass_alpha_dt(dt, 5.0f);
    const float zff = constrain_float(copter._tritilt.bf_zff, 0.0f, 1.5f);
    const float zlead = constrain_float(copter._tritilt.bf_zlead, 0.0f, 0.3f);
    float ff_d_mss = constrain_float(zff * (accel_ned.z + _plan.jerk_d_msss * zlead), -2.0f * acc, 2.0f * acc);

    // Axial contact force feedforward along xT:
    //   - Horizontal NE enters _accel_desired_ned_mss.xy() directly (6DoF thrust vectoring)
    //   - Vertical D enters _planned_accel_ff_d_mss with exact 1.0x gain (NOT scaled by zff,
    //     and NOT fed into _accel_desired_ned_mss.z so PIDA sees zero spurious accel error!)
    Vector3f accel_cnt_ned = xT * (_cnt.f_ff / mass);
    if (hmin_active && (h_target <= hmin + 0.05f) && accel_cnt_ned.z > 0.0f) {
        // Protect TTLT_BF_HMIN against downward contact feedforward (negative tilt)
        accel_cnt_ned.zero();
        _cnt.f_ff = 0.0f;
    }
    accel_ned.xy() += accel_cnt_ned.xy();
    ff_d_mss += accel_cnt_ned.z;
    const bool is_unloading_final = (_cnt.state == ContactState::DETACH || _cnt.state == ContactState::FAULT_HOLD) && _cnt.unload_ramping;
    copter.m22_safety_shield.clamp_final_accel_ned(accel_ned, ff_d_mss, is_unloading_final, _cnt.f_ff / mass);
    pos_control->set_planned_accel_ff_D_mss(ff_d_mss);

    // Advance virtual position target and apply hard axial lead clamp during CONTACT
    pos_ned_m += (vel_ned_pos * dt).topostype();
    float lead_m = (pos_ned_m - pos_act_m).tofloat() * xT;
    if (in_contact) {
        if (lead_m > lead_max) {
            pos_ned_m -= (xT * (lead_m - lead_max)).topostype();
            lead_m = lead_max;
            if (_cnt.v_adm > 0.0f) {
                _cnt.v_adm = 0.0f;
            }
            _cnt.lead_clamped = true;
        } else if (lead_m < -lead_max) {
            pos_ned_m -= (xT * (lead_m + lead_max)).topostype();
            lead_m = -lead_max;
            if (_cnt.v_adm < 0.0f) {
                _cnt.v_adm = 0.0f;
            }
            _cnt.lead_clamped = true;
        }
    }
    // Anti-windup in LOST_HOLD / FAULT_HOLD: if the probe still touches the surface while
    // held (not unloading), never allow virtual target lead > 0 inside the wall and keep
    // horizontal/vertical velocity integrators frozen so force cannot wind up uncontrollably.
    const bool probe_loaded_in_hold =
        ((_cnt.state == ContactState::LOST_HOLD || _cnt.state == ContactState::FAULT_HOLD) ||
         (_cnt.state == ContactState::APPROACH && pitch_fwd <= 0.0f)) &&
        sensor_ok && (_cnt.f_filt >= f_loss || f_raw_comp >= f_loss);
    if (probe_loaded_in_hold && !is_unloading_final && lead_m > 0.0f) {
        pos_ned_m -= (xT * lead_m).topostype();
        lead_m = 0.0f;
    }

    _cnt.lead_m = lead_m;
    copter.m22_safety_shield.note_contact_live_state(
        tilt_locked(), is_unloading_final, (_cnt.state == ContactState::FAULT_HOLD), _cnt.f_des, lead_m);

    pos_control->set_pos_vel_accel_NED_m(pos_ned_m, vel_ned, accel_ned);

    // Horizontal ESO wall-reaction decoupling & integrator freeze:
    // Subtract measured contact deceleration (F_eso / m) * xT.xy() from ESO's accel_in so
    // the observer never mistakes wall reaction force for wind!
    const float f_eso = (sensor_ok && _cnt.f_filt > 0.10f) ? constrain_float(_cnt.f_filt, 0.0f, 1.5f * f_over) : 0.0f;
    const Vector2f accel_ff_eso_ne = accel_drag_ne + xT.xy() * (f_eso / mass);
    const bool freeze_ne_i = contact_or_unloading || probe_loaded_in_hold;
    const bool freeze_d_i = freeze_ne_i && (fabsf(sth) > 0.05f);

    if (!copter.ap.land_complete_maybe) {
        pos_control->NE_set_disturbance_rejection(copter._tritilt.bf_vp, copter._tritilt.bf_vi,
                                                  copter._tritilt.bf_dwo, copter._tritilt.bf_dlam, accel_ff_eso_ne,
                                                  copter._tritilt.bf_frz, copter._tritilt.bf_dwr, freeze_ne_i);
        pos_control->D_set_accel_gains(copter._tritilt.bf_zp, copter._tritilt.bf_zi, freeze_d_i);
    }
    pos_control->NE_update_controller();

    // 5 Hz GCS contact telemetry: desired force (CntFdes) + FSM state (CntSt: 0=APPR,1=CONT,2=DET,3=LOST,4=FAULT)
    if (int32_t(now_ms - _cnt.gcs_ms) >= 200) {
        _cnt.gcs_ms = now_ms;
        gcs().send_named_float("CntFdes", _cnt.f_des);
        gcs().send_named_float("CntSt", (float)(uint8_t)_cnt.state);
    }

#if HAL_LOGGING_ENABLED
    if (int32_t(now_ms - _plan.log_ms) >= 40) {
        _plan.log_ms = now_ms;
        const uint8_t flags = (in_contact ? (1U << 0) : 0U) |
                              (_cnt.lead_clamped ? (1U << 1) : 0U) |
                              (_cnt.overload ? (1U << 2) : 0U) |
                              (freeze_ne_i ? (1U << 3) : 0U) |
                              (freeze_d_i ? (1U << 4) : 0U) |
                              (!sensor_ok ? (1U << 5) : 0U);
        // @LoggerMessage: M22K
        // @Description: M22 TiltContact force and axial admittance controller
        // @Field: TimeUS: Time since system startup
        // @Field: St: contact FSM state (0=Approach,1=Contact,2=Detach,3=LostHold,4=FaultHold)
        // @Field: Fdes: slew-limited desired contact force (N)
        // @Field: Fm: raw compensated contact force from M22ForceSensor (N)
        // @Field: Ff: low-pass filtered contact force used by admittance/ESO (N)
        // @Field: Fff: applied axial force feedforward (N)
        // @Field: Vadm: axial admittance velocity along tilted nose xT (m/s)
        // @Field: Lead: axial position target lead ahead of vehicle along xT (m)
        // @Field: Th: pitch offset angle (deg)
        // @Field: Flgs: bit0=contact, bit1=lead_clamp, bit2=overload, bit3=ne_ifrz, bit4=d_ifrz, bit5=sensor_bad
        AP::logger().WriteStreaming("M22K", "TimeUS,St,Fdes,Fm,Ff,Fff,Vadm,Lead,Th,Flgs", "QBfffffffB",
                                    AP_HAL::micros64(), (uint8_t)_cnt.state,
                                    _cnt.f_des, sensor_ok ? f_raw_comp : 0.0f, _cnt.f_filt,
                                    _cnt.f_ff, _cnt.v_adm, _cnt.lead_m,
                                    copter._tritilt.pitch_off_deg, flags);

        const Vector2f &dist = pos_control->NE_get_disturbance_mss();
        const Vector2f &comp = pos_control->NE_get_disturbance_comp_mss();
        AP::logger().WriteStreaming("M22D", "TimeUS,DN,DE,CN,CE,Fz", "QffffB",
                                    AP_HAL::micros64(), dist.x, dist.y, comp.x, comp.y,
                                    (uint8_t)pos_control->NE_disturbance_i_frozen());
    }
#endif
}

float ModeTiltContact::wp_distance_m() const
{
    return loiter_nav->get_distance_to_target_m();
}

float ModeTiltContact::wp_bearing_deg() const
{
    return degrees(loiter_nav->get_bearing_to_target_rad());
}

#endif // MODE_TILTCONTACT_ENABLED
