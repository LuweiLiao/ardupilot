#include "Copter.h"
#include <AP_Math/m22_route2_math.h>

#if MODE_TILTPOS_ENABLED

#include <AP_Math/control.h>
#include <AP_Logger/AP_Logger.h>

/*
 * TiltPos: M22 position hold flown in the tilted body frame.
 *
 * The airframe holds the TriTilt pitch offset and translates by thrust vectoring. The sticks command
 * velocity along the tilted nose (pitch), to the right (roll) and perpendicular to the nose (throttle).
 * This mode only plans the target; position, velocity and attitude control are the same as in Loiter.
 */

// thrust vectoring is needed to translate without leaning
const char *ModeTiltPos::unavailable_reason() const
{
    if (AC_AttitudeControl_Multi_6DoF::get_singleton() == nullptr) {
        return "M22: TiltPos needs the M22 frame";
    }
    if (!motors->get_tilt_enable() || !motors->get_lateral_enable()) {
        return "M22: TiltPos needs TTLT_ENABLE and TTLT_LAT_EN";
    }
    if (!motors->thrust_dir_supported()) {
        return "M22: TiltPos needs MOT_ALC_EN=1 and MOT_ALC_F3D=1";
    }
    return nullptr;
}

bool ModeTiltPos::init(bool ignore_checks)
{
    // refuse even when disarmed, so the pilot learns about it on the ground
    const char *reason = unavailable_reason();
    if (reason != nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s", reason);
        return false;
    }

    loiter_nav->clear_pilot_desired_acceleration();
    loiter_nav->init_target();

    // discard planner state left over from the last time in this mode
    _plan.active = false;

    // initialise the vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
#if MODE_TILTCONTACT_ENABLED
    else if (copter.flightmode == &copter.mode_tiltcontact) {
        // Bumpless handoff out of Mode 30: discard residual +lead_m spring overshoot above ceiling
        pos_control->handle_ekf_resets();
        const Vector3p pos_act_m = pos_control->get_pos_estimate_NED_m();
        Vector3p pos_ned_m = pos_control->get_pos_desired_NED_m();
        Vector3f vel_ned = pos_control->get_vel_desired_NED_ms();
        // Use desired FF accel (not total target) so steady wind/tether trim in velocity I is never double-counted
        Vector3f accel_ned = pos_control->get_accel_desired_NED_mss();
        pos_ned_m.z = pos_act_m.z;
        vel_ned.z = 0.0f;
        accel_ned.z = 0.0f;
        pos_control->set_pos_vel_accel_NED_m(pos_ned_m, vel_ned, accel_ned);
        pos_control->set_planned_accel_ff_D_mss(0.0f);
    }
#endif

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    return true;
}

// should be called at 100hz or more
void ModeTiltPos::run()
{
    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // used by the loiter controller during takeoff only
    float target_roll_rad, target_pitch_rad;
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();
    float target_climb_rate_ms = get_pilot_desired_climb_rate_ms();

    // relax the horizontal target if we might be landed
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
        pos_control->D_relax_controller(0.0f);   // forces throttle output to decay to zero
        loiter_nav->init_target();
        break;

    case AltHoldModeState::Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        FALLTHROUGH;

    case AltHoldModeState::Landed_Pre_Takeoff:
        attitude_control->reset_rate_controller_I_terms_smoothly();
        loiter_nav->init_target();
        pos_control->D_relax_controller(0.0f);   // forces throttle output to decay to zero
        break;

    case AltHoldModeState::Takeoff:
        // initiate take-off
        if (!takeoff.running()) {
            takeoff.start_m(constrain_float(g2.pilot_takeoff_alt_m, 0.0, 10.0));
        }

        // get avoidance adjusted climb rate
        target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

        // set position controller targets adjusted for pilot input
        takeoff.do_pilot_takeoff_ms(target_climb_rate_ms);

        // run loiter controller
        loiter_nav->update();
        break;

    case AltHoldModeState::Flying:
        update_plan(target_climb_rate_ms);
        target_yaw_rate_rads = copter.m22_safety_shield.clamp_yaw_rate_rads(target_yaw_rate_rads);
        break;
    }

    // call attitude controller
    attitude_control->input_thrust_vector_rate_heading_rads(pos_control->get_thrust_vector(), target_yaw_rate_rads, false);
    // run the vertical position controller and set output throttle
    pos_control->D_update_controller();
}

// Stop planning; the horizontal target restarts from the current position and velocity.
void ModeTiltPos::stop_plan()
{
    if (_plan.active) {
        _plan.active = false;
        loiter_nav->init_target();
    }
}

// Plan the 3D target in the tilted body frame T and pass it to the position controller.
void ModeTiltPos::update_plan(float climb_rate_ms)
{
    const float dt = pos_control->get_dt_s();
    if (!isfinite(dt) || !is_positive(dt) || dt >= 0.1f) {
        // keep the previous targets for this cycle
        pos_control->NE_update_controller();
        return;
    }

    // T -> NED rotation: yaw (heading frame) then pitch offset about the body y axis.
    // Use the commanded attitude (pitch offset and attitude-target yaw), not the measured one:
    // a yaw disturbance then cannot turn the commanded path; only stick yaw rotates the frame.
    const float th = radians(copter._tritilt.pitch_off_deg);
    const float psi = attitude_control->is_body_frame_tilt_active()
        ? attitude_control->get_target_heading_312_rad()
        : attitude_control->get_att_target_euler_rad().z;
    // Orthogonal LEFT-HANDED reflection matrix R_ned_from_tfru (det = -1, NOT SO(3)!)
    const Matrix3f R_ned_from_tfru = M22Route2::ned_from_tfru(th, psi);
    const Matrix3f &R = R_ned_from_tfru;
    const Matrix3f Rt = R_ned_from_tfru.transposed();
    const Vector3f down {0.0f, 0.0f, 1.0f};
    const Vector3f right = R_ned_from_tfru.coly();

    if (!_plan.active) {
        _plan.active = true;
        _plan.vel_t_ms = Rt * pos_control->get_vel_desired_NED_ms();
        // Initialize planner FF from desired accel (not total target), avoiding 2x horizontal trim kick on mode entry
        _plan.accel_t_mss = Rt * pos_control->get_accel_desired_NED_mss();
        _plan.th_rad = th;
        _plan.psi_rad = psi;
        _plan.clamp_reported = false;
        _plan.accel_d_mss = (R * _plan.accel_t_mss).z;
        _plan.jerk_d_msss = 0.0f;
    }

    // pilot command in T: Loiter speed in the nose/right plane, pilot climb rate perpendicular
    const float speed = MAX(loiter_nav->get_speed_max_NE_ms(), 0.1f);
    Vector3f vel_cmd {-channel_pitch->norm_input_dz() * speed,
                      channel_roll->norm_input_dz() * speed,
                      climb_rate_ms};
    // keep the vertical (NED) part inside the pilot climb/descent limits, preserving direction
    const float up_ms = -(R * vel_cmd).z;
    float k = 1.0f;
    if (up_ms > get_pilot_speed_up_ms() && is_positive(up_ms)) {
        k = get_pilot_speed_up_ms() / up_ms;
    } else if (-up_ms > get_pilot_speed_dn_ms() && is_positive(-up_ms)) {
        k = get_pilot_speed_dn_ms() / -up_ms;
    }
    vel_cmd *= k;

    // Jerk-limited shaping of the 3D velocity vector in T. The acceleration always points along the
    // velocity error and one limit applies to its length, so a straight command stays straight on
    // start, cruise and braking for any stick combination (per-axis shaping would bend it).
    const float acc = MAX(MIN(loiter_nav->get_accel_max_NE_mss(), get_pilot_accel_D_mss()), 0.1f);
    const float jerk = MAX(copter._tritilt.bf_jerk.get(), 0.5f);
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

    // Synchronize desired targets to any pending EKF NE/D reset before reading pos_ned_m.
    pos_control->handle_ekf_resets();

    // Continue from the position controller's own target, not a private copy: it has already been
    // shifted by any EKF reset and limited to a bounded distance from the vehicle when blocked.
    Vector3p pos_ned_m = pos_control->get_pos_desired_NED_m();

    // minimum height: remove the descending part of the motion, keep the rest
    // near level there is no limit, so the pilot can land in this mode
    bool clamped = false;
    const float hmin = copter._tritilt.bf_hmin;
    float h_target = 0.0f;
    if (is_positive(hmin) && fabsf(th) > radians(5.0f)) {
        float est_d_home;
        ahrs.get_relative_position_D_home(est_d_home);
        const float origin_to_home_d = pos_control->get_pos_estimate_NED_m().z - est_d_home;
        h_target = -(float)(pos_ned_m.z - origin_to_home_d);
        const Vector3f down_t = Rt * down;
        const float v_down = _plan.vel_t_ms * down_t;
        // brake ahead of the limit instead of stopping on it, so the vehicle does not sink through
        const float kp = 2.0f;
        const float v_down_max = sqrt_controller(MAX(h_target - hmin, 0.0f), kp, acc, 0.0f);
        if (v_down > v_down_max) {
            _plan.vel_t_ms -= down_t * (v_down - v_down_max);
            const float a_down = _plan.accel_t_mss * down_t;
            const float a_down_max = -MIN(kp * v_down_max, acc);
            if (a_down > a_down_max) {
                _plan.accel_t_mss -= down_t * (a_down - a_down_max);
            }
            clamped = true;
            if (!_plan.clamp_reported && h_target < hmin + 0.1f) {
                _plan.clamp_reported = true;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22: TiltPos at TTLT_BF_HMIN %.2fm", (double)hmin);
            }
        } else if (h_target > hmin + 0.3f) {
            _plan.clamp_reported = false;
        }
    }

    // Track-3 M22SafetyShield post-shaper NED 3D half-space projection + spring pullback (Mode 29)
    {
        const Vector3p pos_act_m = pos_control->get_pos_estimate_NED_m();
        const Vector3f xT = R.colx();
        const auto sact = copter.m22_safety_shield.apply_shield(
            R, xT, pos_act_m, pos_ned_m, _plan.vel_t_ms, _plan.accel_t_mss, false, false);
        if (sact.clamped) {
            clamped = true;
        }
    }

    const Vector3f vel_ned = R * _plan.vel_t_ms;
    Vector3f accel_ned = R * _plan.accel_t_mss;
    // Horizontal damping feedforward (LOIT_M22_DRAG, same as the Loiter vector feedforward):
    // without it the horizontal part lags the vertical part and diagonal paths bow.
    const float drag = loiter_nav->get_m22_drag();
    const Vector2f accel_drag_ne = vel_ned.xy() * drag;
    accel_ned.xy() += accel_drag_ne;
    // Rotating frame (yaw stick or tilting while moving): a velocity fixed in T turns in NED, which
    // needs omega x v. Steps such as a heading reset are not real rotation and are ignored.
    const float psi_rate = wrap_PI(psi - _plan.psi_rad) / dt;
    const float th_rate = (th - _plan.th_rad) / dt;
    _plan.psi_rad = psi;
    _plan.th_rad = th;
    if (fabsf(psi_rate) < radians(360.0f) && fabsf(th_rate) < radians(90.0f)) {
        accel_ned += (down * psi_rate + right * th_rate) % vel_ned;
    }
    // Vertical feedforward: the horizontal thrust follows the plan directly through the arm joints, but the
    // throttle only follows it through the acceleration error, a filter and the motors. Give the throttle for
    // the planned acceleration now, a little ahead of time, so both parts of a diagonal path stay together.
    const float jerk_d = constrain_float((accel_ned.z - _plan.accel_d_mss) / dt, -jerk, jerk);
    _plan.accel_d_mss = accel_ned.z;
    _plan.jerk_d_msss += (jerk_d - _plan.jerk_d_msss) * calc_lowpass_alpha_dt(dt, 5.0f);
    const float zff = constrain_float(copter._tritilt.bf_zff, 0.0f, 1.5f);
    const float zlead = constrain_float(copter._tritilt.bf_zlead, 0.0f, 0.3f);
    float ff_d_mss = constrain_float(zff * (accel_ned.z + _plan.jerk_d_msss * zlead), -2.0f * acc, 2.0f * acc);
    copter.m22_safety_shield.clamp_final_accel_ned(accel_ned, ff_d_mss);
    pos_control->set_planned_accel_ff_D_mss(ff_d_mss);

    pos_ned_m += (vel_ned * dt).topostype();
    pos_control->set_pos_vel_accel_NED_m(pos_ned_m, vel_ned, accel_ned);
    // Hold position harder than the other modes and compensate the observed disturbance. Not when we might be
    // landed: ground friction would be taken for a disturbance. The position controller hands over without a step.
    if (!copter.ap.land_complete_maybe) {
        pos_control->NE_set_disturbance_rejection(copter._tritilt.bf_vp, copter._tritilt.bf_vi,
                                                  copter._tritilt.bf_dwo, copter._tritilt.bf_dlam, accel_drag_ne,
                                                  copter._tritilt.bf_frz, copter._tritilt.bf_dwr);
        pos_control->D_set_accel_gains(copter._tritilt.bf_zp, copter._tritilt.bf_zi);
    }
    pos_control->NE_update_controller();

#if HAL_LOGGING_ENABLED
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _plan.log_ms >= 40U) {
        _plan.log_ms = now_ms;
        // @LoggerMessage: M22B
        // @Description: M22 TiltPos translation planner
        // @Field: TimeUS: Time since system startup
        // @Field: Th: pitch offset used for the frame (deg)
        // @Field: CX: commanded velocity along the tilted nose (m/s)
        // @Field: CY: commanded velocity to the right (m/s)
        // @Field: CZ: commanded velocity perpendicular to the nose, up positive (m/s)
        // @Field: VX: planner velocity along the tilted nose (m/s)
        // @Field: VY: planner velocity to the right (m/s)
        // @Field: VZ: planner velocity perpendicular to the nose, up positive (m/s)
        // @Field: H: planner target height above home (m), 0 when the height limit is off
        // @Field: ZFF: vertical acceleration feedforward (m/s/s), down positive
        // @Field: Clmp: 1 while the minimum height removes the descending part
        AP::logger().WriteStreaming("M22B", "TimeUS,Th,CX,CY,CZ,VX,VY,VZ,H,ZFF,Clmp", "QfffffffffB",
                                    AP_HAL::micros64(), copter._tritilt.pitch_off_deg,
                                    vel_cmd.x, vel_cmd.y, vel_cmd.z,
                                    _plan.vel_t_ms.x, _plan.vel_t_ms.y, _plan.vel_t_ms.z,
                                    h_target, ff_d_mss, (uint8_t)clamped);
        const Vector2f &dist = pos_control->NE_get_disturbance_mss();
        const Vector2f &comp = pos_control->NE_get_disturbance_comp_mss();
        // @LoggerMessage: M22D
        // @Description: M22 TiltPos horizontal disturbance observer
        // @Field: TimeUS: Time since system startup
        // @Field: DN: observed disturbance acceleration, north (m/s/s)
        // @Field: DE: observed disturbance acceleration, east (m/s/s)
        // @Field: CN: compensation applied, north (m/s/s)
        // @Field: CE: compensation applied, east (m/s/s)
        // @Field: Fz: 1 while the horizontal I term is held because of a push
        AP::logger().WriteStreaming("M22D", "TimeUS,DN,DE,CN,CE,Fz", "QffffB",
                                    AP_HAL::micros64(), dist.x, dist.y, comp.x, comp.y, (uint8_t)pos_control->NE_disturbance_i_frozen());
    }
#endif
}

float ModeTiltPos::wp_distance_m() const
{
    return loiter_nav->get_distance_to_target_m();
}

float ModeTiltPos::wp_bearing_deg() const
{
    return degrees(loiter_nav->get_bearing_to_target_rad());
}

#endif // MODE_TILTPOS_ENABLED
