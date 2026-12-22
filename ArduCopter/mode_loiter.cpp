#include "Copter.h"

#if MODE_LOITER_ENABLED

/*
 * Init and run calls for loiter flight mode
 */

// loiter_init - initialise loiter controller
bool ModeLoiter::init(bool ignore_checks)
{
    float target_roll_rad, target_pitch_rad;
    // convert pilot input to lean angles
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());

    // process pilot's roll and pitch input
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    loiter_nav->init_target();

#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
    // discard planner state left over from before a mode change
    _m22_bf.active = false;
#endif

    // initialise the vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

#if AC_PRECLAND_ENABLED
    _precision_loiter_active = false;
#endif

    return true;
}

#if AC_PRECLAND_ENABLED
bool ModeLoiter::do_precision_loiter()
{
    if (!_precision_loiter_enabled) {
        return false;
    }
    if (copter.ap.land_complete_maybe) {
        return false;        // don't move on the ground
    }
    // if the pilot *really* wants to move the vehicle, let them....
    if (loiter_nav->get_pilot_desired_acceleration_NE_mss().length() > 0.5) {
        return false;
    }
    if (!copter.precland.target_acquired()) {
        return false; // we don't have a good vector
    }
    return true;
}

void ModeLoiter::precision_loiter_xy()
{
    loiter_nav->clear_pilot_desired_acceleration();
    Vector2p target_pos_ne_m;
    Vector2f target_vel_ne_ms;
    if (!copter.precland.get_target_position_m(target_pos_ne_m)) {
        target_pos_ne_m = pos_control->get_pos_estimate_NED_m().xy();
    }
    // get the velocity of the target
    copter.precland.get_target_velocity_ms(pos_control->get_vel_estimate_NED_ms().xy(), target_vel_ne_ms);

    Vector2f zero;
    // target vel will remain zero if landing target is stationary
    pos_control->input_pos_vel_accel_NE_m(target_pos_ne_m, target_vel_ne_ms, zero);
    // run pos controller
    pos_control->NE_update_controller();
}
#endif

// loiter_run - runs the loiter controller
// should be called at 100hz or more
void ModeLoiter::run()
{
    float target_roll_rad, target_pitch_rad;
    float target_yaw_rate_rads = 0.0f;
    float target_climb_rate_ms = 0.0f;

    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // convert pilot input to lean angles
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());

    // process pilot's roll and pitch input
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    // get pilot's desired yaw rate
    target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();

    // get pilot desired climb rate
    target_climb_rate_ms = get_pilot_desired_climb_rate_ms();

    // relax loiter target if we might be landed
    if (copter.ap.land_complete_maybe) {
        loiter_nav->soften_for_landing();
    }

    // Loiter State Machine Determination
    AltHoldModeState loiter_state = get_alt_hold_state_D_ms(target_climb_rate_ms);

#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
    if (loiter_state != AltHoldModeState::Flying) {
        m22_body_frame_stop();
    }
#endif

    // Loiter State Machine
    switch (loiter_state) {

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

    case AltHoldModeState::Flying: {
        auto translation = AC_Loiter::Translation::STANDARD;
#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
        auto *att6 = AC_AttitudeControl_Multi_6DoF::get_singleton();
        if (att6 != nullptr && motors->thrust_dir_supported()) {
            translation = att6->use_thrust_dir() ? AC_Loiter::Translation::VECTOR : AC_Loiter::Translation::TILT;
        }
        if (m22_body_frame_update(translation, target_climb_rate_ms)) {
            break;
        }
#endif
#if AC_PRECLAND_ENABLED
        bool precision_loiter_old_state = _precision_loiter_active;
        if (do_precision_loiter()) {
            precision_loiter_xy();
            _precision_loiter_active = true;
        } else {
            _precision_loiter_active = false;
        }
        if (precision_loiter_old_state && !_precision_loiter_active) {
            // prec loiter was active, not any more, let's init again as user takes control
            loiter_nav->init_target();
        }
        // run loiter controller if we are not doing prec loiter
        if (!_precision_loiter_active) {
            loiter_nav->update(true, translation);
        }
#else
        loiter_nav->update(true, translation);
#endif


        // get avoidance adjusted climb rate
        target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);

#if AP_RANGEFINDER_ENABLED
        // update the vertical offset based on the surface measurement
        copter.surface_tracking.update_surface_offset();
#endif

        // Send the commanded climb rate to the position controller
        pos_control->D_set_pos_target_from_climb_rate_ms(target_climb_rate_ms);
        break;
    }
    }

    // call attitude controller
    attitude_control->input_thrust_vector_rate_heading_rads(loiter_nav->get_thrust_vector(), target_yaw_rate_rads, false);
    // run the vertical position controller and set output throttle
    pos_control->D_update_controller();
}

#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
#include <AP_Math/control.h>
#include <AP_Logger/AP_Logger.h>

// Leave body-frame translation; Loiter resumes from the current position controller targets.
void ModeLoiter::m22_body_frame_stop()
{
    if (_m22_bf.active) {
        _m22_bf.active = false;
        loiter_nav->init_target();
    }
}

// M22 body-frame translation (RC aux TRITILT_BODY_FRAME high, Loiter, 6DoF vector translation).
// Sticks give a velocity in the tilted body frame T: forward along the nose tilted by the
// pitch offset, right, and up perpendicular to the nose. One jerk-limited planner for the
// 3D velocity vector keeps start, cruise and braking on a straight line in T; the result is
// rotated to NED and handed to the position controller as position, velocity and acceleration targets.
// Returns true while active (the caller then skips the normal Loiter horizontal update).
bool ModeLoiter::m22_body_frame_update(AC_Loiter::Translation translation, float climb_rate_ms)
{
    const float dt = pos_control->get_dt_s();
    const bool want = copter._tritilt.body_frame_req &&
                      translation == AC_Loiter::Translation::VECTOR &&
                      isfinite(dt) && is_positive(dt) && dt < 0.1f;
    if (!want) {
        if (_m22_bf.active) {
            m22_body_frame_stop();
            gcs().send_text(MAV_SEVERITY_INFO, "M22: Translation frame LEVEL (Loiter)");
        }
        return false;
    }

    // T -> NED rotation: yaw (heading frame) then pitch offset about the body y axis.
    // Use the commanded attitude (pitch offset and attitude-target yaw), not the measured one:
    // a yaw disturbance then cannot turn the commanded path; only stick yaw rotates the frame.
    const float th = radians(copter._tritilt.pitch_off_deg);
    const float cth = cosf(th), sth = sinf(th);
    const float psi = attitude_control->get_att_target_euler_rad().z;
    const float cpsi = cosf(psi), spsi = sinf(psi);
    const Vector3f fwd {cpsi, spsi, 0.0f};
    const Vector3f right {-spsi, cpsi, 0.0f};
    const Vector3f down {0.0f, 0.0f, 1.0f};
    const Vector3f xT = fwd * cth - down * sth;     // tilted nose
    const Vector3f zT = -(fwd * sth + down * cth);  // up, perpendicular to the nose
    const Matrix3f R {Vector3f{xT.x, right.x, zT.x},
                      Vector3f{xT.y, right.y, zT.y},
                      Vector3f{xT.z, right.z, zT.z}};
    const Matrix3f Rt = R.transposed();

    if (!_m22_bf.active) {
        _m22_bf.active = true;
        _m22_bf.vel_t_ms = Rt * pos_control->get_vel_desired_NED_ms();
        _m22_bf.accel_t_mss = Rt * pos_control->get_accel_target_NED_mss();
        _m22_bf.th_rad = th;
        _m22_bf.psi_rad = psi;
        _m22_bf.clamp_reported = false;
        gcs().send_text(MAV_SEVERITY_INFO, "M22: Translation frame BODY (pitch %.0f)", (double)copter._tritilt.pitch_off_deg);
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
    const Vector3f vel_err = vel_cmd - _m22_bf.vel_t_ms;
    const float err_len = vel_err.length();
    Vector3f accel_target;
    if (is_positive(err_len)) {
        const float a = MIN(sqrt_controller(err_len, jerk / acc, jerk, dt), acc);
        accel_target = vel_err * (a / err_len);
    }
    Vector3f accel_step = accel_target - _m22_bf.accel_t_mss;
    const float step_len = accel_step.length();
    if (step_len > jerk * dt) {
        accel_step *= (jerk * dt) / step_len;
    }
    _m22_bf.accel_t_mss += accel_step;
    _m22_bf.vel_t_ms += _m22_bf.accel_t_mss * dt;

    // Continue from the position controller's own target, not a private copy: it has already been
    // shifted by any EKF reset and limited to a bounded distance from the vehicle when blocked.
    Vector3p pos_ned_m = pos_control->get_pos_desired_NED_m();

    // minimum height: remove the descending part of the motion, keep the rest
    bool clamped = false;
    const float hmin = copter._tritilt.bf_hmin;
    float h_target = 0.0f;
    if (is_positive(hmin)) {
        float est_d_home;
        ahrs.get_relative_position_D_home(est_d_home);
        const float origin_to_home_d = pos_control->get_pos_estimate_NED_m().z - est_d_home;
        h_target = -(float)(pos_ned_m.z - origin_to_home_d);
        const Vector3f down_t = Rt * down;
        const float v_down = _m22_bf.vel_t_ms * down_t;
        // brake ahead of the limit instead of stopping on it, so the vehicle does not sink through
        const float kp = 2.0f;
        const float v_down_max = sqrt_controller(MAX(h_target - hmin, 0.0f), kp, acc, 0.0f);
        if (v_down > v_down_max) {
            _m22_bf.vel_t_ms -= down_t * (v_down - v_down_max);
            const float a_down = _m22_bf.accel_t_mss * down_t;
            const float a_down_max = -MIN(kp * v_down_max, acc);
            if (a_down > a_down_max) {
                _m22_bf.accel_t_mss -= down_t * (a_down - a_down_max);
            }
            clamped = true;
            if (!_m22_bf.clamp_reported && h_target < hmin + 0.1f) {
                _m22_bf.clamp_reported = true;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22: body frame at TTLT_BF_HMIN %.2fm", (double)hmin);
            }
        } else if (h_target > hmin + 0.3f) {
            _m22_bf.clamp_reported = false;
        }
    }

    const Vector3f vel_ned = R * _m22_bf.vel_t_ms;
    Vector3f accel_ned = R * _m22_bf.accel_t_mss;
    // Horizontal damping feedforward (LOIT_M22_DRAG, same as the Loiter vector feedforward):
    // without it the horizontal part lags the vertical part and diagonal paths bow.
    const float drag = loiter_nav->get_m22_drag();
    accel_ned.x += vel_ned.x * drag;
    accel_ned.y += vel_ned.y * drag;
    // Rotating frame (yaw stick or tilting while moving): a velocity fixed in T turns in NED, which
    // needs omega x v. Steps such as a heading reset are not real rotation and are ignored.
    const float psi_rate = wrap_PI(psi - _m22_bf.psi_rad) / dt;
    const float th_rate = (th - _m22_bf.th_rad) / dt;
    _m22_bf.psi_rad = psi;
    _m22_bf.th_rad = th;
    if (fabsf(psi_rate) < radians(360.0f) && fabsf(th_rate) < radians(90.0f)) {
        accel_ned += (down * psi_rate + right * th_rate) % vel_ned;
    }
    pos_ned_m += (vel_ned * dt).topostype();
    pos_control->set_pos_vel_accel_NED_m(pos_ned_m, vel_ned, accel_ned);
    pos_control->NE_update_controller();

#if HAL_LOGGING_ENABLED
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _m22_bf.log_ms >= 40U) {
        _m22_bf.log_ms = now_ms;
        // @LoggerMessage: M22B
        // @Description: M22 body-frame translation planner
        // @Field: TimeUS: Time since system startup
        // @Field: Th: pitch offset used for the frame (deg)
        // @Field: CX: commanded velocity along the tilted nose (m/s)
        // @Field: CY: commanded velocity to the right (m/s)
        // @Field: CZ: commanded velocity perpendicular to the nose, up positive (m/s)
        // @Field: VX: planner velocity along the tilted nose (m/s)
        // @Field: VY: planner velocity to the right (m/s)
        // @Field: VZ: planner velocity perpendicular to the nose, up positive (m/s)
        // @Field: H: planner target height above home (m), 0 when the height limit is off
        // @Field: Clmp: 1 while the minimum height removes the descending part
        AP::logger().WriteStreaming("M22B", "TimeUS,Th,CX,CY,CZ,VX,VY,VZ,H,Clmp", "QffffffffB",
                                    AP_HAL::micros64(), copter._tritilt.pitch_off_deg,
                                    vel_cmd.x, vel_cmd.y, vel_cmd.z,
                                    _m22_bf.vel_t_ms.x, _m22_bf.vel_t_ms.y, _m22_bf.vel_t_ms.z,
                                    h_target, (uint8_t)clamped);
    }
#endif
    return true;
}
#endif

float ModeLoiter::wp_distance_m() const
{
    return loiter_nav->get_distance_to_target_m();
}

float ModeLoiter::wp_bearing_deg() const
{
    return degrees(loiter_nav->get_bearing_to_target_rad());
}

#endif
