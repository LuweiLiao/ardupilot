#include "Copter.h"

#if MODE_LOITER_ENABLED

namespace {
constexpr float FWL_GROUND_LOITER_PILOT_NEUTRAL_CD = 100.0f; // 俯仰/滚转杆量死区 (cd)
}

/*
 * Init and run calls for loiter flight mode
 */

// loiter_init - initialise loiter controller
bool ModeLoiter::init(bool ignore_checks)
{
    if (!copter.failsafe.radio) {
        float target_roll, target_pitch;
        // apply SIMPLE mode transform to pilot inputs
        update_simple_mode();

        // convert pilot input to lean angles
        get_pilot_desired_lean_angles(target_roll, target_pitch, loiter_nav->get_angle_max_cd(), attitude_control->get_althold_lean_angle_max_cd());

        // process pilot's roll and pitch input
        loiter_nav->set_pilot_desired_acceleration(target_roll, target_pitch);
    } else {
        // clear out pilot desired acceleration in case radio failsafe event occurs and we do not switch to RTL for some reason
        loiter_nav->clear_pilot_desired_acceleration();
    }
    loiter_nav->init_target(inertial_nav.get_position_xy_cm());
    fwl_ground_x_hold_inited = false;
    fwl_ground_pilot_was_neutral = false;
    fwl_ground_body_x_odom_reset();
    if (copter.flywheel_leg.ground_mode_active()) {
        pos_control->relax_z_controller(0.0f);
    }

    // initialise the vertical position controller
    if (!pos_control->is_active_z()) {
        pos_control->init_z_controller();
    }

    // set vertical speed and acceleration limits
    pos_control->set_max_speed_accel_z(-get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    pos_control->set_correction_speed_accel_z(-get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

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
    if (copter.flywheel_leg.ground_x_position_hold_active()) {
        return false;
    }
    if (copter.ap.land_complete_maybe) {
        return false;        // don't move on the ground
    }
    // if the pilot *really* wants to move the vehicle, let them....
    if (loiter_nav->get_pilot_desired_acceleration().length() > 50.0f) {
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
    Vector2f target_pos, target_vel;
    if (!copter.precland.get_target_position_cm(target_pos)) {
        target_pos = inertial_nav.get_position_xy_cm();
    }
    // get the velocity of the target
    copter.precland.get_target_velocity_cms(inertial_nav.get_velocity_xy_cms(), target_vel);

    Vector2f zero;
    Vector2p landing_pos = target_pos.topostype();
    // target vel will remain zero if landing target is stationary
    pos_control->input_pos_vel_accel_xy(landing_pos, target_vel, zero);
    // run pos controller
    pos_control->update_xy_controller();
}
#endif

// 机体系 X 里程：仅用 NE 位移在机头方向上的投影积分，与航向转角解耦
void ModeLoiter::fwl_ground_body_x_odom_reset()
{
    fwl_body_x_odom_cm = 0.0f;
    fwl_body_x_anchor_cm = 0.0f;
    fwl_body_odom_last_ne.zero();
    fwl_body_x_odom_inited = false;
}

void ModeLoiter::fwl_ground_body_x_odom_update()
{
    const Vector2f curr_pos = inertial_nav.get_position_xy_cm();
    if (!fwl_body_x_odom_inited) {
        fwl_body_odom_last_ne = curr_pos;
        fwl_body_x_odom_inited = true;
        return;
    }

    const Vector2f delta_ne = curr_pos - fwl_body_odom_last_ne;
    fwl_body_odom_last_ne = curr_pos;
    const Vector2f delta_body = copter.ahrs.earth_to_body2D(delta_ne);
    fwl_body_x_odom_cm += delta_body.x;
}

void ModeLoiter::fwl_ground_body_x_reanchor()
{
    fwl_ground_body_x_odom_update();
    fwl_body_x_anchor_cm = fwl_body_x_odom_cm;
    pos_control->init_xy_controller_stopping_point();
}

// 仅机体系 X 位置误差 -> pitch；横向与航向不参与
float ModeLoiter::fwl_ground_body_x_pitch_cd(float pilot_pitch_cd) const
{
    const float err_x_cm = fwl_body_x_anchor_cm - fwl_body_x_odom_cm;
    const Vector2f curr_pos = inertial_nav.get_position_xy_cm();
    const Vector2f target_ne = curr_pos + copter.ahrs.body_to_earth2D(Vector2f(err_x_cm, 0.0f));
    pos_control->set_pos_desired_xy_cm(target_ne);
    pos_control->update_xy_controller();

    float pitch_cd = pos_control->get_pitch_cd();
    const float angle_max_cd = loiter_nav->get_angle_max_cd();
    return constrain_float(pitch_cd + pilot_pitch_cd, -angle_max_cd, angle_max_cd);
}

// FWL Ground 档在 Loiter 模式下的专用运行逻辑：保留 Z 高度闭环；XPOS 时仅机体系 X（前向）位置闭环
void ModeLoiter::run_fwl_ground_loiter(float target_roll, float target_pitch, float target_yaw_rate)
{
    const bool fwl_ground_x_pos_hold = copter.flywheel_leg.ground_x_position_hold_active();
    const bool fwl_rotor_yaw_assist = copter.flywheel_leg.ground_rotor_assist_active();
    const bool fwl_ground_z_hold = copter.flywheel_leg.ground_z_hold_enabled();

    if (!fwl_ground_z_hold) {
        pos_control->relax_z_controller(0.0f);
    }

    if (!motors->armed()) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (copter.ap.throttle_zero
               || (copter.air_mode == AirMode::AIRMODE_ENABLED && motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN)) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    int16_t throttle_control = channel_throttle->get_control_in();
    throttle_control = constrain_int16(throttle_control, 0, 1000);

    float target_climb_rate = get_pilot_desired_climb_rate(throttle_control);
    target_climb_rate = constrain_float(target_climb_rate, -get_pilot_speed_dn(), g.pilot_speed_up);

    int16_t mid_stick = copter.get_throttle_mid();
    if (mid_stick <= 0 || mid_stick >= 1000) {
        mid_stick = 500;
    }

    float pilot_throttle;
    if (throttle_control < mid_stick) {
        pilot_throttle = (float)throttle_control * 0.5f / (float)mid_stick;
    } else {
        pilot_throttle = 0.5f + (float)(throttle_control - mid_stick) * 0.5f / (float)(1000 - mid_stick);
    }

    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
        attitude_control->reset_yaw_target_and_rate();
        attitude_control->reset_rate_controller_I_terms();
        pos_control->relax_z_controller(0.0f);
        copter.flywheel_leg.clear_ground_body_height_target();
        fwl_ground_x_hold_inited = false;
        fwl_ground_pilot_was_neutral = false;
        fwl_ground_body_x_odom_reset();
        break;

    case AP_Motors::SpoolState::GROUND_IDLE:
        attitude_control->reset_yaw_target_and_rate();
        pos_control->relax_z_controller(0.0f);
        copter.flywheel_leg.clear_ground_body_height_target();
        fwl_ground_x_hold_inited = false;
        fwl_ground_pilot_was_neutral = false;
        fwl_ground_body_x_odom_reset();
        break;

    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        if (!motors->limit.throttle_lower) {
            set_land_complete(false);
        }
        if (!fwl_rotor_yaw_assist) {
            attitude_control->reset_yaw_target_and_rate();
        }
        if (!fwl_ground_z_hold) {
            break;
        }
#if AP_RANGEFINDER_ENABLED
        copter.surface_tracking.update_surface_offset();
#endif
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);
        pos_control->set_pos_target_z_from_climb_rate_cm(target_climb_rate);
        {
            int32_t rangefinder_height_cm;
            if (copter.get_rangefinder_height_interpolated_cm(rangefinder_height_cm)) {
                const float z_target_delta_cm = pos_control->get_pos_target_z_cm() - inertial_nav.get_position_z_up_cm();
                const float body_height_target_mm = copter.flywheel_leg.body_height_from_rangefinder_cm((float)rangefinder_height_cm)
                                                    + z_target_delta_cm * 10.0f;
                copter.flywheel_leg.set_ground_body_height_target_mm(body_height_target_mm);
            } else {
                copter.flywheel_leg.clear_ground_body_height_target();
            }
        }
        break;

    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        break;
    }

    const float yaw_rate_target = fwl_rotor_yaw_assist ? copter.flywheel_leg.ground_rotor_yaw_rate_cd() : target_yaw_rate;

    if (fwl_ground_x_pos_hold) {
        const bool pilot_neutral = (fabsf(target_roll) < FWL_GROUND_LOITER_PILOT_NEUTRAL_CD)
                                   && (fabsf(target_pitch) < FWL_GROUND_LOITER_PILOT_NEUTRAL_CD);
        if (!fwl_ground_x_hold_inited) {
            fwl_ground_body_x_odom_reset();
            fwl_ground_body_x_reanchor();
            fwl_ground_x_hold_inited = true;
        } else if (pilot_neutral && !fwl_ground_pilot_was_neutral) {
            fwl_ground_body_x_reanchor();
        }
        fwl_ground_pilot_was_neutral = pilot_neutral;

        fwl_ground_body_x_odom_update();
        const float pitch_cd = pilot_neutral ? fwl_ground_body_x_pitch_cd(0.0f) : target_pitch;
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(target_roll, pitch_cd, yaw_rate_target);
    } else {
        fwl_ground_x_hold_inited = false;
        fwl_ground_pilot_was_neutral = false;
        fwl_ground_body_x_odom_reset();
        loiter_nav->clear_pilot_desired_acceleration();
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(target_roll, target_pitch, yaw_rate_target);
    }

    if (fwl_ground_z_hold) {
        pos_control->update_z_controller();
    } else {
        copter.flywheel_leg.clear_ground_body_height_target();
        attitude_control->set_throttle_out(copter.flywheel_leg.map_ground_rotor_throttle(pilot_throttle), true, g.throttle_filt);
    }
}

// loiter_run - runs the loiter controller
// should be called at 100hz or more
void ModeLoiter::run()
{
    float target_roll, target_pitch;
    float target_yaw_rate = 0.0f;
    float target_climb_rate = 0.0f;

    // set vertical speed and acceleration limits
    pos_control->set_max_speed_accel_z(-get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // process pilot inputs unless we are in radio failsafe
    if (!copter.failsafe.radio) {
        // apply SIMPLE mode transform to pilot inputs
        update_simple_mode();

        // convert pilot input to lean angles
        get_pilot_desired_lean_angles(target_roll, target_pitch, loiter_nav->get_angle_max_cd(), attitude_control->get_althold_lean_angle_max_cd());

        // get pilot's desired yaw rate
        target_yaw_rate = get_pilot_desired_yaw_rate();

        if (copter.flywheel_leg.ground_mode_active()) {
            run_fwl_ground_loiter(target_roll, target_pitch, 0.0f);
            return;
        }

        // get pilot desired climb rate
        target_climb_rate = get_pilot_desired_climb_rate(channel_throttle->get_control_in());
        target_climb_rate = constrain_float(target_climb_rate, -get_pilot_speed_dn(), g.pilot_speed_up);

        loiter_nav->set_pilot_desired_acceleration(target_roll, target_pitch);
    } else {
        // clear out pilot desired acceleration in case radio failsafe event occurs and we do not switch to RTL for some reason
        loiter_nav->clear_pilot_desired_acceleration();
    }

    // relax loiter target if we might be landed
    if (copter.ap.land_complete_maybe) {
        loiter_nav->soften_for_landing();
    }

    // run loiter xy controller and output roll/pitch (or thrust vector) to attitude controller
    const auto loiter_update_xy = [&]() {
        loiter_nav->update();
    };

    const auto loiter_output_attitude = [&]() {
        attitude_control->input_thrust_vector_rate_heading(loiter_nav->get_thrust_vector(), target_yaw_rate, false);
    };

    // Loiter State Machine Determination
    AltHoldModeState loiter_state = get_alt_hold_state(target_climb_rate);

    // Loiter State Machine
    switch (loiter_state) {

    case AltHoldModeState::MotorStopped:
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms();
        }
        attitude_control->reset_yaw_target_and_rate();
        pos_control->relax_z_controller(0.0f);   // forces throttle output to decay to zero
        loiter_nav->init_target();
        loiter_update_xy();
        loiter_output_attitude();
        break;

    case AltHoldModeState::Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        FALLTHROUGH;

    case AltHoldModeState::Landed_Pre_Takeoff:
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms_smoothly();
        }
        loiter_nav->init_target();
        loiter_update_xy();
        loiter_output_attitude();
        pos_control->relax_z_controller(0.0f);   // forces throttle output to decay to zero
        break;

    case AltHoldModeState::Takeoff:
        // initiate take-off
        if (!takeoff.running()) {
            takeoff.start(constrain_float(g.pilot_takeoff_alt,0.0f,1000.0f));
        }

        // get avoidance adjusted climb rate
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);

        // set position controller targets adjusted for pilot input
        takeoff.do_pilot_takeoff(target_climb_rate);

        // run loiter controller
        loiter_update_xy();

        // call attitude controller
        loiter_output_attitude();
        break;

    case AltHoldModeState::Flying:
        // set motors to full range
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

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
            loiter_update_xy();
        }
#else
        loiter_update_xy();
#endif

        // call attitude controller
        loiter_output_attitude();

        // get avoidance adjusted climb rate
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);

#if AP_RANGEFINDER_ENABLED
        // update the vertical offset based on the surface measurement
        copter.surface_tracking.update_surface_offset();
#endif

        // Send the commanded climb rate to the position controller
        pos_control->set_pos_target_z_from_climb_rate_cm(target_climb_rate);
        break;
    }

    // run the vertical position controller and set output throttle
    pos_control->update_z_controller();
}

uint32_t ModeLoiter::wp_distance() const
{
    return loiter_nav->get_distance_to_target();
}

int32_t ModeLoiter::wp_bearing() const
{
    return loiter_nav->get_bearing_to_target();
}

#endif
