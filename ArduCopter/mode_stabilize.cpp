#include "Copter.h"

/*
 * Init and run calls for stabilize flight mode
 */

// stabilize_run - runs the main stabilize controller
// should be called at 100hz or more
void ModeStabilize::run()
{
    const bool fwl_ground_mode       = copter.flywheel_leg.ground_mode_active();
    const bool fwl_ground_x_pos_hold = copter.flywheel_leg.ground_x_position_hold_active();

    // apply simple mode transform to pilot inputs
    update_simple_mode();

    // convert pilot input to lean angles
    float target_roll, target_pitch;
    get_pilot_desired_lean_angles(target_roll, target_pitch, copter.aparm.angle_max, copter.aparm.angle_max);

    if (fwl_ground_x_pos_hold) {
        if (!fwl_ground_loiter_target_inited) {
            loiter_nav->init_target();
            fwl_ground_loiter_target_inited = true;
        }
        // Ground 档只把 pitch 杆交给 Loiter 作为前后移动命令，松杆后由位置环定点。
        loiter_nav->set_pilot_desired_acceleration(0.0f, target_pitch);
        loiter_nav->update(false);
        target_pitch = loiter_nav->get_pitch();
    } else {
        fwl_ground_loiter_target_inited = false;
    }

    // get pilot's desired yaw rate
    float target_yaw_rate = get_pilot_desired_yaw_rate();

    if (fwl_ground_mode) {
        // Ground 档偏航由 FWL_TUN_CH 驱动轮腿差速，禁止旋翼响应遥控 yaw
        target_yaw_rate = 0.0f;
    }

    if (!motors->armed()) {
        // Motors should be Stopped
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (copter.ap.throttle_zero
               || (copter.air_mode == AirMode::AIRMODE_ENABLED && motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN)) {
        // throttle_zero is never true in air mode, but the motors should be allowed to go through ground idle
        // in order to facilitate the spoolup block

        // Attempting to Land
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    float pilot_desired_throttle = get_pilot_desired_throttle();

    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
        // Motors Stopped
        attitude_control->reset_yaw_target_and_rate();
        attitude_control->reset_rate_controller_I_terms();
        pilot_desired_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::GROUND_IDLE:
        // Landed
        attitude_control->reset_yaw_target_and_rate();
        if (!fwl_ground_mode) {
            attitude_control->reset_rate_controller_I_terms_smoothly();
        }
        pilot_desired_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        // clear landing flag above zero throttle
        if (!motors->limit.throttle_lower) {
            set_land_complete(false);
        }
        if (fwl_ground_mode) {
            // 跟随机体航向，避免航向保持与轮腿差速转向对抗
            attitude_control->reset_yaw_target_and_rate();
        }
        break;

    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        // do nothing
        break;
    }

    // call attitude controller
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(target_roll, target_pitch, target_yaw_rate);

    // output pilot's throttle
    attitude_control->set_throttle_out(pilot_desired_throttle, true, g.throttle_filt);
}
