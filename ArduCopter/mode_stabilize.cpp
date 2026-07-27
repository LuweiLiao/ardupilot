#include "Copter.h"

/*
 * Init and run calls for stabilize flight mode
 */

float ModeStabilize::get_fwl_ground_linear_throttle() const
{
    int16_t throttle_control = channel_throttle->get_control_in();
    throttle_control = constrain_int16(throttle_control, 0, 1000);

    int16_t mid_stick = copter.get_throttle_mid();
    if (mid_stick <= 0 || mid_stick >= 1000) {
        mid_stick = 500;
    }

    if (throttle_control < mid_stick) {
        return (float)throttle_control * 0.5f / (float)mid_stick;
    }
    return 0.5f + (float)(throttle_control - mid_stick) * 0.5f / (float)(1000 - mid_stick);
}

void ModeStabilize::run_fwl_ground_stabilize(float target_roll, float target_yaw_rate)
{
    (void)target_roll;
    (void)target_yaw_rate;

    if (copter.flywheel_leg.consume_ground_jump_rotor_integrator_reset()) {
        // 跳跃落地冲击后统一清除旋翼三轴角速度积分，避免残余力矩影响重新站立。
        attitude_control->reset_rate_controller_I_terms();
    }

    if (!motors->armed()) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (copter.ap.throttle_zero
               || (copter.air_mode == AirMode::AIRMODE_ENABLED && motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN)) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    float rotor_throttle = copter.flywheel_leg.map_ground_rotor_throttle(get_fwl_ground_linear_throttle());

    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms();
        }
        rotor_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::GROUND_IDLE:
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms_smoothly();
        }
        rotor_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        if (!motors->limit.throttle_lower) {
            set_land_complete(false);
        }
        break;

    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        break;
    }

    const float rotor_pitch_target = copter.flywheel_leg.ground_rotor_pitch_target_cd();
    const float rotor_roll_target  = copter.ahrs.roll_sensor;
    const bool  rotor_yaw_hold     = copter.flywheel_leg.ground_rotor_yaw_hold_active();

    // Ground 档锁定当前横滚目标，不拉平轮腿允许的静态横滚偏差。
    if (rotor_yaw_hold) {
        // 跳跃期间锁定触发瞬间航向，使用飞控原有航向角/角速度参数闭环。
        attitude_control->input_euler_angle_roll_pitch_yaw(rotor_roll_target,
                                                           rotor_pitch_target,
                                                           copter.flywheel_leg.ground_rotor_yaw_target_cd(),
                                                           true);
    } else {
        // 非跳跃期间旋翼不参与 Ground 航向闭环。
        attitude_control->reset_yaw_target_and_rate();
        attitude_control->get_rate_yaw_pid().reset_I();
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(rotor_roll_target, rotor_pitch_target, 0.0f);
    }
    // 轮腿 Ground 辅助只使用受限油门，不使用飞行姿态的倾角油门补偿，避免位置/姿态闭环把机器人带飞。
    attitude_control->set_throttle_out(rotor_throttle, false, g.throttle_filt);
}

// stabilize_run - runs the main stabilize controller
// should be called at 100hz or more
void ModeStabilize::run()
{
    // apply simple mode transform to pilot inputs
    update_simple_mode();

    // convert pilot input to lean angles
    float target_roll, target_pitch;
    get_pilot_desired_lean_angles(target_roll, target_pitch, copter.aparm.angle_max, copter.aparm.angle_max);

    // get pilot's desired yaw rate
    float target_yaw_rate = get_pilot_desired_yaw_rate();

    if (copter.flywheel_leg.ground_mode_active()) {
        run_fwl_ground_stabilize(target_roll, target_yaw_rate);
        return;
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
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms();
        }
        pilot_desired_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::GROUND_IDLE:
        // Landed
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms_smoothly();
        }
        pilot_desired_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        // clear landing flag above zero throttle
        if (!motors->limit.throttle_lower) {
            set_land_complete(false);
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
