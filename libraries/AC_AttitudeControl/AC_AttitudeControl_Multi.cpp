#include "AC_AttitudeControl_Multi.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/m22_route2_math.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AC_PID/AC_PID.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Motors/AP_Motors_config.h>
#if AP_MOTORS_TRI_M22_ENABLED
#include <AP_Motors/AP_MotorsTri_M22.h>
#endif

// table of user settable parameters
const AP_Param::GroupInfo AC_AttitudeControl_Multi::var_info[] = {
    // parameters from parent vehicle
    AP_NESTEDGROUPINFO(AC_AttitudeControl, 0),

    // @Param: RAT_RLL_P
    // @DisplayName: Roll axis rate controller P gain
    // @Description: Roll axis rate controller P gain.  Corrects in proportion to the difference between the desired roll rate vs actual roll rate
    // @Units: s/rad
    // @Range: 0.01 0.5
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_RLL_I
    // @DisplayName: Roll axis rate controller I gain
    // @Description: Roll axis rate controller I gain.  Corrects long-term difference in desired roll rate vs actual roll rate
    // @Units: 1/rad
    // @Range: 0.01 2.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_RLL_IMAX
    // @DisplayName: Roll axis rate controller I gain maximum
    // @Description: Roll axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_RLL_D
    // @DisplayName: Roll axis rate controller D gain
    // @Description: Roll axis rate controller D gain.  Compensates for short-term change in desired roll rate vs actual roll rate
    // @Units: s^2/rad
    // @Range: 0.0 0.05
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FF
    // @DisplayName: Roll axis rate controller feed forward
    // @Description: Roll axis rate controller feed forward
    // @Units: s/rad
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_RLL_FLTT
    // @DisplayName: Roll axis rate controller target frequency in Hz
    // @Description: Roll axis rate controller target frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTE
    // @DisplayName: Roll axis rate controller error frequency in Hz
    // @Description: Roll axis rate controller error frequency in Hz
    // @Range: 0 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_FLTD
    // @DisplayName: Roll axis rate controller derivative frequency in Hz
    // @Description: Roll axis rate controller derivative frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_RLL_SMAX
    // @DisplayName: Roll slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_RLL_PDMX
    // @DisplayName: Roll axis rate controller PD sum maximum
    // @Description: Roll axis rate controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1
    // @Increment: 0.01

    // @Param: RAT_RLL_D_FF
    // @DisplayName: Roll Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Units: s^2/rad
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_RLL_NTF
    // @DisplayName: Roll Target notch filter index
    // @Description: Roll Target notch filter index, zero disables
    // @Range: 0 8
    // @User: Advanced

    // @Param: RAT_RLL_NEF
    // @DisplayName: Roll Error notch filter index
    // @Description: Roll Error notch filter index, zero disables
    // @Range: 0 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_roll, "RAT_RLL_", 1, AC_AttitudeControl_Multi, AC_PID),

    // @Param: RAT_PIT_P
    // @DisplayName: Pitch axis rate controller P gain
    // @Description: Pitch axis rate controller P gain.  Corrects in proportion to the difference between the desired pitch rate vs actual pitch rate output
    // @Units: s/rad
    // @Range: 0.01 0.50
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_PIT_I
    // @DisplayName: Pitch axis rate controller I gain
    // @Description: Pitch axis rate controller I gain.  Corrects long-term difference in desired pitch rate vs actual pitch rate
    // @Units: 1/rad
    // @Range: 0.01 2.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_PIT_IMAX
    // @DisplayName: Pitch axis rate controller I gain maximum
    // @Description: Pitch axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_PIT_D
    // @DisplayName: Pitch axis rate controller D gain
    // @Description: Pitch axis rate controller D gain.  Compensates for short-term change in desired pitch rate vs actual pitch rate
    // @Units: s^2/rad
    // @Range: 0.0 0.05
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FF
    // @DisplayName: Pitch axis rate controller feed forward
    // @Description: Pitch axis rate controller feed forward
    // @Units: s/rad
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_PIT_FLTT
    // @DisplayName: Pitch axis rate controller target frequency in Hz
    // @Description: Pitch axis rate controller target frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTE
    // @DisplayName: Pitch axis rate controller error frequency in Hz
    // @Description: Pitch axis rate controller error frequency in Hz
    // @Range: 0 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_FLTD
    // @DisplayName: Pitch axis rate controller derivative frequency in Hz
    // @Description: Pitch axis rate controller derivative frequency in Hz
    // @Range: 5 100
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_PIT_SMAX
    // @DisplayName: Pitch slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_PIT_PDMX
    // @DisplayName: Pitch axis rate controller PD sum maximum
    // @Description: Pitch axis rate controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1
    // @Increment: 0.01

    // @Param: RAT_PIT_D_FF
    // @DisplayName: Pitch Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Units: s^2/rad
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_PIT_NTF
    // @DisplayName: Pitch Target notch filter index
    // @Description: Pitch Target notch filter index, zero disables
    // @Range: 0 8
    // @User: Advanced

    // @Param: RAT_PIT_NEF
    // @DisplayName: Pitch Error notch filter index
    // @Description: Pitch Error notch filter index, zero disables
    // @Range: 0 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_pitch, "RAT_PIT_", 2, AC_AttitudeControl_Multi, AC_PID),

    // @Param: RAT_YAW_P
    // @DisplayName: Yaw axis rate controller P gain
    // @Description: Yaw axis rate controller P gain.  Corrects in proportion to the difference between the desired yaw rate vs actual yaw rate
    // @Units: s/rad
    // @Range: 0.10 2.50
    // @Increment: 0.005
    // @User: Standard

    // @Param: RAT_YAW_I
    // @DisplayName: Yaw axis rate controller I gain
    // @Description: Yaw axis rate controller I gain.  Corrects long-term difference in desired yaw rate vs actual yaw rate
    // @Units: 1/rad
    // @Range: 0.010 1.0
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_YAW_IMAX
    // @DisplayName: Yaw axis rate controller I gain maximum
    // @Description: Yaw axis rate controller I gain maximum.  Constrains the maximum that the I term will output
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Standard

    // @Param: RAT_YAW_D
    // @DisplayName: Yaw axis rate controller D gain
    // @Description: Yaw axis rate controller D gain.  Compensates for short-term change in desired yaw rate vs actual yaw rate
    // @Units: s^2/rad
    // @Range: 0.000 0.02
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_YAW_FF
    // @DisplayName: Yaw axis rate controller feed forward
    // @Description: Yaw axis rate controller feed forward
    // @Units: s/rad
    // @Range: 0 0.5
    // @Increment: 0.001
    // @User: Standard

    // @Param: RAT_YAW_FLTT
    // @DisplayName: Yaw axis rate controller target frequency in Hz
    // @Description: Yaw axis rate controller target frequency in Hz
    // @Range: 1 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTE
    // @DisplayName: Yaw axis rate controller error frequency in Hz
    // @Description: Yaw axis rate controller error frequency in Hz
    // @Range: 0 20
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_FLTD
    // @DisplayName: Yaw axis rate controller derivative frequency in Hz
    // @Description: Yaw axis rate controller derivative frequency in Hz
    // @Range: 5 50
    // @Increment: 1
    // @Units: Hz
    // @User: Standard

    // @Param: RAT_YAW_SMAX
    // @DisplayName: Yaw slew rate limit
    // @Description: Sets an upper limit on the slew rate produced by the combined P and D gains. If the amplitude of the control action produced by the rate feedback exceeds this value, then the D+P gain is reduced to respect the limit. This limits the amplitude of high frequency oscillations caused by an excessive gain. The limit should be set to no more than 25% of the actuators maximum slew rate to allow for load effects. Note: The gain will not be reduced to less than 10% of the nominal value. A value of zero will disable this feature.
    // @Range: 0 200
    // @Increment: 0.5
    // @User: Advanced

    // @Param: RAT_YAW_PDMX
    // @DisplayName: Yaw axis rate controller PD sum maximum
    // @Description: Yaw axis rate controller PD sum maximum.  The maximum/minimum value that the sum of the P and D term can output
    // @Range: 0 1
    // @Increment: 0.01

    // @Param: RAT_YAW_D_FF
    // @DisplayName: Yaw Derivative FeedForward Gain
    // @Description: FF D Gain which produces an output that is proportional to the rate of change of the target
    // @Units: s^2/rad
    // @Range: 0 0.02
    // @Increment: 0.0001
    // @User: Advanced

    // @Param: RAT_YAW_NTF
    // @DisplayName: Yaw Target notch filter index
    // @Description: Yaw Target notch filter index, zero disables
    // @Range: 0 8
    // @User: Advanced

    // @Param: RAT_YAW_NEF
    // @DisplayName: Yaw Error notch filter index
    // @Description: Yaw Error notch filter index, zero disables
    // @Range: 0 8
    // @User: Advanced

    AP_SUBGROUPINFO(_pid_rate_yaw, "RAT_YAW_", 3, AC_AttitudeControl_Multi, AC_PID),

    // @Param: THR_MIX_MIN
    // @DisplayName: Throttle Mix Minimum
    // @Description: Throttle vs attitude control prioritisation used when landing (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.1 0.25
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MIN", 4, AC_AttitudeControl_Multi, _thr_mix_min, AC_ATTITUDE_CONTROL_MIN_DEFAULT),

    // @Param: THR_MIX_MAX
    // @DisplayName: Throttle Mix Maximum
    // @Description: Throttle vs attitude control prioritisation used during active flight (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.5 0.9
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MAX", 5, AC_AttitudeControl_Multi, _thr_mix_max, AC_ATTITUDE_CONTROL_MAX_DEFAULT),

    // @Param: THR_MIX_MAN
    // @DisplayName: Throttle Mix Manual
    // @Description: Throttle vs attitude control prioritisation used during manual flight (higher values mean we prioritise attitude control over throttle)
    // @Range: 0.1 0.9
    // @User: Advanced
    AP_GROUPINFO("THR_MIX_MAN", 6, AC_AttitudeControl_Multi, _thr_mix_man, AC_ATTITUDE_CONTROL_MAN_DEFAULT),

    // @Param: THR_G_BOOST
    // @DisplayName: Throttle-gain boost
    // @Description: Throttle-gain boost ratio. A value of 0 means no boosting is applied, a value of 1 means full boosting is applied. Describes the ratio increase that is applied to angle P and PD on pitch and roll.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("THR_G_BOOST", 7, AC_AttitudeControl_Multi, _throttle_gain_boost, 0.0f),

    // @Group: ESO_R_
    // @Path: AC_RateLESO.cpp
    AP_SUBGROUPINFO(_leso_roll, "ESO_R_", 8, AC_AttitudeControl_Multi, AC_RateLESO),

    // @Group: ESO_P_
    // @Path: AC_RateLESO.cpp
    AP_SUBGROUPINFO(_leso_pitch, "ESO_P_", 9, AC_AttitudeControl_Multi, AC_RateLESO),

    // @Group: ESO_Y_
    // @Path: AC_RateLESO.cpp
    AP_SUBGROUPINFO(_leso_yaw, "ESO_Y_", 10, AC_AttitudeControl_Multi, AC_RateLESO),

    AP_GROUPEND
};

AC_AttitudeControl_Multi::AC_AttitudeControl_Multi(AP_AHRS_View &ahrs, AP_MotorsMulticopter& motors) :
    AC_AttitudeControl(ahrs, motors),
    _motors_multi(motors)
{
    AP_Param::setup_object_defaults(this, var_info);

#if AP_FILTER_ENABLED
    set_notch_sample_rate(AP::scheduler().get_loop_rate_hz());
#endif
}

// Update Alt_Hold angle maximum
void AC_AttitudeControl_Multi::update_althold_lean_angle_max(float throttle_in)
{
    // calc maximum tilt angle based on throttle
    float thr_max = _motors_multi.get_throttle_thrust_max();

    // divide by zero check
    if (is_zero(thr_max)) {
        _althold_lean_angle_max_rad = 0.0f;
        return;
    }

    float althold_lean_angle_max = acosf(constrain_float(throttle_in / (AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX * thr_max), 0.0f, 1.0f));
    _althold_lean_angle_max_rad = _althold_lean_angle_max_rad + (_dt_s / (_dt_s + _angle_limit_tc)) * (althold_lean_angle_max - _althold_lean_angle_max_rad);
}

void AC_AttitudeControl_Multi::set_throttle_out(float throttle_in, bool apply_angle_boost, float filter_cutoff)
{
    _throttle_in = throttle_in;
    update_althold_lean_angle_max(throttle_in);
    _motors.set_throttle_filter_cutoff(filter_cutoff);
    if (apply_angle_boost) {
        // Apply angle boost
        throttle_in = get_throttle_boosted(throttle_in);
    } else {
        // Clear angle_boost for logging purposes
        _angle_boost = 0.0f;
    }
    _motors.set_throttle(throttle_in);
    _motors.set_throttle_avg_max(get_throttle_avg_max(MAX(throttle_in, _throttle_in)));
}

void AC_AttitudeControl_Multi::set_throttle_mix_max(float ratio)
{
    ratio = constrain_float(ratio, 0.0f, 1.0f);
    _throttle_rpy_mix_desired = (1.0f - ratio) * _thr_mix_min + ratio * _thr_mix_max;
}

// returns a throttle including compensation for roll/pitch angle
// throttle value should be 0 ~ 1
float AC_AttitudeControl_Multi::get_throttle_boosted(float throttle_in)
{
    if (!_angle_boost_enabled) {
        _angle_boost = 0;
        return throttle_in;
    }
    // inverted_factor is 1 for tilt angles below 84 degrees
    // inverted_factor reduces from 1 to 0 for tilt angles between 84 and 90 degrees

    float cos_tilt = _ahrs.cos_pitch() * _ahrs.cos_roll();
    float inverted_factor = constrain_float(10.0f * cos_tilt, 0.0f, 1.0f);
    float cos_tilt_target = cosf(_thrust_angle_rad);
    float boost_factor = 1.0f / constrain_float(cos_tilt_target, 0.1f, 1.0f);

    float throttle_out = throttle_in * inverted_factor * boost_factor;
    _angle_boost = constrain_float(throttle_out - throttle_in, -1.0f, 1.0f);
    return throttle_out;
}

// returns a throttle including compensation for roll/pitch angle
// throttle value should be 0 ~ 1
float AC_AttitudeControl_Multi::get_throttle_avg_max(float throttle_in)
{
    throttle_in = constrain_float(throttle_in, 0.0f, 1.0f);
    return MAX(throttle_in, throttle_in * MAX(0.0f, 1.0f - _throttle_rpy_mix) + _motors.get_throttle_hover() * _throttle_rpy_mix);
}

// get_throttle_pd_boost - pd boost on high throttle slew
float AC_AttitudeControl_Multi::get_throttle_pd_boost() const
{
    if (_motors.get_throttle_slew_rate() > AC_ATTITUDE_CONTROL_THR_G_BOOST_THRESH) {
        return constrain_float(_throttle_gain_boost + 1.0f, 1.0f, 2.0f);
    }
    return 1.0f;
}

// update_throttle_rpy_mix - slew set_throttle_rpy_mix to requested value
void AC_AttitudeControl_Multi::update_throttle_rpy_mix(float dt)
{
    // slew _throttle_rpy_mix to _throttle_rpy_mix_desired
    if (_throttle_rpy_mix < _throttle_rpy_mix_desired) {
        // increase quickly (i.e. from 0.1 to 0.9 in 0.4 seconds)
        _throttle_rpy_mix += MIN(2.0f * dt, _throttle_rpy_mix_desired - _throttle_rpy_mix);
    } else if (_throttle_rpy_mix > _throttle_rpy_mix_desired) {
        // reduce more slowly (from 0.9 to 0.1 in 1.6 seconds)
        _throttle_rpy_mix -= MIN(0.5f * dt, _throttle_rpy_mix - _throttle_rpy_mix_desired);

        // if the mix is still higher than that being used, reset immediately
        const float throttle_hover = _motors.get_throttle_hover();
        const float throttle_in = _motors.get_throttle();
        const float throttle_out = MAX(_motors.get_throttle_out(), throttle_in);
        float mix_used;
        // since throttle_out >= throttle_in at this point we don't need to check throttle_in < throttle_hover
        if (throttle_out < throttle_hover) {
            mix_used = (throttle_out - throttle_in) / (throttle_hover - throttle_in);
        } else {
            mix_used = throttle_out / throttle_hover;
        }

        _throttle_rpy_mix = MIN(_throttle_rpy_mix, MAX(mix_used, _throttle_rpy_mix_desired));
    }
    _throttle_rpy_mix = constrain_float(_throttle_rpy_mix, 0.1f, AC_ATTITUDE_CONTROL_MAX);
}

// Run the body-frame rate PIDs for one step of dt seconds and set the motor roll, pitch and
// yaw outputs. ang_vel_body_rads is the rate target in rad/s, passed in rather than read
// from _ang_vel_body_rads so the fast rate thread can supply its interpolated copy; the
// sysid rate offset is added to it here. gyro_rads is the measured body rate in rad/s.
void AC_AttitudeControl_Multi::rate_controller_run_dt(const Vector3f& gyro_rads, float dt, const Vector3f& ang_vel_body_rads)
{
    // take a copy of the target so that it can't be changed from under us.
    Vector3f ang_vel_body = ang_vel_body_rads;

    // boost pd on high throttle slew. Applied to a copy as this may run several times per main loop
    const float pd_boost = get_throttle_pd_boost();
    Vector3f pd_scale = _rate_modifiers.pd_scale;
    pd_scale *= Vector3f{pd_boost, pd_boost, 1.0f};

    // move throttle vs attitude mixing towards desired (called from here because this is conveniently called on every iteration)
    update_throttle_rpy_mix(dt);

    ang_vel_body += _rate_modifiers.sysid_ang_vel_body_rads;

    _rate_target_rads = ang_vel_body;
    _rate_gyro_rads = gyro_rads;
    _rate_gyro_time_us = AP_HAL::micros64();

    // Atomic reset consumption and airborne/achieved-control gating
    const bool reset_req = _leso_reset_req.exchange(false, std::memory_order_acq_rel);
    const bool grounded = _leso_grounded.load(std::memory_order_acquire);
    Vector3f u_eff_prev;
    uint8_t sat_mask = 0;
    const bool has_achieved = _motors.get_achieved_rpy_output(u_eff_prev, sat_mask);
    bool body_frame_active = false;
#if AP_MOTORS_TRI_M22_ENABLED
    const AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
    body_frame_active = (m22 != nullptr) && m22->get_body_frame_active();
#endif
    const bool leso_active = !reset_req && !grounded && has_achieved && body_frame_active && _motors.armed() &&
                             (_motors.get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED);

    float c_xz = 1.0f, s_xz = 0.0f;
    float k_x_axis = 1.0f, k_z_axis = 1.0f, k_diff_ref = 1.0f, k_spin_ref = 1.0f;
    bool lim_diff = _motors.limit.roll;
    bool lim_spin = _motors.limit.yaw;
    const bool has_xz_basis = _motors.get_body_thrust_xz_basis(
        c_xz, s_xz, k_x_axis, k_z_axis, k_diff_ref, k_spin_ref, lim_diff, lim_spin);

    float tgt_r = ang_vel_body.x;
    float gyr_r = gyro_rads.x;
    float tgt_y = ang_vel_body.z;
    float gyr_y = gyro_rads.z;
    Vector3f b0_sc(1.0f, 1.0f, 1.0f);
    if (has_xz_basis) {
        // Exact 2D orthogonal thrust-eigenbasis projection in Body X-Z:
        // _pid_rate_roll/_leso_roll ALWAYS control diff-lift (k_diff),
        // _pid_rate_yaw/_leso_yaw   ALWAYS control coax-spin (k_spin),
        // eliminating 45-deg Roll->Spin leakage, 10.3x integrator jump, and 90-deg LESO axis swap.
        M22Route2::xz_to_diff_spin(c_xz, s_xz, ang_vel_body.x, ang_vel_body.z, tgt_r, tgt_y);
        M22Route2::xz_to_diff_spin(c_xz, s_xz, gyro_rads.x,    gyro_rads.z,    gyr_r, gyr_y);
    } else {
        b0_sc = _motors.get_achieved_rpy_b0_scale();
    }

    float u_eso_r = 0.0f;
    float u_eso_p = 0.0f;
    float u_eso_y = 0.0f;
    // Note: in body-frame mode, update_body_achieved_torque() already projects u_eff_prev (ax=0 diff, ax=1 pitch, ax=2 spin)
    // into the exact same (c_xz, s_xz) eigenbasis as (gyr_r, gyro_rads.y, gyr_y) above.
    // Pass raw achieved control + physical b0_sc directly into AC_RateLESO so internal states (_z1,_z2,_u_lag)
    // remain strictly in physical rad/s & rad/s^2 units with zero clipping or scale-jump discontinuity (Final-A P1-N2).
    // M22 contact freeze: snapshot the request (written by Mode 30 on the main thread) once per run.
    // Axis index order: 0 = diff/roll, 1 = pitch, 2 = spin/yaw.
    ContactAxisMode c_mode[3] { ContactAxisMode::NORMAL, ContactAxisMode::NORMAL, ContactAxisMode::NORMAL };
    float c_z2[3] {}, c_i[3] {}, c_tc[3] {};
    {
        WITH_SEMAPHORE(_contact_sem);
        if (reset_req) {
            // A deliberate I/observer reset always cancels any contact freeze request. P2-1: the refresh stamp
            // is cleared too, and requests refreshed within CONTACT_HOLD_EXPIRE_MS after the reset are ignored,
            // so the next main-loop HOLD cannot pin the integrators straight back to the pre-reset snapshot.
            const uint32_t reset_ms = MAX(AP_HAL::millis(), 1U);
            for (uint8_t ax = 0; ax < 3; ax++) {
                _contact_req.mode[ax] = ContactAxisMode::NORMAL;
                _contact_req.refresh_ms[ax] = 0U;
            }
            _contact_req.reset_ms = reset_ms;
        }
        const uint32_t now_ms = AP_HAL::millis();
        for (uint8_t ax = 0; ax < 3; ax++) {
            const bool fresh = (_contact_req.refresh_ms[ax] != 0U) &&
                               ((now_ms - _contact_req.refresh_ms[ax]) <= CONTACT_HOLD_EXPIRE_MS);
            c_mode[ax] = fresh ? _contact_req.mode[ax] : ContactAxisMode::NORMAL;
            c_z2[ax] = _contact_req.z2_tgt[ax];
            c_i[ax] = _contact_req.i_tgt[ax];
            c_tc[ax] = _contact_req.tc[ax];
        }
    }
    const bool contact_allowed = leso_active && !_rate_modifiers.leso_relax && _motors.armed();
    uint8_t applied_mask = 0;
    float l2_sc[3] { 1.0f, 1.0f, 1.0f };
    for (uint8_t ax = 0; ax < 3; ax++) {
        if (!contact_allowed) {
            c_mode[ax] = ContactAxisMode::NORMAL;
        }
        if (c_mode[ax] == ContactAxisMode::RAMP && _contact_ramp_done[ax]) {
            // slow release already completed for this request: fully normal
            c_mode[ax] = ContactAxisMode::NORMAL;
        } else if (c_mode[ax] == ContactAxisMode::RAMP) {
            if (_contact_mode_prev[ax] != ContactAxisMode::RAMP) {
                _contact_ramp_g[ax] = 0.01f;
            }
            const float tc = (isfinite(c_tc[ax]) && is_positive(c_tc[ax])) ? c_tc[ax] : 5.0f;
            _contact_ramp_g[ax] = 1.0f - (1.0f - _contact_ramp_g[ax]) * expf(-dt / tc);
            if (_contact_ramp_g[ax] >= 0.99f) {
                _contact_ramp_g[ax] = 1.0f;
                _contact_ramp_done[ax] = true;
                c_mode[ax] = ContactAxisMode::NORMAL;
            } else {
                l2_sc[ax] = _contact_ramp_g[ax];
            }
        } else {
            _contact_ramp_g[ax] = 1.0f;
            _contact_ramp_done[ax] = false;
        }
        _contact_mode_prev[ax] = c_mode[ax];
        if (c_mode[ax] != ContactAxisMode::NORMAL) {
            static const uint8_t contract_bit[3] { CONTACT_AXIS_DIFF, CONTACT_AXIS_PITCH, CONTACT_AXIS_SPIN };
            applied_mask |= contract_bit[ax];
        }
    }
    _contact_applied_mask.store(applied_mask, std::memory_order_relaxed);

    auto leso_step = [&](AC_RateLESO &leso, uint8_t ax, float gyr, float u_prev, bool sat, float b0) -> float {
        switch (c_mode[ax]) {
        case ContactAxisMode::HOLD:
            return leso.hold_at_snapshot(gyr, u_prev, dt, c_z2[ax], b0);
        case ContactAxisMode::RELAX:
            return leso.relax_toward(gyr, u_prev, dt, c_z2[ax], c_tc[ax], b0);
        case ContactAxisMode::RAMP:
        case ContactAxisMode::NORMAL:
            break;
        }
        return leso.update(gyr, u_prev, dt, leso_active, sat, b0, l2_sc[ax]);
    };

    if (leso_active && _rate_modifiers.leso_relax) {
        const float tc = _rate_modifiers.leso_relax_tc;
        u_eso_r = _leso_roll.relax(gyr_r, u_eff_prev.x, dt, tc, b0_sc.x);
        u_eso_p = _leso_pitch.relax(gyro_rads.y, u_eff_prev.y, dt, tc, b0_sc.y);
        u_eso_y = _leso_yaw.relax(gyr_y, u_eff_prev.z, dt, tc, b0_sc.z);
    } else {
        u_eso_r = leso_step(_leso_roll, 0, gyr_r, u_eff_prev.x, (sat_mask & (1U << 0)) != 0, b0_sc.x);
        u_eso_p = leso_step(_leso_pitch, 1, gyro_rads.y, u_eff_prev.y, (sat_mask & (1U << 1)) != 0, b0_sc.y);
        u_eso_y = leso_step(_leso_yaw, 2, gyr_y, u_eff_prev.z, (sat_mask & (1U << 2)) != 0, b0_sc.z);
    }

    // Rate-PID wrapper honouring the contact freeze. HOLD/RELAX never let the integrator integrate:
    // the integrator is pre-set to its target, update_all() runs with limit=true (P, D, FF and filters
    // unchanged), and any one-tick shrink is removed again so the I contribution equals the target exactly.
    // i_scale is never forced to 0 (see AC_PID::update_i note); RAMP scales it by the 0.01..1 ramp gain.
    auto pid_step = [&](AC_PID &pid, uint8_t ax, float tgt, float meas, bool lim, float pd_sc, float i_sc) -> float {
        if (c_mode[ax] == ContactAxisMode::HOLD || c_mode[ax] == ContactAxisMode::RELAX) {
            float i_goal = isfinite(c_i[ax]) ? c_i[ax] : pid.get_i();
            if (c_mode[ax] == ContactAxisMode::RELAX) {
                const float tc = c_tc[ax];
                const float a = (isfinite(tc) && is_positive(tc)) ? (1.0f - expf(-dt / tc)) : 1.0f;
                i_goal = pid.get_i() + constrain_float(a, 0.0f, 1.0f) * (i_goal - pid.get_i());
            }
            // P2-3: only touch the integrator (and the PID log I-set flag) when it really differs
            if (fabsf(pid.get_i() - i_goal) > 1.0e-6f) {
                pid.set_integrator(i_goal);
            }
            i_goal = pid.get_i();  // after imax clamp
            float out = pid.update_all(tgt, meas, dt, true, pd_sc, i_sc);
            const float drift = pid.get_i() - i_goal;
            if (fabsf(drift) > 1.0e-6f) {
                pid.set_integrator(i_goal);
                out -= drift;
            }
            return out;
        }
        if (c_mode[ax] == ContactAxisMode::RAMP) {
            i_sc *= _contact_ramp_g[ax];
        }
        return pid.update_all(tgt, meas, dt, lim, pd_sc, i_sc);
    };

    Vector3f i_scale = _rate_modifiers.i_scale;
    float inv_x = 1.0f;
    float inv_z = 1.0f;
    get_rate_roll_pid().clear_runtime_gains();
    get_rate_yaw_pid().clear_runtime_gains();
    get_rate_roll_pid().set_imax_scale(1.0f);
    get_rate_yaw_pid().set_imax_scale(1.0f);

    if (has_xz_basis) {
        _prev_b0_sc = Vector3f(1.0f, 1.0f, 1.0f);
        const float u_diff = pid_step(get_rate_roll_pid(), 0, tgt_r, gyr_r, lim_diff, pd_scale.x, i_scale.x) + u_eso_r;
        const float u_spin = pid_step(get_rate_yaw_pid(), 2, tgt_y, gyr_y, lim_spin, pd_scale.z, i_scale.z) + u_eso_y;
        float tau_x = 0.0f, tau_z = 0.0f;
        M22Route2::diff_spin_to_xz(c_xz, s_xz, k_diff_ref * u_diff, k_spin_ref * u_spin, tau_x, tau_z);
        const float kx_safe = MAX(k_x_axis, 1.0e-4f);
        const float kz_safe = MAX(k_z_axis, 1.0e-4f);
        _motors.set_roll(tau_x / kx_safe + _rate_modifiers.actuator_sysid.x);
        _motors.set_yaw(tau_z / kz_safe + _rate_modifiers.actuator_sysid.z);

        float ff_tau_x = 0.0f, ff_tau_z = 0.0f;
        M22Route2::diff_spin_to_xz(c_xz, s_xz,
                                   k_diff_ref * get_rate_roll_pid().get_ff(),
                                   k_spin_ref * get_rate_yaw_pid().get_ff() * _feedforward_scalar,
                                   ff_tau_x, ff_tau_z);
        _motors.set_roll_ff(ff_tau_x / kx_safe);
        _motors.set_yaw_ff(ff_tau_z / kz_safe);

        const float u_pid_p = pid_step(get_rate_pitch_pid(), 1, ang_vel_body.y, gyro_rads.y, _motors.limit.pitch, pd_scale.y, i_scale.y) + _rate_modifiers.actuator_sysid.y;
        _motors.set_pitch(u_pid_p + u_eso_p);
        _motors.set_pitch_ff(get_rate_pitch_pid().get_ff());
    } else {
        if (!_motors.armed() || reset_req) {
            _prev_b0_sc = b0_sc;
        } else if (has_achieved) {
            if (is_positive(b0_sc.x) && is_positive(_prev_b0_sc.x) && fabsf(b0_sc.x - _prev_b0_sc.x) > 1.0e-4f) {
                const float rx = constrain_float(_prev_b0_sc.x / b0_sc.x, 0.05f, 20.0f);
                get_rate_roll_pid().set_integrator(get_rate_roll_pid().get_i() * rx);
            }
            if (is_positive(b0_sc.z) && is_positive(_prev_b0_sc.z) && fabsf(b0_sc.z - _prev_b0_sc.z) > 1.0e-4f) {
                const float rz = constrain_float(_prev_b0_sc.z / b0_sc.z, 0.05f, 20.0f);
                get_rate_yaw_pid().set_integrator(get_rate_yaw_pid().get_i() * rz);
            }
            _prev_b0_sc = b0_sc;
        }
        if (is_positive(b0_sc.x) && fabsf(b0_sc.x - 1.0f) > 1.0e-5f) {
            inv_x = constrain_float(1.0f / b0_sc.x, 0.05f, 3.0f);
            pd_scale.x *= inv_x;
            i_scale.x  *= constrain_float(1.0f / b0_sc.x, 0.05f, 3.0f);
        }
        if (is_positive(b0_sc.z) && fabsf(b0_sc.z - 1.0f) > 1.0e-5f) {
            inv_z = constrain_float(1.0f / b0_sc.z, 0.05f, 3.0f);
            pd_scale.z *= inv_z;
            i_scale.z  *= constrain_float(1.0f / b0_sc.z, 0.05f, 3.0f);
        }

        const float u_pid_r = pid_step(get_rate_roll_pid(), 0, ang_vel_body.x, gyro_rads.x, _motors.limit.roll, pd_scale.x, i_scale.x) + _rate_modifiers.actuator_sysid.x;
        _motors.set_roll(u_pid_r + u_eso_r);
        _motors.set_roll_ff(get_rate_roll_pid().get_ff() * inv_x);

        const float u_pid_p = pid_step(get_rate_pitch_pid(), 1, ang_vel_body.y, gyro_rads.y, _motors.limit.pitch, pd_scale.y, i_scale.y) + _rate_modifiers.actuator_sysid.y;
        _motors.set_pitch(u_pid_p + u_eso_p);
        _motors.set_pitch_ff(get_rate_pitch_pid().get_ff());

        const float u_pid_y = pid_step(get_rate_yaw_pid(), 2, ang_vel_body.z, gyro_rads.z, _motors.limit.yaw, pd_scale.z, i_scale.z) + _rate_modifiers.actuator_sysid.z;
        _motors.set_yaw(u_pid_y + u_eso_y);
        _motors.set_yaw_ff(get_rate_yaw_pid().get_ff() * _feedforward_scalar * inv_z);
    }

    _leso_u_out[0].store(u_eso_r, std::memory_order_relaxed);
    _leso_u_out[1].store(u_eso_p, std::memory_order_relaxed);
    _leso_u_out[2].store(u_eso_y, std::memory_order_relaxed);

    {
        WITH_SEMAPHORE(_contact_sem);
        _obs_pub_z2 = Vector3f(_leso_roll.f_hat(), _leso_pitch.f_hat(), _leso_yaw.f_hat());
        _obs_pub_i = Vector3f(get_rate_roll_pid().get_i(), get_rate_pitch_pid().get_i(), get_rate_yaw_pid().get_i());
        _obs_pub_leso_valid = leso_active;
        if (!leso_active) {
            _obs_pub_z2.zero();
        }
    }

#if HAL_LOGGING_ENABLED
    uint8_t en_mask = 0;
    if (_leso_roll.enabled())  { en_mask |= (1U << 0); }
    if (_leso_pitch.enabled()) { en_mask |= (1U << 1); }
    if (_leso_yaw.enabled())   { en_mask |= (1U << 2); }
    _leso_log.active = leso_active && (en_mask != 0);
    if (_leso_log.active) {
        _leso_log.time_us = _rate_gyro_time_us;
        _leso_log.sat_mask = sat_mask;
        _leso_log.en_mask = en_mask;
        const AC_RateLESO *axes[3] = { &_leso_roll, &_leso_pitch, &_leso_yaw };
        const float gyros[3] = { gyr_r, gyro_rads.y, gyr_y };
        for (uint8_t ax = 0; ax < 3; ax++) {
            _leso_log.gyr[ax]  = gyros[ax];
            _leso_log.est[ax]  = axes[ax]->omega_hat();
            _leso_log.fhat[ax] = axes[ax]->f_hat();
            _leso_log.ueff[ax] = axes[ax]->u_eff();
            _leso_log.ulag[ax] = axes[ax]->u_lag();
            _leso_log.ueso[ax] = axes[ax]->u_eso();
        }
    }
#endif

    _pd_scale_used = pd_scale;
    _i_scale_used = i_scale;
    _angle_P_scale_used = _rate_modifiers.angle_P_scale;
}

void AC_AttitudeControl_Multi::set_rate_observer_grounded(bool grounded)
{
    _leso_grounded.store(grounded, std::memory_order_release);
}

void AC_AttitudeControl_Multi::reset_rate_observers()
{
    _leso_reset_req.store(true, std::memory_order_release);
    for (uint8_t i = 0; i < 3; i++) {
        _leso_u_out[i].store(0.0f, std::memory_order_relaxed);
    }
}

void AC_AttitudeControl_Multi::relax_rate_observers(float dt, float tc)
{
    _leso_relax_tc_next = tc;
    _leso_relax_next = true;
}

// Contract axis bits (bit0 pitch, bit1 spin/yaw, bit2 diff/roll) -> internal axis bits (bit0 diff, bit1 pitch, bit2 spin)
uint8_t AC_AttitudeControl_Multi::contact_mask_to_axes(uint8_t contract_mask)
{
    uint8_t axes = 0;
    if (contract_mask & CONTACT_AXIS_DIFF)  { axes |= (1U << 0); }
    if (contract_mask & CONTACT_AXIS_PITCH) { axes |= (1U << 1); }
    if (contract_mask & CONTACT_AXIS_SPIN)  { axes |= (1U << 2); }
    return axes;
}

void AC_AttitudeControl_Multi::contact_req_set(uint8_t axis_mask, ContactAxisMode mode, float tc,
                                               const Vector3f &z2_tgt, const Vector3f &i_tgt)
{
    const uint8_t axes = contact_mask_to_axes(axis_mask);
    if (axes == 0) {
        return;
    }
    const uint32_t now_ms = MAX(AP_HAL::millis(), 1U);
    WITH_SEMAPHORE(_contact_sem);
    for (uint8_t ax = 0; ax < 3; ax++) {
        if ((axes & (1U << ax)) == 0) {
            continue;
        }
        if (mode != ContactAxisMode::NORMAL && _contact_req.reset_ms != 0U &&
            (now_ms - _contact_req.reset_ms) <= CONTACT_HOLD_EXPIRE_MS) {
            // P2-1: a deliberate observer / integrator reset just happened; do not re-freeze for one expiry period
            _contact_req.mode[ax] = ContactAxisMode::NORMAL;
            _contact_req.refresh_ms[ax] = 0U;
            continue;
        }
        _contact_req.mode[ax] = mode;
        if (mode == ContactAxisMode::NORMAL) {
            _contact_req.refresh_ms[ax] = 0U;
            continue;
        }
        // Non-finite targets keep the previous target (HOLD then pins the current state).
        if (isfinite(z2_tgt[ax])) { _contact_req.z2_tgt[ax] = z2_tgt[ax]; }
        if (isfinite(i_tgt[ax]))  { _contact_req.i_tgt[ax] = i_tgt[ax]; }
        _contact_req.tc[ax] = (isfinite(tc) && is_positive(tc)) ? tc : 0.0f;
        _contact_req.refresh_ms[ax] = now_ms;
    }
}

void AC_AttitudeControl_Multi::set_contact_rate_hold(uint8_t axis_mask, bool hold, const Vector3f &leso_z2_snap, const Vector3f &pid_i_snap)
{
    contact_req_set(axis_mask, hold ? ContactAxisMode::HOLD : ContactAxisMode::NORMAL, 0.0f, leso_z2_snap, pid_i_snap);
}

void AC_AttitudeControl_Multi::relax_contact_rate_toward(uint8_t axis_mask, float dt, float tc, const Vector3f &leso_z2_tgt, const Vector3f &pid_i_tgt)
{
    if (!isfinite(dt) || !is_positive(dt) || dt > 0.1f) {
        return;
    }
    contact_req_set(axis_mask, ContactAxisMode::RELAX, MAX(tc, 1.0e-3f), leso_z2_tgt, pid_i_tgt);
}

void AC_AttitudeControl_Multi::release_contact_rate_hold_slowly(uint8_t axis_mask, float tc)
{
    contact_req_set(axis_mask, ContactAxisMode::RAMP, (isfinite(tc) && is_positive(tc)) ? tc : 5.0f,
                    Vector3f(NAN, NAN, NAN), Vector3f(NAN, NAN, NAN));
}

uint32_t AC_AttitudeControl_Multi::get_contact_reset_ms() const
{
    WITH_SEMAPHORE(_contact_sem);
    return _contact_req.reset_ms;
}

bool AC_AttitudeControl_Multi::get_rate_observer_snapshot(Vector3f &leso_z2_out, Vector3f &pid_i_out) const
{
    WITH_SEMAPHORE(_contact_sem);
    leso_z2_out = _obs_pub_z2;
    pid_i_out = _obs_pub_i;
    return _obs_pub_leso_valid;
}

#if HAL_LOGGING_ENABLED
void AC_AttitudeControl_Multi::Write_LESO()
{
    if (!_leso_log.active || _leso_log.en_mask == 0) {
        return;
    }
    const uint64_t now_us = _leso_log.time_us;
    if (now_us <= _last_leso_log_us || (now_us - _last_leso_log_us) < 20000U) {
        return;
    }
    _last_leso_log_us = now_us;
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger == nullptr || !logger->logging_enabled()) {
        return;
    }
    for (uint8_t ax = 0; ax < 3; ax++) {
        if ((_leso_log.en_mask & (1U << ax)) == 0) {
            continue;
        }
        const uint8_t sat = (_leso_log.sat_mask & (1U << ax)) ? 1U : 0U;
        // @LoggerMessage: LESO
        // @Description: Rate-loop 2nd-order lag-synchronized LESO telemetry
        // @Field: TimeUS: Time since system startup
        // @Field: Ax: Axis index (0=Roll, 1=Pitch, 2=Yaw)
        // @Field: Sat: Axis saturation freeze flag (0=normal, 1=saturated)
        // @Field: Gyr: Measured body angular rate (rad/s)
        // @Field: Est: Estimated body angular rate (rad/s)
        // @Field: Fhat: Estimated total disturbance acceleration (rad/s^2)
        // @Field: Ueff: Post-allocation effective control input
        // @Field: Ulag: Lag-synchronized control input
        // @Field: Ueso: Applied disturbance compensation output
        logger->WriteStreaming("LESO", "TimeUS,Ax,Sat,Gyr,Est,Fhat,Ueff,Ulag,Ueso", "QBBffffff",
                               now_us, ax, sat,
                               _leso_log.gyr[ax], _leso_log.est[ax], _leso_log.fhat[ax],
                               _leso_log.ueff[ax], _leso_log.ulag[ax], _leso_log.ueso[ax]);
    }
}
#endif

void AC_AttitudeControl_Multi::record_rate_modifiers()
{
    _rate_modifiers.sysid_ang_vel_body_rads = _sysid_ang_vel_body_rads;
    _rate_modifiers.actuator_sysid = _actuator_sysid;
    _rate_modifiers.pd_scale = _pd_scale;
    _rate_modifiers.i_scale = _i_scale;
    _rate_modifiers.angle_P_scale = _angle_P_scale;
    _rate_modifiers.leso_relax = _leso_relax_next;
    _rate_modifiers.leso_relax_tc = _leso_relax_tc_next;
}

// reset the rate controller target loop updates and apply the angle P boost for the next angle controller run
// the modifiers are recorded before the reset so the rate thread keeps the last complete set
void AC_AttitudeControl_Multi::rate_controller_target_reset()
{
    record_rate_modifiers();
    _leso_relax_next = false;
    AC_AttitudeControl::rate_controller_target_reset();

    const float angle_p_boost = sq(get_throttle_pd_boost());
    set_angle_P_scale_mult(Vector3f{angle_p_boost, angle_p_boost, 1.0f});
}

// run the rate controller using the configured _dt and latest gyro_rads
void AC_AttitudeControl_Multi::rate_controller_run()
{
    record_rate_modifiers();
    Vector3f gyro_latest_rads = _ahrs.get_gyro_latest();
    rate_controller_run_dt(gyro_latest_rads, _dt_s, _ang_vel_body_rads);
}

// sanity check parameters.  should be called once before takeoff
void AC_AttitudeControl_Multi::parameter_sanity_check()
{
    // sanity check throttle mix parameters
    if (_thr_mix_man < 0.1f || _thr_mix_man > AC_ATTITUDE_CONTROL_MAN_LIMIT) {
        // parameter description recommends thr-mix-man be no higher than 0.9 but we allow up to 4.0
        // which can be useful for very high powered copters with very low hover throttle
        _thr_mix_man.set_and_save(constrain_float(_thr_mix_man, 0.1, AC_ATTITUDE_CONTROL_MAN_LIMIT));
    }
    if (_thr_mix_min < 0.1f || _thr_mix_min > AC_ATTITUDE_CONTROL_MIN_LIMIT) {
        _thr_mix_min.set_and_save(constrain_float(_thr_mix_min, 0.1, AC_ATTITUDE_CONTROL_MIN_LIMIT));
    }
    if (_thr_mix_max < 0.5f || _thr_mix_max > AC_ATTITUDE_CONTROL_MAX) {
        // parameter description recommends thr-mix-max be no higher than 0.9 but we allow up to 5.0
        // which can be useful for very high powered copters with very low hover throttle
        _thr_mix_max.set_and_save(constrain_float(_thr_mix_max, 0.5, AC_ATTITUDE_CONTROL_MAX));
    }
    if (_thr_mix_min > _thr_mix_max) {
        _thr_mix_min.set_and_save(AC_ATTITUDE_CONTROL_MIN_DEFAULT);
        _thr_mix_max.set_and_save(AC_ATTITUDE_CONTROL_MAX_DEFAULT);
    }
}

void AC_AttitudeControl_Multi::set_notch_sample_rate(float sample_rate)
{
#if AP_FILTER_ENABLED
    _pid_rate_roll.set_notch_sample_rate(sample_rate);
    _pid_rate_pitch.set_notch_sample_rate(sample_rate);
    _pid_rate_yaw.set_notch_sample_rate(sample_rate);
#endif
}
