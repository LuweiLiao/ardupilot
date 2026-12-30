#include <AP_Scripting/AP_Scripting_config.h>

#if AP_EXTERNAL_BINDING_ENABLED

#include "AC_AttitudeControl_Multi_6DoF.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

// 6DoF control is extracted from the existing copter code by treating desired angles as thrust angles rather than vehicle attitude.
// Vehicle attitude is then set separately, typically the vehicle would maintain 0 roll and pitch.
// rate commands result in the vehicle behaving as a ordinary copter.

// run lowest level body-frame rate controller and send outputs to the motors
void AC_AttitudeControl_Multi_6DoF::rate_controller_run() {
    if (_body_frame_active) {
        // Route-2: bypass legacy 321 get_roll_deg()/get_pitch_deg() completely
        _motors.set_roll_pitch(0.0f, 0.0f);
        if (!_motors.armed() || _motors.get_spool_state() != AP_Motors::SpoolState::THROTTLE_UNLIMITED ||
            !use_thrust_dir() || !thrust_dir_active) {
            thrust_dir_ned = Vector3f(0.0f, 0.0f, -1.0f);
            _thrust_angle_rad = 0.0f;
        } else {
            const float dlen = thrust_dir_ned.length();
            _thrust_angle_rad = (dlen > 1.0f) ? acosf(constrain_float(1.0f / dlen, -1.0f, 1.0f)) : 0.0f;
        }
        // Always publish valid body-frame thrust direction (world-vertical during spool up/down)
        const Vector3f dir_b = _ahrs.get_rotation_body_to_ned().mul_transpose(thrust_dir_ned);
        _motors.set_thrust_dir(dir_b);
        AC_AttitudeControl_Multi::rate_controller_run();
        return;
    }

    // Legacy Scheme-A path (TTLT_FRAME == 0)
    float roll_deg = roll_offset_deg;
    float pitch_deg = pitch_offset_deg;
    if (lateral_enable) {
        roll_deg = AP::ahrs().get_roll_deg();
    }
    if (forward_enable) {
        pitch_deg = AP::ahrs().get_pitch_deg();
    }
    _motors.set_roll_pitch(roll_deg,pitch_deg);

    if (thrust_dir_active &&
        (!_motors.armed() || _motors.get_spool_state() != AP_Motors::SpoolState::THROTTLE_UNLIMITED ||
         !use_thrust_dir())) {
        zero_thrust_vectoring();
    }
    if (thrust_dir_active) {
        const Vector3f dir_v = _ahrs.get_rotation_body_to_ned().mul_transpose(thrust_dir_ned);
        _motors.set_thrust_dir(dir_v);
        _motors.set_forward(atan2f(dir_v.x, -dir_v.z));
        _motors.set_lateral(atan2f(dir_v.y, norm(dir_v.x, dir_v.z)));
    }

    AC_AttitudeControl_Multi::rate_controller_run();
}

/*
    override all input to the attitude controller and convert desired angles into thrust angles and substitute
*/

// Sets desired roll and pitch angles (in radians) and yaw rate (in radians/s).
// Used when roll/pitch stabilization is needed with manual or autonomous yaw rate control.
// Applies acceleration-limited input shaping for smooth transitions and computes body-frame angular velocity targets.
void AC_AttitudeControl_Multi_6DoF::input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) {
    if (_body_frame_active) {
        if (use_thrust_dir()) {
            set_forward_lateral_rad(euler_pitch_angle_rad, euler_roll_angle_rad);
        } else {
            store_thrust_dir_ned(Vector3f(0.0f, 0.0f, -1.0f));
        }
        run_body_frame_attitude(radians(roll_offset_deg), radians(_morph_pitch_deg), radians(_morph_pitch_rate_degs),
                                false, 0.0f, euler_yaw_rate_rads, true);
        return;
    }

    set_forward_lateral_rad(euler_pitch_angle_rad, euler_roll_angle_rad);
    AC_AttitudeControl_Multi::input_euler_angle_roll_pitch_euler_rate_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_rate_rads);
}


void AC_AttitudeControl_Multi_6DoF::input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw) {
    if (_body_frame_active) {
        if (use_thrust_dir()) {
            set_forward_lateral_rad(euler_pitch_angle_rad, euler_roll_angle_rad);
        } else {
            store_thrust_dir_ned(Vector3f(0.0f, 0.0f, -1.0f));
        }
        run_body_frame_attitude(radians(roll_offset_deg), radians(_morph_pitch_deg), radians(_morph_pitch_rate_degs),
                                true, euler_yaw_angle_rad, 0.0f, slew_yaw);
        return;
    }

    set_forward_lateral_rad(euler_pitch_angle_rad, euler_roll_angle_rad);
    AC_AttitudeControl_Multi::input_euler_angle_roll_pitch_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_angle_rad, slew_yaw);
}

void AC_AttitudeControl_Multi_6DoF::input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw)
{
    if (_body_frame_active) {
        if (use_thrust_dir() && is_negative(thrust_vector.z)) {
            store_thrust_dir_ned(thrust_vector / -thrust_vector.z);
        } else {
            // Never fall back to legacy 321 attitude_from_thrust_vector(..., _ahrs.yaw)
            store_thrust_dir_ned(Vector3f(0.0f, 0.0f, -1.0f));
        }
        run_body_frame_attitude(radians(roll_offset_deg), radians(_morph_pitch_deg), radians(_morph_pitch_rate_degs),
                                false, 0.0f, heading_rate_rads, slew_yaw);
        return;
    }

    // 三维力方式：推力向量 (aN, aE, -g) 直接作为期望推力方向，姿态保持偏置角
    if (use_thrust_dir() && is_negative(thrust_vector.z)) {
        store_thrust_dir_ned(thrust_vector / -thrust_vector.z);
        AC_AttitudeControl_Multi::input_euler_angle_roll_pitch_euler_rate_yaw_rad(wrap_PI(radians(roll_offset_deg)), wrap_PI(radians(pitch_offset_deg)), heading_rate_rads);
        return;
    }

    Vector3f angle_target = attitude_from_thrust_vector(thrust_vector, _ahrs.yaw).to_vector312();
    input_euler_angle_roll_pitch_euler_rate_yaw_rad(angle_target.x, angle_target.y, heading_rate_rads);
}

void AC_AttitudeControl_Multi_6DoF::input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads)
{
    if (_body_frame_active) {
        if (use_thrust_dir() && is_negative(thrust_vector.z)) {
            store_thrust_dir_ned(thrust_vector / -thrust_vector.z);
        } else {
            store_thrust_dir_ned(Vector3f(0.0f, 0.0f, -1.0f));
        }
        run_body_frame_attitude(radians(roll_offset_deg), radians(_morph_pitch_deg), radians(_morph_pitch_rate_degs),
                                true, heading_angle_rad, heading_rate_rads, true);
        return;
    }

    if (use_thrust_dir() && is_negative(thrust_vector.z)) {
        store_thrust_dir_ned(thrust_vector / -thrust_vector.z);
        AC_AttitudeControl_Multi::input_euler_angle_roll_pitch_yaw_rad(wrap_PI(radians(roll_offset_deg)), wrap_PI(radians(pitch_offset_deg)), heading_angle_rad, true);
        return;
    }

    Vector3f angle_target = attitude_from_thrust_vector(thrust_vector, _ahrs.yaw).to_vector312();
    input_euler_angle_roll_pitch_yaw_rad(angle_target.x, angle_target.y, heading_angle_rad, true);
}

void AC_AttitudeControl_Multi_6DoF::set_forward_lateral_rad(float &euler_pitch_angle_rad, float &euler_roll_angle_rad)
{
    // 三维力方式：欧拉角（航向系）换成推力方向，竖直分量为 -1，和多旋翼加倾角补偿后的竖直推力一致
    if (use_thrust_dir()) {
        const float cr = cosf(euler_roll_angle_rad);
        const float cp = cosf(euler_pitch_angle_rad);
        const float cz = MAX(cr * cp, 0.1f);
        const float x_h = -cr * sinf(euler_pitch_angle_rad) / cz;
        const float y_h = sinf(euler_roll_angle_rad) / cz;
        float cy, sy;
        if (_body_frame_active) {
            // Near |phi_312| >= 58 deg or upset, use continuous target heading to avoid atan2(0,0) flip (R1-A P1-1)
            const Vector3f e312 = _ahrs.get_euler312_rad();
            if (_bf_state.in_upset || fabsf(e312.x) >= radians(58.0f)) {
                const float h_safe = get_target_heading_312_rad();
                cy = cosf(h_safe);
                sy = sinf(h_safe);
            } else {
                _ahrs.get_heading_312_trig(cy, sy);
            }
        } else {
            cy = _ahrs.cos_yaw();
            sy = _ahrs.sin_yaw();
        }
        store_thrust_dir_ned(Vector3f(x_h * cy - y_h * sy, x_h * sy + y_h * cy, -1.0f));
        euler_pitch_angle_rad = wrap_PI(radians(pitch_offset_deg));
        euler_roll_angle_rad = wrap_PI(radians(roll_offset_deg));
        return;
    }
    thrust_dir_active = false;
    _motors.clear_thrust_dir();

    // pitch/forward
    if (forward_enable && _motors.get_tilt_enable()) {
        _motors.set_forward(-sinf(euler_pitch_angle_rad));
        euler_pitch_angle_rad = radians(pitch_offset_deg);
    } else {
        _motors.set_forward(0.0f);
        euler_pitch_angle_rad += radians(pitch_offset_deg);
    }
    euler_pitch_angle_rad = wrap_PI(euler_pitch_angle_rad);

    // roll/lateral
    if (lateral_enable && _motors.get_lateral_enable()) {
        _motors.set_lateral(sinf(euler_roll_angle_rad));
        euler_roll_angle_rad = radians(roll_offset_deg);
    } else {
        _motors.set_lateral(0.0f);
        euler_roll_angle_rad += radians(roll_offset_deg);
    }
    euler_roll_angle_rad = wrap_PI(euler_roll_angle_rad);
}

bool AC_AttitudeControl_Multi_6DoF::use_thrust_dir()
{
    return forward_enable && lateral_enable &&
           _motors.get_tilt_enable() && _motors.get_lateral_enable() && _motors.thrust_dir_supported();
}

void AC_AttitudeControl_Multi_6DoF::store_thrust_dir_ned(const Vector3f &dir_ned)
{
    // 水平分量限幅到 tan(ANGLE_MAX)，和普通多旋翼的最大倾角等效
    Vector2f xy(dir_ned.x, dir_ned.y);
    xy.limit_length(tanf(constrain_float(lean_angle_max_rad(), radians(5.0f), radians(60.0f))));
    thrust_dir_ned = Vector3f(xy.x, xy.y, -1.0f);
    thrust_dir_active = true;
}

void AC_AttitudeControl_Multi_6DoF::zero_thrust_vectoring()
{
    _motors.clear_thrust_dir();
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);
    thrust_dir_active = false;
}

/*
    all other input functions should zero thrust vectoring
*/

// Command euler yaw rate and pitch angle with roll angle specified in body frame
// (used only by tailsitter quadplanes)
void AC_AttitudeControl_Multi_6DoF::input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) {
    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(plane_controls, euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_rate_rads);
}

// Sets desired roll, pitch, and yaw angular rates (in radians/s).
// This command is used to apply angular rate targets in the earth frame.
// The inputs are shaped using acceleration limits and time constants.
// Resulting targets are converted into body-frame angular velocities
// and passed to the rate controller.
void AC_AttitudeControl_Multi_6DoF::input_euler_rate_roll_pitch_yaw_rads(float euler_roll_rate_rads, float euler_pitch_rate_rads, float euler_yaw_rate_rads) {
    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_euler_rate_roll_pitch_yaw_rads(euler_roll_rate_rads, euler_pitch_rate_rads, euler_yaw_rate_rads);
}


// Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
// This command is used by fully stabilized acro modes.
// It applies angular velocity targets in the body frame,
// shaped using acceleration limits and passed to the rate controller.
void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) {
    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
// Used by Copter's rate-only acro mode.
// Applies raw angular velocity targets directly to the rate controller with smoothing
// and no attitude feedback or stabilization.
void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_2_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) {
    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_2_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
// Used by Plane's acro mode with rate error integration.
// Integrates attitude error over time to generate target angular rates.
void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_3_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) {
    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_3_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Applies a one-time angular offset in body-frame roll/pitch/yaw angles (in radians).
// Used for initiating step responses during autotuning or manual test inputs.
void AC_AttitudeControl_Multi_6DoF::input_angle_step_bf_roll_pitch_yaw_rad(float roll_angle_step_bf_rad, float pitch_angle_step_bf_rad, float yaw_angle_step_bf_rad) {
    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_angle_step_bf_roll_pitch_yaw_rad(roll_angle_step_bf_rad, pitch_angle_step_bf_rad, yaw_angle_step_bf_rad);
}

// Sets a desired attitude using a quaternion and body-frame angular velocity (rad/s).
// The desired quaternion is incrementally updated each timestep. Angular velocity is shaped by acceleration limits and feedforward.
void AC_AttitudeControl_Multi_6DoF::input_quaternion(Quaternion& attitude_desired_quat, Vector3f ang_vel_body) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    AP_HAL::panic("input_quaternion not implemented AC_AttitudeControl_Multi_6DoF");
#endif
    if (_body_frame_active) {
        // Hold current 312 body-frame attitude safely instead of zeroing thrust vectoring into 321 (R1-D P2-1)
        run_body_frame_attitude(radians(roll_offset_deg), radians(_morph_pitch_deg),
                                radians(_morph_pitch_rate_degs), false, 0.0f, 0.0f, false);
        return;
    }

    zero_thrust_vectoring();

    AC_AttitudeControl_Multi::input_quaternion(attitude_desired_quat, ang_vel_body);
}

void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_no_shaping_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads)
{
    zero_thrust_vectoring();
    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_no_shaping_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

void AC_AttitudeControl_Multi_6DoF::input_rate_step_bf_roll_pitch_yaw_rads(float roll_rate_step_bf_rads, float pitch_rate_step_bf_rads, float yaw_rate_step_bf_rads)
{
    zero_thrust_vectoring();
    AC_AttitudeControl_Multi::input_rate_step_bf_roll_pitch_yaw_rads(roll_rate_step_bf_rads, pitch_rate_step_bf_rads, yaw_rate_step_bf_rads);
}


void AC_AttitudeControl_Multi_6DoF::set_body_frame_active(bool enable)
{
    if (enable != _body_frame_active.load(std::memory_order_relaxed)) {
        // Explicitly reset both mode flags on every transition.  This avoids
        // carrying a stale thrust-vector or upset state into the new frame.
        thrust_dir_active = false;
        _bf_state.reset(0.0, false);
        _body_frame_active.store(enable, std::memory_order_release);
        if (enable) {
            forward_enable = true;
            lateral_enable = true;
        }
        reset_target_and_rate(true);
    }
}

Vector3f AC_AttitudeControl_Multi_6DoF::get_att_target_euler312_rad() const
{
    if (_body_frame_active) {
        return Vector3f(_bf_roll_target_rad, _bf_pitch_target_rad, float(M22Route2::wrap_pi_d(_bf_state.yaw_target_unwrapped_rad)));
    }
    return _attitude_target.to_vector312();
}

float AC_AttitudeControl_Multi_6DoF::get_target_heading_312_rad() const
{
    if (_body_frame_active) {
        return float(M22Route2::wrap_pi_d(_bf_state.yaw_target_unwrapped_rad));
    }
    return _attitude_target.to_vector312().z;
}

bool AC_AttitudeControl_Multi_6DoF::get_thrust_dir_ned(Vector3f &dir_ned) const
{
    if (!_body_frame_active) {
        return false;
    }
    dir_ned = thrust_dir_active ? thrust_dir_ned : Vector3f(0.0f, 0.0f, -1.0f);
    return true;
}

float AC_AttitudeControl_Multi_6DoF::get_throttle_boosted(float throttle_in)
{
    if (_body_frame_active) {
        // Route-2: bypass cos_pitch*cos_roll inverted_factor (which zeroes throttle at 90 deg)
        // and avoid double sec(alpha) amplification with M22 body-frame allocator k_tot = k_vert * d_len.
        _angle_boost = 0.0f;
        return throttle_in;
    }
    return AC_AttitudeControl_Multi::get_throttle_boosted(throttle_in);
}

void AC_AttitudeControl_Multi_6DoF::sync_bf_targets_from_att(const Quaternion &q_tgt, bool reset_rates)
{
    Matrix3f R_t;
    q_tgt.rotation_matrix(R_t);
    const Vector3f e312 = R_t.to_euler312();
    _bf_roll_target_rad = constrain_float(e312.x, -radians(60.0f), radians(60.0f));
    _bf_pitch_target_rad = e312.y;
    _bf_state.reset(double(e312.z), fabsf(e312.x) >= M22Route2::ENTER_UPSET_RAD);
    _attitude_target = q_tgt;
    _attitude_target.to_euler(_euler_angle_target_rad);
    if (reset_rates) {
        _bf_roll_rate_rads = 0.0f;
        _bf_pitch_rate_rads = 0.0f;
        _ang_vel_target_rads.zero();
        _ang_accel_target_rads.zero();
        _euler_rate_target_rads.zero();
    }
}

void AC_AttitudeControl_Multi_6DoF::relax_attitude_controllers()
{
    if (!_body_frame_active) {
        AC_AttitudeControl_Multi::relax_attitude_controllers();
        return;
    }
    const Vector3f gyro = get_latest_gyro();
    Quaternion q_wb;
    _ahrs.get_quat_body_to_ned(q_wb);
    sync_bf_targets_from_att(q_wb, false);
    _attitude_ang_error.initialise();
    _ang_vel_target_rads = gyro;
    Matrix3f Jinv;
    if (M22Route2::j312_inv(_bf_roll_target_rad, _bf_pitch_target_rad, Jinv)) {
        const Vector3f edot = Jinv * gyro;
        _bf_roll_rate_rads = edot.x;
        _bf_pitch_rate_rads = edot.y;
        _euler_rate_target_rads = edot;
    } else {
        _bf_roll_rate_rads = 0.0f;
        _bf_pitch_rate_rads = 0.0f;
        _euler_rate_target_rads.zero();
        _bf_state.in_upset = true;
    }
    _thrust_error_angle_rad = 0.0f;
    get_rate_roll_pid().reset_filter();
    get_rate_pitch_pid().reset_filter();
    get_rate_yaw_pid().reset_filter();
    reset_rate_controller_I_terms();
    publish_ang_vel_body_rads(gyro);
}

void AC_AttitudeControl_Multi_6DoF::reset_target_and_rate(bool reset_rate)
{
    if (!_body_frame_active) {
        AC_AttitudeControl_Multi::reset_target_and_rate(reset_rate);
        return;
    }
    Quaternion q_wb;
    _ahrs.get_quat_body_to_ned(q_wb);
    sync_bf_targets_from_att(q_wb, reset_rate);
    _attitude_ang_error.initialise();
    publish_ang_vel_body_rads(_ang_vel_target_rads);
}

void AC_AttitudeControl_Multi_6DoF::reset_yaw_target_and_rate(bool reset_rate)
{
    if (!_body_frame_active) {
        AC_AttitudeControl_Multi::reset_yaw_target_and_rate(reset_rate);
        return;
    }
    // Guard against 312 roll-axis gimbal singularity (|roll_312| > 58 deg): preserve continuous target heading (Final-A #3)
    const Vector3f e312 = _ahrs.get_euler312_rad();
    float psi_b = float(M22Route2::wrap_pi_d(_bf_state.yaw_target_unwrapped_rad));
    if (fabsf(e312.x) <= radians(58.0f)) {
        psi_b = e312.z;
        _bf_state.yaw_target_unwrapped_rad += M22Route2::wrap_pi_d(double(psi_b) - _bf_state.yaw_target_unwrapped_rad);
    }
    Matrix3f R_t;
    R_t.from_euler312(_bf_roll_target_rad, _bf_pitch_target_rad, psi_b);
    _attitude_target.from_rotation_matrix(R_t);
    _attitude_target.to_euler(_euler_angle_target_rad);
    if (reset_rate) {
        _euler_rate_target_rads.z = 0.0f;
        _ang_accel_target_rads.z = 0.0f;
        _ang_vel_target_rads = M22Route2::j312(_bf_roll_target_rad, _bf_pitch_target_rad) * Vector3f(_bf_roll_rate_rads, _bf_pitch_rate_rads, 0.0f);
    }
    publish_ang_vel_body_rads(_ang_vel_target_rads);
}

void AC_AttitudeControl_Multi_6DoF::inertial_frame_reset()
{
    if (!_body_frame_active) {
        AC_AttitudeControl_Multi::inertial_frame_reset();
        return;
    }
    Quaternion q_wb;
    _ahrs.get_quat_body_to_ned(q_wb);
    const Quaternion q_new = q_wb * _attitude_ang_error;
    sync_bf_targets_from_att(q_new, false);
    publish_ang_vel_body_rads(_ang_vel_target_rads);
}

void AC_AttitudeControl_Multi_6DoF::run_body_frame_attitude(
    float roll_cmd_rad, float pitch_cmd_rad, float pitch_rate_ff_rads,
    bool has_yaw_goal, float yaw_goal_rad, float yaw_rate_rads, bool slew_yaw)
{
    const float dt = (isfinite(_dt_s) && _dt_s > 0.0f) ? constrain_float(_dt_s, 1.0e-4f, 0.05f) : 0.0025f;
    const float acc_r = is_positive(get_accel_roll_max_radss()) ? get_accel_roll_max_radss() : radians(550.0f);
    const float acc_p = is_positive(get_accel_pitch_max_radss()) ? get_accel_pitch_max_radss() : radians(550.0f);
    const float acc_y = is_positive(get_accel_yaw_max_radss()) ? get_accel_yaw_max_radss() : radians(135.0f);
    const float rmax_x = is_positive(get_ang_vel_roll_max_rads()) ? get_ang_vel_roll_max_rads() : radians(220.0f);
    const float rmax_y = is_positive(get_ang_vel_pitch_max_rads()) ? get_ang_vel_pitch_max_rads() : radians(220.0f);
    const float rmax_z = is_positive(get_ang_vel_yaw_max_rads()) ? get_ang_vel_yaw_max_rads() : radians(120.0f);

    // 1. Shape 312 roll & pitch target smoothly (zero 321 singularity across +-180 deg pitch)
    const float roll_des = constrain_float(roll_cmd_rad, -radians(60.0f), radians(60.0f));
    const float pitch_des = constrain_float(pitch_cmd_rad, -radians(130.0f), radians(130.0f));
    if (_rate_bf_ff_enabled) {
        const float r_err = wrap_PI(roll_des - _bf_roll_target_rad);
        _bf_roll_rate_rads = sqrt_controller(r_err, _p_angle_roll.kP(), 0.5f * acc_r, dt);
        _bf_roll_rate_rads = constrain_float(_bf_roll_rate_rads, -rmax_x * 0.5f, rmax_x * 0.5f);
        _bf_roll_target_rad = constrain_float(_bf_roll_target_rad + _bf_roll_rate_rads * dt, -radians(60.0f), radians(60.0f));

        const float p_err = wrap_PI(pitch_des - _bf_pitch_target_rad);
        const float p_corr = sqrt_controller(p_err, _p_angle_pitch.kP(), 0.5f * acc_p, dt);
        _bf_pitch_rate_rads = constrain_float(pitch_rate_ff_rads + p_corr, -rmax_y * 0.6f, rmax_y * 0.6f);
        _bf_pitch_target_rad = constrain_float(_bf_pitch_target_rad + _bf_pitch_rate_rads * dt, -radians(130.0f), radians(130.0f));
    } else {
        _bf_roll_target_rad = roll_des;
        _bf_pitch_target_rad = pitch_des;
        _bf_roll_rate_rads = 0.0f;
        _bf_pitch_rate_rads = pitch_rate_ff_rads;
    }

    // 2. Execute single-mode hysteresis 312-Lyapunov / isotropic SO(3) outer loop (M22Route2::body_outer_step)
    M22Route2::OuterLoopConfig cfg {};
    cfg.kp_roll = _p_angle_roll.kP();
    cfg.kp_pitch = _p_angle_pitch.kP();
    cfg.kp_yaw = _p_angle_yaw.kP();
    cfg.accel_roll_max_radss = 0.5f * acc_r;
    cfg.accel_pitch_max_radss = 0.5f * acc_p;
    cfg.accel_yaw_max_radss = 0.5f * acc_y;
    cfg.yaw_slew_max_rads = slew_yaw ? MAX(get_slew_yaw_max_rads(), radians(30.0f)) : rmax_z;
    cfg.yaw_err_max_rad = AC_ATTITUDE_YAW_MAX_ERROR_ANGLE_RAD;
    cfg.rate_max_rads = Vector3f(rmax_x, rmax_y, rmax_z);

    Quaternion q_wb;
    _ahrs.get_quat_body_to_ned(q_wb);
    const M22Route2::OuterLoopOutput out = M22Route2::body_outer_step(
        q_wb,
        _bf_roll_target_rad, _bf_pitch_target_rad,
        _bf_roll_rate_rads, _bf_pitch_rate_rads, yaw_rate_rads,
        dt, has_yaw_goal, double(yaw_goal_rad),
        true, cfg, _bf_state);

    _attitude_target = out.att_target;
    _attitude_target.to_euler(_euler_angle_target_rad); // 321 compatibility mirror only
    _attitude_ang_error = out.att_ang_error;
    _thrust_error_angle_rad = out.tilt_err_rad;
    _ang_vel_target_rads = out.omega_cmd_body_rads;
    _euler_rate_target_rads = out.td_eff_rads;
    publish_ang_vel_body_rads(_ang_vel_target_rads);
}

AC_AttitudeControl_Multi_6DoF *AC_AttitudeControl_Multi_6DoF::_singleton = nullptr;

#endif // AP_EXTERNAL_BINDING_ENABLED
