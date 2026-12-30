#pragma once
#if AP_EXTERNAL_BINDING_ENABLED

#include "AC_AttitudeControl_Multi.h"
#include <atomic>
#include <AP_Math/m22_route2_math.h>

class AC_AttitudeControl_Multi_6DoF : public AC_AttitudeControl_Multi {
public:
    AC_AttitudeControl_Multi_6DoF(AP_AHRS_View &ahrs, AP_MotorsMulticopter& motors):
        AC_AttitudeControl_Multi(ahrs,motors) {

        if (_singleton != nullptr) {
            AP_HAL::panic("Can only be one AC_AttitudeControl_Multi_6DoF");
        }
        _singleton = this;
    }

    static AC_AttitudeControl_Multi_6DoF *get_singleton() {
        return _singleton;
    }

    // Sets a desired attitude using a quaternion and body-frame angular velocity (rad/s).
    // The desired quaternion is incrementally updated each timestep. Angular velocity is shaped by acceleration limits and feedforward.
    void input_quaternion(Quaternion& attitude_desired_quat, Vector3f ang_vel_body) override;
    /*
        override input functions to attitude controller and convert desired angles into thrust angles and substitute for offset angles
    */

    // Sets desired roll and pitch angles (in radians) and yaw rate (in radians/s).
    // Used when roll/pitch stabilization is needed with manual or autonomous yaw rate control.
    // Applies acceleration-limited input shaping for smooth transitions and computes body-frame angular velocity targets.
    void input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads)  override;


    // Sets desired roll, pitch, and yaw angles (in radians).
    // Used to follow an absolute attitude setpoint. Input shaping and yaw slew limits are applied.
    // Outputs are passed to the rate controller via shaped angular velocity targets.
    void input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw) override;

    // Sets desired thrust vector and heading rate (in radians/s).
    // Used for tilt-based navigation with independent yaw control.
    // The thrust vector defines the desired orientation (e.g., pointing direction for vertical thrust),
    // while the heading rate adjusts yaw. The input is shaped by acceleration and slew limits.
    void input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw = true) override;
    
    // Sets desired thrust vector and heading (in radians) with heading rate (in radians/s).
    // Used for advanced attitude control where thrust direction is separated from yaw orientation.
    // Heading slew is constrained based on configured limits.
    void input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads) override;

    /*
        all other input functions should zero thrust vectoring and behave as a normal copter
    */

    // Command euler yaw rate and pitch angle with roll angle specified in body frame
    // (used only by tailsitter quadplanes)
    void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) override;

    // Command an euler roll, pitch, and yaw rate with angular velocity feedforward and smoothing
    void input_euler_rate_roll_pitch_yaw_rads(float euler_roll_rate_rads, float euler_pitch_rate_rads, float euler_yaw_rate_rads) override;


    // Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
    // This command is used by fully stabilized acro modes.
    // It applies angular velocity targets in the body frame,
    // shaped using acceleration limits and passed to the rate controller.
    void input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;

    // Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
    // Used by Copter's rate-only acro mode.
    // Applies raw angular velocity targets directly to the rate controller with smoothing
    // and no attitude feedback or stabilization.
    void input_rate_bf_roll_pitch_yaw_2_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;


    // Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
    // Used by Plane's acro mode with rate error integration.
    // Integrates attitude error over time to generate target angular rates.
    void input_rate_bf_roll_pitch_yaw_3_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;

    // Applies a one-time angular offset in body-frame roll/pitch/yaw angles (in radians).
    // Used for initiating step responses during autotuning or manual test inputs.
    void input_angle_step_bf_roll_pitch_yaw_rad(float roll_angle_step_bf_rad, float pitch_angle_step_bf_rad, float yaw_angle_step_bf_rad) override;

    void input_rate_bf_roll_pitch_yaw_no_shaping_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;
    void input_rate_step_bf_roll_pitch_yaw_rads(float roll_rate_step_bf_rads, float pitch_rate_step_bf_rads, float yaw_rate_step_bf_rads) override;

    // run lowest level body-frame rate controller and send outputs to the motors
    void rate_controller_run() override;

    // limiting lean angle based on throttle makes no sense for 6DoF, always allow 90 deg, return in centi-degrees
    float get_althold_lean_angle_max_rad() const override { return radians(90.0f); }

    // set the attitude that will be used in 6DoF flight
    void set_offset_roll_pitch(float roll_deg, float pitch_deg) {
        roll_offset_deg = roll_deg;
        pitch_offset_deg = pitch_deg;
    }

    // these flags enable or disable lateral or forward thrust, with both disabled the vehicle acts like a traditional copter
    // it will roll and pitch to move, its also possible to enable only forward or lateral to suit the vehicle configuration.
    // by default the vehicle is full 6DoF, these can be set in flight via scripting
    void set_forward_enable(bool b) {
        forward_enable = _body_frame_active ? true : b;
    }
    void set_lateral_enable(bool b) {
        lateral_enable = _body_frame_active ? true : b;
    }

    // 三维力方式：电机支持（MOT_ALC_EN=1 且 MOT_ALC_F3D=1）且前向、侧向都打开时使用
    bool use_thrust_dir();

    // M22 Route-2 fixed physical body-frame control interface
    void set_body_frame_active(bool enable);
    void set_morph_pitch_deg_rate(float pitch_deg, float pitch_rate_degs) {
        _morph_pitch_deg = pitch_deg;
        _morph_pitch_rate_degs = pitch_rate_degs;
    }
    bool is_body_frame_tilt_active() const override { return _body_frame_active.load(std::memory_order_acquire); }
    Vector3f get_att_target_euler312_rad() const override;
    float get_target_heading_312_rad() const override;
    bool get_thrust_dir_ned(Vector3f &dir_ned) const override;
    bool is_body_frame_in_upset() const override { return _body_frame_active && _bf_state.in_upset; }
    float get_body_frame_tilt_err_rad() const { return _thrust_error_angle_rad; }
    float get_throttle_boosted(float throttle_in) override;
    using AC_AttitudeControl::relax_attitude_controllers;
    void relax_attitude_controllers() override;
    void reset_target_and_rate(bool reset_rate = true) override;
    void reset_yaw_target_and_rate(bool reset_rate = true) override;
    void inertial_frame_reset() override;

private:
    void run_body_frame_attitude(float roll_cmd_rad, float pitch_cmd_rad, float pitch_rate_ff_rads,
                                 bool has_yaw_goal, float yaw_goal_rad, float yaw_rate_rads, bool slew_yaw);
    void sync_bf_targets_from_att(const Quaternion &q_tgt, bool reset_rates);

    void set_forward_lateral_rad(float &euler_pitch_angle_rad, float &euler_roll_angle_rad);

    // 保存 NED 系期望推力方向（竖直分量 -1，水平分量为期望水平加速度 / g，按 ANGLE_MAX 限幅）
    void store_thrust_dir_ned(const Vector3f &dir_ned);
    // 关掉推力矢量，按普通多旋翼工作
    void zero_thrust_vectoring();

    Vector3f thrust_dir_ned;
    bool thrust_dir_active = false;

    // must be initialised, otherwise random offsets influence attitude
    float roll_offset_deg = 0.0f;
    float pitch_offset_deg = 0.0f;

    bool forward_enable = true;
    bool lateral_enable = true;

    // Route-2 fixed physical body-frame state
    std::atomic<bool> _body_frame_active{false};
    float _morph_pitch_deg = 0.0f;
    float _morph_pitch_rate_degs = 0.0f;
    float _bf_roll_target_rad = 0.0f;
    float _bf_pitch_target_rad = 0.0f;
    float _bf_roll_rate_rads = 0.0f;
    float _bf_pitch_rate_rads = 0.0f;
    M22Route2::OuterLoopState _bf_state {};

    static AC_AttitudeControl_Multi_6DoF *_singleton;

};

#endif // AP_EXTERNAL_BINDING_ENABLED
