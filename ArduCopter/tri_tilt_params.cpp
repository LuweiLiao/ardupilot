#include "Copter.h"

#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED

const AP_Param::GroupInfo TriTiltState::var_info[] = {

    // @Param: RATE_MAX
    // @DisplayName: Tilt pitch max rate
    // @Description: Maximum tilt servo pitch rate for manual RC control. RC stick full deflection commands this rate.
    // @Units: deg/s
    // @Range: 0.5 90
    // @User: Standard
    AP_GROUPINFO("RATE_MAX", 1, TriTiltState, rate_max, 10.0f),

    // @Param: RTZ_RATE
    // @DisplayName: Tilt return to zero rate
    // @Description: Tilt servo pitch rate used when returning to the zero position.
    // @Units: deg/s
    // @Range: 0.5 30
    // @User: Standard
    AP_GROUPINFO("RTZ_RATE", 2, TriTiltState, rtz_rate, 5.0f),

    // @Param: BIAS_ROT
    // @DisplayName: Rotate EKF IMU bias with tilt
    // @Description: When the pitch offset changes, rotate the EKF3 gyro and accel bias estimates about the body Y axis by the same angle, so a bias learned at one tilt angle stays correct at another. Without it a tilt change looks like a sudden accel bias change and causes a height error.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("BIAS_ROT", 30, TriTiltState, bias_rot, 1),

    AP_GROUPEND
};

TriTiltState::TriTiltState()
    : state(State::IDLE),
      pitch_off_deg(0.0f),
      bias_rot_prev_deg(0.0f),
      cmd_pending(false),
      cmd_value(0.0f),
      cmd_rate(0.0f),
      pitch_stick_armed(false),
      rtz_needs_reset(false),
      warn_stick_not_armed_ms(0),
      warn_center_stick_ms(0),
      warn_switch_low_ms(0),
      named_float_send_ms(0),
      upper_limit_reported(false),
      lower_limit_reported(false),
      zero_position_reported(false)
{
    AP_Param::setup_object_defaults(this, var_info);
}

#endif  // AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
