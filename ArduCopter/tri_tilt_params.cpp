#include "Copter.h"

#if AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)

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

    // @Param: EST
    // @DisplayName: 俯仰偏置的实现方式
    // @Description: 0 旋转 IMU 和罗盘读数，EKF 估计虚拟姿态；1 EKF 估计真实姿态，偏置加在控制器使用的 AHRS 视图上。只对 M22 生效，上锁时切换才起作用
    // @Values: 0:Rotate IMU and compass, 1:AHRS view trim
    // @User: Advanced
    AP_GROUPINFO("EST", 3, TriTiltState, est_mode, 0),

    AP_GROUPEND
};

TriTiltState::TriTiltState()
    : state(State::IDLE),
      pitch_off_deg(0.0f),
      cmd_pending(false),
      cmd_value(0.0f),
      cmd_rate(0.0f),
      pitch_stick_armed(false),
      rtz_needs_reset(false),
      warn_stick_not_armed_ms(0),
      warn_center_stick_ms(0),
      warn_switch_low_ms(0),
      named_float_send_ms(0),
      contact_float_send_ms(0),
      upper_limit_reported(false),
      lower_limit_reported(false),
      zero_position_reported(false),
      est_view(false)
{
    AP_Param::setup_object_defaults(this, var_info);
}

#endif  // AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)
