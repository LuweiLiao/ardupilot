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

    // @Param: MAGB_YAW
    // @DisplayName: 大角度变姿前要求的航向变化
    // @Description: EKF 用磁力计定航向时，只俯仰不转航向，航向误差和机体 Y 轴磁零偏分不开，EKF 学磁零偏时航向会漂。起飞后（EKF 空中航向对准之后）航向转离起点超过这个角度，才允许俯仰偏置超过 TTLT_MAGB_PIT。EKF 航向重置或 COMPASS_OFS 改变后重新计算。用 GPS 等非磁力计航向时不检查。0 不检查。只对 M22 生效
    // @Units: deg
    // @Range: 0 180
    // @User: Advanced
    AP_GROUPINFO("MAGB_YAW", 4, TriTiltState, magb_yaw, 90.0f),

    // @Param: MAGB_PIT
    // @DisplayName: 航向变化不够时的最大俯仰偏置
    // @Description: 见 TTLT_MAGB_YAW。如果已经超过这个角度（例如飞行中 EKF 航向重置），保持当前角度，只是不让继续增大
    // @Units: deg
    // @Range: 0 90
    // @User: Advanced
    AP_GROUPINFO("MAGB_PIT", 5, TriTiltState, magb_pit, 20.0f),

    // @Param: MAGB_SAVE
    // @DisplayName: 上锁时保存学到的磁零偏
    // @Description: 1 时，航向已经转够 TTLT_MAGB_YAW、俯仰偏置为 0、EKF 机体磁零偏方差足够小（各轴标准差小于 6 mGauss）时记下学到的零偏，上锁时写入 EKF 正在用的那个磁力计的 COMPASS_OFS，下次开机从更准的值开始。只对 M22 生效
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("MAGB_SAVE", 6, TriTiltState, magb_save, 0),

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
      est_view(false),
      magb_observable(false),
      magb_tracking(false),
      magb_yaw_ref_deg(0.0f),
      magb_reset_ms(0),
      magb_was_armed(false),
      magb_save_valid(false),
      magb_save_idx(0),
      warn_magb_ms(0)
{
    AP_Param::setup_object_defaults(this, var_info);
}

#endif  // AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)
