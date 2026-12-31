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

    // @Param: BF_HMIN
    // @DisplayName: TiltPos minimum height
    // @Description: In TiltPos mode the position target is not allowed to descend below this height above home. Motion along the stick direction continues only in its non-descending part. The limit applies while the pitch offset is above 5 degrees, so landing in TiltPos is possible when level. 0 disables the limit. Include the tail drop below the CG at large tilt angles.
    // @Units: m
    // @Range: 0 5
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("BF_HMIN", 31, TriTiltState, bf_hmin, 0.6f),

    // @Param: BF_JERK
    // @DisplayName: TiltPos jerk limit
    // @Description: Jerk limit of the TiltPos planner. The velocity vector settles with a time constant of about min(LOIT_ACC_MAX_M, PILOT_ACC_Z) / BF_JERK after a stick change, so larger values stop sooner but demand faster changes from the position controller.
    // @Units: m/s/s/s
    // @Range: 1 20
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("BF_JERK", 32, TriTiltState, bf_jerk, 5.0f),

    // @Param: BF_ZFF
    // @DisplayName: TiltPos vertical acceleration feedforward
    // @Description: Fraction of the throttle needed for the planned vertical acceleration that TiltPos applies directly, based on the hover throttle. Without it the vertical motion trails the horizontal motion and overshoots after the stick is released. It acts on the planned motion only and does not change the stability of the altitude controller. 0 disables it.
    // @Range: 0 1.5
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("BF_ZFF", 33, TriTiltState, bf_zff, 1.0f),

    // @Param: BF_ZLEAD
    // @DisplayName: TiltPos vertical feedforward lead time
    // @Description: Time by which the vertical feedforward (TTLT_BF_ZFF) runs ahead of the planned acceleration, to make up for the throttle filter and motor lag.
    // @Units: s
    // @Range: 0 0.3
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("BF_ZLEAD", 34, TriTiltState, bf_zlead, 0.15f),

    // @Param: BF_VP
    // @DisplayName: TiltPos horizontal velocity P gain
    // @Description: Used instead of PSC_NE_VEL_P in TiltPos mode only. Other modes keep PSC_NE_VEL_P. 0 uses PSC_NE_VEL_P in TiltPos as well.
    // @Range: 0 6
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("BF_VP", 35, TriTiltState, bf_vp, 0.0f),

    // @Param: BF_VI
    // @DisplayName: TiltPos horizontal velocity I gain
    // @Description: Used instead of PSC_NE_VEL_I in TiltPos mode only. Other modes keep PSC_NE_VEL_I. 0 uses PSC_NE_VEL_I in TiltPos as well.
    // @Range: 0 6
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("BF_VI", 36, TriTiltState, bf_vi, 0.0f),

    // @Param: BF_DWO
    // @DisplayName: TiltPos disturbance observer bandwidth
    // @Description: Bandwidth of the horizontal disturbance observer in TiltPos mode. It estimates wind, cable pull and similar forces from the difference between the commanded and the achieved acceleration. The estimate is logged in M22D. 0 disables the observer.
    // @Units: rad/s
    // @Range: 0 12
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("BF_DWO", 37, TriTiltState, bf_dwo, 0.0f),

    // @Param: BF_DLAM
    // @DisplayName: TiltPos disturbance compensation
    // @Description: Fraction of the observed horizontal disturbance that TiltPos compensates. 0 only estimates and logs it, for a first flight.
    // @Range: 0 1
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("BF_DLAM", 38, TriTiltState, bf_dlam, 0.0f),

    // @Param: BF_ZP
    // @DisplayName: TiltPos vertical acceleration P gain
    // @Description: Used instead of PSC_D_ACC_P in TiltPos mode only. Other modes keep PSC_D_ACC_P. 0 uses PSC_D_ACC_P in TiltPos as well.
    // @Range: 0 0.2
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("BF_ZP", 39, TriTiltState, bf_zp, 0.0f),

    // @Param: BF_ZI
    // @DisplayName: TiltPos vertical acceleration I gain
    // @Description: Used instead of PSC_D_ACC_I in TiltPos mode only. Other modes keep PSC_D_ACC_I. 0 uses PSC_D_ACC_I in TiltPos as well.
    // @Range: 0 0.5
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("BF_ZI", 40, TriTiltState, bf_zi, 0.0f),

    // @Param: BF_FRZ
    // @DisplayName: TiltPos push detection
    // @Description: While the observed horizontal disturbance differs from its 3 s average by more than this, TiltPos holds the horizontal velocity I term. A push or a contact then does not wind it up and the vehicle does not swing back when the push ends. While it is held a lasting push is only countered by the P gains and TTLT_BF_DLAM. Needs TTLT_BF_DWO. 0 disables it.
    // @Units: m/s/s
    // @Range: 0 1
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("BF_FRZ", 41, TriTiltState, bf_frz, 0.0f),

    // @Param: BF_DWR
    // @DisplayName: TiltPos observer bandwidth at release
    // @Description: Bandwidth of the horizontal disturbance observer while a push found by TTLT_BF_FRZ goes away, so the compensation is taken back quickly. Values below TTLT_BF_DWO have no effect.
    // @Units: rad/s
    // @Range: 0 18
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("BF_DWR", 42, TriTiltState, bf_dwr, 0.0f),

    // @Param: FRC_SCL
    // @DisplayName: Contact force sensor scale
    // @Description: Factor on the weight reported by the ADM002 load cell transmitter (SERIALn_PROTOCOL 51). 1 uses the calibration stored in the transmitter, a negative value reverses the sign.
    // @Range: -10 10
    // @User: Advanced
    AP_GROUPINFO("FRC_SCL", 43, TriTiltState, frc_scl, 1.0f),

    // @Param: FRC_OFS
    // @DisplayName: Contact force sensor offset
    // @Description: Force measured without load, after TTLT_FRC_SCL. It is subtracted from the measured force.
    // @Units: N
    // @User: Advanced
    AP_GROUPINFO("FRC_OFS", 44, TriTiltState, frc_ofs, 0.0f),

    // @Param: FRC_MASS
    // @DisplayName: Contact force sensor probe mass
    // @Description: Effective mass mounted in front of the load cell sensing element, used to subtract gravity and linear inertial loading along true body +X (inverse-rotated from virtual IMU frame). 0 disables compensation.
    // @Range: 0 2.0
    // @Units: kg
    // @User: Advanced
    AP_GROUPINFO("FRC_MASS", 45, TriTiltState, frc_mass, 0.0f),

    // @Param: FRC_FILT
    // @DisplayName: Contact force inertia filter frequency
    // @Description: Low-pass filter cutoff frequency on true body-X/Z specific force before subtracting probe gravity/inertia terms. 0 disables extra filtering.
    // @Range: 0 30
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("FRC_FILT", 46, TriTiltState, frc_filt, 5.0f),

    // @Param: FRC_BZ
    // @DisplayName: Contact force lateral bending cross-talk
    // @Description: Effective lateral gravity/inertia coupling along true body +Z (perpendicular to probe axis) to remove cantilever bending zero-shift between 0 deg and +-90 deg. Calibrated by 3-pose force calibration (MAV_CMD_USER_2). 0 disables lateral term.
    // @Range: -1.0 1.0
    // @Units: kg
    // @User: Advanced
    AP_GROUPINFO("FRC_BZ", 47, TriTiltState, frc_bz, 0.0f),

    // @Param: LIO_FAIL
    // @DisplayName: Auto failover from SRC1 LIO2 to SRC2 MoCap
    // @Description: Automatically switch EKF3 from SRC1 (LIO2) to SRC2 (MoCap/ExternalNav) when LIO2 fails or degrades and MoCap is healthy. Latches on SRC2 until manually switched back to SRC1.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("LIO_FAIL", 48, TriTiltState, lio_fail, 1),

    // @Param: ENABLE
    // @DisplayName: M22 tilt enable
    // @Description: Enable fixed-point tilting: the pitch joints compensate the pitch offset and the attitude controller's forward thrust is applied. When 0 the pitch offset state machine does not run. Was MOT_TILT_EN.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("ENABLE", 3, TriTiltState, m22.enable, 1),

    // @Param: PIT_MAX
    // @DisplayName: M22 max pitch offset
    // @Description: Largest pitch offset (virtual frame angle) the stick or MAV_CMD_USER_1 can command, both directions. Values above 120 are treated as 120. Beyond 90 the rear propeller works in reverse; increase in small steps. Was MOT_PIT_OFF_MAX.
    // @Units: deg
    // @Range: 0 120
    // @User: Standard
    AP_GROUPINFO("PIT_MAX", 4, TriTiltState, m22.pit_max, 20.0f),

    // @Param: FWD_FACT
    // @DisplayName: M22 forward thrust factor
    // @Description: Scale of the attitude controller's forward thrust input applied to the pitch joints. Was MOT_FORW_FACT.
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("FWD_FACT", 5, TriTiltState, m22.fwd_fact, 1.0f),

    // @Param: LAT_EN
    // @DisplayName: M22 lateral thrust enable
    // @Description: Apply the attitude controller's lateral thrust input through the roll joints. Was MOT_LAT_ENABLE.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("LAT_EN", 6, TriTiltState, m22.lat_en, 1),

    // @Param: LAT_FACT
    // @DisplayName: M22 lateral thrust factor
    // @Description: Scale of the attitude controller's lateral thrust input applied to the roll joints. Was MOT_LAT_FACT.
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("LAT_FACT", 7, TriTiltState, m22.lat_fact, 1.0f),

    // @Param: JNT_PIT_MAX
    // @DisplayName: M22 pitch joint limit
    // @Description: Largest pitch joint angle sent to the joints, both directions. Arming is refused outside 0 to 180. Was MOT_PIT_ANG_MAX.
    // @Units: deg
    // @Range: 0 180
    // @User: Standard
    AP_GROUPINFO("JNT_PIT_MAX", 8, TriTiltState, m22.jnt_pit_max, 180.0f),

    // @Param: JNT_ROL_MAX
    // @DisplayName: M22 roll joint limit
    // @Description: Largest roll joint angle sent to the joints in either direction. The default is 12 degrees. Arming is refused outside 0 to 12 degrees.
    // @Units: deg
    // @Range: 0 12
    // @User: Standard
    AP_GROUPINFO("JNT_ROL_MAX", 9, TriTiltState, m22.jnt_rol_max, AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG),

    // @Param: SVO_RP_REV
    // @DisplayName: M22 right pitch joint reverse
    // @Description: Reverse the right pitch tilt joint command. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_RP_REV.
    // @Values: 0:Normal,1:Reversed
    // @User: Advanced
    AP_GROUPINFO("SVO_RP_REV", 10, TriTiltState, m22.svo_rev[0], 0),

    // @Param: SVO_RR_REV
    // @DisplayName: M22 right roll joint reverse
    // @Description: Reverse the right roll tilt joint command. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_RR_REV.
    // @Values: 0:Normal,1:Reversed
    // @User: Advanced
    AP_GROUPINFO("SVO_RR_REV", 11, TriTiltState, m22.svo_rev[1], 0),

    // @Param: SVO_LP_REV
    // @DisplayName: M22 left pitch joint reverse
    // @Description: Reverse the left pitch tilt joint command. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_LP_REV.
    // @Values: 0:Normal,1:Reversed
    // @User: Advanced
    AP_GROUPINFO("SVO_LP_REV", 12, TriTiltState, m22.svo_rev[2], 0),

    // @Param: SVO_LR_REV
    // @DisplayName: M22 left roll joint reverse
    // @Description: Reverse the left roll tilt joint command. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_LR_REV.
    // @Values: 0:Normal,1:Reversed
    // @User: Advanced
    AP_GROUPINFO("SVO_LR_REV", 13, TriTiltState, m22.svo_rev[3], 0),

    // @Param: SVO_RP_OFF
    // @DisplayName: M22 right pitch joint zero offset
    // @Description: Added to the right pitch tilt joint command after reversing. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_RP_OFF.
    // @Units: cdeg
    // @User: Advanced
    AP_GROUPINFO("SVO_RP_OFF", 14, TriTiltState, m22.svo_off[0], 0),

    // @Param: SVO_RR_OFF
    // @DisplayName: M22 right roll joint zero offset
    // @Description: Added to the right roll tilt joint command after reversing. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_RR_OFF.
    // @Units: cdeg
    // @User: Advanced
    AP_GROUPINFO("SVO_RR_OFF", 15, TriTiltState, m22.svo_off[1], 0),

    // @Param: SVO_LP_OFF
    // @DisplayName: M22 left pitch joint zero offset
    // @Description: Added to the left pitch tilt joint command after reversing. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_LP_OFF.
    // @Units: cdeg
    // @User: Advanced
    AP_GROUPINFO("SVO_LP_OFF", 16, TriTiltState, m22.svo_off[2], 0),

    // @Param: SVO_LR_OFF
    // @DisplayName: M22 left roll joint zero offset
    // @Description: Added to the left roll tilt joint command after reversing. Applies to both servo PWM and LK CAN joint output. Was MOT_SVO_LR_OFF.
    // @Units: cdeg
    // @User: Advanced
    AP_GROUPINFO("SVO_LR_OFF", 17, TriTiltState, m22.svo_off[3], 0),

    // @Param: FRAME
    // @DisplayName: Tilt control coordinate frame architecture
    // @Description: 0=Legacy Scheme-A virtual IMU/compass rotation; 1=Pure fixed physical body frame (zero IMU/compass rotation, 312/SO(3) attitude control, body-frame wrench allocation). Latched on ground while disarmed only.
    // @Values: 0:LegacyVirtualFrame,1:FixedBodyFrame
    // @User: Advanced
    AP_GROUPINFO("FRAME", 49, TriTiltState, frame_mode, 0),

    AP_GROUPEND
};

TriTiltState::TriTiltState()
    : state(State::IDLE),
      pitch_off_deg(0.0f),
      trans_req(true),
      trans_forced(false),
      level_start_ms(0),
      rear_thrust_lpf(0.0f),
      rear_limit_latched(false),
      bias_rot_prev_deg(0.0f),
      cmd_pending(false),
      cmd_value(0.0f),
      cmd_rate(0.0f),
      pitch_stick_armed(false),
      rtz_needs_reset(false),
      warn_stick_not_armed_ms(0),
      warn_center_stick_ms(0),
      warn_switch_low_ms(0),
      warn_rear_ms(0),
      named_float_send_ms(0),
      upper_limit_reported(false),
      lower_limit_reported(false),
      zero_position_reported(false)
{
    AP_Param::setup_object_defaults(this, var_info);
}

#endif  // AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
