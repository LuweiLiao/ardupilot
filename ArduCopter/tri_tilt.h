#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Motors/AP_MotorsTri_M22_TiltParams.h>

// Hard limit of the pitch offset. The pitch joints were checked to +-150 deg, translation adds up to about 15.
#define TRITILT_PITCH_LIMIT_DEG   120.0f
// Rear thrust (fraction of full) above which the tilt does not go further beyond 90 deg
#define TRITILT_REAR_THRUST_MAX     0.6f
#define TRITILT_REAR_THRUST_CLEAR   0.50f
#define TRITILT_REAR_GUARD_MIN_DEG  20.0f

// TriTilt tilt-servo pitch control state and tunable parameters.
// Lifetime is owned by Copter::_tritilt; registered in ParametersG2 as TTLT_.
struct TriTiltState {
    static const AP_Param::GroupInfo var_info[];

    // Tunable parameters (prefix TTLT_ in GCS)
    AP_Float rate_max;      // TTLT_RATE_MAX: max manual pitch rate (deg/s)
    AP_Float rtz_rate;      // TTLT_RTZ_RATE: return-to-zero pitch rate (deg/s)
    AP_Int8  bias_rot;      // TTLT_BIAS_ROT: rotate EKF3 IMU bias states with the virtual frame
    AP_Float bf_hmin;       // TTLT_BF_HMIN: TiltPos minimum target height above home (m), 0 = off
    AP_Float bf_jerk;       // TTLT_BF_JERK: TiltPos jerk limit (m/s^3)
    AP_Float bf_zff;        // TTLT_BF_ZFF: TiltPos vertical acceleration feedforward, 0 = off, 1 = full
    AP_Float bf_zlead;      // TTLT_BF_ZLEAD: lead time of the vertical feedforward (s)
    AP_Float bf_vp;         // TTLT_BF_VP: horizontal velocity P in TiltPos, 0 = PSC_NE_VEL_P
    AP_Float bf_vi;         // TTLT_BF_VI: horizontal velocity I in TiltPos, 0 = PSC_NE_VEL_I
    AP_Float bf_dwo;        // TTLT_BF_DWO: horizontal disturbance observer bandwidth (rad/s), 0 = off
    AP_Float bf_dlam;       // TTLT_BF_DLAM: compensated fraction of the observed disturbance, 0 = only log
    AP_Float bf_frz;        // TTLT_BF_FRZ: disturbance step that holds the horizontal I term (m/s^2), 0 = off
    AP_Float bf_dwr;        // TTLT_BF_DWR: observer bandwidth while a push goes away (rad/s), 0 = TTLT_BF_DWO
    AP_Float bf_zp;         // TTLT_BF_ZP: vertical acceleration P in TiltPos, 0 = PSC_D_ACC_P
    AP_Float bf_zi;         // TTLT_BF_ZI: vertical acceleration I in TiltPos, 0 = PSC_D_ACC_I

    AP_Float frc_scl;       // TTLT_FRC_SCL: contact force sensor scale, negative reverses the sign
    AP_Float frc_ofs;       // TTLT_FRC_OFS: contact force sensor reading without load (N)
    AP_Float frc_mass;      // TTLT_FRC_MASS: effective front probe mass for specific-force compensation (kg)
    AP_Float frc_filt;      // TTLT_FRC_FILT: LPF cutoff for body-X/Z specific force compensation (Hz)
    AP_Float frc_bz;        // TTLT_FRC_BZ: lateral body-Z bending gravity/inertia cross-talk coeff (kg)
    AP_Int8  lio_fail;      // TTLT_LIO_FAIL: auto switch SRC1(LIO2) -> SRC2(MoCap) on LIO2 fault
    AP_Int8  frame_mode;    // TTLT_FRAME: 0=LegacyVirtualFrame, 1=FixedBodyFrame (slot 49, latched on ground)

    // M22 tilt and joint parameters, read by AP_MotorsTri_M22 (TTLT_ENABLE, TTLT_PIT_MAX, ...)
    AP_MotorsTri_M22_TiltParams m22;

    enum class State : uint8_t {
        IDLE = 0,
        HOLD,
        MANUAL,
        RTZ_WAIT,
        RTZ_ACTIVE,
        GOTO_TARGET,   // move toward cmd_value at cmd_rate, then hold
    } state;

    float    pitch_off_deg;

    // 6DoF translation: trans_req is the RC switch (TRITILT_6DOF_TRANS, on without a switch).
    // TiltPos forces it on, and it stays on after leaving TiltPos until the airframe is near level.
    bool     trans_req;
    bool     trans_forced;

    uint32_t level_start_ms;     // non-zero while returning to level for a landing
    float    rear_thrust_lpf;    // filtered rear propeller thrust, fraction of full, negative = reverse
    bool     rear_limit_latched; // hysteresis latch for rear-prop tilt guard
    float    bias_rot_prev_deg;  // pitch offset the EKF bias states were last rotated to

    // MAVLink command fields
    bool     cmd_pending;
    float    cmd_value;  // target angle (deg)
    float    cmd_rate;   // motion rate (deg/s); 0 = use TTLT_RATE_MAX default

    // Set true once the pitch stick has been centered after power-on.
    // Manual rate commands are blocked until this is true.
    bool pitch_stick_armed;

    // Set true when RTZ completes (pitch at zero). Cleared when the RTZ
    // switch goes low. Prevents RTZ from re-triggering while switch stays high.
    bool rtz_needs_reset;

    // Throttle-limited warning timestamps
    uint32_t warn_stick_not_armed_ms;
    uint32_t warn_center_stick_ms;
    uint32_t warn_switch_low_ms;
    uint32_t warn_rear_ms;
    uint32_t named_float_send_ms;
    uint32_t ekf_src_send_ms{};
    uint32_t last_ekf_src_mask{};
    bool     lidar_cal_lock{};
    uint32_t lidar_cal_lock_ms{};
    uint32_t rk_sys_st{};
    uint32_t rk_sys_st_ms{};
    uint32_t rk_sys_st_seq{};
    uint32_t lio2_ready_since_ms{};
    uint32_t lio2_bad_since_ms{};
    uint32_t lio2_bad_rk_seq{};
    uint32_t viso_ok_since_ms{};
    uint32_t lio2_loss_since_ms{};
    uint32_t warn_lio2_fail_ms{};
    bool     lio2_ever_ready{};
    bool     lio2_failover_latched{};
    bool     lio2_failover_was_ekf{};
    bool     lio2_nomocap_fs_sent{};
    bool     fs_level_active{};
    bool     body_frame_active{};
    bool     body_frame_prev{};
    bool     fstrate_compiled{};
    int8_t   fstrate_latched{};
    uint32_t frame_float_send_ms{};
    int8_t   last_frame_sent{-1};
    // P0-1: after a pilot override or a landing-forced release of the loaded-exit tilt lock the airframe
    // returns to 0 deg at <= 10 deg/s (no descent meanwhile on a landing path)
    bool     exit_slow_level{};
    uint32_t exit_slow_level_ms{};
    // P1-3: low-altitude HMIN tilt gate (Mode 29/30)
    uint32_t warn_hmin_tilt_ms{};
    bool     hmin_tilt_limited{};
    // Internal Mode 30 normal-alignment GOTO state (zero MAVLink control path)
    bool     align_goto_active{};
    float    last_pitch_rate_dps{};

    // Boundary notification flags (fire once on entry)
    bool upper_limit_reported;
    bool lower_limit_reported;
    bool zero_position_reported;

    TriTiltState();
};
