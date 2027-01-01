#pragma once

/// @file    AC_AttitudeControl_Multi.h
/// @brief   ArduCopter attitude control library

#include <atomic>
#include "AC_AttitudeControl.h"
#include "AC_RateLESO.h"
#include <AP_Motors/AP_MotorsMulticopter.h>

// default rate controller PID gains
#ifndef AC_ATC_MULTI_RATE_RP_P
  # define AC_ATC_MULTI_RATE_RP_P           0.135f
#endif
#ifndef AC_ATC_MULTI_RATE_RP_I
  # define AC_ATC_MULTI_RATE_RP_I           0.135f
#endif
#ifndef AC_ATC_MULTI_RATE_RP_D
  # define AC_ATC_MULTI_RATE_RP_D           0.0036f
#endif
#ifndef AC_ATC_MULTI_RATE_RP_IMAX
 # define AC_ATC_MULTI_RATE_RP_IMAX         0.5f
#endif
#ifndef AC_ATC_MULTI_RATE_RPY_FILT_HZ
 # define AC_ATC_MULTI_RATE_RPY_FILT_HZ      20.0f
#endif
#ifndef AC_ATC_MULTI_RATE_YAW_P
 # define AC_ATC_MULTI_RATE_YAW_P           0.180f
#endif
#ifndef AC_ATC_MULTI_RATE_YAW_I
 # define AC_ATC_MULTI_RATE_YAW_I           0.018f
#endif
#ifndef AC_ATC_MULTI_RATE_YAW_D
 # define AC_ATC_MULTI_RATE_YAW_D           0.0f
#endif
#ifndef AC_ATC_MULTI_RATE_YAW_IMAX
 # define AC_ATC_MULTI_RATE_YAW_IMAX        0.5f
#endif
#ifndef AC_ATC_MULTI_RATE_YAW_FILT_HZ
 # define AC_ATC_MULTI_RATE_YAW_FILT_HZ     2.5f
#endif


class AC_AttitudeControl_Multi : public AC_AttitudeControl {
public:
	AC_AttitudeControl_Multi(AP_AHRS_View &ahrs, AP_MotorsMulticopter& motors);

	// empty destructor to suppress compiler warning
	virtual ~AC_AttitudeControl_Multi() {}

    // pid accessors
    AC_PID& get_rate_roll_pid() override { return _pid_rate_roll; }
    AC_PID& get_rate_pitch_pid() override { return _pid_rate_pitch; }
    AC_PID& get_rate_yaw_pid() override { return _pid_rate_yaw; }
    const AC_PID& get_rate_roll_pid() const override { return _pid_rate_roll; }
    const AC_PID& get_rate_pitch_pid() const override { return _pid_rate_pitch; }
    const AC_PID& get_rate_yaw_pid() const override { return _pid_rate_yaw; }

    void set_rate_observer_grounded(bool grounded) override;
    Vector3f get_rate_leso_comp() const override {
        return Vector3f(_leso_u_out[0].load(std::memory_order_relaxed),
                        _leso_u_out[1].load(std::memory_order_relaxed),
                        _leso_u_out[2].load(std::memory_order_relaxed));
    }
#if HAL_LOGGING_ENABLED
    void Write_LESO() override;
#endif

    // M22 contact-state LESO / rate-I snapshot freeze (see AC_AttitudeControl.h)
    void set_contact_rate_hold(uint8_t axis_mask, bool hold, const Vector3f &leso_z2_snap, const Vector3f &pid_i_snap) override;
    void relax_contact_rate_toward(uint8_t axis_mask, float dt, float tc, const Vector3f &leso_z2_tgt, const Vector3f &pid_i_tgt) override;
    void release_contact_rate_hold_slowly(uint8_t axis_mask, float tc) override;
    bool get_rate_observer_snapshot(Vector3f &leso_z2_out, Vector3f &pid_i_out) const override;
    uint8_t get_contact_rate_hold_mask() const override { return _contact_applied_mask.load(std::memory_order_relaxed); }
    uint32_t get_contact_reset_ms() const override;

    // Update Alt_Hold angle maximum
    void update_althold_lean_angle_max(float throttle_in) override;

    // Set output throttle
    void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;

    // Calculate body-frame throttle required to produce the given earth-frame throttle input (accounts for vehicle tilt)
    virtual float get_throttle_boosted(float throttle_in);

    // Set desired throttle vs attitude mixing (actual mix is slewed toward this value over 1~2 seconds)
    // Low values favor pilot/autopilot throttle over attitude control; high values prioritize attitude control
    // Has no effect when throttle is above hover throttle
    void set_throttle_mix_min() override { _throttle_rpy_mix_desired = _thr_mix_min; }
    void set_throttle_mix_man() override { _throttle_rpy_mix_desired = _thr_mix_man; }
    void set_throttle_mix_max(float ratio) override;
    void set_throttle_mix_value(float value) override { _throttle_rpy_mix_desired = _throttle_rpy_mix = value; }
    float get_throttle_mix(void) const override { return _throttle_rpy_mix; }

    // Returns true if throttle mix is near minimum (i.e., attitude control is deprioritised)
    bool is_throttle_mix_min() const override { return (_throttle_rpy_mix < 1.25f * _thr_mix_min); }

    // run lowest level body-frame rate controller and send outputs to the motors
    void rate_controller_run_dt(const Vector3f& gyro_rads, float dt, const Vector3f& ang_vel_body_rads) override;
    void rate_controller_run() override;
    void rate_controller_target_reset() override;
    void record_rate_modifiers() override;

    // sanity check parameters.  should be called once before take-off
    void parameter_sanity_check() override;

    // set the PID notch sample rates
    void set_notch_sample_rate(float sample_rate) override;

    // user settable parameters
    static const struct AP_Param::GroupInfo var_info[];

protected:

    // returns the PD multiplier to apply on high throttle slew, 1.0 otherwise. Angle P is boosted by its square
    float get_throttle_pd_boost() const;

    // Slews the current throttle-to-attitude mix ratio toward the target (_throttle_rpy_mix_desired)
    void update_throttle_rpy_mix(float dt);

    // Get throttle limit based on priority of attitude vs throttle control (used for blending during low thrust)
    float get_throttle_avg_max(float throttle_in);

    AP_MotorsMulticopter& _motors_multi;

    // Roll rate PID controller (used for body-frame angular rate control)
    AC_PID                _pid_rate_roll {
        AC_PID::Defaults{
            .p         = AC_ATC_MULTI_RATE_RP_P,
            .i         = AC_ATC_MULTI_RATE_RP_I,
            .d         = AC_ATC_MULTI_RATE_RP_D,
            .ff        = 0.0f,
            .imax      = AC_ATC_MULTI_RATE_RP_IMAX,
            .filt_T_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ,
            .filt_E_hz = 0.0f,
            .filt_D_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ,
            .srmax     = 0,
            .srtau     = 1.0
        }
    };
    // Pitch rate PID controller (used for body-frame angular rate control)
    AC_PID                _pid_rate_pitch{
        AC_PID::Defaults{
            .p         = AC_ATC_MULTI_RATE_RP_P,
            .i         = AC_ATC_MULTI_RATE_RP_I,
            .d         = AC_ATC_MULTI_RATE_RP_D,
            .ff        = 0.0f,
            .imax      = AC_ATC_MULTI_RATE_RP_IMAX,
            .filt_T_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ,
            .filt_E_hz = 0.0f,
            .filt_D_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ,
            .srmax     = 0,
            .srtau     = 1.0
        }
    };
    // Yaw rate PID controller (used for body-frame angular rate control)
    AC_PID                _pid_rate_yaw{
        AC_PID::Defaults{
            .p         = AC_ATC_MULTI_RATE_YAW_P,
            .i         = AC_ATC_MULTI_RATE_YAW_I,
            .d         = AC_ATC_MULTI_RATE_YAW_D,
            .ff        = 0.0f,
            .imax      = AC_ATC_MULTI_RATE_YAW_IMAX,
            .filt_T_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ,
            .filt_E_hz = AC_ATC_MULTI_RATE_YAW_FILT_HZ,
            .filt_D_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ,
            .srmax     = 0,
            .srtau     = 1.0
        }
    };

    AP_Float              _thr_mix_man;     // throttle vs attitude control prioritisation used when using manual throttle (higher values mean we prioritise attitude control over throttle)
    AP_Float              _thr_mix_min;     // throttle vs attitude control prioritisation used when landing (higher values mean we prioritise attitude control over throttle)
    AP_Float              _thr_mix_max;     // throttle vs attitude control prioritisation used during active flight (higher values mean we prioritise attitude control over throttle)

    // angle_p/pd boost multiplier
    AP_Float              _throttle_gain_boost;

    // 3-axis rate-loop lag-synchronized LESO (ATC_ESO_R_*, ATC_ESO_P_*, ATC_ESO_Y_*)
    AC_RateLESO           _leso_roll;
    AC_RateLESO           _leso_pitch;
    AC_RateLESO           _leso_yaw;
    std::atomic<bool>     _leso_grounded{true};
    std::atomic<bool>     _leso_reset_req{false};
    std::atomic<float>    _leso_u_out[3]{{0.0f}, {0.0f}, {0.0f}};
    bool                  _leso_relax_next;
    float                 _leso_relax_tc_next{AC_ATTITUDE_RATE_RELAX_TC};
    Vector3f              _prev_b0_sc{1.0f, 1.0f, 1.0f};

#if HAL_LOGGING_ENABLED
    struct LesoLogSnapshot {
        uint64_t time_us;
        float gyr[3];
        float est[3];
        float fhat[3];
        float ueff[3];
        float ulag[3];
        float ueso[3];
        uint8_t sat_mask;
        uint8_t en_mask;
        bool active;
    } _leso_log;
    uint64_t              _last_leso_log_us;
#endif

    void reset_rate_observers() override;
    void relax_rate_observers(float dt, float tc) override;

    // M22 contact freeze request (written by the flight mode, consumed by the rate loop).
    // Per-axis index order: 0 = diff/roll, 1 = pitch, 2 = spin/yaw.
    enum class ContactAxisMode : uint8_t {
        NORMAL = 0,   // normal LESO update / PID integration
        HOLD   = 1,   // z2 and I pinned to target
        RELAX  = 2,   // z2 and I relax toward target with tc, no integration
        RAMP   = 3,   // integration resumes with gain ramp 0 -> 1 (tc)
    };
    struct ContactHoldReq {
        ContactAxisMode mode[3];
        float z2_tgt[3];
        float i_tgt[3];
        float tc[3];
        uint32_t refresh_ms[3];
        uint32_t reset_ms;        // last deliberate observer / I reset seen by the rate loop (P2-1)
    };
    static uint8_t contact_mask_to_axes(uint8_t contract_mask);
    void contact_req_set(uint8_t axis_mask, ContactAxisMode mode, float tc,
                         const Vector3f &z2_tgt, const Vector3f &i_tgt);

    mutable HAL_Semaphore _contact_sem;
    ContactHoldReq        _contact_req {};          // guarded by _contact_sem
    Vector3f              _obs_pub_z2;              // guarded by _contact_sem
    Vector3f              _obs_pub_i;               // guarded by _contact_sem
    bool                  _obs_pub_leso_valid{false}; // guarded by _contact_sem
    // rate-loop owned
    ContactAxisMode       _contact_mode_prev[3] {ContactAxisMode::NORMAL, ContactAxisMode::NORMAL, ContactAxisMode::NORMAL};
    float                 _contact_ramp_g[3] {1.0f, 1.0f, 1.0f};
    bool                  _contact_ramp_done[3] {false, false, false};
    std::atomic<uint8_t>  _contact_applied_mask{0};

    // per-loop sysid and gain scale modifiers recorded for the rate controller, which may run several times per main loop on the rate thread
    struct {
        Vector3f sysid_ang_vel_body_rads;
        Vector3f actuator_sysid;
        Vector3f pd_scale{1,1,1};
        Vector3f i_scale{1,1,1};
        // the angle P scale the angle controller ran with, reported by get_last_angle_P_scale()
        Vector3f angle_P_scale{1,1,1};
        bool leso_relax;
        float leso_relax_tc{AC_ATTITUDE_RATE_RELAX_TC};
    } _rate_modifiers;
};
