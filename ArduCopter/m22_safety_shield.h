#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/m22_safety_shield_math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <RC_Channel/RC_Channel.h>

class M22SafetyShield {
public:
    M22SafetyShield();

    static const struct AP_Param::GroupInfo var_info[];

    enum class FreshTier : uint8_t {
        OFF         = 0,
        FRESH       = 1,  // <= 150 ms
        EXTRAP      = 2,  // 150..timeout_ms (EKF displacement extrapolation, <= 0.20 m/s cap)
        GUARD_LOST  = 3,  // > timeout_ms or guard_ok==0
    };

    struct ShieldAction {
        bool enabled;
        bool clamped;
        bool estop_or_i4;
        bool guard_lost;
        bool hard_intrusion;
        bool rear_clear;
        FreshTier tier;
        float min_clear_m;
    };

    void note_companion_chan(mavlink_channel_t chan, uint32_t now_ms);
    bool handle_shield_wire(uint8_t sysid, uint8_t compid, const uint8_t raw[64], uint32_t now_ms);
    // DATA64 type = 223 (locked contract, Phase A): HUD + M22N log only, ZERO control output.
    struct ProbeTargetAlignView {
        bool     fresh;
        bool     valid;           // fresh && PT_FLAG_VALID && delta.valid && within_35deg
        bool     stable;          // PT_FLAG_STABLE
        uint16_t seq;
        uint8_t  cls;             // ProbeTargetClass
        float    d_plane_m;
        float    d_core_m;
        float    r_patch_m;
        float    sigma_deg;
        float    dth_rad;         // pitch increment (nose up +)
        float    dpsi_rad;        // yaw increment after 75-85 fade (CW +)
        float    beta_rad;
        float    phi_rad;
        float    theta_star_rad;
        bool     n_frd_ok;
        Vector3f n_frd;
        bool     n_ned_ok;
        Vector3f n_ned;
        bool     curv_valid;
        float    k1_inv_m;
        float    k2_inv_m;
        bool     cyl_off_valid;
        float    cyl_off_y_m;
        float    cyl_off_z_m;
        bool     cyl_allow_yaw;
        bool     cyl_axis_claimed;
        bool     cyl_axis_ok;
        Vector3f cyl_axis_ned;
    };

    float probe_ax_dp_rad() const { return radians(constrain_float(_ax_dp_deg.get(), -5.0f, 5.0f)); }
    float probe_ax_dy_rad() const { return radians(constrain_float(_ax_dy_deg.get(), -5.0f, 5.0f)); }

    bool handle_probe_target_wire(uint8_t sysid, uint8_t compid, const uint8_t raw[64], uint32_t now_ms);
    bool handle_m22_surface_target(uint8_t sysid, uint8_t compid, const mavlink_m22_surface_target_t &pkt, uint32_t now_ms);
    void get_probe_target_for_align(uint32_t now_ms, ProbeTargetAlignView &out) const;
    void update_50hz();

    ShieldAction apply_shield(const Matrix3f &R_ned_from_tfru,
                              const Vector3f &xT_ned,
                              const Vector3p &pos_act_m,
                              Vector3p &pos_ned_m,
                              Vector3f &vel_t_ms,
                              Vector3f &accel_t_mss,
                              bool in_approach,
                              bool in_contact,
                              bool is_unloading = false,
                              float fwd_vx_cap = 1.0e6f,
                              bool hmin_active = false,
                              float hmin_v_down_max = 1.0e6f);

    void clamp_final_accel_ned(Vector3f &accel_ned, float &ff_d_mss,
                               bool is_unloading = false,
                               float unload_ax_cap_mss = 0.0f) const;

    float clamp_yaw_rate_rads(float yaw_rate_rads) const;
    bool handle_aux_avoid_switch(RC_Channel::AuxSwitchPos ch_flag, RC_Channel::AuxFuncTrigger::Source src);

    bool is_enabled() const { return _enable.get() != 0 && _pilot_enable; }
    bool is_param_enabled() const { return _enable.get() != 0; }
    bool is_clamping() const { return _last_clamped; }
    bool estop_or_i4_active(uint32_t now_ms) const;
    bool guard_fault_active(uint32_t now_ms) const;

    // Mode 30 <-> TriTilt/mode.cpp exit-unload safety handoff tracking
    void note_contact_live_state(bool tilt_locked, bool is_unloading, bool in_fault_hold, float f_des, float lead_m);
    void clear_contact_live_state();
    bool contact_live_loaded() const;
    // Loaded Mode 30 exit: latch the tilt lock with the exit point and the exit probe axis xT (NED)
    void note_contact_exit_loaded(uint32_t now_ms, const Vector3p &exit_pos_ned_m, const Vector3f &exit_xT_ned, bool pos_ok);
    // Evaluate the lock once (Copter::tritilt_update() every main loop; update_50hz() only as a fallback).
    // The caller fills the pilot / landing fields of `in`; force, retreat and timing fields are filled here.
    // Clears the lock and sends the matching GCS text on any release.
    M22ShieldMath::ExitProtectDecision step_contact_exit_protect(M22ShieldMath::ExitProtectInput in);
    void clear_contact_exit_protect();
    bool contact_exit_protect_pending() const { return _xp.start_ms != 0U; }
    uint32_t contact_exit_protect_age_ms(uint32_t now_ms) const { return (_xp.start_ms != 0U) ? (now_ms - _xp.start_ms) : 0U; }
    uint32_t contact_exit_land_max_ms() const;

private:
    static constexpr uint8_t POS_RING_SIZE = 20U; // 20 x 20 ms = 400 ms FCU NED position history

    struct PosRingSample {
        uint32_t time_ms;
        Vector3p pos_ned_m;
        uint16_t ne_reset_cnt;
        uint16_t d_reset_cnt;
        bool valid;
    };

    void sync_ekf_reset_state(uint32_t now_ms);
    void push_pos_sample(uint32_t now_ms, const Vector3p &pos_ned_m);
    bool lookup_pos_at_stamp(uint32_t obs_stamp_ms, uint32_t now_ms,
                             const Vector3p &pos_now_m, Vector3p &pos_out_m) const;
    void compute_live_freshness(uint32_t now_ms, FreshTier &tier, bool &rx_fresh) const;
    void update_contact_exit_protect(uint32_t now_ms);
    bool accept_probe_target(uint8_t sysid, uint8_t compid, const M22ShieldMath::UnpackedProbeTarget &u,
                             uint32_t now_ms, bool require_shield_pair);
    void update_probe_target_50hz(uint32_t now_ms);
    void send_m22_contact_status_5hz(uint32_t now_ms);

    AP_Int8  _enable;
    AP_Int16 _timeout_ms;
    AP_Float _safe_lat_m;
    AP_Float _hard_stop_m;
    AP_Float _brk_accel_mss;
    AP_Float _app_phi_max_deg;
    AP_Float _d_min_ceil_m;
    AP_Int8  _witness_hz;
    AP_Int16 _exit_max_ms;     // M22O_EXIT_MAX_MS
    AP_Int8  _aln_hud;         // M22O_ALN_HUD
    AP_Float _ax_dp_deg;       // M22O_AX_DP
    AP_Float _ax_dy_deg;       // M22O_AX_DY

    mavlink_channel_t _companion_chan{MAVLINK_COMM_0};
    uint32_t _companion_seen_ms{0};
    uint32_t _witness_last_ms{0};
    uint16_t _witness_seq{0};

    M22ShieldMath::UnpackedShield _sh{};
    bool _has_rx{false};
    bool _has_seq{false};
    uint16_t _last_seq{0};
    bool _has_obs_stamp{false};
    uint32_t _last_obs_stamp_ms{0};
    uint32_t _last_rx_ms{0};
    Vector3p _pos_at_obs_ned_m{};
    bool _obs_pos_interpolated{false};

    PosRingSample _pos_ring[POS_RING_SIZE]{};
    uint8_t _pos_ring_head{0};
    uint8_t _pos_ring_count{0};
    bool _ekf_reset_init{false};
    uint16_t _ekf_ne_reset_cnt{0};
    uint16_t _ekf_d_reset_cnt{0};
    uint32_t _last_ekf_reset_ms{0};
    uint16_t _sh_ne_reset_cnt{0};
    uint16_t _sh_d_reset_cnt{0};
    bool _sh_ekf_invalid{false};

    bool _last_ev_valid{false};
    bool _last_ev_guard_lost{false};
    bool _last_ev_in_contact{false};
    bool _last_ev_is_unloading{false};
    bool _last_plane_active[4]{};
    Vector3f _last_ev_xT_ned{};
    M22ShieldMath::PlaneEvalOut _last_ev{};

    bool _contact_tilt_locked{false};
    bool _contact_is_unloading{false};
    bool _contact_in_fault_hold{false};
    float _contact_f_des{0.0f};
    float _contact_lead_m{0.0f};
    // T1-1 loaded-exit tilt lock (main thread only)
    M22ShieldMath::ExitProtectTimers _xp{};
    uint32_t _xp_eval_ms{0};              // last step_contact_exit_protect() call
    Vector3p _xp_exit_pos_ned_m{};        // EKF NED position at the loaded exit
    Vector3f _xp_exit_xT_ned{};           // probe axis (unit, NED) at the loaded exit
    bool     _xp_exit_pos_ok{false};
    uint16_t _xp_ne_reset_cnt{0};
    uint16_t _xp_d_reset_cnt{0};
    uint32_t _contact_exit_crit_ms{0};

    // DATA64 type = 223 ProbeTarget (Phase A)
    M22ShieldMath::UnpackedProbeTarget _pt{};
    M22ShieldMath::ProbeAlignDelta _pt_delta{};
    bool _pt_has_rx{false};
    bool _pt_has_seq{false};
    uint16_t _pt_last_seq{0};
    bool _pt_paired_seq_valid{false};
    bool _pt_current_paired{false};
    uint16_t _pt_paired_seq{0};
    uint32_t _pt_rx_ms{0};
    bool _pt_unpaired_obs_ok{false};
    uint32_t _pt_unpaired_obs_ms{0};
    bool _pt_new_for_log{false};
    uint32_t _pt_log_ms{0};
    uint32_t _pt_hud_ms{0};
    uint32_t _contact_status_ms{0};
    bool _pt_hud_live{false};
    bool _pt_contact_prev{false};
    bool _pt_frozen_valid{false};
    Vector3f _pt_frozen_n_ned{};
    float _pt_def_deg{0.0f};
    uint32_t _pt_rx_count{0};
    uint32_t _pt_drop_count{0};

    bool _pilot_enable{true};
    bool _last_clamped{false};
    bool _last_hard_intrusion{false};
    uint32_t _last_hard_intrusion_ms{0};
    float _last_min_clear_m{30.0f};
    FreshTier _last_tier{FreshTier::OFF};
    uint32_t _sticks_centered_since_ms{0};
    uint32_t _last_switch_warn_ms{0};
    uint32_t _last_log_ms{0};
    uint32_t _last_stat_ms{0};
    uint32_t _rx_count{0};
    uint32_t _rx_drop_count{0};
};
