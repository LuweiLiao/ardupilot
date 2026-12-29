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
    void update_50hz();

    ShieldAction apply_shield(const Matrix3f &R_ned_from_tfru,
                              const Vector3f &xT_ned,
                              const Vector3p &pos_act_m,
                              Vector3p &pos_ned_m,
                              Vector3f &vel_t_ms,
                              Vector3f &accel_t_mss,
                              bool in_approach,
                              bool in_contact);

    void clamp_final_accel_ned(Vector3f &accel_ned, float &ff_d_mss) const;

    float clamp_yaw_rate_rads(float yaw_rate_rads) const;
    bool handle_aux_avoid_switch(RC_Channel::AuxSwitchPos ch_flag, RC_Channel::AuxFuncTrigger::Source src);

    bool is_enabled() const { return _enable.get() != 0 && _pilot_enable; }
    bool is_param_enabled() const { return _enable.get() != 0; }
    bool is_clamping() const { return _last_clamped; }
    bool estop_or_i4_active(uint32_t now_ms) const;

private:
    AP_Int8  _enable;
    AP_Int16 _timeout_ms;
    AP_Float _safe_lat_m;
    AP_Float _hard_stop_m;
    AP_Float _brk_accel_mss;
    AP_Float _app_phi_max_deg;
    AP_Float _d_min_ceil_m;
    AP_Int8  _witness_hz;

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
    Vector3p _pos_at_rx_ned_m{};
    bool _last_ev_valid{false};
    bool _last_ev_guard_lost{false};
    bool _last_ev_in_contact{false};
    bool _last_plane_active[4]{};
    Vector3f _last_ev_xT_ned{};
    M22ShieldMath::PlaneEvalOut _last_ev{};

    bool _pilot_enable{true};
    bool _last_clamped{false};
    float _last_min_clear_m{30.0f};
    FreshTier _last_tier{FreshTier::OFF};
    uint32_t _sticks_centered_since_ms{0};
    uint32_t _last_switch_warn_ms{0};
    uint32_t _last_log_ms{0};
    uint32_t _last_stat_ms{0};
    uint32_t _rx_count{0};
    uint32_t _rx_drop_count{0};
};
