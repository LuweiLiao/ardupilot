#include "Copter.h"
#include "m22_safety_shield.h"

const AP_Param::GroupInfo M22SafetyShield::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: M22 3D obstacle guard and top-contact safety shield enable
    // @Description: 0=Shadow/Disabled (safe default), 1=Active post-shaper shield in Mode 29/30
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("ENABLE", 1, M22SafetyShield, _enable, 0),

    // @Param: TIMEOUT_MS
    // @DisplayName: M22 shield timeout before GUARD_LOST
    // @Units: ms
    // @Range: 200 1500
    // @User: Advanced
    AP_GROUPINFO("TIMEOUT_MS", 2, M22SafetyShield, _timeout_ms, 500),

    // @Param: SAFE_LAT_M
    // @DisplayName: M22 lateral obstacle braking stop margin from airframe envelope
    // @Units: m
    // @Range: 0.20 1.50
    // @User: Advanced
    AP_GROUPINFO("SAFE_LAT_M", 3, M22SafetyShield, _safe_lat_m, 0.35f),

    // @Param: HARD_STOP_M
    // @DisplayName: M22 Mode 30 CONTACT lateral hard intrusion threshold
    // @Units: m
    // @Range: 0.15 0.60
    // @User: Advanced
    AP_GROUPINFO("HARD_STOP_M", 4, M22SafetyShield, _hard_stop_m, 0.25f),

    // @Param: BRK_ACCEL
    // @DisplayName: M22 shield braking deceleration
    // @Units: m/s/s
    // @Range: 0.5 4.0
    // @User: Advanced
    AP_GROUPINFO("BRK_ACCEL", 5, M22SafetyShield, _brk_accel_mss, 1.5f),

    // @Param: APP_PHI_MAX
    // @DisplayName: M22 Mode 30 APPROACH max target surface tilt angle for soft-touch exemption
    // @Units: deg
    // @Range: 5 35
    // @User: Advanced
    AP_GROUPINFO("APP_PHI_MAX", 6, M22SafetyShield, _app_phi_max_deg, 20.0f),

    // @Param: D_MIN_CEIL
    // @DisplayName: M22 absolute axial rotor clearance floor during flat top contact
    // @Units: m
    // @Range: 0.18 0.45
    // @User: Advanced
    AP_GROUPINFO("D_MIN_CEIL", 7, M22SafetyShield, _d_min_ceil_m, 0.22f),

    // @Param: WITNESS_HZ
    // @DisplayName: M22 Track-2 physical FRD IMU witness rate to companion (DATA64 type=222)
    // @Units: Hz
    // @Range: 0 50
    // @User: Advanced
    AP_GROUPINFO("WITNESS_HZ", 8, M22SafetyShield, _witness_hz, 50),

    // @Param: EXIT_MAX_MS
    // @DisplayName: M22 loaded Mode 30 exit tilt-hold alarm time
    // @Description: After leaving Mode 30 while the probe is loaded, automatic return-to-level / RTZ / landing levelling stays locked while the force sensor is healthy and reads >= 0.5 N. It is released only after the force stays below 0.5 N for 60 ms, on disarm or on landing. If the probe is still loaded after this time the lock is KEPT and a CRITICAL "probe still loaded - pull back!" is sent every second. With an unhealthy force sensor the lock is released after 350 ms (WARNING).
    // @Units: ms
    // @Range: 500 10000
    // @User: Advanced
    AP_GROUPINFO("EXIT_MAX_MS", 9, M22SafetyShield, _exit_max_ms, 3000),

    // @Param: ALN_HUD
    // @DisplayName: M22 probe target alignment HUD (DATA64 type 223, phase A)
    // @Description: 1 = when a valid paired DATA64 type 223 probe target is received, send AlnDP/AlnDY/AlnSig/AlnCls/AlnRp NAMED_VALUE_FLOAT at 2 Hz and log M22N at up to 25 Hz. Display and logging only: zero control intervention.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("ALN_HUD", 10, M22SafetyShield, _aln_hud, 1),

    // @Param: AX_DP
    // @DisplayName: M22 probe axis pitch calibration in LiDAR FRD
    // @Description: Nose-up pitch of the probe axis relative to LiDAR/base_link +X.
    // @Units: deg
    // @Range: -5 5
    // @User: Advanced
    AP_GROUPINFO("AX_DP", 11, M22SafetyShield, _ax_dp_deg, 0.0f),

    // @Param: AX_DY
    // @DisplayName: M22 probe axis yaw calibration in LiDAR FRD
    // @Description: Clockwise (right) yaw of the probe axis relative to LiDAR/base_link +X.
    // @Units: deg
    // @Range: -5 5
    // @User: Advanced
    AP_GROUPINFO("AX_DY", 12, M22SafetyShield, _ax_dy_deg, 0.0f),

    AP_GROUPEND
};

M22SafetyShield::M22SafetyShield()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void M22SafetyShield::note_companion_chan(mavlink_channel_t chan, uint32_t now_ms)
{
    _companion_chan = chan;
    _companion_seen_ms = MAX(now_ms, 1U);
}

void M22SafetyShield::sync_ekf_reset_state(uint32_t now_ms)
{
    const auto &ahrs = AP::ahrs();
    const uint16_t ne_cnt = ahrs.get_position_NE_reset_count();
    const uint16_t d_cnt = ahrs.get_position_D_reset_count();
    if (!_ekf_reset_init) {
        _ekf_reset_init = true;
        _ekf_ne_reset_cnt = ne_cnt;
        _ekf_d_reset_cnt = d_cnt;
        _sh_ne_reset_cnt = ne_cnt;
        _sh_d_reset_cnt = d_cnt;
        return;
    }
    if (ne_cnt != _ekf_ne_reset_cnt || d_cnt != _ekf_d_reset_cnt) {
        _ekf_ne_reset_cnt = ne_cnt;
        _ekf_d_reset_cnt = d_cnt;
        _last_ekf_reset_ms = MAX(now_ms, 1U);
        _pos_ring_head = 0U;
        _pos_ring_count = 0U;
        for (uint8_t i = 0; i < POS_RING_SIZE; i++) {
            _pos_ring[i].valid = false;
        }
        // Seed post-reset anchor immediately so new observations after reset interpolate cleanly
        Vector3p pos_now_m;
        if (ahrs.get_relative_position_NED_origin(pos_now_m)) {
            push_pos_sample(now_ms, pos_now_m);
        }
        if (_has_rx) {
            _sh_ekf_invalid = true;
        }
    }
}

void M22SafetyShield::push_pos_sample(uint32_t now_ms, const Vector3p &pos_ned_m)
{
    _pos_ring[_pos_ring_head] = {
        now_ms,
        pos_ned_m,
        _ekf_ne_reset_cnt,
        _ekf_d_reset_cnt,
        true
    };
    _pos_ring_head = uint8_t((_pos_ring_head + 1U) % POS_RING_SIZE);
    if (_pos_ring_count < POS_RING_SIZE) {
        _pos_ring_count++;
    }
}

bool M22SafetyShield::lookup_pos_at_stamp(uint32_t obs_stamp_ms, uint32_t now_ms,
                                          const Vector3p &pos_now_m, Vector3p &pos_out_m) const
{
    if (_pos_ring_count == 0U || int32_t(obs_stamp_ms - now_ms) > 0) {
        return false;
    }

    PosRingSample seq[POS_RING_SIZE + 1U];
    uint8_t n = 0U;
    const uint8_t start = (_pos_ring_count == POS_RING_SIZE) ? _pos_ring_head : 0U;
    for (uint8_t i = 0; i < _pos_ring_count; i++) {
        const uint8_t idx = uint8_t((start + i) % POS_RING_SIZE);
        const PosRingSample &s = _pos_ring[idx];
        if (!s.valid || s.ne_reset_cnt != _ekf_ne_reset_cnt || s.d_reset_cnt != _ekf_d_reset_cnt) {
            continue;
        }
        seq[n++] = s;
    }
    if (n == 0U) {
        return false;
    }
    if (int32_t(now_ms - seq[n - 1U].time_ms) > 0) {
        seq[n++] = { now_ms, pos_now_m, _ekf_ne_reset_cnt, _ekf_d_reset_cnt, true };
    }

    if (int32_t(obs_stamp_ms - seq[0].time_ms) < 0 || int32_t(obs_stamp_ms - seq[n - 1U].time_ms) > 0) {
        return false;
    }
    if (n == 1U || obs_stamp_ms == seq[0].time_ms) {
        pos_out_m = seq[0].pos_ned_m;
        return true;
    }

    for (uint8_t i = 1; i < n; i++) {
        if (int32_t(seq[i].time_ms - obs_stamp_ms) >= 0) {
            const uint32_t dt_ms = seq[i].time_ms - seq[i - 1U].time_ms;
            if (dt_ms == 0U) {
                pos_out_m = seq[i].pos_ned_m;
            } else {
                const float alpha = constrain_float(float(obs_stamp_ms - seq[i - 1U].time_ms) / float(dt_ms), 0.0f, 1.0f);
                pos_out_m = seq[i - 1U].pos_ned_m + (seq[i].pos_ned_m - seq[i - 1U].pos_ned_m) * double(alpha);
            }
            return true;
        }
    }
    return false;
}

void M22SafetyShield::compute_live_freshness(uint32_t now_ms, FreshTier &tier, bool &rx_fresh) const
{
    const uint32_t timeout_ms = uint32_t(constrain_int16(_timeout_ms.get(), 200, 1500));
    const uint32_t rx_age_ms = (_has_rx && _last_rx_ms != 0U) ? (now_ms - _last_rx_ms) : 99999U;
    const uint32_t eff_age_ms = rx_age_ms + (_has_rx ? uint32_t(_sh.age_ms) : 0U);
    const bool pkt_sync_ok = _has_rx && ((_sh.flags & M22ShieldMath::FLAG_FCU_SYNC_OK) != 0U);
    const bool pkt_guard_ok = _has_rx && pkt_sync_ok && ((_sh.flags & M22ShieldMath::FLAG_GUARD_OK) != 0U) && (_sh.age_ms <= 250U);

    const auto &ahrs = AP::ahrs();
    const bool ekf_consistent = _has_rx && !_sh_ekf_invalid &&
                                (!_ekf_reset_init ||
                                 (ahrs.get_position_NE_reset_count() == _sh_ne_reset_cnt &&
                                  ahrs.get_position_D_reset_count() == _sh_d_reset_cnt));

    if (!_has_rx || !ekf_consistent || rx_age_ms > timeout_ms || !pkt_guard_ok || eff_age_ms > 250U) {
        tier = FreshTier::GUARD_LOST;
        rx_fresh = false;
    } else if (eff_age_ms <= 150U) {
        tier = FreshTier::FRESH;
        rx_fresh = true;
    } else {
        tier = FreshTier::EXTRAP;
        rx_fresh = true;
    }
}

bool M22SafetyShield::handle_shield_wire(uint8_t sysid, uint8_t compid, const uint8_t raw[64], uint32_t now_ms)
{
    sync_ekf_reset_state(now_ms);

    // Strict companion binding: require FCU sysid AND compid==191 (Final-C P0-2 / Final-D P1-01 / Final-B P1-N5)
    if (sysid != mavlink_system.sysid || compid != MAV_COMP_ID_ONBOARD_COMPUTER) {
        _rx_drop_count++;
        return false;
    }
    M22ShieldMath::UnpackedShield u{};
    if (!M22ShieldMath::unpack_shield_wire(raw, u)) {
        _rx_drop_count++;
        return false;
    }

    // Verify FCU time sync & freshness BEFORE >1000 ms silence reset or overwriting _last_seq/_last_rx_ms/ESTOP/I4!
    const bool sync_ok = (u.flags & M22ShieldMath::FLAG_FCU_SYNC_OK) != 0U;
    const int32_t obs_skew_ms = int32_t(now_ms - u.obs_stamp_ms);
    const bool valid_fresh = sync_ok &&
                             (u.obs_stamp_ms != 0U) &&
                             (obs_skew_ms >= -50) &&
                             (obs_skew_ms <= 250) &&
                             (u.age_ms <= 250U);
    const bool live_fail_closed =
        ((u.flags & M22ShieldMath::FLAG_GUARD_OK) == 0U) ||
        ((u.flags & M22ShieldMath::FLAG_ESTOP) != 0U) ||
        ((u.flags & M22ShieldMath::FLAG_IMU_2OO3_OK) == 0U);

    if (!valid_fresh) {
        if (!_has_rx && !sync_ok && u.obs_stamp_ms == 0U) {
            _sh = u;
            _sh.flags = uint16_t((u.flags & ~M22ShieldMath::FLAG_GUARD_OK & ~M22ShieldMath::FLAG_ESTOP) |
                                 M22ShieldMath::FLAG_IMU_2OO3_OK);
            return true;
        }
        // REAUDIT-4 P1-4: For an authenticated live stream (<=1000 ms since last fresh packet)
        // with strictly advancing 16-bit seq, immediately honor fail-closed / ESTOP / !I4 flags
        // even when cloud age > 250 ms or PHC sync just dropped — WITHOUT refreshing _last_rx_ms
        // and WITHOUT ever allowing >1000 ms stale replay to resurrect a fake ESTOP.
        if (_has_rx && _last_rx_ms != 0U && (now_ms - _last_rx_ms) <= 1000U &&
            _has_seq && int16_t(u.seq - _last_seq) > 0 && live_fail_closed) {
            _last_seq = u.seq;
            _sh.flags = uint16_t((_sh.flags & ~M22ShieldMath::FLAG_GUARD_OK & ~M22ShieldMath::FLAG_ESTOP) |
                                 (u.flags & M22ShieldMath::FLAG_ESTOP));
            if ((u.flags & M22ShieldMath::FLAG_IMU_2OO3_OK) == 0U) {
                _sh.flags = uint16_t(_sh.flags & ~M22ShieldMath::FLAG_IMU_2OO3_OK);
            }
            return true;
        }
        _rx_drop_count++;
        return false;
    }

    // Reset sequence/timestamp watermarks after >1000 ms stream silence (already GUARD_LOST)
    // so restarting m22-obstacle-guard or m22-companion recovers immediately without seq lockout.
    if (_has_rx && _last_rx_ms != 0U && (now_ms - _last_rx_ms) > 1000U) {
        _has_seq = false;
        _has_obs_stamp = false;
    }
    if (_has_seq) {
        const int16_t dseq = int16_t(u.seq - _last_seq);
        if (dseq <= 0) {
            _rx_drop_count++;
            return false;
        }
    }
    // REAUDIT-4 P1-4: Match RK bridge -5 ms T1 refit backward jitter tolerance (without moving watermark backward)
    const int32_t dt_obs_ms = _has_obs_stamp ? int32_t(u.obs_stamp_ms - _last_obs_stamp_ms) : 0;
    if (_has_obs_stamp && dt_obs_ms < -5) {
        _rx_drop_count++;
        return false;
    }

    if (!_has_obs_stamp || dt_obs_ms > 0) {
        _has_obs_stamp = true;
        _last_obs_stamp_ms = u.obs_stamp_ms;
    }
    _has_seq = true;
    _last_seq = u.seq;
    _sh = u;
    _has_rx = true;
    _last_rx_ms = MAX(now_ms, 1U);

    const bool obs_predates_reset = (_last_ekf_reset_ms != 0U) && (int32_t(u.obs_stamp_ms - _last_ekf_reset_ms) <= 0);
    if (obs_predates_reset) {
        _sh_ekf_invalid = true;
        _obs_pos_interpolated = false;
    } else {
        _sh_ekf_invalid = false;
        _sh_ne_reset_cnt = _ekf_ne_reset_cnt;
        _sh_d_reset_cnt = _ekf_d_reset_cnt;
        Vector3p pos_now_m;
        bool have_pos = AP::ahrs().get_relative_position_NED_origin(pos_now_m);
        if (!have_pos && copter.pos_control != nullptr) {
            pos_now_m = copter.pos_control->get_pos_estimate_NED_m();
            have_pos = true;
        }
        if (have_pos) {
            _obs_pos_interpolated = lookup_pos_at_stamp(u.obs_stamp_ms, now_ms, pos_now_m, _pos_at_obs_ned_m);
            if (!_obs_pos_interpolated) {
                _pos_at_obs_ned_m = pos_now_m;
            }
        } else {
            _obs_pos_interpolated = false;
        }
    }

    _rx_count++;
    return true;
}

bool M22SafetyShield::estop_or_i4_active(uint32_t now_ms) const
{
    // True 100% shadow mode when M22O_ENABLE==0: zero control intervention (Final-D P1-02)
    if (_enable.get() == 0) {
        return false;
    }
    if (!_has_rx || _last_rx_ms == 0U || (now_ms - _last_rx_ms) > 1000U) {
        return false;
    }
    return ((_sh.flags & M22ShieldMath::FLAG_ESTOP) != 0U) ||
           ((_sh.flags & M22ShieldMath::FLAG_IMU_2OO3_OK) == 0U);
}

bool M22SafetyShield::guard_fault_active(uint32_t now_ms) const
{
    if (!is_enabled()) {
        return false;
    }
    FreshTier live_tier = FreshTier::GUARD_LOST;
    bool rx_fresh = false;
    compute_live_freshness(now_ms, live_tier, rx_fresh);
    if (live_tier == FreshTier::GUARD_LOST || estop_or_i4_active(now_ms)) {
        return true;
    }
    if (_last_hard_intrusion && _last_hard_intrusion_ms != 0U && (now_ms - _last_hard_intrusion_ms) < 500U) {
        return true;
    }
    return false;
}

void M22SafetyShield::note_contact_live_state(bool tilt_locked, bool is_unloading, bool in_fault_hold, float f_des, float lead_m)
{
    _contact_tilt_locked = tilt_locked;
    _contact_is_unloading = is_unloading;
    _contact_in_fault_hold = in_fault_hold;
    _contact_f_des = f_des;
    _contact_lead_m = lead_m;
}

void M22SafetyShield::clear_contact_live_state()
{
    _contact_tilt_locked = false;
    _contact_is_unloading = false;
    _contact_in_fault_hold = false;
    _contact_f_des = 0.0f;
    _contact_lead_m = 0.0f;
}

bool M22SafetyShield::contact_live_loaded() const
{
    return _contact_tilt_locked || _contact_is_unloading || (_contact_f_des > 0.5f) || (_contact_lead_m > 0.01f);
}

void M22SafetyShield::note_contact_exit_loaded(uint32_t now_ms, const Vector3p &exit_pos_ned_m,
                                               const Vector3f &exit_xT_ned, bool pos_ok)
{
    _xp = {};
    _xp.start_ms = MAX(now_ms, 1U);
    _xp_eval_ms = 0U;
    _contact_exit_crit_ms = 0U;
    const float xl = exit_xT_ned.length();
    _xp_exit_pos_ok = pos_ok && !exit_pos_ned_m.is_nan() && !exit_pos_ned_m.is_inf() && isfinite(xl) && xl > 0.5f;
    _xp_exit_pos_ned_m = exit_pos_ned_m;
    _xp_exit_xT_ned = _xp_exit_pos_ok ? exit_xT_ned / xl : Vector3f();
    _xp_ne_reset_cnt = AP::ahrs().get_position_NE_reset_count();
    _xp_d_reset_cnt = AP::ahrs().get_position_D_reset_count();
}

void M22SafetyShield::clear_contact_exit_protect()
{
    _xp = {};
    _xp_eval_ms = 0U;
    _xp_exit_pos_ok = false;
    _contact_exit_crit_ms = 0U;
}

uint32_t M22SafetyShield::contact_exit_land_max_ms() const
{
    return MAX(uint32_t(constrain_int16(_exit_max_ms.get(), 500, 10000)), M22ShieldMath::EXIT_LAND_MIN_MS);
}

// T1-1 / P0-1: loaded Mode 30 exit tilt lock. See M22ShieldMath::eval_contact_exit_protect() for the release
// rules (unloaded, sensor fault, >= 0.15 m retreat along -xT(exit), explicit pilot override, landing timeout).
// M22O_EXIT_MAX_MS: while healthy F >= 0.5 N, a 1 Hz CRITICAL starts after this time; a landing path waits
// MAX(EXIT_MAX_MS, 5 s) and then forces a slow level before descending.
M22ShieldMath::ExitProtectDecision M22SafetyShield::step_contact_exit_protect(M22ShieldMath::ExitProtectInput in)
{
    using M22ShieldMath::ExitProtectDecision;
    if (_xp.start_ms == 0U) {
        return ExitProtectDecision::INACTIVE;
    }
    if (!copter.motors->armed() || copter.ap.land_complete) {
        clear_contact_exit_protect();
        return ExitProtectDecision::INACTIVE;
    }
    const uint32_t now_ms = in.now_ms;
    _xp_eval_ms = MAX(now_ms, 1U);
    in.force_n = 0.0f;
    in.force_healthy = false;
#if AP_M22_FORCE_SENSOR_ENABLED
    in.force_n = copter.force_sensor.get_force_n();
    in.force_healthy = copter.force_sensor.healthy();
#endif
    in.land_max_ms = contact_exit_land_max_ms();
    in.retreat_valid = false;
    in.retreat_m = 0.0f;
    if (_xp_exit_pos_ok && AP::ahrs().get_position_NE_reset_count() == _xp_ne_reset_cnt &&
        AP::ahrs().get_position_D_reset_count() == _xp_d_reset_cnt) {
        Vector3p pos_now_m;
        if (AP::ahrs().get_relative_position_NED_origin(pos_now_m)) {
            const Vector3f d = (pos_now_m - _xp_exit_pos_ned_m).tofloat();
            const float r = -(d * _xp_exit_xT_ned);
            if (isfinite(r)) {
                in.retreat_valid = true;
                in.retreat_m = r;
            }
        }
    }
    const ExitProtectDecision dec = M22ShieldMath::eval_contact_exit_protect(_xp, in);
    switch (dec) {
    case ExitProtectDecision::INACTIVE:
        break;
    case ExitProtectDecision::HOLD:
        if (in.force_healthy && isfinite(in.force_n) && in.force_n >= M22ShieldMath::EXIT_F_UNLOADED_N &&
            int32_t(now_ms - _xp.start_ms) >= int32_t(constrain_int16(_exit_max_ms.get(), 500, 10000)) &&
            (_contact_exit_crit_ms == 0U || int32_t(now_ms - _contact_exit_crit_ms) >= 1000)) {
            _contact_exit_crit_ms = MAX(now_ms, 1U);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "M22: probe still loaded - pull back or RTZ 2s");
        }
        break;
    case ExitProtectDecision::RELEASE_UNLOADED:
        gcs().send_text(MAV_SEVERITY_INFO, "M22: probe unloaded - tilt released");
        break;
    case ExitProtectDecision::RELEASE_SENSOR:
        gcs().send_text(MAV_SEVERITY_WARNING, "M22: force sensor lost - exit tilt hold released");
        break;
    case ExitProtectDecision::RELEASE_RETREAT:
        gcs().send_text(MAV_SEVERITY_WARNING, "M22: exit lock auto-released (retreat >15cm)");
        break;
    case ExitProtectDecision::RELEASE_PILOT:
        gcs().send_text(MAV_SEVERITY_CRITICAL, "M22: exit lock overridden by pilot");
        break;
    case ExitProtectDecision::RELEASE_LAND:
        gcs().send_text(MAV_SEVERITY_CRITICAL, "M22: LAND forcing slow level");
        break;
    }
#if HAL_LOGGING_ENABLED
    if (dec >= ExitProtectDecision::RELEASE_UNLOADED) {
        // @LoggerMessage: M22X
        // @Description: M22 loaded Mode 30 exit tilt lock release event
        // @Field: TimeUS: Time since system startup
        // @Field: Why: 2 unloaded, 3 sensor fault, 4 retreat, 5 pilot override, 6 landing forced level
        // @Field: Age: lock age at release (ms)
        // @Field: F: force reading (N)
        // @Field: Ret: retreat along -xT since exit (m)
        // @Field: Th: pitch offset (deg)
        AP::logger().Write("M22X", "TimeUS,Why,Age,F,Ret,Th", "QBIfff",
                           AP_HAL::micros64(), uint8_t(dec), uint32_t(now_ms - _xp.start_ms),
                           in.force_n, in.retreat_valid ? in.retreat_m : 0.0f, in.pitch_off_deg);
    }
#endif
    if (dec >= ExitProtectDecision::RELEASE_UNLOADED) {
        clear_contact_exit_protect();
    }
    return dec;
}

void M22SafetyShield::update_contact_exit_protect(uint32_t now_ms)
{
    if (_xp.start_ms == 0U) {
        return;
    }
    if (!copter.motors->armed() || copter.ap.land_complete) {
        clear_contact_exit_protect();
        return;
    }
    // Normally evaluated by Copter::tritilt_update() every main loop with pilot inputs. This is only a
    // fallback (TTLT_ENABLE = 0 etc.): no pilot input, no landing field.
    if (_xp_eval_ms != 0U && int32_t(now_ms - _xp_eval_ms) < 100) {
        return;
    }
    M22ShieldMath::ExitProtectInput in {};
    in.now_ms = now_ms;
    step_contact_exit_protect(in);
}

bool M22SafetyShield::accept_probe_target(uint8_t sysid, uint8_t compid,
                                          const M22ShieldMath::UnpackedProbeTarget &u,
                                          uint32_t now_ms, bool require_shield_pair)
{
    if (sysid != mavlink_system.sysid || compid != MAV_COMP_ID_ONBOARD_COMPUTER) {
        _pt_drop_count++;
        return false;
    }
    if (require_shield_pair) {
        FreshTier tier = FreshTier::GUARD_LOST;
        bool rx_fresh = false;
        compute_live_freshness(now_ms, tier, rx_fresh);
        if (!_has_seq || !_has_rx || !rx_fresh || u.shield_seq != _last_seq || u.obs_stamp_ms != _sh.obs_stamp_ms ||
            (_pt_paired_seq_valid && u.shield_seq == _pt_paired_seq)) {
            _pt_drop_count++;
            return false;
        }
    }
    // Own 16-bit sequence must advance (watermark reset after > 1000 ms silence)
    if (_pt_has_rx && _pt_rx_ms != 0U && (now_ms - _pt_rx_ms) > 1000U) {
        _pt_has_seq = false;
    }
    if (_pt_has_seq && int16_t(u.seq - _pt_last_seq) <= 0) {
        _pt_drop_count++;
        return false;
    }
    _pt_has_seq = true;
    _pt_last_seq = u.seq;
    _pt_current_paired = require_shield_pair;
    if (require_shield_pair) {
        _pt_paired_seq_valid = true;
        _pt_paired_seq = u.shield_seq;
    }
    _pt = u;
    _pt_has_rx = true;
    _pt_rx_ms = MAX(now_ms, 1U);
    _pt_new_for_log = true;

    // Closed-form alignment increment at the CURRENT body 312 pitch (the normal is measured in body FRD)
    _pt_delta = {};
    if (_pt.normal_ok) {
        const Vector3f e312 = AP::ahrs().get_rotation_body_to_ned().to_euler312();
        const float ax_dp = radians(constrain_float(_ax_dp_deg.get(), -5.0f, 5.0f));
        const float ax_dy = radians(constrain_float(_ax_dy_deg.get(), -5.0f, 5.0f));
        _pt_delta = M22ShieldMath::compute_probe_align_delta(_pt.n_frd, e312.y, ax_dp, ax_dy, _pt.cls, _pt.cyl_allow_yaw);
    }
    _pt_rx_count++;
    return true;
}

bool M22SafetyShield::handle_probe_target_wire(uint8_t sysid, uint8_t compid, const uint8_t raw[64], uint32_t now_ms)
{
    M22ShieldMath::UnpackedProbeTarget u {};
    if (!M22ShieldMath::unpack_probe_target_wire(raw, u)) {   // magic 0xA5, ver 1, class range
        _pt_drop_count++;
        return false;
    }
    return accept_probe_target(sysid, compid, u, now_ms, true);
}

bool M22SafetyShield::handle_m22_surface_target(uint8_t sysid, uint8_t compid,
                                                const mavlink_m22_surface_target_t &pkt, uint32_t now_ms)
{
    if (pkt.surface_class > uint8_t(M22_SURFACE_CLASS_CLUTTER)) {
        _pt_drop_count++;
        return false;
    }
    M22ShieldMath::UnpackedProbeTarget u {};
    u.obs_stamp_ms = pkt.obs_stamp_ms;
    u.seq = pkt.seq;
    u.shield_seq = pkt.shield_seq;
    u.cls = pkt.surface_class;
    u.flags = uint16_t(pkt.flags & 0x000FU);
    const Vector3f nf(pkt.n_frd[0], pkt.n_frd[1], pkt.n_frd[2]);
    const float nfl = nf.length();
    if (!nf.is_nan() && !nf.is_inf() && nfl > 0.5f) {
        u.n_frd = nf / nfl;
        u.normal_ok = true;
    }
    const Vector3f nn(pkt.n_ned[0], pkt.n_ned[1], pkt.n_ned[2]);
    const float nnl = nn.length();
    if ((pkt.flags & M22_SURFACE_FLAG_NED_VALID) != 0U && !nn.is_nan() && !nn.is_inf() && nnl > 0.5f) {
        u.n_ned = nn / nnl;
        u.ned_ok = true;
    }
    u.cyl_axis_claimed = (pkt.flags & M22_SURFACE_FLAG_AXIS_VALID) != 0U;
    const Vector3f cax(pkt.cyl_axis_ned[0], pkt.cyl_axis_ned[1], pkt.cyl_axis_ned[2]);
    const float caxl = cax.length();
    if (u.cyl_axis_claimed && !cax.is_nan() && !cax.is_inf() && caxl > 0.5f) {
        u.cyl_axis_ned = cax / caxl;
        u.cyl_axis_ok = true;
    }
    u.d_plane_m = isfinite(pkt.d_plane_m) ? pkt.d_plane_m : NAN;
    u.d_core_m  = isfinite(pkt.d_core_m)  ? pkt.d_core_m  : NAN;
    u.r_patch_m = isfinite(pkt.r_patch_m) ? pkt.r_patch_m : NAN;
    u.sigma_rad = isfinite(pkt.sigma_deg) ? radians(pkt.sigma_deg) : NAN;
    u.rms_m     = pkt.rmse_mm * 0.001f;
    u.inliers   = pkt.pts_used;
    u.conf      = pkt.inlier_pct;
    u.curv_valid = (pkt.flags & M22_SURFACE_FLAG_CURV_VALID) != 0U && isfinite(pkt.k1_inv_m) && isfinite(pkt.k2_inv_m);
    if (u.curv_valid) {
        u.k1_inv_m = pkt.k1_inv_m;
        u.k2_inv_m = pkt.k2_inv_m;
    }
    u.cyl_off_valid = (pkt.flags & M22_SURFACE_FLAG_CYL_OFF_VALID) != 0U && isfinite(pkt.cyl_off_y_m) && isfinite(pkt.cyl_off_z_m);
    if (u.cyl_off_valid) {
        u.cyl_off_y_m = pkt.cyl_off_y_m;
        u.cyl_off_z_m = pkt.cyl_off_z_m;
    }
    u.cyl_allow_yaw = (pkt.flags & M22_SURFACE_FLAG_CYL_ALLOW_YAW) != 0U;
    const bool pair_shield = (pkt.shield_seq != 0U) || is_enabled();
    if (!pair_shield) {
        const bool claims_valid = (pkt.flags & M22_SURFACE_FLAG_VALID) != 0U;
        if (claims_valid && pkt.obs_stamp_ms == 0U) {
            // Unpaired target asserting VALID must carry a synchronized non-zero obs_stamp_ms (R2-W1 #08, R2-W3 P2)
            _pt_drop_count++;
            return false;
        }
        if (pkt.obs_stamp_ms != 0U) {
            const int32_t obs_age_ms = int32_t(now_ms - pkt.obs_stamp_ms);
            if (obs_age_ms > 250 || obs_age_ms < -100) {
                _pt_drop_count++;
                return false;
            }
            if (_pt_has_rx && _pt_rx_ms != 0U && (now_ms - _pt_rx_ms) > 1000U) {
                _pt_unpaired_obs_ok = false;
            }
            if (claims_valid && _pt_unpaired_obs_ok && int32_t(pkt.obs_stamp_ms - _pt_unpaired_obs_ms) <= 0) {
                // Replayed non-advancing obs_stamp_ms cannot keep VALID/STABLE alive indefinitely
                u.flags = uint16_t(u.flags & ~(M22ShieldMath::PT_FLAG_VALID | M22ShieldMath::PT_FLAG_STABLE));
            }
        }
    }
    const bool accepted = accept_probe_target(sysid, compid, u, now_ms, pair_shield);
    if (accepted && !pair_shield && pkt.obs_stamp_ms != 0U) {
        // Monotonic watermark: an older out-of-order timestamp must NEVER rewind _pt_unpaired_obs_ms (R3-W1 3.5)
        if (!_pt_unpaired_obs_ok || int32_t(pkt.obs_stamp_ms - _pt_unpaired_obs_ms) > 0) {
            _pt_unpaired_obs_ok = true;
            _pt_unpaired_obs_ms = pkt.obs_stamp_ms;
        }
    }
    return accepted;
}

void M22SafetyShield::get_probe_target_for_align(uint32_t now_ms, ProbeTargetAlignView &out) const
{
    out = {};
    // Unsigned short window prevents 24.86-day signed wraparound resurrection (R2-W3 P2)
    bool pt_fresh = _pt_has_rx && _pt_rx_ms != 0U && (now_ms - _pt_rx_ms) <= 250U;
    if (pt_fresh && !_pt_current_paired && _pt.obs_stamp_ms != 0U) {
        const int32_t obs_age_now = int32_t(now_ms - _pt.obs_stamp_ms);
        if (obs_age_now > 350 || obs_age_now < -100) {
            pt_fresh = false;
        }
    }
    out.fresh = pt_fresh;
    if (!pt_fresh) {
        return;
    }
    out.seq = _pt.seq;
    out.cls = _pt.cls;
    out.d_plane_m = _pt.d_plane_m;
    out.d_core_m = _pt.d_core_m;
    out.r_patch_m = _pt.r_patch_m;
    out.sigma_deg = degrees(_pt.sigma_rad);
    out.stable = (_pt.flags & M22ShieldMath::PT_FLAG_STABLE) != 0U;
    const bool cls_allowed = (_pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::PLANE_LARGE) ||
                              _pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::PLANE_SMALL) ||
                              _pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::CYLINDER));
    // Guard against foreground core protrusion sticking >15 cm in front of the background plane (R2-W1 #03)
    const bool core_ok = !isfinite(_pt.d_core_m) ||
                         (_pt.d_core_m >= -0.05f && (_pt.d_plane_m - _pt.d_core_m) <= 0.15f);
    const bool dist_ok = isfinite(_pt.d_plane_m) && _pt.d_plane_m >= -0.05f && _pt.d_plane_m < 10.0f && core_ok;
    out.valid = cls_allowed && dist_ok && ((_pt.flags & M22ShieldMath::PT_FLAG_VALID) != 0U) &&
                _pt_delta.valid && _pt_delta.within_35deg;
    out.dth_rad = _pt_delta.dth_rad;
    out.dpsi_rad = _pt_delta.dpsi_rad;
    out.beta_rad = _pt_delta.beta_rad;
    out.phi_rad = _pt_delta.phi_rad;
    out.theta_star_rad = _pt_delta.theta_star_rad;
    out.n_frd_ok = _pt.normal_ok;
    out.n_frd = _pt.n_frd;
    out.n_ned_ok = _pt.ned_ok;
    out.n_ned = _pt.n_ned;
    out.curv_valid = _pt.curv_valid;
    out.k1_inv_m = _pt.k1_inv_m;
    out.k2_inv_m = _pt.k2_inv_m;
    out.cyl_off_valid = _pt.cyl_off_valid;
    out.cyl_off_y_m = _pt.cyl_off_y_m;
    out.cyl_off_z_m = _pt.cyl_off_z_m;
    out.cyl_allow_yaw = _pt.cyl_allow_yaw;
    out.cyl_axis_claimed = _pt.cyl_axis_claimed;
    out.cyl_axis_ok = _pt.cyl_axis_ok;
    out.cyl_axis_ned = _pt.cyl_axis_ned;
}

// 50 Hz: contact-entry normal freeze (Def), 2 Hz HUD, M22N log.
void M22SafetyShield::update_probe_target_50hz(uint32_t now_ms)
{
    const bool pt_fresh = _pt_has_rx && _pt_rx_ms != 0U && (now_ms - _pt_rx_ms) <= 250U;
    // REV-2 P1-1: only a target the companion marked PT_FLAG_VALID (PLANE / CYLINDER meeting all thresholds)
    // with a valid closed-form increment may drive the alignment HUD or the contact-entry normal freeze.
    // EDGE / CLUTTER / NONE frames still carry a (possibly non-zero) normal, but it is not trustworthy.
    const bool pt_cls_ok = (_pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::PLANE_LARGE) ||
                            _pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::PLANE_SMALL) ||
                            _pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::CYLINDER));
    const bool pt_target_valid = pt_fresh && pt_cls_ok && ((_pt.flags & M22ShieldMath::PT_FLAG_VALID) != 0U) && _pt_delta.valid;
    Vector3f n_ned_live;
    bool n_live_ok = false;
    if (pt_target_valid && _pt.normal_ok) {
        if (_pt.ned_ok) {
            n_ned_live = _pt.n_ned;
        } else {
            n_ned_live = AP::ahrs().get_rotation_body_to_ned() * _pt.n_frd;
        }
        n_live_ok = !n_ned_live.is_nan() && n_ned_live.length() > 0.5f;
    }

    bool in_contact = false;
#if MODE_TILTCONTACT_ENABLED
    in_contact = (copter.flightmode == &copter.mode_tiltcontact) && copter.mode_tiltcontact.contact_active();
#endif
    if (in_contact && !_pt_contact_prev) {
        // Latch the entry normal at the first loaded tick (from the latest fresh pre-contact frame)
        _pt_frozen_valid = n_live_ok;
        if (n_live_ok) {
            _pt_frozen_n_ned = n_ned_live.normalized();
        }
    } else if (!in_contact) {
        _pt_frozen_valid = false;
    }
    _pt_contact_prev = in_contact;
    _pt_def_deg = 0.0f;
    if (in_contact && _pt_frozen_valid && n_live_ok) {
        _pt_def_deg = degrees(acosf(constrain_float(n_ned_live.normalized() * _pt_frozen_n_ned, -1.0f, 1.0f)));
    }

    if (_aln_hud.get() == 0) {
        _pt_hud_live = false;
        _pt_new_for_log = false;
        return;
    }

    if (pt_fresh) {
        if (now_ms - _pt_hud_ms >= 500U) {
            _pt_hud_ms = now_ms;
            _pt_hud_live = true;
            // Never publish 0.0 for an invalid target (a pilot would read it as "aligned"): AlnDP / AlnDY are
            // sent only for a valid target; AlnCls / AlnRp / AlnSig always show what the companion sees.
            if (pt_target_valid) {
                gcs().send_named_float("AlnDP", degrees(_pt_delta.dth_rad));
                gcs().send_named_float("AlnDY", degrees(_pt_delta.dpsi_rad));
                if (n_live_ok) {
                    const float surf_pitch_deg = degrees(atan2f(-n_ned_live.z, norm(n_ned_live.x, n_ned_live.y)));
                    gcs().send_named_float("AlnAng", surf_pitch_deg);
                }
                if (_pt.curv_valid) {
                    gcs().send_named_float("AlnK1", _pt.k1_inv_m);
                    gcs().send_named_float("AlnK2", _pt.k2_inv_m);
                }
                if (_pt.cyl_off_valid) {
                    gcs().send_named_float("AlnLat", norm(_pt.cyl_off_y_m, _pt.cyl_off_z_m));
                }
            }
            if (isfinite(_pt.d_plane_m) && fabsf(_pt.d_plane_m) < 20.0f) {
                gcs().send_named_float("AlnDpl", _pt.d_plane_m);
            }
            gcs().send_named_float("AlnSig", degrees(_pt.sigma_rad));
            gcs().send_named_float("AlnCls", float(_pt.cls));
            gcs().send_named_float("AlnRp", _pt.r_patch_m);
        }
    } else if (_pt_hud_live) {
        // Stream went stale: publish an explicit "no target" marker once so the HUD never freezes on old data
        _pt_hud_live = false;
        gcs().send_named_float("AlnCls", -1.0f);
    }

#if HAL_LOGGING_ENABLED
    if (_pt_new_for_log && (now_ms - _pt_log_ms >= 38U)) {
        _pt_new_for_log = false;
        _pt_log_ms = now_ms;
        const uint8_t ok_bits = (_pt_delta.valid ? 1U : 0U) |
                                (_pt.normal_ok ? 2U : 0U) |
                                (_pt_frozen_valid ? 4U : 0U) |
                                (in_contact ? 8U : 0U) |
                                (_pt_delta.within_35deg ? 16U : 0U) |
                                (pt_target_valid ? 32U : 0U);
        // @LoggerMessage: M22N
        // @Description: M22 probe target surface normal and alignment increment (DATA64 type 223, phase A display only)
        // @Field: TimeUS: Time since system startup
        // @Field: Cl: Target class (0 none,1 plane large,2 plane small,3 edge,4 cylinder,5 clutter)
        // @Field: Fl: PT_FLAG_* bitmask
        // @Field: Dt: FCU closed-form pitch increment theta*-theta (deg, nose up +)
        // @Field: Dp: FCU closed-form yaw increment after 75-85 deg fade (deg, CW +, 0 for cylinder)
        // @Field: Bet: Side misalignment asin(n.y_probe) (deg)
        // @Field: Sig: RK filtered normal uncertainty (deg)
        // @Field: Rp: Patch clearance radius around aim point (m)
        // @Field: Rms: Planar fit RMS (m)
        // @Field: N: Planar inlier count
        // @Field: Dpl: Probe tip to plane axial distance (m)
        // @Field: Def: Board deflection: angle between contact-entry frozen normal and live normal (deg)
        // @Field: RDt: RK-computed pitch increment (deg)
        // @Field: RDp: RK-computed yaw increment (deg)
        // @Field: Cf: RK confidence (0..100)
        // @Field: Ok: bit0 delta valid (< 60 deg display cone), bit1 normal ok, bit2 entry normal frozen, bit3 in contact, bit4 within 35 deg control cone, bit5 PT_FLAG_VALID and delta valid (HUD shown)
        // Labels kept short (57 chars, limit 64) so fields can still be appended safely.
        AP::logger().WriteStreaming("M22N", "TimeUS,Cl,Fl,Dt,Dp,Bet,Sig,Rp,Rms,N,Dpl,Def,RDt,RDp,Cf,Ok",
                                    "QBHffffffHffffBB",
                                    AP_HAL::micros64(), _pt.cls, _pt.flags,
                                    degrees(_pt_delta.dth_rad), degrees(_pt_delta.dpsi_rad), degrees(_pt_delta.beta_rad),
                                    degrees(_pt.sigma_rad), _pt.r_patch_m, _pt.rms_m, _pt.inliers, _pt.d_plane_m,
                                    _pt_def_deg, degrees(_pt.rk_dth_rad), degrees(_pt.rk_dpsi_rad), _pt.conf, ok_bits);
    }
#endif
}

void M22SafetyShield::send_m22_contact_status_5hz(uint32_t now_ms)
{
    if (_contact_status_ms != 0U && (now_ms - _contact_status_ms) < 200U) {
        return;
    }
    _contact_status_ms = MAX(now_ms, 1U);

    mavlink_m22_contact_status_t cs {};
    cs.time_boot_ms = now_ms;
    cs.contact_state = M22_CONTACT_STATE_INACTIVE;
    cs.contact_substate = M22_CONTACT_SUBSTATE_INACTIVE;
    cs.force_meas_n = NAN;
    cs.force_des_n = NAN;
    cs.pitch_off_deg = copter._tritilt.pitch_off_deg;
    cs.pitch_tgt_deg = NAN;
    cs.align_dth_deg = NAN;
    cs.align_dpsi_deg = NAN;
    cs.align_sigma_deg = NAN;
    cs.surface_angle_deg = NAN;
    cs.horiz_angle_deg = NAN;
    cs.k1_inv_m = NAN;
    cs.k2_inv_m = NAN;
    cs.d_plane_m = NAN;
    cs.r_patch_m = NAN;
    cs.pipe_lat_err_m = NAN;

#if AP_M22_FORCE_SENSOR_ENABLED
    if (copter.force_sensor.healthy() && copter.force_sensor.weight_fresh(200U)) {
        cs.force_meas_n = copter.force_sensor.get_force_n();
    }
#endif
#if MODE_TILTCONTACT_ENABLED
    if (copter.flightmode == &copter.mode_tiltcontact) {
        cs.contact_state = copter.mode_tiltcontact.contact_state_u8();
        cs.contact_substate = copter.mode_tiltcontact.contact_substate_u8();
        cs.force_des_n = copter.mode_tiltcontact.contact_force_des_n();
        cs.pitch_tgt_deg = copter.mode_tiltcontact.contact_pitch_tgt_deg();
    }
#endif
    if (!isfinite(cs.pitch_tgt_deg)) {
        if (copter._tritilt.state == TriTiltState::State::GOTO_TARGET) {
            cs.pitch_tgt_deg = copter._tritilt.cmd_value;
        } else {
            cs.pitch_tgt_deg = copter._tritilt.pitch_off_deg;
        }
    }

    const bool pt_fresh = _pt_has_rx && _pt_rx_ms != 0U && (now_ms - _pt_rx_ms) <= 250U;
    if (pt_fresh) {
        cs.surface_class = _pt.cls;
        const bool cls_allowed = (_pt.cls == M22_SURFACE_CLASS_PLANE_LARGE ||
                                  _pt.cls == M22_SURFACE_CLASS_PLANE_SMALL ||
                                  _pt.cls == M22_SURFACE_CLASS_CYLINDER);
        const bool pt_target_valid = cls_allowed && ((_pt.flags & M22ShieldMath::PT_FLAG_VALID) != 0U) && _pt_delta.valid;
        uint16_t sflags = uint16_t(_pt.flags & 0x000FU) | M22_SURFACE_FLAG_FRESH;
        if (!pt_target_valid) {
            sflags = uint16_t(sflags & ~M22_SURFACE_FLAG_VALID);
        }
        if (_pt.curv_valid)    sflags |= M22_SURFACE_FLAG_CURV_VALID;
        if (_pt.cyl_off_valid) sflags |= M22_SURFACE_FLAG_CYL_OFF_VALID;
        if (_pt.cyl_allow_yaw) sflags |= M22_SURFACE_FLAG_CYL_ALLOW_YAW;
        if (_pt.ned_ok)        sflags |= M22_SURFACE_FLAG_NED_VALID;
        if (_pt.cyl_axis_ok)   sflags |= M22_SURFACE_FLAG_AXIS_VALID;
        cs.surface_flags = sflags;
        if (isfinite(_pt.sigma_rad)) {
            cs.align_sigma_deg = degrees(_pt.sigma_rad);
        }
        if (isfinite(_pt.r_patch_m)) {
            cs.r_patch_m = _pt.r_patch_m;
        }
        if (isfinite(_pt.d_plane_m) && fabsf(_pt.d_plane_m) < 20.0f) {
            cs.d_plane_m = _pt.d_plane_m;
        }
        if (pt_target_valid) {
            cs.align_dth_deg = degrees(_pt_delta.dth_rad);
            cs.align_dpsi_deg = degrees(_pt_delta.dpsi_rad);
            Vector3f n_ned_live;
            if (_pt.ned_ok) {
                n_ned_live = _pt.n_ned;
            } else if (_pt.normal_ok) {
                n_ned_live = AP::ahrs().get_rotation_body_to_ned() * _pt.n_frd;
            }
            if (!n_ned_live.is_nan() && n_ned_live.length() > 0.5f) {
                const float surf_elev_deg = degrees(atan2f(-n_ned_live.z, norm(n_ned_live.x, n_ned_live.y)));
                cs.surface_angle_deg = surf_elev_deg;
                cs.horiz_angle_deg = constrain_float(90.0f - fabsf(surf_elev_deg), 0.0f, 90.0f);
            }
            if (_pt.curv_valid) {
                cs.k1_inv_m = _pt.k1_inv_m;
                cs.k2_inv_m = _pt.k2_inv_m;
            }
            if (_pt.cyl_off_valid) {
                cs.pipe_lat_err_m = norm(_pt.cyl_off_y_m, _pt.cyl_off_z_m);
            }
        }
    } else {
        cs.surface_class = M22_SURFACE_CLASS_NONE;
        cs.surface_flags = 0U;
    }

    gcs().send_to_active_channels(MAVLINK_MSG_ID_M22_CONTACT_STATUS, (const char *)&cs);
}

void M22SafetyShield::update_50hz()
{
    const uint32_t now_ms = AP_HAL::millis();
    sync_ekf_reset_state(now_ms);
    update_contact_exit_protect(now_ms);
    update_probe_target_50hz(now_ms);
    send_m22_contact_status_5hz(now_ms);

    Vector3p pos_now_m;
    if (AP::ahrs().get_relative_position_NED_origin(pos_now_m)) {
        push_pos_sample(now_ms, pos_now_m);
    } else if (copter.pos_control != nullptr) {
        push_pos_sample(now_ms, copter.pos_control->get_pos_estimate_NED_m());
    }

    const bool r_mid = (copter.channel_roll == nullptr) || fabsf(copter.channel_roll->norm_input_dz()) < 0.10f;
    const bool p_mid = (copter.channel_pitch == nullptr) || fabsf(copter.channel_pitch->norm_input_dz()) < 0.10f;
    const bool y_mid = (copter.channel_yaw == nullptr) || fabsf(copter.channel_yaw->norm_input_dz()) < 0.10f;
    const bool t_mid = (copter.channel_throttle == nullptr) || fabsf(float(copter.channel_throttle->get_control_in()) - 500.0f) <= 100.0f;
    if (r_mid && p_mid && y_mid && t_mid) {
        if (_sticks_centered_since_ms == 0U) {
            _sticks_centered_since_ms = MAX(now_ms, 1U);
        }
    } else {
        _sticks_centered_since_ms = 0U;
    }

    const int8_t whz = constrain_int16(_witness_hz.get(), 0, 50);
    if (whz > 0 && _companion_seen_ms != 0U && (now_ms - _companion_seen_ms) < 10000U) {
        // Use 2 ms jitter-margin gate (18 ms at 50 Hz) to eliminate scheduler aliasing (~32 Hz -> ~50 Hz)
        const uint32_t nom_ms = uint32_t(1000U / uint32_t(whz));
        const uint32_t period_ms = (whz >= 50 || nom_ms <= 2U) ? 18U : MAX(18U, nom_ms - 2U);
        if (now_ms - _witness_last_ms >= period_ms) {
            GCS_MAVLINK *link = gcs().chan(uint8_t(_companion_chan));
            if (link != nullptr && link->is_active() && HAVE_PAYLOAD_SPACE(_companion_chan, DATA64)) {
                Vector3f g_frd, a_frd;
                uint64_t sample_us = 0ULL;
                uint8_t imu_id = 0U;
                if (AP::ins().get_physical_imu_witness(g_frd, a_frd, sample_us, imu_id)) {
                    M22ShieldMath::PhysImuWitnessWire w{};
                    w.sample_us = sample_us;
                    w.gx_frd = g_frd.x;
                    w.gy_frd = g_frd.y;
                    w.gz_frd = g_frd.z;
                    w.ax_frd = a_frd.x;
                    w.ay_frd = a_frd.y;
                    w.az_frd = a_frd.z;
                    w.imu_id = imu_id;
                    w.flags = 0x01U;
#if AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED
                    if (copter.tritilt_body_frame_active()) {
                        w.flags |= 0x02U;
                    }
#endif
                    // Set bit15 (0x8000) so trailing byte 35 is always non-zero and MAVLink2 never zero-truncates (Final-B P1-N1)
                    _witness_seq = uint16_t((_witness_seq + 1U) & 0x7FFFU);
                    w.seq = uint16_t(0x8000U | _witness_seq);
                    uint8_t payload64[64]{};
                    memcpy(payload64, &w, sizeof(w));
                    mavlink_msg_data64_send(_companion_chan, M22ShieldMath::DATA64_TYPE_PHYS_WITNESS,
                                            sizeof(w), payload64);
                    _witness_last_ms = now_ms;
                }
            }
        }
    }

    if (now_ms - _last_stat_ms >= 1000U) {
        _last_stat_ms = now_ms;
        uint32_t mask = 0U;
        if (_enable.get() != 0) mask |= (1U << 0);
        if (_pilot_enable) mask |= (1U << 1);
        FreshTier live_tier = FreshTier::GUARD_LOST;
        bool rx_fresh = false;
        compute_live_freshness(now_ms, live_tier, rx_fresh);
        if (live_tier == FreshTier::FRESH) mask |= (1U << 2);
        if (live_tier == FreshTier::EXTRAP) mask |= (1U << 3);
        if (live_tier == FreshTier::GUARD_LOST) mask |= (1U << 4);
        if (_last_clamped) mask |= (1U << 5);
        if (rx_fresh && (_sh.flags & M22ShieldMath::FLAG_PROBE_PLANE_VALID) != 0U) mask |= (1U << 6);
        if (rx_fresh && (_sh.flags & M22ShieldMath::FLAG_PROBE_NON_PLANAR) != 0U) mask |= (1U << 7);
        if (estop_or_i4_active(now_ms)) mask |= (1U << 8);
        if (_companion_seen_ms != 0U && (now_ms - _companion_seen_ms) < 10000U) mask |= (1U << 9);
        gcs().send_named_float("ObsGrdSt", float(mask));
    }

#if HAL_LOGGING_ENABLED
    // REAUDIT-4 P1-2: Log M22O at 25 Hz directly from update_50hz() so shadow mode (M22O_ENABLE=0)
    // and disarmed bench tests (with LOG_DISARMED=1) always capture live shield telemetry with 0 control effect.
    if ((_has_rx || is_enabled()) && (now_ms - _last_log_ms >= 40U)) {
        _last_log_ms = now_ms;
        FreshTier log_tier = FreshTier::OFF;
        bool log_rx_fresh = false;
        compute_live_freshness(now_ms, log_tier, log_rx_fresh);
        const bool log_guard_lost = (log_tier == FreshTier::GUARD_LOST);
        const bool log_estop = estop_or_i4_active(now_ms);
        const bool log_hard = is_enabled() && _last_hard_intrusion &&
                              _last_hard_intrusion_ms != 0U && (now_ms - _last_hard_intrusion_ms) < 250U;
        const uint8_t st_val = is_enabled() ? uint8_t(log_tier) : uint8_t(FreshTier::OFF);
        const float d0 = (_has_rx && _sh.num_planes > 0) ? _sh.planes[0].d_margin_m : 30.0f;
        const float dprb = _has_rx ? _sh.d_probe_safe_m : 30.0f;
        const float phi = _has_rx ? _sh.probe_phi_deg : 90.0f;
        const float ycw = _has_rx ? degrees(_sh.yaw_cw_lim_rads) : 45.0f;
        const float yccw = _has_rx ? degrees(_sh.yaw_ccw_lim_rads) : -45.0f;
        const uint8_t clmp_bits = ((is_enabled() && _last_clamped) ? 1U : 0U) |
                                  (log_hard ? 2U : 0U) |
                                  (log_guard_lost ? 4U : 0U) |
                                  (log_estop ? 8U : 0U);
        // @LoggerMessage: M22O
        // @Description: M22 3D obstacle safety shield status and limits (logs in shadow & active modes)
        // @Field: TimeUS: Time since system startup
        // @Field: St: Shield freshness tier (0=Off/Shadow,1=Fresh,2=Extrap,3=GuardLost)
        // @Field: Flg: Shield wire flags bitmask
        // @Field: NPl: Number of active half-space obstacle planes
        // @Field: D0: Closest half-space margin from airframe envelope (m)
        // @Field: DPrb: Safe probe tip distance (m)
        // @Field: Phi: Probe target incidence angle (deg)
        // @Field: YCw: Clockwise yaw rate limit (deg/s)
        // @Field: YCcw: Counter-clockwise yaw rate limit (deg/s)
        // @Field: Clmp: bit0=clamped, bit1=hard_intrusion, bit2=guard_lost, bit3=estop_or_i4
        AP::logger().WriteStreaming("M22O", "TimeUS,St,Flg,NPl,D0,DPrb,Phi,YCw,YCcw,Clmp", "QBHBfffffB",
                                    AP_HAL::micros64(), st_val, _has_rx ? _sh.flags : uint16_t(0),
                                    _has_rx ? _sh.num_planes : uint8_t(0),
                                    d0, dprb, phi, ycw, yccw, clmp_bits);
    }
#endif
}

M22SafetyShield::ShieldAction M22SafetyShield::apply_shield(const Matrix3f &R_ned_from_tfru,
                                                            const Vector3f &xT_ned,
                                                            const Vector3p &pos_act_m,
                                                            Vector3p &pos_ned_m,
                                                            Vector3f &vel_t_ms,
                                                            Vector3f &accel_t_mss,
                                                            bool in_approach,
                                                            bool in_contact,
                                                            bool is_unloading,
                                                            float fwd_vx_cap,
                                                            bool hmin_active,
                                                            float hmin_v_down_max)
{
    ShieldAction act{};
    const uint32_t now_ms = AP_HAL::millis();
    sync_ekf_reset_state(now_ms);

    act.enabled = is_enabled();
    act.rear_clear = true;
    act.min_clear_m = 30.0f;
    act.estop_or_i4 = estop_or_i4_active(now_ms);

    _last_ev_valid = false;
    _last_ev_guard_lost = false;
    _last_ev_in_contact = in_contact;
    _last_ev_is_unloading = is_unloading;
    _last_ev_xT_ned = xT_ned;

    if (!act.enabled) {
        _last_tier = FreshTier::OFF;
        _last_clamped = false;
        _last_hard_intrusion = false;
        _last_hard_intrusion_ms = 0U;
        _last_min_clear_m = 30.0f;
        return act;
    }

    FreshTier live_tier = FreshTier::GUARD_LOST;
    bool rx_fresh = false;
    compute_live_freshness(now_ms, live_tier, rx_fresh);
    act.tier = live_tier;
    act.guard_lost = (live_tier == FreshTier::GUARD_LOST);
    _last_tier = live_tier;

    const Matrix3f Rt = R_ned_from_tfru.transposed();
    Vector3f v_ned = R_ned_from_tfru * vel_t_ms;
    Vector3f a_ned = R_ned_from_tfru * accel_t_mss;

    if (act.guard_lost) {
        // Jointly enforce v*xT <= 0 AND HMIN (v.z <= hmin_v_down_max) in GUARD_LOST before speed norm cap (R4-W1 3.3)
        if ((v_ned * xT_ned > 0.0f) || (hmin_active && v_ned.z > hmin_v_down_max)) {
            for (uint8_t iter = 0; iter < 12; iter++) {
                const float vx = v_ned * xT_ned;
                if (vx > 0.0f) {
                    v_ned -= xT_ned * vx;
                }
                if (hmin_active && v_ned.z > hmin_v_down_max) {
                    v_ned.z = hmin_v_down_max;
                }
            }
            if (!hmin_active || hmin_v_down_max >= 0.0f) {
                float shrink = 1.0f;
                if (v_ned * xT_ned > 1.0e-5f) {
                    shrink = 0.0f;
                }
                if (hmin_active && v_ned.z > hmin_v_down_max + 1.0e-5f && v_ned.z > 1.0e-6f) {
                    shrink = MIN(shrink, MAX(0.0f, hmin_v_down_max) / v_ned.z);
                }
                if (shrink < 1.0f) {
                    v_ned *= constrain_float(shrink, 0.0f, 1.0f);
                }
            }
            const float ax = a_ned * xT_ned;
            if (ax > 0.0f) {
                a_ned -= xT_ned * ax;
            }
            if (hmin_active && hmin_v_down_max <= 0.0f && a_ned.z > 0.0f) {
                a_ned.z = 0.0f;
            }
            act.clamped = true;
        }
        const float spd = v_ned.length();
        if (spd > 0.15f) {
            v_ned *= (0.15f / spd);
            act.clamped = true;
        }
        vel_t_ms = Rt * v_ned;
        accel_t_mss = Rt * a_ned;
        _last_clamped = act.clamped;
        _last_min_clear_m = 0.0f;
        _last_ev_guard_lost = true;
        _last_ev_valid = true;
    } else {
        M22ShieldMath::PlaneLimitCfg pcfg{};
        pcfg.safe_lat_m = constrain_float(_safe_lat_m.get(), 0.20f, 1.50f);
        pcfg.hard_stop_m = constrain_float(_hard_stop_m.get(), 0.15f, pcfg.safe_lat_m);
        pcfg.brk_accel_mss = constrain_float(_brk_accel_mss.get(), 0.5f, 4.0f);
        pcfg.app_phi_max_deg = constrain_float(_app_phi_max_deg.get(), 5.0f, 35.0f);
        pcfg.d_min_ceil_m = constrain_float(_d_min_ceil_m.get(), 0.18f, 0.45f);
        pcfg.kp_brk = 2.0f;

        M22ShieldMath::UnpackedShield sh_eval = _sh;
        if (!_obs_pos_interpolated && sh_eval.age_ms > 0U) {
            const float age_s = float(sh_eval.age_ms) * 1.0e-3f;
            Vector3f v_est_ned;
            if (!AP::ahrs().get_velocity_NED(v_est_ned) && copter.pos_control != nullptr) {
                v_est_ned = copter.pos_control->get_vel_estimate_NED_ms();
            }
            for (uint8_t k = 0; k < sh_eval.num_planes && k < 4U; k++) {
                if (!sh_eval.planes[k].valid) {
                    continue;
                }
                const float vc_est = v_est_ned * sh_eval.planes[k].n_ned;
                const float vc_cons = MAX(MAX(0.0f, sh_eval.planes[k].vc_mps), vc_est);
                sh_eval.planes[k].d_margin_m -= vc_cons * age_s;
            }
            const float vx_est = MAX(0.0f, v_est_ned * xT_ned);
            sh_eval.d_probe_core_m -= vx_est * age_s;
            sh_eval.d_probe_plane_m -= vx_est * age_s;
            sh_eval.d_probe_safe_m = MIN(sh_eval.d_probe_core_m, sh_eval.d_probe_plane_m);
        }

        const Vector3f dp_extrap = (pos_act_m - _pos_at_obs_ned_m).tofloat();
        const bool stale_extrap = (act.tier == FreshTier::EXTRAP);
        const auto ev = M22ShieldMath::evaluate_plane_limits(
            sh_eval, xT_ned, dp_extrap, in_approach, in_contact, stale_extrap, pcfg, is_unloading);

        act.hard_intrusion = ev.hard_intrusion;
        act.rear_clear = ev.rear_clear;
        act.min_clear_m = ev.min_clear_m;
        _last_min_clear_m = ev.min_clear_m;

        for (uint8_t k = 0; k < 4; k++) {
            _last_plane_active[k] = (k < _sh.num_planes && _sh.planes[k].valid && !ev.exempt[k]) &&
                                    ((v_ned * _sh.planes[k].n_ned) >= ev.v_max[k] - 0.05f || ev.v_max[k] <= 0.05f);
        }
        bool proj_clamped = M22ShieldMath::project_vel_accel_dykstra(
            v_ned, a_ned, _sh.planes, _sh.num_planes, ev.v_max, ev.a_max);
        // Jointly enforce fwd_vx_cap (v*xT <= cap, cap=0 when stopped in STANDBY/BLOCKED/HOLD),
        // HMIN (v.z <= hmin_v_down_max), and active obstacle half-spaces (R2-W1 #06, R3-W1 3.3).
        const bool cap_x = (fwd_vx_cap < 1.0e5f);
        const bool need_joint_x = cap_x && (v_ned * xT_ned > fwd_vx_cap || (fwd_vx_cap <= 0.0f && a_ned * xT_ned > 0.0f));
        const bool need_joint_z = hmin_active && (v_ned.z > hmin_v_down_max);
        if (need_joint_x || need_joint_z) {
            proj_clamped = true;
            for (uint8_t iter = 0; iter < 16; iter++) {
                if (cap_x) {
                    const float vx = v_ned * xT_ned;
                    if (vx > fwd_vx_cap) {
                        v_ned -= xT_ned * (vx - fwd_vx_cap);
                    }
                }
                if (hmin_active && v_ned.z > hmin_v_down_max) {
                    v_ned.z = hmin_v_down_max;
                }
                for (uint8_t k = 0; k < _sh.num_planes && k < 4U; k++) {
                    if (!_sh.planes[k].valid) {
                        continue;
                    }
                    const float vn = v_ned * _sh.planes[k].n_ned;
                    if (vn > ev.v_max[k]) {
                        v_ned -= _sh.planes[k].n_ned * (vn - ev.v_max[k]);
                    }
                }
            }
            // Feasible radial shrink toward origin v=0 whenever all upper bounds >= 0
            bool all_nonneg = (!cap_x || fwd_vx_cap >= 0.0f) && (!hmin_active || hmin_v_down_max >= 0.0f);
            for (uint8_t k = 0; k < _sh.num_planes && k < 4U; k++) {
                if (_sh.planes[k].valid && ev.v_max[k] < 0.0f) {
                    all_nonneg = false;
                }
            }
            if (all_nonneg) {
                float shrink = 1.0f;
                if (cap_x) {
                    const float vx = v_ned * xT_ned;
                    if (vx > fwd_vx_cap + 1.0e-5f && vx > 1.0e-6f) {
                        shrink = MIN(shrink, MAX(0.0f, fwd_vx_cap) / vx);
                    }
                }
                if (hmin_active && v_ned.z > hmin_v_down_max + 1.0e-5f && v_ned.z > 1.0e-6f) {
                    shrink = MIN(shrink, MAX(0.0f, hmin_v_down_max) / v_ned.z);
                }
                for (uint8_t k = 0; k < _sh.num_planes && k < 4U; k++) {
                    if (!_sh.planes[k].valid) {
                        continue;
                    }
                    const float vn = v_ned * _sh.planes[k].n_ned;
                    if (vn > ev.v_max[k] + 1.0e-5f && vn > 1.0e-6f) {
                        shrink = MIN(shrink, MAX(0.0f, ev.v_max[k]) / vn);
                    }
                }
                if (shrink < 1.0f) {
                    v_ned *= constrain_float(shrink, 0.0f, 1.0f);
                }
            }
            if (cap_x && fwd_vx_cap <= 0.0f) {
                const float ax_fin = a_ned * xT_ned;
                if (ax_fin > 0.0f) {
                    a_ned -= xT_ned * ax_fin;
                }
            }
            if (hmin_active && hmin_v_down_max <= 0.0f && a_ned.z > 0.0f) {
                a_ned.z = 0.0f;
            }
        }
        if (proj_clamped) {
            for (uint8_t k = 0; k < _sh.num_planes && k < 4; k++) {
                if (_sh.planes[k].valid && !ev.exempt[k] && (v_ned * _sh.planes[k].n_ned) >= ev.v_max[k] - 0.05f) {
                    _last_plane_active[k] = true;
                }
            }
        }
        act.clamped = proj_clamped;
        _last_clamped = proj_clamped;
        _last_ev = ev;
        _last_ev_valid = true;

        if (_sh.num_planes > 0) {
            const float cos_app = cosf(radians(pcfg.app_phi_max_deg));
            Vector3f pos_err = (pos_ned_m - pos_act_m).tofloat();
            const Vector3f pos_err_orig = pos_err;
            bool pb_active[4]{};
            float pb_allow[4]{};
            for (uint8_t k = 0; k < _sh.num_planes && k < 4U; k++) {
                if (!_sh.planes[k].valid || ev.exempt[k]) {
                    continue;
                }
                const Vector3f &n = _sh.planes[k].n_ned;
                const bool is_axial = (n * xT_ned) > cos_app;
                if ((in_contact || is_unloading) && is_axial && ev.d_eff[k] >= pcfg.d_min_ceil_m) {
                    continue;
                }
                pb_active[k] = true;
                pb_allow[k] = MAX(0.025f, MAX(0.0f, ev.d_eff[k] - pcfg.safe_lat_m) * 0.5f + 0.025f);
            }
            if (M22ShieldMath::project_pos_err_dykstra(pos_err, _sh.planes, _sh.num_planes, pb_active, pb_allow)) {
                const Vector3f pullback = pos_err_orig - pos_err;
                if (pullback.length_squared() > 1.0e-8f) {
                    pos_ned_m -= pullback.topostype();
                }
            }
        }

        vel_t_ms = Rt * v_ned;
        accel_t_mss = Rt * a_ned;
    }

    _last_hard_intrusion = act.hard_intrusion;
    if (act.hard_intrusion) {
        _last_hard_intrusion_ms = MAX(now_ms, 1U);
    }
    return act;
}

// Re-project FINAL composed NED acceleration (after drag, Coriolis, and feedforward) onto active half-spaces
// right before set_pos_vel_accel_NED_m so post-shaper terms cannot violate a_max (Final-B P1-N2).
void M22SafetyShield::clamp_final_accel_ned(Vector3f &accel_ned, float &ff_d_mss,
                                            bool is_unloading, float unload_ax_cap_mss) const
{
    if (!is_enabled() || !_last_ev_valid) {
        return;
    }
    const bool unloading_now = _last_ev_is_unloading || is_unloading;
    Vector3f a_tot(accel_ned.x, accel_ned.y, accel_ned.z + ff_d_mss);
    if (_last_ev_guard_lost) {
        const float ax = a_tot * _last_ev_xT_ned;
        const float ax_allow = unloading_now ? MAX(0.0f, unload_ax_cap_mss) : 0.0f;
        if (ax > ax_allow) {
            a_tot -= _last_ev_xT_ned * (ax - ax_allow);
        }
    } else if (_has_rx && _sh.num_planes > 0) {
        const float cos_app = cosf(radians(constrain_float(_app_phi_max_deg.get(), 5.0f, 35.0f)));
        const float d_min_ceil = constrain_float(_d_min_ceil_m.get(), 0.18f, 0.45f);
        bool active_mask[4]{};
        float a_lim[4]{};
        for (uint8_t k = 0; k < 4; k++) {
            const bool is_axial = _sh.planes[k].valid && ((_sh.planes[k].n_ned * _last_ev_xT_ned) > cos_app);
            const bool contact_exempt = (_last_ev_in_contact || unloading_now) && is_axial &&
                                        (_last_ev.d_eff[k] >= d_min_ceil);
            active_mask[k] = _last_plane_active[k] && !_last_ev.exempt[k] && !contact_exempt;
            a_lim[k] = _last_ev.a_max[k];
        }
        (void)M22ShieldMath::project_accel_only_dykstra(a_tot, _sh.planes, _sh.num_planes, active_mask, a_lim);
    }
    accel_ned.x = a_tot.x;
    accel_ned.y = a_tot.y;
    const float dz_clamp = a_tot.z - (accel_ned.z + ff_d_mss);
    if (fabsf(dz_clamp) > 1.0e-5f) {
        // Apply vertical reduction to ff_d_mss first, spilling remainder into accel_ned.z
        if ((ff_d_mss > 0.0f && dz_clamp < 0.0f) || (ff_d_mss < 0.0f && dz_clamp > 0.0f)) {
            const float new_ff = ff_d_mss + dz_clamp;
            if ((ff_d_mss > 0.0f && new_ff >= 0.0f) || (ff_d_mss < 0.0f && new_ff <= 0.0f)) {
                ff_d_mss = new_ff;
            } else {
                ff_d_mss = 0.0f;
                accel_ned.z += new_ff;
            }
        } else {
            accel_ned.z += dz_clamp;
        }
    }
}

float M22SafetyShield::clamp_yaw_rate_rads(float yaw_rate_rads) const
{
    if (!is_enabled() || _last_tier == FreshTier::OFF) {
        return yaw_rate_rads;
    }
    if (_last_tier == FreshTier::GUARD_LOST || !_has_rx) {
        const float lim = radians(15.0f);
        return constrain_float(yaw_rate_rads, -lim, lim);
    }
    return constrain_float(yaw_rate_rads, _sh.yaw_ccw_lim_rads, _sh.yaw_cw_lim_rads);
}

bool M22SafetyShield::handle_aux_avoid_switch(RC_Channel::AuxSwitchPos ch_flag, RC_Channel::AuxFuncTrigger::Source src)
{
    if (ch_flag != RC_Channel::AuxSwitchPos::LOW) {
        _pilot_enable = true;
        if (src != RC_Channel::AuxFuncTrigger::Source::INIT) {
            gcs().send_text(MAV_SEVERITY_INFO, "M22 Guard: ENABLED by RC");
        }
        return true;
    }

    if (src == RC_Channel::AuxFuncTrigger::Source::INIT && !copter.motors->armed()) {
        _pilot_enable = false;
        return true;
    }

    const bool in_m22_mode =
#if MODE_TILTPOS_ENABLED
        (copter.flightmode == &copter.mode_tiltpos) ||
#endif
#if MODE_TILTCONTACT_ENABLED
        (copter.flightmode == &copter.mode_tiltcontact) ||
#endif
        false;

    if (!copter.motors->armed() || !in_m22_mode || _enable.get() == 0) {
        _pilot_enable = false;
        if (src != RC_Channel::AuxFuncTrigger::Source::INIT) {
            gcs().send_text(MAV_SEVERITY_WARNING, "M22 Guard: DISABLED by RC");
        }
        return true;
    }

    const uint32_t now_ms = AP_HAL::millis();
    bool loaded_contact_state = false;
#if MODE_TILTCONTACT_ENABLED
    if (copter.flightmode == &copter.mode_tiltcontact) {
        loaded_contact_state = copter.mode_tiltcontact.tilt_locked() ||
                               copter.mode_tiltcontact.contact_active() ||
                               _contact_is_unloading ||
                               _contact_in_fault_hold;
    }
#endif
#if AP_M22_FORCE_SENSOR_ENABLED
    const float force_n = copter.force_sensor.get_force_n();
    const bool force_healthy = copter.force_sensor.healthy();
    if (force_healthy && force_n >= 0.2f) {
        loaded_contact_state = true;
    }
#endif
    if (contact_exit_protect_pending()) {
        loaded_contact_state = true;
    }
    const bool lock1_not_contact = !loaded_contact_state;
    const bool lock2_clear = !_last_clamped && (_last_min_clear_m > 0.50f);
    const bool lock3_sticks = (_sticks_centered_since_ms != 0U) && ((now_ms - _sticks_centered_since_ms) >= 200U);

    if (lock1_not_contact && lock2_clear && lock3_sticks) {
        _pilot_enable = false;
        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Guard: DISABLED by RC (3-lock OK)");
        return true;
    }

    if (now_ms - _last_switch_warn_ms >= 1000U) {
        _last_switch_warn_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Guard: RC OFF blocked (%s%s%s)",
                        lock1_not_contact ? "" : "CONTACT ",
                        lock2_clear ? "" : "OBST ",
                        lock3_sticks ? "" : "STICKS");
    }
    return false;
}
