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

void M22SafetyShield::note_contact_exit_loaded(uint32_t now_ms)
{
    const uint32_t t = MAX(now_ms, 1U);
    _contact_exit_start_ms = t;
    _contact_exit_until_ms = t + 350U;
}

bool M22SafetyShield::contact_exit_unload_protect_active(uint32_t now_ms, float force_n, bool force_healthy) const
{
    if (_contact_exit_until_ms == 0U) {
        return false;
    }
    if (int32_t(now_ms - _contact_exit_until_ms) >= 0) {
        return false;
    }
    if (force_healthy && force_n < 0.5f && int32_t(now_ms - _contact_exit_start_ms) >= 60) {
        return false;
    }
    return true;
}

void M22SafetyShield::clear_contact_exit_protect()
{
    _contact_exit_start_ms = 0U;
    _contact_exit_until_ms = 0U;
}

void M22SafetyShield::update_50hz()
{
    const uint32_t now_ms = AP_HAL::millis();
    sync_ekf_reset_state(now_ms);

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
                                                            bool is_unloading)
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
        const float vx = v_ned * xT_ned;
        if (vx > 0.0f) {
            v_ned -= xT_ned * vx;
            const float ax = a_ned * xT_ned;
            if (ax > 0.0f) {
                a_ned -= xT_ned * ax;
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
        const bool proj_clamped = M22ShieldMath::project_vel_accel_dykstra(
            v_ned, a_ned, _sh.planes, _sh.num_planes, ev.v_max, ev.a_max);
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
    if (contact_exit_unload_protect_active(now_ms, force_n, force_healthy)) {
        loaded_contact_state = true;
    }
#else
    if (contact_exit_unload_protect_active(now_ms, 0.0f, false)) {
        loaded_contact_state = true;
    }
#endif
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
