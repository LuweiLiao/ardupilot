#include "Copter.h"
#include <AP_Math/m22_route2_math.h>

#if MODE_TILTCONTACT_ENABLED

#include <AP_Math/control.h>
#include <AP_Logger/AP_Logger.h>

/*
 * TiltContact (Mode 30): M22 compliant contact force & velocity-admittance control
 * along the tilted body nose axis xT(theta, psi).
 *
 * Works uniformly for vertical walls (theta = 0 deg), inclined surfaces (theta = 15..60 deg)
 * and ceilings (theta = 90 deg):
 *   - APPROACH:  slow speed-limited approach along xT with pre-contact cushion
 *   - CONTACT:   pitch stick directly commands target contact force (F_min..F_max),
 *                pulling back immediately detaches (F_des = 0). Combines:
 *                  1. Direct axial force feedforward (NE accel + unity-gain vertical D throttle FF)
 *                  2. Horizontal ESO wall-reaction decoupling (subtracts F_meas/m from accel_in)
 *                  3. Integrator freeze (NE velocity I, plus vertical D I when |sin(theta)| > 0.05)
 *                  4. 1D axial velocity admittance (M_v * dv/dt + D_v * v = F_des - F_filt)
 *                     with hard axial position-lead clamp to eliminate stored spring runaway
 *   - DETACH:    clean zero-overshoot unloading and retraction
 *   - LOST_HOLD: sudden wall disappearance / slip-off guard; freezes immediately and requires
 *                centering the pitch stick before approaching again
 *   - FAULT_HOLD: force sensor stale/faulted guard; zeroes FF, blocks forward push, allows retreat
 */

const AP_Param::GroupInfo ModeTiltContact::var_info[] = {

    // @Param: MASS
    // @DisplayName: Vehicle mass for contact force feedforward
    // @Description: Total vehicle mass used to convert axial contact force (N) to acceleration (m/s/s) for feedforward and horizontal ESO decoupling.
    // @Units: kg
    // @Range: 0.5 25.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("MASS", 1, ModeTiltContact, _mass, 4.2f),

    // @Param: F_MIN
    // @DisplayName: Minimum contact hold force
    // @Description: Desired contact force held when the pitch stick is centered in CONTACT state. Set to 0 for pure compliant zero-force holding.
    // @Units: N
    // @Range: 0.0 10.0
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("F_MIN", 2, ModeTiltContact, _f_min, 1.0f),

    // @Param: F_MAX
    // @DisplayName: Maximum desired contact force
    // @Description: Desired contact force commanded at full forward pitch stick in CONTACT state.
    // @Units: N
    // @Range: 1.0 15.0
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("F_MAX", 3, ModeTiltContact, _f_max, 6.0f),

    // @Param: F_TOUCH
    // @DisplayName: Contact engagement force threshold
    // @Description: Measured axial compression force required for 40 ms to transition from APPROACH to CONTACT.
    // @Units: N
    // @Range: 0.1 3.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("F_TOUCH", 4, ModeTiltContact, _f_touch, 0.5f),

    // @Param: F_LOSS
    // @DisplayName: Loss-of-contact force threshold
    // @Description: Measured axial force below which contact loss is timed (while F_des >= F_TOUCH) and detach completion is confirmed.
    // @Units: N
    // @Range: 0.0 2.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("F_LOSS", 5, ModeTiltContact, _f_loss, 0.2f),

    // @Param: F_OVER
    // @DisplayName: Contact force overload limit
    // @Description: Measured axial force above which feedforward is immediately zeroed and admittance yields backward to protect the probe and airframe.
    // @Units: N
    // @Range: 2.0 25.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("F_OVER", 6, ModeTiltContact, _f_over, 12.0f),

    // @Param: F_SLEW
    // @DisplayName: Desired contact force slew rate
    // @Description: Maximum rate of change of desired contact force in CONTACT state (detach and safety resets drop immediately).
    // @Units: N/s
    // @Range: 1.0 40.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("F_SLEW", 7, ModeTiltContact, _f_slew, 8.0f),

    // @Param: F_FILT
    // @DisplayName: Contact force filter cutoff
    // @Description: Low-pass filter cutoff frequency applied to compensated force sensor readings for admittance and ESO decoupling.
    // @Units: Hz
    // @Range: 1.0 20.0
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("F_FILT", 8, ModeTiltContact, _f_filt_hz, 5.0f),

    // @Param: FF_GAIN
    // @DisplayName: Contact force feedforward fraction
    // @Description: Fraction of desired contact force injected directly as axial thrust feedforward (0..1). Remainder is trimmed by velocity admittance.
    // @Range: 0.0 1.0
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("FF_GAIN", 9, ModeTiltContact, _ff_gain, 0.95f),

    // @Param: ADM_M
    // @DisplayName: Axial admittance virtual mass
    // @Description: Virtual mass M_v in the 1D axial velocity-admittance law M_v * dv/dt + D_v * v = F_des - F_filt.
    // @Units: kg
    // @Range: 0.2 20.0
    // @Increment: 0.2
    // @User: Advanced
    AP_GROUPINFO("ADM_M", 10, ModeTiltContact, _adm_m, 1.5f),

    // @Param: ADM_D
    // @DisplayName: Axial admittance virtual damping
    // @Description: Virtual damping D_v in the 1D axial velocity-admittance law M_v * dv/dt + D_v * v = F_des - F_filt. Higher values give slower, more damped force tracking.
    // @Units: N.s/m
    // @Range: 2.0 100.0
    // @Increment: 1.0
    // @User: Advanced
    AP_GROUPINFO("ADM_D", 11, ModeTiltContact, _adm_d, 18.0f),

    // @Param: V_APP
    // @DisplayName: Maximum forward approach speed
    // @Description: Maximum forward speed along the tilted nose axis while approaching a surface (retreat speed is up to 2x).
    // @Units: m/s
    // @Range: 0.05 1.0
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("V_APP", 12, ModeTiltContact, _v_app, 0.20f),

    // @Param: V_TANG
    // @DisplayName: Maximum tangential alignment speed
    // @Description: Maximum speed perpendicular to the tilted nose axis in APPROACH/DETACH (halved automatically while actively in CONTACT).
    // @Units: m/s
    // @Range: 0.05 1.5
    // @Increment: 0.05
    // @User: Standard
    AP_GROUPINFO("V_TANG", 13, ModeTiltContact, _v_tang, 0.35f),

    // @Param: V_ADM_MAX
    // @DisplayName: Maximum axial admittance velocity
    // @Description: Speed clamp on the virtual position target driven by the axial admittance controller.
    // @Units: m/s
    // @Range: 0.05 0.8
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("V_ADM_MAX", 14, ModeTiltContact, _v_adm_max, 0.25f),

    // @Param: LEAD_MAX
    // @DisplayName: Maximum axial position-target lead
    // @Description: Hard clamp on how far the virtual position target may lead or trail the vehicle along the nose axis during contact, preventing shoot-through if the surface disappears.
    // @Units: m
    // @Range: 0.02 0.30
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("LEAD_MAX", 15, ModeTiltContact, _lead_max, 0.08f),

    // @Param: LOSS_MS
    // @DisplayName: Loss-of-contact debounce time
    // @Description: Continuous duration below TCNT_F_LOSS while commanding push force before declaring loss-of-contact and locking forward approach.
    // @Units: ms
    // @Range: 40 500
    // @Increment: 10
    // @User: Advanced
    AP_GROUPINFO("LOSS_MS", 16, ModeTiltContact, _loss_ms, 100),

    // @Param: HR_EN
    // @DisplayName: Allocator headroom interlock
    // @Description: 1 = while pressing (CONTACT), read the Route-2 allocator headroom. If any front motor exceeds 0.90 thrust, spin scaling s_par < 0.98 or torque scaling s_perp < 0.999: after 50 ms the desired force stops growing, after 200 ms it backs off at 2 N/s (not below F_MIN) until front < 0.87, s_par >= 0.99 and s_perp >= 0.999. s_perp < 0.95 for 100 ms triggers a ramped unload.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("HR_EN", 17, ModeTiltContact, _hr_en, 1),

    // @Param: ATT_FRZ
    // @DisplayName: Contact rate observer and integrator freeze axes
    // @Description: Bitmask of rate axes whose LESO disturbance estimate and rate-PID integrator are frozen at the pre-contact (1 s, tau 0.5 s low-pass) snapshot while pressing. P and D, tangential position stiffness and TTLT_BF_DLAM tangential ESO are unchanged. Released on the first tick of wall loss, overload, position loss, EKF reset, force sensor fault, mode exit or unload completion, and per axis by the wall-stiffness guard. 0 = no freeze while pressing (the two-stage pilot detach is controlled separately by TCNT_DET_2ST). Recommended first flights 1.
    // @Bitmask: 0:Pitch,1:Spin/Yaw,2:Diff/Roll
    // @User: Advanced
    AP_GROUPINFO("ATT_FRZ", 18, ModeTiltContact, _att_frz, 0),

    // @Param: FRZ_MAX_S
    // @DisplayName: Contact freeze maximum duration
    // @Description: Longest single-contact freeze. After this the frozen axes resume integration with a 5 s time-constant gain ramp.
    // @Units: s
    // @Range: 5 120
    // @User: Advanced
    AP_GROUPINFO("FRZ_MAX_S", 19, ModeTiltContact, _frz_max_s, 30.0f),

    // @Param: YAW_FOL
    // @DisplayName: Contact yaw target follow time constant
    // @Description: 0 = off. > 0: while pressing with the yaw stick centred, the yaw target follows the measured heading with this time constant, limited to +-8 deg from the contact-entry heading (follow stops and a notice is sent at the limit). Recommended 0 (REV-1: 1.5 made S0 diverge and S1 yaw peak-to-peak worse).
    // @Units: s
    // @Range: 0 10
    // @User: Advanced
    AP_GROUPINFO("YAW_FOL", 20, ModeTiltContact, _yaw_fol, 0.0f),

    // @Param: DET_2ST
    // @DisplayName: Two-stage pilot detach
    // @Description: 1 = a pilot detach from the wall is two-stage when a >= 1 s pre-contact rate snapshot exists: Stage 1 holds the contact force for <= 0.35 s while only the pitch rate LESO z2 and rate-PID I relax to the snapshot, Stage 2 ramps the force down with the pitch kept at the snapshot. 0 = single-stage ramped detach and the pitch LESO/I are never touched by the detach. With TCNT_ATT_FRZ = 0 and TCNT_DET_2ST = 0 the rate observers and integrators behave exactly as before the freeze feature.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("DET_2ST", 21, ModeTiltContact, _det_2st, 1),

    // @Param: AUTO_EN
    // @DisplayName: Auto-approach and normal alignment enable
    // @Description: 1 = pushing pitch stick forward starts autonomous body-X feed (V_FAST -> V_FINE below D_SLOW), continuous normal/curvature alignment and pipe centering, freezing attitude below D_FREEZE until contact lock; sharp backward pull (>50%) exits immediately.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("AUTO_EN", 22, ModeTiltContact, _auto_en, 0),

    // @Param: V_FAST
    // @DisplayName: Auto-approach coarse feed speed
    // @Description: Autonomous forward feed speed along body +X while distance to surface exceeds TCNT_D_SLOW.
    // @Units: m/s
    // @Range: 0.03 0.30
    // @User: Advanced
    AP_GROUPINFO("V_FAST", 23, ModeTiltContact, _v_fast, 0.10f),

    // @Param: V_FINE
    // @DisplayName: Auto-approach fine feed speed
    // @Description: Autonomous forward feed speed along body +X once distance to surface is below TCNT_D_SLOW.
    // @Units: m/s
    // @Range: 0.02 0.15
    // @User: Advanced
    AP_GROUPINFO("V_FINE", 24, ModeTiltContact, _v_fine, 0.05f),

    // @Param: D_SLOW
    // @DisplayName: Auto-approach slowdown distance
    // @Description: Probe-tip to surface axial distance below which feed speed slows from TCNT_V_FAST to TCNT_V_FINE.
    // @Units: m
    // @Range: 0.25 1.20
    // @User: Advanced
    AP_GROUPINFO("D_SLOW", 25, ModeTiltContact, _d_slow, 0.50f),

    // @Param: D_FREEZE
    // @DisplayName: Final-dock attitude freeze distance
    // @Description: Probe-tip to surface axial distance below which attitude alignment freezes for straight final docking.
    // @Units: m
    // @Range: 0.15 0.50
    // @User: Advanced
    AP_GROUPINFO("D_FREEZE", 26, ModeTiltContact, _d_freeze, 0.25f),

    // @Param: ALN_RATE
    // @DisplayName: Normal-alignment max angular rate
    // @Description: Maximum pitch/yaw rate used by autonomous normal alignment during APPROACH.
    // @Units: deg/s
    // @Range: 1.0 10.0
    // @User: Advanced
    AP_GROUPINFO("ALN_RATE", 27, ModeTiltContact, _aln_rate, 5.0f),

    AP_GROUPEND
};

ModeTiltContact::ModeTiltContact() : Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

const char *ModeTiltContact::unavailable_reason() const
{
    if (AC_AttitudeControl_Multi_6DoF::get_singleton() == nullptr) {
        return "M22: TiltContact needs the M22 frame";
    }
    if (!motors->get_tilt_enable() || !motors->get_lateral_enable()) {
        return "M22: TiltContact needs TTLT_ENABLE and TTLT_LAT_EN";
    }
    if (!motors->thrust_dir_supported()) {
        return "M22: TiltContact needs MOT_ALC_EN=1 and MOT_ALC_F3D=1";
    }
    if (!copter.force_sensor.configured()) {
        return "M22: TiltContact needs SERIALn_PROTOCOL=51";
    }
    if (!copter.force_sensor.healthy() || !copter.force_sensor.weight_fresh(250U)) {
        return "M22: TiltContact needs online force sensor";
    }
    return nullptr;
}

bool ModeTiltContact::contact_active() const
{
    return _plan.active && _cnt.state == ContactState::CONTACT;
}

bool ModeTiltContact::tilt_locked() const
{
    if (!_plan.active) {
        return false;
    }
    if (_cnt.state == ContactState::CONTACT) {
        return true;
    }
    // Keep tilt locked during DETACH / LOST_HOLD whenever probe still bears load >= f_loss,
    // and during FAULT_HOLD when sensor dropped while loaded (R1-D P1-3).
    const float f_loss_min = constrain_float(_f_loss.get(), 0.0f, 2.0f);
    if (_cnt.state == ContactState::DETACH || _cnt.state == ContactState::LOST_HOLD) {
        return _cnt.unload_ramping || (copter.force_sensor.healthy() && copter.force_sensor.get_force_n() >= f_loss_min);
    }
    if (_cnt.state == ContactState::FAULT_HOLD) {
        return _cnt.unload_ramping || (_cnt.engage_ms != 0);
    }
    return false;
}

void ModeTiltContact::reset_contact_state()
{
    _cnt.state = ContactState::APPROACH;
    _cnt.f_des = 0.0f;
    _cnt.f_ff = 0.0f;
    _cnt.v_adm = 0.0f;
    _cnt.lead_m = 0.0f;
    _cnt.touch_ms = 0;
    _cnt.touch_seq = 0;
    _cnt.touch_samples = 0;
    _cnt.engage_ms = 0;
    _cnt.loss_ms = 0;
    _cnt.over_ms = 0;
    _cnt.detach_clear_ms = 0;
    _cnt.lost_clear_ms = 0;
    _cnt.warn_lost_load_ms = 0;
    _cnt.sensor_ok_ms = 0;
    _cnt.overload = false;
    _cnt.lead_clamped = false;
    _cnt.unload_ramping = false;
    _cnt.unload_retract_allow = false;
    _cnt.unload_to_lost_hold = false;
    _cnt.unload_start_f = 0.0f;
    _cnt.unload_start_lead = 0.0f;
    _cnt.unload_retract_origin_ned.zero();
    _cnt.unload_retract_start_ms = 0;
    _cnt.filt_init = false;
    _cnt.f_filt = 0.0f;
    _cnt.warn_overload_ms = 0;
    _cnt.hr_since_ms = 0;
    _cnt.hr_perp_ms = 0;
    _cnt.hr_flags = 0;
    _cnt.front_max_T = 0.0f;
    _cnt.det_stage1_ms = 0;
    _cnt.det_two_stage = false;
    _cnt.yaw_fol_limited = false;
    _cnt.frz_guard_off = 0;
    _cnt.frz_reset_ms = 0;
    _cnt.frz_reset_killed = false;
    _cnt.guard_init = false;
    _cnt.guard_ms[0] = _cnt.guard_ms[1] = _cnt.guard_ms[2] = 0;
    _auto = {};
    _auto.sub = AutoSubState::STANDBY;
    copter.tritilt_cancel_align_goto();
    release_contact_freeze();
    _snap_filt.time_s = 0.0f;
}

void ModeTiltContact::release_contact_freeze()
{
    if (_cnt.frz_req_mask != 0) {
        attitude_control->set_contact_rate_hold(AC_AttitudeControl::CONTACT_AXIS_ALL, false, Vector3f(), Vector3f());
    }
    _cnt.frz_req_mask = 0;
    _cnt.frz_start_ms = 0;
    _cnt.frz_slow_released = false;
    _cnt.snap_valid = false;
}

// T2-1: approach-phase snapshot = first-order low-pass (tau 0.5 s) of rate LESO z2 and rate-PID I.
// Valid only after >= 1.0 s of continuous approach samples with an active LESO.
void ModeTiltContact::update_rate_snapshot_filter(float dt)
{
    Vector3f z2, i_rate;
    const bool ok = attitude_control->get_rate_observer_snapshot(z2, i_rate);
    if (!ok || z2.is_nan() || z2.is_inf() || i_rate.is_nan() || i_rate.is_inf()) {
        _snap_filt.time_s = 0.0f;
        return;
    }
    if (_snap_filt.time_s <= 0.0f) {
        _snap_filt.z2 = z2;
        _snap_filt.i = i_rate;
        _snap_filt.time_s = dt;
        return;
    }
    const float a = dt / (0.5f + dt);
    _snap_filt.z2 += (z2 - _snap_filt.z2) * a;
    _snap_filt.i += (i_rate - _snap_filt.i) * a;
    _snap_filt.time_s = MIN(_snap_filt.time_s + dt, 100.0f);
}

// T2-1 / T2-2 freeze request, refreshed every update_contact() tick (rate loop expires it after 250 ms).
void ModeTiltContact::apply_contact_freeze(uint32_t now_ms, float dt, bool kill)
{
    constexpr uint8_t PITCH = AC_AttitudeControl::CONTACT_AXIS_PITCH;
    const uint8_t mask = uint8_t(_att_frz.get()) & AC_AttitudeControl::CONTACT_AXIS_ALL &
                         uint8_t(~_cnt.frz_guard_off);
    // REV-1 P1-4: the two-stage detach pitch relax / hold has its own switch (TCNT_DET_2ST). With
    // TCNT_ATT_FRZ = 0 and TCNT_DET_2ST = 0 nothing is ever requested from the rate loop (baseline behaviour).
    const bool det2 = _det_2st.get() != 0;
    const bool stage1 = det2 && (_cnt.state == ContactState::CONTACT) && (_cnt.det_stage1_ms != 0);
    const bool two_stage_ramp = det2 && (_cnt.state == ContactState::DETACH) && _cnt.det_two_stage && _cnt.unload_ramping;
    const bool hold_phase = (_cnt.state == ContactState::CONTACT) || two_stage_ramp;
    // P2-1: a deliberate rate observer / integrator reset during this contact ends the freeze for good
    if (hold_phase && !_cnt.frz_reset_killed && attitude_control->get_contact_reset_ms() != _cnt.frz_reset_ms) {
        _cnt.frz_reset_killed = true;
    }
    kill = kill || _cnt.frz_reset_killed;

    if (kill || !_cnt.snap_valid || !hold_phase) {
        if (kill && _cnt.frz_req_mask != 0) {
            gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: attitude freeze released");
        }
        // A killed freeze stays released for the rest of this contact (no re-freeze chatter).
        release_contact_freeze();
        return;
    }
    if (_cnt.frz_start_ms == 0) {
        _cnt.frz_start_ms = MAX(now_ms, 1U);
    }
    const float frz_max_s = constrain_float(_frz_max_s.get(), 5.0f, 120.0f);
    const bool timed_out = (now_ms - _cnt.frz_start_ms) >= uint32_t(frz_max_s * 1000.0f);
    if (timed_out && !_cnt.frz_slow_released) {
        _cnt.frz_slow_released = true;
        gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: freeze %.0fs - slow release", (double)frz_max_s);
    }

    uint8_t others = mask;
    uint8_t req = 0;
    if (stage1 || two_stage_ramp) {
        others = uint8_t(mask & ~PITCH);
        if (stage1) {
            // Stage 1: pitch only relaxes back to the pre-contact snapshot (tc 0.15 s); spin/yaw untouched.
            attitude_control->relax_contact_rate_toward(PITCH, dt, 0.15f, _cnt.snap_z2, _cnt.snap_i);
        } else {
            attitude_control->set_contact_rate_hold(PITCH, true, _cnt.snap_z2, _cnt.snap_i);
        }
        req |= PITCH;
    }
    if (others != 0) {
        if (_cnt.frz_slow_released) {
            attitude_control->release_contact_rate_hold_slowly(others, 5.0f);
        } else {
            attitude_control->set_contact_rate_hold(others, true, _cnt.snap_z2, _cnt.snap_i);
        }
        req |= others;
    }
    // Axes no longer requested go back to normal immediately.
    const uint8_t dropped = uint8_t(_cnt.frz_req_mask & ~req);
    if (dropped != 0) {
        attitude_control->set_contact_rate_hold(dropped, false, Vector3f(), Vector3f());
    }
    _cnt.frz_req_mask = req;
}

// T2-3: slow yaw-target follow while pressing with the yaw stick centred.
float ModeTiltContact::contact_yaw_follow_rate_rads(float pilot_yaw_rate_rads)
{
    const float tau = constrain_float(_yaw_fol.get(), 0.0f, 10.0f);
    if (!contact_active() || !is_positive(tau) || _cnt.yaw_fol_limited || !is_zero(pilot_yaw_rate_rads) ||
        _cnt.det_stage1_ms != 0 || (_cnt.frz_guard_off & AC_AttitudeControl::CONTACT_AXIS_SPIN) != 0) {
        return 0.0f;
    }
    const float dt = pos_control->get_dt_s();
    if (!isfinite(dt) || !is_positive(dt) || dt >= 0.1f) {
        return 0.0f;
    }
    const float psi_tgt = attitude_control->get_target_heading_312_rad();
    const float psi_act = ahrs.get_heading_312_rad();
    if (!isfinite(psi_tgt) || !isfinite(psi_act)) {
        return 0.0f;
    }
    const float lim = radians(8.0f);
    float rate = wrap_PI(psi_act - psi_tgt) / MAX(tau, 0.2f);
    rate = constrain_float(rate, -radians(5.0f), radians(5.0f));
    const float next_off = wrap_PI(psi_tgt + rate * dt - _cnt.yaw_entry_rad);
    if (fabsf(next_off) > lim) {
        // Stop at the +-8 deg band edge and stop following for the rest of this contact
        const float cur_off = wrap_PI(psi_tgt - _cnt.yaw_entry_rad);
        const float room = (next_off > 0.0f) ? (lim - cur_off) : (-lim - cur_off);
        rate = ((rate > 0.0f) == (room > 0.0f)) ? constrain_float(room / dt, -fabsf(rate), fabsf(rate)) : 0.0f;
        _cnt.yaw_fol_limited = true;
        gcs().send_text(MAV_SEVERITY_NOTICE, "M22 Contact: yaw follow at 8deg limit");
    }
    return rate;
}

// Wall-stiffness guard for the contact freeze (T2-1) and the yaw follow (T2-3).
// Both rely on the wall holding the airframe: pad friction gives a positive aligning stiffness. On a slippery
// wall the axial push F acting at the 0.68 m probe arm is a NEGATIVE stiffness (about F * L = 4 N*m/rad at
// 6 N, 8 N*m/rad at +90 deg / 12 N) that only the live rate observer / integrator can fight. With spin frozen or
// the yaw target following the heading, SITL S0 (friction-less wall) diverged 18-30 deg in heading with 0.56 m
// pad slip. Per axis the guard watches a deviation and hands that axis back to normal control for the rest of
// the contact:
//   spin:  312 heading minus (entry heading + integrated pilot share of the yaw command); follow excluded
//   diff:  312 roll minus its target
//   pitch: 312 pitch minus its target (REV-1 P1-1: +90 deg smooth ceiling with pitch frozen)
// Trip: |dev| > 1.0 deg while still moving away at > 1.5 deg/s (0.2 s low-pass) for 150 ms, or |dev| beyond a
// hard limit for 100 ms: spin 10 deg with yaw follow (8 deg follow band + 2), 4 deg without (REV-1 P1-2);
// diff 5 deg; pitch 4 deg. The rate term is the discriminator: a wall that holds keeps the rate low
// (S1, 4 deg board misalignment: dev <= 2.1 deg, rate <= 0.93 deg/s) while S0 passes 1.5 deg/s at 0.6 s on its
// way to 7 deg/s. A false trip only hands that axis back to normal live control (the pre-freeze behaviour).
// M22K.Frz bit5 pitch, bit6 spin, bit7 diff.
void ModeTiltContact::update_contact_hold_guard(uint32_t now_ms, float dt)
{
    if (_cnt.state != ContactState::CONTACT || !isfinite(dt) || !is_positive(dt)) {
        _cnt.guard_init = false;
        return;
    }
    constexpr uint8_t SPIN = AC_AttitudeControl::CONTACT_AXIS_SPIN;
    constexpr uint8_t DIFF = AC_AttitudeControl::CONTACT_AXIS_DIFF;
    constexpr uint8_t PITCH = AC_AttitudeControl::CONTACT_AXIS_PITCH;
    const bool yaw_fol_on = is_positive(_yaw_fol.get());
    const uint8_t watched = uint8_t(((uint8_t(_att_frz.get()) & (SPIN | DIFF | PITCH)) |
                                     (yaw_fol_on ? SPIN : 0U)) & uint8_t(~_cnt.frz_guard_off));
    const Vector3f e_act = ahrs.get_rotation_body_to_ned().to_euler312();
    const Vector3f e_tgt = attitude_control->get_att_target_euler312_rad();
    const float dev[3] { wrap_PI(e_act.z - _cnt.guard_psi_ref_rad), wrap_PI(e_act.x - e_tgt.x),
                         wrap_PI(e_act.y - e_tgt.y) };
    if (!isfinite(dev[0]) || !isfinite(dev[1]) || !isfinite(dev[2])) {
        _cnt.guard_init = false;
        return;
    }
    static const uint8_t bit[3] { SPIN, DIFF, PITCH };
    static const char *const axis_name[3] { "yaw", "roll", "pitch" };
    const float hard_lim[3] { yaw_fol_on ? radians(10.0f) : radians(4.0f), radians(5.0f), radians(4.0f) };
    const float a = dt / (0.2f + dt);
    for (uint8_t i = 0; i < 3; i++) {
        if (!_cnt.guard_init) {
            _cnt.guard_dev_prev[i] = dev[i];
            _cnt.guard_rate_f[i] = 0.0f;
            _cnt.guard_ms[i] = 0;
        }
        const float rate_raw = wrap_PI(dev[i] - _cnt.guard_dev_prev[i]) / dt;
        _cnt.guard_dev_prev[i] = dev[i];
        _cnt.guard_rate_f[i] += (rate_raw - _cnt.guard_rate_f[i]) * a;
        if ((watched & bit[i]) == 0) {
            _cnt.guard_ms[i] = 0;
            continue;
        }
        const bool diverging = fabsf(dev[i]) > radians(1.0f) && (dev[i] * _cnt.guard_rate_f[i]) > 0.0f &&
                               fabsf(_cnt.guard_rate_f[i]) > radians(1.5f);
        const bool far = fabsf(dev[i]) > hard_lim[i];
        if (!diverging && !far) {
            _cnt.guard_ms[i] = 0;
            continue;
        }
        if (_cnt.guard_ms[i] == 0) {
            _cnt.guard_ms[i] = MAX(now_ms, 1U);
        }
        if ((now_ms - _cnt.guard_ms[i]) >= (far ? 100U : 150U)) {
            _cnt.frz_guard_off |= bit[i];
            _cnt.guard_ms[i] = 0;
            gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: wall not holding %s (%.1fdeg) - freeze off",
                            axis_name[i], (double)degrees(dev[i]));
        }
    }
    _cnt.guard_init = true;
}

bool ModeTiltContact::init(bool ignore_checks)
{
    const char *reason = unavailable_reason();
    if (reason != nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s", reason);
        return false;
    }

    loiter_nav->clear_pilot_desired_acceleration();
    loiter_nav->init_target();

    _plan.active = false;
    reset_contact_state();
    copter.m22_safety_shield.clear_contact_live_state();
    copter.m22_safety_shield.clear_contact_exit_protect();
    const float f0 = copter.force_sensor.get_force_n();
    if (isfinite(f0)) {
        _cnt.f_filt = f0;
        _cnt.filt_init = true;
    }

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: approach ready (Fmax %.1fN)", (double)constrain_float(_f_max.get(), 1.0f, 15.0f));
    return true;
}

void ModeTiltContact::exit()
{
    copter.m22_safety_shield.clear_contact_live_state();
    stop_plan();
    reset_contact_state();
    gcs().send_named_float("CntFdes", 0.0f);
    gcs().send_named_float("CntSt", -1.0f);
    gcs().send_named_float("CntSub", -1.0f);
}

void ModeTiltContact::stop_plan()
{
    if (_plan.active) {
        _plan.active = false;
        loiter_nav->init_target();
    }
    reset_contact_state();
}

void ModeTiltContact::run()
{
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // used by loiter controller during takeoff only
    float target_roll_rad, target_pitch_rad;
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());
    loiter_nav->set_pilot_desired_acceleration_rad(target_roll_rad, target_pitch_rad);

    float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();
    float target_climb_rate_ms = get_pilot_desired_climb_rate_ms();

    if (copter.ap.land_complete_maybe) {
        loiter_nav->soften_for_landing();
    }

    const AltHoldModeState state = get_alt_hold_state_D_ms(target_climb_rate_ms);
    if (state != AltHoldModeState::Flying) {
        stop_plan();
    }

    switch (state) {

    case AltHoldModeState::MotorStopped:
        attitude_control->reset_rate_controller_I_terms();
        attitude_control->reset_yaw_target_and_rate();
        pos_control->D_relax_controller(0.0f);
        loiter_nav->init_target();
        break;

    case AltHoldModeState::Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        FALLTHROUGH;

    case AltHoldModeState::Landed_Pre_Takeoff:
        attitude_control->reset_rate_controller_I_terms_smoothly();
        loiter_nav->init_target();
        pos_control->D_relax_controller(0.0f);
        break;

    case AltHoldModeState::Takeoff:
        if (!takeoff.running()) {
            takeoff.start_m(constrain_float(g2.pilot_takeoff_alt_m, 0.0, 10.0));
        }
        target_climb_rate_ms = get_avoidance_adjusted_climbrate_ms(target_climb_rate_ms);
        takeoff.do_pilot_takeoff_ms(target_climb_rate_ms);
        loiter_nav->update();
        break;

    case AltHoldModeState::Flying:
        update_contact(target_climb_rate_ms);
        {
            const float pilot_yaw_rads = target_yaw_rate_rads;
            const float yaw_fol_rads = contact_yaw_follow_rate_rads(target_yaw_rate_rads);
            const float yaw_aln_rads = (_cnt.state == ContactState::APPROACH && _auto.latched && is_zero(pilot_yaw_rads))
                ? _auto.yaw_rate_rads : 0.0f;
            target_yaw_rate_rads += yaw_fol_rads + yaw_aln_rads;
            if (tilt_locked() || _cnt.unload_ramping) {
                // Limit yaw rate while pressing, unloading, or still bearing probe load so the 0.68 m boom is not pried sideways.
                const float yaw_lim = radians(20.0f);
                target_yaw_rate_rads = constrain_float(target_yaw_rate_rads, -yaw_lim, yaw_lim);
            }
            target_yaw_rate_rads = copter.m22_safety_shield.clamp_yaw_rate_rads(target_yaw_rate_rads);
            // Wall-stiffness guard reference: entry heading moved only by the pilot share of the yaw command.
            // P2-5: the share is taken of the yaw rate actually commanded AFTER the 20 deg/s and shield clamps,
            // so a clamped total never books the pre-clamp follow term as pilot heading change.
            const float g_dt = pos_control->get_dt_s();
            if (_cnt.state == ContactState::CONTACT && isfinite(g_dt) && is_positive(g_dt) && g_dt < 0.1f &&
                isfinite(target_yaw_rate_rads)) {
                const float total_req = pilot_yaw_rads + yaw_fol_rads;
                float pilot_share = 1.0f;
                if (fabsf(total_req) > 1.0e-6f) {
                    pilot_share = constrain_float(pilot_yaw_rads / total_req, 0.0f, 1.0f);
                } else {
                    pilot_share = is_zero(pilot_yaw_rads) ? 0.0f : 1.0f;
                }
                _cnt.guard_psi_ref_rad = wrap_PI(_cnt.guard_psi_ref_rad + target_yaw_rate_rads * pilot_share * g_dt);
            }
        }
        break;
    }

    attitude_control->input_thrust_vector_rate_heading_rads(pos_control->get_thrust_vector(), target_yaw_rate_rads, false);
    pos_control->D_update_controller();
}

void ModeTiltContact::update_contact(float climb_rate_ms)
{
    const float dt = pos_control->get_dt_s();
    if (!isfinite(dt) || !is_positive(dt) || dt >= 0.1f) {
        pos_control->NE_update_controller();
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();

    // Tilted body frame T: xT along nose, yT right, zT perpendicular up
    const float th = radians(copter._tritilt.pitch_off_deg);
    const float sth = sinf(th);
    const float psi = attitude_control->is_body_frame_tilt_active()
        ? attitude_control->get_target_heading_312_rad()
        : attitude_control->get_att_target_euler_rad().z;
    // Orthogonal LEFT-HANDED reflection matrix R_ned_from_tfru (det = -1, NOT SO(3)!)
    const Matrix3f R_ned_from_tfru = M22Route2::ned_from_tfru(th, psi);
    const Matrix3f &R = R_ned_from_tfru;
    const Matrix3f Rt = R_ned_from_tfru.transposed();
    const Vector3f down {0.0f, 0.0f, 1.0f};
    const Vector3f right = R_ned_from_tfru.coly();
    const Vector3f xT = R_ned_from_tfru.colx();

    static uint16_t s_d_reset_cnt = 0U;
    if (!_plan.active) {
        _plan.active = true;
        _plan.vel_t_ms = Rt * pos_control->get_vel_desired_NED_ms();
        // Initialize planner FF from desired accel (not total target), avoiding 2x horizontal trim kick on mode entry
        _plan.accel_t_mss = Rt * pos_control->get_accel_desired_NED_mss();
        _plan.th_rad = th;
        _plan.psi_rad = psi;
        _plan.clamp_reported = false;
        _plan.ne_reset_cnt = ahrs.get_position_NE_reset_count();
        s_d_reset_cnt = ahrs.get_position_D_reset_count();
        _plan.accel_d_mss = (R * _plan.accel_t_mss).z;
        _plan.jerk_d_msss = 0.0f;
        _plan.hmin_ff_k = 1.0f;
        _plan.hmin_extra_m = 0.0f;
    }

    // Read sanitized parameters
    const float mass     = constrain_float(_mass.get(), 0.5f, 25.0f);
    const float f_max    = constrain_float(_f_max.get(), 1.0f, 15.0f);
    const float f_min    = constrain_float(_f_min.get(), 0.0f, f_max);
    const float f_touch  = constrain_float(_f_touch.get(), 0.1f, MIN(3.0f, f_max));
    const float f_loss   = constrain_float(_f_loss.get(), 0.0f, f_touch * 0.8f);
    const float f_over   = MAX(constrain_float(_f_over.get(), 2.0f, 25.0f), f_max + 2.0f);
    const float f_slew   = constrain_float(_f_slew.get(), 1.0f, 40.0f);
    const float f_filt_hz = constrain_float(_f_filt_hz.get(), 1.0f, 20.0f);
    const float ff_gain  = constrain_float(_ff_gain.get(), 0.0f, 1.0f);
    const float adm_m    = constrain_float(_adm_m.get(), 0.2f, 20.0f);
    const float adm_d    = constrain_float(_adm_d.get(), 2.0f, 100.0f);
    const float v_app    = constrain_float(_v_app.get(), 0.05f, 1.0f);
    const float v_tang   = constrain_float(_v_tang.get(), 0.05f, 1.5f);
    const float v_adm_max = constrain_float(_v_adm_max.get(), 0.05f, 0.8f);
    const float lead_max = constrain_float(_lead_max.get(), 0.02f, 0.30f);
    const uint32_t loss_ms_cfg = (uint32_t)constrain_int32(_loss_ms.get(), 40, 500);

    // Pilot stick inputs: pitch_fwd > 0 when pushing pitch stick forward (nose direction)
    const float pitch_fwd = -channel_pitch->norm_input_dz();
    const float roll_right = channel_roll->norm_input_dz();

    // Force sensor health and filtering
    const float f_raw_comp = copter.force_sensor.get_force_n();
    const bool sensor_ok = copter.force_sensor.healthy() &&
                           copter.force_sensor.weight_fresh(200U) &&
                           isfinite(f_raw_comp);
    if (sensor_ok) {
        if (!_cnt.filt_init) {
            _cnt.f_filt = f_raw_comp;
            _cnt.filt_init = true;
        } else {
            _cnt.f_filt += (f_raw_comp - _cnt.f_filt) * calc_lowpass_alpha_dt(dt, f_filt_hz);
        }
    }

    // P0-04 fix: synchronize pos_control targets to any pending EKF NE/D reset BEFORE reading
    // pos_ned_m and computing axial lead_m, so a source switch or EKF reset never gets double-applied
    // after the +/-LEAD_MAX clamp!
    pos_control->handle_ekf_resets();

    // Current position target & vehicle estimate
    Vector3p pos_ned_m = pos_control->get_pos_desired_NED_m();
    const Vector3p pos_act_m = pos_control->get_pos_estimate_NED_m();

    auto snap_axial_target = [&]() {
        const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
        pos_ned_m -= (xT * cur_lead).topostype();
        _plan.vel_t_ms.x = 0.0f;
        _plan.accel_t_mss.x = 0.0f;
        _cnt.v_adm = 0.0f;
    };

    // Guard 0: EKF NE/D position reset or localization loss while actively pushing a surface ->
    // immediately unload contact force into LOST_HOLD instead of pushing blindly into the wall!
    const uint16_t cur_ne_reset_cnt = ahrs.get_position_NE_reset_count();
    const uint16_t cur_d_reset_cnt = ahrs.get_position_D_reset_count();
    const bool ne_reset_occurred = (cur_ne_reset_cnt != _plan.ne_reset_cnt);
    const bool d_reset_occurred = (cur_d_reset_cnt != s_d_reset_cnt);
    const bool ekf_reset_occurred = ne_reset_occurred || d_reset_occurred;
    _plan.ne_reset_cnt = cur_ne_reset_cnt;
    s_d_reset_cnt = cur_d_reset_cnt;

    // T2-1: freeze kill latch for this tick (first-tick unfreeze on any abnormal condition)
    bool frz_kill = false;

    auto start_ramped_unload = [&](bool allow_retract, bool to_lost_hold, const char *reason,
                                   bool pilot_detach = false, bool two_stage = false) {
        _cnt.state = ContactState::DETACH;
        _cnt.det_stage1_ms = 0;
        _cnt.det_two_stage = two_stage;
        if (!two_stage) {
            frz_kill = true;
        }
        _cnt.unload_ramping = true;
        _cnt.unload_retract_allow = allow_retract;
        _cnt.unload_to_lost_hold = to_lost_hold;
        _cnt.unload_start_f = MAX(_cnt.f_des, 0.1f);
        _cnt.unload_start_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
        _cnt.unload_retract_origin_ned = pos_act_m;
        _cnt.v_adm = 0.0f;
        _plan.vel_t_ms.x = 0.0f;
        _plan.accel_t_mss.x = 0.0f;
        _cnt.detach_clear_ms = 0;
        _cnt.loss_ms = 0;
        _cnt.floor_detach_ms = 0;
        gcs().send_text(pilot_detach ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                        "M22 Contact: %s - ramped unload", reason);
    };

    // Track-2 P1-A3 / AGY Redline #11: tightened 250 ms LIO2/I4 short timeout + DATA64 kFlagEstop/!kFlagImu2oo3Ok.
    // Localization-fault unload NEVER performs closed-loop -xT retract!
    const bool i4_estop = copter.m22_safety_shield.estop_or_i4_active(now_ms);
    const bool pos_lost = (!copter.ekf_has_relative_position() && !copter.ekf_has_absolute_position()) ||
                          copter.tritilt_lio2_active_lost(250U) || i4_estop;
    if (ekf_reset_occurred || pos_lost) {
        frz_kill = true;
    }
    if (_cnt.state == ContactState::CONTACT && (ekf_reset_occurred || pos_lost)) {
        if (ekf_reset_occurred) {
            snap_axial_target();
        }
        start_ramped_unload(false, true,
                            ekf_reset_occurred ? "EKF reset" : (i4_estop ? "I4 estop" : "pos lost"));
    }

    // Guard 1: Force sensor fault / stale mid-flight -> FAULT_HOLD with smooth ramped unload (W1-D P1-3)
    if (!sensor_ok) {
        frz_kill = true;
        _cnt.det_stage1_ms = 0;
        _cnt.det_two_stage = false;
        _cnt.sensor_ok_ms = 0;
        if (_cnt.state != ContactState::FAULT_HOLD) {
            const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
            const bool was_loaded = (_cnt.state == ContactState::CONTACT) ||
                                    (_cnt.f_des > 0.05f) ||
                                    (fabsf(cur_lead) > 0.005f);
            _cnt.state = ContactState::FAULT_HOLD;
            _cnt.overload = false;
            _cnt.unload_retract_allow = false;
            _cnt.unload_to_lost_hold = false;
            _cnt.v_adm = 0.0f;
            _plan.vel_t_ms.x = 0.0f;
            _plan.accel_t_mss.x = 0.0f;
            if (was_loaded) {
                _cnt.unload_ramping = true;
                _cnt.unload_start_f = MAX(_cnt.f_des, 0.1f);
                _cnt.unload_start_lead = cur_lead;
            } else {
                snap_axial_target();
                _cnt.unload_ramping = false;
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
            }
            gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: force sensor fault - hold");
        }
    } else if (_cnt.state == ContactState::FAULT_HOLD) {
        if (_cnt.sensor_ok_ms == 0) {
            _cnt.sensor_ok_ms = MAX(now_ms, 1U);
        }
        if (!_cnt.unload_ramping && int32_t(now_ms - _cnt.sensor_ok_ms) >= 500 && pitch_fwd <= 0.05f) {
            // Always recover via LOST_HOLD so unloaded probe (< f_loss for 200 ms) and centered stick
            // are verified before re-enabling APPROACH (prevents intermittent-fault chatter).
            _cnt.state = ContactState::LOST_HOLD;
            _cnt.touch_ms = 0;
            _cnt.touch_samples = 0;
            _cnt.lost_clear_ms = 0;
            _cnt.sensor_ok_ms = 0;
            gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: sensor recovered");
        }
    }

    // State machine
    _cnt.overload = false;
    _cnt.lead_clamped = false;
    bool detach_retract_cmd = false;

    switch (_cnt.state) {

    case ContactState::APPROACH: {
        _cnt.f_des = 0.0f;
        _cnt.f_ff = 0.0f;
        _cnt.v_adm = 0.0f;
        _cnt.over_ms = 0;
        _cnt.floor_detach_ms = 0;
        update_rate_snapshot_filter(dt);
        const bool auto_enabled = (_auto_en.get() != 0);
        const bool shield_fault = copter.m22_safety_shield.guard_fault_active(now_ms);
        _auto.yaw_rate_rads = 0.0f;
        _auto.pivot_vy_ms = 0.0f;
        _auto.pivot_vz_ms = 0.0f;
        _auto.center_vy_ms = 0.0f;
        _auto.center_vz_ms = 0.0f;

        if (!auto_enabled) {
            if (_auto.latched) {
                _auto.latched = false;
                _auto.dock_frozen = false;
                _auto.align_pause = false;
                copter.tritilt_cancel_align_goto();
            }
            _auto.sub = AutoSubState::STANDBY;
        } else {
            // Sharp backward pitch stick (>50%) immediately exits auto-approach and lets pilot retract
            if (pitch_fwd < -0.50f) {
                if (_auto.latched) {
                    _auto.latched = false;
                    _auto.dock_frozen = false;
                    _auto.align_pause = false;
                    copter.tritilt_cancel_align_goto();
                    gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: auto approach stopped");
                }
                _auto.sub = AutoSubState::STANDBY;
            } else if (!_auto.latched && pitch_fwd > 0.15f && !pos_lost && !shield_fault && sensor_ok) {
                // Pushing pitch stick forward latches autonomous body-X feed + normal/curvature alignment
                _auto.latched = true;
                _auto.dock_frozen = false;
                _auto.align_pause = false;
                _auto.tgt_valid = false;
                _auto.start_pos_ned = pos_act_m;
                _auto.start_pitch_deg = copter._tritilt.pitch_off_deg;
                _auto.start_yaw_rad = psi;
                _auto.tgt_pitch_deg = _auto.start_pitch_deg;
                _auto.tgt_yaw_rad = _auto.start_yaw_rad;
                _auto.sub = AutoSubState::FEED_FAST;
                gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: auto approach started");
            } else if (_auto.latched && (pos_lost || shield_fault || !sensor_ok ||
                       copter._tritilt.state == TriTiltState::State::MANUAL ||
                       copter._tritilt.state == TriTiltState::State::RTZ_WAIT ||
                       copter._tritilt.state == TriTiltState::State::RTZ_ACTIVE)) {
                _auto.latched = false;
                _auto.dock_frozen = false;
                _auto.align_pause = false;
                copter.tritilt_cancel_align_goto();
                _auto.sub = AutoSubState::STANDBY;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: auto approach stopped");
            }
            if (!_auto.latched) {
                _auto.sub = AutoSubState::STANDBY;
            }
        }

        if (!pos_lost &&
            !shield_fault &&
            sensor_ok && f_raw_comp >= f_touch && (pitch_fwd > 0.0f || _auto.latched)) {
            const uint32_t seq = copter.force_sensor.weight_seq();
            if (_cnt.touch_ms == 0) {
                _cnt.touch_ms = MAX(now_ms, 1U);
                _cnt.touch_seq = seq;
                _cnt.touch_samples = 1U;
            } else if (seq != _cnt.touch_seq) {
                _cnt.touch_seq = seq;
                if (_cnt.touch_samples < 255U) {
                    _cnt.touch_samples++;
                }
            }
            if (int32_t(now_ms - _cnt.touch_ms) >= 25 && _cnt.touch_samples >= 2U) {
                // Engage CONTACT bumplessly: discard any approach lead, cancel auto-align and lock attitude!
                snap_axial_target();
                _auto.latched = false;
                _auto.dock_frozen = false;
                _auto.align_pause = false;
                _auto.yaw_rate_rads = 0.0f;
                _auto.sub = AutoSubState::CONTACT;
                copter.tritilt_cancel_align_goto();
                _cnt.state = ContactState::CONTACT;
                _cnt.f_des = constrain_float(_cnt.f_filt, f_min, f_max);
                _cnt.engage_ms = MAX(now_ms, 1U);
                _cnt.loss_ms = 0;
                _cnt.over_ms = 0;
                _cnt.floor_detach_ms = 0;
                _cnt.touch_ms = 0;
                _cnt.touch_samples = 0;
                // T2-1: latch the >= 1 s approach snapshot (tau 0.5 s low-pass), never the impact instant
                release_contact_freeze();
                _cnt.snap_valid = (_snap_filt.time_s >= 1.0f);
                _cnt.snap_z2 = _snap_filt.z2;
                _cnt.snap_i = _snap_filt.i;
                _cnt.det_stage1_ms = 0;
                _cnt.det_two_stage = false;
                _cnt.hr_since_ms = 0;
                _cnt.hr_perp_ms = 0;
                // T2-3: contact-entry heading reference for the +-8 deg yaw-follow band
                _cnt.yaw_entry_rad = attitude_control->get_target_heading_312_rad();
                _cnt.yaw_fol_limited = false;
                _cnt.frz_guard_off = 0;
                _cnt.frz_reset_ms = attitude_control->get_contact_reset_ms();
                _cnt.frz_reset_killed = false;
                _cnt.guard_init = false;
                _cnt.guard_ms[0] = _cnt.guard_ms[1] = _cnt.guard_ms[2] = 0;
                _cnt.guard_psi_ref_rad = ahrs.get_rotation_body_to_ned().to_euler312().z;
                gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: engaged (%.1fN)", (double)f_raw_comp);
            }
        } else {
            _cnt.touch_ms = 0;
            _cnt.touch_samples = 0;
        }
        break;
    }

    case ContactState::CONTACT:
        // T1-5 / T2-2: pilot detach (large pull > 50 %, or gentle pull held 350 ms at F_MIN) never steps
        // the force to zero in one tick any more. Non-emergency detach is two-stage when a pre-contact
        // rate snapshot exists: Stage 1 holds the contact force for <= 0.35 s while ONLY the pitch LESO/I
        // relax back to the snapshot (spin/yaw untouched); Stage 2 ramps the force down at
        // MAX(2 * F_SLEW, 30) N/s with -xT retract allowed. Without a snapshot Stage 2 starts directly.
        // A real wall loss (f_raw < f_loss, below) keeps its immediate one-tick zero.
        if (_cnt.det_stage1_ms == 0) {
            bool pilot_detach = (pitch_fwd < -0.50f);
            if (!pilot_detach && pitch_fwd < -0.05f && _cnt.f_des <= f_min + 0.05f) {
                if (_cnt.floor_detach_ms == 0) {
                    _cnt.floor_detach_ms = MAX(now_ms, 1U);
                }
                pilot_detach = int32_t(now_ms - _cnt.floor_detach_ms) >= 350;
            } else if (!pilot_detach) {
                _cnt.floor_detach_ms = 0;
            }
            if (pilot_detach) {
                _cnt.floor_detach_ms = 0;
                Vector3f z2_now, i_now;
                if (_det_2st.get() != 0 && _cnt.snap_valid && attitude_control->get_rate_observer_snapshot(z2_now, i_now)) {
                    _cnt.det_stage1_ms = MAX(now_ms, 1U);
                    gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detaching (pitch relax)");
                } else {
                    start_ramped_unload(true, false, "detaching", true, false);
                    break;
                }
            }
        }

        // Loss-of-contact guard: surface slipped or vanished while actively commanding push force.
        // Immediately cut forward feedforward and clamp v_adm <= 0 on the VERY FIRST unloaded tick
        // so a vanishing wall/window frame causes ZERO forward shoot-through during debounce;
        // debounce only confirms true loss before latching LOST_HOLD.
        {
            const bool settling = (_cnt.engage_ms != 0 && int32_t(now_ms - _cnt.engage_ms) < 600);
            const uint32_t eff_loss_ms = settling ? MAX(loss_ms_cfg, 250U) : loss_ms_cfg;
            if (_cnt.f_des >= f_touch && f_raw_comp < f_loss) {
                frz_kill = true;
                _cnt.det_stage1_ms = 0;
                _cnt.f_ff = 0.0f;
                _cnt.v_adm = 0.0f;
                _cnt.over_ms = 0;
                if (_cnt.loss_ms == 0) {
                    _cnt.loss_ms = MAX(now_ms, 1U);
                }
                if (int32_t(now_ms - _cnt.loss_ms) >= (int32_t)eff_loss_ms) {
                    snap_axial_target();
                    _cnt.f_des = 0.0f;
                    _cnt.f_ff = 0.0f;
                    _cnt.loss_ms = 0;
                    _cnt.over_ms = 0;
                    _cnt.floor_detach_ms = 0;
                    if (pitch_fwd < -0.05f) {
                        // Pilot intentionally pulled back and unloaded off the wall -> smooth DETACH
                        _cnt.state = ContactState::DETACH;
                        _cnt.unload_ramping = false;
                        _cnt.unload_retract_allow = false;
                        _cnt.unload_to_lost_hold = false;
                        _cnt.detach_clear_ms = 0;
                        gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detaching");
                    } else {
                        _cnt.state = ContactState::LOST_HOLD;
                        _cnt.lost_clear_ms = 0;
                        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: lost! Center pitch stick");
                    }
                    break;
                }
                // Hold without forward push while waiting for re-contact or loss timeout
                const float cur_lead_now = (pos_ned_m - pos_act_m).tofloat() * xT;
                if (cur_lead_now > 0.0f) {
                    pos_ned_m -= (xT * cur_lead_now).topostype();
                }
                break;
            } else {
                _cnt.loss_ms = 0;
            }
        }

        // Two-tier overload guard with hysteresis (0.90 * f_over release threshold):
        //   1. Instant hardware protection: zero feedforward immediately, back off f_des toward
        //      <= 0.5*f_max (preventing recovery kick), and actively yield backward on ANY peak > f_over.
        //   2. Hysteresis prevents 1 noisy sample <= f_over from resetting the 200 ms latch timer.
        //   3. Brief (<200 ms) impact spikes yield smoothly and resume force control; sustained
        //      overload (>=200 ms above 0.90*f_over) or extreme impact (>1.5*f_over) latches LOST_HOLD.
        if ((f_raw_comp > f_over) || (_cnt.over_ms != 0 && f_raw_comp > 0.90f * f_over)) {
            frz_kill = true;
            _cnt.det_stage1_ms = 0;
            _cnt.overload = true;
            _cnt.f_ff = 0.0f;
            const float f_backoff = MAX(f_min, 0.5f * f_max);
            _cnt.f_des = MIN(_cnt.f_des, f_backoff);
            if (_cnt.over_ms == 0) {
                _cnt.over_ms = MAX(now_ms, 1U);
            }
            const bool extreme_over = (f_raw_comp > 1.5f * f_over);
            const bool sustained_over = (int32_t(now_ms - _cnt.over_ms) >= 200);
            if (extreme_over || sustained_over) {
                snap_axial_target();
                _cnt.state = ContactState::LOST_HOLD;
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.lost_clear_ms = 0;
                _cnt.loss_ms = 0;
                _cnt.over_ms = 0;
                _cnt.warn_overload_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: overload %.1fN! Center stick", (double)f_raw_comp);
                break;
            }
            if (int32_t(now_ms - _cnt.warn_overload_ms) >= 1000) {
                _cnt.warn_overload_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: peak %.1fN yielding", (double)f_raw_comp);
            }
            const float f_err = -_cnt.f_filt;
            const float a_adm = (f_err - adm_d * _cnt.v_adm) / adm_m;
            _cnt.v_adm = constrain_float(_cnt.v_adm + a_adm * dt, -v_adm_max, 0.0f);
            break;
        } else {
            _cnt.over_ms = 0;
        }

        {
            // Rate-controlled contact force (human-ergonomic, matching AltHold throttle feel):
            //   pitch_fwd > 0 (push forward):        smoothly increase F_des up to f_max
            //   pitch_fwd == 0 (centered):           HOLD current F_des hands-free
            //   -0.50 <= pitch_fwd < 0 (gentle back): smoothly decrease F_des down to f_min
            //   pitch_fwd < -0.50 (large pull back): handled above -> immediate DETACH & retreat
            const float f_cmd_rate = constrain_float(0.5f * f_slew, 1.0f, 4.0f);
            const float f_des_prev = _cnt.f_des;
            if (_cnt.det_stage1_ms != 0) {
                // T2-2 Stage 1: hold the current contact force while pitch relaxes to the snapshot
                _cnt.f_des = constrain_float(_cnt.f_des, f_min, f_max);
            } else if (fabsf(pitch_fwd) > 0.0f) {
                _cnt.f_des = constrain_float(_cnt.f_des + pitch_fwd * f_cmd_rate * dt, f_min, f_max);
            } else {
                _cnt.f_des = constrain_float(_cnt.f_des, f_min, f_max);
            }

            // T1-2 allocator headroom interlock
            _cnt.hr_flags = 0;
            const AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
            const AP_MotorsTri_M22::ContactHeadroom hr = (m22 != nullptr) ? m22->get_contact_headroom()
                                                                           : AP_MotorsTri_M22::ContactHeadroom{};
            _cnt.front_max_T = hr.valid ? hr.front_max_T : 0.0f;
            if (_hr_en.get() != 0 && hr.valid) {
                _cnt.hr_flags |= (1U << 4);
                // Front thresholds 0.90 / 0.87 (R3, SITL S6 +90 deg: 0.92 / 0.88 left 21 % of the push above 1890 us)
                constexpr float HR_FRONT_TRIG = 0.90f;
                constexpr float HR_FRONT_CLEAR = 0.87f;
                constexpr uint32_t HR_HOLD_MS = 50U;
                constexpr uint32_t HR_BACKOFF_MS = 200U;
                const bool trig = (hr.front_max_T > HR_FRONT_TRIG) || (hr.s_par < 0.98f) || (hr.s_perp < 0.999f);
                const bool clear = (hr.front_max_T < HR_FRONT_CLEAR) && (hr.s_par >= 0.99f) && (hr.s_perp >= 0.999f);
                if (trig && _cnt.hr_since_ms == 0) {
                    _cnt.hr_since_ms = MAX(now_ms, 1U);
                } else if (clear) {
                    _cnt.hr_since_ms = 0;
                }
                if (_cnt.hr_since_ms != 0) {
                    _cnt.hr_flags |= (1U << 0);
                    const uint32_t hr_age = now_ms - _cnt.hr_since_ms;
                    if (hr_age >= HR_HOLD_MS) {
                        _cnt.hr_flags |= (1U << 1);
                        _cnt.f_des = MIN(_cnt.f_des, MAX(f_des_prev, f_min));
                        if (now_ms - _cnt.hr_warn_ms >= 1000U) {
                            _cnt.hr_warn_ms = now_ms;
                            gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: motor headroom %.2f/%.2f/%.3f - hold force",
                                            (double)hr.front_max_T, (double)hr.s_par, (double)hr.s_perp);
                        }
                    }
                    if (hr_age >= HR_BACKOFF_MS) {
                        _cnt.hr_flags |= (1U << 2);
                        _cnt.f_des = MAX(f_min, MIN(_cnt.f_des, f_des_prev - 2.0f * dt));
                    }
                }
                if (hr.s_perp < 0.95f) {
                    if (_cnt.hr_perp_ms == 0) {
                        _cnt.hr_perp_ms = MAX(now_ms, 1U);
                    }
                    if (now_ms - _cnt.hr_perp_ms >= 100U) {
                        _cnt.hr_flags |= (1U << 3);
                        _cnt.hr_perp_ms = 0;
                        start_ramped_unload(false, true, "headroom");
                        break;
                    }
                } else {
                    _cnt.hr_perp_ms = 0;
                }
            } else {
                _cnt.hr_since_ms = 0;
                _cnt.hr_perp_ms = 0;
            }

            // T2-2 Stage 1 completion: 0.35 s, or earlier once pitch z2/I are already back at the snapshot
            if (_cnt.det_stage1_ms != 0) {
                const uint32_t st1_age = now_ms - _cnt.det_stage1_ms;
                Vector3f z2_now, i_now;
                const bool obs_ok = attitude_control->get_rate_observer_snapshot(z2_now, i_now);
                const bool settled = obs_ok && st1_age >= 40U &&
                                     fabsf(z2_now.y - _cnt.snap_z2.y) < 0.10f &&
                                     fabsf(i_now.y - _cnt.snap_i.y) < 0.005f;
                if (!obs_ok || settled || st1_age >= 350U) {
                    start_ramped_unload(true, false, "detaching", true, obs_ok);
                    break;
                }
            }
            // Smooth bumpless feedforward ramp (2*f_slew) so recovery from impact yield/loss-debounce/engage never kicks the probe.
            const float f_ff_tgt = ff_gain * _cnt.f_des;
            const float dff_max = MAX(2.0f * f_slew, 16.0f) * dt;
            _cnt.f_ff += constrain_float(f_ff_tgt - _cnt.f_ff, -dff_max, dff_max);
        }

        // 1D axial velocity-admittance along xT: M_v * dv/dt + D_v * v = F_des - F_filt
        // Note: negative admittance retreat is NEVER hard-blocked at -lead_back_soft so moving walls
        // or 6..12 N over-compression can always yield freely up to -lead_max!
        {
            const float f_err = _cnt.f_des - _cnt.f_filt;
            const float a_adm = (f_err - adm_d * _cnt.v_adm) / adm_m;
            _cnt.v_adm = constrain_float(_cnt.v_adm + a_adm * dt, -v_adm_max, v_adm_max);
            // During the initial 300 ms impact-absorption window, suppress mild negative recoil
            // ONLY while force stays safely <= f_max and pilot is not pulling back; if force exceeds
            // f_max or pilot pulls back, allow immediate backing off!
            if (!_cnt.overload && pitch_fwd >= 0.0f && f_raw_comp <= f_max && _cnt.f_filt <= f_max &&
                _cnt.engage_ms != 0 && int32_t(now_ms - _cnt.engage_ms) < 300) {
                _cnt.v_adm = MAX(_cnt.v_adm, 0.0f);
            }
        }
        break;

    case ContactState::DETACH:
        _cnt.v_adm = 0.0f;
        _snap_filt.time_s = 0.0f;
        if (ekf_reset_occurred) {
            _cnt.unload_retract_allow = false;
        }
        if (_cnt.unload_ramping) {
            // Smooth controlled force ramp down at max(2*f_slew, 30 N/s) -> ZERO 1-tick force step! (AGY Redline #9)
            const float unload_rate = MAX(2.0f * f_slew, 30.0f);
            _cnt.f_des = MAX(0.0f, _cnt.f_des - unload_rate * dt);
            _cnt.f_ff = ff_gain * _cnt.f_des;
            // Decay axial lead_m proportionally with f_des so stored position spring unwinds smoothly without jump
            const float frac = constrain_float(_cnt.f_des / MAX(_cnt.unload_start_f, 0.1f), 0.0f, 1.0f);
            const float target_lead = _cnt.unload_start_lead * frac;
            const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
            if (_cnt.unload_retract_allow && !_cnt.unload_to_lost_hold) {
                // Pilot detach: only bleed stored positive lead; never pull the target forward against a pilot retreat
                const float lead_cap = MAX(target_lead, 0.0f);
                if (cur_lead > lead_cap) {
                    pos_ned_m -= (xT * (cur_lead - lead_cap)).topostype();
                }
            } else if (fabsf(cur_lead) > fabsf(target_lead)) {
                // Symmetric axial lead decay for both positive and negative unload_start_lead (Final-D P2-03)
                pos_ned_m -= (xT * (cur_lead - target_lead)).topostype();
            }
            if (_cnt.f_des <= 0.05f) {
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.unload_ramping = false;
                // T2-2: unload finished -> release every frozen axis on this tick
                _cnt.det_two_stage = false;
                _cnt.unload_retract_origin_ned = pos_act_m;
                _cnt.unload_retract_start_ms = MAX(now_ms, 1U);
                if ((!_cnt.unload_retract_allow || pos_lost || ekf_reset_occurred) && _cnt.unload_to_lost_hold) {
                    _cnt.unload_retract_allow = false;
                    snap_axial_target();
                    _cnt.state = ContactState::LOST_HOLD;
                    _cnt.lost_clear_ms = 0;
                    break;
                }
            }
        } else {
            _cnt.f_des = 0.0f;
            _cnt.f_ff = 0.0f;
            // Bounded safe -xT retract (<= 0.12 m, -0.15 m/s via 3D shaper, <= 1.5 s timeout, aborts live on pos_lost/EKF reset)
            if (_cnt.unload_retract_allow) {
                const float retracted_m = -((pos_act_m - _cnt.unload_retract_origin_ned).tofloat() * xT);
                const bool retract_timed_out = (_cnt.unload_retract_start_ms != 0U) &&
                                               (int32_t(now_ms - _cnt.unload_retract_start_ms) >= 1500);
                if (!pos_lost && !ekf_reset_occurred && !retract_timed_out && retracted_m < 0.12f && (!sensor_ok || f_raw_comp >= f_loss)) {
                    detach_retract_cmd = true;
                } else {
                    _cnt.unload_retract_allow = false;
                    if (_cnt.unload_to_lost_hold) {
                        snap_axial_target();
                        _cnt.state = ContactState::LOST_HOLD;
                        _cnt.lost_clear_ms = 0;
                        break;
                    }
                }
            }
        }
        if (!_cnt.unload_ramping && !_cnt.unload_retract_allow && pos_lost) {
            snap_axial_target();
            _cnt.state = ContactState::LOST_HOLD;
            _cnt.lost_clear_ms = 0;
            _cnt.detach_clear_ms = 0;
            break;
        }
        if (!_cnt.unload_ramping && !_cnt.unload_retract_allow && sensor_ok && f_raw_comp < f_loss) {
            if (_cnt.detach_clear_ms == 0) {
                _cnt.detach_clear_ms = MAX(now_ms, 1U);
            }
            if (int32_t(now_ms - _cnt.detach_clear_ms) >= 150 && pitch_fwd >= -0.05f) {
                _cnt.state = ContactState::APPROACH;
                _cnt.touch_ms = 0;
                _cnt.detach_clear_ms = 0;
                gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: detached");
            }
        } else {
            _cnt.detach_clear_ms = 0;
        }
        break;

    case ContactState::LOST_HOLD:
        _cnt.f_des = 0.0f;
        _cnt.f_ff = 0.0f;
        _cnt.v_adm = 0.0f;
        _cnt.over_ms = 0;
        _snap_filt.time_s = 0.0f;
        // REAUDIT-2 P0-1 & P1-3: Block re-arming APPROACH while pos_lost, shield fault,
        // probe still loaded, or forward stick (> 0). Never perform blind autonomous -xT retract in
        // LOST_HOLD without rear obstacle clearance; pilot pull-back is always permitted and prompts
        // clearly if residual load remains while stick is centered.
        if (!pos_lost &&
            !copter.m22_safety_shield.guard_fault_active(now_ms) &&
            pitch_fwd <= 0.05f) {
            if (!sensor_ok || f_raw_comp < f_loss) {
                if (_cnt.lost_clear_ms == 0) {
                    _cnt.lost_clear_ms = MAX(now_ms, 1U);
                }
                if (int32_t(now_ms - _cnt.lost_clear_ms) >= 150) {
                    _cnt.state = ContactState::APPROACH;
                    _cnt.touch_ms = 0;
                    _cnt.lost_clear_ms = 0;
                    gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: ready");
                }
            } else {
                _cnt.lost_clear_ms = 0;
                if (int32_t(now_ms - _cnt.warn_lost_load_ms) >= 2000) {
                    _cnt.warn_lost_load_ms = now_ms;
                    gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: loaded %.1fN - pull back to clear", (double)f_raw_comp);
                }
            }
        } else {
            _cnt.lost_clear_ms = 0;
            if (pitch_fwd > 0.05f && int32_t(now_ms - _cnt.warn_lost_stick_ms) >= 2000) {
                _cnt.warn_lost_stick_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: release pitch stick to reset");
            }
        }
        break;

    case ContactState::FAULT_HOLD:
        _cnt.v_adm = 0.0f;
        _snap_filt.time_s = 0.0f;
        if (_cnt.unload_ramping) {
            const float unload_rate = MAX(2.0f * f_slew, 30.0f);
            _cnt.f_des = MAX(0.0f, _cnt.f_des - unload_rate * dt);
            _cnt.f_ff = ff_gain * _cnt.f_des;
            const float frac = constrain_float(_cnt.f_des / MAX(_cnt.unload_start_f, 0.1f), 0.0f, 1.0f);
            const float target_lead = _cnt.unload_start_lead * frac;
            const float cur_lead = (pos_ned_m - pos_act_m).tofloat() * xT;
            if (fabsf(cur_lead) > fabsf(target_lead)) {
                pos_ned_m -= (xT * (cur_lead - target_lead)).topostype();
            }
            if (_cnt.f_des <= 0.05f) {
                snap_axial_target();
                _cnt.f_des = 0.0f;
                _cnt.f_ff = 0.0f;
                _cnt.unload_ramping = false;
            }
        } else {
            _cnt.f_des = 0.0f;
            _cnt.f_ff = 0.0f;
        }
        break;
    }

    bool in_contact = (_cnt.state == ContactState::CONTACT);

    // Update sub-state for non-APPROACH FSM states
    if (_cnt.state == ContactState::CONTACT) {
        _auto.sub = AutoSubState::CONTACT;
    } else if (_cnt.state == ContactState::DETACH) {
        _auto.sub = AutoSubState::DETACH;
    } else if (_cnt.state == ContactState::LOST_HOLD || _cnt.state == ContactState::FAULT_HOLD) {
        _auto.sub = AutoSubState::HOLD_SAFE;
    }

    // Build pilot tangential & free-flight axial velocity command in T frame
    const float tang_lim = in_contact ? (0.5f * v_tang) : v_tang;
    float v_z_cmd = constrain_float(climb_rate_ms, -tang_lim, tang_lim);
    float v_y_cmd = roll_right * tang_lim;

    float v_x_cmd = 0.0f;
    if (!in_contact) {
        if (_cnt.state == ContactState::APPROACH) {
            if (_auto.latched && pitch_fwd >= -0.50f) {
                const float v_fast = constrain_float(_v_fast.get(), 0.03f, 0.30f);
                const float v_fine = constrain_float(_v_fine.get(), 0.02f, v_fast);
                const float d_slow = constrain_float(_d_slow.get(), 0.25f, 1.20f);
                const float d_freeze = constrain_float(_d_freeze.get(), 0.15f, MIN(0.50f, d_slow));
                const float aln_rate = constrain_float(_aln_rate.get(), 1.0f, 10.0f);

                const float travel_m = (pos_act_m - _auto.start_pos_ned).tofloat() * xT;
                M22SafetyShield::ProbeTargetAlignView pt {};
                copter.m22_safety_shield.get_probe_target_for_align(now_ms, pt);

                float v_auto = 0.0f;
                if (travel_m > 2.5f) {
                    v_auto = 0.0f;
                    copter.tritilt_cancel_align_goto();
                    _auto.sub = AutoSubState::STANDBY;
                    if (int32_t(now_ms - _auto.warn_ms) >= 2000) {
                        _auto.warn_ms = now_ms;
                        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: auto approach max travel");
                    }
                } else if (pt.fresh && pt.valid) {
                    const bool is_pipe = (pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::CYLINDER));
                    const bool pipe_too_thin = is_pipe && pt.curv_valid && (fabsf(pt.k1_inv_m) > 20.0f);
                    if (pipe_too_thin) {
                        v_auto = 0.0f;
                        copter.tritilt_cancel_align_goto();
                        _auto.sub = AutoSubState::ALIGNING;
                        if (int32_t(now_ms - _auto.warn_ms) >= 2000) {
                            _auto.warn_ms = now_ms;
                            gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: pipe too thin");
                        }
                    } else {
                        const float cur_pit = copter._tritilt.pitch_off_deg;
                        if (!_auto.tgt_valid || pt.seq != _auto.last_pt_seq) {
                            _auto.tgt_valid = true;
                            _auto.last_pt_seq = pt.seq;
                            const float dth_pkt_deg = degrees(pt.dth_rad);
                            _auto.tgt_pitch_deg = constrain_float(cur_pit + dth_pkt_deg,
                                                                  _auto.start_pitch_deg - 20.0f,
                                                                  _auto.start_pitch_deg + 20.0f);
                            const float yaw_delta_from_start = constrain_float(
                                wrap_PI((psi + pt.dpsi_rad) - _auto.start_yaw_rad),
                                -radians(20.0f), radians(20.0f));
                            _auto.tgt_yaw_rad = wrap_PI(_auto.start_yaw_rad + yaw_delta_from_start);
                        }
                        const float rem_pit_deg = _auto.tgt_pitch_deg - cur_pit;
                        const float rem_yaw_rad = wrap_PI(_auto.tgt_yaw_rad - psi);
                        const float rem_yaw_deg = degrees(rem_yaw_rad);
                        const float L_eff = constrain_float(0.68f + MAX(pt.d_plane_m, 0.0f), 0.68f, 2.2f);
                        const float opt_lever = (pt.curv_valid && isfinite(pt.k1_inv_m))
                            ? constrain_float(1.0f + L_eff * fabsf(pt.k1_inv_m), 1.0f, 20.0f) : 1.0f;
                        const bool pipe_hold_rot = is_pipe && pt.cyl_off_valid && (opt_lever > 3.0f);
                        const bool lock_pit_for_pipe = pipe_hold_rot && !pt.cyl_allow_yaw;
                        const bool lock_yaw_for_pipe = pipe_hold_rot && pt.cyl_allow_yaw;
                        // For small pipes, circumferential incidence is controlled by lateral centering (lat_m),
                        // so only non-locked rotation axes gate angular pause/freeze.
                        const float err_deg = norm(lock_pit_for_pipe ? 0.0f : rem_pit_deg,
                                                   lock_yaw_for_pipe ? 0.0f : rem_yaw_deg);
                        const float lat_m = (is_pipe && pt.cyl_off_valid) ? norm(pt.cyl_off_y_m, pt.cyl_off_z_m) : 0.0f;

                        // Below D_FREEZE, freeze attitude for clean straight final docking
                        if (!_auto.dock_frozen && isfinite(pt.d_plane_m) && pt.d_plane_m <= d_freeze &&
                            ((err_deg <= 3.0f && lat_m <= 0.020f) || pt.d_plane_m <= 0.18f)) {
                            _auto.dock_frozen = true;
                            _auto.align_pause = false;
                            copter.tritilt_cancel_align_goto();
                            gcs().send_text(MAV_SEVERITY_INFO, "M22 Contact: final dock (attitude locked)");
                        }

                        if (_auto.dock_frozen) {
                            _auto.sub = AutoSubState::FINAL_DOCK;
                            v_auto = v_fine;
                            // Attitude stays frozen, but keep gentle lateral pipe centering against wind/tether
                            // until the last 8 cm so small pipes stay centered on the crown at touchdown.
                            if (is_pipe && pt.cyl_off_valid && pt.d_plane_m > 0.08f) {
                                _auto.center_vy_ms = (fabsf(pt.cyl_off_y_m) > 0.004f)
                                    ? constrain_float(pt.cyl_off_y_m * 1.0f, -0.06f, 0.06f) : 0.0f;
                                _auto.center_vz_ms = (fabsf(pt.cyl_off_z_m) > 0.004f)
                                    ? constrain_float(-pt.cyl_off_z_m * 1.0f, -0.06f, 0.06f) : 0.0f;
                            }
                        } else {
                            if (err_deg > 5.0f || lat_m > 0.04f) {
                                _auto.align_pause = true;
                            } else if (err_deg < 2.0f && lat_m < 0.02f) {
                                _auto.align_pause = false;
                            }

                            const float base_rate_lim = (pt.d_plane_m <= d_slow) ? MIN(aln_rate, 2.5f) : aln_rate;
                            const float kp_ang = 1.5f / opt_lever;
                            const float rate_lim = constrain_float(base_rate_lim / sqrtf(opt_lever), 0.6f, base_rate_lim);
                            const float pivot_scale = (is_pipe && pt.cyl_off_valid)
                                ? constrain_float(1.0f / opt_lever, 0.0f, 1.0f) : 1.0f;

                            // 1) Internal FCU pitch alignment (latched per DATA64 seq, bounded +-20 deg)
                            if (!lock_pit_for_pipe && fabsf(rem_pit_deg) > 0.5f) {
                                const float cmd_rate = constrain_float(fabsf(rem_pit_deg) * kp_ang, 0.4f, rate_lim);
                                copter.tritilt_request_align_goto(_auto.tgt_pitch_deg, cmd_rate);
                            } else {
                                copter.tritilt_cancel_align_goto();
                            }
                            // 2) Internal FCU yaw alignment (latched per DATA64 seq, bounded +-20 deg)
                            if (!lock_yaw_for_pipe && fabsf(rem_yaw_deg) > 0.5f) {
                                _auto.yaw_rate_rads = constrain_float(rem_yaw_rad * kp_ang, -radians(rate_lim), radians(rate_lim));
                            }
                            // 3) Aim-point pivot compensation in T_FRU: v_y = -L*cos(th)*w_yaw, v_z = -L*w_pit
                            const float w_pit = radians(copter.tritilt_last_pitch_rate_dps());
                            _auto.pivot_vy_ms = constrain_float(-pivot_scale * L_eff * cosf(th) * _auto.yaw_rate_rads, -0.18f, 0.18f);
                            _auto.pivot_vz_ms = constrain_float(-pivot_scale * L_eff * w_pit, -0.18f, 0.18f);
                            // 4) Pipe lateral centering in T_FRU (+y_FRU = +y_FRD, +z_FRU = -z_FRD)
                            if (is_pipe && pt.cyl_off_valid) {
                                _auto.center_vy_ms = (fabsf(pt.cyl_off_y_m) > 0.004f)
                                    ? constrain_float(pt.cyl_off_y_m * 1.2f, -0.12f, 0.12f) : 0.0f;
                                _auto.center_vz_ms = (fabsf(pt.cyl_off_z_m) > 0.004f)
                                    ? constrain_float(-pt.cyl_off_z_m * 1.2f, -0.12f, 0.12f) : 0.0f;
                            }

                            if (_auto.align_pause) {
                                _auto.sub = AutoSubState::ALIGNING;
                                v_auto = 0.0f;
                            } else if (pt.d_plane_m <= d_slow) {
                                _auto.sub = AutoSubState::FEED_FINE;
                                v_auto = v_fine;
                            } else {
                                _auto.sub = AutoSubState::FEED_FAST;
                                v_auto = v_fast;
                            }
                        }
                    }
                } else if (pt.fresh &&
                           (pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::EDGE) ||
                            pt.cls == uint8_t(M22ShieldMath::ProbeTargetClass::CLUTTER)) &&
                           (pt.d_plane_m < 0.65f || pt.d_core_m < 0.65f)) {
                    // Do not blindly press into an edge/step/clutter at close range
                    v_auto = 0.0f;
                    copter.tritilt_cancel_align_goto();
                    _auto.sub = AutoSubState::ALIGNING;
                    if (int32_t(now_ms - _auto.warn_ms) >= 2000) {
                        _auto.warn_ms = now_ms;
                        gcs().send_text(MAV_SEVERITY_WARNING, "M22 Contact: waiting valid target");
                    }
                } else if (_auto.dock_frozen) {
                    _auto.sub = AutoSubState::FINAL_DOCK;
                    v_auto = v_fine;
                } else {
                    // Target not yet inside ROI (>1.5 m): feed slowly at V_FAST without rotating attitude
                    _auto.sub = AutoSubState::FEED_FAST;
                    v_auto = v_fast;
                }

                float app_scale = 1.0f;
                if (sensor_ok && f_raw_comp > 0.30f * f_touch) {
                    app_scale = constrain_float((f_touch - f_raw_comp) / MAX(0.70f * f_touch, 0.05f), 0.20f, 1.0f);
                }
                v_x_cmd = (pitch_fwd < 0.0f) ? (pitch_fwd * (2.0f * v_app)) : (v_auto * app_scale);
                v_y_cmd = constrain_float(v_y_cmd + _auto.pivot_vy_ms + _auto.center_vy_ms, -tang_lim, tang_lim);
                v_z_cmd = constrain_float(v_z_cmd + _auto.pivot_vz_ms + _auto.center_vz_ms, -tang_lim, tang_lim);
            } else if (pitch_fwd >= 0.0f) {
                float app_scale = 1.0f;
                // Pre-contact cushion during approach so the probe kisses the surface softly without overshoot
                if (sensor_ok && f_raw_comp > 0.30f * f_touch) {
                    app_scale = constrain_float((f_touch - f_raw_comp) / MAX(0.70f * f_touch, 0.05f), 0.20f, 1.0f);
                }
                v_x_cmd = pitch_fwd * v_app * app_scale;
            } else {
                v_x_cmd = pitch_fwd * (2.0f * v_app);
            }
        } else {
            // DETACH, LOST_HOLD, FAULT_HOLD: block forward approach, allow immediate retreat (and feed bounded -xT retract into shaper)
            v_x_cmd = MIN(pitch_fwd, 0.0f) * (2.0f * v_app);
            if (detach_retract_cmd) {
                v_x_cmd = MIN(v_x_cmd, -0.15f);
            }
        }
    }

    Vector3f vel_cmd {v_x_cmd, v_y_cmd, v_z_cmd};
    // Keep NED vertical component inside pilot climb/descent limits
    const float up_ms = -(R * vel_cmd).z;
    float k_vert = 1.0f;
    if (up_ms > get_pilot_speed_up_ms() && is_positive(up_ms)) {
        k_vert = get_pilot_speed_up_ms() / up_ms;
    } else if (-up_ms > get_pilot_speed_dn_ms() && is_positive(-up_ms)) {
        k_vert = get_pilot_speed_dn_ms() / -up_ms;
    }
    vel_cmd *= k_vert;

    // Jerk-limited shaping for free-flight axes (all 3 axes when not in contact; Y/Z_T only during CONTACT)
    const float acc = MAX(MIN(loiter_nav->get_accel_max_NE_mss(), get_pilot_accel_D_mss()), 0.1f);
    const float jerk = MAX(copter._tritilt.bf_jerk.get(), 0.5f);
    if (in_contact) {
        Vector2f vel_err_yz {vel_cmd.y - _plan.vel_t_ms.y, vel_cmd.z - _plan.vel_t_ms.z};
        const float err_len = vel_err_yz.length();
        Vector2f acc_tgt_yz;
        if (is_positive(err_len)) {
            const float a = MIN(sqrt_controller(err_len, jerk / acc, jerk, dt), acc);
            acc_tgt_yz = vel_err_yz * (a / err_len);
        }
        Vector2f acc_cur_yz {_plan.accel_t_mss.y, _plan.accel_t_mss.z};
        Vector2f acc_step = acc_tgt_yz - acc_cur_yz;
        const float step_len = acc_step.length();
        if (step_len > jerk * dt) {
            acc_step *= (jerk * dt) / step_len;
        }
        acc_cur_yz += acc_step;
        _plan.accel_t_mss.x = 0.0f;
        _plan.accel_t_mss.y = acc_cur_yz.x;
        _plan.accel_t_mss.z = acc_cur_yz.y;
        _plan.vel_t_ms.x = _cnt.v_adm;
        _plan.vel_t_ms.y += _plan.accel_t_mss.y * dt;
        _plan.vel_t_ms.z += _plan.accel_t_mss.z * dt;
    } else {
        const Vector3f vel_err = vel_cmd - _plan.vel_t_ms;
        const float err_len = vel_err.length();
        Vector3f accel_target;
        if (is_positive(err_len)) {
            const float a = MIN(sqrt_controller(err_len, jerk / acc, jerk, dt), acc);
            accel_target = vel_err * (a / err_len);
        }
        Vector3f accel_step = accel_target - _plan.accel_t_mss;
        const float step_len = accel_step.length();
        if (step_len > jerk * dt) {
            accel_step *= (jerk * dt) / step_len;
        }
        _plan.accel_t_mss += accel_step;
        _plan.vel_t_ms += _plan.accel_t_mss * dt;
    }

    // Minimum height floor when tilted (same safety envelope as ModeTiltPos),
    // while allowing bounded +90 deg DETACH peel-off along -xT so overhead contact never pins at HMIN.
    // T1-4: HMIN is checked against the airframe lowest point, not the CG. h_low = h_cg - extra_drop where
    // extra_drop = max(0, z_low - 0.22 m) from the rear rotor disc, front rotors and landing gear (probe tip
    // excluded: it is the element meant to touch the surface at -90 deg). At 0 deg extra_drop = 0, so the
    // existing TTLT_BF_HMIN = 0.60 semantics are unchanged; at +90 deg the tail-rotor disc adds ~0.44 m.
    const float hmin = copter._tritilt.bf_hmin;
    const bool hmin_active = is_positive(hmin) && fabsf(th) > radians(5.0f);
    _plan.hmin_extra_m = M22Route2::hmin_extra_drop_m(ahrs.get_rotation_body_to_ned());
    float h_target = 0.0f;
    float h_low = 0.0f;
    if (hmin_active) {
        float est_d_home;
        ahrs.get_relative_position_D_home(est_d_home);
        const float origin_to_home_d = pos_act_m.z - est_d_home;
        h_target = -(float)(pos_ned_m.z - origin_to_home_d);
        h_low = h_target - _plan.hmin_extra_m;
        const Vector3f down_t = Rt * down;
        const float v_down = _plan.vel_t_ms * down_t;
        const float kp = 2.0f;
        float v_down_max = sqrt_controller(MAX(h_low - hmin, 0.0f), kp, acc, 0.0f);
        const bool detach_peel_allow = (_cnt.state == ContactState::DETACH) &&
                                       (detach_retract_cmd || (sensor_ok && f_raw_comp >= f_loss)) &&
                                       (sth > 0.0f) && (h_low > 0.20f);
        if (detach_peel_allow) {
            v_down_max = MAX(v_down_max, 0.20f * sth);
        }
        if (v_down > v_down_max) {
            _plan.vel_t_ms -= down_t * (v_down - v_down_max);
            if (in_contact) {
                _cnt.v_adm = _plan.vel_t_ms.x;
            }
            const float a_down = _plan.accel_t_mss * down_t;
            const float a_down_max = -MIN(kp * v_down_max, acc);
            if (a_down > a_down_max) {
                _plan.accel_t_mss -= down_t * (a_down - a_down_max);
            }
            if (!_plan.clamp_reported && h_low < hmin + 0.1f) {
                _plan.clamp_reported = true;
                gcs().send_text(MAV_SEVERITY_WARNING, "M22: TiltContact at TTLT_BF_HMIN %.2fm (+%.2fm low point)",
                                (double)hmin, (double)_plan.hmin_extra_m);
            }
        } else if (h_low > hmin + 0.3f) {
            _plan.clamp_reported = false;
        }
    }

    // Track-3 M22SafetyShield post-shaper projection + Mode 30 CONTACT hard-intrusion / GUARD_LOST ramped unload
    {
        const bool is_approach = (_cnt.state == ContactState::APPROACH);
        const bool is_unloading_pre = (_cnt.state == ContactState::DETACH || _cnt.state == ContactState::FAULT_HOLD) && _cnt.unload_ramping;
        const auto sact = copter.m22_safety_shield.apply_shield(
            R, xT, pos_act_m, pos_ned_m, _plan.vel_t_ms, _plan.accel_t_mss, is_approach, in_contact, is_unloading_pre);
        if (in_contact) {
            _cnt.v_adm = _plan.vel_t_ms.x;
            if (sact.enabled && (sact.hard_intrusion || sact.guard_lost)) {
                const bool allow_ret = sact.hard_intrusion && !sact.guard_lost && !pos_lost && sact.rear_clear;
                start_ramped_unload(allow_ret, true, sact.hard_intrusion ? "guard intrusion" : "guard lost");
                in_contact = false;
            }
        }
    }

    const bool contact_or_unloading = in_contact || _cnt.unload_ramping;
    // Virtual target velocity (drives pos_ned_m; includes axial admittance v_adm in CONTACT)
    const Vector3f vel_ned_pos = R * _plan.vel_t_ms;
    // Inner velocity-loop feedforward: zero axial velocity feedforward during CONTACT and unload_ramping
    // so the 400 Hz velocity controller acts as a passive damper during smooth force ramp-down (AGY Redline #9).
    const Vector3f vel_t_ctrl {contact_or_unloading ? 0.0f : _plan.vel_t_ms.x, _plan.vel_t_ms.y, _plan.vel_t_ms.z};
    const Vector3f vel_ned = R * vel_t_ctrl;
    Vector3f accel_ned = R * _plan.accel_t_mss;

    // Horizontal aerodynamic drag feedforward
    const float drag = loiter_nav->get_m22_drag();
    const Vector2f accel_drag_ne = vel_ned.xy() * drag;
    accel_ned.xy() += accel_drag_ne;

    // Rotating frame Coriolis term (yaw stick or tilting in approach)
    const float psi_rate = wrap_PI(psi - _plan.psi_rad) / dt;
    const float th_rate = (th - _plan.th_rad) / dt;
    _plan.psi_rad = psi;
    _plan.th_rad = th;
    if (fabsf(psi_rate) < radians(360.0f) && fabsf(th_rate) < radians(90.0f)) {
        accel_ned += (down * psi_rate + right * th_rate) % vel_ned;
    }

    // Motion vertical feedforward (does NOT include axial contact force yet)
    const float jerk_d = constrain_float((accel_ned.z - _plan.accel_d_mss) / dt, -jerk, jerk);
    _plan.accel_d_mss = accel_ned.z;
    _plan.jerk_d_msss += (jerk_d - _plan.jerk_d_msss) * calc_lowpass_alpha_dt(dt, 5.0f);
    const float zff = constrain_float(copter._tritilt.bf_zff, 0.0f, 1.5f);
    const float zlead = constrain_float(copter._tritilt.bf_zlead, 0.0f, 0.3f);
    float ff_d_mss = constrain_float(zff * (accel_ned.z + _plan.jerk_d_msss * zlead), -2.0f * acc, 2.0f * acc);

    // Axial contact force feedforward along xT:
    //   - Horizontal NE enters _accel_desired_ned_mss.xy() directly (6DoF thrust vectoring)
    //   - Vertical D enters _planned_accel_ff_d_mss with exact 1.0x gain (NOT scaled by zff,
    //     and NOT fed into _accel_desired_ned_mss.z so PIDA sees zero spurious accel error!)
    Vector3f accel_cnt_ned = xT * (_cnt.f_ff / mass);
    // Cap downward thrust-reduction feedforward at 0.35 g so negative-pitch contact
    // (-5..-90 deg) always preserves >=65% hover lift margin and cannot approach spin-min.
    constexpr float max_down_ff_mss = 0.35f * GRAVITY_MSS;
    if (accel_cnt_ned.z > max_down_ff_mss) {
        const float scale = max_down_ff_mss / accel_cnt_ned.z;
        accel_cnt_ned *= scale;
        _cnt.f_ff *= scale;
    }
    // T1-3: protect TTLT_BF_HMIN against downward contact feedforward with hysteresis + slew instead of a
    // one-tick zero: scale k = 0 at h_low <= HMIN+0.05, 1 at h_low >= HMIN+0.15, linear in between, slewed
    // at -4/s (fast cut) and +1/s (gentle restore). _cnt.f_ff (admittance/unload state) is NOT modified.
    {
        float k_tgt = 1.0f;
        if (hmin_active && accel_cnt_ned.z > 0.0f) {
            k_tgt = constrain_float((h_low - (hmin + 0.05f)) / 0.10f, 0.0f, 1.0f);
        }
        if (!isfinite(_plan.hmin_ff_k)) {
            _plan.hmin_ff_k = k_tgt;
        }
        _plan.hmin_ff_k += constrain_float(k_tgt - _plan.hmin_ff_k, -4.0f * dt, 1.0f * dt);
        _plan.hmin_ff_k = constrain_float(_plan.hmin_ff_k, 0.0f, 1.0f);
        if (accel_cnt_ned.z > 0.0f) {
            accel_cnt_ned *= _plan.hmin_ff_k;
        }
    }
    accel_ned.xy() += accel_cnt_ned.xy();
    ff_d_mss += accel_cnt_ned.z;
    const bool is_unloading_final = (_cnt.state == ContactState::DETACH || _cnt.state == ContactState::FAULT_HOLD) && _cnt.unload_ramping;
    copter.m22_safety_shield.clamp_final_accel_ned(accel_ned, ff_d_mss, is_unloading_final, accel_cnt_ned.length());
    pos_control->set_planned_accel_ff_D_mss(ff_d_mss);

    // Advance virtual position target and apply hard axial lead clamp during CONTACT
    pos_ned_m += (vel_ned_pos * dt).topostype();
    float lead_m = (pos_ned_m - pos_act_m).tofloat() * xT;
    if (in_contact) {
        if (lead_m > lead_max) {
            pos_ned_m -= (xT * (lead_m - lead_max)).topostype();
            lead_m = lead_max;
            if (_cnt.v_adm > 0.0f) {
                _cnt.v_adm = 0.0f;
            }
            _cnt.lead_clamped = true;
        } else if (lead_m < -lead_max) {
            pos_ned_m -= (xT * (lead_m + lead_max)).topostype();
            lead_m = -lead_max;
            if (_cnt.v_adm < 0.0f) {
                _cnt.v_adm = 0.0f;
            }
            _cnt.lead_clamped = true;
        }
    }
    // Anti-windup in LOST_HOLD / FAULT_HOLD: if the probe still touches the surface while
    // held (not unloading), never allow virtual target lead > 0 inside the wall and keep
    // horizontal/vertical velocity integrators frozen so force cannot wind up uncontrollably.
    const bool probe_loaded_in_hold =
        ((_cnt.state == ContactState::LOST_HOLD || _cnt.state == ContactState::FAULT_HOLD) ||
         (_cnt.state == ContactState::APPROACH && pitch_fwd <= 0.0f)) &&
        sensor_ok && (_cnt.f_filt >= f_loss || f_raw_comp >= f_loss);
    if (probe_loaded_in_hold && !is_unloading_final && lead_m > 0.0f) {
        pos_ned_m -= (xT * lead_m).topostype();
        lead_m = 0.0f;
    }

    _cnt.lead_m = lead_m;

    // T2-1 / T2-2: refresh (or release) the rate LESO / I freeze every tick, after the wall-stiffness guard
    update_contact_hold_guard(now_ms, dt);
    apply_contact_freeze(now_ms, dt, frz_kill);

    copter.m22_safety_shield.note_contact_live_state(
        tilt_locked(), is_unloading_final, (_cnt.state == ContactState::FAULT_HOLD), _cnt.f_des, lead_m);

    pos_control->set_pos_vel_accel_NED_m(pos_ned_m, vel_ned, accel_ned);

    // Horizontal ESO wall-reaction decoupling & integrator freeze:
    // Subtract measured contact deceleration (F_eso / m) * xT.xy() from ESO's accel_in so
    // the observer never mistakes wall reaction force for wind!
    const float f_eso = (sensor_ok && _cnt.f_filt > 0.10f) ? constrain_float(_cnt.f_filt, 0.0f, 1.5f * f_over) : 0.0f;
    const Vector2f accel_ff_eso_ne = accel_drag_ne + xT.xy() * (f_eso / mass);
    const bool freeze_ne_i = contact_or_unloading || probe_loaded_in_hold;
    const bool freeze_d_i = freeze_ne_i && (fabsf(sth) > 0.05f);

    if (!copter.ap.land_complete_maybe) {
        pos_control->NE_set_disturbance_rejection(copter._tritilt.bf_vp, copter._tritilt.bf_vi,
                                                  copter._tritilt.bf_dwo, copter._tritilt.bf_dlam, accel_ff_eso_ne,
                                                  copter._tritilt.bf_frz, copter._tritilt.bf_dwr, freeze_ne_i);
        pos_control->D_set_accel_gains(copter._tritilt.bf_zp, copter._tritilt.bf_zi, freeze_d_i);
    }
    pos_control->NE_update_controller();

    // 5 Hz GCS contact telemetry: desired force (CntFdes) + FSM state (CntSt: 0=APPR,1=CONT,2=DET,3=LOST,4=FAULT)
    if (int32_t(now_ms - _cnt.gcs_ms) >= 200) {
        _cnt.gcs_ms = now_ms;
        gcs().send_named_float("CntFdes", _cnt.f_des);
        gcs().send_named_float("CntSt", (float)(uint8_t)_cnt.state);
        gcs().send_named_float("CntSub", (float)(uint8_t)_auto.sub);
    }

#if HAL_LOGGING_ENABLED
    // T2-6: M22K at a fixed 50 Hz (19 ms gate on the 400 Hz loop) so the 32.8 Hz force sensor no longer beats
    // against a 25 Hz log into an 8.3 Hz artefact. Existing fields keep their order; new fields are appended.
    if (int32_t(now_ms - _plan.log_ms) >= 19) {
        _plan.log_ms = now_ms;
        const uint8_t flags = (in_contact ? (1U << 0) : 0U) |
                              (_cnt.lead_clamped ? (1U << 1) : 0U) |
                              (_cnt.overload ? (1U << 2) : 0U) |
                              (freeze_ne_i ? (1U << 3) : 0U) |
                              (freeze_d_i ? (1U << 4) : 0U) |
                              (!sensor_ok ? (1U << 5) : 0U) |
                              ((_cnt.det_stage1_ms != 0) ? (1U << 6) : 0U) |
                              (_cnt.det_two_stage ? (1U << 7) : 0U);
        const uint8_t frz_mask = attitude_control->get_contact_rate_hold_mask() |
                                 (_cnt.frz_slow_released ? (1U << 3) : 0U) |
                                 (_cnt.snap_valid ? (1U << 4) : 0U) |
                                 ((_cnt.frz_guard_off & AC_AttitudeControl::CONTACT_AXIS_PITCH) ? (1U << 5) : 0U) |
                                 ((_cnt.frz_guard_off & AC_AttitudeControl::CONTACT_AXIS_SPIN) ? (1U << 6) : 0U) |
                                 ((_cnt.frz_guard_off & AC_AttitudeControl::CONTACT_AXIS_DIFF) ? (1U << 7) : 0U);
        // @LoggerMessage: M22K
        // @Description: M22 TiltContact force and axial admittance controller
        // @Field: TimeUS: Time since system startup
        // @Field: St: contact FSM state (0=Approach,1=Contact,2=Detach,3=LostHold,4=FaultHold)
        // @Field: Fdes: slew-limited desired contact force (N)
        // @Field: Fm: raw compensated contact force from M22ForceSensor (N)
        // @Field: Ff: low-pass filtered contact force used by admittance/ESO (N)
        // @Field: Fff: applied axial force feedforward (N)
        // @Field: Vadm: axial admittance velocity along tilted nose xT (m/s)
        // @Field: Lead: axial position target lead ahead of vehicle along xT (m)
        // @Field: Th: pitch offset angle (deg)
        // @Field: Flgs: bit0=contact, bit1=lead_clamp, bit2=overload, bit3=ne_ifrz, bit4=d_ifrz, bit5=sensor_bad, bit6=detach stage1, bit7=two-stage ramp
        // @Field: Frz: bit0 pitch, bit1 spin, bit2 diff held/relaxed by the rate loop; bit3 slow release; bit4 snapshot valid; bit5/bit6/bit7 wall-stiffness guard dropped pitch/spin/diff freeze
        // @Field: ZsP: pitch LESO z2 snapshot (rad/s/s)
        // @Field: ZsY: spin LESO z2 snapshot (rad/s/s)
        // @Field: Hr: headroom interlock bit0 trig, bit1 hold growth, bit2 back-off, bit3 s_perp unload, bit4 data valid; bit7 yaw follow at the 8 deg limit
        // @Field: Fx: max raw front motor thrust (normalized)
        // @Field: Hk: HMIN downward feedforward scale (0..1)
        AP::logger().WriteStreaming("M22K", "TimeUS,St,Fdes,Fm,Ff,Fff,Vadm,Lead,Th,Flgs,Frz,ZsP,ZsY,Hr,Fx,Hk",
                                    "QBfffffffBBffBff",
                                    AP_HAL::micros64(), (uint8_t)_cnt.state,
                                    _cnt.f_des, sensor_ok ? f_raw_comp : 0.0f, _cnt.f_filt,
                                    _cnt.f_ff, _cnt.v_adm, _cnt.lead_m,
                                    copter._tritilt.pitch_off_deg, flags,
                                    frz_mask, _cnt.snap_valid ? _cnt.snap_z2.y : 0.0f,
                                    _cnt.snap_valid ? _cnt.snap_z2.z : 0.0f,
                                    uint8_t(_cnt.hr_flags | (_cnt.yaw_fol_limited ? (1U << 7) : 0U)),
                                    _cnt.front_max_T, _plan.hmin_ff_k);
    }
    if (int32_t(now_ms - _plan.log_d_ms) >= 40) {
        _plan.log_d_ms = now_ms;
        const Vector2f &dist = pos_control->NE_get_disturbance_mss();
        const Vector2f &comp = pos_control->NE_get_disturbance_comp_mss();
        AP::logger().WriteStreaming("M22D", "TimeUS,DN,DE,CN,CE,Fz", "QffffB",
                                    AP_HAL::micros64(), dist.x, dist.y, comp.x, comp.y,
                                    (uint8_t)pos_control->NE_disturbance_i_frozen());
    }
#endif
}

float ModeTiltContact::wp_distance_m() const
{
    return loiter_nav->get_distance_to_target_m();
}

float ModeTiltContact::wp_bearing_deg() const
{
    return degrees(loiter_nav->get_bearing_to_target_rad());
}

#endif // MODE_TILTCONTACT_ENABLED
