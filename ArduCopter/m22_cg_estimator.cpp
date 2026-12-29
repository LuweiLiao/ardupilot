#include "Copter.h"
#include <AP_Motors/AP_MotorsTri_M22.h>
#include <AP_VESC_CAN/AP_VESC_CAN.h>

#if AP_M22_CG_ESTIMATOR_ENABLED

namespace {
void sort4(float v[4])
{
    for (uint8_t i = 0; i < 4; i++) {
        for (uint8_t j = i + 1; j < 4; j++) {
            if (v[j] < v[i]) {
                const float tmp = v[i];
                v[i] = v[j];
                v[j] = tmp;
            }
        }
    }
}
}

const char *M22CgEstimator::reason_str(RejectReason rej)
{
    switch (rej) {
    case RejectReason::NONE:             return "ok";
    case RejectReason::NOT_ARMED_FLYING: return "not flying";
    case RejectReason::WRONG_MODE:       return "need TiltPos";
    case RejectReason::ALLOC_UNAVAIL:    return "alloc off";
    case RejectReason::ALLOC_LIMITED:    return "saturated";
    case RejectReason::TILTING:          return "tilting";
    case RejectReason::STICK_MOVED:      return "stick input";
    case RejectReason::ATT_ERR:          return "att err";
    case RejectReason::VEL_HIGH:         return "moving";
    case RejectReason::ALT_LOW:          return "alt<0.7m";
    case RejectReason::GYRO_HIGH:        return "gyro high";
    case RejectReason::FORCE_STALE:      return "force stale";
    case RejectReason::FORCE_CONTACT:    return "force contact";
    case RejectReason::VESC_UNHEALTHY:   return "vesc fault";
    case RejectReason::WIN_GYRO_RMS:     return "gyro rms";
    case RejectReason::WIN_NOT_STATIC:   return "not static";
    case RejectReason::UNSTABLE:         return "unstable";
    case RejectReason::OUT_OF_RANGE:     return "out of range";
    case RejectReason::TIMEOUT:          return "timeout";
    case RejectReason::CANCELLED:        return "cancelled";
    }
    return "unknown";
}

bool M22CgEstimator::on_aux_switch(RC_Channel::AuxSwitchPos pos, RC_Channel::AuxFuncTrigger::Source source)
{
    if (source == RC_Channel::AuxFuncTrigger::Source::INIT) {
        // Record power-on switch state; never auto-trigger if switch boots HIGH.
        _last_rc_pos = pos;
        _rc_inited = true;
        return true;
    }

    if (source == RC_Channel::AuxFuncTrigger::Source::RC) {
        const RC_Channel::AuxSwitchPos prev = _last_rc_pos;
        _last_rc_pos = pos;
        _rc_inited = true;
        if (pos == RC_Channel::AuxSwitchPos::HIGH) {
            if (prev != RC_Channel::AuxSwitchPos::HIGH) {
                start_request();
            }
        } else if (pos == RC_Channel::AuxSwitchPos::LOW) {
            if (_state != State::IDLE) {
                cancel("RC switch low", RejectReason::CANCELLED);
            }
        }
        return true;
    }

    // MAVLink (MAV_CMD_DO_AUX_FUNCTION 218), scripting, mission, button
    if (pos == RC_Channel::AuxSwitchPos::HIGH) {
        start_request();
    } else if (pos == RC_Channel::AuxSwitchPos::LOW && _state != State::IDLE) {
        cancel("command cancel", RejectReason::CANCELLED);
    }
    return true;
}

void M22CgEstimator::reset_window()
{
    _win_cnt = 0;
    _sum_tho = 0.0;
    _sum_up = 0.0;
    _sum_up_tot = 0.0;
    _sum_ur = 0.0;
    _sum_gyr2[0] = 0.0;
    _sum_gyr2[1] = 0.0;
    _sum_gyr2[2] = 0.0;
}

void M22CgEstimator::start_request()
{
    // Immediate hard-stop checks so the pilot gets instant feedback
    if (!copter.motors->armed() ||
        copter.motors->get_spool_state() != AP_Motors::SpoolState::THROTTLE_UNLIMITED ||
        copter.ap.land_complete_maybe) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: rejected (not flying)");
        log_m22g(0, RejectReason::NOT_ARMED_FLYING, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        return;
    }
    if (copter.flightmode->mode_number() != Mode::Number::TILTPOS) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: rejected (need TiltPos)");
        log_m22g(0, RejectReason::WRONG_MODE, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        return;
    }
    const AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
    AP_MotorsTri_M22::AllocDiag diag;
    if (m22 == nullptr || !m22->get_alloc_diag(diag)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: rejected (wrench alloc off)");
        log_m22g(0, RejectReason::ALLOC_UNAVAIL, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        return;
    }
#if AP_M22_FORCE_SENSOR_ENABLED
    if (copter.force_sensor.configured()) {
        if (!copter.force_sensor.weight_fresh(MAX_FORCE_AGE_MS)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: rejected (force sensor stale)");
            log_m22g(0, RejectReason::FORCE_STALE, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            return;
        }
        if (fabsf(copter.force_sensor.get_force_n()) > MAX_FORCE_N) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: rejected (force %.2fN)",
                          (double)copter.force_sensor.get_force_n());
            log_m22g(0, RejectReason::FORCE_CONTACT, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            return;
        }
    }
#endif

    _state = State::WAIT_SETTLE;
    _start_ms = AP_HAL::millis();
    _settle_cnt = 0;
    _win_done = 0;
    _last_block_reason = RejectReason::NONE;
    reset_window();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 CG: started, hold 0deg hover ~5s");
    const Vector3f cg = m22->get_active_cg();
    log_m22g(uint8_t(_state), RejectReason::NONE, cg.x, cg.y, 0, 0, 0, diag.tho_alloc, 0, 0, 0);
}

void M22CgEstimator::cancel(const char *reason_text, RejectReason rej)
{
    _state = State::IDLE;
    _settle_cnt = 0;
    _win_done = 0;
    reset_window();
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: aborted (%s)", reason_text);
    log_m22g(0, rej, 0, 0, 0, 0, 0, 0, 0, 0, 0);
}

M22CgEstimator::RejectReason M22CgEstimator::check_gates(float &tho_alloc, float &u_p_stat,
                                                         float &u_p_tot, float &u_r_stat,
                                                         Vector3f &gyro_rads) const
{
    if (!copter.motors->armed() ||
        copter.motors->get_spool_state() != AP_Motors::SpoolState::THROTTLE_UNLIMITED ||
        copter.ap.land_complete_maybe) {
        return RejectReason::NOT_ARMED_FLYING;
    }
    if (copter.flightmode->mode_number() != Mode::Number::TILTPOS) {
        return RejectReason::WRONG_MODE;
    }
    const AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
    AP_MotorsTri_M22::AllocDiag diag;
    if (m22 == nullptr || !m22->get_alloc_diag(diag)) {
        return RejectReason::ALLOC_UNAVAIL;
    }
    if (diag.any_limited || diag.tho_alloc < MIN_THO_ALLOC) {
        return RejectReason::ALLOC_LIMITED;
    }

    // Must be near 0 deg and not tilting or returning to zero
    const TriTiltState &tt = copter._tritilt;
    if (fabsf(tt.pitch_off_deg) > MAX_PIT_OFF_DEG ||
        (tt.state != TriTiltState::State::IDLE && tt.state != TriTiltState::State::HOLD)) {
        return RejectReason::TILTING;
    }

    // Pilot sticks must be centered
    if (fabsf(copter.channel_roll->norm_input_dz()) > 0.02f ||
        fabsf(copter.channel_pitch->norm_input_dz()) > 0.02f ||
        fabsf(copter.channel_yaw->norm_input_dz()) > 0.02f ||
        fabsf(copter.get_pilot_desired_climb_rate_ms()) > 0.02f) {
        return RejectReason::STICK_MOVED;
    }

    // Attitude error must be small (312 in body-frame mode, virtual-frame roll/pitch in legacy mode)
    if (copter.tritilt_body_frame_active()) {
        const Vector3f e312 = copter.ahrs.get_euler312_rad();
        const float pit_err = fabsf(degrees(wrap_PI(e312.y - radians(copter._tritilt.pitch_off_deg))));
        if (fabsf(degrees(e312.x)) > MAX_ATT_ERR_DEG || pit_err > MAX_ATT_ERR_DEG) {
            return RejectReason::ATT_ERR;
        }
    } else if (fabsf(degrees(copter.ahrs.get_roll())) > MAX_ATT_ERR_DEG ||
               fabsf(degrees(copter.ahrs.get_pitch())) > MAX_ATT_ERR_DEG) {
        return RejectReason::ATT_ERR;
    }

    // Height above home
    float pos_d_home = 0.0f;
    copter.ahrs.get_relative_position_D_home(pos_d_home);
    if (-pos_d_home < MIN_ALT_M) {
        return RejectReason::ALT_LOW;
    }

    // Velocity & planner velocity must be near zero
    Vector3f vel_ned;
    if (!copter.ahrs.get_velocity_NED(vel_ned) ||
        vel_ned.xy().length() > MAX_VEL_XY_MS ||
        fabsf(vel_ned.z) > MAX_VEL_Z_MS ||
        copter.pos_control->get_vel_desired_NED_ms().length() > MAX_PLAN_VEL_MS) {
        return RejectReason::VEL_HIGH;
    }

    // Peak angular rate guard (window RMS checked separately)
    gyro_rads = copter.ahrs.get_gyro();
    const float peak_rads = radians(MAX_GYRO_PEAK_DPS);
    if (fabsf(gyro_rads.x) > peak_rads ||
        fabsf(gyro_rads.y) > peak_rads ||
        fabsf(gyro_rads.z) > peak_rads) {
        return RejectReason::GYRO_HIGH;
    }

#if AP_M22_FORCE_SENSOR_ENABLED
    if (copter.force_sensor.configured()) {
        if (!copter.force_sensor.weight_fresh(MAX_FORCE_AGE_MS)) {
            return RejectReason::FORCE_STALE;
        }
        if (fabsf(copter.force_sensor.get_force_n()) > MAX_FORCE_N) {
            return RejectReason::FORCE_CONTACT;
        }
    }
#endif

#if AP_VESC_CAN_ENABLED
    const AP_VESC_CAN *vesc = AP::vesc_can();
    if (vesc != nullptr) {
        float s_rpm, c_duty, m_duty;
        bool vesc_ok = false;
        if (vesc->get_rear_telem(s_rpm, c_duty, m_duty, vesc_ok) && !vesc_ok) {
            return RejectReason::VESC_UNHEALTHY;
        }
    }
#endif

    // Read static trim: PID I + rate LESO compensation
    const AC_AttitudeControl *att = copter.attitude_control;
    const Vector3f leso = att->get_rate_leso_comp();
    const AP_PIDInfo &p_info = att->get_rate_pitch_pid().get_pid_info();
    const float pit_i = att->get_rate_pitch_pid().get_i();
    const float rol_i = att->get_rate_roll_pid().get_i();

    tho_alloc = diag.tho_alloc;
    u_p_stat = pit_i + leso.y;
    u_p_tot  = p_info.P + pit_i + p_info.D + leso.y;
    u_r_stat = rol_i + leso.x;
    return RejectReason::NONE;
}

void M22CgEstimator::update()
{
    if (_state == State::IDLE) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _start_ms > TIMEOUT_MS) {
        char msg[48];
        hal.util->snprintf(msg, sizeof(msg), "timeout: %s", reason_str(_last_block_reason));
        cancel(msg, RejectReason::TIMEOUT);
        return;
    }

    float tho_alloc = 0.0f;
    float u_p_stat = 0.0f;
    float u_p_tot = 0.0f;
    float u_r_stat = 0.0f;
    Vector3f gyro_rads;
    const RejectReason rej = check_gates(tho_alloc, u_p_stat, u_p_tot, u_r_stat, gyro_rads);

    if (rej != RejectReason::NONE) {
        _last_block_reason = rej;
        // Hard abort on mode exit, disarm, stick move, contact, or sensor/VESC fault
        if (rej == RejectReason::NOT_ARMED_FLYING ||
            rej == RejectReason::WRONG_MODE ||
            rej == RejectReason::ALLOC_UNAVAIL ||
            rej == RejectReason::STICK_MOVED ||
            rej == RejectReason::FORCE_STALE ||
            rej == RejectReason::FORCE_CONTACT ||
            rej == RejectReason::VESC_UNHEALTHY) {
            cancel(reason_str(rej), rej);
            return;
        }
        // Soft disturbance: reset only settle or current partial window
        if (_state == State::WAIT_SETTLE) {
            _settle_cnt = 0;
        } else {
            reset_window();
        }
        return;
    }

    if (_state == State::WAIT_SETTLE) {
        if (++_settle_cnt >= SETTLE_SAMPLES) {
            _state = State::COLLECTING;
            reset_window();
        }
        return;
    }

    // COLLECTING
    _sum_tho += double(tho_alloc);
    _sum_up += double(u_p_stat);
    _sum_up_tot += double(u_p_tot);
    _sum_ur += double(u_r_stat);
    _sum_gyr2[0] += double(gyro_rads.x) * double(gyro_rads.x);
    _sum_gyr2[1] += double(gyro_rads.y) * double(gyro_rads.y);
    _sum_gyr2[2] += double(gyro_rads.z) * double(gyro_rads.z);
    if (++_win_cnt < WIN_SAMPLES) {
        return;
    }

    // Complete 1-second window
    const double inv_n = 1.0 / double(WIN_SAMPLES);
    const float rms_lim = radians(MAX_GYRO_RMS_DPS);
    for (uint8_t ax = 0; ax < 3; ax++) {
        if (sqrtf(float(_sum_gyr2[ax] * inv_n)) > rms_lim) {
            _last_block_reason = RejectReason::WIN_GYRO_RMS;
            reset_window();
            return;
        }
    }

    const float mean_tho = float(_sum_tho * inv_n);
    const float mean_up = float(_sum_up * inv_n);
    const float mean_up_tot = float(_sum_up_tot * inv_n);
    const float mean_ur = float(_sum_ur * inv_n);
    reset_window();

    if (fabsf(mean_up_tot - mean_up) > MAX_STATIC_DIFF) {
        _last_block_reason = RejectReason::WIN_NOT_STATIC;
        return;
    }

    const AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
    if (m22 == nullptr || !is_positive(mean_tho)) {
        cancel("alloc invalid", RejectReason::ALLOC_UNAVAIL);
        return;
    }

    // Exact static balance in wrench allocator (comp_gain cancels between T and tau):
    //   d_cg_x =  (k_pitch * u_p) / (4 * ThO)
    //   d_cg_y = -(k_roll  * u_r) / (4 * ThO)
    const float k_pitch = m22->get_nominal_k_pitch();
    const float k_roll  = m22->get_nominal_k_roll();
    const Vector3f cg_act = m22->get_active_cg();

    const float dcx = (k_pitch * mean_up) / (4.0f * mean_tho);
    const float dcy = -(k_roll * mean_ur) / (4.0f * mean_tho);
    const float cx = cg_act.x + dcx;
    const float cy = cg_act.y + dcy;

    const uint8_t idx = _win_done;
    _win_cx[idx] = cx;
    _win_cy[idx] = cy;
    _win_dcx[idx] = dcx;
    _win_dcy[idx] = dcy;
    _win_tho[idx] = mean_tho;
    _win_up[idx] = mean_up;
    _win_ur[idx] = mean_ur;
    _win_done++;

    log_m22g(uint8_t(State::COLLECTING), RejectReason::NONE, cx, cy, dcx, dcy, 0.0f,
             mean_tho, mean_up, mean_ur, _win_done);

    if (_win_done >= NUM_WINDOWS) {
        finish_estimate();
    }
}

void M22CgEstimator::finish_estimate()
{
    _state = State::IDLE;

    float sx[NUM_WINDOWS];
    float sy[NUM_WINDOWS];
    float mean_tho = 0.0f, mean_up = 0.0f, mean_ur = 0.0f;
    for (uint8_t i = 0; i < NUM_WINDOWS; i++) {
        sx[i] = _win_cx[i];
        sy[i] = _win_cy[i];
        mean_tho += _win_tho[i];
        mean_up += _win_up[i];
        mean_ur += _win_ur[i];
    }
    mean_tho /= NUM_WINDOWS;
    mean_up /= NUM_WINDOWS;
    mean_ur /= NUM_WINDOWS;

    const float drift_x = fabsf(0.5f * (_win_cx[2] + _win_cx[3]) - 0.5f * (_win_cx[0] + _win_cx[1]));
    sort4(sx);
    sort4(sy);
    const float cx_med = 0.5f * (sx[1] + sx[2]);
    const float cy_med = 0.5f * (sy[1] + sy[2]);
    const float spread_x = sx[3] - sx[0];

    const AP_MotorsTri_M22 *m22 = AP_MotorsTri_M22::get_singleton();
    const Vector3f cg_act = (m22 != nullptr) ? m22->get_active_cg() : Vector3f();
    const float dcx = cx_med - cg_act.x;
    const float dcy = cy_med - cg_act.y;

    if (spread_x > MAX_SPREAD_X_M || drift_x > MAX_DRIFT_X_M) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: unstable spr=%.1fmm drf=%.1fmm",
                      (double)(spread_x * 1000.0f), (double)(drift_x * 1000.0f));
        log_m22g(3, RejectReason::UNSTABLE, cx_med, cy_med, dcx, dcy, spread_x, mean_tho, mean_up, mean_ur, NUM_WINDOWS);
        return;
    }

    if (cx_med < MIN_ACCEPT_CG_X_M || cx_med > MAX_ACCEPT_CG_X_M || fabsf(cy_med) > MAX_ACCEPT_CG_Y_M) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: out of range X=%+.1fmm Y=%+.1fmm",
                      (double)(cx_med * 1000.0f), (double)(cy_med * 1000.0f));
        log_m22g(3, RejectReason::OUT_OF_RANGE, cx_med, cy_med, dcx, dcy, spread_x, mean_tho, mean_up, mean_ur, NUM_WINDOWS);
        return;
    }

    // Store candidate in RAM only (V1: never alter active MOT_CG_* in flight)
    const bool had_prev = _has_prev_est;
    const float prev_x = _prev_cg_x;
    _est_cg_x = cx_med;
    _est_cg_y = cy_med;
    _est_valid = true;
    _prev_cg_x = cx_med;
    _prev_cg_y = cy_med;
    _has_prev_est = true;

    log_m22g(4, RejectReason::NONE, cx_med, cy_med, dcx, dcy, spread_x, mean_tho, mean_up, mean_ur, NUM_WINDOWS);
    gcs().send_named_float("CgEstX", cx_med * 1000.0f);
    gcs().send_named_float("CgEstY", cy_med * 1000.0f);

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 CG: X=%+.1fmm Y=%+.1fmm (spr %.1fmm)",
                  (double)(cx_med * 1000.0f), (double)(cy_med * 1000.0f), (double)(spread_x * 1000.0f));
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 CG: after disarm set MOT_CG_X=%.4f", (double)cx_med);

    if (m22 != nullptr && (m22->get_nominal_arm_x() - cx_med) < REAR_LOW_ARM_MARGIN_M) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: low 0deg rear margin, shift mass aft");
    }
    if (had_prev && fabsf(cx_med - prev_x) > REPEAT_WARN_M) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 CG: repeat diff %+.1fmm, re-test",
                      (double)((cx_med - prev_x) * 1000.0f));
    }
}

void M22CgEstimator::log_m22g(uint8_t st, RejectReason rej, float cx, float cy, float dcx, float dcy,
                              float spr_x, float tho, float up, float ur, uint8_t nwin) const
{
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: M22G
    // @Description: M22 triggered hover CG estimator state and candidate output
    // @Field: TimeUS: Time since system startup
    // @Field: St: State: 0=idle/abort, 1=wait_settle, 2=window_ok, 3=rejected, 4=accepted
    // @Field: Rej: RejectReason enum (0=none)
    // @Field: CX: Candidate total CG X offset relative to nominal CG (m)
    // @Field: CY: Candidate total CG Y offset relative to nominal CG (m)
    // @Field: dCX: Residual CG X shift relative to active MOT_CG_X (m)
    // @Field: dCY: Residual CG Y shift relative to active MOT_CG_Y (m)
    // @Field: SprX: Spread max-min of CG X across windows (m)
    // @Field: ThO: Mean allocated throttle in window(s)
    // @Field: Up: Mean static pitch trim PIDP.I + Ueso_P
    // @Field: Ur: Mean static roll trim PIDR.I + Ueso_R
    // @Field: NWin: Number of completed windows
    AP::logger().WriteStreaming("M22G", "TimeUS,St,Rej,CX,CY,dCX,dCY,SprX,ThO,Up,Ur,NWin", "QBBffffffffB",
                                AP_HAL::micros64(), st, uint8_t(rej), cx, cy, dcx, dcy,
                                spr_x, tho, up, ur, nwin);
#endif
}

#endif  // AP_M22_CG_ESTIMATOR_ENABLED
