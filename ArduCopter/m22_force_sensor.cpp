#include "Copter.h"
#include <AP_HAL/utility/sparse-endian.h>

#if AP_M22_FORCE_SENSOR_ENABLED

void M22ForceSensor::init()
{
    const AP_SerialManager &manager = AP::serialmanager();
    _uart = manager.find_serial(AP_SerialManager::SerialProtocol_M22Force, 0);
    if (_uart == nullptr) {
        return;
    }
    _uart->begin(manager.find_baudrate(AP_SerialManager::SerialProtocol_M22Force, 0), 128, 128);
    // the transmitter has no RTS/CTS lines
    _uart->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    _init_ms = AP_HAL::millis();
}

bool M22ForceSensor::healthy() const
{
    return _online && (_status & (STATUS_OVERLOAD | STATUS_AD_FAULT)) == 0;
}

uint32_t M22ForceSensor::weight_age_ms() const
{
    if (_last_weight_ms == 0) {
        return UINT32_MAX;
    }
    const int32_t dt_ms = int32_t(AP_HAL::millis() - _last_weight_ms);
    return (dt_ms < 0) ? 0U : uint32_t(dt_ms);
}

bool M22ForceSensor::weight_fresh(uint32_t max_age_ms) const
{
    return healthy() && weight_age_ms() <= max_age_ms;
}

void M22ForceSensor::update_specific_force(uint32_t now_ms)
{
    // AP::ins().get_accel() is rotated into M22 virtual frame via R_y(+theta).
    // Inverse-rotate by -theta to recover true body +X (probe axis) and +Z (lateral bend) specific force:
    //   f_body_x = f_virt_x * cos(theta) - f_virt_z * sin(theta)
    //   f_body_z = f_virt_x * sin(theta) + f_virt_z * cos(theta)
    const AP_InertialSensor &ins = AP::ins();
    const float theta_rad = radians(ins.get_imu_pitch_rot_deg());
    const float c = cosf(theta_rad);
    const float s = sinf(theta_rad);
    const Vector3f acc_v = ins.get_accel();
    float acc_bx = acc_v.x * c - acc_v.z * s;
    float acc_bz = acc_v.x * s + acc_v.z * c;
    if (!isfinite(acc_bx)) {
        acc_bx = 0.0f;
    }
    if (!isfinite(acc_bz)) {
        acc_bz = 0.0f;
    }

    const float filt_hz = constrain_float(copter._tritilt.frc_filt.get(), 0.0f, 30.0f);
    if (is_positive(filt_hz)) {
        _acc_bx_lpf.set_cutoff_frequency(filt_hz);
        _acc_bz_lpf.set_cutoff_frequency(filt_hz);
        if (!_acc_bx_init || _last_acc_ms == 0) {
            _acc_bx_lpf.reset(acc_bx);
            _acc_bz_lpf.reset(acc_bz);
            _acc_bx_init = true;
        } else {
            const float dt_s = (now_ms - _last_acc_ms) * 1.0e-3f;
            if (dt_s > 0.0f && dt_s < 0.25f) {
                _acc_bx_lpf.apply(acc_bx, dt_s);
                _acc_bz_lpf.apply(acc_bz, dt_s);
            } else if (dt_s >= 0.25f) {
                _acc_bx_lpf.reset(acc_bx);
                _acc_bz_lpf.reset(acc_bz);
            }
        }
        _acc_bx_filt = _acc_bx_lpf.get();
        _acc_bz_filt = _acc_bz_lpf.get();
    } else {
        _acc_bx_lpf.reset(acc_bx);
        _acc_bz_lpf.reset(acc_bz);
        _acc_bx_init = true;
        _acc_bx_filt = acc_bx;
        _acc_bz_filt = acc_bz;
    }
    _last_acc_ms = now_ms;
}

void M22ForceSensor::update()
{
    if (_uart == nullptr) {
        return;
    }

    update_specific_force(AP_HAL::millis());

    // a reply is 7 bytes, the limit only bounds the time spent on line noise
    for (uint8_t i = 0; i < 32; i++) {
        uint8_t b;
        if (!_uart->read(b)) {
            break;
        }
        parse_byte(b);
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (_online && int32_t(now_ms - _last_weight_ms) > int32_t(LOST_TIMEOUT_MS)) {
        _online = false;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Force sensor: lost");
    }
    if (_last_weight_ms == 0 && !_no_reply_reported && now_ms - _init_ms > NO_REPLY_WARN_MS) {
        _no_reply_reported = true;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Force sensor: no reply");
    }

    if (now_ms - _last_request_ms >= REQUEST_INTERVAL_MS) {
        _last_request_ms = now_ms;
        send_request();
    }

    update_calibration(now_ms);

    if (now_ms - _last_gcs_ms >= GCS_INTERVAL_MS) {
        _last_gcs_ms = now_ms;
        if (_online) {
            gcs().send_named_float("ForceN", _force_n);
            gcs().send_named_float("FrcRaw", _force_raw_n);
            gcs().send_named_float("ForceAD", _ad);
        }
        if (_cal.state != CalState::IDLE) {
            send_cal_status();
        }
    }
}

void M22ForceSensor::send_request()
{
    uint8_t req[5] { ADDRESS, FUNC_WEIGHT, 0x00 };
    uint8_t len = 3;
    if (++_request_count >= AD_DIVIDER) {
        _request_count = 0;
        req[1] = FUNC_AD;
        req[len++] = 0x00;
    }
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len; i++) {
        sum += req[i];
    }
    req[len++] = sum;
    _uart->write(req, len);
}

void M22ForceSensor::parse_byte(uint8_t b)
{
    _buf[_len++] = b;
    while (_len > 0) {
        // the function code of a reply is the one of the request plus 1
        const bool header_ok = _buf[0] == ADDRESS &&
                               (_len < 2 || _buf[1] == FUNC_WEIGHT + 1 || _buf[1] == FUNC_AD + 1);
        if (header_ok) {
            if (_len < FRAME_LEN) {
                return;
            }
            uint8_t sum = 0;
            for (uint8_t i = 0; i < FRAME_LEN - 1; i++) {
                sum += _buf[i];
            }
            if (sum == _buf[FRAME_LEN - 1]) {
                handle_frame();
                _len = 0;
                return;
            }
            _bad_frames++;
        }
        // drop one byte and look for the next header
        _len--;
        memmove(&_buf[0], &_buf[1], _len);
    }
}

void M22ForceSensor::handle_frame()
{
    if (_buf[1] == FUNC_AD + 1) {
        _ad = int32_t(be32toh_ptr(&_buf[2]));
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    const uint16_t prev_gap_ms = (_last_weight_ms != 0) ? uint16_t(MIN(now_ms - _last_weight_ms, 65535U)) : 0U;

    _status = _buf[2];
    _weight_g = int32_t(be24toh_ptr(&_buf[3]));
    if ((_status & STATUS_POSITIVE) == 0) {
        _weight_g = -_weight_g;
    }
    const TriTiltState &tt = copter._tritilt;
    _force_scaled_n = _weight_g * 0.001f * GRAVITY_MSS * tt.frc_scl;
    _force_raw_n = _force_scaled_n - tt.frc_ofs;
    const float mass_kg = isfinite(tt.frc_mass.get()) ? constrain_float(tt.frc_mass.get(), 0.0f, 2.0f) : 0.0f;
    const float bz_kg   = isfinite(tt.frc_bz.get())   ? constrain_float(tt.frc_bz.get(),  -1.0f, 1.0f) : 0.0f;
    _force_iner_n = mass_kg * _acc_bx_filt + bz_kg * _acc_bz_filt;
    _force_n = _force_raw_n - _force_iner_n;

    _last_weight_ms = now_ms;
    if ((_status & (STATUS_OVERLOAD | STATUS_AD_FAULT)) == 0 && isfinite(_force_n)) {
        _weight_seq++;
    }
    if (!_online) {
        _online = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Force sensor: online");
    }

#if HAL_LOGGING_ENABLED
    const uint8_t valid = ((_status & (STATUS_OVERLOAD | STATUS_AD_FAULT)) == 0 && isfinite(_force_n)) ? 1U : 0U;
    // @LoggerMessage: M22C
    // @Description: M22 contact force sensor with inverse-rotated specific-force compensation
    // @Field: TimeUS: Time since system startup
    // @Field: F: compensated contact force (N), equals Fraw when TTLT_FRC_MASS=0
    // @Field: Fraw: calibrated raw force before gravity/inertia compensation (N)
    // @Field: FIner: subtracted probe gravity+inertia force TTLT_FRC_MASS*AccBX (N)
    // @Field: AccBX: filtered true body-X specific force inverse-rotated from virtual IMU (m/s/s)
    // @Field: W: weight reported by the transmitter (g)
    // @Field: AD: last raw ADC value, read about every 0.3 s
    // @Field: St: transmitter status, bit 0 positive, bit 1 stable, bit 5 overload, bit 6 ADC fault
    // @Field: Bad: number of replies with a wrong checksum
    // @Field: Age: interval since previous valid weight frame (ms)
    // @Field: Vld: 1 if measurement is healthy and finite
    AP::logger().WriteStreaming("M22C", "TimeUS,F,Fraw,FIner,AccBX,W,AD,St,Bad,Age,Vld", "QffffiiBIHB",
                                AP_HAL::micros64(), _force_n, _force_raw_n, _force_iner_n, _acc_bx_filt,
                                _weight_g, _ad, _status, _bad_frames, prev_gap_ms, valid);
#endif
}

bool M22ForceSensor::cal_active() const
{
    return _cal.state == CalState::WAIT_LEVEL ||
           _cal.state == CalState::WAIT_UP ||
           _cal.state == CalState::WAIT_DOWN ||
           _cal.state == CalState::SAMPLING_LEVEL ||
           _cal.state == CalState::SAMPLING_UP ||
           _cal.state == CalState::SAMPLING_DOWN;
}

void M22ForceSensor::send_cal_status() const
{
    gcs().send_named_float("FrcCalS", float(uint8_t(_cal.state)));
    gcs().send_named_float("FrcCalP", _cal.progress);
}

bool M22ForceSensor::pose_orientation_ok(uint8_t pose_idx) const
{
    const float acc_y = AP::ins().get_accel().y;
    if (!isfinite(acc_y) || fabsf(acc_y) > 4.5f) {
        return false;
    }
    switch (pose_idx) {
    case 0:  // Level (0 deg): body +Z down -> specific force a_bz ~= -g, a_bx ~= 0
        return _acc_bz_filt < -8.0f && fabsf(_acc_bx_filt) < 4.5f;
    case 1:  // Nose UP (+90 deg): probe points up -> specific force a_bx ~= +g
        return _acc_bx_filt > 7.0f;
    case 2:  // Nose DOWN (-90 deg): probe points down -> specific force a_bx ~= -g
        return _acc_bx_filt < -7.0f;
    default:
        return false;
    }
}

MAV_RESULT M22ForceSensor::handle_cal_command(float action_f, float pose_hint_f)
{
    const int action = int(roundf(action_f));
    const uint32_t now_ms = AP_HAL::millis();

    if (action == 3) {
        // Cancel calibration
        const bool was_non_idle = (_cal.state != CalState::IDLE);
        _cal = {};
        send_cal_status();
        if (was_non_idle) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 ForceCal: cancelled");
        }
        return MAV_RESULT_ACCEPTED;
    }

    if (action == 1) {
        // Start (or restart) 3-pose calibration
        if (copter.motors->armed()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: disarm first");
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        if (!configured() || !weight_fresh(500U)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: force sensor offline");
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        _cal = {};
        _cal.state = CalState::WAIT_LEVEL;
        _cal.state_ms = now_ms;
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 ForceCal: place level (0 deg) and confirm");
        return MAV_RESULT_ACCEPTED;
    }

    if (action == 2) {
        // Confirm current waiting pose to begin 3-second static sampling
        if (copter.motors->armed()) {
            _cal = {};
            send_cal_status();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: disarm first");
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        if (!weight_fresh(500U)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: force sensor offline");
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }

        uint8_t pose_idx = 255U;
        CalState next_sampling = CalState::IDLE;
        const char *pose_name = "";
        if (_cal.state == CalState::WAIT_LEVEL) {
            pose_idx = 0U;
            next_sampling = CalState::SAMPLING_LEVEL;
            pose_name = "level (0 deg)";
        } else if (_cal.state == CalState::WAIT_UP) {
            pose_idx = 1U;
            next_sampling = CalState::SAMPLING_UP;
            pose_name = "nose UP (+90 deg)";
        } else if (_cal.state == CalState::WAIT_DOWN) {
            pose_idx = 2U;
            next_sampling = CalState::SAMPLING_DOWN;
            pose_name = "nose DOWN (-90 deg)";
        } else {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }

        const int hint = int(roundf(pose_hint_f));
        if (hint != 0 && hint != int(pose_idx + 1U)) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }

        if (!pose_orientation_ok(pose_idx)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: hold %s", pose_name);
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }

        _cal.state = next_sampling;
        _cal.progress = 0.0f;
        _cal.state_ms = now_ms;
        _cal.steady_ms = now_ms;
        _cal.warn_ms = 0U;
        _cal.last_seq = _weight_seq;
        _cal.count = 0U;
        _cal.sum_f = 0.0;
        _cal.sum_f2 = 0.0;
        _cal.sum_ax = 0.0;
        _cal.sum_az = 0.0;
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 ForceCal: sampling %s...", pose_name);
        return MAV_RESULT_ACCEPTED;
    }

    return MAV_RESULT_UNSUPPORTED;
}

void M22ForceSensor::update_calibration(uint32_t now_ms)
{
    if (_cal.state == CalState::IDLE) {
        return;
    }

    // Hold SUCCESS / FAILED status briefly so GCS sees final state cleanly, then return to IDLE
    if (_cal.state == CalState::SUCCESS || _cal.state == CalState::FAILED) {
        if (now_ms - _cal.state_ms >= CAL_DONE_HOLD_MS) {
            _cal = {};
            send_cal_status();
        }
        return;
    }

    // Abort immediately if motors arm
    if (copter.motors->armed()) {
        _cal = {};
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: aborted (armed)");
        return;
    }

    // Waiting for user confirmation
    if (_cal.state == CalState::WAIT_LEVEL ||
        _cal.state == CalState::WAIT_UP ||
        _cal.state == CalState::WAIT_DOWN) {
        if (now_ms - _cal.state_ms >= CAL_WAIT_TIMEOUT_MS) {
            _cal = {};
            send_cal_status();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: timed out");
        }
        return;
    }

    // Active sampling pose
    uint8_t pose_idx = 0U;
    CalState wait_state = CalState::WAIT_LEVEL;
    if (_cal.state == CalState::SAMPLING_UP) {
        pose_idx = 1U;
        wait_state = CalState::WAIT_UP;
    } else if (_cal.state == CalState::SAMPLING_DOWN) {
        pose_idx = 2U;
        wait_state = CalState::WAIT_DOWN;
    }

    if (!weight_fresh(500U)) {
        _cal.state = CalState::FAILED;
        _cal.progress = 0.0f;
        _cal.state_ms = now_ms;
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: failed (sensor lost)");
        return;
    }

    // Check stillness and pose integrity
    const AP_InertialSensor &ins = AP::ins();
    const float gyro_rad_s = ins.get_gyro().length();
    const float acc_norm = ins.get_accel().length();
    const bool steady = isfinite(gyro_rad_s) && gyro_rad_s < radians(15.0f) &&
                        isfinite(acc_norm) && fabsf(acc_norm - GRAVITY_MSS) < 2.0f &&
                        pose_orientation_ok(pose_idx);
    if (!steady) {
        _cal.steady_ms = now_ms;
        _cal.count = 0U;
        _cal.sum_f = 0.0;
        _cal.sum_f2 = 0.0;
        _cal.sum_ax = 0.0;
        _cal.sum_az = 0.0;
        _cal.last_seq = _weight_seq;
        _cal.progress = 0.0f;
        if (now_ms - _cal.warn_ms >= 1500U) {
            _cal.warn_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: hold still...");
        }
        if (now_ms - _cal.state_ms >= CAL_STEP_TIMEOUT_MS) {
            _cal.state = wait_state;
            _cal.state_ms = now_ms;
            _cal.progress = 0.0f;
            send_cal_status();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: unstable, retry pose");
        }
        return;
    }

    // Accumulate each distinct valid weight frame
    if (_weight_seq != _cal.last_seq) {
        _cal.last_seq = _weight_seq;
        _cal.sum_f  += double(_force_scaled_n);
        _cal.sum_f2 += double(_force_scaled_n) * double(_force_scaled_n);
        _cal.sum_ax += double(_acc_bx_filt);
        _cal.sum_az += double(_acc_bz_filt);
        _cal.count++;
    }

    const uint32_t elapsed_ms = now_ms - _cal.steady_ms;
    _cal.progress = constrain_float(100.0f * float(elapsed_ms) / float(CAL_SAMPLE_MS), 0.0f, 99.0f);

    if (elapsed_ms >= CAL_SAMPLE_MS && _cal.count >= CAL_MIN_FRAMES) {
        const double inv_n = 1.0 / double(_cal.count);
        const double mean_f  = _cal.sum_f * inv_n;
        const double var_f   = MAX(0.0, _cal.sum_f2 * inv_n - mean_f * mean_f);
        const float std_f    = sqrtf(float(var_f));
        if (std_f > 0.25f) {
            _cal.state = wait_state;
            _cal.state_ms = now_ms;
            _cal.progress = 0.0f;
            send_cal_status();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: noisy (%.2fN), keep tip clear", (double)std_f);
            return;
        }

        _cal.f[pose_idx]  = float(mean_f);
        _cal.ax[pose_idx] = float(_cal.sum_ax * inv_n);
        _cal.az[pose_idx] = float(_cal.sum_az * inv_n);

        if (pose_idx == 0U) {
            _cal.state = CalState::WAIT_UP;
            _cal.progress = 0.0f;
            _cal.state_ms = now_ms;
            send_cal_status();
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 ForceCal: level OK, place nose UP (+90 deg)");
        } else if (pose_idx == 1U) {
            _cal.state = CalState::WAIT_DOWN;
            _cal.progress = 0.0f;
            _cal.state_ms = now_ms;
            send_cal_status();
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 ForceCal: +90 OK, place nose DOWN (-90 deg)");
        } else {
            finish_calibration(now_ms);
        }
    } else if (now_ms - _cal.state_ms >= CAL_STEP_TIMEOUT_MS) {
        _cal.state = wait_state;
        _cal.state_ms = now_ms;
        _cal.progress = 0.0f;
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: low samples, retry pose");
    }
}

void M22ForceSensor::finish_calibration(uint32_t now_ms)
{
    // Solve 3x3 linear system: F_scaled_k = F0 + c_x * a_bx_k + c_z * a_bz_k  (k = 0,1,2)
    const float ax0 = _cal.ax[0], az0 = _cal.az[0], f0 = _cal.f[0];
    const float ax1 = _cal.ax[1], az1 = _cal.az[1], f1 = _cal.f[1];
    const float ax2 = _cal.ax[2], az2 = _cal.az[2], f2 = _cal.f[2];

    const float det = (ax1 * az2 - ax2 * az1)
                    - (ax0 * az2 - ax2 * az0)
                    + (ax0 * az1 - ax1 * az0);
    if (!isfinite(det) || fabsf(det) < 20.0f) {
        _cal.state = CalState::FAILED;
        _cal.progress = 0.0f;
        _cal.state_ms = now_ms;
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: failed (poor pose separation)");
        return;
    }

    const float det_ofs  = f0 * (ax1 * az2 - ax2 * az1)
                         - f1 * (ax0 * az2 - ax2 * az0)
                         + f2 * (ax0 * az1 - ax1 * az0);
    const float det_mass = (f1 * az2 - f2 * az1)
                         - (f0 * az2 - f2 * az0)
                         + (f0 * az1 - f1 * az0);
    const float det_bz   = (ax1 * f2 - ax2 * f1)
                         - (ax0 * f2 - ax2 * f0)
                         + (ax0 * f1 - ax1 * f0);

    const float sol_ofs = det_ofs / det;
    float sol_mass = det_mass / det;
    const float sol_bz = det_bz / det;

    if (!isfinite(sol_ofs) || !isfinite(sol_mass) || !isfinite(sol_bz) ||
        fabsf(sol_ofs) > 15.0f || sol_mass < -0.05f || sol_mass > 2.0f || fabsf(sol_bz) > 1.0f) {
        _cal.state = CalState::FAILED;
        _cal.progress = 0.0f;
        _cal.state_ms = now_ms;
        send_cal_status();
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22 ForceCal: bad range m=%.3f bz=%.3f",
                      (double)sol_mass, (double)sol_bz);
        return;
    }
    if (sol_mass < 0.0f) {
        sol_mass = 0.0f;
    }

    TriTiltState &tt = copter._tritilt;
    tt.frc_ofs.set_and_save(sol_ofs);
    tt.frc_mass.set_and_save(sol_mass);
    tt.frc_bz.set_and_save(sol_bz);
    gcs().send_parameter_value("TTLT_FRC_OFS",  AP_PARAM_FLOAT, sol_ofs);
    gcs().send_parameter_value("TTLT_FRC_MASS", AP_PARAM_FLOAT, sol_mass);
    gcs().send_parameter_value("TTLT_FRC_BZ",   AP_PARAM_FLOAT, sol_bz);

    _cal.state = CalState::SUCCESS;
    _cal.progress = 100.0f;
    _cal.state_ms = now_ms;
    send_cal_status();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "M22 ForceCal: OK ofs=%.2f m=%.3f bz=%.3f",
                  (double)sol_ofs, (double)sol_mass, (double)sol_bz);
}

#endif  // AP_M22_FORCE_SENSOR_ENABLED
