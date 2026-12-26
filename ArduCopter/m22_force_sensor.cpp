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
    // Inverse-rotate by -theta to recover true body +X specific force along the probe axis:
    //   f_body_x = f_virt_x * cos(theta) - f_virt_z * sin(theta)
    const AP_InertialSensor &ins = AP::ins();
    const float theta_rad = radians(ins.get_imu_pitch_rot_deg());
    const Vector3f acc_v = ins.get_accel();
    float acc_bx = acc_v.x * cosf(theta_rad) - acc_v.z * sinf(theta_rad);
    if (!isfinite(acc_bx)) {
        acc_bx = 0.0f;
    }

    const float filt_hz = constrain_float(copter._tritilt.frc_filt.get(), 0.0f, 30.0f);
    if (is_positive(filt_hz)) {
        _acc_bx_lpf.set_cutoff_frequency(filt_hz);
        if (!_acc_bx_init || _last_acc_ms == 0) {
            _acc_bx_lpf.reset(acc_bx);
            _acc_bx_init = true;
        } else {
            const float dt_s = (now_ms - _last_acc_ms) * 1.0e-3f;
            if (dt_s > 0.0f && dt_s < 0.25f) {
                _acc_bx_lpf.apply(acc_bx, dt_s);
            } else if (dt_s >= 0.25f) {
                _acc_bx_lpf.reset(acc_bx);
            }
        }
        _acc_bx_filt = _acc_bx_lpf.get();
    } else {
        _acc_bx_lpf.reset(acc_bx);
        _acc_bx_init = true;
        _acc_bx_filt = acc_bx;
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

    if (_online && now_ms - _last_gcs_ms >= GCS_INTERVAL_MS) {
        _last_gcs_ms = now_ms;
        gcs().send_named_float("ForceN", _force_n);
        gcs().send_named_float("FrcRaw", _force_raw_n);
        gcs().send_named_float("ForceAD", _ad);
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
    _force_raw_n = _weight_g * 0.001f * GRAVITY_MSS * tt.frc_scl - tt.frc_ofs;
    const float mass_kg = isfinite(tt.frc_mass.get()) ? constrain_float(tt.frc_mass.get(), 0.0f, 2.0f) : 0.0f;
    _force_iner_n = mass_kg * _acc_bx_filt;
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

#endif  // AP_M22_FORCE_SENSOR_ENABLED
