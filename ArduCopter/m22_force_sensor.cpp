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

void M22ForceSensor::update()
{
    if (_uart == nullptr) {
        return;
    }

    // a reply is 7 bytes, the limit only bounds the time spent on line noise
    for (uint8_t i = 0; i < 32; i++) {
        uint8_t b;
        if (!_uart->read(b)) {
            break;
        }
        parse_byte(b);
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (_online && now_ms - _last_weight_ms > LOST_TIMEOUT_MS) {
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

    _status = _buf[2];
    _weight_g = int32_t(be24toh_ptr(&_buf[3]));
    if ((_status & STATUS_POSITIVE) == 0) {
        _weight_g = -_weight_g;
    }
    const TriTiltState &tt = copter._tritilt;
    _force_n = _weight_g * 0.001f * GRAVITY_MSS * tt.frc_scl - tt.frc_ofs;

    _last_weight_ms = AP_HAL::millis();
    if (!_online) {
        _online = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Force sensor: online");
    }

#if HAL_LOGGING_ENABLED
    // @LoggerMessage: M22F
    // @Description: M22 contact force sensor
    // @Field: TimeUS: Time since system startup
    // @Field: F: force after scale and offset (N)
    // @Field: W: weight reported by the transmitter (g)
    // @Field: AD: last raw ADC value, read about every 0.3 s
    // @Field: St: transmitter status, bit 0 positive, bit 1 stable, bit 5 overload, bit 6 ADC fault
    // @Field: Bad: number of replies with a wrong checksum
    AP::logger().WriteStreaming("M22F", "TimeUS,F,W,AD,St,Bad", "QfiiBI",
                                AP_HAL::micros64(), _force_n, _weight_g, _ad, _status, _bad_frames);
#endif
}

#endif  // AP_M22_FORCE_SENSOR_ENABLED
