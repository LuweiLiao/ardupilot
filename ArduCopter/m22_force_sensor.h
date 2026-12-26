#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_Motors/AP_Motors_config.h>
#include <Filter/LowPassFilter.h>

#ifndef AP_M22_FORCE_SENSOR_ENABLED
#define AP_M22_FORCE_SENSOR_ENABLED (AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED)
#endif

#if AP_M22_FORCE_SENSOR_ENABLED

/*
  ADM002 load cell transmitter (TTL version, vendor "general" protocol) on the
  serial port with SERIALn_PROTOCOL = 51. It is polled for the weight and only
  read, compensated for probe specific-force (gravity + inertia), logged in
  M22C and reported to GCS; nothing in the flight control loops uses it.
 */
class M22ForceSensor {
public:
    // find the serial port, call once from the main thread
    void init();

    // read replies, update body-X specific force filter, and send next request (100 Hz)
    void update();

    // true if a serial port is assigned to SERIALn_PROTOCOL = 51
    bool configured() const { return _uart != nullptr; }

    // true while valid replies arrive within LOST_TIMEOUT_MS and no transmitter fault
    bool healthy() const;

    // stricter check requiring a recent valid weight sample within max_age_ms
    bool weight_fresh(uint32_t max_age_ms = 150U) const;

    // age of the last valid weight sample (ms), UINT32_MAX if never received
    uint32_t weight_age_ms() const;

    // monotonic count of valid weight frames received (for multi-sample debounce)
    uint32_t weight_seq() const { return _weight_seq; }

    // compensated contact force (N): F_raw - TTLT_FRC_MASS * acc_body_x_filt
    // equals F_raw when TTLT_FRC_MASS == 0
    float get_force_n() const { return _force_n; }

    // calibrated raw force before gravity/inertia compensation (N)
    float get_force_raw_n() const { return _force_raw_n; }

private:
    // the transmitter asks for at least 30 ms between two requests
    static constexpr uint32_t REQUEST_INTERVAL_MS = 30;
    static constexpr uint32_t LOST_TIMEOUT_MS = 500;
    static constexpr uint32_t NO_REPLY_WARN_MS = 5000;
    static constexpr uint32_t GCS_INTERVAL_MS = 200;
    // every n-th request reads the raw ADC value instead of the weight
    static constexpr uint8_t AD_DIVIDER = 10;
    static constexpr uint8_t FRAME_LEN = 7;

    static constexpr uint8_t ADDRESS = 0x01;
    static constexpr uint8_t FUNC_WEIGHT = 0x02;
    static constexpr uint8_t FUNC_AD = 0x1C;

    // bits of the status byte in a weight reply
    static constexpr uint8_t STATUS_POSITIVE = 1U << 0;
    static constexpr uint8_t STATUS_OVERLOAD = 1U << 5;
    static constexpr uint8_t STATUS_AD_FAULT = 1U << 6;

    void parse_byte(uint8_t b);
    void handle_frame();
    void send_request();
    void update_specific_force(uint32_t now_ms);

    AP_HAL::UARTDriver *_uart;
    uint8_t  _buf[FRAME_LEN];
    uint8_t  _len;
    uint8_t  _request_count;
    uint8_t  _status;
    bool     _online;
    bool     _no_reply_reported;
    float    _force_n;
    float    _force_raw_n;
    float    _force_iner_n;
    float    _acc_bx_filt;
    LowPassFilterFloat _acc_bx_lpf;
    bool     _acc_bx_init;
    uint32_t _last_acc_ms;
    int32_t  _weight_g;
    int32_t  _ad;
    uint32_t _bad_frames;
    uint32_t _weight_seq;
    uint32_t _init_ms;
    uint32_t _last_request_ms;
    uint32_t _last_weight_ms;
    uint32_t _last_gcs_ms;
};

#endif  // AP_M22_FORCE_SENSOR_ENABLED
