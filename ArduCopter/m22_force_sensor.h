#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_Motors/AP_Motors_config.h>

#ifndef AP_M22_FORCE_SENSOR_ENABLED
#define AP_M22_FORCE_SENSOR_ENABLED (AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED)
#endif

#if AP_M22_FORCE_SENSOR_ENABLED

/*
  ADM002 load cell transmitter (TTL version, vendor "general" protocol) on the
  serial port with SERIALn_PROTOCOL = 51. It is polled for the weight and only
  read and logged, nothing in the control loops uses it.
 */
class M22ForceSensor {
public:
    // find the serial port, call once from the main thread
    void init();

    // read replies and send the next request, scheduler task
    void update();

    // true while valid replies arrive and the transmitter reports no fault
    bool healthy() const;

    // last measured force (N), after TTLT_FRC_SCL and TTLT_FRC_OFS
    float get_force_n() const { return _force_n; }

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

    AP_HAL::UARTDriver *_uart;
    uint8_t  _buf[FRAME_LEN];
    uint8_t  _len;
    uint8_t  _request_count;
    uint8_t  _status;
    bool     _online;
    bool     _no_reply_reported;
    float    _force_n;
    int32_t  _weight_g;
    int32_t  _ad;
    uint32_t _bad_frames;
    uint32_t _init_ms;
    uint32_t _last_request_ms;
    uint32_t _last_weight_ms;
    uint32_t _last_gcs_ms;
};

#endif  // AP_M22_FORCE_SENSOR_ENABLED
