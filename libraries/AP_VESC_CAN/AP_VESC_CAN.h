#pragma once

#include "AP_VESC_CAN_config.h"

#if AP_VESC_CAN_ENABLED

#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>

class AP_LKJoint_Driver;
class AP_MotorsTri_M22;

class AP_VESC_CAN
#if HAL_WITH_ESC_TELEM
    : public AP_ESC_Telem_Backend
#endif
{
public:
    AP_VESC_CAN();
    CLASS_NO_COPY(AP_VESC_CAN);

    static const AP_Param::GroupInfo var_info[];
    static AP_VESC_CAN *get_singleton() { return _singleton; }

    void init(AP_LKJoint_Driver *driver);
    void set_motors(const AP_MotorsTri_M22 *motors) { _motors = motors; }
    void update();
    bool pre_arm_check(char *fail_msg, uint8_t fail_msg_len) const;

    // Thread-safe rear VESC telemetry snapshot (returns false if not registered)
    bool get_rear_telem(float &signed_rpm, float &cmd_duty, float &meas_duty, bool &healthy) const;
    bool is_reversed() const { return _reverse.get() != 0; }

private:
    void handle_frame(const AP_HAL::CANFrame &frame);
    bool get_tx_frame(AP_HAL::CANFrame &frame, uint32_t &interval_us);
    bool status1_fresh(uint32_t now_ms) const; // caller holds _sem

    static AP_VESC_CAN *_singleton;
    static constexpr uint8_t ESC_INDEX = 4;
    static constexpr uint32_t STATUS_TIMEOUT_MS = 500;
    static constexpr uint32_t RPM_LOOP_FRESH_MS = 80;
    static constexpr uint32_t STATUS5_FRESH_MS = 1000;

    AP_Int16 _id;
    AP_Int8 _reverse;
    AP_Float _max_duty;
    AP_Int16 _timeout_ms;
    AP_Int16 _rate_hz;
    AP_Int8 _pole_pairs;
    AP_Float _rpm_kp;
    AP_Float _rpm_scale;
    AP_Float _rpm_boost_max;
    AP_Float _rpm_volt_ref;

    const AP_MotorsTri_M22 *_motors;
    int16_t _can_id;
    bool _registered;
    bool _reported_loss;
    bool _reported_output_fault;
    bool _logged_unhealthy;
    uint32_t _output_fault_start_ms;

    // The main loop publishes the command, and the CAN transmit thread applies its age limit.
    // The CAN receive thread updates the telemetry used by the arming checks.
    mutable HAL_Semaphore _sem;
    float _cmd_duty;
    uint32_t _cmd_update_ms;
    uint32_t _status1_ms;
    float _status1_signed_rpm;
    int16_t _status1_current_da;
    int16_t _status1_duty_milli;
    uint32_t _last_log_ms;
    bool _have_status1;
    bool _have_status4;
    bool _have_status5;
    uint32_t _status5_ms;
    int16_t _fet_temp_ddeg;
    int16_t _input_voltage_dv;
    float _volt_filt_v;
    bool _volt_filt_valid;
    uint32_t _last_update_ms;
    bool _rpm_loop_active;

    // M22 VESC diagnostic blackbox telemetry (DIAG1=0xE0, DIAG2=0xE1, DIAG3=0xE2, CRASH=0xE3)
    struct Diag1Sample {
        uint64_t time_us;
        uint8_t fault_now;
        uint8_t fault_latched;
        uint16_t status_drv;
        uint16_t vin_min_cv;
        uint8_t fault_count;
        uint8_t flags_seq;
    };
    struct Diag2Sample {
        uint64_t time_us;
        uint8_t rcc_csr;
        uint8_t boot_crash;
        uint16_t uptime_s;
        uint8_t can_tec;
        uint8_t can_rec;
        uint8_t can_esr_flags;
        uint8_t can_err_cnt;
        uint32_t crash_pc;
        uint32_t crash_cfsr;
        bool is_live_crash;
    };
    static constexpr uint8_t DIAG1_Q_SIZE = 4;
    static constexpr uint8_t DIAG2_Q_SIZE = 4;
    Diag1Sample _diag1_q[DIAG1_Q_SIZE];
    uint8_t _diag1_q_head;
    uint8_t _diag1_q_count;
    Diag2Sample _diag2_q[DIAG2_Q_SIZE];
    uint8_t _diag2_q_head;
    uint8_t _diag2_q_count;
    bool _have_diag1;
    uint32_t _diag1_ms;
    uint8_t _diag1_fault_now;
    uint16_t _diag1_status_drv;
    void enqueue_diag2_locked(const Diag2Sample &sample);

    bool _have_diag2;
    bool _diag2_waiting_diag3;
    uint32_t _diag2_wait_diag3_ms;
    Diag2Sample _diag2_latest;
    bool _have_diag3;
    bool _diag3_logged;
    bool _diag3_fallback_done;
    uint32_t _diag3_pc;
    uint32_t _diag3_cfsr;

    // Main-thread GCS alert tracking
    uint8_t _reported_vesc_fault;
    bool _reported_last_gasp;
    uint32_t _last_gasp_alert_ms;
    bool _have_prev_uptime;
    uint16_t _prev_uptime_s;
    uint8_t _prev_boot_seq;
    bool _reported_boot_anom;
    bool _reported_crash_pc;
};

namespace AP {
    AP_VESC_CAN *vesc_can();
}

#endif // AP_VESC_CAN_ENABLED
