#include "AP_VESC_CAN.h"

#if AP_VESC_CAN_ENABLED

#include <AP_HAL/utility/sparse-endian.h>
#include <AP_LKJoint/AP_LKJoint.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/m22_route2_math.h>
#include <AP_Motors/AP_MotorsTri_M22.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL& hal;

namespace {
constexpr uint8_t SET_DUTY = 0;
constexpr uint8_t SET_CURRENT = 1;
constexpr uint8_t STATUS1 = 9;
constexpr uint8_t STATUS4 = 16;
constexpr uint8_t STATUS5 = 27;
constexpr uint8_t DIAG1 = 0xE0;
constexpr uint8_t DIAG2 = 0xE1;
constexpr uint8_t DIAG3 = 0xE2;
constexpr uint8_t CRASH = 0xE3;

const char *vesc_fault_name(uint8_t code)
{
    switch (code) {
    case 0:  return "NONE";
    case 1:  return "OVER_VOLT";
    case 2:  return "UNDER_VOLT";
    case 3:  return "DRV";
    case 4:  return "ABS_OVER_CURR";
    case 5:  return "OVER_TEMP_FET";
    case 6:  return "OVER_TEMP_MOT";
    case 7:  return "GATE_DRV_OV";
    case 8:  return "GATE_DRV_UV";
    case 9:  return "MCU_UNDER_VOLT";
    case 10: return "WDT_RESET";
    case 11: return "ENC_SPI";
    case 12: return "ENC_SC_MIN";
    case 13: return "ENC_SC_MAX";
    case 14: return "FLASH_CORRUPT";
    case 15: return "HI_OFS_CURR1";
    case 16: return "HI_OFS_CURR2";
    case 17: return "HI_OFS_CURR3";
    case 18: return "UNBAL_CURR";
    case 19: return "BRK";
    case 20: return "RES_LOT";
    case 21: return "RES_DOS";
    case 22: return "RES_LOS";
    case 23: return "FLASH_APPCFG";
    case 24: return "FLASH_MCCFG";
    case 25: return "ENC_NO_MAG";
    case 26: return "ENC_MAG_STR";
    case 27: return "PHASE_FILTER";
    case 28: return "ENC_FAULT";
    case 29: return "LV_OUT_FAULT";
    default: return "UNKNOWN";
    }
}
constexpr uint32_t STATUS1_FRESH_MS = 50U; // 2.5 periods at 50 Hz
constexpr float OUTPUT_FAULT_CMD_DUTY = 0.10f;
constexpr int16_t OUTPUT_FAULT_MIN_CURRENT_DA = 3;
constexpr int16_t OUTPUT_FAULT_MIN_DUTY_MILLI = 10;
constexpr uint32_t OUTPUT_FAULT_MS = 80U;

bool output_allowed()
{
    return hal.util->get_soft_armed() &&
           hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED &&
           !SRV_Channels::get_emergency_stop();
}
}

AP_VESC_CAN *AP_VESC_CAN::_singleton;

const AP_Param::GroupInfo AP_VESC_CAN::var_info[] = {
    // @Param: ID
    // @DisplayName: Rear VESC CAN ID
    // @Description: Node ID of the rear VESC on the joint CAN bus. Set to -1 to disable.
    // @Range: -1 253
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("ID", 1, AP_VESC_CAN, _id, -1),

    // @Param: REV
    // @DisplayName: Rear VESC reverse direction
    // @Description: Reverse the sign of the duty command sent to the rear VESC.
    // @Values: 0:Normal,1:Reversed
    // @User: Advanced
    AP_GROUPINFO("REV", 2, AP_VESC_CAN, _reverse, 0),

    // @Param: MAX
    // @DisplayName: Rear VESC maximum duty
    // @Description: Duty cycle at full-scale rear motor command. A 100% rear thrust command maps to this duty magnitude.
    // @Range: 0.05 0.95
    // @User: Advanced
    AP_GROUPINFO("MAX", 3, AP_VESC_CAN, _max_duty, 0.95f),

    // @Param: TO_MS
    // @DisplayName: Rear VESC command timeout
    // @Description: Maximum age of the motor output command before sending zero current.
    // @Units: ms
    // @Range: 20 500
    // @User: Advanced
    AP_GROUPINFO("TO_MS", 4, AP_VESC_CAN, _timeout_ms, 100),

    // @Param: RATE
    // @DisplayName: Rear VESC command rate
    // @Description: Frequency of CAN commands to the rear VESC.
    // @Units: Hz
    // @Range: 20 250
    // @User: Advanced
    AP_GROUPINFO("RATE", 5, AP_VESC_CAN, _rate_hz, 100),

    // @Param: POLES
    // @DisplayName: Rear motor pole pairs
    // @Description: Number of magnetic pole pairs used to convert electrical RPM to mechanical RPM.
    // @Range: 1 127
    // @User: Advanced
    AP_GROUPINFO("POLES", 6, AP_VESC_CAN, _pole_pairs, 7),

    // @Param: RPM_KP
    // @DisplayName: Rear VESC inner RPM loop proportional gain
    // @Description: Proportional gain for closed-loop rear rotor RPM tracking inside AP_VESC_CAN. 0 disables inner loop (pure open-loop SET_DUTY).
    // @Range: 0.0 2.5
    // @User: Advanced
    AP_GROUPINFO("RPM_KP", 7, AP_VESC_CAN, _rpm_kp, 0.0f),

    // @Param: RPM_SC
    // @DisplayName: Rear VESC target RPM at unit duty
    // @Description: Target mechanical RPM corresponding to unit feedforward duty (rpm_des = duty_ff * VESC_RPM_SC).
    // @Range: 5000 60000
    // @User: Advanced
    AP_GROUPINFO("RPM_SC", 8, AP_VESC_CAN, _rpm_scale, 21200.0f),

    // @Param: RPM_BMAX
    // @DisplayName: Rear VESC inner RPM loop max duty boost
    // @Description: Maximum absolute duty boost added by the inner RPM loop to cap dynamic current surges.
    // @Range: 0.0 0.30
    // @User: Advanced
    AP_GROUPINFO("RPM_BMAX", 9, AP_VESC_CAN, _rpm_boost_max, 0.15f),

    // @Param: RPM_VREF
    // @DisplayName: Rear VESC inner RPM loop reference bus voltage
    // @Description: Nominal bus voltage (V) at which open-loop unit duty produces VESC_RPM_SC. Set 0 to disable bus-voltage gain normalization.
    // @Units: V
    // @Range: 0.0 60.0
    // @User: Advanced
    AP_GROUPINFO("RPM_VREF", 10, AP_VESC_CAN, _rpm_volt_ref, 21.5f),

    AP_GROUPEND
};

AP_VESC_CAN::AP_VESC_CAN()
{
    AP_Param::setup_object_defaults(this, var_info);
    _singleton = this;
}

void AP_VESC_CAN::init(AP_LKJoint_Driver *driver)
{
    _can_id = _id.get();
    if (_can_id < 0 || _can_id > 253 || driver == nullptr) {
        return;
    }
    _registered = driver->register_ext_handler(
        FUNCTOR_BIND_MEMBER(&AP_VESC_CAN::handle_frame, void, const AP_HAL::CANFrame &),
        FUNCTOR_BIND_MEMBER(&AP_VESC_CAN::get_tx_frame, bool, AP_HAL::CANFrame &, uint32_t &));
}

void AP_VESC_CAN::update()
{
    if (!_registered) {
        return;
    }

    const bool armed = hal.util->get_soft_armed();
    const bool assigned = SRV_Channels::function_assigned(SRV_Channel::k_motor5);
    uint16_t pwm;
    const bool has_pwm = SRV_Channels::get_output_pwm(SRV_Channel::k_motor5, pwm);
    const int16_t pwm_min = _motors != nullptr ? _motors->get_pwm_output_min() : 1000;
    const int16_t pwm_max = _motors != nullptr ? _motors->get_pwm_output_max() : 2000;
    const int16_t mid = (int32_t(pwm_min) + pwm_max) / 2;
    const float limit = constrain_float(_max_duty.get(), 0.05f, 0.95f);
    const bool motor_test_active = (_motors != nullptr &&
                                    _motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN &&
                                    int32_t(pwm) > mid && _motors->rear_motor_test_active(pwm));
    float duty_ff = 0.0f;
    if (output_allowed() && assigned && has_pwm && _motors != nullptr &&
        _motors->rear_reversible() && _motors->get_interlock() &&
        pwm_min < mid && mid < pwm_max && int32_t(pwm) >= pwm_min && int32_t(pwm) <= pwm_max &&
        (_motors->get_spool_state() != AP_Motors::SpoolState::SHUT_DOWN || motor_test_active)) {
        const int16_t delta = int16_t(pwm) - mid;
        if (abs(delta) >= 3) {
            const float half_range = delta > 0 ? pwm_max - mid : mid - pwm_min;
            const float direction = _reverse.get() != 0 ? -1.0f : 1.0f;
            const float norm = constrain_float(float(delta) / half_range, -1.0f, 1.0f);
            duty_ff = constrain_float(direction * limit * norm, -limit, limit);
        }
    }

    uint32_t now_ms;
    bool online;
    uint32_t status1_ms;
    float signed_rpm;
    int16_t current_da;
    int16_t duty_milli;
    bool have_status5;
    uint32_t status5_ms;
    float volt_raw_v;
    bool diag1_fault;
    {
        WITH_SEMAPHORE(_sem);
        now_ms = AP_HAL::millis();
        online = status1_fresh(now_ms);
        status1_ms = _status1_ms;
        signed_rpm = _status1_signed_rpm;
        current_da = _status1_current_da;
        duty_milli = _status1_duty_milli;
        have_status5 = _have_status5;
        status5_ms = _status5_ms;
        volt_raw_v = _input_voltage_dv * 0.1f;
        diag1_fault = _have_diag1 && (now_ms - _diag1_ms <= STATUS_TIMEOUT_MS) && (_diag1_fault_now != 0);
    }

    // Smooth bus voltage LPF (tau = 0.20 s) so 0.1 V STATUS5 quantization never injects duty ripple.
    const float dt_s = (_last_update_ms != 0U) ? constrain_float((now_ms - _last_update_ms) * 1.0e-3f, 0.0f, 0.05f) : 0.0025f;
    _last_update_ms = now_ms;
    const bool volt_fresh = have_status5 && (now_ms - status5_ms <= STATUS5_FRESH_MS) &&
                            (volt_raw_v >= 12.0f) && (volt_raw_v <= 35.0f);
    if (volt_fresh) {
        if (!_volt_filt_valid) {
            _volt_filt_v = volt_raw_v;
            _volt_filt_valid = true;
        } else {
            const float a_v = dt_s / (0.20f + dt_s);
            _volt_filt_v += a_v * (volt_raw_v - _volt_filt_v);
        }
    } else if (_volt_filt_valid && (now_ms - status5_ms > STATUS5_FRESH_MS)) {
        _volt_filt_valid = false;
    }

    const bool rpm_fresh = online && (now_ms - status1_ms <= RPM_LOOP_FRESH_MS) &&
                           !diag1_fault && !_reported_output_fault && !motor_test_active;
    M22Route2::VescRpmLoopInput rpm_in {};
    rpm_in.duty_ff = duty_ff;
    rpm_in.signed_rpm = signed_rpm;
    rpm_in.bus_volt_filt = _volt_filt_v;
    rpm_in.max_duty = limit;
    rpm_in.kp = _rpm_kp.get();
    rpm_in.rpm_scale = _rpm_scale.get();
    rpm_in.boost_max = _rpm_boost_max.get();
    rpm_in.volt_ref = _rpm_volt_ref.get();
    rpm_in.rpm_fresh = rpm_fresh;
    rpm_in.volt_fresh = _volt_filt_valid;
    const M22Route2::VescRpmLoopOutput rpm_out = M22Route2::vesc_rpm_loop_duty(rpm_in);
    const float duty = rpm_out.duty_out;
    _rpm_loop_active = rpm_out.active;

    {
        WITH_SEMAPHORE(_sem);
        _cmd_update_ms = now_ms;
        _cmd_duty = duty;
    }
    const bool sample_fresh = online && (now_ms - status1_ms <= STATUS1_FRESH_MS);

    // The rear motor supplies pitch torque. Report telemetry loss without commanding a mode change.
    if (armed && !online && !_reported_loss) {
        _reported_loss = true;
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC: rear ESC %d STATUS1 lost", int(_can_id));
    } else if (_reported_loss && online) {
        _reported_loss = false;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VESC: rear ESC %d STATUS1 restored", int(_can_id));
    } else if (!armed) {
        _reported_loss = false;
    }

    if (!armed || !sample_fresh || _motors == nullptr ||
        _motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN ||
        fabsf(duty) <= OUTPUT_FAULT_CMD_DUTY) {
        _output_fault_start_ms = 0;
        if (!armed) {
            _reported_output_fault = false;
        }
    } else if (abs(current_da) >= OUTPUT_FAULT_MIN_CURRENT_DA &&
               abs(duty_milli) >= OUTPUT_FAULT_MIN_DUTY_MILLI) {
        _output_fault_start_ms = 0;
        if (_reported_output_fault) {
            _reported_output_fault = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VESC: rear ESC %d output fault cleared", int(_can_id));
        }
    } else if (_output_fault_start_ms == 0) {
        // A coasting motor can still report duty after the ESC has cut motor current.
        _output_fault_start_ms = now_ms;
    } else if (!_reported_output_fault && now_ms - _output_fault_start_ms >= OUTPUT_FAULT_MS) {
        _reported_output_fault = true;
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC: rear ESC %d output fault", int(_can_id));
    }

    const bool any_fault = _reported_loss || _reported_output_fault;
    if (armed && any_fault && !_logged_unhealthy) {
        _logged_unhealthy = true;
#if HAL_LOGGING_ENABLED
        AP::logger().Write_Error(LogErrorSubsystem::THRUST_LOSS_CHECK, LogErrorCode::UNHEALTHY);
#endif
    } else if (armed && !any_fault && _logged_unhealthy) {
        _logged_unhealthy = false;
#if HAL_LOGGING_ENABLED
        AP::logger().Write_Error(LogErrorSubsystem::THRUST_LOSS_CHECK, LogErrorCode::ERROR_RESOLVED);
#endif
    } else if (!armed) {
        _logged_unhealthy = false;
    }

#if HAL_LOGGING_ENABLED
    if (now_ms - _last_log_ms >= 20U) {
        _last_log_ms = now_ms;
        float s_rpm = 0.0f;
        float m_duty = 0.0f;
        float curr_a = 0.0f;
        float temp_c = 0.0f;
        float volt_v = 0.0f;
        uint8_t st_flags = 0;
        {
            WITH_SEMAPHORE(_sem);
            s_rpm = _status1_signed_rpm;
            m_duty = _status1_duty_milli * 0.001f;
            curr_a = _status1_current_da * 0.1f;
            temp_c = _fet_temp_ddeg * 0.1f;
            volt_v = _input_voltage_dv * 0.1f;
            if (online) { st_flags |= (1U << 0); }
            if (status1_fresh(now_ms)) { st_flags |= (1U << 1); }
            if (_reported_output_fault) { st_flags |= (1U << 2); }
            const bool diag1_fresh = _have_diag1 && (now_ms - _diag1_ms <= STATUS_TIMEOUT_MS);
            if (diag1_fresh && _diag1_fault_now != 0) { st_flags |= (1U << 3); }
            if (diag1_fresh && (_diag1_status_drv & 0x8000U) != 0U) { st_flags |= (1U << 4); }
            if (_rpm_loop_active) { st_flags |= (1U << 5); }
        }
        // @LoggerMessage: M22V
        // @Description: M22 rear VESC CAN telemetry with signed RPM
        // @Field: TimeUS: Time since system startup
        // @Field: RPM: Signed mechanical RPM (negative = reverse)
        // @Field: CDty: Commanded duty cycle (-1..1)
        // @Field: MDty: Measured duty cycle (-1..1)
        // @Field: Curr: Motor current from STATUS1 (A)
        // @Field: Temp: FET temperature (degC)
        // @Field: Volt: Input voltage (V)
        // @Field: St: Bitmask: bit0=online, bit1=status1_fresh, bit2=output_fault, bit3=vesc_fault, bit4=last_gasp, bit5=rpm_loop_active
        AP::logger().WriteStreaming("M22V", "TimeUS,RPM,CDty,MDty,Curr,Temp,Volt,St", "QffffffB",
                                    AP_HAL::micros64(), s_rpm, duty, m_duty, curr_a, temp_c, volt_v, st_flags);
    }
#endif

    // Drain VESC diagnostic blackbox queues (M22D / M22R) and emit edge-triggered GCS alerts
    Diag1Sample d1_local[DIAG1_Q_SIZE];
    uint8_t d1_n = 0;
    Diag2Sample d2_local[DIAG2_Q_SIZE];
    uint8_t d2_n = 0;
    {
        WITH_SEMAPHORE(_sem);
        const uint32_t sem_now_ms = AP_HAL::millis();
        // Independent timeout flush: if DIAG2 reported a crash and DIAG3 never arrived within 1500 ms,
        // emit exactly one PC=0 fallback M22R and lock this crash generation until next VESC reboot.
        if (_have_diag2 && ((_diag2_latest.boot_crash >> 4) != 0U) &&
            !_have_diag3 && !_diag3_logged && !_diag3_fallback_done &&
            _diag2_waiting_diag3 &&
            int32_t(sem_now_ms - _diag2_wait_diag3_ms) >= 1500) {
            _diag3_fallback_done = true;
            _diag3_logged = true;
            _diag2_waiting_diag3 = false;
            _diag2_wait_diag3_ms = 0;
            enqueue_diag2_locked(_diag2_latest);
        }
        while (_diag1_q_count > 0 && d1_n < DIAG1_Q_SIZE) {
            d1_local[d1_n++] = _diag1_q[_diag1_q_head];
            _diag1_q_head = (_diag1_q_head + 1U) % DIAG1_Q_SIZE;
            _diag1_q_count--;
        }
        while (_diag2_q_count > 0 && d2_n < DIAG2_Q_SIZE) {
            d2_local[d2_n++] = _diag2_q[_diag2_q_head];
            _diag2_q_head = (_diag2_q_head + 1U) % DIAG2_Q_SIZE;
            _diag2_q_count--;
        }
    }

    for (uint8_t i = 0; i < d1_n; i++) {
        const Diag1Sample &s = d1_local[i];
#if HAL_LOGGING_ENABLED
        // @LoggerMessage: M22W
        // @Description: M22 VESC real-time fault, DRV8301, and 20kHz min input voltage diagnostics
        // @Field: TimeUS: Arrival timestamp on flight controller
        // @Field: Flt: Active VESC mc_fault_code
        // @Field: LFlt: Latched most recent non-zero VESC fault code
        // @Field: Drv: Bits 0..11 DRV8301 faults, b12 nFAULT, b13 gateEn, b14 timeout, b15 lastGasp
        // @Field: VMin: Window minimum raw ADC input voltage (V)
        // @Field: FCnt: Wrapping fault event count since VESC boot
        // @Field: Flg: Bits 0..3 seq, b4 BOR3, b5 emergency, b6 prevCrash, b7 IWDGboot
        AP::logger().WriteStreaming("M22W", "TimeUS,Flt,LFlt,Drv,VMin,FCnt,Flg", "QBBHfBB",
                                    s.time_us,
                                    s.fault_now,
                                    s.fault_latched,
                                    s.status_drv,
                                    s.vin_min_cv * 0.01f,
                                    s.fault_count,
                                    s.flags_seq);
#endif
        if (s.fault_now != _reported_vesc_fault) {
            _reported_vesc_fault = s.fault_now;
            if (s.fault_now != 0) {
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC %d fault: %s (%u) drv=0x%03x vMin=%.2fV",
                              int(_can_id), vesc_fault_name(s.fault_now), unsigned(s.fault_now),
                              unsigned(s.status_drv & 0x0FFFU), double(s.vin_min_cv * 0.01f));
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VESC %d fault cleared", int(_can_id));
            }
        }
        const bool lg = (s.status_drv & 0x8000U) != 0U;
        const bool emerg = (s.flags_seq & (1U << 5)) != 0U;
        if (lg && (!_reported_last_gasp || (emerg && (now_ms - _last_gasp_alert_ms >= 1000U)))) {
            _reported_last_gasp = true;
            _last_gasp_alert_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC %d LAST-GASP power drop! vMin=%.2fV",
                          int(_can_id), double(s.vin_min_cv * 0.01f));
        } else if (!lg) {
            _reported_last_gasp = false;
        }
    }

    for (uint8_t i = 0; i < d2_n; i++) {
        const Diag2Sample &s = d2_local[i];
#if HAL_LOGGING_ENABLED
        // @LoggerMessage: M22R
        // @Description: M22 VESC reset reason, crash forensic blackbox, and VESC-side CAN ESR stats
        // @Field: TimeUS: Frame arrival timestamp on flight controller
        // @Field: Rst: Boot RCC->CSR bits 31..24 (0xFF = live CRASH 0xE3 bare-metal frame)
        // @Field: BSeq: Bits 0..3 boot count, bits 4..7 crash kind (1=HF 2=MM 3=BF 4=UF 5=Halt 6=NMI)
        // @Field: UpS: VESC uptime seconds (or vin_cv on live CRASH 0xE3 frame)
        // @Field: Tec: VESC STM32 CAN1 transmit error counter
        // @Field: Rec: VESC STM32 CAN1 receive error counter
        // @Field: Esr: VESC CAN1 ESR flags/LEC and RX overflow bit7
        // @Field: CErr: VESC CAN RX overflow + TX failure count
        // @Field: PC: Crash stacked PC or halt return address
        // @Field: Cfsr: Crash SCB->CFSR or halt ASCII tag (or cached fault on live CRASH 0xE3)
        AP::logger().WriteStreaming("M22R", "TimeUS,Rst,BSeq,UpS,Tec,Rec,Esr,CErr,PC,Cfsr", "QBBHBBBBII",
                                    s.time_us,
                                    s.rcc_csr,
                                    s.boot_crash,
                                    s.uptime_s,
                                    s.can_tec,
                                    s.can_rec,
                                    s.can_esr_flags,
                                    s.can_err_cnt,
                                    s.crash_pc,
                                    s.crash_cfsr);
#endif
        if (s.is_live_crash) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC %d CRASH! kind=%u flt=%u pc=0x%08lx v=%.2fV",
                          int(_can_id), unsigned(s.boot_crash >> 4), unsigned(s.crash_cfsr),
                          (unsigned long)s.crash_pc, double(s.uptime_s * 0.01f));
            continue;
        }
        const uint8_t boot_seq = s.boot_crash & 0x0FU;
        const uint8_t crash_kind = s.boot_crash >> 4;
        if (_have_prev_uptime) {
            if ((s.uptime_s + 2U < _prev_uptime_s) || (boot_seq != _prev_boot_seq)) {
                _reported_boot_anom = false;
                _reported_crash_pc = false;
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "VESC %d REBOOTED! csr=0x%02x cr=%u up=%us",
                              int(_can_id), unsigned(s.rcc_csr), unsigned(crash_kind), unsigned(s.uptime_s));
            }
        }
        _have_prev_uptime = true;
        _prev_uptime_s = s.uptime_s;
        _prev_boot_seq = boot_seq;

        const bool abnormal_csr = ((s.rcc_csr & 0xE0U) != 0U) ||
                                  (((s.rcc_csr & 0x02U) != 0U) && ((s.rcc_csr & 0x08U) == 0U));
        if (!_reported_boot_anom && (abnormal_csr || crash_kind != 0U)) {
            _reported_boot_anom = true;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VESC %d prev reset: csr=0x%02x cr=%u boot=%u",
                          int(_can_id), unsigned(s.rcc_csr), unsigned(crash_kind), unsigned(boot_seq));
        }
        if (!_reported_crash_pc && crash_kind != 0U && (s.crash_pc != 0U || s.crash_cfsr != 0U)) {
            _reported_crash_pc = true;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VESC %d crash: pc=0x%08lx cfsr=0x%08lx",
                          int(_can_id), (unsigned long)s.crash_pc, (unsigned long)s.crash_cfsr);
        }
    }
}

bool AP_VESC_CAN::get_rear_telem(float &signed_rpm, float &cmd_duty, float &meas_duty, bool &healthy) const
{
    if (!_registered) {
        return false;
    }
    WITH_SEMAPHORE(_sem);
    const uint32_t now_ms = AP_HAL::millis();
    signed_rpm = _status1_signed_rpm;
    cmd_duty = _cmd_duty;
    meas_duty = _status1_duty_milli * 0.001f;
    healthy = _have_status1 && (now_ms - _status1_ms <= STATUS_TIMEOUT_MS) && !_reported_output_fault;
    return true;
}

bool AP_VESC_CAN::get_tx_frame(AP_HAL::CANFrame &frame, uint32_t &interval_us)
{
    const uint16_t rate = constrain_int16(_rate_hz.get(), 20, 250);
    interval_us = (1000000U + rate - 1U) / rate;
    const uint16_t timeout_ms = constrain_int16(_timeout_ms.get(), 20, 500);
    float duty = 0.0f;
    {
        WITH_SEMAPHORE(_sem);
        if (AP_HAL::millis() - _cmd_update_ms <= timeout_ms) {
            duty = _cmd_duty;
        }
    }
    // Safety and arming can change between two motor output updates.
    const int32_t scaled = output_allowed() ? lrintf(duty * 100000.0f) : 0;
    const uint8_t packet = scaled != 0 ? SET_DUTY : SET_CURRENT;
    uint8_t payload[4];
    put_be32_ptr(payload, uint32_t(scaled));
    const uint32_t id = AP_HAL::CANFrame::FlagEFF | (uint32_t(packet) << 8) | uint32_t(_can_id);
    frame = AP_HAL::CANFrame(id, payload, sizeof(payload), false);
    return true;
}

void AP_VESC_CAN::enqueue_diag2_locked(const Diag2Sample &sample)
{
    const uint8_t tail = (_diag2_q_head + _diag2_q_count) % DIAG2_Q_SIZE;
    if (_diag2_q_count < DIAG2_Q_SIZE) {
        _diag2_q[tail] = sample;
        _diag2_q_count++;
    } else {
        const uint8_t last = (_diag2_q_head + DIAG2_Q_SIZE - 1U) % DIAG2_Q_SIZE;
        _diag2_q[last] = sample;
    }
}

void AP_VESC_CAN::handle_frame(const AP_HAL::CANFrame &frame)
{
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
    if ((id & 0xffU) != uint32_t(_can_id)) {
        return;
    }

#if HAL_WITH_ESC_TELEM
    TelemetryData telemetry {};
    uint16_t telemetry_mask = 0;
#endif
    switch (id >> 8) {
    case STATUS1: {
        if (frame.dlc != 8) {
            return;
        }
        const float signed_rpm = float(int32_t(be32toh_ptr(frame.data))) / MAX(1, _pole_pairs.get());
        {
            WITH_SEMAPHORE(_sem);
            _status1_ms = AP_HAL::millis();
            _have_status1 = true;
            _status1_signed_rpm = signed_rpm;
            _status1_current_da = int16_t(be16toh_ptr(&frame.data[4]));
            _status1_duty_milli = int16_t(be16toh_ptr(&frame.data[6]));
        }
#if HAL_WITH_ESC_TELEM
        // The notch filter needs rotational speed in both directions.
        update_rpm(ESC_INDEX, fabsf(signed_rpm));
#endif
        return;
    }

    case STATUS4: {
        if (frame.dlc != 8) {
            return;
        }
        const int16_t temp = int16_t(be16toh_ptr(frame.data));
        {
            WITH_SEMAPHORE(_sem);
            _fet_temp_ddeg = temp;
            _have_status4 = true;
        }
#if HAL_WITH_ESC_TELEM
        telemetry.temperature_cdeg = constrain_int32(int32_t(temp) * 10, INT16_MIN, INT16_MAX);
        // STATUS4 reports DC input current, which the battery monitor can use.
        telemetry.current = int16_t(be16toh_ptr(&frame.data[4])) * 0.1f;
        telemetry_mask = TelemetryType::TEMPERATURE | TelemetryType::CURRENT;
#endif
        break;
    }

    case STATUS5: {
        if (frame.dlc < 6 || frame.dlc > 8) {
            return;
        }
        const int16_t voltage = int16_t(be16toh_ptr(&frame.data[4]));
        {
            WITH_SEMAPHORE(_sem);
            _input_voltage_dv = voltage;
            _status5_ms = AP_HAL::millis();
            _have_status5 = true;
        }
#if HAL_WITH_ESC_TELEM
        telemetry.voltage = voltage * 0.1f;
        telemetry_mask = TelemetryType::VOLTAGE;
#endif
        break;
    }

    case DIAG1: {
        if (frame.dlc != 8) {
            return;
        }
        Diag1Sample s {};
        s.time_us = AP_HAL::micros64();
        s.fault_now = frame.data[0];
        s.fault_latched = frame.data[1];
        s.status_drv = be16toh_ptr(&frame.data[2]);
        s.vin_min_cv = be16toh_ptr(&frame.data[4]);
        s.fault_count = frame.data[6];
        s.flags_seq = frame.data[7];
        {
            WITH_SEMAPHORE(_sem);
            _have_diag1 = true;
            _diag1_ms = AP_HAL::millis();
            _diag1_fault_now = s.fault_now;
            _diag1_status_drv = s.status_drv;
            const uint8_t tail = (_diag1_q_head + _diag1_q_count) % DIAG1_Q_SIZE;
            if (_diag1_q_count < DIAG1_Q_SIZE) {
                _diag1_q[tail] = s;
                _diag1_q_count++;
            } else {
                const uint8_t last = (_diag1_q_head + DIAG1_Q_SIZE - 1U) % DIAG1_Q_SIZE;
                _diag1_q[last] = s;
            }
        }
        return;
    }

    case DIAG2: {
        if (frame.dlc != 8) {
            return;
        }
        const uint64_t t_us = AP_HAL::micros64();
        {
            WITH_SEMAPHORE(_sem);
            const uint32_t now_ms = AP_HAL::millis();
            const uint8_t new_boot_crash = frame.data[1];
            const uint16_t new_uptime = be16toh_ptr(&frame.data[2]);
            if (_have_diag2 &&
                ((new_uptime + 2U < _diag2_latest.uptime_s) ||
                 ((new_boot_crash & 0x0FU) != (_diag2_latest.boot_crash & 0x0FU)))) {
                // VESC rebooted: reset per-boot DIAG3 pairing and fallback generation lock
                _have_diag3 = false;
                _diag3_logged = false;
                _diag3_fallback_done = false;
                _diag3_pc = 0;
                _diag3_cfsr = 0;
                _diag2_waiting_diag3 = false;
                _diag2_wait_diag3_ms = 0;
            }
            _have_diag2 = true;
            _diag2_latest.time_us = t_us;
            _diag2_latest.rcc_csr = frame.data[0];
            _diag2_latest.boot_crash = new_boot_crash;
            _diag2_latest.uptime_s = new_uptime;
            _diag2_latest.can_tec = frame.data[4];
            _diag2_latest.can_rec = frame.data[5];
            _diag2_latest.can_esr_flags = frame.data[6];
            _diag2_latest.can_err_cnt = frame.data[7];
            _diag2_latest.is_live_crash = false;
            bool enqueue_now = true;
            if ((new_boot_crash >> 4) != 0U) {
                if (_diag3_logged || _diag3_fallback_done) {
                    // Already emitted one M22R (combined or timeout fallback) for this crash generation:
                    // suppress repeated 500 ms / 5 s DIAG2 frames until next VESC reboot.
                    _diag2_latest.crash_pc = _have_diag3 ? _diag3_pc : 0;
                    _diag2_latest.crash_cfsr = _have_diag3 ? _diag3_cfsr : 0;
                    _diag2_waiting_diag3 = false;
                    _diag2_wait_diag3_ms = 0;
                    enqueue_now = false;
                } else if (_have_diag3) {
                    _diag2_latest.crash_pc = _diag3_pc;
                    _diag2_latest.crash_cfsr = _diag3_cfsr;
                    _diag3_logged = true;
                    _diag2_waiting_diag3 = false;
                    _diag2_wait_diag3_ms = 0;
                    enqueue_now = true;
                } else {
                    _diag2_latest.crash_pc = 0;
                    _diag2_latest.crash_cfsr = 0;
                    if (!_diag2_waiting_diag3) {
                        _diag2_waiting_diag3 = true;
                        _diag2_wait_diag3_ms = now_ms;
                        enqueue_now = false;
                    } else if (int32_t(now_ms - _diag2_wait_diag3_ms) < 1500) {
                        enqueue_now = false;
                    } else {
                        _diag3_fallback_done = true;
                        _diag3_logged = true;
                        _diag2_waiting_diag3 = false;
                        _diag2_wait_diag3_ms = 0;
                        enqueue_now = true;
                    }
                }
            } else {
                _diag2_latest.crash_pc = 0;
                _diag2_latest.crash_cfsr = 0;
                _diag2_waiting_diag3 = false;
                _diag2_wait_diag3_ms = 0;
            }
            if (enqueue_now) {
                enqueue_diag2_locked(_diag2_latest);
            }
        }
        return;
    }

    case DIAG3: {
        if (frame.dlc != 8) {
            return;
        }
        const uint64_t t_us = AP_HAL::micros64();
        const uint32_t pc = be32toh_ptr(&frame.data[0]);
        const uint32_t cfsr = be32toh_ptr(&frame.data[4]);
        {
            WITH_SEMAPHORE(_sem);
            if (_diag3_logged || _diag3_fallback_done) {
                // Crash generation already logged (combined or fallback): suppress repeat/late DIAG3
                return;
            }
            _have_diag3 = true;
            _diag3_pc = pc;
            _diag3_cfsr = cfsr;
            // Only enqueue one combined M22R once matching DIAG2 exists (avoid duplicates / zero-CSR records)
            if (_have_diag2 && ((_diag2_latest.boot_crash >> 4) != 0U)) {
                Diag2Sample snap = _diag2_latest;
                snap.time_us = t_us;
                snap.crash_pc = pc;
                snap.crash_cfsr = cfsr;
                snap.is_live_crash = false;
                _diag3_logged = true;
                _diag2_waiting_diag3 = false;
                _diag2_wait_diag3_ms = 0;
                enqueue_diag2_locked(snap);
            }
        }
        return;
    }

    case CRASH: {
        if (frame.dlc != 8) {
            return;
        }
        Diag2Sample snap {};
        snap.time_us = AP_HAL::micros64();
        snap.rcc_csr = 0xFFU;
        snap.boot_crash = uint8_t((frame.data[0] & 0x0FU) << 4);
        snap.uptime_s = be16toh_ptr(&frame.data[2]); // vin_cv on live CRASH frame
        snap.crash_pc = be32toh_ptr(&frame.data[4]);
        snap.crash_cfsr = frame.data[1]; // cached mc_fault_code
        snap.is_live_crash = true;
        {
            WITH_SEMAPHORE(_sem);
            enqueue_diag2_locked(snap);
        }
        return;
    }

    default:
        return;
    }
#if HAL_WITH_ESC_TELEM
    update_telem_data(ESC_INDEX, telemetry, telemetry_mask);
#endif
}

bool AP_VESC_CAN::status1_fresh(uint32_t now_ms) const
{
    return _have_status1 && now_ms - _status1_ms < STATUS_TIMEOUT_MS;
}

bool AP_VESC_CAN::pre_arm_check(char *fail_msg, uint8_t fail_msg_len) const
{
    const char *reason;
    if (_id.get() < -1 || _id.get() > 253) {
        reason = "invalid CAN ID";
    } else if (_id.get() != _can_id) {
        reason = "reboot after changing VESC_ID";
    } else if (_can_id == -1) {
        return true;
    } else if (!_registered) {
        reason = "joint CAN bus unavailable";
    } else if (!SRV_Channels::function_assigned(SRV_Channel::k_motor5)) {
        reason = "Motor5 not assigned";
    } else if (_motors == nullptr || !_motors->rear_reversible()) {
        reason = "M22 MOT_REAR_REV required";
    } else if (_rpm_kp.get() < 0.0f || _rpm_kp.get() > 2.5f) {
        reason = "invalid VESC_RPM_KP (0..2.5)";
    } else if (_rpm_kp.get() > 0.0f && (_rpm_scale.get() < 5000.0f || _rpm_scale.get() > 60000.0f)) {
        reason = "invalid VESC_RPM_SC (5000..60000)";
    } else if (_rpm_boost_max.get() < 0.0f || _rpm_boost_max.get() > 0.30f) {
        reason = "invalid VESC_RPM_BMAX (0..0.30)";
    } else if (_rpm_volt_ref.get() < 0.0f || (_rpm_volt_ref.get() > 0.0f && (_rpm_volt_ref.get() < 10.0f || _rpm_volt_ref.get() > 60.0f))) {
        reason = "invalid VESC_RPM_VREF (0 or 10..60)";
    } else {
        WITH_SEMAPHORE(_sem);
        if (!status1_fresh(AP_HAL::millis())) {
            reason = "no recent STATUS1";
        } else if (_have_status4 && (_fet_temp_ddeg < -400 || _fet_temp_ddeg >= 850)) {
            reason = "FET temperature out of range";
        } else if (_have_status5 && _input_voltage_dv <= 0) {
            reason = "invalid input voltage";
        } else if (_have_diag1 && (AP_HAL::millis() - _diag1_ms <= STATUS_TIMEOUT_MS) && _diag1_fault_now != 0) {
            hal.util->snprintf(fail_msg, fail_msg_len, "VESC: active fault %s (%u)",
                               vesc_fault_name(_diag1_fault_now), unsigned(_diag1_fault_now));
            return false;
        } else {
            return true;
        }
    }
    hal.util->snprintf(fail_msg, fail_msg_len, "VESC: %s", reason);
    return false;
}

AP_VESC_CAN *AP::vesc_can()
{
    return AP_VESC_CAN::get_singleton();
}

#endif // AP_VESC_CAN_ENABLED
