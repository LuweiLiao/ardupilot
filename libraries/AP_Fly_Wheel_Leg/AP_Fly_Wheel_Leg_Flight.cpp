// 飞行档轮端保护、离地锁存和触地处理。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_Arming/AP_Arming.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>

bool AP_Fly_Wheel_Leg::flight_wheel_range_blocked() const
{
    if (_wheel_control_mode != WheelControlMode_Flight) {
        return false;
    }
    if (!_down_rf_healthy) {
        return true;
    }

    const float flight_rf_limit_cm = MAX(0.0f, _ctrl_params.flight.flight_wheel_rf_cm.get());
    return _down_rf_cm_filt > flight_rf_limit_cm;
}

bool AP_Fly_Wheel_Leg::flight_integrator_hold(uint32_t now_ms) const
{
    if (_wheel_control_mode != WheelControlMode_Flight) {
        return false;
    }

    const uint32_t touchdown_i_hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.flight.touchdown_integrator_hold_ms.get());
    const bool in_touchdown_grace = _last_touchdown_ms != 0U && (now_ms - _last_touchdown_ms) < touchdown_i_hold_ms;
    return _wheel_airborne_inhibit || in_touchdown_grace;
}

bool AP_Fly_Wheel_Leg::unlock_integrator_hold(uint32_t now_ms) const
{
    if (_wheel_control_mode == WheelControlMode_Stop) {
        return false;
    }

    const uint32_t unlock_i_hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.flight.unlock_integrator_hold_ms.get());
    return _last_unlock_ms != 0U && (now_ms - _last_unlock_ms) < unlock_i_hold_ms;
}

void AP_Fly_Wheel_Leg::reset_wheel_air_state()
{
    _wheel_airborne_inhibit = false;
}

void AP_Fly_Wheel_Leg::update_wheel_air_state(bool wheel_control_enabled, bool flight_mode_active)
{
    const Vector3f &accel_body = AP::ins().get_accel();
    _accel_z_mss = accel_body.z;
    _accel_z_ef_g = fabsf(_accel_z_mss) / GRAVITY_MSS;

    if (!wheel_control_enabled || !flight_mode_active) {
        reset_wheel_air_state();
        return;
    }

    if (_ctrl_params.flight.airborne_detect_enable.get() <= 0) {
        reset_wheel_air_state();
        return;
    }

    const float flight_rf_limit_cm = MAX(0.0f, _ctrl_params.flight.flight_wheel_rf_cm.get());
    const bool rf_says_low = _down_rf_healthy && _down_rf_cm_filt < flight_rf_limit_cm;
    const bool az_up_hard_impact = _accel_z_mss < -MAX(0.0f, _ctrl_params.flight.touchdown_az_up_ms2.get());
    const float airborne_rf_cm = MAX(0.0f, _ctrl_params.flight.airborne_latch_rf_cm.get());
    const bool rf_says_airborne = _down_rf_healthy && _down_rf_cm_filt > airborne_rf_cm;
    const float airborne_z_g_max = MAX(0.0f, _ctrl_params.flight.airborne_z_g_max.get());
    const float touchdown_z_g_trigger = MAX(0.0f, _ctrl_params.flight.touchdown_z_g_trigger.get());

    if (!_wheel_airborne_inhibit) {
        if (rf_says_airborne && _accel_z_ef_g < airborne_z_g_max) {
            _wheel_airborne_inhibit = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] AIRBORNE LATCH: rf=%.1f>%.0f azG=%.2f<%.2f",
                          (double)_down_rf_cm_filt,
                          (double)airborne_rf_cm,
                          (double)_accel_z_ef_g,
                          (double)airborne_z_g_max);
        }
        return;
    }

    const bool az_hard_impact = _accel_z_ef_g >= touchdown_z_g_trigger || az_up_hard_impact;
    if (az_hard_impact && rf_says_low) {
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                      "[FWL] TOUCHDOWN: azG=%.2f rf=%.1f",
                      (double)_accel_z_ef_g,
                      (double)_down_rf_cm_filt);
        force_disarm_on_touchdown();
        reset_wheel_air_state();
        reset_controllers();
        _last_touchdown_ms = AP_HAL::millis();
    }
}

void AP_Fly_Wheel_Leg::force_disarm_on_touchdown()
{
    AP_Arming *arming = AP_Arming::get_singleton();
    if (arming == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] disarm: arming singleton null");
        return;
    }
    if (!arming->is_armed()) {
        return;
    }

    const bool ok = arming->disarm(AP_Arming::Method::TERMINATION, false);
    GCS_SEND_TEXT(ok ? MAV_SEVERITY_NOTICE : MAV_SEVERITY_ERROR,
                  "[FWL] disarm touchdown ret=%d",
                  (int)ok);
}
