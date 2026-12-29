#pragma once

#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>

// Single-axis 2nd-order discrete lag-synchronized Linear Extended State Observer (LESO)
// for rate-loop disturbance estimation and rejection:
//   omega_dot = b0 * u_lag + f,  f_dot = 0
// Discrete current-estimator pole placement at p = exp(-wo * dt).
class AC_RateLESO {
public:
    AC_RateLESO() {
        AP_Param::setup_object_defaults(this, var_info);
    }

    static const struct AP_Param::GroupInfo var_info[];

    // Hard safety clamps on disturbance compensation and internal state
    static constexpr float MAX_COMP_OUT = 0.35f;
    static constexpr float MAX_STATE_RATIO = 0.50f;
    static constexpr float MIN_B0 = 0.5f;
    static constexpr float MAX_B0 = 200.0f;
    static constexpr float MAX_WO = 30.0f;
    static constexpr float MAX_TAU = 0.25f;
    static constexpr float RAMP_IN_TIME_S = 0.5f;

    void reset();
    float relax(float gyro_rads, float u_eff_prev, float dt, float tc, float b0_scale = 1.0f);
    float update(float gyro_rads, float u_eff_prev, float dt, bool active, bool saturated, float b0_scale = 1.0f);

    bool enabled() const;
    float omega_hat() const { return _z1; }
    float f_hat() const { return _z2; }
    float u_eff() const { return _last_u_eff; }
    float u_lag() const { return _u_lag; }
    float u_eso() const { return _last_u_eso; }

private:
    bool read_params(float &wo, float &b0, float &tau, float &lam) const;

    AP_Float _wo;     // Observer bandwidth omega_o (rad/s), 0 disables
    AP_Float _b0;     // Nominal control effectiveness (rad/s^2 per unit normalized input)
    AP_Float _tau;    // First-order actuator lag time constant (s), 0 disables lag sync
    AP_Float _lam;    // Compensation scale factor lambda [0..1], 0 = shadow observer-only mode

    float _z1;
    float _z2;
    float _u_lag;
    float _ramp_gain;
    float _last_u_eff;
    float _last_u_eso;
    bool  _initialized;
};
