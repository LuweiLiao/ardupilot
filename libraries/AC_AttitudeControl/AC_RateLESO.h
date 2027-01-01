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
    // l2_scale (0..1) scales only the disturbance-state innovation gain; 1 = nominal observer.
    // Used by the M22 contact-freeze timeout release (gain ramps 0 -> 1, see AC_AttitudeControl_Multi).
    float update(float gyro_rads, float u_eff_prev, float dt, bool active, bool saturated, float b0_scale = 1.0f,
                 float l2_scale = 1.0f);

    // M22 contact-state snapshot hold: _z1 keeps tracking the gyro through the normal
    // predictor/corrector (so un-freezing is bumpless), _z2 is pinned to z2_snap (no
    // innovation integration). A non-finite z2_snap pins _z2 at its current value.
    // Output obeys MAX_COMP_OUT, the f_limit state clamp and the ramp-in gain.
    float hold_at_snapshot(float gyro_rads, float u_eff_prev, float dt, float z2_snap, float b0_scale = 1.0f);

    // Same _z1 tracking as hold_at_snapshot(), but _z2 relaxes exponentially toward
    // z2_target with time constant tc (s): z2 += (z2_target - z2) * (1 - exp(-dt / tc)).
    // tc <= 0 (or non-finite) snaps in one step. Used by M22 two-stage detach and freeze timeout.
    float relax_toward(float gyro_rads, float u_eff_prev, float dt, float z2_target, float tc, float b0_scale = 1.0f);


    bool enabled() const;
    float omega_hat() const { return _z1; }
    float f_hat() const { return _z2; }
    float u_eff() const { return _last_u_eff; }
    float u_lag() const { return _u_lag; }
    float u_eso() const { return _last_u_eso; }

private:
    bool read_params(float &wo, float &b0, float &tau, float &lam) const;
    // Shared _z1/_u_lag predictor-corrector step with a caller-imposed _z2 (hold / relax paths).
    // Returns false (after reset()) on invalid parameters or inputs.
    bool step_tracking(float gyro_rads, float u_eff_prev, float dt, float b0_scale,
                       float &b0_eff, float &lam, float &f_limit);
    float finish_output(float b0_eff, float lam);

    AP_Float _wo;     // Observer bandwidth omega_o (rad/s), 0 disables
    AP_Float _b0;     // Nominal control effectiveness (rad/s^2 per unit normalized input)
    AP_Float _tau;    // First-order actuator lag time constant (s), 0 disables lag sync
    AP_Float _lam;    // Compensation scale factor lambda [0..1], 0 = shadow observer-only mode

    float _z1{0.0f};
    float _z2{0.0f};
    float _u_lag{0.0f};
    float _ramp_gain{0.0f};
    float _last_u_eff{0.0f};
    float _last_u_eso{0.0f};
    bool  _initialized{false};
};
