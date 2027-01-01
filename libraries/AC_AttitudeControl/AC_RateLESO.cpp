#include "AC_RateLESO.h"

const AP_Param::GroupInfo AC_RateLESO::var_info[] = {
    // @Param: WO
    // @DisplayName: LESO observer bandwidth
    // @Description: Rate-loop 2nd-order LESO bandwidth omega_o (rad/s). Set to 0 to disable observer on this axis.
    // @Units: rad/s
    // @Range: 0 30
    // @User: Advanced
    AP_GROUPINFO("WO", 1, AC_RateLESO, _wo, 0.0f),

    // @Param: B0
    // @DisplayName: LESO nominal control effectiveness
    // @Description: Nominal angular acceleration per unit normalized rate-controller output (rad/s^2). Values outside 0.5..200 disable the observer.
    // @Units: rad/s/s
    // @Range: 0.5 200
    // @User: Advanced
    AP_GROUPINFO("B0", 2, AC_RateLESO, _b0, 10.0f),

    // @Param: TAU
    // @DisplayName: LESO actuator lag time constant
    // @Description: First-order actuator lag time constant for input synchronization (s). Set to 0 to disable lag sync.
    // @Units: s
    // @Range: 0 0.25
    // @User: Advanced
    AP_GROUPINFO("TAU", 3, AC_RateLESO, _tau, 0.025f),

    // @Param: LAM
    // @DisplayName: LESO disturbance compensation scale
    // @Description: Fraction of estimated disturbance compensated into rate output (0 = shadow logging only, 1 = full compensation).
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("LAM", 4, AC_RateLESO, _lam, 0.0f),

    AP_GROUPEND
};

bool AC_RateLESO::read_params(float &wo, float &b0, float &tau, float &lam) const
{
    const float raw_wo = _wo.get();
    const float raw_b0 = _b0.get();
    const float raw_tau = _tau.get();
    const float raw_lam = _lam.get();
    if (!isfinite(raw_wo) || !is_positive(raw_wo) ||
        !isfinite(raw_b0) || raw_b0 < MIN_B0 || raw_b0 > MAX_B0 ||
        !isfinite(raw_tau) || raw_tau < 0.0f ||
        !isfinite(raw_lam) || raw_lam < 0.0f) {
        return false;
    }
    wo = MIN(raw_wo, MAX_WO);
    b0 = raw_b0;
    tau = MIN(raw_tau, MAX_TAU);
    lam = MIN(raw_lam, 1.0f);
    return true;
}

void AC_RateLESO::reset()
{
    _z1 = 0.0f;
    _z2 = 0.0f;
    _u_lag = 0.0f;
    _ramp_gain = 0.0f;
    _last_u_eff = 0.0f;
    _last_u_eso = 0.0f;
    _initialized = false;
}

bool AC_RateLESO::enabled() const
{
    float wo, b0, tau, lam;
    return read_params(wo, b0, tau, lam);
}

float AC_RateLESO::relax(float gyro_rads, float u_eff_prev, float dt, float tc, float b0_scale)
{
    float wo, b0, tau, lam;
    if (!read_params(wo, b0, tau, lam) ||
        !isfinite(gyro_rads) || !isfinite(u_eff_prev) ||
        !is_positive(dt) || !isfinite(dt) || dt > 0.1f) {
        reset();
        return 0.0f;
    }
    const float b0_sc = (isfinite(b0_scale) && is_positive(b0_scale)) ? constrain_float(b0_scale, 0.05f, 20.0f) : 1.0f;
    const float b0_eff = b0 * b0_sc;
    const float u_in = constrain_float(u_eff_prev, -1.0f, 1.0f);
    _z1 = gyro_rads;
    // _u_lag tracks physical control acceleration b0_eff * u_in (rad/s^2) so state is invariant across b0_sc changes (Final-A P1-N2)
    _u_lag = b0_eff * u_in;
    _last_u_eff = u_in;
    const float alpha = (is_positive(tc) && isfinite(tc)) ? constrain_float(dt / tc, 0.0f, 1.0f) : 1.0f;
    _z2 -= alpha * _z2;
    _ramp_gain -= alpha * _ramp_gain;
    if (!isfinite(_z2) || !isfinite(_ramp_gain)) {
        reset();
        return 0.0f;
    }
    _initialized = true;
    const float comp_unit = constrain_float(-_z2 / b0_eff, -MAX_COMP_OUT, MAX_COMP_OUT);
    _last_u_eso = (lam * _ramp_gain) * comp_unit;
    return _last_u_eso;
}

float AC_RateLESO::update(float gyro_rads, float u_eff_prev, float dt, bool active, bool saturated, float b0_scale,
                          float l2_scale)
{
    float wo, b0, tau, lam;
    if (!active || !read_params(wo, b0, tau, lam) ||
        !isfinite(gyro_rads) || !isfinite(u_eff_prev) ||
        !is_positive(dt) || !isfinite(dt) || dt > 0.1f) {
        reset();
        return 0.0f;
    }

    const float b0_sc = (isfinite(b0_scale) && is_positive(b0_scale)) ? constrain_float(b0_scale, 0.05f, 20.0f) : 1.0f;
    const float b0_eff = b0 * b0_sc;
    const float u_in = constrain_float(u_eff_prev, -1.0f, 1.0f);
    const float alpha_in = b0_eff * u_in;  // physical control acceleration (rad/s^2), never falsely clipped at +-1
    _last_u_eff = u_in;

    if (!_initialized) {
        _z1 = gyro_rads;
        _z2 = 0.0f;
        _u_lag = alpha_in;
        _ramp_gain = 0.0f;
        _last_u_eso = 0.0f;
        _initialized = true;
        return 0.0f;
    }

    // 1. Lag-synchronize physical control angular acceleration (invariant across b0_sc changes!)
    if (is_positive(tau)) {
        const float a_tau = dt / (tau + dt);
        _u_lag += a_tau * (alpha_in - _u_lag);
    } else {
        _u_lag = alpha_in;
    }

    // 2. ZOH prediction across dt using lag-synchronized physical acceleration + disturbance acceleration _z2
    const float z1_pred = _z1 + dt * (_u_lag + _z2);
    const float z2_pred = _z2;

    // 3. Current-estimator correction with double pole at p = exp(-wo * dt)
    const float p = expf(-wo * dt);
    const float one_minus_p = 1.0f - p;
    const float l1 = 1.0f - p * p;
    const float l2 = (one_minus_p * one_minus_p) / dt;
    const float innov = gyro_rads - z1_pred;

    _z1 = z1_pred + l1 * innov;
    const float f_limit = MAX_STATE_RATIO * MAX(b0, b0_eff);
    if (saturated) {
        // Freeze growth during saturation but bleed the stored disturbance
        // estimate gently.  Keeping a stale opposite-sign z2 locked forever
        // causes a step when the actuator leaves saturation.
        _z2 = constrain_float(0.995f * z2_pred, -f_limit, f_limit);
    } else {
        const float l2_sc = isfinite(l2_scale) ? constrain_float(l2_scale, 0.0f, 1.0f) : 1.0f;
        _z2 = constrain_float(z2_pred + l2_sc * l2 * innov, -f_limit, f_limit);
    }

    // Smoothly ramp compensation authority from 0 -> 1 after liftoff / re-init
    _ramp_gain = MIN(1.0f, _ramp_gain + dt / RAMP_IN_TIME_S);

    if (!isfinite(_z1) || !isfinite(_z2) || !isfinite(_u_lag) || !isfinite(_ramp_gain)) {
        reset();
        return 0.0f;
    }

    const float comp_unit = constrain_float(-_z2 / b0_eff, -MAX_COMP_OUT, MAX_COMP_OUT);
    _last_u_eso = (lam * _ramp_gain) * comp_unit;
    return _last_u_eso;
}

bool AC_RateLESO::step_tracking(float gyro_rads, float u_eff_prev, float dt, float b0_scale,
                                float &b0_eff, float &lam, float &f_limit)
{
    float wo, b0, tau;
    if (!read_params(wo, b0, tau, lam) ||
        !isfinite(gyro_rads) || !isfinite(u_eff_prev) ||
        !is_positive(dt) || !isfinite(dt) || dt > 0.1f) {
        reset();
        return false;
    }
    const float b0_sc = (isfinite(b0_scale) && is_positive(b0_scale)) ? constrain_float(b0_scale, 0.05f, 20.0f) : 1.0f;
    b0_eff = b0 * b0_sc;
    f_limit = MAX_STATE_RATIO * MAX(b0, b0_eff);
    const float u_in = constrain_float(u_eff_prev, -1.0f, 1.0f);
    const float alpha_in = b0_eff * u_in;
    _last_u_eff = u_in;

    if (!_initialized) {
        _z1 = gyro_rads;
        _u_lag = alpha_in;
        _ramp_gain = 0.0f;
        _initialized = true;
        return true;
    }
    if (is_positive(tau)) {
        const float a_tau = dt / (tau + dt);
        _u_lag += a_tau * (alpha_in - _u_lag);
    } else {
        _u_lag = alpha_in;
    }
    // Same discrete current-estimator correction as update(), but _z2 is NOT corrected here.
    const float z1_pred = _z1 + dt * (_u_lag + _z2);
    const float p = expf(-wo * dt);
    const float l1 = 1.0f - p * p;
    _z1 = z1_pred + l1 * (gyro_rads - z1_pred);
    _ramp_gain = MIN(1.0f, _ramp_gain + dt / RAMP_IN_TIME_S);
    return true;
}

float AC_RateLESO::finish_output(float b0_eff, float lam)
{
    if (!isfinite(_z1) || !isfinite(_z2) || !isfinite(_u_lag) || !isfinite(_ramp_gain) || !is_positive(b0_eff)) {
        reset();
        return 0.0f;
    }
    const float comp_unit = constrain_float(-_z2 / b0_eff, -MAX_COMP_OUT, MAX_COMP_OUT);
    _last_u_eso = (lam * _ramp_gain) * comp_unit;
    return _last_u_eso;
}

float AC_RateLESO::hold_at_snapshot(float gyro_rads, float u_eff_prev, float dt, float z2_snap, float b0_scale)
{
    float b0_eff = 1.0f, lam = 0.0f, f_limit = 0.0f;
    const bool was_init = _initialized;
    if (!step_tracking(gyro_rads, u_eff_prev, dt, b0_scale, b0_eff, lam, f_limit)) {
        return 0.0f;
    }
    if (isfinite(z2_snap)) {
        _z2 = constrain_float(z2_snap, -f_limit, f_limit);
    } else if (!was_init) {
        _z2 = 0.0f;
    } else {
        _z2 = constrain_float(_z2, -f_limit, f_limit);
    }
    return finish_output(b0_eff, lam);
}

float AC_RateLESO::relax_toward(float gyro_rads, float u_eff_prev, float dt, float z2_target, float tc, float b0_scale)
{
    float b0_eff = 1.0f, lam = 0.0f, f_limit = 0.0f;
    const bool was_init = _initialized;
    if (!step_tracking(gyro_rads, u_eff_prev, dt, b0_scale, b0_eff, lam, f_limit)) {
        return 0.0f;
    }
    if (!was_init) {
        _z2 = 0.0f;
    }
    if (isfinite(z2_target)) {
        const float tgt = constrain_float(z2_target, -f_limit, f_limit);
        const float alpha = (isfinite(tc) && is_positive(tc)) ? (1.0f - expf(-dt / tc)) : 1.0f;
        _z2 += constrain_float(alpha, 0.0f, 1.0f) * (tgt - _z2);
    }
    _z2 = constrain_float(_z2, -f_limit, f_limit);
    return finish_output(b0_eff, lam);
}
