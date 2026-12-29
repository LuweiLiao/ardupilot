#pragma once

#include <AP_Math/AP_Math.h>
#include <AP_Math/control.h>
#include <cmath>

namespace M22Route2 {

// Hysteresis thresholds for single-mode body-frame outer loop (NO linear blending!)
static constexpr float ENTER_UPSET_RAD = radians(65.0f);
static constexpr float EXIT_UPSET_RAD  = radians(55.0f);
static constexpr float FF_HEADROOM_FRAC = 0.70f;

// Exact Tait-Bryan 312 (Z-X-Y: R_wb = Rz(psi)*Rx(phi)*Ry(theta)) forward Jacobian:
//   omega_B = J312(phi, theta) * [phi_dot, theta_dot, psi_dot]^T
inline Matrix3f j312(float phi, float theta)
{
    const float cp = cosf(phi);
    const float sp = sinf(phi);
    const float ct = cosf(theta);
    const float st = sinf(theta);
    return Matrix3f(
        ct, 0.0f, -cp * st,
        0.0f, 1.0f, sp,
        st, 0.0f,  cp * ct
    );
}

// Exact inverse Jacobian J312^{-1}(phi, theta):
//   [phi_dot, theta_dot, psi_dot]^T = J312_inv(phi, theta) * omega_B
// Guarded strictly by |cos(phi)| >= 0.25 (|phi| <= 75.5 deg); returns false instead of silently zeroing.
inline bool j312_inv(float phi, float theta, Matrix3f &Jinv)
{
    const float cp = cosf(phi);
    if (!isfinite(cp) || fabsf(cp) < 0.25f) {
        return false;
    }
    const float tp = tanf(phi);
    const float ct = cosf(theta);
    const float st = sinf(theta);
    Jinv = Matrix3f(
        ct,        0.0f,  st,
        st * tp,   1.0f, -ct * tp,
        -st / cp,  0.0f,  ct / cp
    );
    return true;
}

// Exact time derivative d/dt J312(phi, theta)
inline Matrix3f j312_dot(float phi, float theta, float phi_dot, float theta_dot)
{
    const float cp = cosf(phi);
    const float sp = sinf(phi);
    const float ct = cosf(theta);
    const float st = sinf(theta);
    return Matrix3f(
        -st * theta_dot, 0.0f,  sp * st * phi_dot - cp * ct * theta_dot,
         0.0f,           0.0f,  cp * phi_dot,
         ct * theta_dot, 0.0f, -sp * ct * phi_dot - cp * st * theta_dot
    );
}

// Orthogonal LEFT-HANDED reflection matrix R_ned_from_tfru (det = -1, R*R^T = I)
// Maps Mode 29/30 stick/command frame T_FRU (forward, right, up) into NED.
// WARNING: det(R) = -1 (reflection, NOT SO(3)!). NEVER pass to Quaternion, cross-product, or SO(3) ops.
inline Matrix3f ned_from_tfru(float pitch_rad, float yaw_rad)
{
    const float cth = cosf(pitch_rad);
    const float sth = sinf(pitch_rad);
    const float cpsi = cosf(yaw_rad);
    const float spsi = sinf(yaw_rad);
    const Vector3f fwd(cpsi, spsi, 0.0f);
    const Vector3f right(-spsi, cpsi, 0.0f);
    const Vector3f down(0.0f, 0.0f, 1.0f);
    const Vector3f xT = fwd * cth - down * sth;
    const Vector3f zT = -(fwd * sth + down * cth);
    return Matrix3f(
        xT.x, right.x, zT.x,
        xT.y, right.y, zT.y,
        xT.z, right.z, zT.z
    );
}

inline Quaternion quat_neg(const Quaternion &q)
{
    return Quaternion(-q.q1, -q.q2, -q.q3, -q.q4);
}

// Shortest-hemisphere quaternion logarithm Log(q_e) in R^3, invariant to q <-> -q sign flips.
inline Vector3f quat_log_shortest(const Quaternion &q_in)
{
    Quaternion q = q_in;
    q.normalize();
    if (q.q1 < 0.0f) {
        q = quat_neg(q);
    }
    const Vector3f v(q.q2, q.q3, q.q4);
    const float nv = v.length();
    if (nv < 1.0e-7f) {
        return v * 2.0f;
    }
    const float ang = 2.0f * atan2f(nv, q.q1);
    return v * (ang / nv);
}

// Continuous unwrapped wrap_PI in double precision (for scalar error computation only)
inline double wrap_pi_d(double a)
{
    if (!std::isfinite(a)) {
        return 0.0;
    }
    double r = std::fmod(a + M_PI, 2.0 * M_PI);
    if (r < 0.0) {
        r += 2.0 * M_PI;
    }
    return r - M_PI;
}

struct OuterLoopConfig {
    float kp_roll;
    float kp_pitch;
    float kp_yaw;
    float accel_roll_max_radss;
    float accel_pitch_max_radss;
    float accel_yaw_max_radss;
    float yaw_slew_max_rads;
    float yaw_err_max_rad;
    Vector3f rate_max_rads;
};

struct OuterLoopState {
    double yaw_target_unwrapped_rad;
    bool in_upset;

    void reset(double yaw_rad, bool upset_flag = false) {
        yaw_target_unwrapped_rad = yaw_rad;
        in_upset = upset_flag;
    }
};

struct OuterLoopOutput {
    Vector3f omega_cmd_body_rads;
    Vector3f euler312_err_rad;
    Vector3f td_eff_rads;
    Quaternion att_target;
    Quaternion att_ang_error;
    float tilt_err_rad;
    float ff_scale;
    float rate_scale_fb;
    bool in_upset;
};

// Single-mode hysteresis 312-Lyapunov / isotropic SO(3) outer-loop step:
// - Closes P0-V2-1 (ZERO linear blending -> ZERO vector-field cancellation)
// - Closes P1-V2-5 (70% FF headroom cap + uniform feedback scaling s_fb => proven Vdot < 0 under FF+sat)
// - Closes P2-V2-1 & P1-V3-1 (unwrapped double yaw target + per-step rate-limited pullback <= yaw_slew_max * dt)
inline OuterLoopOutput body_outer_step(
    const Quaternion &q_wb_in,
    float phi_t,
    float theta_t,
    float phi_td,
    float theta_td,
    float psi_td_in,
    float dt,
    bool has_yaw_goal,
    double psi_goal_rad,
    bool allow_yaw_pullback,
    const OuterLoopConfig &cfg,
    OuterLoopState &st)
{
    OuterLoopOutput out {};
    Quaternion q_wb = q_wb_in;
    q_wb.normalize();
    Matrix3f R_wb;
    q_wb.rotation_matrix(R_wb);

    const Vector3f e312 = R_wb.to_euler312();
    const float phi_b = e312.x;
    const float theta_b = e312.y;
    const float psi_b = e312.z;

    // 1. Single-mode hysteresis switch (enter >= 65 deg, exit <= 55 deg, ZERO blending)
    if (!st.in_upset && fabsf(phi_b) >= ENTER_UPSET_RAD) {
        st.in_upset = true;
    } else if (st.in_upset && fabsf(phi_b) <= EXIT_UPSET_RAD) {
        st.in_upset = false;
    }

    // 2. True vertical-plane tilt error (excludes pure world-Z yaw)
    Matrix3f R_mid;
    R_mid.from_euler312(phi_t, theta_t, psi_b);
    Quaternion q_mid;
    q_mid.from_rotation_matrix(R_mid);
    const float tilt_err_rad = quat_log_shortest(q_wb.inverse() * q_mid).length();

    float ff_scale = 1.0f;
    if (tilt_err_rad > radians(60.0f)) {
        ff_scale = 0.0f;
    } else if (tilt_err_rad > radians(30.0f)) {
        ff_scale = 1.0f - (tilt_err_rad - radians(30.0f)) / radians(30.0f);
    }

    // 3. Advance continuous unwrapped yaw target smoothly (both angle-goal and rate modes)
    const float yaw_slew_max = MAX(cfg.yaw_slew_max_rads, radians(15.0f));
    float psi_td_cmd = psi_td_in;
    if (has_yaw_goal && !st.in_upset) {
        const float e_goal = float(wrap_pi_d(psi_goal_rad - st.yaw_target_unwrapped_rad));
        psi_td_cmd = sqrt_controller(e_goal, cfg.kp_yaw, cfg.accel_yaw_max_radss, dt);
        psi_td_cmd = constrain_float(psi_td_cmd, -yaw_slew_max, yaw_slew_max);
    }
    const float psi_td_eff = ff_scale * psi_td_cmd;
    if (!st.in_upset && is_positive(dt)) {
        const float step_adv = constrain_float(psi_td_eff * dt, -yaw_slew_max * dt, yaw_slew_max * dt);
        st.yaw_target_unwrapped_rad += double(step_adv);
    }

    // 4. Construct target quaternion & error
    Matrix3f R_t;
    R_t.from_euler312(phi_t, theta_t, float(wrap_pi_d(st.yaw_target_unwrapped_rad)));
    out.att_target.from_rotation_matrix(R_t);
    out.att_ang_error = q_wb.inverse() * out.att_target;
    if (out.att_ang_error.q1 < 0.0f) {
        out.att_ang_error = quat_neg(out.att_ang_error);
    }
    out.in_upset = st.in_upset;
    out.ff_scale = ff_scale;

    if (st.in_upset) {
        // Mode A: Pure isotropic SO(3) geodesic recovery
        const Vector3f e_iso = quat_log_shortest(out.att_ang_error);
        const float kp_iso = MIN(cfg.kp_roll, cfg.kp_pitch);
        const Vector3f omega_raw = e_iso * kp_iso;
        float s = 1.0f;
        for (uint8_t i = 0; i < 3; i++) {
            const float a = fabsf(omega_raw[i]);
            if (a > 1.0e-6f && cfg.rate_max_rads[i] > 0.0f) {
                s = MIN(s, cfg.rate_max_rads[i] / a);
            }
        }
        out.omega_cmd_body_rads = omega_raw * s;
        out.euler312_err_rad = e_iso;
        out.tilt_err_rad = e_iso.length();
        out.rate_scale_fb = s;
        out.td_eff_rads.zero();
        return out;
    }

    // Mode B: Pure 312-Lyapunov normal envelope (|phi_b| < 65 deg)
    const float e_phi = phi_t - phi_b;
    const float e_theta = wrap_PI(theta_t - theta_b);
    const double e_psi_raw_d = wrap_pi_d(st.yaw_target_unwrapped_rad - double(psi_b));
    const float yaw_err_lim = MIN(cfg.yaw_err_max_rad, radians(45.0f));
    const double e_psi_d = constrain_value(e_psi_raw_d, -double(yaw_err_lim), double(yaw_err_lim));

    // P1-V3-1: Rate-limited continuous pullback on unwrapped target (NEVER jumps 135 deg or 358 deg!)
    if (allow_yaw_pullback && is_positive(dt) && std::fabs(e_psi_raw_d) > double(yaw_err_lim)) {
        const double excess = e_psi_raw_d - e_psi_d;
        const double max_pb_step = double(yaw_slew_max * dt);
        const double pb = constrain_value(excess, -max_pb_step, max_pb_step);
        st.yaw_target_unwrapped_rad -= pb;
        // Refresh target quaternion after smooth pullback
        R_t.from_euler312(phi_t, theta_t, float(wrap_pi_d(st.yaw_target_unwrapped_rad)));
        out.att_target.from_rotation_matrix(R_t);
        out.att_ang_error = q_wb.inverse() * out.att_target;
        if (out.att_ang_error.q1 < 0.0f) {
            out.att_ang_error = quat_neg(out.att_ang_error);
        }
    }

    const float v_phi   = sqrt_controller(e_phi, cfg.kp_roll, cfg.accel_roll_max_radss, dt);
    const float v_theta = sqrt_controller(e_theta, cfg.kp_pitch, cfg.accel_pitch_max_radss, dt);
    const float v_psi   = sqrt_controller(float(e_psi_d), cfg.kp_yaw, cfg.accel_yaw_max_radss, dt);

    const Matrix3f J_b = j312(phi_b, theta_b);

    // 5. Feedforward capped to <= 70% of per-axis rate_max (guarantees >= 30% feedback headroom!)
    const Vector3f td_vec(phi_td, theta_td, psi_td_eff);
    const Vector3f omega_ff_raw = J_b * td_vec;
    float s_ff = 1.0f;
    for (uint8_t i = 0; i < 3; i++) {
        const float a = fabsf(omega_ff_raw[i]);
        if (a > 1.0e-6f && cfg.rate_max_rads[i] > 0.0f) {
            s_ff = MIN(s_ff, (FF_HEADROOM_FRAC * cfg.rate_max_rads[i]) / a);
        }
    }
    const Vector3f omega_ff = omega_ff_raw * s_ff;
    out.td_eff_rads = td_vec * s_ff;

    // 6. Uniform direction-preserving feedback scaling s_fb inside remaining headroom
    const Vector3f omega_fb = J_b * Vector3f(v_phi, v_theta, ff_scale * v_psi);
    float s_fb = 1.0f;
    for (uint8_t i = 0; i < 3; i++) {
        const float rem = MAX(0.0f, cfg.rate_max_rads[i] - fabsf(omega_ff[i]));
        const float a = fabsf(omega_fb[i]);
        if (a > 1.0e-6f) {
            s_fb = MIN(s_fb, rem / a);
        }
    }
    out.omega_cmd_body_rads = omega_ff + omega_fb * s_fb;
    out.euler312_err_rad = Vector3f(e_phi, e_theta, float(e_psi_raw_d));
    out.tilt_err_rad = tilt_err_rad;
    out.rate_scale_fb = s_fb;
    return out;
}

// ==============================================================================
// Closed 5-Variable Throttle / Total-Thrust / Z-Loop Contract (P0-V2-3)
// ==============================================================================
struct ThrottleContract {
    float k_vert_in;
    float comp_gain;
    float d_len;
    float k_vert_cmd;
    float k_tot_cmd;
    float k_tot_max;
    float k_tot_avg_max;
    float k_tot_alloc;
    float k_vert_ach;
    float throttle_out;
    bool lim_upper;
    bool lim_lower;
};

inline ThrottleContract throttle_contract_init(
    float k_vert_in,
    float comp_gain,
    float d_len,
    float throttle_thrust_max,
    float throttle_avg_max)
{
    ThrottleContract tc {};
    tc.k_vert_in = k_vert_in;
    tc.comp_gain = comp_gain;
    tc.d_len = d_len;
    tc.k_vert_cmd = k_vert_in * comp_gain;
    tc.k_tot_max = throttle_thrust_max * comp_gain;

    if (tc.k_vert_cmd <= 0.0f) {
        tc.k_vert_cmd = 0.0f;
        tc.lim_lower = true;
    }
    tc.k_tot_cmd = tc.k_vert_cmd * d_len;
    if (tc.k_tot_cmd >= tc.k_tot_max) {
        tc.k_tot_cmd = tc.k_tot_max;
        tc.lim_upper = true;
    }
    tc.k_tot_avg_max = constrain_float(throttle_avg_max * comp_gain * d_len, tc.k_tot_cmd, tc.k_tot_max);
    tc.k_tot_alloc = tc.k_tot_cmd;
    tc.k_vert_ach = tc.k_tot_alloc / d_len;
    tc.throttle_out = tc.k_vert_ach / comp_gain;
    return tc;
}

inline void throttle_contract_finish(ThrottleContract &tc, float k_tot_alloc, bool upper_sat, bool lower_sat)
{
    tc.k_tot_alloc = constrain_float(k_tot_alloc, 0.0f, tc.k_tot_max);
    tc.lim_upper = tc.lim_upper || upper_sat;
    tc.lim_lower = tc.lim_lower || lower_sat;
    tc.k_vert_ach = tc.k_tot_alloc / tc.d_len;
    tc.throttle_out = tc.k_vert_ach / tc.comp_gain;
}

// ==============================================================================
// Exact Per-Arm Body-Frame Post-Actuator Torque Reconstruction (P0-V2-2, P1-V2-4)
// ==============================================================================
inline Vector3f arm_dir_body(float alpha_rad, float beta_rad)
{
    const float cb = cosf(beta_rad);
    return Vector3f(-cb * sinf(alpha_rad), sinf(beta_rad), -cb * cosf(alpha_rad));
}

// Exact algebraic inverse of AP_MotorsTri_M22.cpp:1148-1170 coax_dw + per-arm reaction torques:
//   T_act = {T_RU, T_RD, T_LU, T_LD} recovered from final _actuator[0..3] via actuator_to_thrust()
//   u6_act recovered from final _actuator[REAR] via symmetric rear curve inverse
//   e_R_act, e_L_act from measured AP_LKJoint encoder angles (or clamped servo angles)
inline Vector3f reconstruct_body_torque(
    const Vector3f &r_R_b,
    const Vector3f &r_L_b,
    const Vector3f &r_rear_b,
    const Vector3f &e_R_act,
    const Vector3f &e_L_act,
    float T_ru,
    float T_rd,
    float T_lu,
    float T_ld,
    float u6_act,
    float rear_tr,
    float km,
    float coax_dw)
{
    const Vector3f e_r_b(0.0f, 0.0f, -1.0f);
    const float F_R_eff = (1.0f - coax_dw) * T_ru + (1.0f + coax_dw) * T_rd;
    const float F_L_eff = (1.0f - coax_dw) * T_lu + (1.0f + coax_dw) * T_ld;
    const Vector3f tau_thrust = (r_R_b % (e_R_act * F_R_eff)) + (r_L_b % (e_L_act * F_L_eff));
    const Vector3f tau_react = e_R_act * (-km * (T_ru - T_rd)) + e_L_act * (-km * (T_ld - T_lu));
    const Vector3f tau_rear = ((r_rear_b % e_r_b) - e_r_b * km) * (rear_tr * u6_act);
    return tau_thrust + tau_react + tau_rear;
}

}  // namespace M22Route2
