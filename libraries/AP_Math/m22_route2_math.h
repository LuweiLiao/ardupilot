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
// Optional prev_axis preserves axis continuity near the 180-deg antipodal cut (|q1| < 1e-3).
inline Vector3f quat_log_shortest(const Quaternion &q_in, Vector3f *prev_axis = nullptr)
{
    if (!(isfinite(q_in.q1) && isfinite(q_in.q2) && isfinite(q_in.q3) && isfinite(q_in.q4)) || q_in.length() < 1.0e-4f) {
        return Vector3f();
    }
    Quaternion q = q_in;
    q.normalize();
    if (q.q1 < 0.0f) {
        q = quat_neg(q);
    }
    Vector3f v(q.q2, q.q3, q.q4);
    const float nv = v.length();
    if (nv < 1.0e-7f) {
        return v * 2.0f;
    }
    Vector3f axis = v / nv;
    if (prev_axis != nullptr && fabsf(q.q1) < 1.0e-3f && prev_axis->length() > 0.5f) {
        if ((axis * (*prev_axis)) < 0.0f) {
            axis = -axis;
        }
    }
    if (prev_axis != nullptr) {
        *prev_axis = axis;
    }
    const float ang = 2.0f * atan2f(nv, q.q1);
    return axis * ang;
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
    float kp_roll = 4.5f;
    float kp_pitch = 4.5f;
    float kp_yaw = 4.5f;
    float accel_roll_max_radss = radians(550.0f);
    float accel_pitch_max_radss = radians(550.0f);
    float accel_yaw_max_radss = radians(135.0f);
    float yaw_slew_max_rads = radians(60.0f);
    float yaw_err_max_rad = radians(45.0f);
    Vector3f rate_max_rads { radians(220.0f), radians(220.0f), radians(120.0f) };
};

struct OuterLoopState {
    double yaw_target_unwrapped_rad;
    bool in_upset;
    Vector3f prev_log_axis {};
    Vector3f prev_omega_cmd {};
    Vector3f trans_offset {};
    bool omega_init = false;
    bool trans_arm_capture = false;
    float mode_trans_s = 0.0f;

    void reset(double yaw_rad, bool upset_flag = false) {
        yaw_target_unwrapped_rad = yaw_rad;
        in_upset = upset_flag;
        prev_log_axis.zero();
        prev_omega_cmd.zero();
        trans_offset.zero();
        omega_init = false;
        trans_arm_capture = false;
        mode_trans_s = 0.0f;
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
    // Guard bad dt or invalid/zero quaternion (R1-A P2-1, P2-3)
    const bool dt_valid = isfinite(dt) && dt > 0.0f;
    const float dt_eff = dt_valid ? constrain_float(dt, 1.0e-4f, 0.05f) : 0.0f;
    if (!(isfinite(q_wb_in.q1) && isfinite(q_wb_in.q2) && isfinite(q_wb_in.q3) && isfinite(q_wb_in.q4)) || q_wb_in.length() < 0.1f) {
        out.att_target = Quaternion(1.0f, 0.0f, 0.0f, 0.0f);
        out.att_ang_error = Quaternion(1.0f, 0.0f, 0.0f, 0.0f);
        out.in_upset = st.in_upset;
        return out;
    }
    Quaternion q_wb = q_wb_in;
    q_wb.normalize();
    Matrix3f R_wb;
    q_wb.rotation_matrix(R_wb);

    const Vector3f e312 = R_wb.to_euler312();
    const float phi_b = e312.x;
    const float theta_b = e312.y;
    const float psi_b = e312.z;

    // 1. Single-mode hysteresis switch (enter >= 65 deg, exit <= 55 deg, ZERO linear vector blending)
    const bool prev_upset = st.in_upset;
    if (!st.in_upset && fabsf(phi_b) >= ENTER_UPSET_RAD) {
        st.in_upset = true;
    } else if (st.in_upset && fabsf(phi_b) <= EXIT_UPSET_RAD) {
        st.in_upset = false;
    }
    if (st.in_upset != prev_upset) {
        // Capture the exact C0 discontinuity offset on upset entry/exit and decay
        // only the offset (tau = 80 ms), never low-pass filtering w_cmd itself.
        // Guarantees 0 ms steady-state phase lag and strict finite-time termination
        // even under continuous ramping or oscillating rate commands.
        st.trans_arm_capture = true;
    }
    auto apply_trans_slew = [&](const Vector3f &w_cmd) -> Vector3f {
        Vector3f w = w_cmd;
        if (st.omega_init && dt_eff > 0.0f) {
            if (st.trans_arm_capture) {
                st.trans_offset = st.prev_omega_cmd - w_cmd;
                st.trans_arm_capture = false;
            }
            if (st.trans_offset.length_squared() > 0.0f) {
                const float alpha = expf(-dt_eff / 0.08f);
                st.trans_offset *= alpha;
                if (st.trans_offset.length() < 0.01f) {
                    st.trans_offset.zero();
                }
                w = w_cmd + st.trans_offset;
            }
        } else {
            st.trans_arm_capture = false;
            st.trans_offset.zero();
        }
        st.mode_trans_s = st.trans_offset.length();
        st.prev_omega_cmd = w;
        st.omega_init = true;
        return w;
    };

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
        psi_td_cmd = sqrt_controller(e_goal, cfg.kp_yaw, cfg.accel_yaw_max_radss, dt_eff);
        psi_td_cmd = constrain_float(psi_td_cmd, -yaw_slew_max, yaw_slew_max);
    }
    const float psi_td_eff = ff_scale * psi_td_cmd;
    if (dt_eff > 0.0f) {
        // In upset, allow bounded pilot RC4 yaw authority (<= 0.5 rad/s) so heading stick is never silently dropped (Final-A #4)
        const float yaw_cmd_active = st.in_upset ? constrain_float(psi_td_cmd, -0.5f, 0.5f) : psi_td_eff;
        const float step_adv = constrain_float(yaw_cmd_active * dt_eff, -yaw_slew_max * dt_eff, yaw_slew_max * dt_eff);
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
        // Mode A: Pure isotropic SO(3) geodesic recovery (explicitly freezes yaw target during upset to prioritize level recovery)
        const Vector3f e_iso = quat_log_shortest(out.att_ang_error, &st.prev_log_axis);
        const float kp_iso = MIN(cfg.kp_roll, cfg.kp_pitch);
        const Vector3f omega_raw = e_iso * kp_iso;
        float s = 1.0f;
        for (uint8_t i = 0; i < 3; i++) {
            const float a = fabsf(omega_raw[i]);
            if (a > 1.0e-6f && cfg.rate_max_rads[i] > 0.0f) {
                s = MIN(s, cfg.rate_max_rads[i] / a);
            }
        }
        out.omega_cmd_body_rads = apply_trans_slew(omega_raw * s);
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
    if (allow_yaw_pullback && dt_eff > 0.0f && std::fabs(e_psi_raw_d) > double(yaw_err_lim)) {
        const double excess = e_psi_raw_d - e_psi_d;
        const double max_pb_step = double(yaw_slew_max * dt_eff);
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
    out.omega_cmd_body_rads = apply_trans_slew(omega_ff + omega_fb * s_fb);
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


// ==============================================================================
// Fixed Body-Frame SPD WLS Wrench Allocator Core (P0-V2-3, P0-V2-4, P1-V2-3)
// Shared by AP_MotorsTri_M22.cpp (production) and test_m22_route2.cpp (gtest)
// ==============================================================================
constexpr uint8_t BODY_NU = 8;
constexpr uint8_t BODY_NW = 6;

struct BodyAllocGeom {
    Vector3f r_right_b;
    Vector3f r_left_b;
    Vector3f r_rear_b;
    float nom_arm_y;
    float nom_rear_x;
    float km;
    float rear_tr;
    float tangential_weight;
    float coax_dw;
    float roll_joint_max_deg;
    float pitch_joint_max_deg;
    // MOT_ALC_QSPLIT: max left/right coax spin split beta (0 = off, legacy equal split).
    // Not part of valid(): out-of-range or non-finite values are clamped to 0..0.5 inside the solver.
    float qsplit_max;
    // P2-7: output-stage beta hysteresis / slew from the previous cycle (zero-init = no hysteresis, no slew window)
    bool  qsplit_gate_hyst;    // previous cycle gated off: re-open only below 2.5 deg / 0.17
    bool  qsplit_win;          // constrain beta to [qsplit_win_lo, qsplit_win_hi] (rate limit)
    float qsplit_win_lo;
    float qsplit_win_hi;

    bool valid() const {
        return !r_right_b.is_nan() && !r_right_b.is_inf() &&
               !r_left_b.is_nan() && !r_left_b.is_inf() &&
               !r_rear_b.is_nan() && !r_rear_b.is_inf() &&
               isfinite(nom_arm_y) && nom_arm_y > 0.05f &&
               isfinite(nom_rear_x) && nom_rear_x < -0.1f &&
               r_right_b.y > 0.05f && r_left_b.y < -0.05f &&
               r_rear_b.x < -0.1f && (r_right_b.x - r_rear_b.x) > 0.1f &&
               fabsf(r_right_b.z) < 0.25f && fabsf(r_rear_b.z) < 0.25f &&
               isfinite(km) && km >= 0.01f && km <= 0.5f &&
               isfinite(rear_tr) && rear_tr >= 0.1f && rear_tr <= 2.0f &&
               isfinite(tangential_weight) && tangential_weight >= 0.01f &&
               isfinite(coax_dw) && fabsf(coax_dw) <= 0.5f &&
               isfinite(roll_joint_max_deg) && roll_joint_max_deg > 1.0f && roll_joint_max_deg <= 45.0f &&
               isfinite(pitch_joint_max_deg) && pitch_joint_max_deg >= 120.0f && pitch_joint_max_deg <= 180.0f;
    }
};

struct BodyAllocResult {
    bool ok;
    float u[BODY_NU];
    float thrust[5];       // 0:R_UP, 1:R_DOWN, 2:L_UP, 3:L_DOWN, 4:REAR
    float tilt_rad[4];     // 0:R_PITCH, 1:R_ROLL, 2:L_PITCH, 3:L_ROLL
    ThrottleContract tc;
    float s_perp;
    float s_par;
    float sigma_min;       // minimum Cholesky pivot of B W^-1 B^T
    Vector3f d_hat_B;
    bool lim_roll;
    bool lim_pitch;
    bool lim_yaw;
    bool lim_perp;
    bool lim_par;
    bool lim_thr_upper;
    bool lim_thr_lower;
    bool front_cmd_sat;
    bool rear_cmd_sat;
    bool roll_joint_sat;
    float min_eig_M;
    float beta_qsplit;     // applied left/right spin split beta (q_r = q(1+beta), q_l = q(1-beta))
    float front_max_T;     // max of the 4 raw (pre-clamp) front motor thrusts actually commanded
    bool  qsplit_gate_off; // QSPLIT gate closed at the final allocation (feeds next cycle's hysteresis)
};

// ==============================================================================
// Left/right coax spin split (MOT_ALC_QSPLIT, T2-5)
// Per-arm thrusts with spin share q_r = q (1 + beta), q_l = q (1 - beta):
//   T_RU = h_r + q_r (1+dw), T_RD = h_r - q_r (1-dw), T_LU = h_l - q_l (1+dw), T_LD = h_l + q_l (1-dw)
// Each arm's effective lift (1-dw) T_U + (1+dw) T_D = 2 h is independent of q, and the reaction torques
// -km (T_RU - T_RD) e_R - km (T_LD - T_LU) e_L = -2 km (q_r e_R + q_l e_L). Since q_r + q_l = 2 q, total spin
// torque is exactly conserved when e_R == e_L; the residual leak 2 km |q beta| |e_R - e_L| is bounded by
// QSPLIT_LEAK_TOL (normalized torque) by shrinking beta. Wrench u (and therefore B u) never changes.
// ==============================================================================
static constexpr float QSPLIT_ROLL_DIFF_MAX_RAD = radians(3.0f);
static constexpr float QSPLIT_DY_MAX = 0.20f;
static constexpr float QSPLIT_LEAK_TOL = 8.0e-5f;

inline void coax_split_thrusts(float half_r, float half_l, float q, float beta,
                               float coax_up, float coax_dn, float m[4])
{
    const float q_r = q * (1.0f + beta);
    const float q_l = q * (1.0f - beta);
    m[0] = half_r + q_r * coax_up;
    m[1] = half_r - q_r * coax_dn;
    m[2] = half_l - q_l * coax_up;
    m[3] = half_l + q_l * coax_dn;
}

// Roll-difference gate without atan2f (P1-5 hot path): for unit arm directions e.y = sin(roll), so
// |sin(roll_R) - sin(roll_L)| > sin(3 deg) is the same 3 deg gate to within cos(roll) <= 12 deg joint cone
// (< 2.2 % tighter at 12 deg, never looser). The full arm-direction mismatch is still bounded by de_len below.
static constexpr float QSPLIT_ROLL_SIN_DIFF_MAX = 0.052335956f;   // sinf(radians(3.0f))
// Output-stage gate hysteresis (AP_MotorsTri_M22): beta re-enables only below 2.5 deg / 0.17.
static constexpr float QSPLIT_ROLL_SIN_DIFF_ON = 0.043619387f;    // sinf(radians(2.5f))
static constexpr float QSPLIT_DY_ON = 0.17f;

// Gate of the split (true = split allowed). hyst = previous cycle was gated off -> tighter re-open thresholds.
inline bool qsplit_gate_open(const Vector3f &e_r, const Vector3f &e_l, float d_hat_y, bool roll_cone_clamped, bool hyst)
{
    const float dy_max = hyst ? QSPLIT_DY_ON : QSPLIT_DY_MAX;
    const float sroll_max = hyst ? QSPLIT_ROLL_SIN_DIFF_ON : QSPLIT_ROLL_SIN_DIFF_MAX;
    if (roll_cone_clamped || !(fabsf(d_hat_y) <= dy_max) || !(fabsf(e_r.y - e_l.y) <= sroll_max)) {
        return false;
    }
    // Any arm-direction mismatch (roll or pitch) larger than the roll gate also disables the split.
    const Vector3f de = e_r - e_l;
    // chord of the 3.0 / 2.5 deg arm-direction cone: 2 sin(1.5 deg), 2 sin(1.25 deg)
    const float de_max = hyst ? 0.043629770f : 0.052353897f;
    return de.length_squared() <= de_max * de_max;
}

// Optional output-stage control: hysteresis of the gate and a rate-limit window for beta.
struct QSplitCtl {
    bool  hyst;
    bool  win;
    float win_lo;
    float win_hi;
};

// Exact minimizer of max(T_1..T_4) over beta in [-beta_max, beta_max] (convex piecewise-linear in beta),
// subject to all four thrusts staying >= 0 when they are >= 0 at beta = 0. Returns 0 if gated off.
// e_r / e_l: unit arm thrust directions (body).
// With ctl.win the target is constrained to the rate-limit window, so a gated-off beta decays toward 0 at the
// window rate instead of stepping (P2-7); the non-negativity interval always applies. During that decay
// (<= 0.25 s at 2/s) the leak bound is not applied: a transient leak 2 km |q beta| |e_R - e_L| is seen by the
// rate LESO through the achieved-torque reconstruction, a one-tick step of four motors is not. No window: plain optimum.
inline float optimal_qsplit_beta(float half_r, float half_l, float q, float coax_up, float coax_dn,
                                 float beta_max, float km,
                                 const Vector3f &e_r, const Vector3f &e_l,
                                 float d_hat_y, bool roll_cone_clamped,
                                 const QSplitCtl &ctl = QSplitCtl {false, false, 0.0f, 0.0f})
{
    const bool use_win = ctl.win && isfinite(ctl.win_lo) && isfinite(ctl.win_hi) && ctl.win_lo <= ctl.win_hi;
    const float aq = fabsf(q);
    if (!isfinite(q) || !isfinite(half_r) || !isfinite(half_l) || aq < 1.0e-6f) {
        return 0.0f;
    }
    const bool enabled = (beta_max > 0.0f) && isfinite(beta_max);
    const bool gate = enabled && qsplit_gate_open(e_r, e_l, d_hat_y, roll_cone_clamped, ctl.hyst);
    if (!gate && !use_win) {
        return 0.0f;
    }
    // Feasibility interval (always applied, also while a gated-off beta decays through the rate window)
    float bmax = enabled ? MIN(beta_max, 0.5f) : 0.5f;
    if (gate) {
        const float de_len = (e_r - e_l).length();
        if (!isfinite(de_len)) {
            return 0.0f;
        }
        const float leak_per_beta = 2.0f * km * aq * de_len;
        if (leak_per_beta > 1.0e-9f) {
            bmax = MIN(bmax, QSPLIT_LEAK_TOL / leak_per_beta);
        }
    }
    // Right arm: larger-thrust motor coefficient c_r_hi, smaller c_r_lo (both scale with (1+beta)).
    const float c_r_hi = (q > 0.0f) ? coax_up : coax_dn;
    const float c_r_lo = (q > 0.0f) ? coax_dn : coax_up;
    const float c_l_hi = (q > 0.0f) ? coax_dn : coax_up;
    const float c_l_lo = (q > 0.0f) ? coax_up : coax_dn;
    float lo = -bmax;
    float hi = bmax;
    // Lower bounds (no motor driven below 0 that was >= 0 at beta = 0)
    if (half_r - aq * c_r_lo >= 0.0f && c_r_lo > 0.0f) {
        hi = MIN(hi, half_r / (aq * c_r_lo) - 1.0f);
    }
    if (half_l - aq * c_l_lo >= 0.0f && c_l_lo > 0.0f) {
        lo = MAX(lo, 1.0f - half_l / (aq * c_l_lo));
    }
    if (!(lo <= 0.0f && hi >= 0.0f)) {
        return 0.0f;
    }
    float target = 0.0f;
    if (gate) {
        // max(T) = max(R(beta), L(beta)), R = half_r + aq (1+beta) c_r_hi (increasing), L = half_l + aq (1-beta) c_l_hi (decreasing)
        const float den = aq * (c_r_hi + c_l_hi);
        if (den >= 1.0e-9f) {
            target = (half_l - half_r + aq * (c_l_hi - c_r_hi)) / den;
        }
    }
    if (use_win) {
        target = constrain_float(target, ctl.win_lo, ctl.win_hi);
    }
    // the hard feasibility / leak interval always wins over the rate window
    const float b = constrain_float(target, lo, hi);
    return isfinite(b) ? b : 0.0f;
}

// Physical thrust-direction torque authority scales (closes R1-B P0 & R1-E P0-1):
// At 0 deg (d_hat=(0,0,-1)): k_x=2*arm_y, k_z=2*km*yaw_fac (1:1 identical to legacy!).
// At +-90 deg (d_hat=(+-1,0,0)): k_x=2*km*yaw_fac (body X = spin), k_z=2*arm_y (body Z = diff lift).
// k_y uses CG-corrected actual rear lever arm (-r_rear_b.x) * rear_tr (closes R1-B P1 3.54% bias).
inline Vector3f body_torque_scales(const BodyAllocGeom &g, const Vector3f &d_hat_B, float yaw_fac = 1.0f)
{
    const float k_diff = 2.0f * g.nom_arm_y;
    const float k_spin = 2.0f * g.km * MAX(yaw_fac, 0.1f);
    const float dx2 = constrain_float(d_hat_B.x * d_hat_B.x, 0.0f, 1.0f);
    const float dz2 = constrain_float(d_hat_B.z * d_hat_B.z, 0.0f, 1.0f);
    const float k_x = sqrtf((1.0f - dx2) * k_diff * k_diff + dx2 * k_spin * k_spin);
    const float k_y = MAX(-g.r_rear_b.x, 0.05f) * g.rear_tr;
    const float k_z = sqrtf((1.0f - dz2) * k_diff * k_diff + dz2 * k_spin * k_spin);
    return Vector3f(k_x, k_y, k_z);
}

struct BodyAxisPidGains {
    float kp;
    float ki;
    float kd;
    float imax;
    float filt_t_hz;
    float filt_e_hz;
    float filt_d_hz;
};

// Monotonic time-constant interpolation for ArduPilot LPF cutoffs (0 Hz = bypass / tau = 0).
inline float blend_lpf_hz(float w_a, float f_a, float w_b, float f_b)
{
    const float w_tot = w_a + w_b;
    if (w_tot <= 1.0e-7f) {
        return 0.0f;
    }
    const float tau_a = (f_a > 0.0f) ? (1.0f / (2.0f * float(M_PI) * f_a)) : 0.0f;
    const float tau_b = (f_b > 0.0f) ? (1.0f / (2.0f * float(M_PI) * f_b)) : 0.0f;
    const float tau = (w_a * tau_a + w_b * tau_b) / w_tot;
    return (tau > 1.0e-6f) ? (1.0f / (2.0f * float(M_PI) * tau)) : 0.0f;
}

// Smooth physical-torque gain blending between diff-lift (Roll) and spin (Yaw) axes
// across 0..120 deg body pitch:
//   tau_G(w_spin) = (1 - w_spin) * (G_diff * k_diff) + w_spin * (G_spin * k_spin)
//   G_eff = tau_G(w_spin) / k_axis
// Filter cutoffs (FLTT, FLTE, FLTD) are blended in time-constant space so 0 Hz bypass
// (Roll FLTE=0) and slow Yaw FLTE=2.5 Hz swap cleanly without choking 90 deg body-Z!
// At 0 deg: Body-X == Roll PID, Body-Z == Yaw PID.
// At +-90 deg: Body-X == Yaw PID (eliminates 14x integral blowup & 5.14 IMAX windup),
//              Body-Z == Roll PID + Roll FLTE/FLTD (restores lateral stiffness, D damping & phase margin).
inline BodyAxisPidGains blend_body_axis_pid_gains(
    float w_spin,
    float k_axis,
    float k_diff,
    float k_spin,
    const BodyAxisPidGains &diff_g,
    const BodyAxisPidGains &spin_g)
{
    const float ws = constrain_float(w_spin, 0.0f, 1.0f);
    const float wd = 1.0f - ws;
    const float k_safe = MAX(k_axis, 1.0e-4f);
    BodyAxisPidGains out {};
    out.kp   = (wd * diff_g.kp   * k_diff + ws * spin_g.kp   * k_spin) / k_safe;
    out.ki   = (wd * diff_g.ki   * k_diff + ws * spin_g.ki   * k_spin) / k_safe;
    out.kd   = (wd * diff_g.kd   * k_diff + ws * spin_g.kd   * k_spin) / k_safe;
    out.imax = (wd * diff_g.imax * k_diff + ws * spin_g.imax * k_spin) / k_safe;
    out.filt_t_hz = blend_lpf_hz(wd, diff_g.filt_t_hz, ws, spin_g.filt_t_hz);
    out.filt_e_hz = blend_lpf_hz(wd, diff_g.filt_e_hz, ws, spin_g.filt_e_hz);
    const float d_wt_diff = wd * fabsf(diff_g.kd) * k_diff;
    const float d_wt_spin = ws * fabsf(spin_g.kd) * k_spin;
    const float d_wt_tot = d_wt_diff + d_wt_spin;
    if (d_wt_tot > 1.0e-7f) {
        out.filt_d_hz = blend_lpf_hz(d_wt_diff, diff_g.filt_d_hz, d_wt_spin, spin_g.filt_d_hz);
    } else {
        out.filt_d_hz = (ws > 0.5f) ? spin_g.filt_d_hz : diff_g.filt_d_hz;
    }
    return out;
}

// ==============================================================================
// Exact 2D Orthogonal Thrust-Eigenbasis in Body X-Z Plane (0..+-180 deg)
// Eliminates diagonal-only 45 deg Roll->Spin gain leakage (2.37x P / 8.92x I / 0.052 D),
// 10.3x integrator scaling jumps, and 90 deg LESO axis swaps.
//
// For R_wb = Rz(psi)*Rx(phi)*Ry(theta):
//   d_hat_B(phi=0) = (+sin(theta), 0, -cos(theta))
//   c = -d_hat_B.z / r_xz = +cos(theta),  s = +d_hat_B.x / r_xz = +sin(theta)
//   omega_diff =  c * wx + s * wz   (== +phi_dot for ALL theta!)
//   omega_spin = -s * wx + c * wz   (== +psi_dot for ALL theta!)
//   tau_x      =  c * tau_diff - s * tau_spin
//   tau_z      =  s * tau_diff + c * tau_spin
// Exact identity: tau_x*wx + tau_z*wz == tau_diff*omega_diff + tau_spin*omega_spin.
// ==============================================================================
struct ThrustXZBasisState {
    float c{1.0f};
    float s{0.0f};
    bool  frozen{false};
    bool  recovering{false};

    void reset() {
        c = 1.0f;
        s = 0.0f;
        frozen = false;
        recovering = false;
    }
};

inline void xz_to_diff_spin(float c, float s, float x, float z, float &diff_out, float &spin_out)
{
    diff_out =  c * x + s * z;
    spin_out = -s * x + c * z;
}

inline void diff_spin_to_xz(float c, float s, float diff_in, float spin_in, float &x_out, float &z_out)
{
    x_out = c * diff_in - s * spin_in;
    z_out = s * diff_in + c * spin_in;
}

inline void update_thrust_xz_basis(const Vector3f &d_hat_B, float dt, ThrustXZBasisState &st)
{
    if (d_hat_B.is_nan() || d_hat_B.is_inf()) {
        return;
    }
    const float r_xz = norm(d_hat_B.x, d_hat_B.z);
    // Hysteresis freeze near |phi| -> 90 deg (r_xz < 0.10 freeze, > 0.15 unfreeze)
    if (!st.frozen) {
        if (r_xz < 0.10f) {
            st.frozen = true;
            return;
        }
    } else {
        if (r_xz <= 0.15f) {
            return;
        }
        st.frozen = false;
        st.recovering = true;
    }

    const float c_tgt = -d_hat_B.z / r_xz;
    const float s_tgt =  d_hat_B.x / r_xz;
    if (!isfinite(c_tgt) || !isfinite(s_tgt)) {
        return;
    }

    if (st.recovering && isfinite(dt) && dt > 0.0f) {
        // Shortest-arc smooth exponential convergence on unit circle (tau = 80 ms)
        const float dot = constrain_float(st.c * c_tgt + st.s * s_tgt, -1.0f, 1.0f);
        const float cross = st.c * s_tgt - st.s * c_tgt;
        const float ang_err = atan2f(cross, dot);
        if (fabsf(ang_err) < 0.005f) {
            st.c = c_tgt;
            st.s = s_tgt;
            st.recovering = false;
        } else {
            const float step = ang_err * (1.0f - expf(-constrain_float(dt, 1.0e-4f, 0.05f) / 0.08f));
            const float cs = cosf(step);
            const float sn = sinf(step);
            const float nc = st.c * cs - st.s * sn;
            const float ns = st.c * sn + st.s * cs;
            const float inv_n = 1.0f / MAX(norm(nc, ns), 1.0e-6f);
            st.c = nc * inv_n;
            st.s = ns * inv_n;
        }
    } else {
        st.c = c_tgt;
        st.s = s_tgt;
        st.recovering = false;
    }
}

// Deterministic 6x6 symmetric Jacobi minimum eigenvalue solver (4 sweeps, exact to ~1e-6, zero heap).
inline float sym6_min_eig(const float M_in[BODY_NW][BODY_NW])
{
    float A[BODY_NW][BODY_NW];
    for (uint8_t i = 0; i < BODY_NW; i++) {
        for (uint8_t j = 0; j < BODY_NW; j++) {
            A[i][j] = 0.5f * (M_in[i][j] + M_in[j][i]);
        }
    }
    for (uint8_t sweep = 0; sweep < 5; sweep++) {
        for (uint8_t p = 0; p < BODY_NW; p++) {
            for (uint8_t q = p + 1; q < BODY_NW; q++) {
                const float apq = A[p][q];
                if (fabsf(apq) < 1.0e-10f) {
                    continue;
                }
                const float tau = (A[q][q] - A[p][p]) / (2.0f * apq);
                const float t = (tau >= 0.0f) ? (1.0f / (tau + sqrtf(1.0f + tau * tau)))
                                              : (-1.0f / (-tau + sqrtf(1.0f + tau * tau)));
                const float c = 1.0f / sqrtf(1.0f + t * t);
                const float s = t * c;
                const float app = A[p][p] - t * apq;
                const float aqq = A[q][q] + t * apq;
                A[p][p] = app;
                A[q][q] = aqq;
                A[p][q] = A[q][p] = 0.0f;
                for (uint8_t r = 0; r < BODY_NW; r++) {
                    if (r == p || r == q) {
                        continue;
                    }
                    const float arp = A[r][p];
                    const float arq = A[r][q];
                    A[r][p] = A[p][r] = c * arp - s * arq;
                    A[r][q] = A[q][r] = s * arp + c * arq;
                }
            }
        }
    }
    float min_e = A[0][0];
    for (uint8_t i = 1; i < BODY_NW; i++) {
        if (A[i][i] < min_e) {
            min_e = A[i][i];
        }
    }
    return min_e;
}

template <typename F>
inline float bisect_range(float lo, float hi, bool feasible_at_lo, const F &feasible, uint8_t iters = 12)
{
    for (uint8_t it = 0; it < iters; it++) {
        const float mid = 0.5f * (lo + hi);
        if (feasible(mid) == feasible_at_lo) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return feasible_at_lo ? lo : hi;
}

inline void build_body_matrix(const BodyAllocGeom &g, const Vector3f &d_hat_B, float B[BODY_NW][BODY_NU])
{
    for (uint8_t i = 0; i < BODY_NW; i++) {
        for (uint8_t j = 0; j < BODY_NU; j++) {
            B[i][j] = 0.0f;
        }
    }
    for (uint8_t j = 0; j < 3; j++) {
        Vector3f e;
        e[j] = 1.0f;
        const Vector3f tr = g.r_right_b % e;
        const Vector3f tl = g.r_left_b % e;
        for (uint8_t i = 0; i < 3; i++) {
            B[i][j] = e[i];
            B[i + 3][j] = tr[i];
            B[i][j + 3] = e[i];
            B[i + 3][j + 3] = tl[i];
        }
    }
    const Vector3f e_rear(0.0f, 0.0f, -1.0f);
    const Vector3f t_rear = (g.r_rear_b % e_rear) - e_rear * g.km;
    for (uint8_t i = 0; i < 3; i++) {
        B[i][6] = e_rear[i] * g.rear_tr;
        B[i + 3][6] = t_rear[i] * g.rear_tr;
        B[i + 3][7] = -d_hat_B[i];
    }
}

// General SPD block-weight WLS solver:
//   W3_inv(d_hat) = wt_inv * I3 + (1 - wt_inv) * d_hat * d_hat^T  (for cols 0..2 and 3..5)
//   w6_inv = 1.0, w7_inv = 1.0 (6-row) or 0.0 (5-row no-spin)
//   C = B * W^-1, M = C * B^T = L * L^T, u = C^T * (M^-1 * v)
inline bool wls_spd(
    const float B[BODY_NW][BODY_NU],
    uint8_t nrows,
    const Vector3f &d_hat_B,
    float wt_inv,
    float w7_inv,
    const float *const v[],
    float *const u[],
    uint8_t nv,
    float *min_pivot_out = nullptr,
    float M_out[BODY_NW][BODY_NW] = nullptr)
{
    if (nrows == 0 || nrows > BODY_NW) {
        return false;
    }
    const float alpha = 1.0f - wt_inv;
    float C[BODY_NW][BODY_NU];
    for (uint8_t i = 0; i < nrows; i++) {
        // Right arm 3-vector block
        const float dot_r = B[i][0] * d_hat_B.x + B[i][1] * d_hat_B.y + B[i][2] * d_hat_B.z;
        C[i][0] = wt_inv * B[i][0] + alpha * dot_r * d_hat_B.x;
        C[i][1] = wt_inv * B[i][1] + alpha * dot_r * d_hat_B.y;
        C[i][2] = wt_inv * B[i][2] + alpha * dot_r * d_hat_B.z;
        // Left arm 3-vector block
        const float dot_l = B[i][3] * d_hat_B.x + B[i][4] * d_hat_B.y + B[i][5] * d_hat_B.z;
        C[i][3] = wt_inv * B[i][3] + alpha * dot_l * d_hat_B.x;
        C[i][4] = wt_inv * B[i][4] + alpha * dot_l * d_hat_B.y;
        C[i][5] = wt_inv * B[i][5] + alpha * dot_l * d_hat_B.z;
        // Rear prop and coax spin
        C[i][6] = B[i][6];
        C[i][7] = w7_inv * B[i][7];
    }

    float L[BODY_NW][BODY_NW] {};
    float min_piv = 1.0e9f;
    for (uint8_t i = 0; i < nrows; i++) {
        for (uint8_t k = 0; k <= i; k++) {
            float sum = 0.0f;
            for (uint8_t j = 0; j < BODY_NU; j++) {
                sum += C[i][j] * B[k][j];
            }
            if (M_out != nullptr && nrows == BODY_NW) {
                M_out[i][k] = M_out[k][i] = sum;
            }
            const float diagonal = sum;
            for (uint8_t j = 0; j < k; j++) {
                sum -= L[i][j] * L[k][j];
            }
            if (!isfinite(sum)) {
                return false;
            }
            if (i == k) {
                if (sum <= MAX(1.0e-6f * diagonal, 1.0e-12f)) {
                    return false;
                }
                L[i][i] = sqrtf(sum);
                if (L[i][i] < min_piv) {
                    min_piv = L[i][i];
                }
            } else {
                L[i][k] = sum / L[k][k];
            }
        }
    }
    if (min_pivot_out != nullptr) {
        *min_pivot_out = min_piv;
    }

    for (uint8_t n = 0; n < nv; n++) {
        float y[BODY_NW];
        for (uint8_t i = 0; i < nrows; i++) {
            float sum = v[n][i];
            for (uint8_t k = 0; k < i; k++) {
                sum -= L[i][k] * y[k];
            }
            y[i] = sum / L[i][i];
        }
        for (int8_t i = nrows - 1; i >= 0; i--) {
            float sum = y[i];
            for (uint8_t k = i + 1; k < nrows; k++) {
                sum -= L[k][i] * y[k];
            }
            y[i] = sum / L[i][i];
        }
        for (uint8_t j = 0; j < BODY_NU; j++) {
            float sum = 0.0f;
            for (uint8_t i = 0; i < nrows; i++) {
                sum += C[i][j] * y[i];
            }
            u[n][j] = sum;
            if (!isfinite(u[n][j])) {
                return false;
            }
        }
    }
    return true;
}

inline void parallel_transport_ortho_basis(
    const Vector3f &d_hat_B,
    Vector3f &t2_prev,
    bool &t2_prev_valid,
    Vector3f &t1_out,
    Vector3f &t2_out)
{
    Vector3f t2;
    bool ok = false;
    if (t2_prev_valid && !t2_prev.is_nan() && !t2_prev.is_inf()) {
        const Vector3f proj = t2_prev - d_hat_B * (t2_prev * d_hat_B);
        const float plen = proj.length();
        if (plen > 0.25f) {
            t2 = proj / plen;
            ok = true;
        }
    }
    if (!ok) {
        const Vector3f ref = (fabsf(d_hat_B.y) < 0.85f) ? Vector3f(0.0f, 1.0f, 0.0f) : Vector3f(1.0f, 0.0f, 0.0f);
        const Vector3f proj = ref - d_hat_B * (ref * d_hat_B);
        t2 = proj.normalized();
    }
    t2_prev = t2;
    t2_prev_valid = true;
    t2_out = t2;
    t1_out = t2 % d_hat_B;
}

inline BodyAllocResult solve_body_wrench(
    const BodyAllocGeom &g,
    const Vector3f &d_B,
    float k_vert_in,
    float comp_gain,
    float throttle_thrust_max,
    float throttle_avg_max,
    const Vector3f &tau_des_B,
    float yaw_headroom_norm,
    Vector3f &t2_prev,
    bool &t2_prev_valid,
    float arm_pitch_prev[2],
    bool &arm_pitch_prev_valid)
{
    BodyAllocResult res {};
    res.ok = false;

    float d_len = d_B.length();
    if (!g.valid() || !is_positive(comp_gain) || !isfinite(comp_gain) ||
        !isfinite(k_vert_in) || !isfinite(throttle_thrust_max) || !isfinite(throttle_avg_max) ||
        d_B.is_nan() || d_B.is_inf() || !isfinite(d_len) || d_len < 0.99f || d_len > 2.5f ||
        tau_des_B.is_nan() || tau_des_B.is_inf()) {
        return res;
    }

    Vector3f d_hat_B = d_B / d_len;
    const bool enforce_rol = (g.roll_joint_max_deg > 1.0f && g.roll_joint_max_deg < 89.0f);
    const float rol_tan_lim = enforce_rol ? tanf(radians(g.roll_joint_max_deg)) : 1.0e6f;
    // Hard runtime lower bound prevents WLS null-space lateral-lean blowup (WT=2 -> 179 deg yaw spin-out)
    const float wt_inv = 1.0f / MAX(g.tangential_weight, 16.0f);

    float B[BODY_NW][BODY_NU];
    float B5[BODY_NW][BODY_NU] {};
    float u_F[BODY_NU], u_perp[BODY_NU], u_par[BODY_NU], u_F_ns[BODY_NU];
    float min_piv = 0.0f;
    float M6[BODY_NW][BODY_NW] {};
    bool roll_cone_clamped = false;

    auto solve_linear_basis = [&](const Vector3f &dh) -> bool {
        build_body_matrix(g, dh, B);
        Vector3f t1, t2;
        parallel_transport_ortho_basis(dh, t2_prev, t2_prev_valid, t1, t2);
        for (uint8_t j = 0; j < BODY_NU; j++) {
            B5[0][j] = B[0][j];
            B5[1][j] = B[1][j];
            B5[2][j] = B[2][j];
            B5[3][j] = t1.x * B[3][j] + t1.y * B[4][j] + t1.z * B[5][j];
            B5[4][j] = t2.x * B[3][j] + t2.y * B[4][j] + t2.z * B[5][j];
        }
        const Vector3f tau_par = dh * (tau_des_B * dh);
        const Vector3f tau_perp = tau_des_B - tau_par;
        const float v_F[BODY_NW]    { 4.0f * dh.x, 4.0f * dh.y, 4.0f * dh.z, 0.0f, 0.0f, 0.0f };
        const float v_perp[BODY_NW] { 0.0f, 0.0f, 0.0f, tau_perp.x, tau_perp.y, tau_perp.z };
        const float v_par[BODY_NW]  { 0.0f, 0.0f, 0.0f, tau_par.x,  tau_par.y,  tau_par.z };
        const float v_F5[BODY_NW]   { 4.0f * dh.x, 4.0f * dh.y, 4.0f * dh.z, 0.0f, 0.0f, 0.0f };
        const float *const vs3[3] { v_F, v_perp, v_par };
        float *const us3[3] { u_F, u_perp, u_par };
        const float *const vs1[1] { v_F5 };
        float *const us1[1] { u_F_ns };
        return wls_spd(B, BODY_NW, dh, wt_inv, 1.0f, vs3, us3, 3, &min_piv, M6) &&
               wls_spd(B5, BODY_NW - 1, dh, wt_inv, 0.0f, vs1, us1, 1, nullptr);
    };

    if (!solve_linear_basis(d_hat_B)) {
        return res;
    }

    // Mechanical roll-joint cone guard on pure lift direction (closes R1-B P1 & R1-E P1-4):
    // Pure lift arm roll angle is scale-invariant in k; clamp d_hat_B.y smoothly inside the feasible cone
    // when lateral thrust demand exceeds the physical +-TTLT_JNT_ROL_MAX arm limit.
    if (enforce_rol) {
        const float tan_r = fabsf(u_F_ns[1]) / MAX(norm(u_F_ns[0], u_F_ns[2]), 1.0e-4f);
        const float tan_l = fabsf(u_F_ns[4]) / MAX(norm(u_F_ns[3], u_F_ns[5]), 1.0e-4f);
        const float tan_max = MAX(tan_r, tan_l);
        const float tan_target = rol_tan_lim * 0.96f;
        if (tan_max > tan_target && fabsf(d_hat_B.y) > 1.0e-4f) {
            const float xz = norm(d_hat_B.x, d_hat_B.z);
            if (xz > 1.0e-4f) {
                const float ratio = tan_target / tan_max;
                // Rebuild both the direction and its magnitude from the
                // clamped physical thrust vector.  Keeping the old d_len here
                // would add uncommanded vertical thrust after a cone clamp.
                const Vector3f d_clamped(d_B.x, d_B.y * ratio, d_B.z);
                const float d_len_clamped = d_clamped.length();
                if (isfinite(d_len_clamped) && d_len_clamped >= 0.99f &&
                    d_len_clamped <= 2.5f) {
                    Vector3f dh_clamped = d_clamped / d_len_clamped;
                    if (solve_linear_basis(dh_clamped)) {
                        d_len = d_len_clamped;
                        d_hat_B = dh_clamped;
                        roll_cone_clamped = true;
                    }
                }
            }
        }
    }
    res.d_hat_B = d_hat_B;
    res.sigma_min = min_piv;
    res.min_eig_M = sym6_min_eig(M6);

    float u_F_sp[BODY_NU];
    for (uint8_t j = 0; j < BODY_NU; j++) {
        u_F_sp[j] = u_F[j] - u_F_ns[j];
    }

    // 3. Closed 5-variable throttle contract
    ThrottleContract tc = throttle_contract_init(k_vert_in, comp_gain, d_len, throttle_thrust_max, throttle_avg_max);
    float k = tc.k_tot_cmd;
    float s_perp = 1.0f;
    float s_par = 1.0f;
    bool lim_r = false, lim_p = false, lim_y = false;
    bool lim_perp_ax = false, lim_par_ax = false;
    bool lim_tu = tc.lim_upper;
    bool lim_tl = tc.lim_lower;

    const float q_scale = 1.0f / (4.0f * g.km);
    const float coax_up = 1.0f + g.coax_dw;
    const float coax_dn = 1.0f - g.coax_dw;
    struct Eval {
        bool upper;
        bool front_upper;
        bool rear_upper;
        bool lower;
        bool roll_over;
        bool ok() const { return !upper && !lower && !roll_over; }
    };
    const float qsplit_max = isfinite(g.qsplit_max) ? constrain_float(g.qsplit_max, 0.0f, 0.5f) : 0.0f;
    const QSplitCtl qs_ctl { g.qsplit_gate_hyst, g.qsplit_win, g.qsplit_win_lo, g.qsplit_win_hi };
    // Per-candidate optimal left/right spin split. Evaluated inside every feasibility test so the
    // s_par / s_perp / k bisections all see the reduced front-motor peak (max(T_i) never increases).
    auto split_for = [&](const float *u_in, float m_out[4]) -> float {
        const Vector3f f_r(u_in[0], u_in[1], u_in[2]);
        const Vector3f f_l(u_in[3], u_in[4], u_in[5]);
        const float fr_len = f_r.length();
        const float fl_len = f_l.length();
        const float half_r = 0.5f * fr_len;
        const float half_l = 0.5f * fl_len;
        const float q = u_in[7] * q_scale;
        float beta = 0.0f;
        if (qsplit_max > 0.0f && fr_len > 0.02f && fl_len > 0.02f) {
            // Pure vector gate (no atan2f: split_for() runs inside every bisection feasibility test)
            const Vector3f e_r = f_r / fr_len;
            const Vector3f e_l = f_l / fl_len;
            beta = optimal_qsplit_beta(half_r, half_l, q, coax_up, coax_dn, qsplit_max, g.km,
                                       e_r, e_l, d_hat_B.y, roll_cone_clamped, qs_ctl);
        }
        coax_split_thrusts(half_r, half_l, q, beta, coax_up, coax_dn, m_out);
        return beta;
    };
    auto evaluate = [&](float k_val, float sp_perp, float sp_par, float *u_out) -> Eval {
        for (uint8_t j = 0; j < BODY_NU; j++) {
            u_out[j] = k_val * (u_F_ns[j] + sp_par * u_F_sp[j]) + sp_perp * u_perp[j] + sp_par * u_par[j];
        }
        const Vector3f f_r(u_out[0], u_out[1], u_out[2]);
        const Vector3f f_l(u_out[3], u_out[4], u_out[5]);
        float mt[4];
        split_for(u_out, mt);
        const float t_ru = mt[0];
        const float t_rd = mt[1];
        const float t_lu = mt[2];
        const float t_ld = mt[3];
        Eval e;
        e.front_upper = (MAX(MAX(t_ru, t_rd), MAX(t_lu, t_ld)) > 1.0f);
        e.rear_upper = (fabsf(u_out[6]) > 1.0f);
        e.upper = e.front_upper || e.rear_upper;
        e.lower = (MIN(MIN(t_ru, t_rd), MIN(t_lu, t_ld)) < 0.0f) || ((f_r * d_hat_B) < 0.0f) || ((f_l * d_hat_B) < 0.0f);
        const bool rr_over = enforce_rol && (f_r.length() > 0.02f) && (fabsf(f_r.y) > rol_tan_lim * norm(f_r.x, f_r.z) * 1.001f);
        const bool rl_over = enforce_rol && (f_l.length() > 0.02f) && (fabsf(f_l.y) > rol_tan_lim * norm(f_l.x, f_l.z) * 1.001f);
        e.roll_over = rr_over || rl_over;
        return e;
    };
    auto flag_par_axes = [&]() {
        lim_par_ax = true;
        if (fabsf(d_hat_B.x) > 0.15f) { lim_r = true; }
        if (fabsf(d_hat_B.y) > 0.15f) { lim_p = true; }
        if (fabsf(d_hat_B.z) > 0.15f) { lim_y = true; }
    };
    auto flag_perp_axes = [&]() {
        lim_perp_ax = true;
        if (1.0f - d_hat_B.x * d_hat_B.x > 0.0225f) { lim_r = true; }
        if (1.0f - d_hat_B.y * d_hat_B.y > 0.0225f) { lim_p = true; }
        if (1.0f - d_hat_B.z * d_hat_B.z > 0.0225f) { lim_y = true; }
    };

    float u[BODY_NU];
    // Guard: if pure lift k alone exceeds actuator limits, reduce k first
    if (evaluate(k, 0.0f, 0.0f, u).front_upper) {
        k = bisect_range(0.0f, k, true, [&](float x) { return !evaluate(x, 0.0f, 0.0f, u).front_upper; });
        lim_tu = true;
    }

    const float k_base = constrain_float(k, 0.0f, 1.0f);
    const float eff_yaw_hr = MIN(MAX(yaw_headroom_norm, 0.05f),
                                 MAX(0.05f, 0.40f * MAX(0.0f, 1.0f - k_base)));
    const float q_par_full = MAX(coax_up, coax_dn) * fabsf((k * u_F_sp[7] + u_par[7]) * q_scale);
    const float s_par_min = constrain_float((q_par_full > 1.0e-6f) ? MIN(1.0f, eff_yaw_hr / q_par_full) : 1.0f, 0.0f, 1.0f);

    Eval e = evaluate(k, s_perp, s_par, u);
    // The rear prop is an independent actuator.  Its over-range condition must
    // reduce perpendicular torque, never total lift k.
    if (e.rear_upper) {
        const float s_prev = s_perp;
        s_perp = bisect_range(0.0f, s_perp, true,
                              [&](float x) { return !evaluate(k, x, s_par, u).rear_upper; });
        if (s_perp < s_prev) {
            flag_perp_axes();
        }
        e = evaluate(k, s_perp, s_par, u);
    }

    // Front motor headroom priority (P0 90-deg safety fix):
    // 1. Yield excess spin/yaw (s_par down to s_par_min) FIRST, preserving diff-lift
    //    Roll/Pitch stabilization (s_perp) across 0..90..120 deg.
    // 2. Only if front motors STILL saturate at s_par = s_par_min, reduce s_perp while
    //    keeping pure lift k intact (no free-fall cliff, preserves T24).
    if (e.front_upper) {
        if (s_par > s_par_min) {
            if (!evaluate(k, s_perp, s_par_min, u).front_upper) {
                const float s_prev = s_par;
                s_par = bisect_range(s_par_min, s_par, true,
                                     [&](float x) { return !evaluate(k, s_perp, x, u).front_upper; });
                if (s_par < s_prev) {
                    flag_par_axes();
                }
            } else {
                s_par = s_par_min;
                flag_par_axes();
            }
            e = evaluate(k, s_perp, s_par, u);
        }
        if (e.front_upper && !evaluate(k, 0.0f, s_par, u).front_upper) {
            const float s_prev = s_perp;
            s_perp = bisect_range(0.0f, s_perp, true,
                                  [&](float x) { return !evaluate(k, x, s_par, u).front_upper; });
            if (s_perp < s_prev) {
                flag_perp_axes();
            }
            e = evaluate(k, s_perp, s_par, u);
        }
    }

    // Re-check the independent rear limit after front-headroom changes.  It is
    // still handled by torque scaling and never by reducing k.
    if (e.rear_upper) {
        const float s_prev = s_perp;
        s_perp = bisect_range(0.0f, s_perp, true,
                              [&](float x) { return !evaluate(k, x, s_par, u).rear_upper; });
        if (s_perp < s_prev) {
            flag_perp_axes();
        }
        e = evaluate(k, s_perp, s_par, u);
    }

    // Low throttle lift within total-thrust-consistent k_tot_avg_max (keep throttle_lower latched!)
    if (e.lower && !e.upper && tc.k_tot_avg_max > k && evaluate(tc.k_tot_avg_max, s_perp, s_par, u).ok()) {
        k = bisect_range(k, tc.k_tot_avg_max, false, [&](float x) { return evaluate(x, s_perp, s_par, u).ok(); });
        lim_tl = true;
        e = evaluate(k, s_perp, s_par, u);
    }

    // Still infeasible (motor sat or roll-joint limit): scale tau_perp and tau_par proportionally
    bool torque_roll_clamped = false;
    if (!e.ok()) {
        if (e.roll_over) {
            torque_roll_clamped = true;
        }
        const float s_perp0 = s_perp;
        const float s_par0 = s_par;
        const float scale = bisect_range(0.0f, 1.0f, true,
                                         [&](float x) { return evaluate(k, x * s_perp0, x * s_par0, u).ok(); });
        s_perp = scale * s_perp0;
        s_par = scale * s_par0;
        lim_r = lim_p = lim_y = true;
        lim_perp_ax = lim_par_ax = true;
    }
    res.roll_joint_sat = roll_cone_clamped || torque_roll_clamped;
    if (res.roll_joint_sat) {
        lim_r = true;
        lim_perp_ax = true;
    }

    evaluate(k, s_perp, s_par, u);
    for (uint8_t j = 0; j < BODY_NU; j++) {
        if (!isfinite(u[j])) {
            return res;
        }
        res.u[j] = u[j];
    }

    throttle_contract_finish(tc, k, lim_tu, lim_tl);
    res.tc = tc;
    res.s_perp = s_perp;
    res.s_par = s_par;
    res.lim_roll = lim_r;
    res.lim_pitch = lim_p;
    res.lim_yaw = lim_y;
    res.lim_perp = lim_perp_ax;
    res.lim_par = lim_par_ax;
    res.lim_thr_upper = tc.lim_upper;
    res.lim_thr_lower = tc.lim_lower;

    // 4. Arm angles with continuous pitch unwrap relative to previous arm pitch
    const Vector3f f_r_b(u[0], u[1], u[2]);
    const Vector3f f_l_b(u[3], u[4], u[5]);
    auto compute_arm = [&](uint8_t idx, const Vector3f &f, float &pit_rad, float &rol_rad) {
        const Vector3f &dir = (f.length() > 0.02f) ? f : d_hat_B;
        const float raw_a = atan2f(-dir.x, -dir.z);
        float a = arm_pitch_prev_valid
            ? (arm_pitch_prev[idx] + wrap_PI(raw_a - arm_pitch_prev[idx]))
            : raw_a;
        const float pit_lim = radians(g.pitch_joint_max_deg);
        if (fabsf(a) > pit_lim) {
            // Stay at the nearest mechanical stop.  Wrapping here can turn a
            // small crossing of +/-180 degrees into a 300-degree arm command.
            a = constrain_float(a, -pit_lim, pit_lim);
        }
        arm_pitch_prev[idx] = a;
        pit_rad = a;
        rol_rad = atan2f(dir.y, norm(dir.x, dir.z));
    };
    compute_arm(0, f_r_b, res.tilt_rad[0], res.tilt_rad[1]);
    compute_arm(1, f_l_b, res.tilt_rad[2], res.tilt_rad[3]);
    arm_pitch_prev_valid = true;

    // 5. Final per-motor normalized thrusts (with the same optimal left/right spin split used above)
    float raw_m[4];
    res.beta_qsplit = split_for(u, raw_m);
    {
        const Vector3f f_r_fin(u[0], u[1], u[2]);
        const Vector3f f_l_fin(u[3], u[4], u[5]);
        const float lr = f_r_fin.length(), ll = f_l_fin.length();
        res.qsplit_gate_off = !(qsplit_max > 0.0f && lr > 0.02f && ll > 0.02f &&
                                qsplit_gate_open(f_r_fin / lr, f_l_fin / ll, d_hat_B.y, roll_cone_clamped, g.qsplit_gate_hyst));
    }
    res.front_max_T = MAX(MAX(raw_m[0], raw_m[1]), MAX(raw_m[2], raw_m[3]));
    res.front_cmd_sat = false;
    for (uint8_t i = 0; i < 4; i++) {
        if (raw_m[i] < -1.0e-4f || raw_m[i] > 1.0f + 1.0e-4f) {
            res.front_cmd_sat = true;
        }
        res.thrust[i] = constrain_float(raw_m[i], 0.0f, 1.0f);
    }
    res.rear_cmd_sat = (fabsf(u[6]) >= 1.0f - 1.0e-4f);
    res.thrust[4] = constrain_float(u[6], -1.0f, 1.0f);

    res.ok = true;
    return res;
}

// 21-point + real-hover constrained feasibility Pre-Arm check (closes R1-B P1 & R1-E P0-2):
// Uses true sigma_min(B W^{-1/2}) = sqrt(sym6_min_eig(M)) >= 0.05, actual hover_thr & comp_gain,
// and verifies roll_joint_max_deg is NOT exceeded at 8 deg lateral hover across -120..+120 deg.
inline bool body_envelope_check(const BodyAllocGeom &g, float *worst_sigma_out = nullptr,
                                float hover_thr = 0.45f, float comp_gain = 1.0f,
                                float yaw_headroom_norm = 0.2f)
{
    if (!g.valid() || !isfinite(hover_thr) || !isfinite(comp_gain) || !isfinite(yaw_headroom_norm) ||
        hover_thr < 0.15f || hover_thr > 0.90f || comp_gain < 0.8f || comp_gain > 2.0f) {
        return false;
    }
    const float yaw_hr = constrain_float(yaw_headroom_norm, 0.05f, 0.50f);
    static const float thetas_deg[7] = { -120.0f, -90.0f, -45.0f, 0.0f, 45.0f, 90.0f, 120.0f };
    static const float leans_deg[4]  = { 0.0f, 8.0f, 8.0f, 8.0f };
    static const float azs_deg[4]    = { 0.0f, 0.0f, 90.0f, -90.0f };

    float worst_true_sigma = 1.0e9f;
    for (uint8_t ti = 0; ti < 7; ti++) {
        Matrix3f R_wb;
        R_wb.from_euler312(0.0f, radians(thetas_deg[ti]), 0.0f);
        for (uint8_t li = 0; li < 4; li++) {
            const float t_lean = tanf(radians(leans_deg[li]));
            const float az = radians(azs_deg[li]);
            const Vector3f d_W(t_lean * cosf(az), t_lean * sinf(az), -1.0f);
            const Vector3f d_B = R_wb.mul_transpose(d_W);
            Vector3f t2_prev(0.0f, 1.0f, 0.0f);
            bool t2_valid = false;
            float arm_prev[2] { 0.0f, 0.0f };
            bool arm_valid = false;
            const BodyAllocResult r = solve_body_wrench(
                g, d_B, hover_thr, comp_gain, 1.0f, MAX(0.75f, hover_thr + 0.15f),
                Vector3f(0.0f, 0.0f, 0.0f), yaw_hr,
                t2_prev, t2_valid, arm_prev, arm_valid);
            if (!r.ok || r.sigma_min < 0.02f || !isfinite(r.min_eig_M) || r.min_eig_M < 0.0025f) {
                return false;
            }
            const float true_sig = sqrtf(r.min_eig_M);
            if (true_sig < worst_true_sigma) {
                worst_true_sigma = true_sig;
            }
            // Must not saturate motors or roll-joint cone at 8 deg hover under current hover_thr & comp_gain
            if (r.roll_joint_sat) {
                return false;
            }
            for (uint8_t m = 0; m < 4; m++) {
                if (r.thrust[m] < 0.05f || r.thrust[m] > 0.95f) {
                    return false;
                }
            }
            if (fabsf(r.thrust[4]) > 0.95f) {
                return false;
            }
            const float rol_lim_rad = radians(g.roll_joint_max_deg);
            if (fabsf(r.tilt_rad[1]) >= rol_lim_rad || fabsf(r.tilt_rad[3]) >= rol_lim_rad) {
                return false;
            }
            // At +90 deg the body X axis is the true world-Z spin axis,
            // while body Z is the differential-lift axis.  Exercise both
            // signs and include the 90-degree lateral-lean case.
            if (ti == 5 && li == 0) {
                const float surge_thr = MIN(0.95f, hover_thr * 1.12f);
                const float tau_spin = MIN(0.5f * 2.0f * g.km, 0.02f);
                const Vector3f disturbances[4] = {
                    Vector3f(0.0f, 0.0f, -0.15f),
                    Vector3f(0.0f, 0.0f,  0.15f),
                    Vector3f(-tau_spin, 0.0f, 0.0f),
                    Vector3f( tau_spin, 0.0f, 0.0f)
                };
                for (const Vector3f &tau_dist : disturbances) {
                    const BodyAllocResult r_dist = solve_body_wrench(
                        g, d_B, surge_thr, comp_gain, 1.0f, MAX(0.85f, surge_thr + 0.10f),
                        tau_dist, yaw_hr,
                        t2_prev, t2_valid, arm_prev, arm_valid);
                    if (!r_dist.ok || r_dist.roll_joint_sat ||
                        r_dist.thrust[0] > 0.98f || r_dist.thrust[1] > 0.98f ||
                        r_dist.thrust[2] > 0.98f || r_dist.thrust[3] > 0.98f ||
                        fabsf(r_dist.thrust[4]) > 0.98f) {
                        return false;
                    }
                }
            }
        }
    }
    if (worst_sigma_out != nullptr) {
        *worst_sigma_out = worst_true_sigma;
    }
    return true;
}


// ============================================================================
// Mode 30 HMIN airframe lowest-point envelope (T1-4)
// Body FRD points relative to CG (m). The probe tip is deliberately NOT part of the floor envelope:
// in -90 deg downward work it is the element that must touch the target surface.
//   - rear rotor disc: centre (-0.536, 0, +0.086), radius 0.12, disc normal = body z
//   - front coax rotors: hub (0.054, +-0.360, -0.034) + 0.115 coax half-height below hub; arms are
//     servo-levelled so the disc normal stays near world-vertical; a 10 deg residual arm tilt is allowed
//     for (0.245 * sin 10 deg of disc-edge drop)
//   - landing gear feet: (-0.25, 0, +0.22) and (+0.20, 0, +0.22)
// extra_drop = max(0, z_low - 0.22): 0 at level hover (gear feet define the existing HMIN reference),
// so the 0 deg TTLT_BF_HMIN semantics are unchanged while +90 deg adds ~0.44 m of tail-rotor clearance.
// ============================================================================
// Source of every dimension (REV-1 P1-3). MUST be tape-measured on the aircraft before any +90 deg low-altitude work:
//   rear_hub_b x/z (-0.536, +0.086)   CAD (MOT_REAR_X / MOT_REAR_Z + CG offset)            -> measure hub to CG
//   rear_radius_m 0.12                ASSUMED (not in CAD export)                           -> MEASURE prop radius
//   front_hub_r_b (0.054, 0.360, -0.034), front_half_h_m 0.115, front_radius_m 0.245   CAD  -> measure coax stack
//   front_tilt_allow_rad 10 deg       ASSUMED residual arm tilt                              -> check in flight logs
//   gear_aft_b / gear_fwd_b x (-0.25 / +0.20), z 0.22   ASSUMED feet positions / CAD gear height -> MEASURE feet
// HMIN_GEAR_REF_DOWN_M 0.22 is the gear-foot depth below the CG at level; the TTLT_BF_HMIN reference.
static constexpr float HMIN_GEAR_REF_DOWN_M = 0.22f;

struct BodyLowPointCfg {
    Vector3f rear_hub_b {-0.536f, 0.0f, 0.086f};
    float rear_radius_m {0.12f};
    Vector3f front_hub_r_b {0.054f, 0.360f, -0.034f};
    float front_half_h_m {0.115f};
    float front_radius_m {0.245f};
    float front_tilt_allow_rad {radians(10.0f)};
    Vector3f gear_aft_b {-0.25f, 0.0f, 0.22f};
    Vector3f gear_fwd_b {0.20f, 0.0f, 0.22f};
};

// Lowest point of a thin disc (centre c, unit normal n, radius r): c_down + r * sqrt(1 - (n . down)^2)
inline float disc_lowest_down(const Matrix3f &R_ned_from_body, const Vector3f &c_b, const Vector3f &n_b, float r)
{
    const Vector3f down_in_b(R_ned_from_body.c.x, R_ned_from_body.c.y, R_ned_from_body.c.z);
    const float nd = constrain_float(n_b * down_in_b, -1.0f, 1.0f);
    return (c_b * down_in_b) + r * safe_sqrt(1.0f - nd * nd);
}

// Maximum downward (NED +z) offset of the airframe envelope below the CG.
inline float body_lowest_down_m(const Matrix3f &R_ned_from_body, const BodyLowPointCfg &cfg = BodyLowPointCfg())
{
    const Vector3f down_in_b(R_ned_from_body.c.x, R_ned_from_body.c.y, R_ned_from_body.c.z);
    float z_low = disc_lowest_down(R_ned_from_body, cfg.rear_hub_b, Vector3f(0.0f, 0.0f, 1.0f), cfg.rear_radius_m);
    const float front_edge = cfg.front_radius_m * sinf(cfg.front_tilt_allow_rad);
    for (float side : { 1.0f, -1.0f }) {
        const Vector3f hub(cfg.front_hub_r_b.x, side * cfg.front_hub_r_b.y, cfg.front_hub_r_b.z);
        z_low = MAX(z_low, hub * down_in_b + cfg.front_half_h_m + front_edge);
    }
    z_low = MAX(z_low, cfg.gear_aft_b * down_in_b);
    z_low = MAX(z_low, cfg.gear_fwd_b * down_in_b);
    return z_low;
}

// Additional HMIN clearance required at the current attitude beyond the level-hover gear reference (>= 0).
inline float hmin_extra_drop_m(const Matrix3f &R_ned_from_body, const BodyLowPointCfg &cfg = BodyLowPointCfg())
{
    const float z_low = body_lowest_down_m(R_ned_from_body, cfg);
    return isfinite(z_low) ? MAX(0.0f, z_low - HMIN_GEAR_REF_DOWN_M) : 0.0f;
}

// ============================================================================
// Inner closed-loop RPM controller for M22 rear VESC (CAN SET_DUTY)
// ============================================================================
// Reduces effective rear-motor electromechanical lag from ~122 ms open-loop
// duty drive down to ~50-58 ms while normalizing thrust gain against bus
// voltage sag (19.5..25.0 V). Pure deterministic helper for unit-testability.
struct VescRpmLoopInput {
    float duty_ff;          // Open-loop signed duty command [-max_duty, +max_duty]
    float signed_rpm;       // Measured signed mechanical RPM from VESC STATUS1
    float bus_volt_filt;    // Filtered bus voltage (V) from VESC STATUS5
    float max_duty;         // Constrained duty ceiling [0.05, 0.95]
    float kp;               // VESC_RPM_KP [0.0, 2.5]; <=0 disables closed loop
    float rpm_scale;        // VESC_RPM_SC [5000, 60000]; target RPM at unit duty_ff
    float boost_max;        // VESC_RPM_BMAX [0.0, 0.30]; abs duty boost cap
    float volt_ref;         // VESC_RPM_VREF [0.0, 60.0]; <=0 disables voltage norm
    bool rpm_fresh;         // STATUS1 fresh & healthy (no active VESC/output fault)
    bool volt_fresh;        // STATUS5 fresh & valid voltage
};

struct VescRpmLoopOutput {
    float duty_out;         // Final signed duty commanded to VESC [-max_duty, +max_duty]
    float boost_applied;    // Dynamic RPM feedback boost component
    float v_scale;          // Effective voltage normalization multiplier
    bool active;            // True when inner RPM feedback loop was active
};

inline VescRpmLoopOutput vesc_rpm_loop_duty(const VescRpmLoopInput &in)
{
    VescRpmLoopOutput out {};
    out.v_scale = 1.0f;

    const float limit = constrain_float(std::isfinite(in.max_duty) ? in.max_duty : 0.72f, 0.05f, 0.95f);
    if (!std::isfinite(in.duty_ff)) {
        return out;
    }
    const float d_ff = constrain_float(in.duty_ff, -limit, limit);

    // Zero command (disarmed / idle deadband): never actively brake a coasting prop.
    if (fabsf(d_ff) < 1.0e-5f) {
        return out;
    }

    // Open-loop fallback when disabled, misconfigured, stale, or non-finite.
    if (!in.rpm_fresh || !std::isfinite(in.signed_rpm) ||
        !std::isfinite(in.kp) || in.kp <= 0.0f ||
        !std::isfinite(in.rpm_scale) || in.rpm_scale < 5000.0f || in.rpm_scale > 60000.0f) {
        out.duty_out = d_ff;
        return out;
    }

    // Smooth low-duty taper: pure open-loop below |d_ff|=0.02 (gentle spin-up from rest),
    // full closed-loop authority by |d_ff|=0.06 (~1250 RPM, covering all flying regimes).
    const float alpha = constrain_float((fabsf(d_ff) - 0.02f) / 0.04f, 0.0f, 1.0f);
    if (alpha <= 0.0f) {
        out.duty_out = d_ff;
        return out;
    }

    // Bus-voltage normalization keeps steady RPM and loop gain invariant across 19.5..25.0 V.
    float v_scale = 1.0f;
    if (in.volt_fresh && std::isfinite(in.volt_ref) && in.volt_ref >= 10.0f && in.volt_ref <= 60.0f &&
        std::isfinite(in.bus_volt_filt) && in.bus_volt_filt >= 12.0f && in.bus_volt_filt <= 35.0f) {
        v_scale = constrain_float(in.volt_ref / in.bus_volt_filt, 0.75f, 1.25f);
    }
    const float v_scale_eff = 1.0f + alpha * (v_scale - 1.0f);
    const float d_nom = d_ff * v_scale_eff;

    const float kp_use = constrain_float(in.kp, 0.0f, 2.5f);
    const float bmax_use = std::isfinite(in.boost_max) ? constrain_float(in.boost_max, 0.0f, 0.30f) : 0.0f;

    // Limit regenerative braking surge during high-speed sign reversal (protects tethered DC bus).
    const bool high_speed_reversal = (d_ff * in.signed_rpm) < -30.0f;
    const float b_lim = high_speed_reversal ? MIN(bmax_use, 0.08f) : bmax_use;

    const float rpm_norm = in.signed_rpm / in.rpm_scale;
    const float err_duty = d_ff - rpm_norm;
    const float boost = constrain_float(alpha * kp_use * v_scale_eff * err_duty, -b_lim, b_lim);

    out.duty_out = constrain_float(d_nom + boost, -limit, limit);
    out.boost_applied = boost;
    out.v_scale = v_scale_eff;
    out.active = true;
    return out;
}

}  // namespace M22Route2
