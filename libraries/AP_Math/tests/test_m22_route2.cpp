#include <AP_gtest.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/m22_route2_math.h>
#include <cmath>

using namespace M22Route2;

static OuterLoopConfig make_default_cfg()
{
    OuterLoopConfig cfg {};
    cfg.kp_roll = 4.5f;
    cfg.kp_pitch = 4.5f;
    cfg.kp_yaw = 4.5f;
    cfg.accel_roll_max_radss = radians(550.0f);
    cfg.accel_pitch_max_radss = radians(550.0f);
    cfg.accel_yaw_max_radss = radians(135.0f);
    cfg.yaw_slew_max_rads = radians(90.0f);
    cfg.yaw_err_max_rad = radians(45.0f);
    cfg.rate_max_rads = Vector3f(radians(220.0f), radians(220.0f), radians(120.0f));
    return cfg;
}

// ==============================================================================
// T9: 312 Kinematics (J312, J312_inv, J312_dot) & Mode 29/30 Reflection Matrix
// ==============================================================================
TEST(M22Route2, T9_KinematicsAndReflection)
{
    const float phis[] = {-60.0f, -30.0f, 0.0f, 30.0f, 60.0f};
    const float thetas[] = {-179.0f, -120.0f, -90.0f, -45.0f, 0.0f, 45.0f, 90.0f, 120.0f, 179.0f};
    const float yaws[] = {-179.0f, -90.0f, 0.0f, 90.0f, 179.0f};

    for (float pd : phis) {
        for (float td : thetas) {
            for (float yd : yaws) {
                const float phi = radians(pd);
                const float theta = radians(td);
                const float yaw = radians(yd);
                Matrix3f R;
                R.from_euler312(phi, theta, yaw);
                const Vector3f e = R.to_euler312();
                Matrix3f R2;
                R2.from_euler312(e.x, e.y, e.z);
                for (uint8_t r = 0; r < 3; r++) {
                    for (uint8_t c = 0; c < 3; c++) {
                        EXPECT_NEAR(R[r][c], R2[r][c], 1.0e-5f);
                    }
                }
                const Matrix3f J = j312(phi, theta);
                Matrix3f Jinv;
                ASSERT_TRUE(j312_inv(phi, theta, Jinv));
                const Matrix3f prod = Jinv * J;
                EXPECT_NEAR(prod.a.x, 1.0f, 1.0e-5f);
                EXPECT_NEAR(prod.a.y, 0.0f, 1.0e-5f);
                EXPECT_NEAR(prod.a.z, 0.0f, 1.0e-5f);
                EXPECT_NEAR(prod.b.x, 0.0f, 1.0e-5f);
                EXPECT_NEAR(prod.b.y, 1.0f, 1.0e-5f);
                EXPECT_NEAR(prod.b.z, 0.0f, 1.0e-5f);
                EXPECT_NEAR(prod.c.x, 0.0f, 1.0e-5f);
                EXPECT_NEAR(prod.c.y, 0.0f, 1.0e-5f);
                EXPECT_NEAR(prod.c.z, 1.0f, 1.0e-5f);
            }
        }
    }

    // Singularity guard |cos(phi)| < 0.25 must return false
    Matrix3f Jbad;
    EXPECT_FALSE(j312_inv(radians(80.0f), radians(90.0f), Jbad));
    EXPECT_FALSE(j312_inv(radians(-85.0f), radians(120.0f), Jbad));

    // Exact GPT-6.3 Round-1 check: phi=30, theta=120, omega=(1,0,0) -> theta_dot = +0.5
    Matrix3f Jinv_ce;
    ASSERT_TRUE(j312_inv(radians(30.0f), radians(120.0f), Jinv_ce));
    const Vector3f edot = Jinv_ce * Vector3f(1.0f, 0.0f, 0.0f);
    EXPECT_NEAR(edot.y, 0.5f, 1.0e-5f);

    // Finite-difference J312_dot check
    const float eps = 1.0e-3f;
    const float phi0 = radians(25.0f), th0 = radians(115.0f);
    const float pdot = 0.7f, tdot = -1.1f;
    const Matrix3f Jp = j312(phi0 + eps * pdot, th0 + eps * tdot);
    const Matrix3f Jm = j312(phi0 - eps * pdot, th0 - eps * tdot);
    const Matrix3f Jdot_num = (Jp - Jm) * (0.5f / eps);
    const Matrix3f Jdot_ana = j312_dot(phi0, th0, pdot, tdot);
    for (uint8_t r = 0; r < 3; r++) {
        for (uint8_t c = 0; c < 3; c++) {
            EXPECT_NEAR(Jdot_num[r][c], Jdot_ana[r][c], 1.0e-3f);
        }
    }

    // Mode 29/30 R_ned_from_tfru orthogonal reflection contract (det = -1)
    const float m_thetas[] = {0.0f, 45.0f, 90.0f, 120.0f};
    const float m_yaws[] = {-135.0f, 0.0f, 60.0f, 180.0f};
    for (float td : m_thetas) {
        for (float yd : m_yaws) {
            const Matrix3f R_ref = ned_from_tfru(radians(td), radians(yd));
            EXPECT_NEAR(R_ref.det(), -1.0f, 1.0e-5f);
            const Matrix3f RtR = R_ref.transposed() * R_ref;
            EXPECT_NEAR(RtR.a.x, 1.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.b.y, 1.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.c.z, 1.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.a.y, 0.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.a.z, 0.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.b.z, 0.0f, 1.0e-5f);
        }
    }
}

// ==============================================================================
// T10 & T11: Single-Mode Hysteresis, GPT-6.3 CE, FF+Sat Vdot<0, q/-q, P1-V3-1 Pullback
// ==============================================================================
TEST(M22Route2, T10_OuterLoopNoCancellationAndLyapunovWithFFSat)
{
    const OuterLoopConfig cfg = make_default_cfg();

    // 1. Exact GPT-6.3 P0-V2-1 killer counterexample (phi_b=65.9445 deg, theta_b=-164.0935 -> theta_t=15.1032)
    Matrix3f R_ce;
    R_ce.from_euler312(radians(65.9445f), radians(-164.0935f), radians(-132.2941f));
    Quaternion q_ce;
    q_ce.from_rotation_matrix(R_ce);
    OuterLoopState st {};
    st.reset(radians(-131.3929), false);
    const OuterLoopOutput out_ce = body_outer_step(
        q_ce, radians(60.0f), radians(15.1032f), 0.0f, 0.0f, 0.0f,
        0.0025f, false, 0.0, false, cfg, st);
    EXPECT_TRUE(out_ce.in_upset);
    EXPECT_GT(out_ce.omega_cmd_body_rads.length(), 2.0f);

    // 2. Dense 55..89.9 deg sweep + q/-q invariance + FF+sat strict Vdot < 0
    const float phis[] = {55.0f, 60.0f, 62.5f, 64.9f, 65.0f, 65.1f, 67.5f, 70.0f, 75.0f, 85.0f, 89.9f};
    const float thetas[] = {-179.5f, -164.0f, -90.0f, 0.0f, 90.0f, 120.0f, 179.5f};
    for (float pd : phis) {
        for (float td : thetas) {
            Matrix3f R_wb;
            R_wb.from_euler312(radians(pd), radians(td), radians(-132.0f));
            Quaternion q_wb;
            q_wb.from_rotation_matrix(R_wb);
            OuterLoopState s1 {}, s2 {};
            s1.reset(radians(-131.0), false);
            s2.reset(radians(-131.0), false);
            const OuterLoopOutput o1 = body_outer_step(
                q_wb, 0.0f, radians(15.0f), radians(15.0f), radians(40.0f), radians(30.0f),
                0.0025f, false, 0.0, false, cfg, s1);
            const OuterLoopOutput o2 = body_outer_step(
                quat_neg(q_wb), 0.0f, radians(15.0f), radians(15.0f), radians(40.0f), radians(30.0f),
                0.0025f, false, 0.0, false, cfg, s2);
            // Strict q <-> -q invariance
            EXPECT_NEAR((o1.omega_cmd_body_rads - o2.omega_cmd_body_rads).length(), 0.0f, 1.0e-5f);
            // Strict per-axis rate limits
            for (uint8_t i = 0; i < 3; i++) {
                EXPECT_LE(fabsf(o1.omega_cmd_body_rads[i]), cfg.rate_max_rads[i] + 1.0e-5f);
            }
            // Strict Vdot < 0 in normal envelope even with FF + rate limits
            if (!o1.in_upset) {
                Matrix3f Jinv;
                ASSERT_TRUE(j312_inv(radians(pd), radians(td), Jinv));
                const Vector3f edot_err = o1.td_eff_rads - (Jinv * o1.omega_cmd_body_rads);
                const float ep = o1.euler312_err_rad.x;
                const float et = o1.euler312_err_rad.y;
                const float ey = o1.euler312_err_rad.z;
                const float vdot = ep * edot_err.x + sinf(et) * edot_err.y + sinf(ey) * edot_err.z;
                EXPECT_LT(vdot, 0.0f);
            }
        }
    }

    // 3. Closed-loop Lag-ODE (42 ms lag + rate sat + q/-q flip every step) for GPT-6.3 CE & 0->Rz(90)Ry(120)
    const struct Case {
        float p0, t0, y0;
        float pt, tt, yt;
    } cases[] = {
        {65.9445f, -164.0935f, -132.2941f, 0.0f, 15.1032f, -131.3929f},
        {0.0f, 0.0f, 0.0f, 0.0f, 120.0f, 90.0f},
        {0.0f, 90.0f, 179.0f, 0.0f, -90.0f, -179.0f},
        {85.0f, 90.0f, 40.0f, 0.0f, 90.0f, 0.0f},
    };
    const float dt = 0.0025f;
    const float tau = 0.042f;
    for (const auto &cs : cases) {
        Matrix3f R;
        R.from_euler312(radians(cs.p0), radians(cs.t0), radians(cs.y0));
        Quaternion q;
        q.from_rotation_matrix(R);
        Matrix3f Rt;
        Rt.from_euler312(radians(cs.pt), radians(cs.tt), radians(cs.yt));
        Quaternion qt;
        qt.from_rotation_matrix(Rt);
        OuterLoopState st_c {};
        st_c.reset(radians(double(cs.y0)), false);
        Vector3f omega_act;
        int flips = 0;
        bool prev_up = false;
        double max_dpsi_deg = 0.0;
        for (int k = 0; k < 4000; k++) {
            const double y_prev = st_c.yaw_target_unwrapped_rad;
            const Quaternion q_in = (k % 2 == 0) ? q : quat_neg(q);
            const OuterLoopOutput o = body_outer_step(
                q_in, radians(cs.pt), radians(cs.tt), 0.0f, 0.0f, 0.0f,
                dt, true, radians(double(cs.yt)), true, cfg, st_c);
            if (o.in_upset != prev_up) {
                flips++;
                prev_up = o.in_upset;
            }
            max_dpsi_deg = MAX(max_dpsi_deg, degrees(std::fabs(st_c.yaw_target_unwrapped_rad - y_prev)));
            omega_act += (o.omega_cmd_body_rads - omega_act) * (dt / tau);
            q.rotate_fast(omega_act * dt);
            q.normalize();
        }
        const float err_deg = degrees(quat_log_shortest(q.inverse() * qt).length());
        EXPECT_LT(err_deg, 0.25f);
        EXPECT_LE(flips, 2);
        EXPECT_LT(max_dpsi_deg, 0.35);
    }
}

TEST(M22Route2, T11_P1V31_RateLimitedPullbackAcrossPi)
{
    const OuterLoopConfig cfg = make_default_cfg();
    const float dt = 0.0025f;
    // Exact GPT-6.3 Round-3 P1-V3-1 counterexamples: target=0, current yaw in {-180, -179.9, +179.9, +90}
    const float test_yaws[] = {-180.0f, -179.9f, 179.9f, 90.0f};
    for (float yd : test_yaws) {
        Matrix3f R;
        R.from_euler312(0.0f, radians(90.0f), radians(yd));
        Quaternion q;
        q.from_rotation_matrix(R);

        // Rate mode entry
        OuterLoopState st_rate {};
        st_rate.reset(0.0, false);
        body_outer_step(q, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, dt, false, 0.0, true, cfg, st_rate);
        EXPECT_LT(degrees(std::fabs(st_rate.yaw_target_unwrapped_rad - 0.0)), 0.35);

        // Angle mode entry
        OuterLoopState st_ang {};
        st_ang.reset(0.0, false);
        body_outer_step(q, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, dt, true, 0.0, true, cfg, st_ang);
        EXPECT_LT(degrees(std::fabs(st_ang.yaw_target_unwrapped_rad - 0.0)), 0.35);
    }
}

// ==============================================================================
// T14 & T15 math: 5-Variable Throttle Contract & Per-Arm Torque Reconstruction
// ==============================================================================
TEST(M22Route2, T14_ClosedFiveVariableThrottleContract)
{
    // GPT-6.3 exact counterexample: alpha=60 deg (d_len=2), k_vert_in=0.6, comp=1.0, max=1.0
    ThrottleContract tc = throttle_contract_init(0.6f, 1.0f, 2.0f, 1.0f, 0.7f);
    EXPECT_TRUE(tc.lim_upper);
    EXPECT_NEAR(tc.k_tot_cmd, 1.0f, 1.0e-6f);
    throttle_contract_finish(tc, tc.k_tot_cmd, false, false);
    EXPECT_NEAR(tc.k_vert_ach, 0.5f, 1.0e-6f);
    EXPECT_NEAR(tc.throttle_out, 0.5f, 1.0e-6f);
    EXPECT_LT(tc.throttle_out, 0.6f);

    // 0 deg hover invariance
    ThrottleContract hov = throttle_contract_init(0.45f, 1.15f, 1.0f, 1.0f, 0.7f);
    EXPECT_FALSE(hov.lim_upper);
    EXPECT_NEAR(hov.throttle_out, 0.45f, 1.0e-6f);

    // Low-throttle e.lower lifting at 0/45/60 deg
    const float alphas[] = {0.0f, 45.0f, 60.0f};
    for (float ad : alphas) {
        const float d_len = 1.0f / cosf(radians(ad));
        ThrottleContract lo = throttle_contract_init(0.10f, 1.0f, d_len, 1.0f, 0.50f);
        EXPECT_FALSE(lo.lim_upper);
        EXPECT_GT(lo.k_tot_avg_max, lo.k_tot_cmd);
        throttle_contract_finish(lo, 0.5f * (lo.k_tot_cmd + lo.k_tot_avg_max), false, true);
        EXPECT_TRUE(lo.lim_lower);
        EXPECT_GT(lo.throttle_out, 0.10f);
        EXPECT_LE(lo.k_tot_alloc, lo.k_tot_max + 1.0e-6f);
    }
}

TEST(M22Route2, T15_PerArmTorqueReconstructionCOAXDWAndSingleMotorSat)
{
    const Vector3f r_R(0.031f, 0.36f, 0.003f);
    const Vector3f r_L(0.031f, -0.36f, 0.003f);
    const Vector3f r_r(-0.559f, 0.0f, -0.049f);
    const float rear_tr = 0.31f;
    const float km = 0.035f;

    const float dws[] = {-0.5f, 0.0f, 0.3f, 0.5f};
    for (float dw : dws) {
        // Unequal arm angles + single-motor 0/1 saturation + negative rear thrust
        const Vector3f eR = arm_dir_body(radians(-90.0f), radians(12.0f));
        const Vector3f eL = arm_dir_body(radians(-86.0f), radians(-12.0f));
        const float T_ru = 1.0f, T_rd = 0.40f, T_lu = 0.0f, T_ld = 0.60f, u6 = -0.25f;
        const Vector3f tau = reconstruct_body_torque(r_R, r_L, r_r, eR, eL, T_ru, T_rd, T_lu, T_ld, u6, rear_tr, km, dw);

        // Independent rotor-by-rotor physical sum
        const Vector3f e_r_b(0.0f, 0.0f, -1.0f);
        const Vector3f tau_gt =
            (r_R % (eR * ((1.0f - dw) * T_ru))) + (r_R % (eR * ((1.0f + dw) * T_rd))) +
            (r_L % (eL * ((1.0f - dw) * T_lu))) + (r_L % (eL * ((1.0f + dw) * T_ld))) +
            eR * (-km * T_ru + km * T_rd) +
            eL * (+km * T_lu - km * T_ld) +
            ((r_r % e_r_b) - e_r_b * km) * (rear_tr * u6);
        EXPECT_NEAR((tau - tau_gt).length(), 0.0f, 1.0e-6f);
    }
}

int hal;

AP_GTEST_MAIN()
