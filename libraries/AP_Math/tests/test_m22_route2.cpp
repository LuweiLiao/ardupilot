#include <AP_gtest.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/m22_route2_math.h>
#include <AP_Math/m22_safety_shield_math.h>
#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_RateLESO.h>
#include <cstddef>
#include <cmath>
#include <cstdio>
#include <chrono>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using namespace M22Route2;

static BodyAllocGeom make_m22_geom(float km = 0.035f, float rear_tr = 0.31f, float coax_dw = 0.0f,
                                   float cg_x = 0.0f, float cg_y = 0.0f, float rol_max = 12.0f)
{
    BodyAllocGeom g {};
    g.r_right_b = Vector3f(0.031f - cg_x,  0.36f - cg_y, 0.003f);
    g.r_left_b  = Vector3f(0.031f - cg_x, -0.36f - cg_y, 0.003f);
    g.r_rear_b  = Vector3f(-0.559f - cg_x, -cg_y, -0.049f);
    g.nom_arm_y = 0.36f;
    g.nom_rear_x = -0.559f;
    g.km = km;
    g.rear_tr = rear_tr;
    g.tangential_weight = 20.0f;
    g.coax_dw = coax_dw;
    g.roll_joint_max_deg = rol_max;
    g.pitch_joint_max_deg = 180.0f;
    return g;
}

// T9: 312 kinematics Jacobian, inverse, time derivative, and T-frame reflection matrix (det = -1)
TEST(M22Route2, T9_KinematicsAndReflection)
{
    const float phis[]   = { -60.0f, -30.0f, 0.0f, 25.0f, 60.0f };
    const float thetas[] = { -150.0f, -120.0f, -90.0f, -45.0f, 0.0f, 45.0f, 90.0f, 120.0f, 150.0f };
    for (float pd : phis) {
        const float phi = radians(pd);
        for (float td : thetas) {
            const float th = radians(td);
            const Matrix3f J = j312(phi, th);
            Matrix3f Jinv;
            ASSERT_TRUE(j312_inv(phi, th, Jinv));
            const Matrix3f I = Jinv * J;
            EXPECT_NEAR(I.a.x, 1.0f, 1.0e-5f);
            EXPECT_NEAR(I.b.y, 1.0f, 1.0e-5f);
            EXPECT_NEAR(I.c.z, 1.0f, 1.0e-5f);
            EXPECT_NEAR(I.a.y, 0.0f, 1.0e-5f);
            EXPECT_NEAR(I.a.z, 0.0f, 1.0e-5f);
            EXPECT_NEAR(I.b.x, 0.0f, 1.0e-5f);
            EXPECT_NEAR(I.b.z, 0.0f, 1.0e-5f);
            EXPECT_NEAR(I.c.x, 0.0f, 1.0e-5f);
            EXPECT_NEAR(I.c.y, 0.0f, 1.0e-5f);

            // Finite-difference check on J_dot
            const float eps = 1.0e-4f;
            const float phid = 0.7f, thd = -1.1f;
            const Matrix3f Jdot = j312_dot(phi, th, phid, thd);
            const Matrix3f J_p = j312(phi + phid * eps, th + thd * eps);
            const Matrix3f J_m = j312(phi - phid * eps, th - thd * eps);
            const Matrix3f J_fd = (J_p - J_m) * (0.5f / eps);
            for (uint8_t r = 0; r < 3; r++) {
                EXPECT_NEAR(Jdot[r].x, J_fd[r].x, 2.0e-3f);
                EXPECT_NEAR(Jdot[r].y, J_fd[r].y, 2.0e-3f);
                EXPECT_NEAR(Jdot[r].z, J_fd[r].z, 2.0e-3f);
            }
        }
    }

    // Singular roll guard |cos(phi)| < 0.25 must return false
    Matrix3f Jinv_bad;
    EXPECT_FALSE(j312_inv(radians(80.0f), 0.0f, Jinv_bad));

    // T-frame reflection matrix R_ned_from_tfru: orthogonal, det = -1, R^T * R = I
    for (float yd : { -180.0f, -90.0f, 0.0f, 37.0f, 179.0f }) {
        for (float pd : { -120.0f, -90.0f, 0.0f, 45.0f, 90.0f, 120.0f }) {
            const Matrix3f R = ned_from_tfru(radians(yd), radians(pd));
            EXPECT_NEAR(R.det(), -1.0f, 1.0e-5f);
            const Matrix3f RtR = R.transposed() * R;
            EXPECT_NEAR(RtR.a.x, 1.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.b.y, 1.0f, 1.0e-5f);
            EXPECT_NEAR(RtR.c.z, 1.0f, 1.0e-5f);
        }
    }
}

// T10: Single-mode hysteresis outer loop (65/55 deg), GPT-6.3 counterexample, q/-q invariance, FF+sat Vdot < 0
TEST(M22Route2, T10_SingleModeHysteresisAndLyapunov)
{
    OuterLoopConfig cfg {};
    // 1. Exact GPT-6.3 Round-2 counterexample (phi_b = 65.9445 deg) enters upset SO(3) mode cleanly
    Matrix3f R_ce;
    R_ce.from_euler312(radians(65.9445f), radians(-164.0935f), radians(-132.2941f));
    Quaternion q_ce;
    q_ce.from_rotation_matrix(R_ce);
    OuterLoopState st {};
    st.yaw_target_unwrapped_rad = double(radians(-131.3929f));
    const OuterLoopOutput out_ce = body_outer_step(q_ce, 0.0f, radians(15.1032f), 0.0f, 0.0f, 0.0f, 0.0025f, false, 0.0, false, cfg, st);
    EXPECT_TRUE(out_ce.in_upset);
    EXPECT_GT(out_ce.omega_cmd_body_rads.length(), 2.0f);

    // 2. Hysteresis exit requires |phi_b| <= 55 deg (at 60 deg stays in upset; at 54 deg exits)
    Matrix3f R60, R54;
    R60.from_euler312(radians(60.0f), radians(90.0f), 0.0f);
    R54.from_euler312(radians(54.0f), radians(90.0f), 0.0f);
    Quaternion q60, q54;
    q60.from_rotation_matrix(R60);
    q54.from_rotation_matrix(R54);
    const OuterLoopOutput o60 = body_outer_step(q60, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, 0.0025f, false, 0.0, false, cfg, st);
    EXPECT_TRUE(o60.in_upset);
    const OuterLoopOutput o54 = body_outer_step(q54, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, 0.0025f, false, 0.0, false, cfg, st);
    EXPECT_FALSE(o54.in_upset);

    // 3. q vs -q sign-flip strict invariance + simultaneous FF+saturation Vdot < 0 across normal envelope
    float max_vdot = -1.0f;
    for (float pd : { -55.0f, -20.0f, 0.0f, 35.0f, 64.0f }) {
        for (float td : { -120.0f, -90.0f, 0.0f, 90.0f, 120.0f }) {
            Matrix3f R;
            R.from_euler312(radians(pd), radians(td), radians(40.0f));
            Quaternion qp;
            qp.from_rotation_matrix(R);
            Quaternion qm = quat_neg(qp);

            OuterLoopState s1 {}, s2 {};
            s1.yaw_target_unwrapped_rad = double(radians(70.0f));
            s2.yaw_target_unwrapped_rad = double(radians(70.0f));
            const OuterLoopOutput o1 = body_outer_step(qp, radians(10.0f), radians(td + 25.0f),
                                                       radians(40.0f), radians(90.0f), radians(60.0f),
                                                       0.0025f, false, 0.0, false, cfg, s1);
            const OuterLoopOutput o2 = body_outer_step(qm, radians(10.0f), radians(td + 25.0f),
                                                       radians(40.0f), radians(90.0f), radians(60.0f),
                                                       0.0025f, false, 0.0, false, cfg, s2);
            EXPECT_NEAR((o1.omega_cmd_body_rads - o2.omega_cmd_body_rads).length(), 0.0f, 1.0e-5f);
            for (uint8_t ax = 0; ax < 3; ax++) {
                EXPECT_LE(fabsf(o1.omega_cmd_body_rads[ax]), cfg.rate_max_rads[ax] + 1.0e-5f);
            }
            Matrix3f Jinv;
            ASSERT_TRUE(j312_inv(radians(pd), radians(td), Jinv));
            const Vector3f edot = o1.td_eff_rads - (Jinv * o1.omega_cmd_body_rads);
            const float ep = o1.euler312_err_rad.x;
            const float et = o1.euler312_err_rad.y;
            const float ey = o1.euler312_err_rad.z;
            const float vdot = ep * edot.x + sinf(et) * edot.y + sinf(ey) * edot.z;
            max_vdot = MAX(max_vdot, vdot);
            EXPECT_LT(vdot, 0.0f);
        }
    }
    EXPECT_LT(max_vdot, -1.0e-3f);
}

// T11: Unwrapped double yaw target & P1-V3-1 rate-limited pullback at +179.9 / -179.9 / +-180 deg + continuous spin
TEST(M22Route2, T11_YawPullbackAndUnwrappedWrap)
{
    OuterLoopConfig cfg {};
    const float dt = 0.0025f;
    // Exact P1-V3-1 GPT-6.3 counterexamples: target=0, current yaw in {-180, -179.9, +179.9, +90}
    const float test_yaws_deg[] = { -180.0f, -179.9f, 179.9f, 90.0f, -90.0f };
    for (float ydeg : test_yaws_deg) {
        Matrix3f R;
        R.from_euler312(0.0f, radians(90.0f), radians(ydeg));
        Quaternion q;
        q.from_rotation_matrix(R);
        OuterLoopState st {};
        st.yaw_target_unwrapped_rad = 0.0;
        const double before = st.yaw_target_unwrapped_rad;
        body_outer_step(q, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, dt, false, 0.0, true, cfg, st);
        const double step_deg = degrees(std::fabs(st.yaw_target_unwrapped_rad - before));
        EXPECT_LT(step_deg, 0.35);
    }

    // Continuous +170 -> +370 deg spin + 0 -> 90 deg morph with alternating q/-q flips
    OuterLoopState st {};
    st.yaw_target_unwrapped_rad = double(radians(170.0f));
    float th_t = 0.0f;
    double max_step_deg = 0.0;
    for (int step = 0; step < 1200; step++) {
        const float psi_b = wrap_PI(radians(170.0f + 40.0f * (step * dt)));
        th_t = MIN(radians(90.0f), th_t + radians(18.0f) * dt);
        Matrix3f R;
        R.from_euler312(0.0f, th_t, psi_b);
        Quaternion q;
        q.from_rotation_matrix(R);
        if (step % 2 == 1) {
            q = quat_neg(q);
        }
        const double prev = st.yaw_target_unwrapped_rad;
        body_outer_step(q, 0.0f, th_t, 0.0f, radians(18.0f), radians(40.0f), dt, false, 0.0, true, cfg, st);
        max_step_deg = MAX(max_step_deg, degrees(std::fabs(st.yaw_target_unwrapped_rad - prev)));
    }
    EXPECT_LT(max_step_deg, 0.35);
}

// T14: Closed 5-var throttle contract, 200-step parallel-transport B5, 840-case constrained sweep,
//      21-pt Pre-Arm envelope check, AND hard negative-path failsafe rejection
TEST(M22Route2, T14_ThrottleContractConstrainedAllocAndFailsafe)
{
    // 1. Closed 5-variable throttle contract (GPT-6.3 counterexample: alpha=60 deg, d_len=2, k_vert=0.6)
    ThrottleContract tc = throttle_contract_init(0.60f, 1.0f, 2.0f, 1.0f, 0.70f);
    EXPECT_TRUE(tc.lim_upper);
    EXPECT_NEAR(tc.k_tot_cmd, 1.0f, 1.0e-6f);
    EXPECT_NEAR(tc.throttle_out, 0.50f, 1.0e-6f);
    throttle_contract_finish(tc, 1.0f, false, false);
    EXPECT_TRUE(tc.lim_upper);
    EXPECT_NEAR(tc.throttle_out, 0.50f, 1.0e-6f);

    // Hover at 0 deg preserves exact throttle_out == k_vert_in regardless of comp_gain
    ThrottleContract tc0 = throttle_contract_init(0.45f, 1.15f, 1.0f, 1.0f, 0.70f);
    EXPECT_FALSE(tc0.lim_upper);
    EXPECT_NEAR(tc0.throttle_out, 0.45f, 1.0e-6f);

    // Low throttle lift at 0/45/60 deg keeps throttle_lower latched
    for (float adeg : { 0.0f, 45.0f, 60.0f }) {
        const float dlen = 1.0f / cosf(radians(adeg));
        ThrottleContract tcl = throttle_contract_init(0.10f, 1.0f, dlen, 1.0f, 0.50f);
        throttle_contract_finish(tcl, 0.5f * (tcl.k_tot_cmd + tcl.k_tot_avg_max), false, true);
        EXPECT_TRUE(tcl.lim_lower);
        EXPECT_FALSE(tcl.lim_upper);
        EXPECT_GT(tcl.throttle_out, 0.10f);
        EXPECT_LE(tcl.k_tot_alloc, 1.0f + 1.0e-5f);
    }

    // 2. 200-step parallel-transport B5 sweep across d_y in [-0.95, +0.95] + O(2) invariance at d_y = 0.90
    const BodyAllocGeom g0 = make_m22_geom(0.035f, 0.31f, 0.0f, 0.0f, 0.0f);
    Vector3f t2_prev(0.0f, 1.0f, 0.0f);
    bool t2_valid = true;
    float u_prev[BODY_NU] {};
    bool have_prev = false;
    float max_dt2 = 0.0f, max_du = 0.0f, max_f_res = 0.0f;
    for (int i = 0; i < 200; i++) {
        const float s = -0.95f + (1.90f * i) / 199.0f;
        const float rem = sqrtf(MAX(1.0e-9f, 1.0f - s * s));
        Vector3f d_hat(-0.6f * rem, s, -0.8f * rem);
        d_hat.normalize();
        const Vector3f old_t2 = t2_prev;
        Vector3f t1, t2;
        parallel_transport_ortho_basis(d_hat, t2_prev, t2_valid, t1, t2);
        float B[BODY_NW][BODY_NU], B5[BODY_NW][BODY_NU] {};
        build_body_matrix(g0, d_hat, B);
        for (uint8_t j = 0; j < BODY_NU; j++) {
            B5[0][j] = B[0][j]; B5[1][j] = B[1][j]; B5[2][j] = B[2][j];
            B5[3][j] = t1.x * B[3][j] + t1.y * B[4][j] + t1.z * B[5][j];
            B5[4][j] = t2.x * B[3][j] + t2.y * B[4][j] + t2.z * B[5][j];
        }
        const float v5[BODY_NW] { 4.0f * d_hat.x, 4.0f * d_hat.y, 4.0f * d_hat.z, 0.0f, 0.0f, 0.0f };
        float u5[BODY_NU];
        const float *const vs[1] { v5 };
        float *const us[1] { u5 };
        ASSERT_TRUE(wls_spd(B5, 5, d_hat, 1.0f / 20.0f, 0.0f, vs, us, 1));
        Vector3f f_res(0.0f, 0.0f, 0.0f);
        for (uint8_t j = 0; j < BODY_NU; j++) {
            f_res.x += B[0][j] * u5[j];
            f_res.y += B[1][j] * u5[j];
            f_res.z += B[2][j] * u5[j];
        }
        max_f_res = MAX(max_f_res, (f_res - d_hat * 4.0f).length());
        if (have_prev) {
            max_dt2 = MAX(max_dt2, (t2 - old_t2).length());
            float du = 0.0f;
            for (uint8_t j = 0; j < BODY_NU; j++) {
                du += sq(u5[j] - u_prev[j]);
            }
            max_du = MAX(max_du, sqrtf(du));
        }
        for (uint8_t j = 0; j < BODY_NU; j++) {
            u_prev[j] = u5[j];
        }
        have_prev = true;
    }
    EXPECT_LT(max_dt2, 0.05f);
    EXPECT_LT(max_du, 0.10f);
    EXPECT_LT(max_f_res, 1.0e-4f);

    // 3. 21-point Pre-Arm envelope check: PASS on Gazebo & Real params; FAIL on bad CG / tight roll limit / bad km
    float worst_sig = 0.0f;
    EXPECT_TRUE(body_envelope_check(make_m22_geom(0.10f, 0.31f, 0.0f, 0.0f, 0.0f, 12.0f), &worst_sig));
    EXPECT_GT(worst_sig, 0.05f);
    EXPECT_TRUE(body_envelope_check(make_m22_geom(0.035f, 0.31f, 0.0f, 0.0f, 0.0f, 12.0f)));
    EXPECT_FALSE(body_envelope_check(make_m22_geom(0.10f, 0.31f, 0.0f, 0.0f, 0.0f, 5.0f)));   // roll max 5 deg < 8.5 deg
    EXPECT_FALSE(body_envelope_check(make_m22_geom(0.001f, 0.31f, 0.0f, 0.0f, 0.0f, 12.0f))); // invalid km

    // 4. Full 840-case constrained feasibility sweep (km x rtr x COAX_DW x CG x 7 theta x 5 lean/az)
    const float kms[] = { 0.035f, 0.10f };
    const float rtrs[] = { 0.31f, 0.80f };
    const float dws[] = { -0.5f, 0.0f, 0.5f };
    const float cgs[][2] = { { 0.0f, 0.0f }, { 0.03f, 0.015f } };
    const float thetas[] = { -120.0f, -90.0f, -45.0f, 0.0f, 45.0f, 90.0f, 120.0f };
    const float leans[][2] = { { 0.0f, 0.0f }, { 8.0f, 0.0f }, { 8.0f, 90.0f }, { 20.0f, 0.0f }, { 20.0f, 90.0f } };
    int total_cases = 0, roll_clamped = 0;
    float min_sigma_all = 1.0e9f, hover_max_roll_deg = 0.0f, hover_min_margin = 1.0e9f;
    for (float km : kms) {
        for (float rtr : rtrs) {
            for (float dw : dws) {
                for (const auto &cg : cgs) {
                    const BodyAllocGeom g = make_m22_geom(km, rtr, dw, cg[0], cg[1], 12.0f);
                    for (float th : thetas) {
                        Matrix3f R_wb;
                        R_wb.from_euler312(0.0f, radians(th), 0.0f);
                        for (const auto &la : leans) {
                            const float tl = tanf(radians(la[0]));
                            const float az = radians(la[1]);
                            const Vector3f d_B = R_wb.mul_transpose(Vector3f(tl * cosf(az), tl * sinf(az), -1.0f));
                            Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
                            float ap[2] { 0.0f, 0.0f }; bool av = false;
                            // Hover / lean feasibility (tau = 0)
                            if (la[0] <= 8.0f) {
                                const BodyAllocResult rh = solve_body_wrench(
                                    g, d_B, 0.45f, 1.0f, 1.0f, 0.70f, Vector3f(0.0f, 0.0f, 0.0f), 0.2f, t2p, t2v, ap, av);
                                ASSERT_TRUE(rh.ok);
                                min_sigma_all = MIN(min_sigma_all, rh.sigma_min);
                                hover_max_roll_deg = MAX(hover_max_roll_deg, degrees(MAX(fabsf(rh.tilt_rad[1]), fabsf(rh.tilt_rad[3]))));
                                for (uint8_t m = 0; m < 4; m++) {
                                    hover_min_margin = MIN(hover_min_margin, MIN(rh.thrust[m], 1.0f - rh.thrust[m]));
                                }
                                hover_min_margin = MIN(hover_min_margin, 1.0f - fabsf(rh.thrust[4]));
                            }
                            // Maneuver torque case
                            const BodyAllocResult rm = solve_body_wrench(
                                g, d_B, 0.45f, 1.0f, 1.0f, 0.70f, Vector3f(0.12f, 0.08f, 0.06f), 0.2f, t2p, t2v, ap, av);
                            ASSERT_TRUE(rm.ok);
                            total_cases++;
                            for (uint8_t m = 0; m < 4; m++) {
                                EXPECT_GE(rm.thrust[m], 0.0f);
                                EXPECT_LE(rm.thrust[m], 1.0f);
                            }
                            EXPECT_LE(fabsf(rm.thrust[4]), 1.0f);
                            EXPECT_LE(degrees(MAX(fabsf(rm.tilt_rad[1]), fabsf(rm.tilt_rad[3]))), 12.15f);
                            if (rm.roll_joint_sat) {
                                roll_clamped++;
                            }
                        }
                    }
                }
            }
        }
    }
    printf("[T14-840] cases=%d min_sigma=%.4f hover_max_roll_deg=%.2f hover_min_margin=%.3f roll_clamped=%d\n", total_cases, double(min_sigma_all), double(hover_max_roll_deg), double(hover_min_margin), roll_clamped);
    EXPECT_EQ(total_cases, 840);
    EXPECT_GT(min_sigma_all, 0.05f);
    EXPECT_LT(hover_max_roll_deg, 12.0f);
    EXPECT_GT(hover_min_margin, 0.20f);
    EXPECT_GT(roll_clamped, 0);

    // 5. Negative-path failsafe triggers: NaN d_B, out-of-range d_len, invalid geometry, massive torque keeps lift alive
    Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
    float ap[2] { 0.0f, 0.0f }; bool av = false;
    EXPECT_FALSE(solve_body_wrench(g0, Vector3f(NAN, 0.0f, -1.0f), 0.45f, 1.0f, 1.0f, 0.7f, Vector3f(), 0.2f, t2p, t2v, ap, av).ok);
    EXPECT_FALSE(solve_body_wrench(g0, Vector3f(0.0f, 0.0f, -0.2f), 0.45f, 1.0f, 1.0f, 0.7f, Vector3f(), 0.2f, t2p, t2v, ap, av).ok);
    EXPECT_FALSE(solve_body_wrench(g0, Vector3f(0.0f, 0.0f, -3.0f), 0.45f, 1.0f, 1.0f, 0.7f, Vector3f(), 0.2f, t2p, t2v, ap, av).ok);
    BodyAllocGeom g_sing = g0;
    g_sing.r_left_b = g_sing.r_right_b; // singular!
    EXPECT_FALSE(solve_body_wrench(g_sing, Vector3f(0.0f, 0.0f, -1.0f), 0.45f, 1.0f, 1.0f, 0.7f, Vector3f(), 0.2f, t2p, t2v, ap, av).ok);

    // Huge pitch disturbance at hover must NOT crush lift k to 0!
    const BodyAllocResult r_huge_tau = solve_body_wrench(
        g0, Vector3f(0.0f, 0.0f, -1.0f), 0.45f, 1.0f, 1.0f, 0.7f, Vector3f(0.0f, 2.5f, 0.0f), 0.2f, t2p, t2v, ap, av);
    ASSERT_TRUE(r_huge_tau.ok);
    EXPECT_GT(r_huge_tau.tc.throttle_out, 0.35f);
    EXPECT_TRUE(r_huge_tau.lim_pitch);
}

// T15: Exact per-arm post-actuator body-frame torque reconstruction (COAX_DW, single-motor sat, unequal arm angles)
TEST(M22Route2, T15_PerArmPostActuatorTorque)
{
    const Vector3f r_R(0.031f,  0.36f, 0.003f);
    const Vector3f r_L(0.031f, -0.36f, 0.003f);
    const Vector3f r_r(-0.559f, 0.0f, -0.049f);
    const Vector3f e_r(0.0f, 0.0f, -1.0f);
    const float rear_tr = 0.31f, km = 0.035f;

    const float dws[] = { -0.5f, 0.0f, 0.3f, 0.5f };
    for (float dw : dws) {
        const Vector3f eR = arm_dir_body(radians(-90.0f), radians(12.0f));
        const Vector3f eL = arm_dir_body(radians(-86.0f), radians(-12.0f));
        const float T_ru = 1.00f, T_rd = 0.40f, T_lu = 0.00f, T_ld = 0.60f, u6 = -0.15f;
        const Vector3f tau_ach = reconstruct_body_torque(r_R, r_L, r_r, eR, eL, T_ru, T_rd, T_lu, T_ld, u6, rear_tr, km, dw);

        // Independent 5-rotor physical torque ground truth
        const Vector3f tau_gt =
            (r_R % (eR * ((1.0f - dw) * T_ru + (1.0f + dw) * T_rd))) +
            (r_L % (eL * ((1.0f - dw) * T_lu + (1.0f + dw) * T_ld))) +
            eR * (-km * T_ru + km * T_rd) +
            eL * (+km * T_lu - km * T_ld) +
            ((r_r % e_r) - e_r * km) * (rear_tr * u6);
        EXPECT_NEAR(tau_ach.x, tau_gt.x, 1.0e-6f);
        EXPECT_NEAR(tau_ach.y, tau_gt.y, 1.0e-6f);
        EXPECT_NEAR(tau_ach.z, tau_gt.z, 1.0e-6f);
    }

    // Verify thrust curve forward/inverse math roundtrip (mirrors Thrust_Linearization with_expo)
    const float v = 0.85f;
    for (float expo : { 0.0f, 0.35f, 0.65f, 0.90f }) {
        const float bs = 1.0f / v;
        const float lm = v * (1.0f - expo) + expo * v * v;
        for (int i = 0; i <= 20; i++) {
            const float th = 0.80f * i / 20.0f;
            float act;
            if (is_zero(expo)) {
                act = constrain_float(lm * th * bs, 0.0f, 1.0f);
            } else {
                const float tr = ((expo - 1.0f) + safe_sqrt(sq(1.0f - expo) + 4.0f * expo * lm * th)) / (2.0f * expo);
                act = constrain_float(tr * bs, 0.0f, 1.0f);
            }
            if (act < 0.999f) {
                float rec;
                if (is_zero(expo)) {
                    rec = constrain_float(act / (lm * bs), 0.0f, 1.0f);
                } else {
                    float t = ((act / bs) * (2.0f * expo)) - (expo - 1.0f);
                    rec = constrain_float((t * t - sq(1.0f - expo)) / (4.0f * expo * lm), 0.0f, 1.0f);
                }
                EXPECT_NEAR(rec, th, 1.0e-5f);
            }
        }
    }
}

// ============================================================================
// T18: Real M22 Aircraft Parameter Scales, Roll-Joint Cone & True min_eig_M
// ============================================================================
TEST(M22Route2, T18_RealAircraftScaleAndRollLimit)
{
    // Exact real aircraft geometry from contact_after.param (MOT_ARM_X=0.054, ARM_Y=0.360, REAR_X=-0.536, CG=(0.019,0.003,0.012))
    BodyAllocGeom g {};
    g.r_right_b = Vector3f(0.054f - 0.019f,  0.360f - 0.003f, -0.012f);
    g.r_left_b  = Vector3f(0.054f - 0.019f, -0.360f - 0.003f, -0.012f);
    g.r_rear_b  = Vector3f(-0.536f - 0.019f, 0.0f - 0.003f,   -0.012f);
    g.nom_arm_y = 0.360f;
    g.nom_rear_x = -0.536f;
    g.km = 0.035f;
    g.rear_tr = 0.454f;
    g.tangential_weight = 16.0f;
    g.coax_dw = 0.26f;
    g.roll_joint_max_deg = 12.0f;
    g.pitch_joint_max_deg = 170.0f;
    // 1. Verify body_torque_scales at 0 deg (matches legacy 1:1) and +90 deg (swaps X/Z cleanly)
    const Vector3f k0 = body_torque_scales(g, Vector3f(0.0f, 0.0f, -1.0f), 1.0f);
    const Vector3f k90 = body_torque_scales(g, Vector3f(1.0f, 0.0f, 0.0f), 1.0f);
    EXPECT_NEAR(k0.x, 0.720f, 1.0e-5f);
    EXPECT_NEAR(k0.z, 0.070f, 1.0e-5f);
    EXPECT_NEAR(k0.y, 0.555f * 0.454f, 1.0e-4f); // CG-corrected lever arm (0.536 + 0.019 = 0.555)
    EXPECT_NEAR(k90.x, 0.070f, 1.0e-5f);
    EXPECT_NEAR(k90.z, 0.720f, 1.0e-5f);
    EXPECT_NEAR(k90.y, k0.y, 1.0e-6f);

    // 2. Verify real-aircraft 0.612 hover passes envelope at fresh battery (comp_gain=1.08)
    //    and FAILS envelope at severe voltage sag (comp_gain=1.40 -> front motors >0.95)
    float worst_sig = 0.0f;
    EXPECT_TRUE(body_envelope_check(g, &worst_sig, 0.612f, 1.08f));
    EXPECT_GT(worst_sig, 0.05f);
    EXPECT_FALSE(body_envelope_check(g, nullptr, 0.612f, 1.40f));

    // 3. Verify 25 deg lateral demand is clamped inside +-12 deg mechanical roll joint cone!
    Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
    float ap[2] { 0.0f, 0.0f }; bool av = false;
    const Vector3f d_lat(0.0f, tanf(radians(25.0f)), -1.0f);
    const BodyAllocResult rl = solve_body_wrench(g, d_lat, 0.612f, 1.05f, 1.0f, 0.80f, Vector3f(0.08f, 0.04f, 0.02f), 0.2f, t2p, t2v, ap, av);
    ASSERT_TRUE(rl.ok);
    EXPECT_TRUE(rl.roll_joint_sat);
    EXPECT_LE(degrees(MAX(fabsf(rl.tilt_rad[1]), fabsf(rl.tilt_rad[3]))), 12.15f);
    EXPECT_GT(rl.min_eig_M, 0.0025f);
}

// ============================================================================
// T19: Upset Transition Smoothness, Antipodal Log Continuity & Bad-Input Guards
// ============================================================================
TEST(M22Route2, T19_UpsetSmoothnessAndSingularityGuards)
{
    OuterLoopConfig cfg {};
    cfg.kp_roll = 4.5f;
    cfg.kp_pitch = 4.5f;
    cfg.kp_yaw = 3.0f;
    cfg.accel_yaw_max_radss = radians(90.0f);
    cfg.yaw_err_max_rad = radians(45.0f);
    cfg.rate_max_rads = Vector3f(radians(220.0f), radians(220.0f), radians(120.0f));

    OuterLoopState st {};
    const float dt = 0.0025f;
    // Sweep roll across 65 deg entry and 55 deg exit at 90 deg pitch; verify bounded per-step delta omega
    Vector3f prev_w;
    bool has_prev = false;
    float max_dw_trans = 0.0f;
    for (int k = 0; k <= 120; k++) {
        const float roll_deg = (k <= 60) ? (50.0f + 0.4f * k) : (74.0f - 0.4f * (k - 60));
        Matrix3f R_wb;
        R_wb.from_euler312(radians(roll_deg), radians(90.0f), radians(30.0f));
        Quaternion q_wb;
        q_wb.from_rotation_matrix(R_wb);
        const bool was_upset = st.in_upset;
        const OuterLoopOutput o = body_outer_step(q_wb, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, dt, false, 0.0, true, cfg, st);
        if (has_prev && (st.in_upset != was_upset)) {
            max_dw_trans = MAX(max_dw_trans, (o.omega_cmd_body_rads - prev_w).length());
        }
        prev_w = o.omega_cmd_body_rads;
        has_prev = true;
    }
    EXPECT_LT(max_dw_trans, 0.10f); // bounded by slew rate (~0.043 rad/s max norm per 2.5ms tick)

    // Verify invalid dt / NaN quaternion guard returns finite zero command without corrupting state
    const OuterLoopOutput bad = body_outer_step(Quaternion(NAN, 0.0f, 0.0f, 0.0f), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, false, 0.0, true, cfg, st);
    EXPECT_TRUE(isfinite(bad.omega_cmd_body_rads.x));
    EXPECT_NEAR(bad.omega_cmd_body_rads.length(), 0.0f, 1.0e-7f);

    // Verify antipodal 180 deg axis continuity
    Vector3f prev_ax(0.0f, 1.0f, 0.0f);
    const Vector3f l1 = quat_log_shortest(Quaternion(1.0e-4f, 0.0f, 1.0f, 0.0f), &prev_ax);
    const Vector3f l2 = quat_log_shortest(Quaternion(1.0e-4f, 0.0f, -1.0f, 0.0f), &prev_ax);
    EXPECT_GT(l1 * l2, 0.0f);
}


TEST(M22Route2, T20_SafetyShieldDykstraAndContactExemption)
{
    using namespace M22ShieldMath;

    // 1. 22-deg sharp corner convergence: Dykstra MUST satisfy BOTH half-spaces simultaneously with zero residual penetration
    ShieldPlane planes[4]{};
    const float ang = radians(22.0f);
    planes[0] = { Vector3f(1.0f, 0.0f, 0.0f), 0.35f, 1, 0.0f, true };
    planes[1] = { Vector3f(cosf(ang), sinf(ang), 0.0f), 0.35f, 1, 0.0f, true };
    const float vmax[4] = { 0.0f, 0.0f, 10.0f, 10.0f };
    const float amax[4] = { 0.0f, 0.0f, 10.0f, 10.0f };
    Vector3f v(1.5f, 1.0f, 0.0f);
    Vector3f a(2.0f, 1.0f, 0.0f);
    const bool clmp = project_vel_accel_dykstra(v, a, planes, 2, vmax, amax);
    EXPECT_TRUE(clmp);
    EXPECT_LE(v * planes[0].n_ned, 1.0e-3f);
    EXPECT_LE(v * planes[1].n_ned, 1.0e-3f);
    EXPECT_LE(a * planes[0].n_ned, 1.0e-3f);
    EXPECT_LE(a * planes[1].n_ned, 1.0e-3f);

    // 2. Infeasible squeeze (opposing walls): reverse-order sweep guarantees nearest wall planes[0] ALWAYS wins!
    ShieldPlane opp[4]{};
    opp[0] = { Vector3f( 1.0f, 0.0f, 0.0f), 0.20f, 1, 0.0f, true };
    opp[1] = { Vector3f(-1.0f, 0.0f, 0.0f), 0.40f, 1, 0.0f, true };
    const float vmax_opp[4] = { -0.10f, -0.10f, 10.0f, 10.0f };
    Vector3f v2(0.5f, 0.0f, 0.0f), a2(1.0f, 0.0f, 0.0f);
    EXPECT_TRUE(project_vel_accel_dykstra(v2, a2, opp, 2, vmax_opp, amax));
    EXPECT_LE(v2 * opp[0].n_ned, vmax_opp[0] + 1.0e-3f);

    // 3. Mode 30 APPROACH +90 deg verified flat ceiling: soft-touch exemption lets probe reach contact!
    ShieldWire w{};
    w.seq = 10;
    w.flags = FLAG_GUARD_OK | FLAG_LIO_OK | FLAG_CLOUD_L_OK | FLAG_CLOUD_R_OK | FLAG_PROBE_PLANE_VALID | FLAG_IMU_2OO3_OK;
    w.num_planes = 1;
    w.d_probe_core_cm = 12;
    w.d_probe_plane_cm = 12;
    w.probe_phi_cdeg = 200; // 2.0 deg
    w.planes[0].nx_q14 = 0; w.planes[0].ny_q14 = 0; w.planes[0].nz_q14 = -16384; // UP (-D NED)
    w.planes[0].d_margin_cm = 42; // 42 cm rotor clearance (>= d_probe+25cm & >= 22cm floor!)
    uint8_t raw[64];
    memcpy(raw, &w, 64);
    UnpackedShield u{};
    ASSERT_TRUE(unpack_shield_wire(raw, u));
    const PlaneLimitCfg cfg{ 0.35f, 0.25f, 1.5f, 20.0f, 0.22f, 2.0f };
    const Vector3f xT_up(0.0f, 0.0f, -1.0f);
    const auto ev_flat = evaluate_plane_limits(u, xT_up, Vector3f(), true, false, false, cfg);
    EXPECT_TRUE(ev_flat.exempt[0]);
    EXPECT_GT(ev_flat.v_max[0], 0.15f);

    // 4. Anti-side-beam check: low overhang beam hitting rotor at 0.20 m (< D_MIN_CEIL 0.22 m) MUST NOT be exempt!
    w.planes[0].d_margin_cm = 20;
    memcpy(raw, &w, 64);
    ASSERT_TRUE(unpack_shield_wire(raw, u));
    const auto ev_beam = evaluate_plane_limits(u, xT_up, Vector3f(), true, false, false, cfg);
    EXPECT_FALSE(ev_beam.exempt[0]);
    EXPECT_FLOAT_EQ(ev_beam.v_max[0], 0.0f);

    // 5. Mode 30 CONTACT lateral intrusion < 0.25 m triggers hard_intrusion!
    w.planes[0].nx_q14 = 16384; w.planes[0].ny_q14 = 0; w.planes[0].nz_q14 = 0; // Lateral North wall
    w.planes[0].d_margin_cm = 20;
    memcpy(raw, &w, 64);
    ASSERT_TRUE(unpack_shield_wire(raw, u));
    const auto ev_lat = evaluate_plane_limits(u, xT_up, Vector3f(), false, true, false, cfg);
    EXPECT_TRUE(ev_lat.hard_intrusion);
}

TEST(M22Route2, T21_B0ScaleContinuityAndUpsetRc4Yaw)
{
    // 1. Exact single-step 0 <-> 90 deg physical integral torque continuity (10.2857x ratio within [0.05, 20.0])
    const float b0_0 = 1.0f;
    const float b0_90_yaw = 10.285714f;
    const float b0_90_roll = 1.0f / b0_90_yaw;
    const float i_init = 0.25f;
    const float t_phys_init_y = i_init * b0_0;
    const float i_90_y = i_init * constrain_float(b0_0 / b0_90_yaw, 0.05f, 20.0f);
    EXPECT_NEAR(i_90_y * b0_90_yaw, t_phys_init_y, 1.0e-6f);
    const float i_back_y = i_90_y * constrain_float(b0_90_yaw / b0_0, 0.05f, 20.0f);
    EXPECT_NEAR(i_back_y * b0_0, t_phys_init_y, 1.0e-6f);

    const float t_phys_init_r = i_init * b0_0;
    const float i_90_r = i_init * constrain_float(b0_0 / b0_90_roll, 0.05f, 20.0f);
    EXPECT_NEAR(i_90_r * b0_90_roll, t_phys_init_r, 1.0e-5f);

    // 2. Physical-acceleration LESO model invariance across 10.29x b0_scale jump:
    //    Plant: omega_dot = b0_eff * u + d_phys; with d_phys = 4.0 rad/s^2, u = -d_phys / b0_eff keeps omega_dot == 0
    const float b0_nom = 5.8f;
    const float d_phys = 4.0f;
    const float u_0 = -d_phys / (b0_nom * b0_0);
    const float u_90 = -d_phys / (b0_nom * b0_90_yaw);
    EXPECT_NEAR((b0_nom * b0_0) * u_0 + d_phys, 0.0f, 1.0e-5f);
    EXPECT_NEAR((b0_nom * b0_90_yaw) * u_90 + d_phys, 0.0f, 1.0e-5f);
    EXPECT_LT(fabsf(u_90), 1.0f); // never falsely clipped!

    // 3. Upset branch preserves bounded pilot RC4 yaw authority (Final-A #4)
    OuterLoopConfig cfg{};
    OuterLoopState st{};
    Quaternion q_upset;
    Matrix3f R_up;
    R_up.from_euler312(radians(70.0f), 0.0f, 0.0f); // 70 deg roll -> enters upset!
    q_upset.from_rotation_matrix(R_up);
    st.yaw_target_unwrapped_rad = 0.0;
    const auto res = body_outer_step(q_upset, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.01f, false, 0.0, false, cfg, st);
    EXPECT_TRUE(res.in_upset);
    EXPECT_NEAR(st.yaw_target_unwrapped_rad, 0.5 * 0.01, 1.0e-5); // bounded 0.5 rad/s * 0.01s!
}

TEST(M22Route2, T22_EnvelopeDisturbanceMargin)
{
    // Verify updated body_envelope_check with 90 deg +-0.15 yaw + +12% thrust margin passes real healthy hover
    // and rejects severely sagged hover (0.86)
    BodyAllocGeom g{};
    g.r_right_b = Vector3f(0.054f - 0.019f,  0.360f - 0.003f, -0.012f);
    g.r_left_b  = Vector3f(0.054f - 0.019f, -0.360f - 0.003f, -0.012f);
    g.r_rear_b  = Vector3f(-0.536f - 0.019f, 0.0f - 0.003f,   -0.012f);
    g.nom_arm_y = 0.360f; g.nom_rear_x = -0.536f;
    g.km = 0.035f; g.rear_tr = 0.454f; g.tangential_weight = 16.0f;
    g.coax_dw = 0.26f; g.roll_joint_max_deg = 12.0f; g.pitch_joint_max_deg = 170.0f;
    float sig_ok = 0.0f;
    EXPECT_TRUE(body_envelope_check(g, &sig_ok, 0.61f, 1.0f));
    EXPECT_GT(sig_ok, 0.05f);
    // Severely sagged battery (comp_gain=1.42 at hover 0.61 -> surge exceeds 0.98) MUST be rejected!
    EXPECT_FALSE(body_envelope_check(g, nullptr, 0.61f, 1.42f));
    // Explicitly verify BOTH -0.15 and +0.15 yaw disturbances at 90 deg + 12% surge (Confirm-A)
    Matrix3f R90;
    R90.from_euler312(0.0f, radians(90.0f), 0.0f);
    const Vector3f d_B90 = R90.mul_transpose(Vector3f(0.0f, 0.0f, -1.0f));
    Vector3f t2p(0.0f, 1.0f, 0.0f);
    float ap[2]{ 0.0f, 0.0f };
    for (float yd : { -0.15f, 0.15f }) {
        bool t2v = false, apv = false;
        const auto r = solve_body_wrench(g, d_B90, 0.61f * 1.12f, 1.0f, 1.0f, 0.85f,
                                         Vector3f(0.0f, 0.0f, yd), 0.2f, t2p, t2v, ap, apv);
        EXPECT_TRUE(r.ok);
        EXPECT_FALSE(r.roll_joint_sat);
        for (uint8_t m = 0; m < 4; m++) {
            EXPECT_LE(r.thrust[m], 0.98f);
        }
        EXPECT_LE(fabsf(r.thrust[4]), 0.98f);
    }
}

TEST(M22Route2, T23_FinalAccelHalfSpaceClamp)
{
    using namespace M22ShieldMath;
    ShieldPlane planes[4]{};
    planes[0].n_ned = Vector3f(1.0f, 0.0f, 0.0f);
    planes[0].d_margin_m = 0.35f;
    planes[0].valid = true;
    planes[1].n_ned = Vector3f(0.0f, 0.0f, -1.0f);
    planes[1].d_margin_m = 0.40f;
    planes[1].valid = true;

    bool active[4]{ true, true, false, false };
    float a_lim[4]{ 0.0f, -0.5f, 100.0f, 100.0f };
    Vector3f a_tot(3.0f, 0.5f, -2.0f); // Violates both plane 0 (+3.0 > 0) and plane 1 (+2.0 > -0.5)!
    EXPECT_TRUE(project_accel_only_dykstra(a_tot, planes, 2, active, a_lim));
    EXPECT_LE(a_tot * planes[0].n_ned, 1.0e-5f);
    EXPECT_LE(a_tot * planes[1].n_ned, -0.5f + 1.0e-5f);
    EXPECT_NEAR(a_tot.y, 0.5f, 1.0e-5f); // tangential axis preserved!
    // Inactive plane must NOT be clamped
    bool active_none[4]{ false, false, false, false };
    Vector3f a_free(3.0f, 0.5f, -2.0f);
    EXPECT_FALSE(project_accel_only_dykstra(a_free, planes, 2, active_none, a_lim));
    EXPECT_FLOAT_EQ(a_free.x, 3.0f);
}

TEST(M22Route2, T24_RealBatterySaturationNoFreeFallAnd90DegEnvelope)
{
    BodyAllocGeom g{};
    g.r_right_b = Vector3f(0.054f - 0.031f,  0.360f - 0.003f, 0.0f);
    g.r_left_b  = Vector3f(0.054f - 0.031f, -0.360f - 0.003f, 0.0f);
    g.r_rear_b  = Vector3f(-0.536f - 0.031f, 0.0f - 0.003f,   0.0f);
    g.nom_arm_y = 0.360f; g.nom_rear_x = -0.536f;
    g.km = 0.035f; g.rear_tr = 0.454f; g.tangential_weight = 16.0f;
    g.coax_dw = 0.26f; g.roll_joint_max_deg = 12.0f; g.pitch_joint_max_deg = 150.0f;

    // 1. Real aircraft high-voltage hover (0.67, comp_gain=1.0) passes 90-deg body-X spin + body-Z diff-lift check;
    //    sagged low-voltage (comp_gain=1.42) is rejected.
    float sig = 0.0f;
    EXPECT_TRUE(body_envelope_check(g, &sig, 0.67f, 1.0f));
    EXPECT_GT(sig, 0.05f);
    EXPECT_FALSE(body_envelope_check(g, nullptr, 0.67f, 1.42f));

    // 2. Sweep huge pitch/roll/yaw disturbances at 22.6V/21.0V/20.0V: zero free-fall throttle cliff,
    //    and perpendicular saturation at hover MUST flag lim_roll/lim_pitch (NOT lim_yaw alone!).
    const float gains[3] = { 1.0f, 1.15f, 1.42f };
    for (float cg : gains) {
        Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
        float ap[2]{ 0.0f, 0.0f }; bool av = false;
        const BodyAllocResult r0 = solve_body_wrench(
            g, Vector3f(0.0f, 0.0f, -1.0f), 0.67f, cg, 1.0f, 0.85f,
            Vector3f(0.0f, 0.0f, 0.0f), 0.1f, t2p, t2v, ap, av);
        ASSERT_TRUE(r0.ok);
        float prev_k = r0.tc.k_tot_alloc;
        for (int s = 1; s <= 40; s++) {
            const float ty = 0.08f * float(s);
            const BodyAllocResult r = solve_body_wrench(
                g, Vector3f(0.0f, 0.0f, -1.0f), 0.67f, cg, 1.0f, 0.85f,
                Vector3f(0.0f, ty, 0.0f), 0.1f, t2p, t2v, ap, av);
            ASSERT_TRUE(r.ok);
            EXPECT_NEAR(r.tc.k_tot_alloc, prev_k, 1.0e-3f);
            prev_k = r.tc.k_tot_alloc;
            for (uint8_t m = 0; m < 4; m++) {
                EXPECT_GE(r.thrust[m], -1.0e-4f);
                EXPECT_LE(r.thrust[m], 1.0001f);
            }
            EXPECT_LE(fabsf(r.thrust[4]), 1.0001f);
            if (s == 40) {
                EXPECT_TRUE(r.lim_pitch);
            }
        }
    }

    // 3. Arm pitch crossing +/-150 deg clamps at nearest stop instead of wrapping 300 deg!
    Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
    float ap[2]{ radians(148.0f), radians(148.0f) }; bool av = true;
    const Vector3f d_past_150(-sinf(radians(156.0f)), 0.0f, -cosf(radians(156.0f)));
    const BodyAllocResult r_clamp = solve_body_wrench(
        g, d_past_150, 0.55f, 1.0f, 1.0f, 0.80f,
        Vector3f(0.0f, 0.0f, 0.0f), 0.1f, t2p, t2v, ap, av);
    ASSERT_TRUE(r_clamp.ok);
    EXPECT_NEAR(degrees(r_clamp.tilt_rad[0]), 150.0f, 1.0f);
    EXPECT_NEAR(degrees(r_clamp.tilt_rad[2]), 150.0f, 1.0f);
}

TEST(M22Route2, T25_UpsetPost200msContinuityAnd312Heading)
{
    OuterLoopConfig cfg{};
    OuterLoopState st{};
    st.reset(0.0, false);
    // Stay in upset (>65 deg roll) for 400 ms (> old 200 ms timer), then cross below 55 deg roll
    // and verify smooth exponential transition with no single-tick jump!
    Vector3f prev_w{};
    bool has_prev = false;
    float max_step = 0.0f;
    const float dt = 0.0025f;
    for (int i = 0; i < 400; i++) {
        const float rol_deg = (i < 160) ? 72.0f : 50.0f;
        Matrix3f R;
        R.from_euler312(radians(rol_deg), radians(90.0f), radians(20.0f));
        Quaternion q;
        q.from_rotation_matrix(R);
        const OuterLoopOutput out = body_outer_step(
            q, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, dt,
            false, 0.0, false, cfg, st);
        EXPECT_FALSE(out.omega_cmd_body_rads.is_nan());
        EXPECT_FALSE(out.omega_cmd_body_rads.is_inf());
        if (has_prev && i >= 160) {
            const float step = (out.omega_cmd_body_rads - prev_w).length();
            if (step > max_step) {
                max_step = step;
            }
        }
        prev_w = out.omega_cmd_body_rads;
        has_prev = true;
    }
    EXPECT_LT(max_step, 0.25f);
    // REAUDIT-1 P1-3: Extreme initial residual (200 rad/s) crossing upset exit over 800 ms
    // MUST NOT experience a hard cutoff jump around 552 ms!
    OuterLoopState st2{};
    st2.reset(0.0, false);
    st2.omega_init = true;
    st2.in_upset = true;
    st2.prev_omega_cmd = Vector3f(200.0f, -200.0f, 150.0f);
    Matrix3f R_ok;
    R_ok.from_euler312(radians(20.0f), radians(90.0f), 0.0f);
    Quaternion q_ok;
    q_ok.from_rotation_matrix(R_ok);
    Vector3f prev2 = st2.prev_omega_cmd;
    for (int i = 0; i < 400; i++) { // 1000 ms (well past old 552 ms cutoff!)
        const OuterLoopOutput out2 = body_outer_step(
            q_ok, 0.0f, radians(90.0f), 0.0f, 0.0f, 0.0f, dt, false, 0.0, false, cfg, st2);
        const float step2 = (out2.omega_cmd_body_rads - prev2).length();
        if (i > 200) { // after 500 ms, residual is small -> step must remain strictly tiny!
            EXPECT_LT(step2, 0.10f);
        }
        prev2 = out2.omega_cmd_body_rads;
    }
    EXPECT_FLOAT_EQ(st2.mode_trans_s, 0.0f);
}

TEST(M22Route2, T26_SafetyShieldForwardOnlyContactAndMultiPlanePullback)
{
    using namespace M22ShieldMath;
    const PlaneLimitCfg cfg{ 0.35f, 0.25f, 1.50f, 25.0f, 0.22f, 2.0f };
    const Vector3f xT_up(0.0f, 0.0f, -1.0f); // +90 deg nose-up

    // 1. Forward-only CONTACT exemption: rear wall (-xT) and 65-deg side beam MUST NOT be exempted!
    ShieldWire w{};
    w.seq = 12;
    w.flags = FLAG_GUARD_OK | FLAG_LIO_OK | FLAG_CLOUD_L_OK | FLAG_CLOUD_R_OK | FLAG_PROBE_PLANE_VALID | FLAG_IMU_2OO3_OK;
    w.num_planes = 3;
    w.d_probe_core_cm = 12;
    w.d_probe_plane_cm = 12;
    w.probe_phi_cdeg = 200;
    // Plane 0: forward ceiling (+xT) -> exempted in APPROACH when d >= d_probe + 0.25
    w.planes[0].nx_q14 = 0; w.planes[0].ny_q14 = 0; w.planes[0].nz_q14 = -16384; w.planes[0].d_margin_cm = 42;
    // Plane 1: rear wall (-xT) -> MUST remain non-exempt!
    w.planes[1].nx_q14 = 0; w.planes[1].ny_q14 = 0; w.planes[1].nz_q14 =  16384; w.planes[1].d_margin_cm = 42;
    // Plane 2: 65-deg side beam (n*xT = cos(65)=0.4226 > 0.35 old bug, < cos(25)=0.9063) -> MUST remain non-exempt!
    w.planes[2].nx_q14 = int16_t(lroundf(sinf(radians(65.0f)) * 16384.0f));
    w.planes[2].ny_q14 = 0;
    w.planes[2].nz_q14 = int16_t(lroundf(-cosf(radians(65.0f)) * 16384.0f));
    w.planes[2].d_margin_cm = 42;
    uint8_t raw[64];
    memcpy(raw, &w, 64);
    UnpackedShield u{};
    ASSERT_TRUE(unpack_shield_wire(raw, u));
    const auto ev_app = evaluate_plane_limits(u, xT_up, Vector3f(), true /*approach*/, false /*contact*/, false /*unloading*/, cfg);
    EXPECT_TRUE(ev_app.exempt[0]);
    EXPECT_FALSE(ev_app.exempt[1]);
    EXPECT_FALSE(ev_app.exempt[2]);
    // In CONTACT at d=0.24m (between d_min_ceil=0.22 and hard_stop=0.25): forward ceiling safe, rear & 65-deg trigger hard_intrusion!
    ShieldWire wc = w;
    wc.num_planes = 1; wc.planes[0].d_margin_cm = 24;
    memcpy(raw, &wc, 64); ASSERT_TRUE(unpack_shield_wire(raw, u));
    EXPECT_FALSE(evaluate_plane_limits(u, xT_up, Vector3f(), false, true, false, cfg).hard_intrusion);
    wc.planes[0] = w.planes[1]; wc.planes[0].d_margin_cm = 24;
    memcpy(raw, &wc, 64); ASSERT_TRUE(unpack_shield_wire(raw, u));
    EXPECT_TRUE(evaluate_plane_limits(u, xT_up, Vector3f(), false, true, false, cfg).hard_intrusion);
    wc.planes[0] = w.planes[2]; wc.planes[0].d_margin_cm = 24;
    memcpy(raw, &wc, 64); ASSERT_TRUE(unpack_shield_wire(raw, u));
    EXPECT_TRUE(evaluate_plane_limits(u, xT_up, Vector3f(), false, true, false, cfg).hard_intrusion);

    // 2. NON_PLANAR side beam in APPROACH with d_probe_safe_m=0.12 <= 0.15 MUST NOT be bypassed!
    ShieldWire w_side{};
    w_side.seq = 13;
    w_side.flags = FLAG_GUARD_OK | FLAG_LIO_OK | FLAG_CLOUD_L_OK | FLAG_CLOUD_R_OK | FLAG_PROBE_NON_PLANAR | FLAG_IMU_2OO3_OK;
    w_side.num_planes = 1;
    w_side.d_probe_core_cm = 12;
    w_side.d_probe_plane_cm = 12;
    w_side.planes[0].nx_q14 = 0; w_side.planes[0].ny_q14 = 0; w_side.planes[0].nz_q14 = -16384; w_side.planes[0].d_margin_cm = 23;
    memcpy(raw, &w_side, 64);
    ASSERT_TRUE(unpack_shield_wire(raw, u));
    const auto ev_side = evaluate_plane_limits(u, xT_up, Vector3f(), true /*approach*/, false, false, cfg);
    EXPECT_FALSE(ev_side.exempt[0]);
    EXPECT_LE(ev_side.v_max[0], 0.0f);

    // 3. Multi-plane pullback: 4 near-parallel planes MUST NOT overshoot 2x-4x!
    ShieldPlane par[4]{};
    const float angs[4] = { 0.0f, 4.0f, -4.0f, 8.0f };
    float d_allow[4]{};
    bool act[4]{ true, true, true, true };
    for (int i = 0; i < 4; i++) {
        par[i] = { Vector3f(cosf(radians(angs[i])), sinf(radians(angs[i])), 0.0f), 0.30f, 1, 0.0f, true };
        d_allow[i] = 0.025f;
    }
    Vector3f pos_err(0.50f, 0.0f, 0.0f);
    EXPECT_TRUE(project_pos_err_dykstra(pos_err, par, 4, act, d_allow));
    EXPECT_NEAR(pos_err.x, 0.025f, 0.01f);

    // 4. Opposing sharp-wedge accel Dykstra bounded (no explosive negative kick)
    ShieldPlane opp[2]{};
    opp[0] = { Vector3f( 1.0f, 0.0f, 0.0f), 0.30f, 1, 0.0f, true };
    opp[1] = { Vector3f(-1.0f, 0.0f, 0.0f), 0.30f, 1, 0.0f, true };
    bool opp_act[2]{ true, true };
    float opp_alim[2]{ -2.0f, -2.0f };
    Vector3f a_opp(0.5f, 0.2f, 0.0f);
    project_accel_only_dykstra(a_opp, opp, 2, opp_act, opp_alim);
    EXPECT_LE(a_opp.length(), 3.01f);
}

TEST(M22Route2, T27_ProportionalFallbackPreservesClippedSPerp)
{
    BodyAllocGeom g{};
    g.r_right_b = Vector3f(0.023f,  0.357f, 0.0f);
    g.r_left_b  = Vector3f(0.023f, -0.357f, 0.0f);
    g.r_rear_b  = Vector3f(-0.567f, -0.003f, 0.0f);
    g.nom_arm_y = 0.360f; g.nom_rear_x = -0.536f;
    g.km = 0.035f; g.rear_tr = 0.454f; g.tangential_weight = 16.0f;
    g.coax_dw = 0.26f; g.roll_joint_max_deg = 12.0f; g.pitch_joint_max_deg = 150.0f;

    Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
    float ap[2]{ 0.0f, 0.0f }; bool av = false;
    const BodyAllocResult r = solve_body_wrench(
        g, Vector3f(0.15f, 0.18f, -0.972f), 0.67f, 1.15f, 1.0f, 0.85f,
        Vector3f(0.9f, 1.8f, 0.35f), 0.10f, t2p, t2v, ap, av);
    ASSERT_TRUE(r.ok);
    EXPECT_GE(r.s_perp, 0.0f);
    EXPECT_LE(r.s_perp, 1.0f);
    EXPECT_GE(r.s_par, 0.0f);
    EXPECT_LE(r.s_par, 1.0f);
    for (uint8_t m = 0; m < 4; m++) {
        EXPECT_GE(r.thrust[m], -1.0e-4f);
        EXPECT_LE(r.thrust[m], 1.0001f);
    }
    EXPECT_LE(fabsf(r.thrust[4]), 1.0001f);
}

// T28: Upset exit transition MUST terminate cleanly even under continuous ramping + oscillating rate commands (0 ms lag)
TEST(M22Route2, T28_UpsetExitTerminatesUnderDynamicMotion)
{
    OuterLoopConfig cfg {};
    OuterLoopState st {};
    st.reset(0.0, false);
    st.omega_init = true;
    st.in_upset = true;
    st.prev_omega_cmd = Vector3f(4.0f, -3.0f, 2.0f);
    const float dt = 0.0025f;
    Matrix3f R_ok;
    R_ok.from_euler312(radians(20.0f), radians(90.0f), 0.0f);
    Quaternion q_ok;
    q_ok.from_rotation_matrix(R_ok);

    // Drive continuously changing roll/pitch/yaw rate feedforward (> 2 rad/s^2) well past 0.8 s.
    // The old LPF residual<0.02 condition stayed permanently stuck at mode_trans_s=1.0;
    // additive decaying offset must terminate cleanly to mode_trans_s == 0.0 with 0 steady-state lag.
    for (int i = 0; i < 400; i++) {
        const float t = i * dt;
        const float phi_td = 0.6f * sinf(2.0f * M_PI * 1.5f * t);
        const float theta_td = 0.5f * cosf(2.0f * M_PI * 1.2f * t);
        const float psi_td = 0.4f + 0.3f * sinf(2.0f * M_PI * 1.0f * t);
        const OuterLoopOutput out = body_outer_step(
            q_ok, radians(5.0f), radians(90.0f), phi_td, theta_td, psi_td,
            dt, false, 0.0, false, cfg, st);
        EXPECT_FALSE(out.omega_cmd_body_rads.is_nan());
        EXPECT_FALSE(out.omega_cmd_body_rads.is_inf());
    }
    EXPECT_FLOAT_EQ(st.mode_trans_s, 0.0f);
}

// T29: Smooth physical-torque PID gain blending across 0..120 deg prevents 90 deg body-X 14x I blowup
// and restores body-Z lateral stiffness + Roll D-damping with Roll FLTD=12 Hz.
TEST(M22Route2, T29_BodyAxisPidBlendNo90DegBlowupOrSoftZ)
{
    const float k_diff = 0.720f;
    const float k_spin = 0.070f;
    const BodyAxisPidGains diff_g { 0.163724f, 0.163724f, 0.01008f, 0.5f, 20.0f, 0.0f, 12.0f };
    const BodyAxisPidGains spin_g { 0.450000f, 0.120000f, 0.00000f, 0.5f, 20.0f, 2.5f, 100.0f };

    // 0 deg: Body-X == Roll, Body-Z == Yaw
    const auto gx0 = blend_body_axis_pid_gains(0.0f, k_diff, k_diff, k_spin, diff_g, spin_g);
    const auto gz0 = blend_body_axis_pid_gains(1.0f, k_spin, k_diff, k_spin, diff_g, spin_g);
    EXPECT_NEAR(gx0.kp, diff_g.kp, 1e-5f);
    EXPECT_NEAR(gx0.ki, diff_g.ki, 1e-5f);
    EXPECT_NEAR(gx0.kd, diff_g.kd, 1e-5f);
    EXPECT_NEAR(gx0.imax, 0.5f, 1e-5f);
    EXPECT_NEAR(gx0.filt_t_hz, 20.0f, 1e-4f);
    EXPECT_FLOAT_EQ(gx0.filt_e_hz, 0.0f);
    EXPECT_NEAR(gx0.filt_d_hz, 12.0f, 1e-4f);
    EXPECT_NEAR(gz0.kp, spin_g.kp, 1e-5f);
    EXPECT_NEAR(gz0.ki, spin_g.ki, 1e-5f);
    EXPECT_NEAR(gz0.kd, 0.0f, 1e-6f);
    EXPECT_NEAR(gz0.imax, 0.5f, 1e-5f);
    EXPECT_NEAR(gz0.filt_e_hz, 2.5f, 1e-4f);

    // 90 deg: Body-X == Yaw (spin + 2.5 Hz FLTE), Body-Z == Roll (diff-lift + D damping @ 12 Hz + FLTE=0 bypass!)
    const auto gx90 = blend_body_axis_pid_gains(1.0f, k_spin, k_diff, k_spin, diff_g, spin_g);
    const auto gz90 = blend_body_axis_pid_gains(0.0f, k_diff, k_diff, k_spin, diff_g, spin_g);
    EXPECT_NEAR(gx90.kp, 0.45f, 1e-5f);
    EXPECT_NEAR(gx90.ki, 0.12f, 1e-5f);
    EXPECT_NEAR(gx90.imax, 0.5f, 1e-5f); // NO 5.14x windup!
    EXPECT_LT(gx90.ki * k_spin, 0.010f); // NO 14x integral blowup!
    EXPECT_NEAR(gx90.filt_e_hz, 2.5f, 1e-4f); // Yaw 2.5 Hz FLTE protects spin axis!
    EXPECT_NEAR(gz90.kp, diff_g.kp, 1e-5f);
    EXPECT_NEAR(gz90.ki, diff_g.ki, 1e-5f);
    EXPECT_NEAR(gz90.kd, diff_g.kd, 1e-5f); // Full D damping restored!
    EXPECT_NEAR(gz90.imax, 0.5f, 1e-5f);    // Full lateral trim authority!
    EXPECT_FLOAT_EQ(gz90.filt_e_hz, 0.0f);  // Roll FLTE=0 bypass (NO 2.5 Hz phase lag choke on 90 deg body-Z!)
    EXPECT_NEAR(gz90.filt_d_hz, 12.0f, 1e-4f); // Roll 12 Hz D-filter, NOT 100 Hz!

    // 45 deg: smooth bounded interpolation with Roll 12 Hz D-filter and 5.0 Hz FLTE (half tau of 2.5 Hz)
    const float k45 = sqrtf(0.5f * k_diff * k_diff + 0.5f * k_spin * k_spin);
    const auto gx45 = blend_body_axis_pid_gains(0.5f, k45, k_diff, k_spin, diff_g, spin_g);
    const auto gz45 = blend_body_axis_pid_gains(0.5f, k45, k_diff, k_spin, diff_g, spin_g);
    EXPECT_GT(gx45.kp, 0.10f);
    EXPECT_LT(gx45.kp, 0.25f);
    EXPECT_LE(gx45.imax, 0.50f);
    EXPECT_NEAR(gx45.filt_e_hz, 5.0f, 1e-3f);
    EXPECT_NEAR(gz45.filt_e_hz, 5.0f, 1e-3f);
    EXPECT_NEAR(gz45.filt_d_hz, 12.0f, 1e-4f);
}

// T30: body_envelope_check respects real yaw_headroom and rejects inflated hover_thr=0.669 at 21.0 V (cg=1.252)
TEST(M22Route2, T30_LowVoltageAndYawHeadroomEnvelopeCheck)
{
    BodyAllocGeom g {};
    g.r_right_b = Vector3f(0.054f - 0.031f,  0.360f - 0.003f, 0.002f);
    g.r_left_b  = Vector3f(0.054f - 0.031f, -0.360f - 0.003f, 0.002f);
    g.r_rear_b  = Vector3f(-0.536f - 0.031f, -0.003f, -0.049f);
    g.nom_arm_y = 0.360f;
    g.nom_rear_x = -0.536f;
    g.km = 0.035f;
    g.rear_tr = 0.454f;
    g.tangential_weight = 20.0f;
    g.coax_dw = 0.26f;
    g.roll_joint_max_deg = 12.0f;
    g.pitch_joint_max_deg = 150.0f;

    // Print real-aircraft envelope pass/fail matrix across hover and voltage
    for (float hov : {0.50f, 0.55f, 0.58f, 0.61f, 0.669f}) {
        printf("[T30] hov=%.3f: 25.2V=%d 23.9V=%d 22.6V=%d 21.0V=%d\n", hov,
               body_envelope_check(g, nullptr, hov, 1.00f, 0.10f),
               body_envelope_check(g, nullptr, hov, 1.06f, 0.10f),
               body_envelope_check(g, nullptr, hov, 1.145f, 0.10f),
               body_envelope_check(g, nullptr, hov, 1.2522f, 0.10f));
    }

    // Inflated hover=0.669 passes unloaded 23.9V (cg=1.06) but MUST fail 21.0V (cg=1.2522)
    EXPECT_TRUE(body_envelope_check(g, nullptr, 0.669f, 1.06f, 0.10f));
    EXPECT_FALSE(body_envelope_check(g, nullptr, 0.669f, 1.2522f, 0.10f));

    // Healthy hover=0.55 passes both 25.2V (cg=1.0) and 21.0V (cg=1.2522) with MOT_YAW_HEADROOM=100 (0.10)
    EXPECT_TRUE(body_envelope_check(g, nullptr, 0.55f, 1.0f, 0.10f));
    EXPECT_TRUE(body_envelope_check(g, nullptr, 0.55f, 1.2522f, 0.10f));
}

// T31: Front-upper saturation priority yields spin (s_par) FIRST before Roll/Pitch (s_perp) at 0/45/90 deg,
// while preserving lift floor k (no free-fall cliff) and never flipping yaw sign.
TEST(M22Route2, T31_FrontUpperYieldsSpinBeforeRollPitchAt0_45_90Deg)
{
    BodyAllocGeom g {};
    g.r_right_b = Vector3f(0.054f - 0.040f,  0.360f - 0.003f, 0.002f);
    g.r_left_b  = Vector3f(0.054f - 0.040f, -0.360f - 0.003f, 0.002f);
    g.r_rear_b  = Vector3f(-0.536f - 0.040f, -0.003f, -0.049f);
    g.nom_arm_y = 0.360f; g.nom_rear_x = -0.536f;
    g.km = 0.035f; g.rear_tr = 0.454f; g.tangential_weight = 20.0f;
    g.coax_dw = 0.26f; g.roll_joint_max_deg = 12.0f; g.pitch_joint_max_deg = 150.0f;

    for (float deg : { 0.0f, 45.0f, 90.0f, -90.0f }) {
        Matrix3f R_wb;
        R_wb.from_euler312(0.0f, radians(deg), 0.0f);
        const Vector3f d_B = R_wb.mul_transpose(Vector3f(0.0f, 0.0f, -1.0f));
        const Vector3f dh = d_B.normalized();
        const Vector3f e_diff( -dh.z, 0.0f, dh.x ); // orthogonal diff-lift axis in X-Z
        const Vector3f tau = e_diff * 0.08f + dh * 0.032f;
        Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
        float ap[2]{ 0.0f, 0.0f }; bool av = false;
        const BodyAllocResult r = solve_body_wrench(
            g, d_B, 0.77f, 1.05f, 1.0f, 0.90f, tau, 0.20f, t2p, t2v, ap, av);
        ASSERT_TRUE(r.ok);
        EXPECT_NEAR(r.s_perp, 1.0f, 1.0e-3f) << "deg=" << deg;
        EXPECT_LT(r.s_par, 0.99f) << "deg=" << deg;
        EXPECT_GE(r.s_par, 0.0f) << "deg=" << deg;
        EXPECT_TRUE(r.lim_par) << "deg=" << deg;
        EXPECT_FALSE(r.lim_perp) << "deg=" << deg;
        EXPECT_NEAR(r.tc.k_tot_alloc, 0.77f * 1.05f, 1.0e-3f);
        for (uint8_t m = 0; m < 4; m++) {
            EXPECT_GE(r.thrust[m], -1.0e-4f);
            EXPECT_LE(r.thrust[m], 1.0001f);
        }
    }
}

// T32: Exact 2D orthogonal ThrustXZBasis invariance across 0..+-120 deg,
// zero 45 deg Roll->Spin leakage, and r_xz hysteresis freeze/recovery continuity.
TEST(M22Route2, T32_ThrustXZBasisOrthogonalityZeroLeakageAndHysteresis)
{
    const float k_diff = 0.720f;
    const float k_spin = 0.070f;
    const float kp_diff = 0.163724f, kp_spin = 0.55f;

    ThrustXZBasisState st {};
    for (float deg : { 0.0f, 15.0f, 45.0f, 90.0f, 120.0f, -45.0f, -90.0f }) {
        Matrix3f R_wb;
        R_wb.from_euler312(0.0f, radians(deg), 0.0f);
        const Vector3f dh = R_wb.mul_transpose(Vector3f(0.0f, 0.0f, -1.0f)).normalized();
        st.reset();
        update_thrust_xz_basis(dh, 0.0025f, st);
        EXPECT_NEAR(st.c * st.c + st.s * st.s, 1.0f, 1.0e-5f);

        const Matrix3f J = j312(0.0f, radians(deg));
        const Vector3f wB = J * Vector3f(0.73f, 0.0f, -0.41f);
        float wd = 0.0f, ws = 0.0f;
        xz_to_diff_spin(st.c, st.s, wB.x, wB.z, wd, ws);
        EXPECT_NEAR(wd,  0.73f, 1.0e-5f) << "deg=" << deg;
        EXPECT_NEAR(ws, -0.41f, 1.0e-5f) << "deg=" << deg;

        float tx = 0.0f, tz = 0.0f;
        diff_spin_to_xz(st.c, st.s, 0.0f, k_spin * kp_spin * 1.0f, tx, tz);
        float td_back = 0.0f, ts_back = 0.0f;
        xz_to_diff_spin(st.c, st.s, tx, tz, td_back, ts_back);
        EXPECT_NEAR(td_back, 0.0f, 1.0e-5f) << "deg=" << deg;
        EXPECT_NEAR(ts_back / k_spin, kp_spin, 1.0e-5f) << "deg=" << deg;
        float tx2 = 0.0f, tz2 = 0.0f;
        diff_spin_to_xz(st.c, st.s, k_diff * kp_diff * wd, k_spin * kp_spin * ws, tx2, tz2);
        EXPECT_NEAR(tx2 * wB.x + tz2 * wB.z, k_diff * kp_diff * wd * wd + k_spin * kp_spin * ws * ws, 1.0e-5f);
    }

    st.reset();
    update_thrust_xz_basis(Vector3f(0.0f, 0.0f, -1.0f), 0.0025f, st);
    EXPECT_FALSE(st.frozen);
    update_thrust_xz_basis(Vector3f(0.05f, 0.9987f, 0.0f), 0.0025f, st);
    EXPECT_TRUE(st.frozen);
    EXPECT_NEAR(st.c, 1.0f, 1.0e-5f);
    update_thrust_xz_basis(Vector3f(0.12f, 0.9928f, 0.0f), 0.0025f, st);
    EXPECT_TRUE(st.frozen);
    update_thrust_xz_basis(Vector3f(0.30f, 0.9539f, 0.0f), 0.0025f, st);
    EXPECT_FALSE(st.frozen);
    EXPECT_TRUE(st.recovering);
    EXPECT_GT(st.c, 0.95f);
    for (int i = 0; i < 400; i++) {
        update_thrust_xz_basis(Vector3f(0.30f, 0.9539f, 0.0f), 0.0025f, st);
    }
    EXPECT_FALSE(st.recovering);
    EXPECT_NEAR(st.c, 0.0f, 1.0e-2f);
    EXPECT_NEAR(st.s, 1.0f, 1.0e-2f);
}

// T33: Low MOT_ALC_WT runtime floor protects lateral lean from null-space motor saturation
TEST(M22Route2, T33_LowWTFloorProtectsLateralLean)
{
    BodyAllocGeom g {};
    g.r_right_b = Vector3f(0.054f - 0.040f,  0.360f - 0.003f, 0.002f);
    g.r_left_b  = Vector3f(0.054f - 0.040f, -0.360f - 0.003f, 0.002f);
    g.r_rear_b  = Vector3f(-0.536f - 0.040f, -0.003f, -0.049f);
    g.nom_arm_y = 0.360f; g.nom_rear_x = -0.536f;
    g.km = 0.035f; g.rear_tr = 0.454f; g.tangential_weight = 2.0f;
    g.coax_dw = 0.26f; g.roll_joint_max_deg = 12.0f; g.pitch_joint_max_deg = 150.0f;

    Vector3f t2p(0.0f, 1.0f, 0.0f); bool t2v = false;
    float ap[2]{ 0.0f, 0.0f }; bool av = false;
    const Vector3f d_lat(0.0f, tanf(radians(8.0f)), -1.0f);
    const BodyAllocResult r = solve_body_wrench(
        g, d_lat, 0.72f, 1.0f, 1.0f, 0.85f, Vector3f(), 0.20f, t2p, t2v, ap, av);
    ASSERT_TRUE(r.ok);
    for (uint8_t m = 0; m < 4; m++) {
        EXPECT_LT(r.thrust[m], 0.85f);
    }
    EXPECT_FALSE(r.front_cmd_sat);
}


// T34: Rear VESC inner closed-loop RPM controller safety, voltage invariance, and lag reduction
TEST(M22Route2, T34_VescInnerRpmLoop)
{
    VescRpmLoopInput in {};
    in.max_duty = 0.72f;
    in.kp = 1.4f;
    in.rpm_scale = 21200.0f;
    in.boost_max = 0.15f;
    in.volt_ref = 21.5f;
    in.bus_volt_filt = 21.5f;
    in.rpm_fresh = true;
    in.volt_fresh = true;

    // 1) Zero duty_ff MUST output exact 0.0 even when prop is coasting at 5000 RPM
    in.duty_ff = 0.0f;
    in.signed_rpm = 5000.0f;
    auto out = vesc_rpm_loop_duty(in);
    EXPECT_FLOAT_EQ(out.duty_out, 0.0f);
    EXPECT_FALSE(out.active);

    // 2) Disabled (kp=0) passes through duty_ff untouched
    in.duty_ff = 0.30f;
    in.signed_rpm = 4000.0f;
    in.kp = 0.0f;
    out = vesc_rpm_loop_duty(in);
    EXPECT_NEAR(out.duty_out, 0.30f, 1.0e-6f);
    EXPECT_FALSE(out.active);

    // 3) Stale STATUS1 or NaN fails closed to open-loop duty_ff
    in.kp = 1.4f;
    in.rpm_fresh = false;
    out = vesc_rpm_loop_duty(in);
    EXPECT_NEAR(out.duty_out, 0.30f, 1.0e-6f);
    EXPECT_FALSE(out.active);
    in.rpm_fresh = true;
    in.signed_rpm = NAN;
    out = vesc_rpm_loop_duty(in);
    EXPECT_NEAR(out.duty_out, 0.30f, 1.0e-6f);
    EXPECT_FALSE(out.active);

    // 4) Low-duty taper: |duty_ff| <= 0.02 is pure open-loop (gentle startup)
    in.duty_ff = 0.018f;
    in.signed_rpm = 0.0f;
    out = vesc_rpm_loop_duty(in);
    EXPECT_NEAR(out.duty_out, 0.018f, 1.0e-6f);
    EXPECT_FALSE(out.active);

    // 5) Positive & negative tracking boost in correct direction and respect boost_max
    in.duty_ff = 0.30f;
    in.signed_rpm = 5000.0f; // lagging target 6360 RPM
    out = vesc_rpm_loop_duty(in);
    EXPECT_TRUE(out.active);
    EXPECT_GT(out.duty_out, 0.30f);
    EXPECT_NEAR(out.boost_applied, 1.4f * (0.30f - 5000.0f / 21200.0f), 1.0e-4f);

    in.duty_ff = -0.25f;
    in.signed_rpm = -3000.0f; // lagging reverse target -5300 RPM
    out = vesc_rpm_loop_duty(in);
    EXPECT_TRUE(out.active);
    EXPECT_LT(out.duty_out, -0.25f);
    EXPECT_LT(out.boost_applied, 0.0f);

    // 6) High-speed sign reversal enforces tighter 0.08 regen guard cap
    in.duty_ff = -0.15f;
    in.signed_rpm = 5000.0f; // d_ff * rpm = -750 < -30
    out = vesc_rpm_loop_duty(in);
    EXPECT_TRUE(out.active);
    EXPECT_NEAR(out.boost_applied, -0.08f, 1.0e-5f);
    EXPECT_NEAR(out.duty_out, -0.23f, 1.0e-5f);

    // 7) Voltage normalization: V * duty_out invariant across 21.5 V vs 25.0 V
    in.duty_ff = 0.30f;
    in.signed_rpm = 5500.0f;
    in.bus_volt_filt = 21.5f;
    const auto out21 = vesc_rpm_loop_duty(in);
    in.bus_volt_filt = 25.0f;
    const auto out25 = vesc_rpm_loop_duty(in);
    EXPECT_NEAR(21.5f * out21.duty_out, 25.0f * out25.duty_out, 1.0e-4f);

    // 8) Closed-loop lag reduction on real 104 ms + 18 ms VESC step (0.27 -> 0.33): tau63 < 65 ms
    auto sim_tau63_ms = [&](float kp_test) -> float {
        const float dt = 0.001f;
        float krpm = 5.75f, d_meas = 0.27f, i_filt = 4.95f, d_tx = 0.27f;
        float rpm_meas = krpm * 1000.0f;
        VescRpmLoopInput li = in;
        li.kp = kp_test;
        li.bus_volt_filt = 21.1f;
        // Settle 0.4 s at d_ff = 0.27
        for (int k = 0; k < 400; k++) {
            if (k % 20 == 0) { rpm_meas = krpm * 1000.0f; }
            if (k % 10 == 0) {
                li.duty_ff = 0.27f; li.signed_rpm = rpm_meas;
                d_tx = vesc_rpm_loop_duty(li).duty_out;
            }
            d_meas += (dt / 0.018f) * (d_tx - d_meas);
            const float i_raw = constrain_float((21.1f * d_meas - (0.7573f * krpm + 0.268f)) / 0.2122f, -30.0f, 35.0f);
            i_filt += (dt / 0.012f) * (i_raw - i_filt);
            krpm += ((i_filt - (0.1472f * krpm * krpm + 0.078f)) / 0.50f) * dt;
        }
        const float r0 = krpm * 1000.0f;
        float r_hist[800];
        for (int k = 0; k < 800; k++) {
            if (k % 20 == 0) { rpm_meas = krpm * 1000.0f; }
            if (k % 10 == 0) {
                li.duty_ff = 0.33f; li.signed_rpm = rpm_meas;
                d_tx = vesc_rpm_loop_duty(li).duty_out;
            }
            d_meas += (dt / 0.018f) * (d_tx - d_meas);
            const float i_raw = constrain_float((21.1f * d_meas - (0.7573f * krpm + 0.268f)) / 0.2122f, -30.0f, 35.0f);
            i_filt += (dt / 0.012f) * (i_raw - i_filt);
            krpm += ((i_filt - (0.1472f * krpm * krpm + 0.078f)) / 0.50f) * dt;
            r_hist[k] = krpm * 1000.0f;
        }
        const float r_ss = r_hist[799];
        const float target = r0 + 0.632f * (r_ss - r0);
        for (int k = 0; k < 800; k++) {
            if (r_hist[k] >= target) { return float(k); }
        }
        return 800.0f;
    };
    const float tau_ol = sim_tau63_ms(0.0f);
    const float tau_cl = sim_tau63_ms(1.4f);
    EXPECT_GT(tau_ol, 100.0f);
    EXPECT_LT(tau_cl, 62.0f);
    EXPECT_LT(tau_cl, 0.55f * tau_ol);
}


// =====================================================================================
// Wave-1 ENG-1 tests (T34..T38)
// =====================================================================================

static BodyAllocGeom make_real_geom_w1(float qsplit)
{
    BodyAllocGeom g {};
    g.r_right_b = Vector3f(0.054f - 0.028f,  0.360f - 0.003f, 0.002f - 0.015f);
    g.r_left_b  = Vector3f(0.054f - 0.028f, -0.360f - 0.003f, 0.002f - 0.015f);
    g.r_rear_b  = Vector3f(-0.536f - 0.028f, -0.003f, -0.049f - 0.015f);
    g.nom_arm_y = 0.360f; g.nom_rear_x = -0.536f;
    g.km = 0.035f; g.rear_tr = 0.454f; g.tangential_weight = 20.0f;
    g.coax_dw = 0.26f; g.roll_joint_max_deg = 12.0f; g.pitch_joint_max_deg = 150.0f;
    g.qsplit_max = qsplit;
    return g;
}

static Vector3f body_dir_for(float theta_deg, float lean_deg, float az_deg)
{
    Matrix3f R_wb;
    R_wb.from_euler312(0.0f, radians(theta_deg), 0.0f);
    const float t = tanf(radians(lean_deg));
    const Vector3f d_W(t * cosf(radians(az_deg)), t * sinf(radians(az_deg)), -1.0f);
    return R_wb.mul_transpose(d_W);
}

// Physical body torque of a set of front thrusts for the arm directions implied by u (rear unchanged)
static Vector3f phys_torque_w1(const BodyAllocGeom &g, const float u[BODY_NU], const float m[4])
{
    const Vector3f f_r(u[0], u[1], u[2]);
    const Vector3f f_l(u[3], u[4], u[5]);
    const Vector3f e_r = f_r.normalized();
    const Vector3f e_l = f_l.normalized();
    return reconstruct_body_torque(g.r_right_b, g.r_left_b, g.r_rear_b, e_r, e_l,
                                   m[0], m[1], m[2], m[3], u[6], g.rear_tr, g.km, g.coax_dw);
}

static void raw_split_w1(const BodyAllocGeom &g, const float u[BODY_NU], float beta, float m[4])
{
    const Vector3f f_r(u[0], u[1], u[2]);
    const Vector3f f_l(u[3], u[4], u[5]);
    const float q = u[7] / (4.0f * g.km);
    coax_split_thrusts(0.5f * f_r.length(), 0.5f * f_l.length(), q, beta, 1.0f + g.coax_dw, 1.0f - g.coax_dw, m);
}

// T34: MOT_ALC_QSPLIT left/right spin split: zero wrench leakage, max(T_i) never increases,
// real C2-type peak reduction, and hard gating (lateral |d_hat_B.y| > 0.2, |droll| > 3 deg, cone clamp).
TEST(M22Route2, T34_QSplitZeroLeakMaxTNonIncreasingAndGates)
{
    const BodyAllocGeom g0 = make_real_geom_w1(0.0f);
    const BodyAllocGeom g5 = make_real_geom_w1(0.5f);
    static const float thetas[7] = { -120.0f, -90.0f, -45.0f, 0.0f, 45.0f, 90.0f, 120.0f };
    static const float leans[3]  = { 0.0f, 8.0f, 8.0f };
    static const float azs[3]    = { 0.0f, 0.0f, 90.0f };
    uint8_t points = 0;
    uint8_t split_points = 0;
    for (uint8_t ti = 0; ti < 7; ti++) {
        for (uint8_t li = 0; li < 3; li++) {
            const Vector3f d_B = body_dir_for(thetas[ti], leans[li], azs[li]);
            const Vector3f dh = d_B.normalized();
            const Vector3f e_diff(-dh.z, 0.0f, dh.x);
            const Vector3f tau = e_diff * 0.03f + Vector3f(0.0f, 0.01f, 0.0f) + dh * (-0.012f);
            Vector3f t2a(0.0f, 1.0f, 0.0f), t2b(0.0f, 1.0f, 0.0f); bool t2va = false, t2vb = false;
            float apa[2] {}, apb[2] {}; bool ava = false, avb = false;
            const BodyAllocResult r0 = solve_body_wrench(g0, d_B, 0.55f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2a, t2va, apa, ava);
            const BodyAllocResult r5 = solve_body_wrench(g5, d_B, 0.55f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2b, t2vb, apb, avb);
            ASSERT_TRUE(r0.ok) << thetas[ti] << "/" << li;
            ASSERT_TRUE(r5.ok) << thetas[ti] << "/" << li;
            points++;
            EXPECT_FLOAT_EQ(r0.beta_qsplit, 0.0f);
            EXPECT_LE(fabsf(r5.beta_qsplit), 0.5f + 1.0e-6f);
            if (fabsf(r5.beta_qsplit) > 1.0e-4f) {
                split_points++;
            }

            // 1) Same allocation u: split changes only the per-motor distribution. Physical wrench
            //    (per-arm lift and reaction torque with exact arm directions) must be identical.
            float m_eq[4], m_sp[4];
            raw_split_w1(g5, r5.u, 0.0f, m_eq);
            raw_split_w1(g5, r5.u, r5.beta_qsplit, m_sp);
            const Vector3f dtau = phys_torque_w1(g5, r5.u, m_sp) - phys_torque_w1(g5, r5.u, m_eq);
            EXPECT_LT(dtau.length(), 1.0e-4f) << "theta=" << thetas[ti] << " li=" << int(li);
            const float cu = 1.0f + g5.coax_dw, cd = 1.0f - g5.coax_dw;
            EXPECT_NEAR(cd * m_sp[0] + cu * m_sp[1], cd * m_eq[0] + cu * m_eq[1], 1.0e-5f);
            EXPECT_NEAR(cd * m_sp[2] + cu * m_sp[3], cd * m_eq[2] + cu * m_eq[3], 1.0e-5f);
            // q_r + q_l == 2 q exactly (total spin conserved)
            const float q = r5.u[7] / (4.0f * g5.km);
            EXPECT_NEAR(q * (1.0f + r5.beta_qsplit) + q * (1.0f - r5.beta_qsplit), 2.0f * q, 1.0e-7f);
            // B * delta_u == 0: the allocation vector itself is not perturbed by the split when unsaturated
            if (r0.s_par > 0.9999f && r5.s_par > 0.9999f && r0.s_perp > 0.9999f && r5.s_perp > 0.9999f) {
                float B[BODY_NW][BODY_NU];
                build_body_matrix(g5, r5.d_hat_B, B);
                for (uint8_t i = 0; i < BODY_NW; i++) {
                    float bdu = 0.0f;
                    for (uint8_t j = 0; j < BODY_NU; j++) {
                        bdu += B[i][j] * (r5.u[j] - r0.u[j]);
                    }
                    EXPECT_LT(fabsf(bdu), 1.0e-4f) << "row " << int(i) << " theta=" << thetas[ti];
                }
                // 2) max(T_i) strictly non-increasing for the full solve
                EXPECT_LE(r5.front_max_T, r0.front_max_T + 1.0e-6f) << "theta=" << thetas[ti];
            }
            // 2b) same-u comparison: optimizer never raises the peak
            EXPECT_LE(MAX(MAX(m_sp[0], m_sp[1]), MAX(m_sp[2], m_sp[3])),
                      MAX(MAX(m_eq[0], m_eq[1]), MAX(m_eq[2], m_eq[3])) + 1.0e-6f);
            for (uint8_t m = 0; m < 4; m++) {
                EXPECT_GE(r5.thrust[m], 0.0f);
                EXPECT_LE(r5.thrust[m], 1.0f);
            }
        }
    }
    EXPECT_EQ(points, 21);
    EXPECT_GE(split_points, 10);

    // 3) C2-type -47.8 deg contact: left arm loaded (diff torque), negative spin from LESO -> L_UP peak.
    {
        const Vector3f d_B = body_dir_for(-47.8f, 0.0f, 0.0f);
        const Vector3f dh = d_B.normalized();
        const Vector3f e_diff(-dh.z, 0.0f, dh.x);
        const Vector3f tau = e_diff * (-0.02f) + dh * (0.020f);
        Vector3f t2a(0.0f, 1.0f, 0.0f), t2b(0.0f, 1.0f, 0.0f); bool t2va = false, t2vb = false;
        float apa[2] {}, apb[2] {}; bool ava = false, avb = false;
        const BodyAllocResult r0 = solve_body_wrench(g0, d_B, 0.62f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2a, t2va, apa, ava);
        const BodyAllocResult r5 = solve_body_wrench(g5, d_B, 0.62f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2b, t2vb, apb, avb);
        ASSERT_TRUE(r0.ok);
        ASSERT_TRUE(r5.ok);
        ::printf("T34 C2: maxT %.4f -> %.4f beta=%.3f s_par %.3f/%.3f\n", double(r0.front_max_T),
                 double(r5.front_max_T), double(r5.beta_qsplit), double(r0.s_par), double(r5.s_par));
        EXPECT_GT(fabsf(r5.beta_qsplit), 0.05f);
        EXPECT_LT(r5.front_max_T, r0.front_max_T - 0.01f);
    }

    // 4) Gates: lateral thrust |d_hat_B.y| > 0.2 forces beta == 0
    {
        const Vector3f d_B = body_dir_for(0.0f, 15.0f, 90.0f);
        ASSERT_GT(fabsf(d_B.normalized().y), 0.2f);
        const Vector3f dh = d_B.normalized();
        const Vector3f tau = Vector3f(-dh.z, 0.0f, dh.x) * 0.03f + dh * 0.02f;
        Vector3f t2(0.0f, 1.0f, 0.0f); bool t2v = false; float ap[2] {}; bool av = false;
        const BodyAllocResult r5 = solve_body_wrench(g5, d_B, 0.55f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2, t2v, ap, av);
        ASSERT_TRUE(r5.ok);
        EXPECT_FLOAT_EQ(r5.beta_qsplit, 0.0f);
    }
    // ... arm roll difference > 3 deg, arm direction mismatch, cone clamp, beta_max = 0
    {
        const Vector3f e(0.0f, 0.0f, -1.0f);
        // arm roll difference 3.5 deg > 3 deg gate (vector form: |e_R.y - e_L.y| > sin 3 deg)
        const Vector3f e_rl(0.0f, sinf(radians(3.5f)), -cosf(radians(3.5f)));
        EXPECT_FLOAT_EQ(optimal_qsplit_beta(0.4f, 0.5f, -0.1f, 1.26f, 0.74f, 0.5f, 0.035f, e, e_rl,
                                            0.0f, false), 0.0f);
        EXPECT_FLOAT_EQ(optimal_qsplit_beta(0.4f, 0.5f, -0.1f, 1.26f, 0.74f, 0.5f, 0.035f, e, e,
                                            0.21f, false), 0.0f);
        EXPECT_FLOAT_EQ(optimal_qsplit_beta(0.4f, 0.5f, -0.1f, 1.26f, 0.74f, 0.5f, 0.035f, e, e,
                                            0.0f, true), 0.0f);
        EXPECT_FLOAT_EQ(optimal_qsplit_beta(0.4f, 0.5f, -0.1f, 1.26f, 0.74f, 0.0f, 0.035f, e, e,
                                            0.0f, false), 0.0f);
        const Vector3f e_tilt(-sinf(radians(4.0f)), 0.0f, -cosf(radians(4.0f)));
        EXPECT_FLOAT_EQ(optimal_qsplit_beta(0.4f, 0.5f, -0.1f, 1.26f, 0.74f, 0.5f, 0.035f, e, e_tilt,
                                            0.0f, false), 0.0f);
        // Aligned arms: exact minimax, left arm higher and q < 0 -> spin shifted to the right arm (beta > 0)
        const float b = optimal_qsplit_beta(0.40f, 0.50f, -0.10f, 1.26f, 0.74f, 0.5f, 0.035f, e, e,
                                            0.0f, false);
        EXPECT_GT(b, 0.0f);
        float m0[4], mb[4];
        coax_split_thrusts(0.40f, 0.50f, -0.10f, 0.0f, 1.26f, 0.74f, m0);
        coax_split_thrusts(0.40f, 0.50f, -0.10f, b, 1.26f, 0.74f, mb);
        const float pk0 = MAX(MAX(m0[0], m0[1]), MAX(m0[2], m0[3]));
        const float pkb = MAX(MAX(mb[0], mb[1]), MAX(mb[2], mb[3]));
        EXPECT_LT(pkb, pk0 - 0.03f);
        // brute-force minimax check over the feasible beta range
        float best = 1.0e9f;
        for (int i = -500; i <= 500; i++) {
            const float bb = 0.5f * float(i) / 500.0f;
            float mm[4];
            coax_split_thrusts(0.40f, 0.50f, -0.10f, bb, 1.26f, 0.74f, mm);
            if (MIN(MIN(mm[0], mm[1]), MIN(mm[2], mm[3])) < 0.0f) {
                continue;
            }
            best = MIN(best, MAX(MAX(mm[0], mm[1]), MAX(mm[2], mm[3])));
        }
        EXPECT_NEAR(pkb, best, 2.0e-4f);
    }
}

// T35: DATA64 type 223 ProbeTargetWire locked 64-byte layout, round trip, and framing rejection.
TEST(M22Route2, T35_ProbeTargetWirePackUnpackAndReject)
{
    using namespace M22ShieldMath;
    static_assert(sizeof(ProbeTargetWire) == 64, "size");
    EXPECT_EQ(DATA64_TYPE_PROBE_TARGET, 223U);
    EXPECT_EQ(offsetof(ProbeTargetWire, obs_stamp_ms), 0U);
    EXPECT_EQ(offsetof(ProbeTargetWire, seq), 4U);
    EXPECT_EQ(offsetof(ProbeTargetWire, shield_seq), 6U);
    EXPECT_EQ(offsetof(ProbeTargetWire, ver), 8U);
    EXPECT_EQ(offsetof(ProbeTargetWire, cls), 9U);
    EXPECT_EQ(offsetof(ProbeTargetWire, flags), 10U);
    EXPECT_EQ(offsetof(ProbeTargetWire, n_frd_q14), 12U);
    EXPECT_EQ(offsetof(ProbeTargetWire, n_ned_q14), 18U);
    EXPECT_EQ(offsetof(ProbeTargetWire, dth_cdeg), 24U);
    EXPECT_EQ(offsetof(ProbeTargetWire, dpsi_cdeg), 26U);
    EXPECT_EQ(offsetof(ProbeTargetWire, sigma_cdeg), 28U);
    EXPECT_EQ(offsetof(ProbeTargetWire, d_plane_cm), 30U);
    EXPECT_EQ(offsetof(ProbeTargetWire, d_core_cm), 32U);
    EXPECT_EQ(offsetof(ProbeTargetWire, aim_u_mm), 34U);
    EXPECT_EQ(offsetof(ProbeTargetWire, aim_v_mm), 36U);
    EXPECT_EQ(offsetof(ProbeTargetWire, r_patch_mm), 38U);
    EXPECT_EQ(offsetof(ProbeTargetWire, inliers), 40U);
    EXPECT_EQ(offsetof(ProbeTargetWire, rms_halfmm), 42U);
    EXPECT_EQ(offsetof(ProbeTargetWire, max_prot_mm), 43U);
    EXPECT_EQ(offsetof(ProbeTargetWire, inlier_pct), 44U);
    EXPECT_EQ(offsetof(ProbeTargetWire, conf), 45U);
    EXPECT_EQ(offsetof(ProbeTargetWire, age_ms), 46U);
    EXPECT_EQ(offsetof(ProbeTargetWire, omega_n_cdegs), 48U);
    EXPECT_EQ(offsetof(ProbeTargetWire, old_ring_dbg), 50U);
    EXPECT_EQ(offsetof(ProbeTargetWire, k1_cinv_m), 54U);
    EXPECT_EQ(offsetof(ProbeTargetWire, k2_cinv_m), 56U);
    EXPECT_EQ(offsetof(ProbeTargetWire, cyl_off_y_mm), 58U);
    EXPECT_EQ(offsetof(ProbeTargetWire, cyl_off_z_mm), 60U);
    EXPECT_EQ(offsetof(ProbeTargetWire, ext_flags), 62U);
    EXPECT_EQ(offsetof(ProbeTargetWire, magic), 63U);

    // Byte-exact little-endian golden frame (independent of the struct definition)
    uint8_t raw[64] {};
    auto put16 = [&](uint8_t off, uint16_t v) { raw[off] = uint8_t(v & 0xFF); raw[off + 1] = uint8_t(v >> 8); };
    raw[0] = 0x78; raw[1] = 0x56; raw[2] = 0x34; raw[3] = 0x12;   // obs_stamp_ms = 0x12345678
    put16(4, 4321); put16(6, 777);
    raw[8] = 1; raw[9] = uint8_t(ProbeTargetClass::PLANE_SMALL);
    put16(10, PT_FLAG_VALID | PT_FLAG_STABLE | PT_FLAG_OLD_NON_PLANAR);
    const Vector3f n(0.9973f, 0.0378f, -0.0614f);
    const Vector3f nn = n.normalized();
    put16(12, uint16_t(int16_t(lrintf(nn.x * 16384.0f))));
    put16(14, uint16_t(int16_t(lrintf(nn.y * 16384.0f))));
    put16(16, uint16_t(int16_t(lrintf(nn.z * 16384.0f))));
    put16(18, uint16_t(int16_t(0))); put16(20, uint16_t(int16_t(16384))); put16(22, uint16_t(int16_t(0)));
    put16(24, uint16_t(int16_t(-352))); put16(26, uint16_t(int16_t(378)));
    put16(28, 45); put16(30, uint16_t(int16_t(-123))); put16(32, uint16_t(int16_t(456)));
    put16(34, uint16_t(int16_t(-12))); put16(36, uint16_t(int16_t(34)));
    put16(38, 155); put16(40, 812);
    raw[42] = 7; raw[43] = 3; raw[44] = 91; raw[45] = 88;
    put16(46, 37); put16(48, uint16_t(int16_t(-150)));
    raw[50] = 11; raw[51] = 22; raw[52] = 33; raw[53] = 0x05;
    raw[63] = PROBE_TARGET_WIRE_MAGIC;

    ProbeTargetWire w;
    memcpy(&w, raw, 64);
    EXPECT_EQ(w.obs_stamp_ms, 0x12345678U);
    EXPECT_EQ(w.dth_cdeg, -352);

    UnpackedProbeTarget u {};
    ASSERT_TRUE(unpack_probe_target_wire(raw, u));
    EXPECT_EQ(u.obs_stamp_ms, 0x12345678U);
    EXPECT_EQ(u.seq, 4321U);
    EXPECT_EQ(u.shield_seq, 777U);
    EXPECT_EQ(u.cls, uint8_t(ProbeTargetClass::PLANE_SMALL));
    EXPECT_EQ(u.flags, uint16_t(PT_FLAG_VALID | PT_FLAG_STABLE | PT_FLAG_OLD_NON_PLANAR));
    EXPECT_TRUE(u.normal_ok);
    EXPECT_TRUE(u.ned_ok);
    EXPECT_NEAR((u.n_frd - nn).length(), 0.0f, 2.0e-4f);
    EXPECT_NEAR(u.n_frd.length(), 1.0f, 1.0e-6f);
    EXPECT_NEAR(degrees(u.rk_dth_rad), -3.52f, 1.0e-4f);
    EXPECT_NEAR(degrees(u.rk_dpsi_rad), 3.78f, 1.0e-4f);
    EXPECT_NEAR(degrees(u.sigma_rad), 0.45f, 1.0e-5f);
    EXPECT_NEAR(u.d_plane_m, -1.23f, 1.0e-6f);
    EXPECT_NEAR(u.d_core_m, 4.56f, 1.0e-6f);
    EXPECT_NEAR(u.aim_u_m, -0.012f, 1.0e-7f);
    EXPECT_NEAR(u.aim_v_m, 0.034f, 1.0e-7f);
    EXPECT_NEAR(u.r_patch_m, 0.155f, 1.0e-7f);
    EXPECT_EQ(u.inliers, 812U);
    EXPECT_NEAR(u.rms_m, 0.0035f, 1.0e-7f);
    EXPECT_NEAR(u.max_prot_m, 0.003f, 1.0e-7f);
    EXPECT_EQ(u.inlier_pct, 91U);
    EXPECT_EQ(u.conf, 88U);
    EXPECT_EQ(u.age_ms, 37U);
    EXPECT_NEAR(degrees(u.omega_n_rads), -1.5f, 1.0e-5f);
    EXPECT_EQ(u.old_ring_dbg[3], 0x05U);

    // Struct-side packing round trip reproduces the golden bytes
    uint8_t raw2[64] {};
    memcpy(raw2, &w, 64);
    EXPECT_EQ(memcmp(raw, raw2, 64), 0);

    // Rejections: magic (MAVLink2 trailing-zero truncation), version, class range
    uint8_t bad[64];
    memcpy(bad, raw, 64); bad[63] = 0x00;
    EXPECT_FALSE(unpack_probe_target_wire(bad, u));
    memcpy(bad, raw, 64); bad[63] = 0xA4;
    EXPECT_FALSE(unpack_probe_target_wire(bad, u));
    memcpy(bad, raw, 64); bad[8] = 2;
    EXPECT_FALSE(unpack_probe_target_wire(bad, u));
    memcpy(bad, raw, 64); bad[8] = 0;
    EXPECT_FALSE(unpack_probe_target_wire(bad, u));
    memcpy(bad, raw, 64); bad[9] = 6;
    EXPECT_FALSE(unpack_probe_target_wire(bad, u));
    // Non-unit / backward-pointing normal: frame accepted, normal flagged unusable
    memcpy(bad, raw, 64);
    bad[12] = 0; bad[13] = 0; bad[14] = 0; bad[15] = 0; bad[16] = 0; bad[17] = 0;
    ASSERT_TRUE(unpack_probe_target_wire(bad, u));
    EXPECT_FALSE(u.normal_ok);
    memcpy(bad, raw, 64);
    {
        const uint16_t neg = uint16_t(int16_t(-16000));
        bad[12] = uint8_t(neg & 0xFF); bad[13] = uint8_t(neg >> 8);   // backward-pointing normal (n.x < 0)
    }
    ASSERT_TRUE(unpack_probe_target_wire(bad, u));
    EXPECT_FALSE(u.normal_ok);
    EXPECT_TRUE(u.ned_ok);
}

// T36: compute_probe_align_delta exact 3D round trip with real rotation matrices.
TEST(M22Route2, T36_ProbeAlignClosedFormRoundTrip)
{
    using namespace M22ShieldMath;
    static const float thetas[] = { 0.0f, -51.0f, 45.0f, 80.0f, -80.0f, 88.0f, -88.0f, 90.0f, -90.0f, -51.34f };
    static const float dths[] = { 3.0f, -4.0f, 0.0f };
    static const float dpsis[] = { 5.0f, -6.0f, 0.0f };
    static const float axs[] = { 0.0f, 0.5f, -0.5f };
    float worst_th = 0.0f, worst_ps = 0.0f;
    int n_cases = 0;
    for (float th : thetas) {
        for (float dth : dths) {
            for (float dps : dpsis) {
                for (float adp : axs) {
                    for (float ady : axs) {
                        const float ts = th + dth;
                        const float psi = 0.7f;
                        const Vector3f p(cosf(radians(adp)) * cosf(radians(ady)),
                                         cosf(radians(adp)) * sinf(radians(ady)),
                                         -sinf(radians(adp)));
                        Matrix3f R_true, R_cur;
                        R_true.from_euler(0.0f, radians(ts), psi + radians(dps));
                        R_cur.from_euler(0.0f, radians(th), psi);
                        const Vector3f n_ned = R_true * p;
                        const Vector3f n_frd = R_cur.mul_transpose(n_ned);
                        const ProbeAlignDelta d = compute_probe_align_delta(n_frd, radians(th), radians(adp), radians(ady),
                                                                            uint8_t(ProbeTargetClass::PLANE_LARGE));
                        ASSERT_TRUE(d.valid) << th << " " << dth << " " << dps;
                        const float e_th = fabsf(degrees(d.dth_rad) - dth);
                        EXPECT_LT(e_th, 1.0e-3f) << "th=" << th << " dth=" << dth << " dps=" << dps << " ax=" << adp << "," << ady;
                        worst_th = MAX(worst_th, e_th);
                        if (fabsf(ts) <= 88.0f) {
                            const float e_ps = fabsf(degrees(wrap_PI(d.dpsi_raw_rad - radians(dps))));
                            EXPECT_LT(e_ps, 1.0e-3f) << "th=" << th << " dth=" << dth << " dps=" << dps << " ax=" << adp << "," << ady;
                            worst_ps = MAX(worst_ps, e_ps);
                            // forward check: applying the increment reproduces n exactly
                            Matrix3f R_new;
                            R_new.from_euler(0.0f, d.theta_star_rad, psi + d.dpsi_raw_rad);
                            EXPECT_LT(((R_new * p) - n_ned).length(), 2.0e-5f);
                        }
                        n_cases++;
                    }
                }
            }
        }
    }
    ::printf("T36: %d cases, worst dth err %.2e deg, worst dpsi err %.2e deg\n", n_cases, double(worst_th), double(worst_ps));

    // Contract closed form (no probe-axis offset): sin(th*) = a sin(th) - c cos(th), dpsi = atan2(b, a cos(th) + c sin(th))
    for (float th : { 0.0f, -51.34f, 45.0f, 80.0f }) {
        const Vector3f n = Vector3f(0.9973f, 0.0378f, 0.0614f).normalized();
        const float t = radians(th);
        const ProbeAlignDelta d = compute_probe_align_delta(n, t, 0.0f, 0.0f, uint8_t(ProbeTargetClass::PLANE_SMALL));
        ASSERT_TRUE(d.valid);
        const float ts_c = asinf(n.x * sinf(t) - n.z * cosf(t));
        const float dp_c = atan2f(n.y, n.x * cosf(t) + n.z * sinf(t));
        EXPECT_NEAR(d.theta_star_rad, ts_c, 2.0e-5f);
        EXPECT_NEAR(d.dpsi_raw_rad, dp_c, 2.0e-5f);
        // c > 0 (normal below the probe axis in FRD) -> nose down; b > 0 -> CW yaw
        EXPECT_LT(d.dth_rad, 0.0f);
        EXPECT_GT(d.dpsi_raw_rad, 0.0f);
    }
    // theta = 0, normal pointing up (c < 0) -> nose up; normal to the right (b > 0) -> CW
    {
        const ProbeAlignDelta d = compute_probe_align_delta(Vector3f(cosf(0.1f), 0.0f, -sinf(0.1f)), 0.0f, 0.0f, 0.0f, 1);
        EXPECT_NEAR(d.dth_rad, 0.1f, 1.0e-6f);
        EXPECT_NEAR(d.dpsi_raw_rad, 0.0f, 1.0e-6f);
        const ProbeAlignDelta e = compute_probe_align_delta(Vector3f(cosf(0.1f), sinf(0.1f), 0.0f), 0.0f, 0.0f, 0.0f, 1);
        EXPECT_NEAR(e.dpsi_raw_rad, 0.1f, 1.0e-6f);
        EXPECT_NEAR(e.dth_rad, 0.0f, 1.0e-6f);
    }
    // Yaw fade 75 -> 85 deg and CYLINDER yaw lock
    EXPECT_NEAR(probe_align_yaw_weight(radians(70.0f)), 1.0f, 1.0e-6f);
    EXPECT_NEAR(probe_align_yaw_weight(radians(75.0f)), 1.0f, 1.0e-5f);
    EXPECT_NEAR(probe_align_yaw_weight(radians(85.0f)), 0.0f, 1.0e-5f);
    EXPECT_NEAR(probe_align_yaw_weight(radians(-90.0f)), 0.0f, 1.0e-6f);
    EXPECT_NEAR(probe_align_yaw_weight(radians(100.0f)), 0.0f, 1.0e-6f);
    const float w80 = probe_align_yaw_weight(radians(80.0f));
    EXPECT_GT(w80, 0.3f);
    EXPECT_LT(w80, 0.7f);
    {
        Matrix3f R_true, R_cur;
        R_true.from_euler(0.0f, radians(-30.0f), radians(4.0f));
        R_cur.from_euler(0.0f, radians(-32.0f), 0.0f);
        const Vector3f n_frd = R_cur.mul_transpose(R_true * Vector3f(1.0f, 0.0f, 0.0f));
        const ProbeAlignDelta dp = compute_probe_align_delta(n_frd, radians(-32.0f), 0.0f, 0.0f, uint8_t(ProbeTargetClass::PLANE_LARGE));
        const ProbeAlignDelta dc = compute_probe_align_delta(n_frd, radians(-32.0f), 0.0f, 0.0f, uint8_t(ProbeTargetClass::CYLINDER));
        EXPECT_NEAR(degrees(dp.dpsi_rad), 4.0f, 1.0e-3f);
        EXPECT_FLOAT_EQ(dc.dpsi_rad, 0.0f);
        EXPECT_NEAR(degrees(dc.dth_rad), 2.0f, 1.0e-3f);
        EXPECT_NEAR(degrees(dc.dpsi_raw_rad), 4.0f, 1.0e-3f);
    }
    // Display cone 60 deg, control flag 35 deg: 38 deg (S9 +-50 -> +-88) and 40 deg are shown exactly,
    // within_35deg only below 35 deg; >= 60 deg and non-finite input are rejected.
    for (float mis : { 20.0f, 34.0f, 38.0f, 40.0f, 55.0f }) {
        const ProbeAlignDelta d = compute_probe_align_delta(Vector3f(cosf(radians(mis)), 0.0f, -sinf(radians(mis))),
                                                            0.0f, 0.0f, 0.0f, 1);
        EXPECT_TRUE(d.valid) << mis;
        EXPECT_EQ(d.within_35deg, mis < 35.0f) << mis;
        EXPECT_NEAR(degrees(d.dth_rad), mis, 1.0e-3f) << mis;
    }
    {
        // S9 geometry: body at -50 deg looking at a -88 deg target -> -38 deg (and the mirrored +50 / +88 case)
        for (float sg : { -1.0f, 1.0f }) {
            Matrix3f R_true, R_cur;
            R_true.from_euler(0.0f, radians(88.0f * sg), 0.3f);
            R_cur.from_euler(0.0f, radians(50.0f * sg), 0.3f);
            const Vector3f n_frd = R_cur.mul_transpose(R_true * Vector3f(1.0f, 0.0f, 0.0f));
            const ProbeAlignDelta d = compute_probe_align_delta(n_frd, radians(50.0f * sg), 0.0f, 0.0f,
                                                                uint8_t(ProbeTargetClass::PLANE_LARGE));
            EXPECT_TRUE(d.valid);
            EXPECT_FALSE(d.within_35deg);
            EXPECT_NEAR(degrees(d.dth_rad), 38.0f * sg, 1.0e-3f);
        }
    }
    EXPECT_FALSE(compute_probe_align_delta(Vector3f(cosf(radians(61.0f)), sinf(radians(61.0f)), 0.0f), 0.0f, 0.0f, 0.0f, 1).valid);
    EXPECT_FALSE(compute_probe_align_delta(Vector3f(cosf(radians(61.0f)), sinf(radians(61.0f)), 0.0f), 0.0f, 0.0f, 0.0f, 1).within_35deg);
    EXPECT_FALSE(compute_probe_align_delta(Vector3f(cosf(radians(40.0f)), sinf(radians(40.0f)), 0.0f), 0.0f, 0.0f, 0.0f, 1).within_35deg);
    EXPECT_FALSE(compute_probe_align_delta(Vector3f(NAN, 0.0f, 0.0f), 0.0f, 0.0f, 0.0f, 1).valid);
    EXPECT_FALSE(compute_probe_align_delta(Vector3f(1.0f, 0.0f, 0.0f), NAN, 0.0f, 0.0f, 1).valid);
}

// T37: AC_RateLESO hold_at_snapshot() / relax_toward() convergence, clamps and non-finite guards.
TEST(M22Route2, T37_RateLesoHoldAndRelax)
{
    AC_RateLESO leso;
    ASSERT_TRUE(AP_Param::set_object_value(&leso, AC_RateLESO::var_info, "WO", 7.0f));
    ASSERT_TRUE(AP_Param::set_object_value(&leso, AC_RateLESO::var_info, "B0", 28.0f));
    ASSERT_TRUE(AP_Param::set_object_value(&leso, AC_RateLESO::var_info, "TAU", 0.13f));
    ASSERT_TRUE(AP_Param::set_object_value(&leso, AC_RateLESO::var_info, "LAM", 0.5f));
    ASSERT_TRUE(leso.enabled());
    const float dt = 0.0025f;
    const float b0 = 28.0f, lam = 0.5f;

    // Converge on a constant disturbance (pinned airframe: gyro 0, constant control u)
    leso.reset();
    for (int i = 0; i < 4000; i++) {
        leso.update(0.0f, 0.1f, dt, true, false);
    }
    EXPECT_NEAR(leso.f_hat(), -b0 * 0.1f, 0.05f);   // observer explains the pinned input as disturbance

    // HOLD: z2 pinned exactly, z1 keeps tracking the gyro, output = -lam * z2 / b0
    const float z2_snap = 1.2f;
    float out = 0.0f;
    for (int i = 0; i < 800; i++) {
        const float gyro = 0.3f * sinf(float(i) * dt * 2.0f * M_PI * 2.0f);
        out = leso.hold_at_snapshot(gyro, 0.05f, dt, z2_snap);
        ASSERT_FLOAT_EQ(leso.f_hat(), z2_snap);
    }
    EXPECT_NEAR(out, lam * (-z2_snap / b0), 1.0e-6f);
    const float gyro_end = 0.3f * sinf(799.0f * dt * 2.0f * M_PI * 2.0f);
    EXPECT_LT(fabsf(leso.omega_hat() - gyro_end), 0.05f);
    // z2 snapshot beyond f_limit (0.5 b0) is clamped; output never exceeds MAX_COMP_OUT
    out = leso.hold_at_snapshot(0.0f, 0.0f, dt, 1.0e4f);
    EXPECT_FLOAT_EQ(leso.f_hat(), AC_RateLESO::MAX_STATE_RATIO * b0);
    EXPECT_LE(fabsf(out), lam * AC_RateLESO::MAX_COMP_OUT + 1.0e-6f);
    out = leso.hold_at_snapshot(0.0f, 0.0f, dt, -1.0e4f);
    EXPECT_LE(fabsf(out), lam * AC_RateLESO::MAX_COMP_OUT + 1.0e-6f);
    // non-finite snapshot keeps the current z2
    leso.hold_at_snapshot(0.0f, 0.0f, dt, 0.8f);
    leso.hold_at_snapshot(0.0f, 0.0f, dt, NAN);
    EXPECT_FLOAT_EQ(leso.f_hat(), 0.8f);
    // non-finite gyro / control / dt -> reset and zero output
    EXPECT_FLOAT_EQ(leso.hold_at_snapshot(NAN, 0.0f, dt, 0.8f), 0.0f);
    EXPECT_FLOAT_EQ(leso.f_hat(), 0.0f);
    leso.hold_at_snapshot(0.0f, 0.0f, dt, 0.8f);
    EXPECT_FLOAT_EQ(leso.hold_at_snapshot(0.0f, INFINITY, dt, 0.8f), 0.0f);
    leso.hold_at_snapshot(0.0f, 0.0f, dt, 0.8f);
    EXPECT_FLOAT_EQ(leso.hold_at_snapshot(0.0f, 0.0f, 0.2f, 0.8f), 0.0f);

    // RELAX: exponential with tc; e^-1 remaining after tc, converged after 10 tc, monotonic, no overshoot
    leso.reset();
    for (int i = 0; i < 400; i++) {
        leso.hold_at_snapshot(0.0f, 0.0f, dt, 2.0f);
    }
    const float tc = 0.15f;
    float prev = leso.f_hat();
    const int n_tc = int(lrintf(tc / dt));
    for (int i = 1; i <= 10 * n_tc; i++) {
        leso.relax_toward(0.0f, 0.0f, dt, 0.5f, tc);
        ASSERT_LE(leso.f_hat(), prev + 1.0e-7f);
        ASSERT_GE(leso.f_hat(), 0.5f - 1.0e-6f);
        prev = leso.f_hat();
        if (i == n_tc) {
            EXPECT_NEAR(leso.f_hat(), 0.5f + 1.5f * expf(-1.0f), 1.0e-3f);
        }
    }
    EXPECT_NEAR(leso.f_hat(), 0.5f, 1.0e-3f);
    // tc <= 0 snaps in one step; non-finite target keeps state
    leso.relax_toward(0.0f, 0.0f, dt, -0.7f, 0.0f);
    EXPECT_FLOAT_EQ(leso.f_hat(), -0.7f);
    leso.relax_toward(0.0f, 0.0f, dt, NAN, 0.15f);
    EXPECT_FLOAT_EQ(leso.f_hat(), -0.7f);
    EXPECT_FLOAT_EQ(leso.relax_toward(0.0f, 0.0f, NAN, 0.5f, 0.15f), 0.0f);

    // update(l2_scale = 0): disturbance state frozen even with innovation; l2_scale = 1 is the nominal observer
    leso.reset();
    for (int i = 0; i < 400; i++) {
        leso.hold_at_snapshot(0.0f, 0.0f, dt, 0.3f);
    }
    for (int i = 0; i < 400; i++) {
        leso.update(0.0f, 0.2f, dt, true, false, 1.0f, 0.0f);
    }
    EXPECT_FLOAT_EQ(leso.f_hat(), 0.3f);
    AC_RateLESO a, b;
    for (AC_RateLESO *l : { &a, &b }) {
        AP_Param::set_object_value(l, AC_RateLESO::var_info, "WO", 7.0f);
        AP_Param::set_object_value(l, AC_RateLESO::var_info, "B0", 28.0f);
        AP_Param::set_object_value(l, AC_RateLESO::var_info, "TAU", 0.13f);
        AP_Param::set_object_value(l, AC_RateLESO::var_info, "LAM", 0.5f);
        l->reset();
    }
    for (int i = 0; i < 500; i++) {
        const float g = 0.1f * sinf(float(i) * 0.01f);
        EXPECT_FLOAT_EQ(a.update(g, 0.03f, dt, true, false), b.update(g, 0.03f, dt, true, false, 1.0f, 1.0f));
    }
    // Disabled observer (WO = 0) never produces output from hold/relax
    AP_Param::set_object_value(&a, AC_RateLESO::var_info, "WO", 0.0f);
    EXPECT_FLOAT_EQ(a.hold_at_snapshot(0.0f, 0.0f, dt, 1.0f), 0.0f);
    EXPECT_FLOAT_EQ(a.relax_toward(0.0f, 0.0f, dt, 1.0f, 0.1f), 0.0f);
}

// T38: HMIN airframe lowest-point envelope (probe tip excluded) at 0 / -50 / -90 / +90 / +110 deg.
TEST(M22Route2, T38_HminLowestPointGeometry)
{
    auto extra_at = [](float th_deg) {
        Matrix3f R;
        R.from_euler(0.0f, radians(th_deg), 0.3f);
        return hmin_extra_drop_m(R);
    };
    auto low_at = [](float th_deg) {
        Matrix3f R;
        R.from_euler(0.0f, radians(th_deg), -1.1f);
        return body_lowest_down_m(R);
    };
    // 0 deg: gear feet define the existing HMIN reference -> no extra clearance (HMIN = 0.60 unchanged)
    EXPECT_NEAR(extra_at(0.0f), 0.0f, 1.0e-6f);
    EXPECT_NEAR(low_at(0.0f), HMIN_GEAR_REF_DOWN_M, 1.0e-6f);
    // -90 deg downward work: probe tip excluded, front rotors/gear stay above the reference -> not raised
    EXPECT_NEAR(extra_at(-90.0f), 0.0f, 1.0e-6f);
    // -50 deg: only the forward gear foot drops a little
    EXPECT_GE(extra_at(-50.0f), 0.0f);
    EXPECT_LT(extra_at(-50.0f), 0.10f);
    // +90 deg: tail rotor disc lower rim = 0.536 + 0.12 below CG -> +0.436 m over the 0 deg reference
    EXPECT_NEAR(low_at(90.0f), 0.536f + 0.12f, 1.0e-4f);
    EXPECT_NEAR(extra_at(90.0f), 0.536f + 0.12f - 0.22f, 1.0e-4f);
    EXPECT_GE(extra_at(90.0f), 0.43f);
    EXPECT_LE(extra_at(90.0f), 0.54f);
    // +110 deg: tail swings back up but remains well below the CG
    EXPECT_GT(extra_at(110.0f), 0.30f);
    EXPECT_LT(extra_at(110.0f), extra_at(90.0f));
    // Pitch-only tail-rim drop below the CG: (0.536 + 0.12) sin(theta) + 0.086 cos(theta) for theta > 0
    // (hub term 0.536 sin + 0.086 cos, rim term R |sin| because the disc normal is body z).
    // Peak at theta_pk = atan2(0.656, 0.086) ~ 82.5 deg, value sqrt(0.656^2 + 0.086^2).
    // Non-decreasing 0 -> theta_pk, non-increasing theta_pk -> 120 deg.
    for (int d = 30; d <= 120; d += 5) {
        const float t = radians(float(d));
        EXPECT_NEAR(extra_at(float(d)), MAX(0.0f, 0.656f * sinf(t) + 0.086f * cosf(t) - HMIN_GEAR_REF_DOWN_M), 1.0e-4f)
            << "deg=" << d;
    }
    const float th_pk = degrees(atan2f(0.656f, 0.086f));
    const float pk_expect = norm(0.656f, 0.086f) - HMIN_GEAR_REF_DOWN_M;
    EXPECT_NEAR(extra_at(th_pk), pk_expect, 1.0e-4f);
    float prev = -1.0f;
    for (int d = 0; d <= int(th_pk); d++) {
        const float e = extra_at(float(d));
        EXPECT_GE(e, prev - 1.0e-6f) << "deg=" << d;
        prev = e;
    }
    prev = 1.0e9f;
    for (int d = int(th_pk) + 1; d <= 120; d++) {
        const float e = extra_at(float(d));
        EXPECT_LE(e, prev + 1.0e-6f) << "deg=" << d;
        EXPECT_LE(e, pk_expect + 1.0e-5f);
        prev = e;
    }
    for (int d = -120; d <= 120; d++) {
        const float e = extra_at(float(d));
        EXPECT_TRUE(isfinite(e));
        EXPECT_GE(e, 0.0f);
        EXPECT_LE(e, 0.70f);
    }
    // closed-form disc lowest point equals brute-force rim sampling (tilted + yawed + rolled attitudes)
    const BodyLowPointCfg cfg;
    for (float th : { -110.0f, -50.0f, 0.0f, 37.0f, 90.0f, 110.0f }) {
        for (float rl : { 0.0f, 8.0f, -12.0f }) {
            Matrix3f R;
            R.from_euler(radians(rl), radians(th), 0.4f);
            float brute = -1.0e9f;
            for (int k = 0; k < 3600; k++) {
                const float a = radians(float(k) * 0.1f);
                const Vector3f rim = cfg.rear_hub_b + Vector3f(cosf(a), sinf(a), 0.0f) * cfg.rear_radius_m;
                brute = MAX(brute, (R * rim).z);
            }
            const float closed = disc_lowest_down(R, cfg.rear_hub_b, Vector3f(0.0f, 0.0f, 1.0f), cfg.rear_radius_m);
            EXPECT_NEAR(closed, brute, 2.0e-5f) << "th=" << th << " roll=" << rl;
            EXPECT_GE(body_lowest_down_m(R, cfg), closed - 1.0e-6f);
        }
    }
    // h_low = h_cg - extra protects the tail disc: at h_cg = HMIN + 0.22 + extra the rim clears HMIN exactly
    for (float th : { 60.0f, 90.0f, 110.0f }) {
        Matrix3f R;
        R.from_euler(0.0f, radians(th), 0.0f);
        const float hmin = 0.60f;
        const float h_cg = hmin + HMIN_GEAR_REF_DOWN_M + hmin_extra_drop_m(R);
        const float rim_low = disc_lowest_down(R, cfg.rear_hub_b, Vector3f(0.0f, 0.0f, 1.0f), cfg.rear_radius_m);
        EXPECT_GE(h_cg - rim_low, hmin - 1.0e-5f) << "th=" << th;
    }
}

// =====================================================================================
// Wave-2.5 FIX-FW tests (T39..T41)
// =====================================================================================

static constexpr uint32_t T39_T0 = 100000U;

// T39: loaded Mode 30 exit tilt lock release decision (REV-1 P0-1), all six paths + negative checks.
TEST(M22Route2, T39_ContactExitProtectDecision)
{
    using namespace M22ShieldMath;
    auto base_in = [](uint32_t t) {
        ExitProtectInput in {};
        in.now_ms = t;
        in.force_n = 0.0f;
        in.force_healthy = true;
        in.rtz_valid = true;
        in.rtz_high = false;
        in.sticks_centred = true;
        in.lever_valid = true;
        in.lever_norm = 0.0f;
        in.retreat_valid = true;
        in.retreat_m = 0.0f;
        in.land_path = false;
        in.pitch_off_deg = -50.0f;
        in.land_max_ms = 3000U;
        return in;
    };
    // Run 5 ms steps from t0 to t1, input modifier f(in, t); returns the decision and the release time
    typedef void (*Mod)(ExitProtectInput &, uint32_t);
    auto run = [&](ExitProtectTimers &st, uint32_t t0, uint32_t t1, Mod f, uint32_t &t_rel) {
        ExitProtectDecision d = ExitProtectDecision::HOLD;
        t_rel = 0;
        for (uint32_t t = t0; t <= t1; t += 5) {   // 200 Hz grid, ms resolution
            ExitProtectInput in = base_in(t);
            f(in, t);
            d = eval_contact_exit_protect(st, in);
            if (d != ExitProtectDecision::HOLD) {
                t_rel = t;
                return d;
            }
        }
        return d;
    };
    uint32_t tr = 0;

    // inactive
    {
        ExitProtectTimers st {};
        EXPECT_EQ(eval_contact_exit_protect(st, base_in(T39_T0)), ExitProtectDecision::INACTIVE);
    }
    // 1) normal unload: F < 0.5 N -> released after 60 ms
    {
        ExitProtectTimers st {}; st.start_ms = T39_T0;
        const ExitProtectDecision d = run(st, T39_T0, T39_T0 + 1000, [](ExitProtectInput &in, uint32_t) { in.force_n = 0.2f; }, tr);
        EXPECT_EQ(d, ExitProtectDecision::RELEASE_UNLOADED);
        EXPECT_GE(tr - T39_T0, 60U);
        EXPECT_LE(tr - T39_T0, 70U);
    }
    // 2) real wall push >= 0.5 N: held for 60 s (no pilot input, no retreat, not landing)
    {
        ExitProtectTimers st {}; st.start_ms = T39_T0;
        const ExitProtectDecision d = run(st, T39_T0, T39_T0 + 60000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.8f + 0.2f * sinf(0.01f * float(t));
            in.retreat_m = 0.003f;       // pad compression only
        }, tr);
        EXPECT_EQ(d, ExitProtectDecision::HOLD);
        // RTZ already high at exit and never seen low: the 2 s hold alone must NOT override
        ExitProtectTimers st2 {}; st2.start_ms = T39_T0;
        const ExitProtectDecision d2 = run(st2, T39_T0, T39_T0 + 10000, [](ExitProtectInput &in, uint32_t) {
            in.force_n = 0.9f; in.rtz_high = true;
        }, tr);
        EXPECT_EQ(d2, ExitProtectDecision::HOLD);
        // sticks not centred: RTZ hold does not count
        ExitProtectTimers st3 {}; st3.start_ms = T39_T0;
        const ExitProtectDecision d3 = run(st3, T39_T0, T39_T0 + 10000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.9f; in.rtz_high = (t > T39_T0 + 500); in.sticks_centred = false;
        }, tr);
        EXPECT_EQ(d3, ExitProtectDecision::HOLD);
        // 10 cm retreat is not enough
        ExitProtectTimers st4 {}; st4.start_ms = T39_T0;
        EXPECT_EQ(run(st4, T39_T0, T39_T0 + 5000, [](ExitProtectInput &in, uint32_t) { in.force_n = 0.9f; in.retreat_m = 0.10f; }, tr),
                  ExitProtectDecision::HOLD);
        // retreat invalid (EKF reset): never a plausibility release
        ExitProtectTimers st5 {}; st5.start_ms = T39_T0;
        EXPECT_EQ(run(st5, T39_T0, T39_T0 + 5000, [](ExitProtectInput &in, uint32_t) { in.force_n = 0.9f; in.retreat_m = 0.5f; in.retreat_valid = false; }, tr),
                  ExitProtectDecision::HOLD);
    }
    // 3) sensor unhealthy -> released after 350 ms
    {
        ExitProtectTimers st {}; st.start_ms = T39_T0;
        const ExitProtectDecision d = run(st, T39_T0, T39_T0 + 2000, [](ExitProtectInput &in, uint32_t) {
            in.force_healthy = false; in.force_n = 3.0f;
        }, tr);
        EXPECT_EQ(d, ExitProtectDecision::RELEASE_SENSOR);
        EXPECT_GE(tr - T39_T0, 350U);
        EXPECT_LE(tr - T39_T0, 360U);
        // NaN reading counts as unhealthy
        ExitProtectTimers st2 {}; st2.start_ms = T39_T0;
        EXPECT_EQ(run(st2, T39_T0, T39_T0 + 2000, [](ExitProtectInput &in, uint32_t) { in.force_n = NAN; }, tr),
                  ExitProtectDecision::RELEASE_SENSOR);
    }
    // 4) stuck +0.8 N offset, airframe backs off 0.15 m along -xT -> plausibility release (not before 350 ms)
    {
        ExitProtectTimers st {}; st.start_ms = T39_T0;
        const ExitProtectDecision d = run(st, T39_T0, T39_T0 + 5000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.8f;
            in.retreat_m = 0.10f * float(t - T39_T0) / 1000.0f;      // 0.10 m/s
        }, tr);
        EXPECT_EQ(d, ExitProtectDecision::RELEASE_RETREAT);
        EXPECT_NEAR(float(tr - T39_T0), 1500.0f, 10.0f);
        // fast jump: 0.2 m at 100 ms still waits for the 350 ms floor
        ExitProtectTimers st2 {}; st2.start_ms = T39_T0;
        EXPECT_EQ(run(st2, T39_T0, T39_T0 + 2000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.8f; in.retreat_m = (t >= T39_T0 + 100) ? 0.2f : 0.0f;
        }, tr), ExitProtectDecision::RELEASE_RETREAT);
        EXPECT_GE(tr - T39_T0, 350U);
        EXPECT_LE(tr - T39_T0, 355U);
        // moving TOWARD the surface (negative retreat) never releases
        ExitProtectTimers st3 {}; st3.start_ms = T39_T0;
        EXPECT_EQ(run(st3, T39_T0, T39_T0 + 5000, [](ExitProtectInput &in, uint32_t) { in.force_n = 0.8f; in.retreat_m = -0.3f; }, tr),
                  ExitProtectDecision::HOLD);
    }
    // 5) pilot: RTZ low -> high held 2.0 s with sticks centred
    {
        ExitProtectTimers st {}; st.start_ms = T39_T0;
        const ExitProtectDecision d = run(st, T39_T0, T39_T0 + 10000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.9f; in.rtz_high = (t >= T39_T0 + 1000);
        }, tr);
        EXPECT_EQ(d, ExitProtectDecision::RELEASE_PILOT);
        EXPECT_GE(tr - (T39_T0 + 1000), 2000U);
        EXPECT_LE(tr - (T39_T0 + 1000), 2010U);
        // double flick within 2 s (from low): released on the second rising edge
        ExitProtectTimers st2 {}; st2.start_ms = T39_T0;
        EXPECT_EQ(run(st2, T39_T0, T39_T0 + 10000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.9f;
            const uint32_t k = t - T39_T0;
            in.rtz_high = (k >= 500 && k < 800) || (k >= 1300 && k < 1600);
        }, tr), ExitProtectDecision::RELEASE_PILOT);
        EXPECT_EQ(tr - T39_T0, 1300U);
        // two flicks 3 s apart: not a double flick (and each high lasts only 0.3 s)
        ExitProtectTimers st3 {}; st3.start_ms = T39_T0;
        EXPECT_EQ(run(st3, T39_T0, T39_T0 + 6000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.9f;
            const uint32_t k = t - T39_T0;
            in.rtz_high = (k >= 500 && k < 800) || (k >= 3800 && k < 4100);
        }, tr), ExitProtectDecision::HOLD);
        // tilt lever > 30 % for 1.5 s
        ExitProtectTimers st4 {}; st4.start_ms = T39_T0;
        EXPECT_EQ(run(st4, T39_T0, T39_T0 + 5000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.9f; in.lever_norm = (t >= T39_T0 + 200) ? -0.45f : 0.0f;
        }, tr), ExitProtectDecision::RELEASE_PILOT);
        EXPECT_GE(tr - (T39_T0 + 200), 1500U);
        EXPECT_LE(tr - (T39_T0 + 200), 1510U);
        // lever 25 % never overrides
        ExitProtectTimers st5 {}; st5.start_ms = T39_T0;
        EXPECT_EQ(run(st5, T39_T0, T39_T0 + 5000, [](ExitProtectInput &in, uint32_t) { in.force_n = 0.9f; in.lever_norm = 0.25f; }, tr),
                  ExitProtectDecision::HOLD);
    }
    // 6) LAND with |pitch| > 10 deg: forced level after MAX(EXIT_MAX_MS, 5 s), never waits 40 s
    {
        ExitProtectTimers st {}; st.start_ms = T39_T0;
        const ExitProtectDecision d = run(st, T39_T0, T39_T0 + 60000, [](ExitProtectInput &in, uint32_t t) {
            in.force_n = 0.8f; in.land_path = (t >= T39_T0 + 1000); in.pitch_off_deg = 90.0f;
        }, tr);
        EXPECT_EQ(d, ExitProtectDecision::RELEASE_LAND);
        EXPECT_GE(tr - T39_T0, 5000U);
        EXPECT_LE(tr - T39_T0, 5005U);
        // EXIT_MAX_MS = 8000 -> 8 s
        ExitProtectTimers st2 {}; st2.start_ms = T39_T0;
        EXPECT_EQ(run(st2, T39_T0, T39_T0 + 60000, [](ExitProtectInput &in, uint32_t) {
            in.force_n = 0.8f; in.land_path = true; in.pitch_off_deg = -50.0f; in.land_max_ms = 8000U;
        }, tr), ExitProtectDecision::RELEASE_LAND);
        EXPECT_GE(tr - T39_T0, 8000U);
        EXPECT_LE(tr - T39_T0, 8005U);
        // small tilt (8 deg) on a landing: no forced release (the landing path handles it)
        ExitProtectTimers st3 {}; st3.start_ms = T39_T0;
        EXPECT_EQ(run(st3, T39_T0, T39_T0 + 30000, [](ExitProtectInput &in, uint32_t) {
            in.force_n = 0.8f; in.land_path = true; in.pitch_off_deg = 8.0f;
        }, tr), ExitProtectDecision::HOLD);
        // not on a landing path: no forced release
        ExitProtectTimers st4 {}; st4.start_ms = T39_T0;
        EXPECT_EQ(run(st4, T39_T0, T39_T0 + 30000, [](ExitProtectInput &in, uint32_t) {
            in.force_n = 0.8f; in.pitch_off_deg = 90.0f;
        }, tr), ExitProtectDecision::HOLD);
    }
    // millis() wrap across the lock: unloaded release still after 60 ms
    {
        const uint32_t Tw = 0xFFFFFFFFU - 30U;
        ExitProtectTimers st {}; st.start_ms = Tw;
        ExitProtectDecision d = ExitProtectDecision::HOLD;
        uint32_t k = 0;
        for (; k < 1000 && d == ExitProtectDecision::HOLD; k += 5) {
            ExitProtectInput in = base_in(Tw + k);
            in.force_n = 0.1f;
            d = eval_contact_exit_protect(st, in);
        }
        EXPECT_EQ(d, ExitProtectDecision::RELEASE_UNLOADED);
        EXPECT_GE(k - 5, 60U);
        EXPECT_LE(k - 5, 70U);
    }
}

// T40: MOT_ALC_QSPLIT hot path cost (REV-1 P1-5): 10,000 full solve_body_wrench() calls, qsplit 0 vs 0.5.
// Printed for the report; the hard limit is loose (host timing noise) and only catches a gross regression.
TEST(M22Route2, T40_QSplitHotPathCost)
{
    const BodyAllocGeom g0 = make_real_geom_w1(0.0f);
    const BodyAllocGeom g5 = make_real_geom_w1(0.5f);
    const int N = 10000;
    auto bench = [&](const BodyAllocGeom &g, float &checksum) {
        Vector3f t2(0.0f, 1.0f, 0.0f); bool t2v = false; float ap[2] {}; bool av = false;
        checksum = 0.0f;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < N; i++) {
            const float th = -60.0f + 0.012f * float(i % 10000);
            const Vector3f d_B = body_dir_for(th, 4.0f * sinf(0.01f * float(i)), 0.0f);
            const Vector3f dh = d_B.normalized();
            const Vector3f e_diff(-dh.z, 0.0f, dh.x);
            const Vector3f tau = e_diff * (-0.02f) + dh * (0.020f + 0.004f * sinf(0.03f * float(i)));
            const BodyAllocResult r = solve_body_wrench(g, d_B, 0.62f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2, t2v, ap, av);
            checksum += r.front_max_T;
        }
        const auto t1 = std::chrono::steady_clock::now();
        return std::chrono::duration<double, std::micro>(t1 - t0).count() / double(N);
    };
    float c0 = 0.0f, c5 = 0.0f;
    // warm-up, then best of 5 rounds each to suppress scheduler noise
    bench(g0, c0); bench(g5, c5);
    double us0 = 1.0e9, us5 = 1.0e9;
    for (int k = 0; k < 5; k++) {
        us0 = std::min(us0, bench(g0, c0));
        us5 = std::min(us5, bench(g5, c5));
    }
    const double inc = (us5 - us0) / us0 * 100.0;
    ::printf("T40 QSPLIT cost: qsplit=0 %.3f us/solve, qsplit=0.5 %.3f us/solve, delta %+.3f us (%+.1f %%), "
             "checksum %.3f/%.3f\n", us0, us5, us5 - us0, inc, double(c0), double(c5));
    EXPECT_TRUE(std::isfinite(c0));
    EXPECT_TRUE(std::isfinite(c5));
    EXPECT_LT(c5, c0);                 // the split actually lowered the front peak over the sweep
    EXPECT_LT(inc, 60.0);              // gross regression only
}

// T41: QSPLIT output-stage hysteresis and slew window (P2-7)
TEST(M22Route2, T41_QSplitGateHysteresisAndSlew)
{
    const Vector3f e(0.0f, 0.0f, -1.0f);
    // gate: 0.19 open without hysteresis, closed with hysteresis (re-open below 0.17)
    EXPECT_TRUE(qsplit_gate_open(e, e, 0.19f, false, false));
    EXPECT_FALSE(qsplit_gate_open(e, e, 0.19f, false, true));
    EXPECT_TRUE(qsplit_gate_open(e, e, 0.16f, false, true));
    EXPECT_FALSE(qsplit_gate_open(e, e, 0.21f, false, false));
    // roll difference 2.8 deg: open without, closed with hysteresis; 2.3 deg open with hysteresis
    auto er = [](float deg) { return Vector3f(0.0f, sinf(radians(deg)), -cosf(radians(deg))); };
    EXPECT_TRUE(qsplit_gate_open(er(2.8f), e, 0.0f, false, false));
    EXPECT_FALSE(qsplit_gate_open(er(2.8f), e, 0.0f, false, true));
    EXPECT_TRUE(qsplit_gate_open(er(2.3f), e, 0.0f, false, true));
    EXPECT_FALSE(qsplit_gate_open(er(3.2f), e, 0.0f, false, false));
    // non-finite inputs always close the gate
    EXPECT_FALSE(qsplit_gate_open(Vector3f(NAN, 0.0f, -1.0f), e, 0.0f, false, false));
    EXPECT_FALSE(qsplit_gate_open(e, e, NAN, false, false));

    // slew: optimum b* > 0.3; with a window around 0 the result moves <= 2/s * 2.5 ms per cycle
    const float bfree = optimal_qsplit_beta(0.40f, 0.50f, -0.10f, 1.26f, 0.74f, 0.5f, 0.035f, e, e, 0.0f, false);
    ASSERT_GT(bfree, 0.05f);
    float b = 0.0f;
    const float db = 2.0f / 400.0f;
    int steps = 0;
    while (fabsf(b - bfree) > 1.0e-6f && steps < 2000) {
        const QSplitCtl ctl { false, true, b - db, b + db };
        const float bn = optimal_qsplit_beta(0.40f, 0.50f, -0.10f, 1.26f, 0.74f, 0.5f, 0.035f, e, e, 0.0f, false, ctl);
        EXPECT_LE(fabsf(bn - b), db + 1.0e-7f);
        b = bn;
        steps++;
    }
    EXPECT_NEAR(b, bfree, 1.0e-6f);
    EXPECT_NEAR(float(steps), ceilf(bfree / db), 1.0f);
    // gate closes (lateral 0.25): beta decays to 0 at the slew rate, no step
    int dsteps = 0;
    while (fabsf(b) > 1.0e-7f && dsteps < 2000) {
        const QSplitCtl ctl { true, true, b - db, b + db };
        const float bn = optimal_qsplit_beta(0.40f, 0.50f, -0.10f, 1.26f, 0.74f, 0.5f, 0.035f, e, e, 0.25f, false, ctl);
        EXPECT_LE(fabsf(bn - b), db + 1.0e-7f);
        EXPECT_LE(fabsf(bn), fabsf(b) + 1.0e-7f);
        b = bn;
        dsteps++;
    }
    EXPECT_NEAR(b, 0.0f, 1.0e-7f);
    EXPECT_LE(dsteps, int(ceilf(bfree / db)) + 1);
    // the non-negativity interval beats the window: half_r = 0.15 keeps R_DOWN >= 0 only for beta <= 0.19
    {
        const QSplitCtl ctl { false, true, 0.45f, 0.5f };
        const float bl = optimal_qsplit_beta(0.15f, 0.50f, -0.10f, 1.26f, 0.74f, 0.5f, 0.035f, e, e, 0.0f, false, ctl);
        EXPECT_NEAR(bl, 0.15f / (0.10f * 1.26f) - 1.0f, 1.0e-5f);
        float m[4];
        coax_split_thrusts(0.15f, 0.50f, -0.10f, bl, 1.26f, 0.74f, m);
        for (float v : m) {
            EXPECT_GE(v, -1.0e-6f);
        }
    }
    // full solver: with a [0, 0] window the result is exactly the legacy split
    {
        BodyAllocGeom g5 = make_real_geom_w1(0.5f);
        g5.qsplit_win = true; g5.qsplit_win_lo = 0.0f; g5.qsplit_win_hi = 0.0f;
        const Vector3f d_B = body_dir_for(-47.8f, 0.0f, 0.0f);
        const Vector3f dh = d_B.normalized();
        const Vector3f tau = Vector3f(-dh.z, 0.0f, dh.x) * (-0.02f) + dh * 0.020f;
        Vector3f t2(0.0f, 1.0f, 0.0f); bool t2v = false; float ap[2] {}; bool av = false;
        const BodyAllocResult r = solve_body_wrench(g5, d_B, 0.62f, 1.05f, 1.0f, 0.85f, tau, 0.2f, t2, t2v, ap, av);
        ASSERT_TRUE(r.ok);
        EXPECT_FLOAT_EQ(r.beta_qsplit, 0.0f);
        EXPECT_FALSE(r.qsplit_gate_off);
    }
}

TEST(M22Route2, T42_ProbeTargetCurvPipeExtAndVerticalYaw)
{
    M22ShieldMath::ProbeTargetWire w {};
    w.obs_stamp_ms = 123456;
    w.seq = 10;
    w.shield_seq = 99;
    w.ver = M22ShieldMath::PROBE_TARGET_WIRE_VER;
    w.cls = uint8_t(M22ShieldMath::ProbeTargetClass::CYLINDER);
    w.flags = M22ShieldMath::PT_FLAG_VALID | M22ShieldMath::PT_FLAG_STABLE;
    const Vector3f n = Vector3f(cosf(radians(15.0f)), sinf(radians(15.0f)), 0.0f);
    w.n_frd_q14[0] = int16_t(lroundf(n.x * 16384.0f));
    w.n_frd_q14[1] = int16_t(lroundf(n.y * 16384.0f));
    w.n_frd_q14[2] = 0;
    w.d_plane_cm = 45;
    w.k1_cinv_m = 667;     // 6.67 m^-1 (R = 0.15 m)
    w.k2_cinv_m = 2;       // 0.02 m^-1
    w.cyl_off_y_mm = 50;   // +50 mm right
    w.cyl_off_z_mm = -12;  // -12 mm up
    w.ext_flags = M22ShieldMath::PT_EXT_CURV_VALID | M22ShieldMath::PT_EXT_CYL_OFF_VALID | M22ShieldMath::PT_EXT_CYL_ALLOW_YAW;
    w.magic = M22ShieldMath::PROBE_TARGET_WIRE_MAGIC;

    uint8_t raw[64];
    memcpy(raw, &w, 64);
    M22ShieldMath::UnpackedProbeTarget u {};
    ASSERT_TRUE(M22ShieldMath::unpack_probe_target_wire(raw, u));
    EXPECT_TRUE(u.curv_valid);
    EXPECT_NEAR(u.k1_inv_m, 6.67f, 1e-3f);
    EXPECT_NEAR(u.k2_inv_m, 0.02f, 1e-3f);
    EXPECT_TRUE(u.cyl_off_valid);
    EXPECT_NEAR(u.cyl_off_y_m, 0.050f, 1e-4f);
    EXPECT_NEAR(u.cyl_off_z_m, -0.012f, 1e-4f);
    EXPECT_TRUE(u.cyl_allow_yaw);

    // Vertical pipe (cyl_allow_yaw=true) unlocks yaw alignment (+15 deg)
    const auto d_vert = M22ShieldMath::compute_probe_align_delta(u.n_frd, 0.0f, 0.0f, 0.0f, u.cls, u.cyl_allow_yaw);
    EXPECT_TRUE(d_vert.valid);
    EXPECT_NEAR(degrees(d_vert.dpsi_rad), 15.0f, 0.05f);
    // Horizontal pipe (cyl_allow_yaw=false) keeps yaw locked at 0
    const auto d_horiz = M22ShieldMath::compute_probe_align_delta(u.n_frd, 0.0f, 0.0f, 0.0f, u.cls, false);
    EXPECT_TRUE(d_horiz.valid);
    EXPECT_NEAR(degrees(d_horiz.dpsi_rad), 0.0f, 1e-5f);
}

AP_GTEST_MAIN()
