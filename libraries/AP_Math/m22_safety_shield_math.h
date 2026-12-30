#pragma once

#include <AP_Math/AP_Math.h>
#include <stdint.h>
#include <string.h>

namespace M22ShieldMath {

// Flags bitmask (exact mirror of RK3588S m22_guard_core.hpp)
static constexpr uint16_t FLAG_GUARD_OK          = (1U << 0);
static constexpr uint16_t FLAG_LIO_OK            = (1U << 1);
static constexpr uint16_t FLAG_CLOUD_L_OK        = (1U << 2);
static constexpr uint16_t FLAG_CLOUD_R_OK        = (1U << 3);
static constexpr uint16_t FLAG_PROBE_PLANE_VALID = (1U << 4);
static constexpr uint16_t FLAG_PROBE_NON_PLANAR  = (1U << 5);
static constexpr uint16_t FLAG_IMU_2OO3_OK       = (1U << 6);
static constexpr uint16_t FLAG_ESTOP             = (1U << 7);
static constexpr uint16_t FLAG_BLIND_CAUTION     = (1U << 8);
static constexpr uint16_t FLAG_FROM_MEMORY       = (1U << 9);
static constexpr uint16_t FLAG_FCU_SYNC_OK       = (1U << 10);
static constexpr uint16_t FLAG_PROBE_NO_RING     = (1U << 11);

static constexpr uint8_t DATA64_TYPE_SHIELD       = 221U;
static constexpr uint8_t DATA64_TYPE_PHYS_WITNESS = 222U;

struct PACKED HalfSpaceSlotWire {
    int16_t nx_q14;
    int16_t ny_q14;
    int16_t nz_q14;
    int16_t d_margin_cm;
    uint8_t src_mask;
    int8_t  vc_2cms;
};
static_assert(sizeof(HalfSpaceSlotWire) == 10, "HalfSpaceSlotWire must be 10 bytes");

struct PACKED ShieldWire {
    uint32_t obs_stamp_ms;
    uint16_t age_ms;
    uint16_t seq;
    uint16_t flags;
    int16_t  yaw_cw_lim_cds;
    int16_t  yaw_ccw_lim_cds;
    int8_t   tilt_up_allow_deg;
    uint8_t  num_planes;
    int16_t  d_probe_core_cm;
    int16_t  d_probe_plane_cm;
    uint16_t probe_phi_cdeg;
    uint8_t  probe_conf;
    uint8_t  blind_sector_mask;
    HalfSpaceSlotWire planes[4];
};
static_assert(sizeof(ShieldWire) == 64, "ShieldWire must be 64 bytes");

struct PACKED PhysImuWitnessWire {
    uint64_t sample_us;
    float gx_frd;
    float gy_frd;
    float gz_frd;
    float ax_frd;
    float ay_frd;
    float az_frd;
    uint8_t imu_id;
    uint8_t flags;
    uint16_t seq;
};
static_assert(sizeof(PhysImuWitnessWire) == 36, "PhysImuWitnessWire must be 36 bytes");

struct ShieldPlane {
    Vector3f n_ned;     // unit normal pointing from airframe toward obstacle
    float d_margin_m;   // signed clearance (m)
    uint8_t src_mask;
    float vc_mps;
    bool valid;
};

struct UnpackedShield {
    uint32_t obs_stamp_ms;
    uint16_t age_ms;
    uint16_t seq;
    uint16_t flags;
    float yaw_cw_lim_rads;
    float yaw_ccw_lim_rads;
    int8_t tilt_up_allow_deg;
    uint8_t num_planes;
    float d_probe_core_m;
    float d_probe_plane_m;
    float d_probe_safe_m;
    float probe_phi_deg;
    uint8_t probe_conf;
    uint8_t blind_sector_mask;
    ShieldPlane planes[4];
};

inline bool unpack_shield_wire(const uint8_t raw[64], UnpackedShield &out)
{
    ShieldWire w;
    memcpy(&w, raw, sizeof(w));
    out = {};
    out.obs_stamp_ms = w.obs_stamp_ms;
    out.age_ms = w.age_ms;
    out.seq = w.seq;
    out.flags = w.flags;
    out.yaw_cw_lim_rads = radians(constrain_float(w.yaw_cw_lim_cds * 0.01f, 0.0f, 300.0f));
    out.yaw_ccw_lim_rads = radians(constrain_float(w.yaw_ccw_lim_cds * 0.01f, -300.0f, 0.0f));
    out.tilt_up_allow_deg = w.tilt_up_allow_deg;
    out.d_probe_core_m = w.d_probe_core_cm * 0.01f;
    out.d_probe_plane_m = w.d_probe_plane_cm * 0.01f;
    out.d_probe_safe_m = MIN(out.d_probe_core_m, out.d_probe_plane_m);
    out.probe_phi_deg = w.probe_phi_cdeg * 0.01f;
    out.probe_conf = w.probe_conf;
    out.blind_sector_mask = w.blind_sector_mask;

    const uint8_t n = MIN(w.num_planes, uint8_t(4));
    uint8_t kept = 0;
    for (uint8_t i = 0; i < n; i++) {
        Vector3f nv(w.planes[i].nx_q14 / 16384.0f,
                    w.planes[i].ny_q14 / 16384.0f,
                    w.planes[i].nz_q14 / 16384.0f);
        const float len = nv.length();
        if (len < 0.25f || !isfinite(len)) {
            continue;
        }
        nv /= len;
        out.planes[kept].n_ned = nv;
        out.planes[kept].d_margin_m = w.planes[i].d_margin_cm * 0.01f;
        out.planes[kept].src_mask = w.planes[i].src_mask;
        out.planes[kept].vc_mps = w.planes[i].vc_2cms * 0.02f;
        out.planes[kept].valid = true;
        kept++;
    }
    out.num_planes = kept;
    return true;
}

// Shared 8-iteration Dykstra half-space acceleration projector (n_k . a <= a_lim[k]) with
// opposing/wedge conflict relaxation (prevents narrow-corridor limit cycles & sharp-wedge sideways kicks)
// and output norm guard (<= MAX(|a_in|, 3.0 m/s^2)).
inline bool project_accel_dykstra_core(Vector3f &a_ned,
                                       const ShieldPlane planes[4],
                                       uint8_t num_planes,
                                       const bool active_mask[4],
                                       const float a_lim[4])
{
    const uint8_t npl = MIN(num_planes, uint8_t(4));
    if (npl == 0) {
        return false;
    }

    float a_lim_eff[4]{};
    for (uint8_t k = 0; k < npl; k++) {
        a_lim_eff[k] = a_lim[k];
    }
    // Detect opposing or acute-wedge conflicting negative acceleration limits (n_i . n_j < -0.5)
    for (uint8_t i = 0; i < npl; i++) {
        if (!planes[i].valid || !active_mask[i]) {
            continue;
        }
        for (uint8_t j = i + 1; j < npl; j++) {
            if (!planes[j].valid || !active_mask[j]) {
                continue;
            }
            const float dot = planes[i].n_ned * planes[j].n_ned;
            if (dot < -0.5f) {
                const bool both_neg = (a_lim_eff[i] < 0.0f) && (a_lim_eff[j] < 0.0f);
                const bool pair_infeasible = (dot < -0.9f) && ((a_lim_eff[i] + a_lim_eff[j]) < 0.0f);
                if (both_neg || pair_infeasible) {
                    if (a_lim_eff[i] < 0.0f) {
                        a_lim_eff[i] = 0.0f;
                    }
                    if (a_lim_eff[j] < 0.0f) {
                        a_lim_eff[j] = 0.0f;
                    }
                }
            }
        }
    }

    const float a_in_norm = a_ned.length();
    Vector3f a = a_ned;
    Vector3f da[4]{};
    bool clamped = false;
    for (uint8_t iter = 0; iter < 8; iter++) {
        bool changed = false;
        for (uint8_t k = 0; k < npl; k++) {
            if (!planes[k].valid || !active_mask[k]) {
                continue;
            }
            const Vector3f &n = planes[k].n_ned;
            const Vector3f y = a + da[k];
            const float exc = (y * n) - a_lim_eff[k];
            if (exc > 0.0f) {
                a = y - n * exc;
                da[k] = y - a;
                changed = true;
                clamped = true;
            } else {
                a = y;
                da[k].zero();
            }
        }
        if (!changed && iter > 0) {
            break;
        }
    }
    // Reverse-order final sweep guarantees planes[0] (closest obstacle) has strict top priority!
    for (int k = int(npl) - 1; k >= 0; k--) {
        if (!planes[k].valid || !active_mask[k]) {
            continue;
        }
        const Vector3f &n = planes[k].n_ned;
        const float exc = (a * n) - a_lim_eff[k];
        if (exc > 0.0f) {
            a -= n * exc;
            clamped = true;
        }
    }

    if (clamped) {
        const float a_cap = MAX(a_in_norm, 3.0f);
        const float a_out_norm = a.length();
        if (a_out_norm > a_cap && a_out_norm > 1.0e-5f) {
            a *= (a_cap / a_out_norm);
        }
    }
    a_ned = a;
    return clamped;
}

// Dykstra's alternating projection with dual correction vectors into {v : v * n_k <= v_max_k}
// followed by reverse-order sweep (k = m-1..0) and feasible radial shrink when all v_max >= 0,
// plus matching braking deceleration projection on a_ned (closes AGY Redlines #5 & #6 & W2-B P1-5!).
inline bool project_vel_accel_dykstra(Vector3f &v_ned, Vector3f &a_ned,
                                      const ShieldPlane planes[4], uint8_t num_planes,
                                      const float v_max[4], const float a_max[4])
{
    if (num_planes == 0) {
        return false;
    }
    const uint8_t m = MIN(num_planes, uint8_t(4));
    Vector3f v = v_ned;
    Vector3f dv[4]{};

    bool any_v_clamped = false;
    bool plane_active[4] = {false, false, false, false};
    float min_vmax = 1.0e6f;

    for (uint8_t iter = 0; iter < 16; iter++) {
        bool changed = false;
        for (uint8_t k = 0; k < m; k++) {
            if (!planes[k].valid) {
                continue;
            }
            if (iter == 0) {
                min_vmax = MIN(min_vmax, v_max[k]);
            }
            const Vector3f y = v + dv[k];
            const float vn = y * planes[k].n_ned;
            if (vn > v_max[k]) {
                const Vector3f p = y - planes[k].n_ned * (vn - v_max[k]);
                dv[k] = y - p;
                v = p;
                changed = true;
                any_v_clamped = true;
                plane_active[k] = true;
            } else {
                dv[k].zero();
                v = y;
            }
        }
        if (!changed && iter > 0) {
            break;
        }
    }

    // Reverse-order guard sweep so nearest wall planes[0] ALWAYS wins even under infeasible squeeze
    for (int k = int(m) - 1; k >= 0; k--) {
        if (!planes[k].valid) {
            continue;
        }
        const float vn = v * planes[k].n_ned;
        if (vn > v_max[k]) {
            v -= planes[k].n_ned * (vn - v_max[k]);
            any_v_clamped = true;
            plane_active[k] = true;
        }
    }

    // When origin v=0 is strictly feasible (all v_max >= 0), shrink any sharp-wedge residual toward 0
    // so every active plane is satisfied simultaneously with zero penetration.
    if (min_vmax >= 0.0f) {
        float scale = 1.0f;
        for (uint8_t k = 0; k < m; k++) {
            if (!planes[k].valid) {
                continue;
            }
            const float vn = v * planes[k].n_ned;
            if (vn > v_max[k] + 1.0e-5f && vn > 1.0e-6f) {
                scale = MIN(scale, MAX(0.0f, v_max[k]) / vn);
                any_v_clamped = true;
                plane_active[k] = true;
            }
        }
        if (scale < 1.0f) {
            v *= constrain_float(scale, 0.0f, 1.0f);
        }
    }

    // Check proximity to boundary for braking-curve acceleration suppression (eliminates 400 Hz sawtooth!)
    for (uint8_t k = 0; k < m; k++) {
        if (!planes[k].valid) {
            continue;
        }
        const float vn = v * planes[k].n_ned;
        if (plane_active[k] || vn >= v_max[k] - 0.02f) {
            plane_active[k] = true;
        }
    }

    const bool any_a_clamped = project_accel_dykstra_core(a_ned, planes, m, plane_active, a_max);
    v_ned = v;
    return any_v_clamped || any_a_clamped;
}

// Dykstra half-space projection on position error {e : e . n_k <= d_allow[k]} (with d_allow >= 0)
// to avoid 2x-4x multi-plane pullback overshoot when near-parallel planes overlap (W2-B P1-3).
inline bool project_pos_err_dykstra(Vector3f &pos_err,
                                    const ShieldPlane planes[4],
                                    uint8_t num_planes,
                                    const bool active_mask[4],
                                    const float d_allow[4])
{
    const uint8_t npl = MIN(num_planes, uint8_t(4));
    if (npl == 0) {
        return false;
    }
    Vector3f e = pos_err;
    Vector3f de[4]{};
    bool clamped = false;
    for (uint8_t iter = 0; iter < 8; iter++) {
        bool changed = false;
        for (uint8_t k = 0; k < npl; k++) {
            if (!planes[k].valid || !active_mask[k]) {
                continue;
            }
            const Vector3f &n = planes[k].n_ned;
            const Vector3f y = e + de[k];
            const float exc = (y * n) - d_allow[k];
            if (exc > 0.0f) {
                e = y - n * exc;
                de[k] = y - e;
                changed = true;
                clamped = true;
            } else {
                e = y;
                de[k].zero();
            }
        }
        if (!changed && iter > 0) {
            break;
        }
    }
    for (int k = int(npl) - 1; k >= 0; k--) {
        if (!planes[k].valid || !active_mask[k]) {
            continue;
        }
        const float exc = (e * planes[k].n_ned) - d_allow[k];
        if (exc > 0.0f) {
            e -= planes[k].n_ned * exc;
            clamped = true;
        }
    }
    float scale = 1.0f;
    for (uint8_t k = 0; k < npl; k++) {
        if (!planes[k].valid || !active_mask[k] || d_allow[k] < 0.0f) {
            continue;
        }
        const float en = e * planes[k].n_ned;
        if (en > d_allow[k] + 1.0e-5f && en > 1.0e-6f) {
            scale = MIN(scale, d_allow[k] / en);
            clamped = true;
        }
    }
    if (scale < 1.0f) {
        e *= constrain_float(scale, 0.0f, 1.0f);
    }
    pos_err = e;
    return clamped;
}

struct PlaneLimitCfg {
    float safe_lat_m;
    float hard_stop_m;
    float brk_accel_mss;
    float app_phi_max_deg;
    float d_min_ceil_m;
    float kp_brk;
};

struct PlaneEvalOut {
    float d_eff[4];
    float v_max[4];
    float a_max[4];
    bool exempt[4];
    bool hard_intrusion;
    bool rear_clear;
    float min_clear_m;
};

// Evaluate per-plane velocity & braking acceleration limits in NED with Mode 30 anti-side-beam soft-touch exemption
// (AGY Redline #8: NEVER breaches d_min_ceil_m=0.22m and NEVER allows low overhang beam to strike front rotors!).
inline PlaneEvalOut evaluate_plane_limits(const UnpackedShield &sh,
                                          const Vector3f &xT_ned,
                                          const Vector3f &dp_extrap_ned,
                                          bool in_approach,
                                          bool in_contact,
                                          bool stale_extrap,
                                          const PlaneLimitCfg &cfg,
                                          bool is_unloading = false)
{
    PlaneEvalOut out{};
    out.hard_intrusion = false;
    out.rear_clear = true;
    out.min_clear_m = 30.0f;

    const float phi_max_deg = constrain_float(cfg.app_phi_max_deg, 5.0f, 35.0f);
    const float cos_app = cosf(radians(phi_max_deg));
    const float d_probe_eff_m = sh.d_probe_safe_m - (dp_extrap_ned * xT_ned);

    const bool probe_valid = ((sh.flags & FLAG_PROBE_PLANE_VALID) != 0U) &&
                             ((sh.flags & FLAG_PROBE_NON_PLANAR) == 0U) &&
                             (sh.probe_phi_deg <= phi_max_deg);

    const uint8_t m = MIN(sh.num_planes, uint8_t(4));
    for (uint8_t k = 0; k < m; k++) {
        if (!sh.planes[k].valid) {
            out.d_eff[k] = 30.0f;
            out.v_max[k] = 10.0f;
            out.a_max[k] = 10.0f;
            continue;
        }
        const Vector3f &n = sh.planes[k].n_ned;
        const float d_eff = sh.planes[k].d_margin_m - (dp_extrap_ned * n);
        out.d_eff[k] = d_eff;
        if (d_eff < out.min_clear_m) {
            out.min_clear_m = d_eff;
        }
        // Check if rear (-xT) direction has an obstacle within 0.40 m (blocks blind -xT retract!)
        if ((n * xT_ned) < -0.50f && d_eff < 0.40f) {
            out.rear_clear = false;
        }

        const float align_xT = n * xT_ned;
        const bool is_axial_target = (align_xT > cos_app); // Unified forward-only cone (5..35 deg)
        // Anti-side-beam check: when approaching a verified flat ceiling/wall, rotor disk clearance d_eff
        // MUST remain >= d_min_ceil_m (0.22 m) AND consistent with extrapolated probe clearance (+0.25 m geometry lead)!
        const bool can_soft_touch = in_approach && probe_valid && is_axial_target &&
                                    (d_eff >= cfg.d_min_ceil_m) &&
                                    (d_eff >= d_probe_eff_m + 0.25f);
        out.exempt[k] = can_soft_touch;

        if (in_contact || is_unloading) {
            // During CONTACT/unloading: axial target wall stays exempt ONLY above d_min_ceil_m (0.22 m);
            // any lateral/rear obstacle < hard_stop_m (0.25 m) triggers hard intrusion unload!
            if (is_axial_target) {
                if (d_eff < cfg.d_min_ceil_m) {
                    out.hard_intrusion = true;
                }
            } else if (in_contact) {
                if (d_eff < cfg.hard_stop_m) {
                    out.hard_intrusion = true;
                }
            }
        }

        float vmax = 10.0f;
        const float vc_pos = MAX(0.0f, sh.planes[k].vc_mps);
        const float a_eff = MAX(0.3f, 0.65f * cfg.brk_accel_mss);
        if (can_soft_touch) {
            if (d_probe_eff_m <= -0.02f) {
                vmax = 0.0f; // Stop forward creep once probe fully compressed (AGY Redline #8)
            } else {
                const float d_soft = MAX(0.0f, d_probe_eff_m - 0.05f - 0.08f * vc_pos);
                const float v_brk = safe_sqrt(2.0f * a_eff * d_soft);
                vmax = MAX(0.08f, v_brk);
            }
        } else if (in_contact && is_axial_target && d_eff >= cfg.d_min_ceil_m) {
            // Keep axial contact admittance unblocked while rotors are safely above ceiling floor
            vmax = 0.30f;
        } else if (is_unloading && is_axial_target && d_eff >= cfg.d_min_ceil_m) {
            // During ramped unload above ceiling floor: block new forward closing velocity while allowing force ramp-down
            vmax = 0.0f;
        } else {
            // Compensate ~80 ms position-loop tracking lag along closing normal & use conservative 0.65x braking curve
            const float d_brake = MAX(0.0f, d_eff - cfg.safe_lat_m - 0.08f * vc_pos);
            vmax = MIN(cfg.kp_brk * d_brake, safe_sqrt(2.0f * a_eff * d_brake));
        }

        if (stale_extrap) {
            vmax = MIN(vmax, 0.20f); // Tier-2 stale extrapolation caps closing speed <= 0.20 m/s
        }
        out.v_max[k] = vmax;
        out.a_max[k] = -MIN(cfg.kp_brk * vmax, cfg.brk_accel_mss);
    }

    // If Mode 30 APPROACH sees NON_PLANAR directly ahead with d_probe_eff <= 0.25 m, enforce strict +xT stop!
    if (in_approach && ((sh.flags & FLAG_PROBE_NON_PLANAR) != 0U) && d_probe_eff_m <= 0.25f) {
        for (uint8_t k = 0; k < m; k++) {
            if (sh.planes[k].valid && (sh.planes[k].n_ned * xT_ned) > cos_app) {
                out.exempt[k] = false;
                const float d_stop = MAX(0.0f, d_probe_eff_m - 0.05f);
                out.v_max[k] = MIN(out.v_max[k], safe_sqrt(2.0f * cfg.brk_accel_mss * d_stop));
                out.a_max[k] = -MIN(cfg.kp_brk * out.v_max[k], cfg.brk_accel_mss);
            }
        }
    }

    return out;
}

// Direct 8-iteration Dykstra half-space projection on NED acceleration only (n_k . a <= a_lim[k])
// for active non-exempt planes so final post-feedforward acceleration strictly obeys a_max (Confirm-D P1-05 & W2-B P1-5).
inline bool project_accel_only_dykstra(Vector3f &a_ned,
                                       const ShieldPlane planes[4],
                                       uint8_t num_planes,
                                       const bool active_mask[4],
                                       const float a_lim[4])
{
    return project_accel_dykstra_core(a_ned, planes, num_planes, active_mask, a_lim);
}

}  // namespace M22ShieldMath
