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
static constexpr uint8_t DATA64_TYPE_PROBE_TARGET = 223U;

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

// ==============================================================================
// DATA64 type = 223 ProbeTargetWire (Supervisor locked contract, Wave 1, Phase A: HUD/log only)
// Byte layout, offsets, flags and class codes are locked and MUST match RK3588S 1:1.
// ==============================================================================
static constexpr uint8_t PROBE_TARGET_WIRE_VER   = 1U;
static constexpr uint8_t PROBE_TARGET_WIRE_MAGIC = 0xA5U;

enum class ProbeTargetClass : uint8_t {
    NONE        = 0U,
    PLANE_LARGE = 1U,
    PLANE_SMALL = 2U,
    EDGE        = 3U,
    CYLINDER    = 4U,
    CLUTTER     = 5U,
};

static constexpr uint16_t PT_FLAG_VALID           = (1U << 0); // Valid PLANE_LARGE/PLANE_SMALL/CYLINDER meeting thresholds
static constexpr uint16_t PT_FLAG_STABLE          = (1U << 1); // sigma_hat <= 0.5 deg && |omega_n| <= 3.0 deg/s
static constexpr uint16_t PT_FLAG_YAW_DEGEN       = (1U << 2); // |theta*| >= 85 deg or CYLINDER
static constexpr uint16_t PT_FLAG_EDGE_NEAR       = (1U << 3); // r_patch < 0.15 m
static constexpr uint16_t PT_FLAG_FILTER_RESET    = (1U << 4); // Temporal filter reset on this frame
static constexpr uint16_t PT_FLAG_OLD_NON_PLANAR  = (1U << 5); // Mirror of legacy 221 FLAG_PROBE_NON_PLANAR
static constexpr uint16_t PT_FLAG_OLD_PLANE_VALID = (1U << 6); // Mirror of legacy 221 FLAG_PROBE_PLANE_VALID

struct PACKED ProbeTargetWire {
    uint32_t obs_stamp_ms;     //  0.. 3  Same FCU-domain timestamp as paired 221 ShieldWire
    uint16_t seq;              //  4.. 5  Strictly increasing 16-bit sequence
    uint16_t shield_seq;       //  6.. 7  Paired 221 ShieldWire.seq
    uint8_t  ver;              //  8      = 1
    uint8_t  cls;              //  9      ProbeTargetClass (0..5)
    uint16_t flags;            // 10..11  PT_FLAG_*
    int16_t  n_frd_q14[3];     // 12..17  Filtered inward surface unit normal in LiDAR/base_link FRD (n.x > 0), q14 (16384 = 1.0)
    int16_t  n_ned_q14[3];     // 18..23  Same filtered normal in NED, q14 (diagnostic/HUD)
    int16_t  dth_cdeg;         // 24..25  RK-computed delta pitch_off (0.01 deg, signed, positive = nose up)
    int16_t  dpsi_cdeg;        // 26..27  RK-computed delta yaw (0.01 deg, signed, CW positive, already multiplied by w_psi)
    uint16_t sigma_cdeg;       // 28..29  Filtered angular uncertainty sigma_hat (0.01 deg)
    int16_t  d_plane_cm;       // 30..31  Signed axial distance from probe tip to plane (cm)
    int16_t  d_core_cm;        // 32..33  Nearest axial core distance from probe tip (cm)
    int16_t  aim_u_mm;         // 34..35  Aim-point u offset from patch centroid (mm)
    int16_t  aim_v_mm;         // 36..37  Aim-point v offset from patch centroid (mm)
    uint16_t r_patch_mm;       // 38..39  16-ray 2nd-smallest clearance radius from aim-point to patch edge (mm)
    uint16_t inliers;          // 40..41  Connected-component planar inlier count
    uint8_t  rms_halfmm;       // 42      Planar fit RMS in 0.5 mm units (0..255)
    uint8_t  max_prot_mm;      // 43      Max core protrusion above fitted plane (mm, 0..255)
    uint8_t  inlier_pct;       // 44      Inlier ratio (0..100 %)
    uint8_t  conf;             // 45      Overall confidence (0..100)
    uint16_t age_ms;           // 46..47  Cloud age (ms)
    int16_t  omega_n_cdegs;    // 48..49  Normal angular rate (0.01 deg/s)
    uint8_t  old_ring_dbg[4];  // 50..53  Legacy ring debug: [0]=rmse_mm, [1]=prot_mm, [2]=az_span_2deg, [3]=fail_bits
    int16_t  k1_cinv_m;        // 54..55  Primary principal curvature k1 (0.01 m^-1, +=convex/pipe, -=concave, 0=plane)
    int16_t  k2_cinv_m;        // 56..57  Secondary principal curvature k2 (0.01 m^-1)
    int16_t  cyl_off_y_mm;     // 58..59  Probe-frame +y_T (right) shift to align probe ray onto cylinder axis (mm)
    int16_t  cyl_off_z_mm;     // 60..61  Probe-frame +z_T (down) shift to align probe ray onto cylinder axis (mm)
    uint8_t  ext_flags;        // 62      PT_EXT_* (0 = extension absent, backward-compatible with v1 rsv[9]=0)
    uint8_t  magic;            // 63      = 0xA5 (guards MAVLink2 trailing zero-truncation)
};
static constexpr uint8_t PT_EXT_CURV_VALID    = (1U << 0);
static constexpr uint8_t PT_EXT_CYL_OFF_VALID = (1U << 1);
static constexpr uint8_t PT_EXT_CYL_ALLOW_YAW = (1U << 2);
static_assert(sizeof(ProbeTargetWire) == 64, "ProbeTargetWire must be 64 bytes");

struct UnpackedProbeTarget {
    uint32_t obs_stamp_ms;
    uint16_t seq;
    uint16_t shield_seq;
    uint8_t  ver;
    uint8_t  cls;
    uint16_t flags;
    Vector3f n_frd;            // unit inward normal, LiDAR/base_link FRD (zero if !normal_ok)
    Vector3f n_ned;            // unit inward normal, NED (zero if !ned_ok)
    bool     normal_ok;        // n_frd decoded to a unit vector with n.x > 0
    bool     ned_ok;           // n_ned decoded to a unit vector
    float    rk_dth_rad;
    float    rk_dpsi_rad;
    float    sigma_rad;
    float    d_plane_m;
    float    d_core_m;
    float    aim_u_m;
    float    aim_v_m;
    float    r_patch_m;
    uint16_t inliers;
    float    rms_m;
    float    max_prot_m;
    uint8_t  inlier_pct;
    uint8_t  conf;
    uint16_t age_ms;
    float    omega_n_rads;
    uint8_t  old_ring_dbg[4];
    bool     curv_valid;
    float    k1_inv_m;
    float    k2_inv_m;
    bool     cyl_off_valid;
    float    cyl_off_y_m;
    float    cyl_off_z_m;
    bool     cyl_allow_yaw;
    bool     cyl_axis_claimed;
    bool     cyl_axis_ok;
    Vector3f cyl_axis_ned;
    uint8_t  ext_flags;
};

// Decode a q14 unit vector; returns false (and zero vector) unless |v| is within q14 quantization tolerance of 1.
inline bool decode_q14_unit(int16_t qx, int16_t qy, int16_t qz, Vector3f &out)
{
    const Vector3f v(qx / 16384.0f, qy / 16384.0f, qz / 16384.0f);
    const float len = v.length();
    if (!isfinite(len) || len < 0.90f || len > 1.10f) {
        out.zero();
        return false;
    }
    out = v / len;
    return true;
}

// Framing check + unpack. Rejects wrong magic / version / class range. A packet with an unusable normal
// is still accepted (normal_ok = false) so the HUD can show "no target" instead of stale data.
inline bool unpack_probe_target_wire(const uint8_t raw[64], UnpackedProbeTarget &out)
{
    ProbeTargetWire w;
    memcpy(&w, raw, sizeof(w));
    out = {};
    if (w.magic != PROBE_TARGET_WIRE_MAGIC || w.ver != PROBE_TARGET_WIRE_VER ||
        w.cls > uint8_t(ProbeTargetClass::CLUTTER)) {
        return false;
    }
    out.obs_stamp_ms = w.obs_stamp_ms;
    out.seq = w.seq;
    out.shield_seq = w.shield_seq;
    out.ver = w.ver;
    out.cls = w.cls;
    out.flags = w.flags;
    out.normal_ok = decode_q14_unit(w.n_frd_q14[0], w.n_frd_q14[1], w.n_frd_q14[2], out.n_frd) && (out.n_frd.x > 0.0f);
    if (!out.normal_ok) {
        out.n_frd.zero();
    }
    out.ned_ok = decode_q14_unit(w.n_ned_q14[0], w.n_ned_q14[1], w.n_ned_q14[2], out.n_ned);
    out.rk_dth_rad = radians(w.dth_cdeg * 0.01f);
    out.rk_dpsi_rad = radians(w.dpsi_cdeg * 0.01f);
    out.sigma_rad = radians(w.sigma_cdeg * 0.01f);
    out.d_plane_m = (w.d_plane_cm >= 29999) ? NAN : (w.d_plane_cm * 0.01f);
    out.d_core_m = (w.d_core_cm >= 29999) ? NAN : (w.d_core_cm * 0.01f);
    out.aim_u_m = w.aim_u_mm * 0.001f;
    out.aim_v_m = w.aim_v_mm * 0.001f;
    out.r_patch_m = w.r_patch_mm * 0.001f;
    out.inliers = w.inliers;
    out.rms_m = w.rms_halfmm * 0.0005f;
    out.max_prot_m = w.max_prot_mm * 0.001f;
    out.inlier_pct = w.inlier_pct;
    out.conf = w.conf;
    out.age_ms = w.age_ms;
    out.omega_n_rads = radians(w.omega_n_cdegs * 0.01f);
    for (uint8_t i = 0; i < 4; i++) {
        out.old_ring_dbg[i] = w.old_ring_dbg[i];
    }
    out.ext_flags = w.ext_flags;
    out.curv_valid = (w.ext_flags & PT_EXT_CURV_VALID) != 0U;
    if (out.curv_valid) {
        out.k1_inv_m = w.k1_cinv_m * 0.01f;
        out.k2_inv_m = w.k2_cinv_m * 0.01f;
    }
    out.cyl_off_valid = (w.ext_flags & PT_EXT_CYL_OFF_VALID) != 0U;
    if (out.cyl_off_valid) {
        out.cyl_off_y_m = w.cyl_off_y_mm * 0.001f;
        out.cyl_off_z_m = w.cyl_off_z_mm * 0.001f;
    }
    out.cyl_allow_yaw = (w.ext_flags & PT_EXT_CYL_ALLOW_YAW) != 0U;
    return true;
}

// ------------------------------------------------------------------------------
// Exact FRD closed-form probe alignment increment (locked contract geometry).
//
// Frames: body/LiDAR FRD at tilt theta (nose-up positive, rotation about +Y right) and heading psi:
//   R_ned_from_frd(0, theta, psi) = Rz(psi) * Ry(theta), Ry(t) maps (1,0,0) -> (cos t, 0, -sin t).
// Probe axis in LiDAR FRD (calibration M22O_AX_DP nose-up / M22O_AX_DY CW):
//   p_B = Rz(dy) * Ry(dp) * (1,0,0) = (cos dp cos dy, cos dp sin dy, -sin dp).
// Wanted: (theta*, psi + dpsi) with Rz(psi + dpsi) Ry(theta*) p_B = n (inward normal).
// With m = Ry(theta) n_B (components along fwd, right, down of the current heading frame):
//   down:  -px sin(theta*) + pz cos(theta*) = m_z   ->  sin(theta* + phi) = -m_z / A,
//          A = sqrt(px^2 + pz^2), phi = atan2(-pz, px)
//   horiz: dpsi = atan2(m_y, m_x) - atan2(p_y, px cos(theta*) + pz sin(theta*))
// For dp = dy = 0 this is exactly the contract form:
//   sin(theta*) = a sin(theta) - c cos(theta),  dpsi = atan2(b, a cos(theta) + c sin(theta)).
// atan2 with cos part sqrt(m_x^2 + m_y^2 - p_y^2) (no cancellation) keeps < 1e-4 deg accuracy at +-90 deg.
// Of the two exact branches the one with the smaller |dtheta| + |dpsi| is chosen, so +90..+120 deg tilt stays continuous.
// Yaw fade: w_psi = clamp((cos theta* - cos 85) / (cos 75 - cos 85), 0, 1); CYLINDER forces dpsi_out = 0.
// ------------------------------------------------------------------------------
struct ProbeAlignDelta {
    bool  valid;             // finite and total misalignment < 60 deg (n . p_B > 0.5): HUD / log display cone
    bool  within_35deg;      // valid and total misalignment < 35 deg: reserved gate for any future control use
    float dth_rad;           // theta* - theta (nose-up positive)
    float dpsi_raw_rad;      // exact yaw increment before fade (CW positive)
    float dpsi_rad;          // w_psi * dpsi_raw (0 for CYLINDER)
    float theta_star_rad;
    float w_psi;
    float beta_rad;          // side misalignment asin(n . y_probe)
    float phi_rad;           // total misalignment acos(n . p_B)
};

// Display cone (phase A HUD / M22N): a pilot 38 deg off a 88 deg target must still see the true +-38 deg.
static constexpr float PROBE_ALIGN_MAX_MISALIGN_RAD = radians(60.0f);
// Control cone kept separately (within_35deg) for a later phase that may act on the increment.
static constexpr float PROBE_ALIGN_CTRL_MISALIGN_RAD = radians(35.0f);

inline float probe_align_yaw_weight(float theta_star_rad)
{
    const float c85 = cosf(radians(85.0f));
    const float c75 = cosf(radians(75.0f));
    // Contract form (no fabsf): |theta*| >= 85 deg, including the +90..+120 deg range, gives w_psi = 0.
    return constrain_float((cosf(theta_star_rad) - c85) / (c75 - c85), 0.0f, 1.0f);
}

inline ProbeAlignDelta compute_probe_align_delta(const Vector3f &n_frd_in, float theta_rad,
                                                 float ax_dp_rad, float ax_dy_rad, uint8_t cls,
                                                 bool cyl_allow_yaw = false)
{
    ProbeAlignDelta out {};
    const float nlen = n_frd_in.length();
    if (!isfinite(nlen) || nlen < 0.5f || !isfinite(theta_rad) || !isfinite(ax_dp_rad) || !isfinite(ax_dy_rad)) {
        return out;
    }
    const Vector3f n = n_frd_in / nlen;

    const float cdp = cosf(ax_dp_rad), sdp = sinf(ax_dp_rad);
    const float cdy = cosf(ax_dy_rad), sdy = sinf(ax_dy_rad);
    const Vector3f p(cdp * cdy, cdp * sdy, -sdp);
    const Vector3f y_probe(-sdy, cdy, 0.0f);

    // m = Ry(theta) * n
    const float ct = cosf(theta_rad), st = sinf(theta_rad);
    const float mx = ct * n.x + st * n.z;
    const float my = n.y;
    const float mz = -st * n.x + ct * n.z;

    const float A = norm(p.x, p.z);
    if (A < 1.0e-3f) {
        return out;
    }
    const float phi0 = atan2f(-p.z, p.x);
    const float cos_part = safe_sqrt(MAX(0.0f, mx * mx + my * my - p.y * p.y));
    // Two exact branches (theta* and its mirror through +-90 deg with a ~180 deg heading flip).
    // Pick the one with the smaller total rotation |dtheta| + |dpsi| so tilts through +-90 deg
    // (0..+120 deg envelope) keep the heading instead of flipping it.
    float theta_star = theta_rad;
    float dpsi_raw = 0.0f;
    float best_cost = 1.0e9f;
    for (const float cp : { cos_part, -cos_part }) {
        const float xb = atan2f(-mz, cp);
        // keep theta* on the same unwrapped branch as theta
        const float ts = theta_rad + wrap_PI((xb - phi0) - theta_rad);
        const float vx = p.x * cosf(ts) + p.z * sinf(ts);
        const float vy = p.y;
        const float dp = wrap_PI(atan2f(my, mx) - atan2f(vy, vx));
        const float cost = fabsf(ts - theta_rad) + fabsf(dp);
        if (cost < best_cost) {
            best_cost = cost;
            theta_star = ts;
            dpsi_raw = dp;
        }
    }

    out.theta_star_rad = theta_star;
    out.dth_rad = theta_star - theta_rad;
    out.dpsi_raw_rad = dpsi_raw;
    out.w_psi = probe_align_yaw_weight(theta_star);
    const bool lock_yaw = (cls == uint8_t(ProbeTargetClass::CYLINDER)) && !cyl_allow_yaw;
    out.dpsi_rad = lock_yaw ? 0.0f : out.w_psi * dpsi_raw;
    out.beta_rad = asinf(constrain_float(n * y_probe, -1.0f, 1.0f));
    out.phi_rad = acosf(constrain_float(n * p, -1.0f, 1.0f));
    out.valid = isfinite(out.dth_rad) && isfinite(out.dpsi_rad) && isfinite(out.beta_rad) &&
                isfinite(out.phi_rad) && (out.phi_rad < PROBE_ALIGN_MAX_MISALIGN_RAD);
    out.within_35deg = out.valid && (out.phi_rad < PROBE_ALIGN_CTRL_MISALIGN_RAD);
    return out;
}

// ------------------------------------------------------------------------------
// T1-1 loaded Mode 30 exit tilt lock: release decision (pure, unit tested in T39)
// The lock holds the tilt after leaving Mode 30 while the probe may still bear load, so the 0.68 m boom never
// pries. It is released by the first of:
//   UNLOADED  healthy force < 0.5 N for 60 ms (and >= 60 ms after exit)
//   SENSOR    force sensor unhealthy / non-finite for 350 ms
//   RETREAT   airframe moved >= 0.15 m along -xT(exit) from the exit point (>= 350 ms after exit). Probe/pad
//             compression is millimetres, so a real surface cannot still push 0.5 N: the reading is a stuck
//             zero offset (e.g. +-90 deg probe-mass compensation error).
//   PILOT     RTZ switch held high for 2.0 s with the main sticks centred, or two low->high RTZ edges within
//             2.0 s with the sticks centred, or the tilt lever held > 30 % for 1.5 s. The 2 s hold only counts
//             after the switch has been seen low during the lock, so a switch that was already high at the exit
//             (the normal "return to zero on exit" habit) can never override a still-loaded probe by itself.
//   LAND      landing path (LAND/RTL/...) with |pitch offset| > 10 deg once the lock is older than land_max_ms:
//             levelling first is always safer than touching down with the tail rotor (+90) or probe (-50) first.
// ------------------------------------------------------------------------------
enum class ExitProtectDecision : uint8_t {
    INACTIVE = 0,
    HOLD = 1,
    RELEASE_UNLOADED = 2,
    RELEASE_SENSOR = 3,
    RELEASE_RETREAT = 4,
    RELEASE_PILOT = 5,
    RELEASE_LAND = 6,
};

static constexpr float    EXIT_F_UNLOADED_N     = 0.5f;
static constexpr uint32_t EXIT_UNLOADED_MS      = 60U;
static constexpr uint32_t EXIT_UNHEALTHY_MS     = 350U;
static constexpr uint32_t EXIT_RTZ_HOLD_MS      = 2000U;
static constexpr uint32_t EXIT_RTZ_TOGGLE_MS    = 2000U;
static constexpr float    EXIT_LEVER_NORM       = 0.30f;
static constexpr uint32_t EXIT_LEVER_MS         = 1500U;
static constexpr float    EXIT_RETREAT_M        = 0.15f;
static constexpr uint32_t EXIT_RETREAT_MIN_MS   = 350U;
static constexpr float    EXIT_LAND_PITCH_DEG   = 10.0f;
static constexpr uint32_t EXIT_LAND_MIN_MS      = 5000U;
static constexpr float    EXIT_SLOW_LEVEL_DPS   = 10.0f;   // max tilt rate after a PILOT / LAND release

// Debounce state, owned by the caller (zero-initialise, then set start_ms at the loaded exit)
struct ExitProtectTimers {
    uint32_t start_ms;            // 0 = lock inactive
    uint32_t below_since_ms;      // healthy && F < 0.5 N continuously since
    uint32_t unhealthy_since_ms;  // sensor unhealthy continuously since
    uint32_t rtz_hold_since_ms;   // RTZ high + sticks centred continuously since
    uint32_t rtz_edge_ms;         // first low->high edge of a toggle pair
    uint32_t lever_since_ms;      // |tilt lever| > 30 % continuously since
    uint8_t  rtz_edges;
    bool     rtz_prev_valid;
    bool     rtz_prev_high;
    bool     rtz_armed;           // RTZ seen low (valid) during this lock: a later high hold is deliberate
};

struct ExitProtectInput {
    uint32_t now_ms;
    float    force_n;
    bool     force_healthy;
    bool     rtz_valid;           // RTZ switch channel present with a valid PWM
    bool     rtz_high;            // RTZ switch in the return-to-zero (high) position
    bool     sticks_centred;      // roll, pitch and yaw sticks centred
    bool     lever_valid;         // tilt pitch lever channel present with a valid PWM
    float    lever_norm;          // tilt pitch lever, -1..1 after dead zone
    bool     retreat_valid;       // EKF position and exit point consistent (no reset since exit)
    float    retreat_m;           // displacement since exit along -xT(exit)
    bool     land_path;           // LAND / RTL / SmartRTL / landing phase
    float    pitch_off_deg;
    uint32_t land_max_ms;         // lock age before a landing forces levelling (>= 5000 ms)
};

inline bool exit_protect_elapsed(uint32_t now_ms, uint32_t since_ms, uint32_t dur_ms)
{
    return since_ms != 0U && int32_t(now_ms - since_ms) >= int32_t(dur_ms);
}

inline ExitProtectDecision eval_contact_exit_protect(ExitProtectTimers &st, const ExitProtectInput &in)
{
    if (st.start_ms == 0U) {
        return ExitProtectDecision::INACTIVE;
    }
    const uint32_t t = MAX(in.now_ms, 1U);
    const uint32_t age = t - st.start_ms;

    // 1) force reading
    const bool healthy = in.force_healthy && isfinite(in.force_n);
    if (healthy) {
        st.unhealthy_since_ms = 0U;
        if (in.force_n < EXIT_F_UNLOADED_N) {
            if (st.below_since_ms == 0U) {
                st.below_since_ms = t;
            }
            if (exit_protect_elapsed(t, st.below_since_ms, EXIT_UNLOADED_MS) && age >= EXIT_UNLOADED_MS) {
                return ExitProtectDecision::RELEASE_UNLOADED;
            }
        } else {
            st.below_since_ms = 0U;
        }
    } else {
        st.below_since_ms = 0U;
        if (st.unhealthy_since_ms == 0U) {
            st.unhealthy_since_ms = t;
        }
        if (exit_protect_elapsed(t, st.unhealthy_since_ms, EXIT_UNHEALTHY_MS)) {
            return ExitProtectDecision::RELEASE_SENSOR;
        }
    }

    // 2) explicit pilot override
    bool pilot = false;
    const bool rtz_high = in.rtz_valid && in.rtz_high;
    if (in.rtz_valid && !in.rtz_high) {
        st.rtz_armed = true;
    }
    if (rtz_high && in.sticks_centred && st.rtz_armed) {
        if (st.rtz_hold_since_ms == 0U) {
            st.rtz_hold_since_ms = t;
        }
        pilot = exit_protect_elapsed(t, st.rtz_hold_since_ms, EXIT_RTZ_HOLD_MS);
    } else {
        st.rtz_hold_since_ms = 0U;
    }
    if (in.rtz_valid) {
        if (st.rtz_prev_valid && !st.rtz_prev_high && in.rtz_high && in.sticks_centred) {
            if (st.rtz_edges == 0U || int32_t(t - st.rtz_edge_ms) > int32_t(EXIT_RTZ_TOGGLE_MS)) {
                st.rtz_edges = 1U;
                st.rtz_edge_ms = t;
            } else {
                st.rtz_edges = 2U;
                pilot = true;
            }
        }
        st.rtz_prev_valid = true;
        st.rtz_prev_high = in.rtz_high;
    } else {
        st.rtz_prev_valid = false;
        st.rtz_edges = 0U;
    }
    if (in.lever_valid && isfinite(in.lever_norm) && fabsf(in.lever_norm) > EXIT_LEVER_NORM) {
        if (st.lever_since_ms == 0U) {
            st.lever_since_ms = t;
        }
        pilot = pilot || exit_protect_elapsed(t, st.lever_since_ms, EXIT_LEVER_MS);
    } else {
        st.lever_since_ms = 0U;
    }
    if (pilot) {
        return ExitProtectDecision::RELEASE_PILOT;
    }

    // 3) physical plausibility: a retreat the probe could not follow
    if (in.retreat_valid && isfinite(in.retreat_m) && in.retreat_m >= EXIT_RETREAT_M && age >= EXIT_RETREAT_MIN_MS) {
        return ExitProtectDecision::RELEASE_RETREAT;
    }

    // 4) landing path never descends tilted behind a stuck lock
    const uint32_t land_ms = MAX(in.land_max_ms, EXIT_LAND_MIN_MS);
    if (in.land_path && isfinite(in.pitch_off_deg) && fabsf(in.pitch_off_deg) > EXIT_LAND_PITCH_DEG &&
        age >= land_ms) {
        return ExitProtectDecision::RELEASE_LAND;
    }
    return ExitProtectDecision::HOLD;
}

}  // namespace M22ShieldMath
