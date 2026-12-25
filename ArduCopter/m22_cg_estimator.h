#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_Motors/AP_Motors_config.h>
#include <RC_Channel/RC_Channel.h>
#include "mode.h"

#ifndef AP_M22_CG_ESTIMATOR_ENABLED
#define AP_M22_CG_ESTIMATOR_ENABLED (AP_MOTORS_TRI_M22_ENABLED && AP_MOTORS_FRAME_6DOF_SCRIPTING_ENABLED && MODE_TILTPOS_ENABLED)
#endif

#if AP_M22_CG_ESTIMATOR_ENABLED

/*
  Triggered 0-deg hover CG estimator (V1) for M22.
  Triggered by a rising edge (1000->2000, LOW->HIGH) on an RC channel with
  RCx_OPTION = 250 (TRITILT_CG_EST, e.g. RC7) or MAV_CMD_DO_AUX_FUNCTION (218).
  Booting with the switch already HIGH never auto-triggers.

  Safety architecture (V1):
  - Strictly read-only in flight: computes candidate (cg_x, cg_y) in RAM, logs
    M22G, and reports via STATUSTEXT / NAMED_VALUE_FLOAT without altering the
    active wrench allocator CG mid-flight.
  - Pilot confirms and writes MOT_CG_X (and MOT_CG_Y if needed) after landing
    and disarming.
 */
class M22CgEstimator {
public:
    // Called from RC_Channel_Copter init_aux_function / do_aux_function
    bool on_aux_switch(RC_Channel::AuxSwitchPos pos, RC_Channel::AuxFuncTrigger::Source source);

    // 50 Hz scheduler task
    void update();

    bool active() const { return _state != State::IDLE; }
    bool has_estimate() const { return _est_valid; }
    float est_cg_x_m() const { return _est_cg_x; }
    float est_cg_y_m() const { return _est_cg_y; }

private:
    enum class State : uint8_t {
        IDLE = 0,
        WAIT_SETTLE = 1,
        COLLECTING = 2,
    };

    enum class RejectReason : uint8_t {
        NONE = 0,
        NOT_ARMED_FLYING = 1,
        WRONG_MODE = 2,
        ALLOC_UNAVAIL = 3,
        ALLOC_LIMITED = 4,
        TILTING = 5,
        STICK_MOVED = 6,
        ATT_ERR = 7,
        VEL_HIGH = 8,
        ALT_LOW = 9,
        GYRO_HIGH = 10,
        FORCE_STALE = 11,
        FORCE_CONTACT = 12,
        VESC_UNHEALTHY = 13,
        WIN_GYRO_RMS = 14,
        WIN_NOT_STATIC = 15,
        UNSTABLE = 16,
        OUT_OF_RANGE = 17,
        TIMEOUT = 18,
        CANCELLED = 19,
    };

    static constexpr uint8_t  NUM_WINDOWS = 4;
    static constexpr uint16_t SETTLE_SAMPLES = 50;      // 1.0 s at 50 Hz
    static constexpr uint16_t WIN_SAMPLES = 50;         // 1.0 s per window at 50 Hz
    static constexpr uint32_t TIMEOUT_MS = 18000U;      // 18 s overall timeout

    // Hover gating thresholds
    static constexpr float MAX_PIT_OFF_DEG = 1.0f;
    static constexpr float MAX_ATT_ERR_DEG = 2.0f;
    static constexpr float MAX_VEL_XY_MS = 0.12f;
    static constexpr float MAX_VEL_Z_MS = 0.10f;
    static constexpr float MAX_PLAN_VEL_MS = 0.05f;
    static constexpr float MIN_ALT_M = 0.70f;
    static constexpr float MIN_THO_ALLOC = 0.15f;
    static constexpr float MAX_GYRO_PEAK_DPS = 10.0f;
    static constexpr float MAX_GYRO_RMS_DPS = 3.5f;
    static constexpr float MAX_STATIC_DIFF = 0.045f;    // |mean(P+I+D+ESO) - mean(I+ESO)|
    static constexpr float MAX_FORCE_N = 0.35f;
    static constexpr uint32_t MAX_FORCE_AGE_MS = 150U;

    // Candidate quality & safe V1 acceptance bounds (m)
    static constexpr float MAX_SPREAD_X_M = 0.008f;     // 8 mm max-min across 4 windows
    static constexpr float MAX_DRIFT_X_M = 0.006f;      // 6 mm drift first-half vs second-half
    static constexpr float MIN_ACCEPT_CG_X_M = -0.035f; // -35 mm
    static constexpr float MAX_ACCEPT_CG_X_M =  0.040f; // +40 mm
    static constexpr float MAX_ACCEPT_CG_Y_M =  0.015f; // +-15 mm
    static constexpr float REAR_LOW_ARM_MARGIN_M = 0.018f; // warn if arm_x - cg_x < 18 mm
    static constexpr float REPEAT_WARN_M = 0.003f;      // warn if repeat run differs > 3 mm

    void start_request();
    void cancel(const char *reason_text, RejectReason rej);
    void reset_window();
    void finish_estimate();
    RejectReason check_gates(float &tho_alloc, float &u_p_stat, float &u_p_tot, float &u_r_stat, Vector3f &gyro_rads) const;
    static const char *reason_str(RejectReason rej);
    void log_m22g(uint8_t st, RejectReason rej, float cx, float cy, float dcx, float dcy,
                  float spr_x, float tho, float up, float ur, uint8_t nwin) const;

    State _state{State::IDLE};
    RC_Channel::AuxSwitchPos _last_rc_pos{RC_Channel::AuxSwitchPos::LOW};
    bool _rc_inited{false};

    uint32_t _start_ms{0};
    uint16_t _settle_cnt{0};
    RejectReason _last_block_reason{RejectReason::NONE};

    // Current window accumulators
    uint16_t _win_cnt{0};
    double _sum_tho{0.0};
    double _sum_up{0.0};
    double _sum_up_tot{0.0};
    double _sum_ur{0.0};
    double _sum_gyr2[3]{0.0, 0.0, 0.0};

    // Completed windows
    uint8_t _win_done{0};
    float _win_cx[NUM_WINDOWS]{};
    float _win_cy[NUM_WINDOWS]{};
    float _win_dcx[NUM_WINDOWS]{};
    float _win_dcy[NUM_WINDOWS]{};
    float _win_tho[NUM_WINDOWS]{};
    float _win_up[NUM_WINDOWS]{};
    float _win_ur[NUM_WINDOWS]{};

    // Latest accepted RAM candidate (never mutates MOT_CG_* in flight)
    bool  _est_valid{false};
    float _est_cg_x{0.0f};
    float _est_cg_y{0.0f};
    bool  _has_prev_est{false};
    float _prev_cg_x{0.0f};
    float _prev_cg_y{0.0f};
};

#endif  // AP_M22_CG_ESTIMATOR_ENABLED
