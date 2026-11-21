#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>

// TriTilt tilt-servo pitch control state and tunable parameters.
// Lifetime is owned by Copter::_tritilt; registered in ParametersG2 as TTLT_.
struct TriTiltState {
    static const AP_Param::GroupInfo var_info[];

    // Tunable parameters (prefix TTLT_ in GCS)
    AP_Float rate_max;      // TTLT_RATE_MAX: max manual pitch rate (deg/s)
    AP_Float rtz_rate;      // TTLT_RTZ_RATE: return-to-zero pitch rate (deg/s)
    AP_Int8  est_mode;      // TTLT_EST: 0 旋转 IMU 和罗盘，1 偏置加在 AHRS 视图上（仅 M22）
    AP_Float magb_yaw;      // TTLT_MAGB_YAW: 用磁力计定航向时，大角度变姿前要求的航向变化（度），0 不检查（仅 M22）
    AP_Float magb_pit;      // TTLT_MAGB_PIT: 航向变化不够时允许的最大俯仰偏置（度）
    AP_Int8  magb_save;     // TTLT_MAGB_SAVE: 1 上锁时把 EKF 学到的机体磁零偏存进 COMPASS_OFS

    enum class State : uint8_t {
        IDLE = 0,
        HOLD,
        MANUAL,
        RTZ_WAIT,
        RTZ_ACTIVE,
        GOTO_TARGET,   // move toward cmd_value at cmd_rate, then hold
    } state;

    float    pitch_off_deg;

    // MAVLink command fields
    bool     cmd_pending;
    float    cmd_value;  // target angle (deg)
    float    cmd_rate;   // motion rate (deg/s); 0 = use TTLT_RATE_MAX default

    // Set true once the pitch stick has been centered after power-on.
    // Manual rate commands are blocked until this is true.
    bool pitch_stick_armed;

    // Set true when RTZ completes (pitch at zero). Cleared when the RTZ
    // switch goes low. Prevents RTZ from re-triggering while switch stays high.
    bool rtz_needs_reset;

    // Throttle-limited warning timestamps
    uint32_t warn_stick_not_armed_ms;
    uint32_t warn_center_stick_ms;
    uint32_t warn_switch_low_ms;
    uint32_t named_float_send_ms;
    uint32_t contact_float_send_ms;

    // Boundary notification flags (fire once on entry)
    bool upper_limit_reported;
    bool lower_limit_reported;
    bool zero_position_reported;

    // 当前生效的实现方式：true 为 AHRS 视图。只在上锁时按 TTLT_EST 更新，飞行中不切换
    bool est_view;

    // 机体磁零偏可观测性（见 tri_tilt.cpp tritilt_mag_bias_update）
    bool     magb_observable;     // 本次飞行里航向已经转够 TTLT_MAGB_YAW
    bool     magb_tracking;       // 正在记录航向变化
    float    magb_yaw_ref_deg;    // 开始记录时的航向
    uint32_t magb_reset_ms;       // 上次 EKF 航向重置的时间，变了就重新记录
    Vector3f magb_ofs_last;       // 上次看到的 COMPASS_OFS，变了就重新记录
    bool     magb_was_armed;
    // 上锁时要保存的磁力计零偏
    bool     magb_save_valid;
    uint8_t  magb_save_idx;
    Vector3f magb_save_ofs;
    uint32_t warn_magb_ms;

    // 电机舱磁干扰：地面学习和飞行中补偿（m22_magcal.cpp）
    AP_Int8     magc_run;           // TTLT_MAGC_RUN：设 1 开始地面学习，结束后自动回 0
    AP_Int8     magc_en;            // TTLT_MAGC_EN：1 按舵机角补偿，学习成功后自动设 1
    AP_Vector3f magc_a[3];          // TTLT_MCn_A：干扰 = A·(1-cosα) + B·sinα + C·(1-cos2α) + D·sin2α，mGauss，n 为磁力计
    AP_Vector3f magc_b[3];          // TTLT_MCn_B
    AP_Vector3f magc_c[3];          // TTLT_MCn_C：二阶项 C·(1-cos2α) + D·sin2α
    AP_Vector3f magc_d[3];          // TTLT_MCn_D
    uint8_t  magc_step;             // 当前角度序号，0 表示没在学习
    uint32_t magc_step_ms;          // 进入当前角度的时间
    Vector3f magc_sum[3];           // 当前角度的磁场累加
    uint16_t magc_n[3];
    uint32_t magc_last_us[3];       // 上次累加的磁力计采样时间，避免重复累加
    bool     magc_moved;            // 学习过程中飞机动过
    Vector3f magc_acc_sum;          // 当前角度采样窗口里的加速度计累加
    uint16_t magc_acc_n;
    Vector3f magc_acc0;             // 第一个角度的平均加速度（重力方向），用来判断飞机有没有被动过
    float    magc_gyro_max;         // 采样窗口里的最大角速度（°/s）
    float    magc_tilt_max;         // 横滚、俯仰相对开始时的最大变化（°）
    Vector3f magc_field[24][3];     // 每个角度的平均磁场

    TriTiltState();
};
