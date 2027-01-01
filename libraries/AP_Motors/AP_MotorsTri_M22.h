/// @file	AP_MotorsTri_M22.h
/// @brief	M22 倾转三旋翼：左右臂各有 pitch + roll 两级倾转、臂端共轴双桨；后臂固定单桨，可正反转
#pragma once

#include "AP_Motors_config.h"

#if AP_MOTORS_TRI_M22_ENABLED

#include <AP_Common/AP_Common.h>
#if HAL_LOGGING_ENABLED
#include <atomic>
#endif
#include <AP_Math/AP_Math.h>
#include <Filter/LowPassFilter.h>
#include <SRV_Channel/SRV_Channel.h>
#include "AP_MotorsMatrix.h"
#include "AP_MotorsTri_M22_TiltParams.h"

// 倾转舵机默认输出口，可用 SERVOx_FUNCTION 覆盖
// 专用功能号（SRV_Channel.h 中 190-193）：右 pitch=k_m22_rightPitch，右 roll=k_m22_rightRoll，
//                左 pitch=k_m22_leftPitch，左 roll=k_m22_leftRoll
#define AP_MOTORS_TRI_M22_SERVO_RP   CH_6
#define AP_MOTORS_TRI_M22_SERVO_RR   CH_7
#define AP_MOTORS_TRI_M22_SERVO_LP   CH_8
#define AP_MOTORS_TRI_M22_SERVO_LR   CH_9

// 倾转舵机 PWM 满量程角度（度）
#define AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX  180
#define AP_MOTORS_TRI_M22_ROLL_ANGLE_MAX   90

/// @class      AP_MotorsTri_M22
/// @details    电机：0 右上、1 右下、2 左上、3 左下（共轴，上下反转）、4 后桨（可正反转，PWM 1500 停转）
///             舵机：0 右 pitch、1 右 roll、2 左 pitch、3 左 roll（roll 挂在 pitch 件上）
///             定点变姿：pitch 舵机反向补偿机体俯仰，推力矢量保持朝上；前向力/侧向力由倾转角给出
class AP_MotorsTri_M22 : public AP_MotorsMatrix {
public:

    AP_MotorsTri_M22(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT) :
        AP_MotorsMatrix(speed_hz)
    {
        AP_Param::setup_object_defaults(this, var_info);
        _singleton = this;
    };

    static AP_MotorsTri_M22 *get_singleton() { return _singleton; }

    // Diagnostic & estimator snapshot from wrench allocator (400 Hz)
    struct AllocDiag {
        float tho_req;        // requested throttle before voltage compensation
        float tho_alloc;      // allocated throttle (_throttle_out = k / comp_gain)
        float comp_gain;      // voltage/altitude thrust compensation gain
        float pitch_in;       // normalized pitch command (_pitch_in + _pitch_in_ff)
        float pitch_jff;      // arm tilt inertia pitch feedforward
        float pitch_vff;      // forward velocity pitch feedforward
        float rear_req;       // requested rear thrust before LPF (-1..1)
        float rear_filt;      // filtered rear thrust after LPF (-1..1)
        float s_rp;           // roll/pitch allocator scaling (0..1)
        float s_y;            // yaw allocator scaling (0..1)
        uint8_t lim_mask;     // bit0=wrench_active, bit1=any_limited, bit2=thr_lim, bit3=rp_scaled, bit4=yaw_scaled, bit5=rear_clip, bit6=joint_clip
        float beta_qsplit;    // applied left/right coax spin split (MOT_ALC_QSPLIT)
        float front_max_T;    // max raw front motor thrust (0..1, >1 means clipped)
        bool wrench_active;
        bool any_limited;
    };

    bool get_alloc_diag(AllocDiag &out) const {
        out = _alloc_diag;
        return _alloc_diag.wrench_active;
    }

    // Route-2 fixed physical body-frame diagnostics snapshot (400 Hz for M22B log)
    struct BodyDiag {
        float k_tot;
        float thr_out;
        float sigma_min;
        Vector3f tau_des;
        Vector3f tau_ach;
        uint8_t meas_ang_ok;
        uint8_t sat_mask;
        bool failsafe_active;
        bool valid;
    };

    // Allocator headroom snapshot for Mode 30 contact-force interlock (T1-2), updated every
    // output_armed_wrench_alloc_body() tick under _achieved_sem. valid is false when the Route-2
    // body-frame allocator is not running or the snapshot is older than 100 ms.
    struct ContactHeadroom {
        float front_max_T;    // max raw front motor thrust (normalized 0..1)
        float s_par;          // spin/yaw (parallel torque) scaling 0..1
        float s_perp;         // diff-lift/pitch (perpendicular torque) scaling 0..1
        float beta_qsplit;    // applied left/right spin split
        bool rear_sat;        // rear prop command or curve saturated
        bool valid;
    };
    ContactHeadroom get_contact_headroom() const;

    void set_body_frame_active(bool active);
    bool get_body_frame_active() const { return _body_frame_active.load(std::memory_order_acquire); }
    void clear_body_alloc_fault() { _body_alloc_fault_latched = false; }
    bool body_alloc_fault_latched() const { return _body_alloc_fault_latched; }
    bool get_body_diag(BodyDiag &out) const {
        out = _body_diag;
        return _body_diag.valid;
    }

    // Active CG offset relative to nominal CAD CG (body FRD, m). In V1 equals configured MOT_CG_*.
    Vector3f get_active_cg() const { return Vector3f(_cg_x.get(), _cg_y.get(), _cg_z.get()); }
    float get_nominal_arm_x() const { return _arm_x.get(); }
    float get_nominal_rear_x() const { return _rear_x.get(); }
    float get_nominal_k_roll() const { return 2.0f * _arm_y.get(); }
    float get_nominal_k_pitch() const { return -_rear_x.get() * _rear_thrust_ratio.get(); }

    enum MotorIndex {
        R_UP   = 0,   // 右臂上桨
        R_DOWN = 1,   // 右臂下桨
        L_UP   = 2,   // 左臂上桨
        L_DOWN = 3,   // 左臂下桨
        REAR   = 4,   // 后桨（可正反转）
        MotorIndex_COUNT,
    };

    enum TiltIndex {
        R_PITCH = 0,  // 右臂 pitch
        R_ROLL  = 1,  // 右臂 roll
        L_PITCH = 2,  // 左臂 pitch
        L_ROLL  = 3,  // 左臂 roll
        TiltIndex_COUNT,
    };

    void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
    void set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type) override;
    void set_update_rate(uint16_t speed_hz) override;
    void output_to_motors() override;
#if HAL_LOGGING_ENABLED
    void Log_Write() override;
#endif
    uint32_t get_motor_mask() override;
    bool get_achieved_rpy_output(Vector3f &rpy_out, uint8_t &sat_mask) const override;
    Vector3f get_achieved_rpy_b0_scale() const override;
    bool get_body_axis_gain_blend(float &w_spin_x, float &w_spin_z,
                                  float &k_x, float &k_z,
                                  float &k_diff, float &k_spin) const override;
    bool get_body_thrust_xz_basis(float &c, float &s,
                                  float &k_x, float &k_z,
                                  float &k_diff, float &k_spin,
                                  bool &lim_diff, bool &lim_spin) const override;
    float get_alloc_spin_scale() const;
    bool arming_checks(size_t buflen, char *buffer) const override;

    static const struct AP_Param::GroupInfo var_info[];

    // 与 AP_MotorsTri_Tilt 相同的接口，6DoF 姿态控制器和 tritilt_update() 通过它们工作
    void set_roll_pitch(float roll_deg, float pitch_deg) override;
    virtual int8_t get_tilt_enable() override { return (_tp != nullptr) ? _tp->enable.get() : 0; }
    virtual int8_t get_lateral_enable() override { return (_tp != nullptr) ? _tp->lat_en.get() : 0; }
    float get_rear_thrust_ratio() const override { return _thrust[REAR]; }
    virtual float get_tilt_max_deg() override { return (_tp != nullptr) ? _tp->pit_max.get() : 0.0f; }

    // 变姿和关节参数（TTLT_ 组，归 Copter 所有）。分配电机后马上设置；没设置时不允许解锁
    bool rear_reversible() const { return _rear_reversible.get() != 0; }
    bool rear_motor_test_active(uint16_t pwm) const;
    void set_throttle_passthrough_for_esc_calibration(float throttle_input) override;
    void set_tilt_params(const AP_MotorsTri_M22_TiltParams *tp) { _tp = tp; }
    float get_est_body_x_thrust_ratio() const override { return _est_body_x_thrust_ratio; }
    bool thrust_dir_supported() const override { return _alloc_enable.get() == 1 && _alloc_force3d.get() == 1; }

    // 输出一路倾转舵机，svo_out_cd 单位厘度，内部处理反向和零位偏置
    void servoOutput(enum TiltIndex servo_index, float svo_out_cd);

protected:
    void setup_motors(motor_frame_class frame_class, motor_frame_type frame_type) override;
    void output_armed_stabilizing() override;
    void thrust_compensation(void) override;

    const char* _get_frame_string() const override { return "TRI_M22"; }
    const char* get_type_string() const override { return "M22-Tilt"; }

    // motor_seq 1-5 测电机，6-9 测舵机
    virtual void _output_test_seq(uint8_t motor_seq, int16_t pwm) override;
    uint32_t _rear_test_ms = 0;
    uint16_t _rear_test_pwm = 0;

    // 当前姿态偏置，弧度
    float _roll_offset;
    float _pitch_offset;

private:

    // MOT_ 参数（电机混控）
    AP_Float _yaw_torque_factor;      // 共轴差速偏航系数
    AP_Float _coax_downwash;          // 共轴下洗偏航-滚转解耦系数（>0 增大上桨、减小下桨偏航差速）
    AP_Int8  _rear_reversible;        // 后桨是否按可正反转输出（1 是，PWM 1500 停转）

    AP_Float _rear_filt_hz;
    LowPassFilterFloat _rear_thrust_lpf;

    // 俯仰前馈：前臂倾转惯性反作用力矩（ARM_JFF）与前飞速度气动/下洗力矩（PITCH_VFF）
    AP_Float _arm_jff;                // 臂端俯仰角加速度惯性前馈（s^2/rad）
    AP_Float _pitch_vff;              // 前飞速度俯仰气动/下洗前馈（s/m）
    float _arm_pitch_lpf1;
    float _arm_pitch_lpf2;
    bool  _arm_pitch_ff_init;
    LowPassFilterFloat _fwd_vel_lpf;
    bool  _fwd_vel_ff_init;

    // TTLT_ 参数（变姿和关节），见 AP_MotorsTri_M22_TiltParams.h
    const AP_MotorsTri_M22_TiltParams *_tp = nullptr;

    // 力和力矩分配（MOT_ALC_EN=1）的参数，位置都相对质心，前右下机体系，单位 m
    AP_Int8  _alloc_enable;           // 0 用旧混控，1 用力和力矩分配
    AP_Float _alloc_tangential_w;     // 臂端切向力的权重，越大越少用差动倾转出偏航
    AP_Float _arm_x;                  // 右臂推力作用点（左臂 y 取反）
    AP_Float _arm_y;
    AP_Float _arm_z;
    AP_Float _rear_x;                 // 后桨推力作用点
    AP_Float _rear_z;
    AP_Float _alloc_km;               // 反扭矩和推力之比，m
    AP_Float _rear_thrust_ratio;      // 后桨最大推力 / 单个前桨最大推力
    AP_Int8  _alloc_force3d;          // 1 时位置环直接给三维推力方向（6DoF 姿态控制器按当前姿态转到控制系）
    AP_Float _cg_x;                   // 相对名义质心的 X 偏移（前为正，m）
    AP_Float _cg_y;                   // 相对名义质心的 Y 偏移（右为正，m）
    AP_Float _cg_z;                   // 相对名义质心的 Z 偏移（下为正，m）
    AP_Float _rear_expo;              // 后桨独立推力曲线指数（<0 沿用 MOT_THST_EXPO，0~0.95 独立生效）
    AP_Float _alloc_qsplit;           // 左右臂共轴自旋分摊上限 beta_max（0 关闭，0~0.5）

    float apply_rear_thrust_curve(float thrust_mag) const;
    float remove_rear_thrust_curve(float throttle_mag) const;

    float coax_downwash() const {
        const float raw = _coax_downwash.get();
        return isfinite(raw) ? constrain_float(raw, -0.5f, 0.5f) : 0.0f;
    }

    void reset_pitch_ff_state();
    float calc_arm_inertia_ff(float alpha_cmd_rad);
    float calc_pitch_vel_ff();

    struct WrenchAllocParams;
    WrenchAllocParams wrench_alloc_params() const;
    bool wrench_alloc_hover_check() const;
    bool wrench_alloc_body_envelope_check() const;
    // 参数非法或分配求解失败时返回 false，由调用方退回旧混控（仅 TTLT_FRAME==0）
    bool output_armed_wrench_alloc();
    // Route-2 固定机体系分配（仅 TTLT_FRAME==1）；失败后硬进 output_body_frame_alloc_failsafe()，绝不回旧混控
    bool output_armed_wrench_alloc_body();
    void output_body_frame_alloc_failsafe();
    void update_body_achieved_torque(bool rear_rev);

    // 计算结果
    float _thrust[MotorIndex_COUNT];          // 4 个共轴电机 0..1；后桨为 -1..1
    float _tilt_angle_rad[TiltIndex_COUNT];   // 4 路舵机角度，弧度
    float _rpy_out[MotorIndex_COUNT];         // 混控后的 RPY 输出（不含油门）

#if HAL_LOGGING_ENABLED
    std::atomic<uint8_t> _log_limits{0};
#endif
    Vector3f _achieved_rpy;                   // 分配及限幅后实际实现的归一化 R/P/Y 控制量（不含模型前馈）
    uint8_t  _achieved_rpy_sat_mask;          // bit0=R, bit1=P, bit2=Y 饱和标志
    bool     _achieved_rpy_valid;
    static AP_MotorsTri_M22 *_singleton;
    AllocDiag _alloc_diag{};
    float _rear_filt_last{0.0f};
    bool  _joint_limited_cycle{false};
    float _est_body_x_thrust_ratio;
    bool  _servos_assigned;

    // Route-2 fixed physical body-frame allocator state
    struct BodyAllocCtx {
        bool valid;
        float comp_gain;
        float k_x;
        float k_y;
        float k_z;
        float k_x_ref;
        float k_z_ref;
        float pitch_jff;
        float pitch_vff;
        float k_tot;
        float thr_out;
        float sigma_min;
        float s_perp;
        float s_par;
        Vector3f d_hat_B;
        Vector3f tau_des_B;
        Vector3f r_right_b;
        Vector3f r_left_b;
        Vector3f r_rear_b;
        float rear_tr;
        float km;
        float coax_dw;
        float u6_cmd;
        bool front_cmd_sat;
        bool rear_cmd_sat;
        bool lim_perp;
        bool lim_par;
        float c_xz;
        float s_xz;
    };

    mutable HAL_Semaphore _achieved_sem;
    std::atomic<bool> _body_frame_active{false};
    bool _body_alloc_fault_latched{false};
    bool _body_alloc_failsafe_cycle{false};
    Vector3f _t2_prev{0.0f, 1.0f, 0.0f};
    float _xz_c_state{1.0f};
    float _xz_s_state{0.0f};
    bool  _xz_frozen{false};
    bool  _xz_recovering{false};
    uint32_t _warn_wt_clamp_ms{0};
    bool _t2_prev_valid{false};
    float _arm_pitch_prev_rad[2]{0.0f, 0.0f};
    bool _arm_pitch_prev_valid{false};
    // MOT_ALC_QSPLIT output stage (P2-7): gate hysteresis 3.0/2.5 deg, 0.20/0.17 and beta slew <= 2 /s
    float _qsplit_beta_prev{0.0f};
    bool  _qsplit_gate_off_prev{true};
    bool  _qsplit_prev_valid{false};
    float _tilt_clamped_phys_rad[TiltIndex_COUNT]{};
    BodyAllocCtx _body_ctx{};
    BodyDiag _body_diag{};
    ContactHeadroom _headroom{};      // guarded by _achieved_sem
    uint32_t _headroom_ms{0};         // guarded by _achieved_sem
};

#endif  // AP_MOTORS_TRI_M22_ENABLED
