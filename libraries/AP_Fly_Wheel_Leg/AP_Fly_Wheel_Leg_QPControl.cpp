// QP 力控接入：外环力旋量生成 + 接触 QP 分配 + 轮扭矩/旋翼推力力矩输出缓存。
//
// FWL_QP_MODE=1 影子模式：每拍组装 QP 输入并求解，只写 FWLC 日志，不驱动执行器，
// 用于在不改变现有速度控制行为的前提下核对 QP 数值。
// FWL_QP_MODE=2 力控接管（仅 SITL）：轮子改发扭矩 tau = Ft*r_w/2 ± 偏航差动，
// 旋翼总油门改为 Tr/T_full，俯仰力矩 Mr 通过推力补偿回调按混控俯仰因子直接
// 注入每桨推力（见 AP_Fly_Wheel_Leg_RotorAssist.cpp），原姿态环俯仰通道被置零。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_Arming/AP_Arming.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>

namespace
{

constexpr uint32_t FWL_QPC_SOLVE_PERIOD_US       = 10000U; // QP 求解 100Hz，与数值仿真一致
constexpr uint32_t FWL_QPC_INFEASIBLE_TIMEOUT_MS = 200U;   // 连续不可行超时后退出力控
constexpr float    FWL_QPC_ACCEL_LPF_HZ          = 10.0f;  // 竖直加速度低通，抑制路面/电机振动

// 代价权重与板载基准和数值仿真(fwl_qp_sim/qp_contact_sim.py)一致
constexpr float FWL_QPC_W_FORCE  = 1.0f;
constexpr float FWL_QPC_W_MOMENT = 2.0f;
constexpr float FWL_QPC_R_FT     = 0.02f;
constexpr float FWL_QPC_R_TR     = 0.05f;
constexpr float FWL_QPC_R_MR     = 0.02f;
constexpr float FWL_QPC_S_FT     = 0.05f;
constexpr float FWL_QPC_S_TR     = 0.05f;
constexpr float FWL_QPC_S_MR     = 0.05f;

// 五次时间缩放 chi(s) = 10s^3 - 15s^4 + 6s^5
float quintic_progress(float s)
{
    s = constrain_float(s, 0.0f, 1.0f);
    return ((6.0f * s - 15.0f) * s + 10.0f) * s * s * s;
}

} // namespace

void AP_Fly_Wheel_Leg::reset_qp_force_control()
{
    if (_qp_force_control_engaged) {
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "[FWL][QP] force control disengaged");
    }
    _qp_force_control_engaged = false;
    _qp_output_valid = false;
    _qp_last_output = {};
    _qp_infeasible_start_ms = 0;
    _qp_desired_force_x_n = 0.0f;
    _qp_desired_pitch_moment_nm = 0.0f;
    _qp_thrust_reference_n = 0.0f;
    _qp_left_wheel_torque_cmd_nm = 0.0f;
    _qp_right_wheel_torque_cmd_nm = 0.0f;
    _qp_accel_down_lpf.reset(0.0f);
}

void AP_Fly_Wheel_Leg::update_qp_force_control(uint64_t now_us, float dt_s)
{
    const int8_t qp_mode = _ctrl_params.qp.control_mode.get();
    if (qp_mode <= 0 || !_qp_self_test_passed) {
        if (_qp_output_valid || _qp_force_control_engaged) {
            reset_qp_force_control();
        }
        return;
    }

    const AP_Arming *arming = AP_Arming::get_singleton();
    const bool vehicle_armed = arming == nullptr || arming->is_armed();
    const bool ground_ok = _wheel_control_mode == WheelControlMode_Ground
                           && _wheel_control_enabled
                           && vehicle_armed;

    // 1Hz 状态摘要，便于在地面站确认 QP 影子/接管的实际运行状态
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _qp_last_status_ms >= 1000U) {
        _qp_last_status_ms = now_ms;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL][QP] m%d e%u Ft%.1f Tr%.1f Mr%.2f",
                      (int)qp_mode,
                      _qp_force_control_engaged ? 1U : 0U,
                      (double)_qp_last_output.traction_n,
                      (double)_qp_last_output.thrust_n,
                      (double)_qp_last_output.pitch_moment_nm);
    }

    if (!ground_ok) {
        if (_qp_output_valid || _qp_force_control_engaged) {
            reset_qp_force_control();
        }
        return;
    }

    // 竖直向下加速度：earth-frame 比力 z 分量 + g，低通后用于法向力推导
    const float accel_down_raw = _ahrs->get_accel_ef().z + GRAVITY_MSS;
    _qp_accel_down_lpf.set_cutoff_frequency(FWL_QPC_ACCEL_LPF_HZ);
    _qp_accel_down_mss = _qp_accel_down_lpf.apply(accel_down_raw, dt_s);

    // 期望力旋量(论文式22)：地面平衡用前向位置闭环状态；跳跃轨迹期间改用轨迹目标
    const float k_px = _ctrl_params.qp.wrench_px.get();
    const float k_dx = _ctrl_params.qp.wrench_dx.get();
    const float k_pt = _ctrl_params.qp.wrench_pt.get();
    const float k_dt = _ctrl_params.qp.wrench_dt.get();
    if (_ground_jump_control_active && _ground_jump_log_valid) {
        _qp_desired_force_x_n = k_px * (_ground_jump_log_data.target_pos_x_m - _ground_jump_log_data.actual_pos_x_m)
                                + k_dx * (_ground_jump_log_data.target_vel_x_m_s - _ground_jump_log_data.actual_vel_x_m_s);
    } else if (_xpos_loop_active) {
        _qp_desired_force_x_n = k_px * _xpos_pos_error_m
                                + k_dx * (_xpos_vel_target_m_s - _xpos_forward_vel_m_s);
    } else {
        _qp_desired_force_x_n = 0.0f;
    }
    _qp_desired_pitch_moment_nm = k_pt * (pitch_target - pitch) + k_dt * (0.0f - pitch_rate);

    // 跳跃接触段(预压+伸腿)按进度变量 s 松弛 N_min：N_min^J(s) = (1-chi)N_min + chi*eps_N
    float normal_min_n = MAX(0.0f, _ctrl_params.qp.normal_min_n.get());
    const bool jump_contact_phase = _ground_jump_state == GroundJumpState::Preload
                                    || _ground_jump_state == GroundJumpState::Extend;
    if (jump_contact_phase) {
        const float preload_ms = (float)MAX(1, _ctrl_params.jump.preload_ms.get());
        const float extend_ms = (float)MAX(1, _ctrl_params.jump.extend_ms.get());
        const float state_elapsed_ms = (float)(AP_HAL::millis() - _ground_jump_state_start_ms);
        const float contact_elapsed_ms = _ground_jump_state == GroundJumpState::Preload
                                         ? state_elapsed_ms
                                         : preload_ms + state_elapsed_ms;
        const float chi = quintic_progress(contact_elapsed_ms / (preload_ms + extend_ms));
        const float eps_n = MAX(0.0f, _ctrl_params.qp.normal_eps_n.get());
        normal_min_n = (1.0f - chi) * normal_min_n + chi * eps_n;
    }
    _qp_normal_min_n = normal_min_n;

    // 推力参考跟随驾驶员油门映射（跳跃伸腿时该映射自带油门增强）
    _qp_thrust_reference_n = _qp_pilot_thrust_n;

    // 100Hz 求解；空中收腿(Hold)和收腿返回段接触已消失，不再求解
    const bool contact_valid = _ground_jump_state == GroundJumpState::Idle || jump_contact_phase;
    if (contact_valid && now_us - _qp_last_solve_us >= FWL_QPC_SOLVE_PERIOD_US) {
        _qp_last_solve_us = now_us;

        AP_Fly_Wheel_Leg_QP::Input input {};
        input.mass_kg = MAX(0.1f, _ctrl_params.qp.mass_kg.get());
        input.gravity_mss = GRAVITY_MSS;
        input.pitch_rad = pitch;
        input.accel_down_mss = _qp_accel_down_mss;
        input.contact_arm_m = _ctrl_params.qp.contact_arm_m.get();
        input.friction_mu = MAX(0.0f, _ctrl_params.qp.friction_mu.get());
        input.traction_margin = MAX(0.0f, _ctrl_params.qp.traction_margin.get());
        input.normal_min_n = normal_min_n;
        input.thrust_max_n = MAX(0.0f, _ctrl_params.qp.thrust_contact_max_n.get());
        input.pitch_moment_max_nm = MAX(0.0f, _ctrl_params.qp.pitch_moment_max_nm.get());
        input.traction_max_n = MAX(0.0f, _ctrl_params.qp.traction_max_n.get());
        input.desired_force_x_n = _qp_desired_force_x_n;
        input.desired_pitch_moment_nm = _qp_desired_pitch_moment_nm;
        input.thrust_reference_n = _qp_thrust_reference_n;
        input.previous_traction_n = _qp_last_output.traction_n;
        input.previous_thrust_n = _qp_last_output.thrust_n;
        input.previous_pitch_moment_nm = _qp_last_output.pitch_moment_nm;
        input.wrench_force_weight = FWL_QPC_W_FORCE;
        input.wrench_moment_weight = FWL_QPC_W_MOMENT;
        input.reference_traction_weight = FWL_QPC_R_FT;
        input.reference_thrust_weight = FWL_QPC_R_TR;
        input.reference_moment_weight = FWL_QPC_R_MR;
        input.slew_traction_weight = FWL_QPC_S_FT;
        input.slew_thrust_weight = FWL_QPC_S_TR;
        input.slew_moment_weight = FWL_QPC_S_MR;

        AP_Fly_Wheel_Leg_QP solver;
        AP_Fly_Wheel_Leg_QP::Output output {};
        if (solver.solve(input, output) && output.feasible) {
            _qp_last_output = output;
            _qp_output_valid = true;
            _qp_infeasible_start_ms = 0;
        } else if (_qp_infeasible_start_ms == 0U) {
            _qp_infeasible_start_ms = AP_HAL::millis();
        }

        write_qp_control_log(now_us);
    }

    // 力控接管条件：模式2 + 有可行解 + 非跳跃轨迹接管期(Extend后由原生位置控制器控旋翼)。
    // 实物 Damiao 目前只有速度命令链路，接管仅在 SITL 生效，硬件上模式2等效影子模式。
    bool want_engage = qp_mode >= 2
                       && _qp_output_valid
                       && contact_valid
                       && !ground_jump_trajectory_active();
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    want_engage = false;
#endif
    if (want_engage && _qp_infeasible_start_ms != 0U
        && AP_HAL::millis() - _qp_infeasible_start_ms >= FWL_QPC_INFEASIBLE_TIMEOUT_MS) {
        // 连续不可行：解已过时，退回速度控制
        want_engage = false;
    }

    if (want_engage != _qp_force_control_engaged) {
        _qp_force_control_engaged = want_engage;
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "[FWL][QP] force control %s",
                      want_engage ? "engaged" : "disengaged");
    }

    if (_qp_force_control_engaged) {
        // 轮扭矩命令：牵引力经轮半径换算，左右均分，偏航由小差动扭矩承担
        const float wheel_radius_m = MAX(0.01f, 0.5e-3f * _sys_params.WHEEL_DIAMETER.get());
        const float traction_torque_nm = _qp_last_output.traction_n * wheel_radius_m;
        const float yaw_torque_nm = _ctrl_params.qp.yaw_torque_gain.get() * _yaw_turn_output;
        _qp_left_wheel_torque_cmd_nm = 0.5f * traction_torque_nm + yaw_torque_nm;
        _qp_right_wheel_torque_cmd_nm = 0.5f * traction_torque_nm - yaw_torque_nm;
        // 俯仰力矩全部由 QP 的 Mr 经推力补偿回调注入，原姿态环俯仰通道置零
        if (_motors != nullptr) {
            _motors->set_pitch_scale(0.0f);
        }
    } else {
        _qp_left_wheel_torque_cmd_nm = 0.0f;
        _qp_right_wheel_torque_cmd_nm = 0.0f;
    }
}

void AP_Fly_Wheel_Leg::write_qp_control_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().Write("FWLC",
                       "TimeUS,Md,Eng,Fxd,Mtd,Ft,Tr,Mr,Fe,NMn,Az,Trf,TqL,Msk",
                       "QBBffffffffffI",
                       now_us,
                       (uint8_t)_ctrl_params.qp.control_mode.get(),   // FWLC.Md：QP 力控模式
                       (uint8_t)(_qp_force_control_engaged ? 1 : 0),  // FWLC.Eng：是否接管执行器
                       _qp_desired_force_x_n,                         // FWLC.Fxd：期望前向力，单位 N
                       _qp_desired_pitch_moment_nm,                   // FWLC.Mtd：期望俯仰力矩，单位 N·m
                       _qp_last_output.traction_n,                    // FWLC.Ft：QP 轮牵引力，单位 N
                       _qp_last_output.thrust_n,                      // FWLC.Tr：QP 旋翼总推力，单位 N
                       _qp_last_output.pitch_moment_nm,               // FWLC.Mr：QP 旋翼俯仰力矩，单位 N·m
                       _qp_output_valid && _qp_infeasible_start_ms == 0U ? 1.0f : 0.0f, // FWLC.Fe：当前解可行
                       _qp_normal_min_n,                              // FWLC.NMn：当前 N_min，单位 N
                       _qp_accel_down_mss,                            // FWLC.Az：竖直向下加速度，单位 m/s/s
                       _qp_thrust_reference_n,                        // FWLC.Trf：推力参考，单位 N
                       _qp_left_wheel_torque_cmd_nm,                  // FWLC.TqL：左轮扭矩命令，单位 N·m
                       (uint32_t)_qp_last_output.active_constraint_mask); // FWLC.Msk：活动约束掩码
#else
    (void)now_us;
#endif
}
