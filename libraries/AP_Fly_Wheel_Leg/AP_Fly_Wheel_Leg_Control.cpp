// 轮腿平衡、前向位置闭环和遥控目标实现。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <RC_Channel/RC_Channel.h>

namespace
{

constexpr uint32_t FWL_SPEED_LOOP_PERIOD_US = 10000U;
constexpr uint32_t FWL_ANGLE_LOOP_PERIOD_US = 2500U;
constexpr uint16_t FWL_PWM_MIDDLE = 1500;
constexpr uint16_t FWL_PWM_MAX = 2000;
constexpr uint16_t FWL_RC_DEADZONE = 20;
constexpr float FWL_ROTOR_PITCH_GAIN_MIN = 0.20f;
constexpr float FWL_JUMP_ROTOR_PITCH_GAIN = 0.60f;
constexpr uint32_t FWL_JUMP_ROTOR_GAIN_RAMP_MS = 150U;
constexpr float FWL_LQR_X_ARM_SPEED = 0.15f;  // LQR 位置项开始积分的轮速阈值 (rad/s)

}

void AP_Fly_Wheel_Leg::reset_controllers()
{
    _lqr_wheel_cmd   = 0.0f;
    _lqr_x           = 0.0f;
    _lqr_accel       = 0.0f;
    _lqr_active_last = false;
    wheel_speed_target = 0.0f;
    wheel_speed_target_accel = 0.0f;
    _accel_ff_lpf.reset(0.0f);
    wheel_speed_request = 0.0f;
    _left_wheel_speed_body = 0.0f;
    _right_wheel_speed_body = 0.0f;
    _left_wheel_speed_cmd = 0.0f;
    _right_wheel_speed_cmd = 0.0f;
    _speed_error_integral = 0.0f;
    _speed_output = 0.0f;
    _angle_output = 0.0f;
    _speed_p_term = 0.0f;
    _speed_i_term = 0.0f;
    _pitch_angle_p_term = 0.0f;
    _pitch_rate_p_term = 0.0f;
    _wheel_pitch_gain = 1.0f;
    _rotor_pitch_gain = 1.0f;
    _wheel_pitch_output = 0.0f;
    if (_motors != nullptr) {
        _motors->set_pitch_scale(1.0f);
    }
    _leg_balance_pwm = 0.0f;
    _leg_pid_saturated_last = false;
    _leg_pt_lpf.reset(0.0f);
    _leg_out_lpf.reset(0.0f);
    _roll_balance_pwm = 0.0f;
    _roll_pid_saturated_last = false;
    pitch_target = 0.0f;
    pitch_rate_target = 0.0f;
    roll_target = 0.0f;
    yaw_target = yaw;
    yaw_target_valid = false;
    _yaw_turn_output = 0.0f;
    _forward_pos_target_valid = false;
    _forward_pos_target_ne_m.zero();
    _forward_pos_error_i_m_s = 0.0f;
    _xpos_loop_active = false;
    _xpos_pilot_vel_target_m_s = 0.0f;
    _xpos_target_pos_m = 0.0f;
    _xpos_pos_m = 0.0f;
    _xpos_pos_error_m = 0.0f;
    _xpos_vel_target_m_s = 0.0f;
    _xpos_forward_vel_m_s = 0.0f;
    _xpos_vel_error_m_s = 0.0f;
    _xpos_vel_i_term_rad = 0.0f;
    _xpos_vel_pid_saturated_last = false;
    _xpos_forward_accel_mss = 0.0f;
    _xpos_pitch_cmd_rad = 0.0f;
    _ctrl_params.xpos.velocity_pid.reset_I();
    _ctrl_params.xpos.velocity_pid.reset_filter();
    _ctrl_params.balance.pitch_rate_pid.reset_I();
    _ctrl_params.balance.pitch_rate_pid.reset_filter();
    _ctrl_params.assist_pitch.pitch_rate_pid.reset_I();
    _ctrl_params.assist_pitch.pitch_rate_pid.reset_filter();
    _ctrl_params.balance.speed_pid.reset_I();
    _ctrl_params.balance.speed_pid.reset_filter();
    _ctrl_params.leg.leg_pid.reset_I();
    _ctrl_params.leg.leg_pid.reset_filter();
    _ctrl_params.roll.roll_pid.reset_I();
    _ctrl_params.roll.roll_pid.reset_filter();
}

/**
 * @brief 速度伺服 LQR 全状态反馈
 *
 * 达妙速度模式跟随很紧，可把轮角加速度当作控制量：
 *   a = -(K_TH*θ + K_THD*θ' + K_W*(ω-ω_t) + K_X*x)，x = ∫(ω-ω_t)dt
 * 再积分为轮速命令。相比串级 PID 没有"轮速->俯仰目标->轮速"的代数正反馈，
 * 速度与位置项可直接抑制刹车反冲。增益由离线 LQR 设计给出（FWL_LQR_*）。
 */
void AP_Fly_Wheel_Leg::update_lqr_balance(float pitch_rad, float pitch_rate_rad_s,
                                          float wheel_speed_rad_s, float dt_s)
{
    const AP_Fly_Wheel_Leg_LQR_Params &p = _ctrl_params.lqr;
    const float rate_hz = MAX(0.0f, p.rate_lpf_hz.get());
    if (!_lqr_active_last) {
        // 刚切入 LQR：命令从当前实际轮速起步，位置误差清零，避免切换瞬间跳变
        _lqr_wheel_cmd    = wheel_speed_rad_s;
        _lqr_x            = 0.0f;
        _lqr_x_armed      = false;
        _lqr_entry_speed  = wheel_speed_rad_s;
        _lqr_rate_lpf.reset(pitch_rate_rad_s);
        _lqr_active_last  = true;
    }
    const float wheel_speed_limit = MAX(1.0f, _damiao_params.vel_max.get());
    const float x_max = MAX(0.0f, p.x_max.get());
    const float speed_err = wheel_speed_rad_s - wheel_speed_target;

    // 位置项在车真正停下（轮速接近 0 或已过零反向）之后才开始积分：
    // 若从切入瞬间就积分，刹车冲过切入点后位置项会把车往回拉，造成缓慢回退。
    if (!_lqr_x_armed) {
        const bool near_stop = fabsf(wheel_speed_rad_s) < FWL_LQR_X_ARM_SPEED;
        const bool crossed_zero = wheel_speed_rad_s * _lqr_entry_speed < 0.0f;
        _lqr_x_armed = near_stop || crossed_zero;
        _lqr_x = 0.0f;
    } else {
        _lqr_x = constrain_float(_lqr_x + speed_err * dt_s, -x_max, x_max);
    }

    // 俯仰角速度低通，抑制 K_THD 放大的高频噪声与机构共振（实测出现过加速度命令 ±A_MAX 来回打满）
    float pitch_rate_f = pitch_rate_rad_s;
    if (rate_hz > 0.0f) {
        _lqr_rate_lpf.set_cutoff_frequency(rate_hz);
        pitch_rate_f = _lqr_rate_lpf.apply(pitch_rate_rad_s, dt_s);
    }

    const float theta = pitch_rad - radians(p.pitch_ofs.get());
    const float accel_max = MAX(1.0f, p.accel_max.get());
    _lqr_accel = constrain_float(-(p.k_th.get() * theta
                                   + p.k_thd.get() * pitch_rate_f
                                   + p.k_w.get() * speed_err
                                   + p.k_x.get() * _lqr_x),
                                 -accel_max, accel_max);
    _lqr_wheel_cmd = constrain_float(_lqr_wheel_cmd + _lqr_accel * dt_s,
                                     -wheel_speed_limit, wheel_speed_limit);
}

float AP_Fly_Wheel_Leg::get_radio_yaw_rate_target() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return 0.0f;
    }

    const int8_t turn_channel = _channel_params.turn_channel.get();
    if (turn_channel <= 0) {
        return 0.0f;
    }

    const uint16_t turn_pwm = read_rc_pwm(turn_channel, FWL_PWM_MIDDLE);
    const float turn_input = constrain_float(((float)turn_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                             -1.0f,
                             1.0f);
    if (fabsf(turn_input) <= 0.05f) {
        return 0.0f;
    }

    return turn_input * radians(MAX(0.0f, _ctrl_params.yaw.turn_speed_limit.get()));
}

void AP_Fly_Wheel_Leg::update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
        float wheel_speed_rad_s,
        float dt_s,
        bool hold_integrator)
{
    const float safe_dt = MAX(dt_s, 1.0e-3f);
    const bool ground_mode = _wheel_control_mode == WheelControlMode_Ground;
    // 最简跳跃（模式 0）预压期间不锁杆量：驾驶员保持前倾/后倾姿态触发蹬腿，
    // 起跳方向由蹬腿瞬间的机体俯仰角决定。
    const bool jump_ground_preload_active = ground_mode
                                            && _ground_jump_state == GroundJumpState::Preload
                                            && ground_jump_trajectory_mode() != 0;
    const bool jump_pitch_control_active = ground_mode && _ground_jump_control_active;

    if (hold_integrator) {
        _ctrl_params.balance.speed_pid.reset_I();
        _ctrl_params.balance.pitch_rate_pid.reset_I();
        _ctrl_params.assist_pitch.pitch_rate_pid.reset_I();
        _ctrl_params.leg.leg_pid.reset_I();
        _ctrl_params.roll.roll_pid.reset_I();
    }

    const uint64_t now_us = AP_HAL::micros64();
    const uint64_t speed_dt_us = now_us - _state.last_speed_loop_us;
    const bool speed_loop_enabled = _wheel_control_mode != WheelControlMode_Ground || !_ground_rotor_assist_pitch_only_active;
    if (speed_loop_enabled && speed_dt_us >= FWL_SPEED_LOOP_PERIOD_US) {
        const float speed_dt = constrain_float(speed_dt_us * 1.0e-6f, 0.001f, 0.1f);
        _state.last_speed_loop_us = now_us;
        // Flight 模式（地面待起飞/刚落地）冻结速度环积分。344 号日志：旋翼一升油门，
        // 轮速出现持续小偏差，I 项无界积分把俯仰目标一路拉到 -87°，平衡环忠实追踪
        // 目标把机身压到前倾倒地。地面待起飞阶段轮速存在稳态偏差是正常的，不应积分。
        const bool flight_speed_i_hold = _wheel_control_mode == WheelControlMode_Flight;
        _speed_output = _ctrl_params.balance.speed_pid.update_all(wheel_speed_target,
                        wheel_speed_rad_s,
                        speed_dt,
                        hold_integrator || flight_speed_i_hold);
    } else if (!speed_loop_enabled) {
        _ctrl_params.balance.speed_pid.reset_I();
        _ctrl_params.balance.speed_pid.reset_filter();
        _speed_output = 0.0f;
    }

    const bool assist_pitch_params_active = !speed_loop_enabled;
    const float active_pitch_limit_deg = assist_pitch_params_active
                                         ? _ctrl_params.assist_pitch.pitch_limit_deg.get()
                                         : _ctrl_params.balance.pitch_limit_deg.get();

    if (jump_pitch_control_active) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_vel_pid_saturated_last = false;
        _ctrl_params.xpos.velocity_pid.reset_I();
        _ctrl_params.xpos.velocity_pid.reset_filter();
        _xpos_loop_active = false;
        pitch_target = (_ground_jump_state == GroundJumpState::Extend) ? _ground_jump_takeoff_pitch_rad : 0.0f;
    } else if (jump_ground_preload_active) {
        if (!get_forward_position_pitch_target(active_pitch_limit_deg, safe_dt, hold_integrator, pitch_target)) {
            pitch_target = 0.0f;
        }
    } else if (_channel_params.pitch_target_channel.get() > 0) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_vel_pid_saturated_last = false;
        _ctrl_params.xpos.velocity_pid.reset_I();
        _ctrl_params.xpos.velocity_pid.reset_filter();
        _xpos_loop_active = false;
        pitch_target = get_radio_pitch_target(active_pitch_limit_deg);
    } else if (!speed_loop_enabled) {
        if (!get_forward_position_pitch_target(active_pitch_limit_deg, safe_dt, hold_integrator, pitch_target)) {
            pitch_target = get_radio_pitch_target_from_speed_channel(active_pitch_limit_deg);
        }
    } else {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_vel_pid_saturated_last = false;
        _ctrl_params.xpos.velocity_pid.reset_I();
        _ctrl_params.xpos.velocity_pid.reset_filter();
        _xpos_loop_active = false;
        // 速度环输出必须限幅后才能作为俯仰目标（原先无限幅，见上方 344 号日志注释）。
        // Flight 模式在地面只需要小倾角保持平衡，进一步收紧到 ±5°，防止旋翼扰动下
        // 速度环把机身压倒；Ground 模式沿用平衡俯仰限幅参数。
        const float speed_pitch_limit_deg = (_wheel_control_mode == WheelControlMode_Flight)
                                            ? MIN(5.0f, active_pitch_limit_deg)
                                            : active_pitch_limit_deg;
        // 加速度前馈：目标轮速正向加速需要机身负俯仰（与 -_speed_output 同号），
        // 打杆瞬间直接给出倾角目标，不必等速度误差积累；仅 Ground 档生效。
        const float accel_pitch_ff_rad = (_wheel_control_mode == WheelControlMode_Ground)
                                         ? -radians(_ctrl_params.balance.accel_pitch_ff.get() * wheel_speed_target_accel)
                                         : 0.0f;
        pitch_target = constrain_float(-_speed_output + accel_pitch_ff_rad,
                                       -radians(speed_pitch_limit_deg),
                                       radians(speed_pitch_limit_deg));
    }

    const float pitch_error = degrees(pitch_target - pitch_rad);
    if (now_us - _state.last_angle_loop_us >= FWL_ANGLE_LOOP_PERIOD_US) {
        _state.last_angle_loop_us = now_us;
        const float pitch_p = assist_pitch_params_active
                              ? _ctrl_params.assist_pitch.pitch_p.get()
                              : _ctrl_params.balance.pitch_p.get();
        _pitch_angle_p_term = pitch_p * pitch_error;
        pitch_rate_target = _pitch_angle_p_term;
    }

    const float pitch_rate_deg_s = degrees(pitch_rate_rad_s);
    AC_PID &active_pitch_rate_pid = assist_pitch_params_active
                                    ? _ctrl_params.assist_pitch.pitch_rate_pid
                                    : _ctrl_params.balance.pitch_rate_pid;
    AC_PID &idle_pitch_rate_pid = assist_pitch_params_active
                                  ? _ctrl_params.balance.pitch_rate_pid
                                  : _ctrl_params.assist_pitch.pitch_rate_pid;
    idle_pitch_rate_pid.reset_I();
    idle_pitch_rate_pid.reset_filter();

    const bool wheel_pitch_integrator_hold = hold_integrator || jump_pitch_control_active;
    _pitch_rate_p_term = active_pitch_rate_pid.update_all(pitch_rate_target,
                         pitch_rate_deg_s,
                         safe_dt,
                         wheel_pitch_integrator_hold);
    _angle_output = _pitch_rate_p_term;

    // LQR 全状态反馈：仅未解锁 Ground 档、非跳跃状态生效，此时覆盖串级 PID 的轮速输出。
    // 模式 1：始终 LQR；模式 2（混合）：打杆行驶用串级 PID（前馈跟踪好），
    // 杆回中且目标轮速归零后切到 LQR 刹停并定点（抑制刹车反冲）。
    const int8_t lqr_mode = _ctrl_params.lqr.mode.get();
    const bool stick_centered = fabsf(wheel_speed_request) < 0.05f && fabsf(wheel_speed_target) < 0.05f;
    const bool lqr_active = lqr_mode > 0
                            && (lqr_mode != 2 || stick_centered)
                            && ground_mode
                            && !_ground_rotor_assist_pitch_only_active
                            && !jump_pitch_control_active
                            && !jump_ground_preload_active;
    if (lqr_active) {
        update_lqr_balance(pitch_rad, pitch_rate_rad_s, wheel_speed_rad_s, safe_dt);
        _ctrl_params.balance.speed_pid.reset_I();
        active_pitch_rate_pid.reset_I();
        _speed_output  = 0.0f;
        pitch_target   = radians(_ctrl_params.lqr.pitch_ofs.get());
        // 最终轮速命令 = 目标轮速前馈 + _angle_output，因此这里扣除前馈
        _angle_output  = _lqr_wheel_cmd - wheel_speed_target;
    } else {
        if (_lqr_active_last) {
            // LQR -> 串级 无扰切换：把角速度环积分设成使本周期输出等于 LQR 最后的轮速命令
            const float p_part = _pitch_rate_p_term - active_pitch_rate_pid.get_i();
            active_pitch_rate_pid.set_integrator(_lqr_wheel_cmd - wheel_speed_target - p_part);
            _angle_output = _lqr_wheel_cmd - wheel_speed_target;
        }
        _lqr_active_last = false;
    }

    if (jump_pitch_control_active && _ground_jump_state == GroundJumpState::Hold) {
        // 空中（收腿等待落地）阶段轮速预匹配机体前向地速，类似飞机起落架预旋。
        // 335 号日志：空中仍由俯仰平衡环驱动轮子，触地前机体 +0.2m/s 前飞而轮子被
        // 指令到 -11.7rad/s 倒转，轮胎接地瞬间摩擦猛拽轮轴，机身绕轮轴前甩到 -22.6°，
        // 平衡环饱和输出才拉回来，之后打杆姿态自然控不住。轮速与地速匹配后触地无
        // 相对滑动，落地即平滑滚动，平衡控制接管时几乎无初始扰动。
        Vector3f vel_ned_m_s;
        const float wheel_radius_m = MAX(0.01f, 0.5e-3f * _sys_params.WHEEL_DIAMETER.get());
        if (_ahrs->get_velocity_NED(vel_ned_m_s)) {
            const float forward_speed_m_s = vel_ned_m_s.x * cosf(_ahrs->yaw)
                                            + vel_ned_m_s.y * sinf(_ahrs->yaw);
            _angle_output = forward_speed_m_s / wheel_radius_m;
        } else {
            _angle_output = 0.0f;
        }
    }

    if (jump_pitch_control_active) {
        _wheel_pitch_gain = 1.0f;
        _rotor_pitch_gain = 1.0f;
        _motors->set_pitch_scale(1.0f);
    } else if (assist_pitch_params_active && active_pitch_limit_deg > 0.0f) {
        const float pitch_limit_rad = radians(active_pitch_limit_deg);
        const float pitch_ratio = constrain_float(fabsf(pitch_rad) / pitch_limit_rad, 0.0f, 1.0f);
        _wheel_pitch_gain = 1.0f;
        _rotor_pitch_gain = FWL_ROTOR_PITCH_GAIN_MIN + (1.0f - FWL_ROTOR_PITCH_GAIN_MIN) * pitch_ratio;
        if (_ground_jump_rotor_boost_active) {
            const float ramp = constrain_float((AP_HAL::millis() - _ground_jump_throttle_start_ms) / (float)FWL_JUMP_ROTOR_GAIN_RAMP_MS,
                                               0.0f,
                                               1.0f);
            _rotor_pitch_gain = _ground_jump_rotor_gain_start
                                + (FWL_JUMP_ROTOR_PITCH_GAIN - _ground_jump_rotor_gain_start) * ramp;
        }
        _motors->set_pitch_scale(_rotor_pitch_gain);
    } else {
        _wheel_pitch_gain = 1.0f;
        _rotor_pitch_gain = 1.0f;
        _motors->set_pitch_scale(1.0f);
    }

    _wheel_pitch_output = _wheel_pitch_gain * _angle_output;
    const float wheel_balance_output = _wheel_pitch_output;
    if (get_radio_balance_mix_enabled()) {
        const float leg_mix_gain = constrain_float(_ctrl_params.leg.mix_ratio.get(), 0.0f, 1.0f);
        const float leg_pwm_max = MAX(0.0f, _ctrl_params.leg.balance_pwm_max.get());
        const int8_t leg_dir = (_ctrl_params.leg.balance_dir.get() < 0) ? -1 : 1;
        const bool leg_hold_integrator = hold_integrator || _leg_pid_saturated_last;
        // 对 pitch_target 做 2.5Hz 平滑，消除串级<->LQR 切换瞬间的目标阶跃反甩；
        // 车身实际倾角 pitch_rad 仍无延迟进入反馈，保证抗扰响应。
        _leg_pt_lpf.set_cutoff_frequency(2.5f);
        const float smooth_leg_pt = _leg_pt_lpf.apply(pitch_target, safe_dt);
        const float leg_pid_out = _ctrl_params.leg.leg_pid.update_all(smooth_leg_pt, pitch_rad, safe_dt, leg_hold_integrator);
        // 摆腿前馈：加速时(wheel_speed_target_accel>0)与前倾目标同号(-accel_ff*a)，
        // 刹车/滞后时(wheel_speed - target > 0)向轮子前摆移重心(+spd_ff*err)，统一由 leg_dir 映射物理方向。
        const float leg_acc_ff = -_ctrl_params.leg.accel_ff.get() * wheel_speed_target_accel;
        const float leg_spd_ff = _ctrl_params.leg.speed_err_ff.get() * (wheel_speed_rad_s - wheel_speed_target);
        const float leg_pwm_raw = (float)leg_dir * (leg_mix_gain * leg_pid_out + leg_acc_ff + leg_spd_ff);
        const float leg_lpf_hz = MAX(0.0f, _ctrl_params.leg.out_lpf_hz.get());
        float leg_pwm_unclamped = leg_pwm_raw;
        if (leg_lpf_hz > 0.0f) {
            _leg_out_lpf.set_cutoff_frequency(leg_lpf_hz);
            leg_pwm_unclamped = _leg_out_lpf.apply(leg_pwm_raw, safe_dt);
        } else {
            _leg_out_lpf.reset(leg_pwm_raw);
        }
        // 连续微小死区（1.5us），匹配 LD-60MG 3us 硬件死区，消除静站时 1us 来回跳动
        constexpr float FWL_LEG_DEADBAND_US = 1.5f;
        if (fabsf(leg_pwm_unclamped) <= FWL_LEG_DEADBAND_US) {
            leg_pwm_unclamped = 0.0f;
        } else {
            leg_pwm_unclamped -= copysignf(FWL_LEG_DEADBAND_US, leg_pwm_unclamped);
        }
        const float leg_target_clamped = constrain_float(leg_pwm_unclamped, -leg_pwm_max, leg_pwm_max);
        const float leg_slew = MAX(0.0f, _ctrl_params.leg.slew_rate.get());
        if (is_positive(leg_slew)) {
            const float max_step = leg_slew * safe_dt;
            _leg_balance_pwm += constrain_float(leg_target_clamped - _leg_balance_pwm, -max_step, max_step);
        } else {
            _leg_balance_pwm = leg_target_clamped;
        }
        _leg_pid_saturated_last = fabsf(leg_pwm_unclamped) >= leg_pwm_max;
    } else {
        _leg_balance_pwm = 0.0f;
        _leg_pid_saturated_last = false;
        _leg_pt_lpf.reset(0.0f);
        _leg_out_lpf.reset(0.0f);
        _ctrl_params.leg.leg_pid.reset_I();
        _ctrl_params.leg.leg_pid.reset_filter();
    }

    const bool jump_roll_balance_active = _ground_jump_control_active || jump_ground_preload_active;
    const bool roll_balance_enabled = _wheel_control_mode == WheelControlMode_Ground
                                      && (!_ground_rotor_assist_pitch_only_active || jump_roll_balance_active);
    if (roll_balance_enabled) {
        roll_target = get_radio_roll_target();
        const float roll_pwm_max = MAX(0.0f, _ctrl_params.roll.balance_pwm_max.get());
        const int8_t roll_dir = (_ctrl_params.roll.balance_dir.get() < 0) ? -1 : 1;
        const bool roll_hold_integrator = hold_integrator || _roll_pid_saturated_last;
        const float roll_pid_out = _ctrl_params.roll.roll_pid.update_all(roll_target, roll, safe_dt, roll_hold_integrator);
        const float roll_pwm_unclamped = (float)roll_dir * roll_pid_out;
        _roll_balance_pwm = constrain_float(roll_pwm_unclamped, -roll_pwm_max, roll_pwm_max);
        _roll_pid_saturated_last = fabsf(roll_pwm_unclamped) >= roll_pwm_max;
    } else {
        roll_target = 0.0f;
        _roll_balance_pwm = 0.0f;
        _roll_pid_saturated_last = false;
        _ctrl_params.roll.roll_pid.reset_I();
        _ctrl_params.roll.roll_pid.reset_filter();
    }

    const float yaw_speed = update_yaw_turn_output(safe_dt);
    const float wheel_speed_limit_rad_s = MAX(0.0f, _damiao_params.vel_max.get());
    const float left_balance_yaw_output = wheel_balance_output + yaw_speed;
    const float right_balance_yaw_output = wheel_balance_output - yaw_speed;
    const float wheel_drive_output = wheel_speed_target;
    _left_wheel_speed_cmd = constrain_float(wheel_drive_output + left_balance_yaw_output,
                                            -wheel_speed_limit_rad_s,
                                            wheel_speed_limit_rad_s);
    _right_wheel_speed_cmd = constrain_float(wheel_drive_output + right_balance_yaw_output,
                             -wheel_speed_limit_rad_s,
                             wheel_speed_limit_rad_s);
}

void AP_Fly_Wheel_Leg::reset_ground_speed_command_integrators()
{
    _ctrl_params.balance.speed_pid.reset_I();
    _ctrl_params.balance.speed_pid.reset_filter();
    _speed_output = 0.0f;
    _ctrl_params.balance.pitch_rate_pid.reset_I();
    _ctrl_params.balance.pitch_rate_pid.reset_filter();
    _ctrl_params.assist_pitch.pitch_rate_pid.reset_I();
    _ctrl_params.assist_pitch.pitch_rate_pid.reset_filter();
    _pitch_angle_p_term = 0.0f;
    _pitch_rate_p_term = 0.0f;
    pitch_rate_target = 0.0f;
    _angle_output = 0.0f;
    _wheel_pitch_output = 0.0f;
    _forward_pos_target_valid = false;
    _forward_pos_error_i_m_s = 0.0f;
    _xpos_vel_i_term_rad = 0.0f;
    _xpos_vel_pid_saturated_last = false;
    _ctrl_params.xpos.velocity_pid.reset_I();
    _ctrl_params.xpos.velocity_pid.reset_filter();
    _ground_speed_rotor_pitch_integrator_reset_pending = true;
}

void AP_Fly_Wheel_Leg::set_forward_position_target_ne_m(const Vector2f &target_ne_m)
{
    _forward_pos_target_ne_m = target_ne_m;
    _forward_pos_error_i_m_s = 0.0f;
    _xpos_vel_i_term_rad = 0.0f;
    _xpos_vel_pid_saturated_last = false;
    _ctrl_params.xpos.velocity_pid.reset_I();
    _ctrl_params.xpos.velocity_pid.reset_filter();
    _forward_pos_target_valid = true;
}

float AP_Fly_Wheel_Leg::get_radio_pitch_target(float pitch_limit_deg) const
{
    const int8_t pitch_channel = _channel_params.pitch_target_channel.get();
    if (pitch_channel <= 0) {
        return 0.0f;
    }

    const uint16_t pitch_pwm = read_rc_pwm(pitch_channel, FWL_PWM_MIDDLE);
    const float pitch_input = constrain_float(((float)pitch_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                              -1.0f,
                              1.0f);
    return pitch_input * radians(MAX(0.0f, pitch_limit_deg));
}

float AP_Fly_Wheel_Leg::get_radio_pitch_target_from_speed_channel(float pitch_limit_deg) const
{
    const float speed_limit_rad_s = MAX(0.0f, _ctrl_params.balance.speed_limit.get());
    if (!is_positive(speed_limit_rad_s)) {
        return 0.0f;
    }

    const float speed_input = constrain_float(wheel_speed_request / speed_limit_rad_s, -1.0f, 1.0f);
    return -speed_input * radians(MAX(0.0f, pitch_limit_deg));
}

bool AP_Fly_Wheel_Leg::get_position_velocity_ne_m(Vector2f &pos_ne_m, Vector2f &vel_ne_m_s) const
{
    if (_ahrs == nullptr) {
        return false;
    }

    Vector3f vel_ned;
    if (!_ahrs->get_relative_position_NE_origin(pos_ne_m) || !_ahrs->get_velocity_NED(vel_ned)) {
        return false;
    }

    vel_ne_m_s.x = vel_ned.x;
    vel_ne_m_s.y = vel_ned.y;
    return true;
}

bool AP_Fly_Wheel_Leg::get_forward_position_pitch_target(float pitch_limit_deg, float dt_s, bool hold_integrator, float &target_rad)
{
    // 最简跳跃（模式 0）预压期间保持驾驶员正常操控，不做原地位置锁定。
    const bool jump_ground_preload_active = _ground_jump_state == GroundJumpState::Preload
                                            && ground_jump_trajectory_mode() != 0;
    if (_wheel_control_mode != WheelControlMode_Ground
        || !_ground_rotor_assist_pitch_only_active
        || _ctrl_params.xpos.enable.get() <= 0
        || (!jump_ground_preload_active && _channel_params.speed_target_channel.get() <= 0)) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_vel_pid_saturated_last = false;
        _ctrl_params.xpos.velocity_pid.reset_I();
        _ctrl_params.xpos.velocity_pid.reset_filter();
        _xpos_loop_active = false;
        return false;
    }

    Vector2f pos_ne_m;
    Vector2f vel_ne_m_s;
    if (!get_position_velocity_ne_m(pos_ne_m, vel_ne_m_s)) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_vel_pid_saturated_last = false;
        _ctrl_params.xpos.velocity_pid.reset_I();
        _ctrl_params.xpos.velocity_pid.reset_filter();
        _xpos_loop_active = false;
        return false;
    }

    // 倒地/扶正阶段(大俯仰)不锁存位置目标: 躺倒时轮子滑行会积累数米陈旧误差,
    // 站直瞬间位置环会全速回追导致倾覆。站直后从当前位置重新闭环。
    if (fabsf(pitch) > radians(15.0f)) {
        _forward_pos_target_valid = false;
        _xpos_loop_active = false;
        target_rad = 0.0f;
        return true;
    }

    const float wheel_speed_limit_rad_s = MAX(0.0f, _ctrl_params.balance.speed_limit.get());
    const float speed_input = jump_ground_preload_active || !is_positive(wheel_speed_limit_rad_s)
                              ? 0.0f
                              : constrain_float(wheel_speed_request / wheel_speed_limit_rad_s, -1.0f, 1.0f);
    const float speed_max = MAX(0.0f, _ctrl_params.xpos.position.speed_max.get());
    const float pilot_vel_target_m_s = jump_ground_preload_active ? 0.0f : speed_input * speed_max;
    const Vector2f forward_ne(cosf(yaw), sinf(yaw));
    const float forward_vel_m_s = vel_ne_m_s.x * forward_ne.x + vel_ne_m_s.y * forward_ne.y;

    if (!_forward_pos_target_valid) {
        _forward_pos_target_ne_m = pos_ne_m;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_vel_pid_saturated_last = false;
        _ctrl_params.xpos.velocity_pid.reset_I();
        _ctrl_params.xpos.velocity_pid.reset_filter();
        _forward_pos_target_valid = true;
    }

    const float safe_dt = constrain_float(dt_s, 0.001f, 0.1f);
    _forward_pos_target_ne_m += forward_ne * (pilot_vel_target_m_s * safe_dt);
    const Vector2f pos_error_ne_m = _forward_pos_target_ne_m - pos_ne_m;
    const float pos_error_m = pos_error_ne_m.x * forward_ne.x + pos_error_ne_m.y * forward_ne.y;
    const Vector3f &accel_ef_mss = _ahrs->get_accel_ef();
    const float forward_accel_mss = accel_ef_mss.x * forward_ne.x + accel_ef_mss.y * forward_ne.y;
    const float pos_i = MAX(0.0f, _ctrl_params.xpos.position.pos_i.get());
    if (pos_i > 0.0f && speed_max > 0.0f) {
        _forward_pos_error_i_m_s += pos_i * pos_error_m * safe_dt;
        _forward_pos_error_i_m_s = constrain_float(_forward_pos_error_i_m_s, -speed_max, speed_max);
    } else {
        _forward_pos_error_i_m_s = 0.0f;
    }
    const float pos_d_term_m_s = MAX(0.0f, _ctrl_params.xpos.position.pos_d.get()) * (pilot_vel_target_m_s - forward_vel_m_s);
    const float vel_target_m_s = pilot_vel_target_m_s
                                 + _ctrl_params.xpos.position.pos_p.get() * pos_error_m
                                 + _forward_pos_error_i_m_s
                                 + pos_d_term_m_s;
    const float vel_error_m_s = vel_target_m_s - forward_vel_m_s;
    const float pitch_limit_rad = radians(MAX(0.0f, pitch_limit_deg));
    AC_PID &velocity_pid = _ctrl_params.xpos.velocity_pid;
    if (hold_integrator) {
        velocity_pid.reset_I();
    }
    const bool velocity_pid_limit = hold_integrator
                                    || _xpos_vel_pid_saturated_last
                                    || !is_positive(pitch_limit_rad);
    const float velocity_feedback_rad = velocity_pid.update_all(vel_target_m_s,
                                        forward_vel_m_s,
                                        safe_dt,
                                        velocity_pid_limit);
    const float velocity_feedforward_rad = velocity_pid.get_ff();
    const float pitch_cmd = -(velocity_feedback_rad + velocity_feedforward_rad);
    _xpos_vel_i_term_rad = -velocity_pid.get_i();
    _xpos_vel_pid_saturated_last = !is_positive(pitch_limit_rad) || fabsf(pitch_cmd) >= pitch_limit_rad;
    _xpos_loop_active = true;
    _xpos_pilot_vel_target_m_s = pilot_vel_target_m_s;
    _xpos_target_pos_m = _forward_pos_target_ne_m.x * forward_ne.x + _forward_pos_target_ne_m.y * forward_ne.y;
    _xpos_pos_m = pos_ne_m.x * forward_ne.x + pos_ne_m.y * forward_ne.y;
    _xpos_pos_error_m = pos_error_m;
    _xpos_vel_target_m_s = vel_target_m_s;
    _xpos_forward_vel_m_s = forward_vel_m_s;
    _xpos_vel_error_m_s = vel_error_m_s;
    _xpos_forward_accel_mss = forward_accel_mss;
    _xpos_pitch_cmd_rad = pitch_cmd;
    target_rad = constrain_float(pitch_cmd, -pitch_limit_rad, pitch_limit_rad);
    return true;
}

float AP_Fly_Wheel_Leg::get_radio_roll_target() const
{
    const int8_t roll_channel = _channel_params.roll_target_channel.get();
    if (roll_channel <= 0) {
        return 0.0f;
    }

    uint16_t roll_pwm = read_rc_pwm(roll_channel, FWL_PWM_MIDDLE);
    if (roll_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE && roll_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE) {
        roll_pwm = FWL_PWM_MIDDLE;
    }
    const float roll_input = constrain_float(((float)roll_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                             -1.0f,
                             1.0f);
    return roll_input * radians(_ctrl_params.roll.limit_deg.get());
}

float AP_Fly_Wheel_Leg::get_radio_speed_target() const
{
    const int8_t speed_channel = _channel_params.speed_target_channel.get();
    if (speed_channel <= 0) {
        return 0.0f;
    }

    uint16_t speed_pwm = read_rc_pwm(speed_channel, FWL_PWM_MIDDLE);
    if (speed_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE && speed_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE) {
        speed_pwm = FWL_PWM_MIDDLE;
    }
    const float speed_input = constrain_float(((float)speed_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                              -1.0f,
                              1.0f);
    const int8_t speed_dir = (_channel_params.speed_target_dir.get() < 0) ? -1 : 1;
    return (float)speed_dir * speed_input * _ctrl_params.balance.speed_limit.get();
}

bool AP_Fly_Wheel_Leg::get_radio_balance_mix_enabled() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return false;
    }

    const int8_t mix_channel = _channel_params.balance_mix_channel.get();
    if (mix_channel < 0) {
        return false;
    }
    if (mix_channel == 0) {
        return true;
    }
    return read_rc_pwm(mix_channel, 1000) > 1700;
}
