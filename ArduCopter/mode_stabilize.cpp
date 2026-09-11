#include "Copter.h"

/*
 * Init and run calls for stabilize flight mode
 */

float ModeStabilize::get_fwl_ground_linear_throttle() const
{
    int16_t throttle_control = channel_throttle->get_control_in();
    throttle_control = constrain_int16(throttle_control, 0, 1000);

    int16_t mid_stick = copter.get_throttle_mid();
    if (mid_stick <= 0 || mid_stick >= 1000) {
        mid_stick = 500;
    }

    if (throttle_control < mid_stick) {
        return (float)throttle_control * 0.5f / (float)mid_stick;
    }
    return 0.5f + (float)(throttle_control - mid_stick) * 0.5f / (float)(1000 - mid_stick);
}

void ModeStabilize::reset_fwl_ground_jump_trajectory()
{
    if (copter.flywheel_leg.ground_jump_trajectory_mode() != 0) {
        // 最简跳跃（模式 0）的日志数据由库内状态机维护，轨迹复位不得清除。
        copter.flywheel_leg.clear_ground_jump_log_data();
    }
    _fwl_jump_trajectory_running = false;
    _fwl_jump_trajectory_start_ms = 0;
    _fwl_jump_time_shift_s = 0.0f;
    _fwl_jump_trajectory_duration_s = 0.0f;
    _fwl_jump_trajectory_distance_cm = 0.0f;
    _fwl_jump_trajectory_height_cm = 0.0f;
    _fwl_jump_horizontal_inertial_active = false;
    _fwl_jump_throttle_ramp_active = false;
    _fwl_jump_throttle_ramp_start_ms = 0;
    _fwl_jump_descent_start_vel_cms = 0.0f;
    _fwl_jump_throttle_fade_active = false;
    _fwl_jump_throttle_fade_start_ms = 0;
    _fwl_jump_forward_brake_active = false;
    _fwl_jump_forward_brake_complete = false;
    _fwl_jump_brake_complete_ms = 0;
    _fwl_jump_range_reference_valid = false;
    _fwl_jump_range_reference_cm = 0.0f;
    _fwl_jump_landing_range_cm = 0.0f;
    _fwl_jump_surface_stable_start_ms = 0;
    _fwl_jump_surface_event_seen = false;
    _fwl_jump_descent_ready = false;
    _fwl_jump_clearance_pending = false;
    _fwl_jump_clearance_start_cm = 0.0f;
    _fwl_jump_impact_seen = false;
    _fwl_jump_touchdown_still_start_ms = 0;
    _fwl_jump_wheel_torque_start_ms = 0;
    _fwl_jump_wheel_contact_seen = false;
}

bool ModeStabilize::run_fwl_ground_jump_trajectory(float ground_rotor_throttle)
{
    (void)ground_rotor_throttle;
    if (!copter.flywheel_leg.ground_jump_trajectory_active()) {
        reset_fwl_ground_jump_trajectory();
        return false;
    }

    if (!_fwl_jump_trajectory_running) {
        _fwl_jump_trajectory_origin_cm = inertial_nav.get_position_neu_cm();
        // 先同步到当前实际姿态，再继承控制器航向目标，保证切换位置控制接口时 DesYaw 连续。
        attitude_control->reset_target_and_rate();
        _fwl_jump_trajectory_heading_rad = wrap_2PI(attitude_control->get_att_target_euler_rad().z);
        _fwl_jump_trajectory_distance_cm = 100.0f * copter.flywheel_leg.ground_jump_trajectory_distance_m();
        _fwl_jump_trajectory_height_cm = 100.0f * copter.flywheel_leg.ground_jump_trajectory_height_m();
        if (copter.flywheel_leg.ground_jump_trajectory_mode() == 0) {
            // 垂直跳跃模式：忽略 FWL_JMP_DIST，原地起跳原地落。
            _fwl_jump_trajectory_distance_cm = 0.0f;
        }

        const float speed_xy_cms = MAX(1.0f, wp_nav->get_default_speed_xy());
        const float accel_xy_cmss = MAX(1.0f, wp_nav->get_wp_acceleration());
        const float accel_z_cmss = copter.flywheel_leg.ground_jump_trajectory_accel_z_cmss();
        const float distance_cm = fabsf(_fwl_jump_trajectory_distance_cm);
        const float height_cm = _fwl_jump_trajectory_height_cm;

        // 水平轴保留 WPNAV 约束；竖直轴使用跳跃专用加速度，避免通用飞行参数使起跳过缓。
        const float duration_xy_speed_s = 1.875f * distance_cm / speed_xy_cms;
        const float duration_xy_accel_s = safe_sqrt(5.773503f * distance_cm / accel_xy_cmss);
        const float duration_z_accel_s = safe_sqrt(28.125f * height_cm / accel_z_cmss);
        _fwl_jump_trajectory_duration_s = MAX(0.5f,
                                                  MAX(MAX(duration_xy_speed_s, duration_xy_accel_s),
                                                      duration_z_accel_s));

        const float trajectory_peak_z_speed_cms = 3.566395f * height_cm / _fwl_jump_trajectory_duration_s;
        const float speed_up_cms = MAX(wp_nav->get_default_speed_up(), trajectory_peak_z_speed_cms);
        const float speed_down_cms = MAX(wp_nav->get_default_speed_down(), trajectory_peak_z_speed_cms);

        pos_control->set_max_speed_accel_xy(speed_xy_cms, accel_xy_cmss);
        pos_control->set_correction_speed_accel_xy(speed_xy_cms, accel_xy_cmss);
        pos_control->set_max_speed_accel_z(-speed_down_cms,
                                           speed_up_cms,
                                           accel_z_cmss);
        pos_control->set_correction_speed_accel_z(-speed_down_cms,
                                                  speed_up_cms,
                                                  accel_z_cmss);
        pos_control->init_xy_controller();
        pos_control->init_z_controller();
        pos_control->get_vel_xy_pid().reset_I();

        _fwl_jump_trajectory_start_ms = AP_HAL::millis();
        _fwl_jump_time_shift_s = 0.0f;
        _fwl_jump_horizontal_inertial_active = false;
        _fwl_jump_throttle_ramp_active = false;
        _fwl_jump_throttle_ramp_start_ms = 0;
        _fwl_jump_descent_start_vel_cms = 0.0f;
        _fwl_jump_throttle_fade_active = false;
        _fwl_jump_throttle_fade_start_ms = 0;
        _fwl_jump_forward_brake_active = false;
        _fwl_jump_forward_brake_complete = false;
        _fwl_jump_brake_complete_ms = 0;
        float range_cm = 0.0f;
        const float range_vertical_scale = cosf(copter.flywheel_leg.get_ahrs().roll)
                                           * cosf(copter.flywheel_leg.get_ahrs().pitch);
        _fwl_jump_range_reference_valid = range_vertical_scale > 0.5f
                                          && copter.flywheel_leg.get_downward_range_cm(range_cm);
        _fwl_jump_range_reference_cm = _fwl_jump_range_reference_valid
                                       ? range_cm * range_vertical_scale
                                       : 0.0f;
        _fwl_jump_landing_range_cm = _fwl_jump_range_reference_cm;
        _fwl_jump_surface_stable_start_ms = 0;
        _fwl_jump_surface_event_seen = false;
        _fwl_jump_descent_ready = false;
        _fwl_jump_clearance_pending = false;
        _fwl_jump_clearance_start_cm = 0.0f;
        _fwl_jump_impact_seen = false;
        _fwl_jump_touchdown_still_start_ms = 0;
        _fwl_jump_wheel_torque_start_ms = 0;
        _fwl_jump_wheel_contact_seen = false;
        _fwl_jump_trajectory_running = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] jump D=%.2f H=%.2f A=%.0f T=%.2f",
                      (double)(_fwl_jump_trajectory_distance_cm * 0.01f),
                      (double)(_fwl_jump_trajectory_height_cm * 0.01f),
                      (double)accel_z_cmss,
                      (double)_fwl_jump_trajectory_duration_s);
    }

    const uint32_t now_ms = AP_HAL::millis();
    const float distance_cm = _fwl_jump_trajectory_distance_cm;
    const float height_cm = _fwl_jump_trajectory_height_cm;
    const Vector2f forward_ne(cosf(_fwl_jump_trajectory_heading_rad), sinf(_fwl_jump_trajectory_heading_rad));
    const float duration_s = _fwl_jump_trajectory_duration_s;
    const float inv_duration_s = 1.0f / duration_s;
    const float actual_vel_z_up_cms = inertial_nav.get_velocity_z_up_cms();

    // 五次多项式轨迹在进度 p 处的目标垂直速度 (cm/s)。
    const auto trajectory_z_vel_cms = [&](float p) {
        const float p2 = sq(p);
        const float p3 = p2 * p;
        const float p4 = p3 * p;
        const float qq = 10.0f * p3 - 15.0f * p4 + 6.0f * p4 * p;
        const float qd = (30.0f * p2 - 60.0f * p3 + 30.0f * p4) * inv_duration_s;
        return 4.0f * height_cm * qd * (1.0f - 2.0f * qq);
    };

    // 轨迹速度同步（削中段过冲）：上升中段若实际垂直速度显著超过目标速度，把轨迹时钟
    // 向前平移到速度匹配的进度点（只前移不回退，到达目标速度峰值点自动停止），让目标
    // 曲线提前进入减速段，减小弹道过冲。
    // 注意：腿弹射给的初速是瞬态的（旋翼推力尚未建立，几百毫秒内就衰减），若在伸腿阶段
    // 就同步，会把轨迹中段的旋翼加速全部快进跳过，导致顶点大幅偏低（306 号日志的教训）。
    // 因此 Extend 结束并留 150ms 让瞬态衰减后才允许同步，且要求超速幅度明显、限制总平移量。
    const float real_elapsed_s = (now_ms - _fwl_jump_trajectory_start_ms) * 0.001f;
    const float sync_gate_s = copter.flywheel_leg.ground_jump_extend_s() + 0.15f;
    if (!_fwl_jump_throttle_ramp_active
        && real_elapsed_s >= sync_gate_s
        && actual_vel_z_up_cms > 0.0f) {
        constexpr float sync_margin_cms = 25.0f;
        constexpr float time_shift_max_s = 0.4f;
        uint8_t sync_guard = 0;
        while (sync_guard++ < 8U && _fwl_jump_time_shift_s < time_shift_max_s) {
            const float p_now = constrain_float((real_elapsed_s + _fwl_jump_time_shift_s) * inv_duration_s,
                                                0.0f, 1.0f);
            const float vel_now_cms = trajectory_z_vel_cms(p_now);
            if (actual_vel_z_up_cms <= vel_now_cms + sync_margin_cms) {
                break;
            }
            constexpr float p_step = 0.004f;
            const float p_next = MIN(1.0f, p_now + p_step);
            if (trajectory_z_vel_cms(p_next) <= vel_now_cms) {
                // 已到目标速度峰值，继续前移只会让目标速度变小，无法再衔接。
                break;
            }
            _fwl_jump_time_shift_s += p_step * duration_s;
        }
    }

    const float elapsed_s = real_elapsed_s + _fwl_jump_time_shift_s;
    const float progress = constrain_float(elapsed_s * inv_duration_s, 0.0f, 1.0f);
    const float progress2 = sq(progress);
    const float progress3 = progress2 * progress;
    const float progress4 = progress3 * progress;
    const float progress5 = progress4 * progress;
    const float q = 10.0f * progress3 - 15.0f * progress4 + 6.0f * progress5;
    const float q_dot = (30.0f * progress2 - 60.0f * progress3 + 30.0f * progress4) * inv_duration_s;
    const float q_dotdot = (60.0f * progress - 180.0f * progress2 + 120.0f * progress3) * sq(inv_duration_s);
    const Vector3f current_pos_neu_cm = inertial_nav.get_position_neu_cm();
    const Vector3f current_vel_neu_cms = inertial_nav.get_velocity_neu_cms();
    float range_vertical_cm = 0.0f;
    float range_cm = 0.0f;
    const float range_vertical_scale = cosf(copter.flywheel_leg.get_ahrs().roll)
                                       * cosf(copter.flywheel_leg.get_ahrs().pitch);
    const bool range_valid = range_vertical_scale > 0.5f
                             && copter.flywheel_leg.get_downward_range_cm(range_cm);
    if (range_valid) {
        range_vertical_cm = range_cm * range_vertical_scale;
    }
    const int8_t jump_mode = copter.flywheel_leg.ground_jump_trajectory_mode();
    // 垂直跳跃：不存在表面事件（起跳面即落地面），过顶点直接进入受控下降；
    // 全程保持 XY 位置闭环压住漂移，不切换到前向惯性滑行。
    const bool vertical_mode = jump_mode == 0;
    const float surface_height_trigger_cm = copter.flywheel_leg.ground_jump_surface_height_trigger_cm();
    // 高度补偿后的期望测距：起跳贴地参考 + 当前相对起跳点的爬升高度。
    // 测距绝对值随飞行高度变大，不能直接与贴地参考比较（314 号日志：飞越 0.3m 障碍时
    // 测距为 42cm，远大于"参考-门槛"的 9cm，表面事件永远无法触发，下降只能靠轨迹
    // 超时兜底）。与期望测距比较后，飞越同一地平面时偏差约为零，出现高于/低于地面的
    // 新表面时偏差即为表面高度，模式 1/2/3 的判据都恢复物理意义。
    const float z_above_origin_cm = current_pos_neu_cm.z - _fwl_jump_trajectory_origin_cm.z;
    const float expected_range_cm = _fwl_jump_range_reference_cm + MAX(0.0f, z_above_origin_cm);
    const bool surface_decreased = _fwl_jump_range_reference_valid
                                   && range_valid
                                   && progress >= 0.15f
                                   && range_vertical_cm <= expected_range_cm - surface_height_trigger_cm;
    const bool surface_increased = _fwl_jump_range_reference_valid
                                   && range_valid
                                   && progress >= 0.15f
                                   && range_vertical_cm >= expected_range_cm + surface_height_trigger_cm;
    const bool event_condition = (jump_mode == 3) ? surface_increased : surface_decreased;
    const bool return_condition = (jump_mode == 3)
                                  ? range_valid && range_vertical_cm <= expected_range_cm + 0.5f * surface_height_trigger_cm
                                  : range_valid && range_vertical_cm >= expected_range_cm - 0.5f * surface_height_trigger_cm;

    if (!vertical_mode && _fwl_jump_range_reference_valid && range_valid && progress >= 0.15f) {
        if (!_fwl_jump_surface_event_seen) {
            if (event_condition) {
                if (_fwl_jump_surface_stable_start_ms == 0U) {
                    _fwl_jump_surface_stable_start_ms = now_ms;
                } else if (now_ms - _fwl_jump_surface_stable_start_ms >= 100U) {
                    _fwl_jump_surface_event_seen = true;
                    _fwl_jump_surface_stable_start_ms = 0;
                    if (jump_mode == 2) {
                        // 跳高台确认新表面时测距光束刚扫到台沿，机身尾部尚未完全越过；
                        // 先记录当前前向位置，再前飞安全余量距离才允许下降和刹车。
                        _fwl_jump_clearance_pending = true;
                        _fwl_jump_clearance_start_cm = (current_pos_neu_cm - _fwl_jump_trajectory_origin_cm).xy() * forward_ne;
                    }
                    // 预期落地测距一次性锁存为起跳参考值：无论落到哪个表面，站稳后腿高
                    // 与起跳时相同，机身对表面的测距都应接近起跳参考。不能锁存空中的原始
                    // 测距（含飞行高度分量），也不能逐帧跟随当前测距，否则触地距离门槛
                    // 恒真、下降误差恒为零，会导致空中悬停并误判触地。
                    _fwl_jump_landing_range_cm = _fwl_jump_range_reference_cm;
                }
            } else {
                _fwl_jump_surface_stable_start_ms = 0;
            }
        } else if (!_fwl_jump_descent_ready && !_fwl_jump_clearance_pending && jump_mode != 2 && q >= 0.5f) {
            if (return_condition) {
                if (_fwl_jump_surface_stable_start_ms == 0U) {
                    _fwl_jump_surface_stable_start_ms = now_ms;
                } else if (now_ms - _fwl_jump_surface_stable_start_ms >= 100U) {
                    // 测距确认已越过障碍/离开坑底，但此刻只有测距光束所在的一点越过了远沿，
                    // 机身尾部仍可能悬在障碍上方；记录前向位置，走完安全余量后再允许下降。
                    _fwl_jump_clearance_pending = true;
                    _fwl_jump_clearance_start_cm = (current_pos_neu_cm - _fwl_jump_trajectory_origin_cm).xy() * forward_ne;
                    _fwl_jump_surface_stable_start_ms = 0;
                    _fwl_jump_landing_range_cm = _fwl_jump_range_reference_cm;
                }
            } else {
                _fwl_jump_surface_stable_start_ms = 0;
            }
        }
    }

    // 表面事件确认后的前向安全余量：继续前飞 FWL_JMP_CLR_CM 才真正允许下降和刹车，
    // 保证机身和轮腿完全越过障碍远沿/台沿。若前向速度异常为零，仍有 progress>=1 的
    // 轨迹超时兜底触发下降，不会悬停死锁。
    if (_fwl_jump_clearance_pending && !_fwl_jump_descent_ready) {
        const float clearance_cm = copter.flywheel_leg.ground_jump_clearance_forward_cm();
        const float forward_now_cm = (current_pos_neu_cm - _fwl_jump_trajectory_origin_cm).xy() * forward_ne;
        if (forward_now_cm - _fwl_jump_clearance_start_cm >= clearance_cm) {
            _fwl_jump_descent_ready = true;
            _fwl_jump_clearance_pending = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] jump clearance +%.0fcm",
                          (double)clearance_cm);
        }
    }
    const bool impact_detected = copter.ins.get_accel().z < -copter.flywheel_leg.ground_jump_touchdown_az_up_mss();
    if (_fwl_jump_throttle_ramp_active && impact_detected) {
        // 接触冲击可能发生在油门淡出过程中，锁存供之后的触地确认使用。
        _fwl_jump_impact_seen = true;
    }
    // 触地扭矩判据：缓慢软着陆既没有冲击加速度，机身随后倾倒也凑不满静止窗口，两条
    // 运动判据都要拖到摔到地面才触发（383 号日志：轮子已承重接地 0.35s 后机头砸地才
    // 确认触地，期间油门已淡出、轮子只做地速预旋，机体成了无控倒立摆，从 +0.8° 倒到
    // -43° 再交平衡环已无法挽回）。空中地速预旋扭矩不超过约 0.3N·m，承重接触后负载
    // 扭矩立即跳到 1N·m 以上，任一轮扭矩持续超阈值即判定轮子已承重触地，立即交接。
    const float touchdown_torque_nm = copter.flywheel_leg.ground_jump_touchdown_torque_nm();
    if (_fwl_jump_throttle_ramp_active && !_fwl_jump_wheel_contact_seen && is_positive(touchdown_torque_nm)) {
        const float wheel_torque_nm = MAX(fabsf(copter.flywheel_leg.left_wheel_torque_nm()),
                                          fabsf(copter.flywheel_leg.right_wheel_torque_nm()));
        if (wheel_torque_nm >= touchdown_torque_nm) {
            if (_fwl_jump_wheel_torque_start_ms == 0U) {
                _fwl_jump_wheel_torque_start_ms = now_ms;
            }
            if (now_ms - _fwl_jump_wheel_torque_start_ms >= 60U) {
                _fwl_jump_wheel_contact_seen = true;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                              "[FWL] jump wheel contact Tq=%.1f",
                              (double)wheel_torque_nm);
            }
        } else {
            _fwl_jump_wheel_torque_start_ms = 0;
        }
    }
    // 刹车-触地时序保证：台面小，不允许带刹车倾角落地。水平刹车完成并留出固定的
    // 姿态回平时间前暂停下降（垂直速度目标为零悬停等待），刹稳回平后才继续下降。
    // 冲击（已经磕到地面）或超时（风扰导致速度刹不进阈值）兜底退出，避免悬停死锁。
    constexpr uint32_t brake_settle_ms = 300U;
    constexpr uint32_t brake_hold_timeout_ms = 2500U;
    const bool brake_settled = _fwl_jump_forward_brake_complete
                               && _fwl_jump_brake_complete_ms != 0U
                               && now_ms - _fwl_jump_brake_complete_ms >= brake_settle_ms;
    const bool brake_hold_timed_out = _fwl_jump_throttle_ramp_active
                                      && now_ms - _fwl_jump_throttle_ramp_start_ms >= brake_hold_timeout_ms;
    const bool descent_hold_for_brake = _fwl_jump_throttle_ramp_active
                                        && !brake_settled
                                        && !brake_hold_timed_out
                                        && !_fwl_jump_impact_seen
                                        && !_fwl_jump_wheel_contact_seen;
    // 下降阶段始终命令至少最小下降速度，若垂直速度仍持续接近零，说明机体已被地面支撑。
    // 瞬时低垂直速度不再单独作为触地证据，防止空中短暂悬停被误判为已落地。
    // 悬停等待刹车期间垂直速度目标本来就是零，静止是预期状态，不能累计为触地证据。
    bool sustained_still = false;
    if (_fwl_jump_throttle_ramp_active && !descent_hold_for_brake && fabsf(actual_vel_z_up_cms) <= 5.0f) {
        if (_fwl_jump_touchdown_still_start_ms == 0U) {
            _fwl_jump_touchdown_still_start_ms = now_ms;
        }
        sustained_still = now_ms - _fwl_jump_touchdown_still_start_ms >= 200U;
    } else {
        _fwl_jump_touchdown_still_start_ms = 0;
    }
    const bool touchdown_motion = _fwl_jump_impact_seen || sustained_still || _fwl_jump_wheel_contact_seen;
    // 测距门槛只作单边合理性检查：不高于预期落地距离加一个表面判定尺度即可。
    // 起跳参考捕获时腿姿态与落地时不同，测距会有系统性偏差，精确判据交给运动证据；
    // 测距不可用时允许仅凭运动证据确认，避免永远无法确认触地而卡死在跳跃控制中。
    const bool touchdown_range_ok = !_fwl_jump_range_reference_valid
                                    || !range_valid
                                    || range_vertical_cm <= _fwl_jump_landing_range_cm + surface_height_trigger_cm;
    const bool touchdown_detected = touchdown_range_ok && touchdown_motion;
    const float throttle_ramp_trigger_descent_speed_cms = copter.flywheel_leg.ground_jump_throttle_ramp_trigger_descent_speed_cms();
    const bool descent_speed_reached = actual_vel_z_up_cms <= -throttle_ramp_trigger_descent_speed_cms;
    const bool surface_descent_ready = vertical_mode || !_fwl_jump_range_reference_valid || _fwl_jump_descent_ready;
    // 测距确认越障并走完前向安全余量后，机身已完全越过障碍，立即转入受控下降，
    // 不再等自然下沉速度达到 DN_VZ 门槛（318 号日志：余量达成时下沉速度恰卡在门槛
    // 边缘，稍慢就退化为轨迹超时兜底，白白多飞一段）。无测距参考时仍用下沉速度判据。
    const bool throttle_ramp_trigger = (q >= 0.5f
                                        && (vertical_mode
                                            || _fwl_jump_descent_ready
                                            || (!_fwl_jump_range_reference_valid && descent_speed_reached)))
                                       || progress >= 1.0f;

    if (!vertical_mode && !_fwl_jump_horizontal_inertial_active && q >= 0.5f) {
        // 最高点后退出 XY 闭环，避免控制器为落点和末端零速度主动产生反向俯仰。
        _fwl_jump_horizontal_inertial_active = true;
        pos_control->stop_vel_xy_stabilisation();
    }

    const bool hold_peak_for_surface = q >= 0.5f && !surface_descent_ready && progress < 1.0f;
    const float z_cm = hold_peak_for_surface ? height_cm : 4.0f * height_cm * q * (1.0f - q);
    const float z_cms = hold_peak_for_surface ? 0.0f : 4.0f * height_cm * q_dot * (1.0f - 2.0f * q);
    const float z_cmss = hold_peak_for_surface ? 0.0f
                                               : 4.0f * height_cm * (q_dotdot * (1.0f - 2.0f * q) - 2.0f * sq(q_dot));
    const float x_cm = distance_cm * q;
    const float x_cms = distance_cm * q_dot;
    const float x_cmss = distance_cm * q_dotdot;

    const auto update_jump_log = [&]() {
        const Vector3f actual_pos_neu_cm = inertial_nav.get_position_neu_cm();
        const Vector3f actual_vel_neu_cms = inertial_nav.get_velocity_neu_cms();
        const Vector3f &actual_accel_ef_mss = copter.flywheel_leg.get_ahrs().get_accel_ef();
        const Vector3f actual_pos_from_origin_cm = actual_pos_neu_cm - _fwl_jump_trajectory_origin_cm;
        AP_Fly_Wheel_Leg::GroundJumpLogData data{};
        data.q = q;
        data.target_pos_x_m = x_cm * 0.01f;
        data.actual_pos_x_m = actual_pos_from_origin_cm.xy() * forward_ne * 0.01f;
        data.target_vel_x_m_s = x_cms * 0.01f;
        data.actual_vel_x_m_s = actual_vel_neu_cms.xy() * forward_ne * 0.01f;
        data.target_accel_x_mss = x_cmss * 0.01f;
        data.actual_accel_x_mss = actual_accel_ef_mss.xy() * forward_ne;
        data.target_pos_z_m = z_cm * 0.01f;
        data.actual_pos_z_m = actual_pos_from_origin_cm.z * 0.01f;
        data.target_vel_z_m_s = z_cms * 0.01f;
        data.actual_vel_z_m_s = actual_vel_neu_cms.z * 0.01f;
        data.target_accel_z_mss = z_cmss * 0.01f;
        data.actual_accel_z_mss = -(actual_accel_ef_mss.z + GRAVITY_MSS);
        data.throttle = attitude_control->get_throttle_in();
        copter.flywheel_leg.set_ground_jump_log_data(data);
    };

    if (!_fwl_jump_throttle_ramp_active) {
        Vector3f pos_target_neu_cm = _fwl_jump_trajectory_origin_cm;
        pos_target_neu_cm.xy() += forward_ne * x_cm;
        pos_target_neu_cm.z += z_cm;
        const Vector3f vel_target_neu_cms{forward_ne.x * x_cms,
                                          forward_ne.y * x_cms,
                                          z_cms};
        const Vector3f accel_target_neu_cmss{forward_ne.x * x_cmss,
                                             forward_ne.y * x_cmss,
                                             z_cmss};
        pos_control->set_pos_vel_accel(pos_target_neu_cm.topostype(),
                                       vel_target_neu_cms,
                                       accel_target_neu_cmss);
        if (_fwl_jump_horizontal_inertial_active) {
            // 后半段保持前向惯性，只对横向位置进行闭环修正。
            const Vector2f actual_from_origin_xy = (current_pos_neu_cm - _fwl_jump_trajectory_origin_cm).xy();
            const float forward_pos_cm = actual_from_origin_xy * forward_ne;
            const float forward_vel_cms = current_vel_neu_cms.xy() * forward_ne;
            pos_target_neu_cm = _fwl_jump_trajectory_origin_cm;
            pos_target_neu_cm.xy() += forward_ne * forward_pos_cm;
            const Vector3f inertial_vel_target_neu_cms{forward_ne.x * forward_vel_cms,
                                                       forward_ne.y * forward_vel_cms,
                                                       z_cms};
            const Vector3f lateral_accel_target_neu_cmss{0.0f, 0.0f, z_cmss};
            pos_control->set_pos_vel_accel(pos_target_neu_cm.topostype(),
                                           inertial_vel_target_neu_cms,
                                           lateral_accel_target_neu_cmss);
        }
        pos_control->update_xy_controller();
        pos_control->update_z_controller();
    } else {
        // 受控下降阶段：全程保持竖直速度闭环，接近落地表面时逐渐减速，避免高空直接切成自由落体。
        const float descent_speed_limit_cms = MAX(5.0f,
                                                  copter.flywheel_leg.ground_jump_throttle_ramp_trigger_descent_speed_cms());
        float landing_error_cm = 0.0f;
        if (_fwl_jump_range_reference_valid && range_valid) {
            landing_error_cm = MAX(0.0f, range_vertical_cm - _fwl_jump_landing_range_cm);
        }
        float descent_vel_target_cms = -descent_speed_limit_cms;
        if (_fwl_jump_range_reference_valid && range_valid) {
            // 距离较大时限速下降，接近表面时减速缓冲；保留最小下降速度，避免指数逼近律
            // 渐近悬停在预期落地高度上方，保证一直下沉到轮腿真正接触地面。
            // 330 号日志：0.8*误差 的曲线太软（误差 17cm 时目标才 14cm/s，油门只比悬停
            // 低 0.02，地效里推不动），提高比例到 2.0、最小下降速度到 20cm/s。
            const float min_descent_speed_cms = MIN(20.0f, descent_speed_limit_cms);
            descent_vel_target_cms = -constrain_float(2.0f * landing_error_cm,
                                                       min_descent_speed_cms,
                                                       descent_speed_limit_cms);
        }
        if (descent_hold_for_brake) {
            // 刹车未完成（或姿态回平缓冲未走完）：悬停保持高度，保证刹车先于触地完成。
            descent_vel_target_cms = 0.0f;
        }
        // 混合时长固定 0.3s：只为消除切换阶跃，不再拖满整个 DN_MS，避免下降指令生效过慢。
        constexpr float blend_duration_s = 0.3f;
        const float blend_progress = constrain_float((now_ms - _fwl_jump_throttle_ramp_start_ms) * 0.001f
                                                     / blend_duration_s,
                                                     0.0f,
                                                     1.0f);
        const float blend = sq(blend_progress) * (3.0f - 2.0f * blend_progress);
        // 从下降触发瞬间的实际下落速度开始向目标下降速度混合。322 号日志：原先从轨迹
        // 前馈（保持峰值阶段为零）混合，触发时机体正以 -0.4m/s 下落，控制器先把下落
        // 刹停甚至反弹爬升，再花整个混合时长缓慢放到最小下降速度，在近地面悬停 1s 以上。
        descent_vel_target_cms = _fwl_jump_descent_start_vel_cms
                                 + (descent_vel_target_cms - _fwl_jump_descent_start_vel_cms) * blend;
        pos_control->input_vel_accel_z(descent_vel_target_cms, 0.0f, false);
        pos_control->update_z_controller();

        if (!_fwl_jump_forward_brake_complete && !touchdown_detected) {
            // 下降阶段对水平速度刹车：油门淡出期间也继续刹（330 号日志：淡出一开始就清零
            // 水平推力，0.66m/s 的前飘完全没刹就落地），直到刹车完成或确认触地。
            if (!_fwl_jump_forward_brake_active) {
                _fwl_jump_forward_brake_active = true;
                // 从当前位置/速度/加速度平滑初始化 XY 控制器，避免刹车起始阶跃。
                pos_control->init_xy_controller();
                _fwl_jump_brake_vel_ne_cms = current_vel_neu_cms.xy();
                _fwl_jump_brake_pos_ne_cm = current_pos_neu_cm.xy().topostype();
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                              "[FWL] jump fwd brake V=%.2f",
                              (double)(current_vel_neu_cms.xy() * forward_ne * 0.01f));
            }
            // 自管理恒减速斜坡并直接下发位置/速度/加速度目标，绕开 PSC_JERK_XY 整形
            // （330 号日志：jerk=6 时减速度从零爬升太慢，实测只有约 0.7m/s²，0.65m/s
            // 的前飘拖了 1s 才刹住，期间又前漂 40cm）。减速度取 XY 加速度上限，
            // 并把减速方向的加速度作为前馈直接给到推力矢量，立即产生反向倾角。
            const float brake_decel_cmss = MAX(250.0f, pos_control->get_max_accel_xy_cmss());
            const float dt_s = pos_control->get_dt();
            const float brake_speed_cms = _fwl_jump_brake_vel_ne_cms.length();
            Vector2f brake_accel_ff_cmss;
            if (is_positive(brake_speed_cms)) {
                const float new_speed_cms = MAX(0.0f, brake_speed_cms - brake_decel_cmss * dt_s);
                brake_accel_ff_cmss = _fwl_jump_brake_vel_ne_cms * (-brake_decel_cmss / brake_speed_cms);
                _fwl_jump_brake_vel_ne_cms *= new_speed_cms / brake_speed_cms;
            }
            _fwl_jump_brake_pos_ne_cm += (_fwl_jump_brake_vel_ne_cms * dt_s).topostype();
            pos_control->set_pos_vel_accel_xy(_fwl_jump_brake_pos_ne_cm,
                                              _fwl_jump_brake_vel_ne_cms,
                                              brake_accel_ff_cmss);
            pos_control->update_xy_controller();
            // 水平速度刹到阈值以下且 pitch 已基本回平（≤10°）才算刹车完成，之后释放
            // 前向闭环、只保持水平姿态下降；避免速度刚归零但机身仍压着刹车倾角就转入
            // 下降。速度归零后刹车环退化为位置保持，姿态指令自然回水平，pitch 会继续
            // 收敛直到满足门槛。
            if (current_vel_neu_cms.xy().length() <= 10.0f
                && fabsf(copter.flywheel_leg.get_ahrs().pitch) <= radians(10.0f)) {
                _fwl_jump_forward_brake_complete = true;
                _fwl_jump_brake_complete_ms = now_ms;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                              "[FWL] jump brake done P=%.1f",
                              (double)degrees(copter.flywheel_leg.get_ahrs().pitch));
            }
        } else if (!_fwl_jump_throttle_fade_active) {
            // 刹车完成后继续以零速度目标运行 XY 闭环，但推力只保留横向分量（见下方投影）：
            // 前向不再用旋翼调 pitch，横向继续压住侧漂。326 号日志：刹车完成后水平推力
            // 整体清零，蹬腿航向偏差累积的侧向速度失控，触地前又多漂了约 10cm。
            Vector2f hold_vel_target_cms;
            Vector2f hold_accel_target_cmss;
            pos_control->input_vel_accel_xy(hold_vel_target_cms, hold_accel_target_cmss);
            pos_control->update_xy_controller();
        } else {
            // 油门淡出后推力已不可靠，低油门/近地状态下继续 XY 闭环只会指令大倾角并累积
            // 积分，轮子接地后还会与地面对抗造成俯仰剧烈摆动；放松水平控制器平滑衰减到零。
            pos_control->relax_velocity_controller_xy();
            pos_control->update_xy_controller();
        }

    // 油门淡出触发：测距显示已接近预期落地表面；或任一触地运动证据成立（静止、冲击、
    // 轮扭矩承重——轮腿已被地面支撑，即使测距门槛因腿姿态偏差未满足）；或起跳时就没有
    // 有效测距参考无法判距。悬停等待刹车期间禁止淡出：淡出会削弱刹车推力并导致带倾角落地。
        if (!_fwl_jump_throttle_fade_active
            && !descent_hold_for_brake
            && (!_fwl_jump_range_reference_valid
                || touchdown_motion
                || (range_valid && landing_error_cm <= surface_height_trigger_cm))) {
            _fwl_jump_throttle_fade_active = true;
            _fwl_jump_throttle_fade_start_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] jump throttle fade H=%.0fcm",
                          (double)landing_error_cm);
        }
    }

    Vector3f thrust_vector = pos_control->get_thrust_vector();
    if (_fwl_jump_horizontal_inertial_active && !_fwl_jump_forward_brake_active) {
        // 后半段（进入下降刹车前）只保留横向闭环推力，前向运动继续依靠惯性；
        // 下降刹车激活后需要保留前向推力分量来产生减速。
        const Vector2f lateral_ne(-forward_ne.y, forward_ne.x);
        const float lateral_thrust = thrust_vector.x * lateral_ne.x + thrust_vector.y * lateral_ne.y;
        thrust_vector.x = lateral_ne.x * lateral_thrust;
        thrust_vector.y = lateral_ne.y * lateral_thrust;
    }
    if (_fwl_jump_throttle_fade_active
        && (_fwl_jump_forward_brake_complete || touchdown_detected)) {
        // 油门淡出且刹车已完成（或确认触地）时清除全部水平推力分量，保持水平姿态落地，
        // 不再用旋翼强行调整姿态；落地后由轮部+旋翼平衡控制接管。
        // 刹车未完成时保留推力矢量继续刹车，避免淡出期间纯惯性前飘。
        thrust_vector.x = 0.0f;
        thrust_vector.y = 0.0f;
    } else if (_fwl_jump_forward_brake_complete && !vertical_mode) {
        // 刹车完成后的下降阶段只清除前向推力分量：pitch 保持水平不与惯性对抗，
        // 横向闭环推力保留，持续压住蹬腿航向踢偏带来的侧向漂移。
        // 垂直跳跃没有前飞惯性，保留双轴闭环推力压住水平漂移，落回起跳点。
        const Vector2f lateral_ne(-forward_ne.y, forward_ne.x);
        const float lateral_thrust = thrust_vector.x * lateral_ne.x + thrust_vector.y * lateral_ne.y;
        thrust_vector.x = lateral_ne.x * lateral_thrust;
        thrust_vector.y = lateral_ne.y * lateral_thrust;
    }
    attitude_control->input_thrust_vector_heading(thrust_vector,
                                                  degrees(_fwl_jump_trajectory_heading_rad) * 100.0f);
    set_land_complete(false);

    if (throttle_ramp_trigger && !_fwl_jump_throttle_ramp_active) {
        _fwl_jump_throttle_ramp_active = true;
        _fwl_jump_throttle_ramp_start_ms = now_ms;
        // 只取下落分量：若触发时仍在上升，从零开始混合即可。
        _fwl_jump_descent_start_vel_cms = MIN(0.0f, actual_vel_z_up_cms);
        // 把 Z 控制器重新初始化到当前位置/速度。326 号日志：保持峰值阶段推力受限，
        // 机体已掉到 0.1m 而控制器内部位置目标仍停在 0.65m 峰值；input_vel_accel_z
        // 只会让该目标以下降速度缓慢下移，位置环看到 +0.55m 正误差换算出约 +55cm/s
        // 的上升速度需求，直接压过下降指令，机体反而回升悬停，直到油门淡出才落地。
        pos_control->init_z_controller();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] jump descent VZup=%.1f sync=%.2fs",
                      (double)actual_vel_z_up_cms,
                      (double)_fwl_jump_time_shift_s);
    }

    if (_fwl_jump_throttle_fade_active) {
        // 淡出时长取 DN_MS 的一半并限制在 0.3~0.6s：淡出触发时离地只有几厘米，
        // 拖满 1s 只会延长近地漂浮时间、推迟交还地面平衡控制。
        const float fade_duration_s = constrain_float(0.5f * copter.flywheel_leg.ground_jump_throttle_ramp_down_s(),
                                                      0.3f, 0.6f);
        const float fade_progress = constrain_float((now_ms - _fwl_jump_throttle_fade_start_ms) * 0.001f / fade_duration_s,
                                                    0.0f,
                                                    1.0f);
        // 用 smoothstep 把闭环油门连续压到零，避免固定计时到点直接断油门的阶跃。
        const float fade_blend = sq(fade_progress) * (3.0f - 2.0f * fade_progress);
        attitude_control->set_throttle_out(attitude_control->get_throttle_in() * (1.0f - fade_blend),
                                           false,
                                           g.throttle_filt);
        update_jump_log();

        // 淡出期间一旦确认触地立即交接：轮子已按地速预旋、机身贴地，继续压零油门
        // 只会推迟平衡环+旋翼辅助接管，落地后的姿态恢复反而更慢。
        if (fade_progress < 1.0f && !touchdown_detected) {
            return true;
        }

        if (!touchdown_detected) {
            // 油门淡出完成但尚未确认触地时保持零油门继续下落，避免恢复 Ground 辅助油门后在空中悬停。
            attitude_control->set_throttle_out(0.0f, false, g.throttle_filt);
            return true;
        }

        // 确认触地并完成油门平滑淡出后，清除空中控制积分并退出跳跃控制。
        pos_control->get_vel_xy_pid().reset_I();
        pos_control->get_vel_z_pid().reset_I();
        pos_control->get_accel_z_pid().reset_I();
        copter.flywheel_leg.complete_ground_jump_trajectory();
        reset_fwl_ground_jump_trajectory();
        return false;
    }
    update_jump_log();
    return true;
}


void ModeStabilize::run_fwl_ground_stabilize(float target_roll, float target_yaw_rate)
{
    (void)target_roll;
    (void)target_yaw_rate;

    if (copter.flywheel_leg.consume_ground_jump_rotor_integrator_reset()) {
        // 跳跃轨迹结束后统一清除旋翼三轴角速度积分，避免残余力矩影响重新站立。
        attitude_control->reset_rate_controller_I_terms();
    }
    if (copter.flywheel_leg.consume_ground_speed_rotor_pitch_integrator_reset()) {
        // Ground 换向、归中或重新起步时只清除 pitch 积分，不扰动 roll 平衡积分。
        attitude_control->get_rate_pitch_pid().reset_I();
    }

    // 急停保险：急停期间锁存；松开急停后旋翼不会自动恢复转动，必须先把油门杆
    // 归零一次才解锁，防止急停复位瞬间旋翼带着原有的地面辅助油门直接转起来。
    if (SRV_Channels::get_emergency_stop()) {
        if (!_fwl_rotor_estop_latched) {
            _fwl_rotor_estop_latched = true;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] rotor estop latched");
        }
    } else if (_fwl_rotor_estop_latched && (!motors->armed() || copter.ap.throttle_zero)) {
        _fwl_rotor_estop_latched = false;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] rotor estop cleared");
    }
    if (_fwl_rotor_estop_latched) {
        // 锁存期间旋翼保持关闭并清空姿态积分，轮腿平衡控制不受影响。
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
        attitude_control->reset_yaw_target_and_rate();
        attitude_control->reset_rate_controller_I_terms();
        attitude_control->set_throttle_out(0.0f, false, g.throttle_filt);
        reset_fwl_ground_jump_trajectory();
        return;
    }

    const bool jump_trajectory_active = copter.flywheel_leg.ground_jump_trajectory_active();
    if (!jump_trajectory_active) {
        reset_fwl_ground_jump_trajectory();
    }

    if (!motors->armed()) {
        _fwl_ground_rotor_height_reference_valid = false;
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (jump_trajectory_active || copter.flywheel_leg.ground_jump_simple_boost_active()) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    } else if (copter.ap.throttle_zero
               || (copter.air_mode == AirMode::AIRMODE_ENABLED && motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN)) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    if (motors->armed() && !_fwl_ground_rotor_height_reference_valid) {
        // 第一次进入已解锁的Ground旋翼辅助循环时锁存高度，供跳跃控制保持参考。
        _fwl_ground_rotor_height_reference_cm = inertial_nav.get_position_z_up_cm();
        _fwl_ground_rotor_height_reference_valid = true;
    }

    float rotor_throttle = copter.flywheel_leg.map_ground_rotor_throttle(get_fwl_ground_linear_throttle());
    if (!jump_trajectory_active) {
        _fwl_jump_ground_throttle = rotor_throttle;
    }

    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms();
        }
        rotor_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::GROUND_IDLE:
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms_smoothly();
        }
        rotor_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        if (!motors->limit.throttle_lower) {
            set_land_complete(false);
        }
        break;

    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        break;
    }

    if (motors->get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
        const bool jump_running = run_fwl_ground_jump_trajectory(_fwl_jump_ground_throttle);
        if (jump_running) {
            return;
        }
    }

    const float rotor_pitch_target = copter.flywheel_leg.ground_rotor_pitch_target_cd();
    const float rotor_roll_target  = copter.ahrs.roll_sensor;
    const bool  rotor_yaw_hold     = copter.flywheel_leg.ground_rotor_yaw_hold_active();

    // Ground 档锁定当前横滚目标，不拉平轮腿允许的静态横滚偏差。
    if (rotor_yaw_hold) {
        // 跳跃期间锁定触发瞬间航向，使用飞控原有航向角/角速度参数闭环。
        attitude_control->input_euler_angle_roll_pitch_yaw(rotor_roll_target,
                                                           rotor_pitch_target,
                                                           copter.flywheel_leg.ground_rotor_yaw_target_cd(),
                                                           true);
    } else {
        // 非跳跃期间旋翼不参与 Ground 航向闭环。
        attitude_control->reset_yaw_target_and_rate();
        attitude_control->get_rate_yaw_pid().reset_I();
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(rotor_roll_target, rotor_pitch_target, 0.0f);
    }
    // 轮腿 Ground 辅助只使用受限油门，不使用飞行姿态的倾角油门补偿，避免位置/姿态闭环把机器人带飞。
    attitude_control->set_throttle_out(rotor_throttle, false, g.throttle_filt);
}

// stabilize_run - runs the main stabilize controller
// should be called at 100hz or more
void ModeStabilize::run()
{
    // apply simple mode transform to pilot inputs
    update_simple_mode();

    // convert pilot input to lean angles
    float target_roll, target_pitch;
    get_pilot_desired_lean_angles(target_roll, target_pitch, copter.aparm.angle_max, copter.aparm.angle_max);

    // get pilot's desired yaw rate
    float target_yaw_rate = get_pilot_desired_yaw_rate();

    if (copter.flywheel_leg.ground_mode_active()) {
        run_fwl_ground_stabilize(target_roll, target_yaw_rate);
        return;
    }

    if (!motors->armed()) {
        // Motors should be Stopped
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (copter.ap.throttle_zero
               || (copter.air_mode == AirMode::AIRMODE_ENABLED && motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN)) {
        // throttle_zero is never true in air mode, but the motors should be allowed to go through ground idle
        // in order to facilitate the spoolup block

        // Attempting to Land
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    float pilot_desired_throttle = get_pilot_desired_throttle();

    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
        // Motors Stopped
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms();
        }
        pilot_desired_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::GROUND_IDLE:
        // Landed
        attitude_control->reset_yaw_target_and_rate();
        if (!copter.flywheel_leg.ground_preserve_rotor_integrator()) {
            attitude_control->reset_rate_controller_I_terms_smoothly();
        }
        pilot_desired_throttle = 0.0f;
        break;

    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        // clear landing flag above zero throttle
        if (!motors->limit.throttle_lower) {
            set_land_complete(false);
        }
        break;

    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        // do nothing
        break;
    }

    // call attitude controller
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(target_roll, target_pitch, target_yaw_rate);

    // output pilot's throttle
    attitude_control->set_throttle_out(pilot_desired_throttle, true, g.throttle_filt);
}
