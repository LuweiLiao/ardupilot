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
    copter.flywheel_leg.clear_ground_jump_log_data();
    _fwl_jump_trajectory_running = false;
    _fwl_jump_trajectory_start_ms = 0;
    _fwl_jump_trajectory_duration_s = 0.0f;
    _fwl_jump_trajectory_distance_cm = 0.0f;
    _fwl_jump_trajectory_height_cm = 0.0f;
    _fwl_jump_horizontal_inertial_active = false;
    _fwl_jump_throttle_ramp_active = false;
    _fwl_jump_throttle_ramp_start_ms = 0;
    _fwl_jump_throttle_ramp_start = 0.0f;
    _fwl_step_jump_range_reference_valid = false;
    _fwl_step_jump_range_reference_cm = 0.0f;
    _fwl_step_jump_surface_stable_start_ms = 0;
    _fwl_step_jump_braking_active = false;
    _fwl_step_jump_surface_height_cm = 0.0f;
    _fwl_step_jump_predicted_range_cm = 0.0f;
    _fwl_step_jump_range_predict_ms = 0;
    _fwl_step_jump_stopped_start_ms = 0;
    _fwl_step_jump_safe_position_valid = false;
    _fwl_step_jump_safe_position_ne_cm.zero();
}

bool ModeStabilize::run_fwl_ground_jump_trajectory(float ground_rotor_throttle)
{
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
        _fwl_jump_horizontal_inertial_active = false;
        _fwl_jump_throttle_ramp_active = false;
        _fwl_jump_throttle_ramp_start_ms = 0;
        _fwl_jump_throttle_ramp_start = 0.0f;
        float range_cm = 0.0f;
        const float range_vertical_scale = cosf(copter.flywheel_leg.get_ahrs().roll)
                                           * cosf(copter.flywheel_leg.get_ahrs().pitch);
        _fwl_step_jump_range_reference_valid = range_vertical_scale > 0.5f
                                               && copter.flywheel_leg.get_downward_range_cm(range_cm);
        _fwl_step_jump_range_reference_cm = _fwl_step_jump_range_reference_valid
                                            ? range_cm * range_vertical_scale
                                            : 0.0f;
        _fwl_jump_trajectory_running = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] jump D=%.2f H=%.2f A=%.0f T=%.2f",
                      (double)(_fwl_jump_trajectory_distance_cm * 0.01f),
                      (double)(_fwl_jump_trajectory_height_cm * 0.01f),
                      (double)accel_z_cmss,
                      (double)_fwl_jump_trajectory_duration_s);
    }

    const uint32_t now_ms = AP_HAL::millis();
    const float elapsed_s = (now_ms - _fwl_jump_trajectory_start_ms) * 0.001f;
    const float distance_cm = _fwl_jump_trajectory_distance_cm;
    const float height_cm = _fwl_jump_trajectory_height_cm;
    const Vector2f forward_ne(cosf(_fwl_jump_trajectory_heading_rad), sinf(_fwl_jump_trajectory_heading_rad));
    const float progress = constrain_float(elapsed_s / _fwl_jump_trajectory_duration_s, 0.0f, 1.0f);
    const float progress2 = sq(progress);
    const float progress3 = progress2 * progress;
    const float progress4 = progress3 * progress;
    const float progress5 = progress4 * progress;
    const float inv_duration_s = 1.0f / _fwl_jump_trajectory_duration_s;
    const float q = 10.0f * progress3 - 15.0f * progress4 + 6.0f * progress5;
    const float q_dot = (30.0f * progress2 - 60.0f * progress3 + 30.0f * progress4) * inv_duration_s;
    const float q_dotdot = (60.0f * progress - 180.0f * progress2 + 120.0f * progress3) * sq(inv_duration_s);
    const float actual_vel_z_up_cms = inertial_nav.get_velocity_z_up_cms();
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
    const bool touchdown_detected = _fwl_step_jump_range_reference_valid
                                    && range_valid
                                    && range_vertical_cm <= _fwl_step_jump_range_reference_cm + 5.0f
                                    && (fabsf(actual_vel_z_up_cms) <= 5.0f
                                        || copter.ins.get_accel().z < -copter.flywheel_leg.ground_jump_touchdown_az_up_mss());
    const float throttle_ramp_trigger_descent_speed_cms = copter.flywheel_leg.ground_jump_throttle_ramp_trigger_descent_speed_cms();
    const bool descent_speed_reached = actual_vel_z_up_cms <= -throttle_ramp_trigger_descent_speed_cms;
    const bool throttle_ramp_trigger = (q >= 0.5f && descent_speed_reached)
                                       || progress >= 1.0f;

    if (!_fwl_jump_horizontal_inertial_active && q >= 0.5f) {
        // 最高点后退出 XY 闭环，避免控制器为落点和末端零速度主动产生反向俯仰。
        _fwl_jump_horizontal_inertial_active = true;
        pos_control->stop_vel_xy_stabilisation();
    }

    const float z_cm = 4.0f * height_cm * q * (1.0f - q);
    const float z_cms = 4.0f * height_cm * q_dot * (1.0f - 2.0f * q);
    const float z_cmss = 4.0f * height_cm * (q_dotdot * (1.0f - 2.0f * q) - 2.0f * sq(q_dot));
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
    }

    Vector3f thrust_vector = _fwl_jump_throttle_ramp_active
                             ? Vector3f{0.0f, 0.0f, -GRAVITY_MSS * 100.0f}
                             : pos_control->get_thrust_vector();
    if (_fwl_jump_horizontal_inertial_active) {
        // 后半段只保留横向闭环推力，前向运动继续依靠惯性。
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
        _fwl_jump_throttle_ramp_start = attitude_control->get_throttle_in();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] jump throttle ramp VZup=%.1f",
                      (double)actual_vel_z_up_cms);
    }

    if (_fwl_jump_throttle_ramp_active) {
        const float ramp_duration_s = copter.flywheel_leg.ground_jump_throttle_ramp_down_s();
        const float ramp_progress = constrain_float((now_ms - _fwl_jump_throttle_ramp_start_ms) * 0.001f / ramp_duration_s,
                                                     0.0f,
                                                     1.0f);
        const float ramp_blend = sq(ramp_progress) * (3.0f - 2.0f * ramp_progress);
        const float ramp_throttle = _fwl_jump_throttle_ramp_start
                                    + (ground_rotor_throttle - _fwl_jump_throttle_ramp_start) * ramp_blend;
        attitude_control->set_throttle_out(ramp_throttle, false, g.throttle_filt);
        update_jump_log();

        if (ramp_progress < 1.0f) {
            return true;
        }

        if (!touchdown_detected) {
            return true;
        }

        // 确认触地并完成油门平滑回落后，清除空中控制积分并退出跳跃控制。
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

bool ModeStabilize::run_fwl_ground_step_jump_trajectory(float ground_rotor_throttle)
{
    if (!copter.flywheel_leg.ground_step_jump_trajectory_active()) {
        reset_fwl_ground_jump_trajectory();
        return false;
    }

    if (!_fwl_jump_trajectory_running) {
        _fwl_jump_trajectory_origin_cm = inertial_nav.get_position_neu_cm();
        if (_fwl_ground_rotor_height_reference_valid) {
            // 跳平台的竖直轨迹统一使用旋翼开启时锁存的高度基准，避免Preload改变轨迹零点。
            _fwl_jump_trajectory_origin_cm.z = _fwl_ground_rotor_height_reference_cm;
        }
        attitude_control->reset_target_and_rate();
        _fwl_jump_trajectory_heading_rad = wrap_2PI(attitude_control->get_att_target_euler_rad().z);
        _fwl_jump_trajectory_distance_cm = 100.0f * copter.flywheel_leg.ground_jump_trajectory_distance_m();
        _fwl_jump_trajectory_height_cm = 100.0f * copter.flywheel_leg.ground_jump_trajectory_height_m();

        const float speed_xy_cms = MAX(1.0f, wp_nav->get_default_speed_xy());
        const float accel_xy_cmss = MAX(1.0f, wp_nav->get_wp_acceleration());
        const float accel_z_cmss = copter.flywheel_leg.ground_jump_trajectory_accel_z_cmss();
        const float distance_cm = fabsf(_fwl_jump_trajectory_distance_cm);
        const float height_cm = _fwl_jump_trajectory_height_cm;
        const float duration_xy_speed_s = 1.875f * distance_cm / speed_xy_cms;
        const float duration_xy_accel_s = safe_sqrt(5.773503f * distance_cm / accel_xy_cmss);
        const float duration_z_accel_s = safe_sqrt(5.773503f * height_cm / accel_z_cmss);
        _fwl_jump_trajectory_duration_s = MAX(0.5f,
                                                  MAX(MAX(duration_xy_speed_s, duration_xy_accel_s),
                                                      duration_z_accel_s));

        const float trajectory_peak_z_speed_cms = 1.875f * height_cm / _fwl_jump_trajectory_duration_s;
        const float speed_up_cms = MAX(wp_nav->get_default_speed_up(), trajectory_peak_z_speed_cms);
        const float speed_down_cms = MAX(wp_nav->get_default_speed_down(), trajectory_peak_z_speed_cms);
        pos_control->set_max_speed_accel_xy(speed_xy_cms, accel_xy_cmss);
        pos_control->set_correction_speed_accel_xy(speed_xy_cms, accel_xy_cmss);
        pos_control->set_max_speed_accel_z(-speed_down_cms, speed_up_cms, accel_z_cmss);
        pos_control->set_correction_speed_accel_z(-speed_down_cms, speed_up_cms, accel_z_cmss);
        pos_control->init_xy_controller();
        pos_control->init_z_controller();
        pos_control->get_vel_xy_pid().reset_I();

        // 轨迹在Preload结束后启动，此处锁存压缩腿状态下的垂直测距作为落地参考。
        float range_cm = 0.0f;
        const float range_vertical_scale = cosf(copter.flywheel_leg.get_ahrs().roll)
                                           * cosf(copter.flywheel_leg.get_ahrs().pitch);
        _fwl_step_jump_range_reference_valid = range_vertical_scale > 0.5f
                                               && copter.flywheel_leg.get_downward_range_cm(range_cm);
        _fwl_step_jump_range_reference_cm = _fwl_step_jump_range_reference_valid
                                            ? range_cm * range_vertical_scale
                                            : 0.0f;
        _fwl_step_jump_surface_stable_start_ms = 0;
        _fwl_step_jump_braking_active = false;
        _fwl_step_jump_surface_height_cm = 0.0f;
        _fwl_step_jump_predicted_range_cm = _fwl_step_jump_range_reference_cm;
        _fwl_step_jump_range_predict_ms = AP_HAL::millis();
        _fwl_step_jump_stopped_start_ms = 0;
        _fwl_step_jump_safe_position_valid = false;
        _fwl_step_jump_safe_position_ne_cm.zero();
        _fwl_jump_horizontal_inertial_active = false;
        _fwl_jump_throttle_ramp_active = false;
        _fwl_jump_throttle_ramp_start_ms = 0;
        _fwl_jump_throttle_ramp_start = 0.0f;
        _fwl_jump_trajectory_start_ms = AP_HAL::millis();
        _fwl_jump_trajectory_running = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] step D=%.2f H=%.2f R0=%.1f",
                      (double)(_fwl_jump_trajectory_distance_cm * 0.01f),
                      (double)(_fwl_jump_trajectory_height_cm * 0.01f),
                      (double)_fwl_step_jump_range_reference_cm);
    }

    const uint32_t now_ms = AP_HAL::millis();
    const float elapsed_s = (now_ms - _fwl_jump_trajectory_start_ms) * 0.001f;
    const float distance_cm = _fwl_jump_trajectory_distance_cm;
    const float height_cm = _fwl_jump_trajectory_height_cm;
    const Vector2f forward_ne(cosf(_fwl_jump_trajectory_heading_rad), sinf(_fwl_jump_trajectory_heading_rad));
    const float progress = constrain_float(elapsed_s / _fwl_jump_trajectory_duration_s, 0.0f, 1.0f);
    const float progress2 = sq(progress);
    const float progress3 = progress2 * progress;
    const float progress4 = progress3 * progress;
    const float progress5 = progress4 * progress;
    const float inv_duration_s = 1.0f / _fwl_jump_trajectory_duration_s;
    const float q = 10.0f * progress3 - 15.0f * progress4 + 6.0f * progress5;
    const float q_dot = (30.0f * progress2 - 60.0f * progress3 + 30.0f * progress4) * inv_duration_s;
    const float q_dotdot = (60.0f * progress - 180.0f * progress2 + 120.0f * progress3) * sq(inv_duration_s);

    const Vector3f actual_pos_neu_cm = inertial_nav.get_position_neu_cm();
    const Vector3f actual_vel_neu_cms = inertial_nav.get_velocity_neu_cms();
    const float actual_vel_z_up_cms = inertial_nav.get_velocity_z_up_cms();
    const Vector3f actual_pos_from_origin_cm = actual_pos_neu_cm - _fwl_jump_trajectory_origin_cm;
    const Vector3f &actual_accel_ef_mss = copter.flywheel_leg.get_ahrs().get_accel_ef();
    float range_vertical_cm = 0.0f;
    float range_cm = 0.0f;
    const float range_vertical_scale = cosf(copter.flywheel_leg.get_ahrs().roll)
                                       * cosf(copter.flywheel_leg.get_ahrs().pitch);
    const bool range_valid = range_vertical_scale > 0.5f
                             && copter.flywheel_leg.get_downward_range_cm(range_cm);
    if (range_valid) {
        range_vertical_cm = range_cm * range_vertical_scale;
    }
    const bool touchdown_detected = _fwl_step_jump_range_reference_valid
                                    && range_valid
                                    && range_vertical_cm <= _fwl_step_jump_range_reference_cm + 5.0f
                                    && (fabsf(actual_vel_z_up_cms) <= 5.0f
                                        || copter.ins.get_accel().z < -copter.flywheel_leg.ground_jump_touchdown_az_up_mss());

    float measured_surface_height_cm = 0.0f;
    if (_fwl_step_jump_range_reference_valid && range_valid) {
        const float range_predict_dt_s = constrain_float((now_ms - _fwl_step_jump_range_predict_ms) * 0.001f,
                                                         0.0f,
                                                         0.1f);
        _fwl_step_jump_range_predict_ms = now_ms;
        if (_fwl_step_jump_surface_stable_start_ms == 0U) {
            _fwl_step_jump_predicted_range_cm += actual_vel_neu_cms.z * range_predict_dt_s;
        }
        measured_surface_height_cm = _fwl_step_jump_predicted_range_cm - range_vertical_cm;

        // 平地运动时缓慢校正积分漂移；出现明显正向高度残差时保持预测值，供连续判定台阶。
        const float step_trigger_cm = copter.flywheel_leg.ground_step_jump_height_trigger_cm();
        if (!_fwl_step_jump_braking_active && measured_surface_height_cm < 0.5f * step_trigger_cm) {
            const float correction_limit_cm = 5.0f * range_predict_dt_s;
            _fwl_step_jump_predicted_range_cm += constrain_float(range_vertical_cm - _fwl_step_jump_predicted_range_cm,
                                                                 -correction_limit_cm,
                                                                 correction_limit_cm);
            measured_surface_height_cm = _fwl_step_jump_predicted_range_cm - range_vertical_cm;
        }
    }
    if (!_fwl_step_jump_braking_active
        && _fwl_step_jump_range_reference_valid
        && range_valid
        && measured_surface_height_cm >= copter.flywheel_leg.ground_step_jump_height_trigger_cm()) {
        if (_fwl_step_jump_surface_stable_start_ms == 0U) {
            _fwl_step_jump_surface_stable_start_ms = now_ms;
        } else if (now_ms - _fwl_step_jump_surface_stable_start_ms >= 100U) {
            _fwl_step_jump_surface_height_cm = measured_surface_height_cm;
            _fwl_step_jump_braking_active = true;
            _fwl_jump_horizontal_inertial_active = false;
            pos_control->init_xy_controller();
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] step detected H=%.2f",
                          (double)(_fwl_step_jump_surface_height_cm * 0.01f));
        }
    } else if (!_fwl_step_jump_braking_active) {
        _fwl_step_jump_surface_stable_start_ms = 0;
    }

    float target_x_cm = distance_cm * q;
    float target_x_cms = distance_cm * q_dot;
    float target_x_cmss = distance_cm * q_dotdot;
    // 跳平台在检测到台面前只上升；台面确认后由速度整形器从当前连续目标平滑转入下降。
    float target_z_cm = height_cm * q;
    float target_z_cms = height_cm * q_dot;
    float target_z_cmss = height_cm * q_dotdot;
    bool throttle_ramp_trigger = false;
    if (_fwl_step_jump_braking_active) {
        if (touchdown_detected) {
            // 优先返回开始垂直下降时的安全位置；提前触地时使用水平制动器的停止目标。
            const Vector2f ground_hold_position_ne_cm = _fwl_step_jump_safe_position_valid
                                                        ? _fwl_step_jump_safe_position_ne_cm
                                                        : pos_control->get_pos_desired_cm().xy().tofloat();
            pos_control->get_vel_xy_pid().reset_I();
            pos_control->get_vel_z_pid().reset_I();
            pos_control->get_accel_z_pid().reset_I();
            attitude_control->reset_rate_controller_I_terms();
            attitude_control->reset_target_and_rate();
            attitude_control->set_throttle_out(ground_rotor_throttle, false, g.throttle_filt);
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] step touchdown RF=%.1f VZup=%.1f",
                          (double)range_vertical_cm,
                          (double)actual_vel_z_up_cms);
            copter.flywheel_leg.complete_ground_jump_trajectory();
            copter.flywheel_leg.set_forward_position_target_ne_m(ground_hold_position_ne_cm * 0.01f);
            reset_fwl_ground_jump_trajectory();
            return true;
        }
    }

    if (!_fwl_jump_throttle_ramp_active) {
        if (_fwl_step_jump_braking_active) {
            Vector2f stop_vel_xy{};
            pos_control->input_vel_accel_xy(stop_vel_xy, Vector2f());

            float vertical_vel_target_cms = 0.0f;
            if (range_valid) {
                const float descent_speed_cms = MAX(5.0f,
                                                    copter.flywheel_leg.ground_jump_throttle_ramp_trigger_descent_speed_cms());
                vertical_vel_target_cms = -constrain_float(range_vertical_cm - _fwl_step_jump_range_reference_cm,
                                                           0.0f,
                                                           descent_speed_cms);
            }
            pos_control->input_vel_accel_z(vertical_vel_target_cms, 0.0f);
            pos_control->update_xy_controller();
            pos_control->update_z_controller();

            const Vector2f desired_pos_xy_cm = pos_control->get_pos_desired_cm().xy().tofloat();
            const Vector3f desired_vel_neu_cms = pos_control->get_vel_desired_cms();
            const Vector3f target_accel_neu_cmss = pos_control->get_accel_target_cmss();
            target_x_cm = (desired_pos_xy_cm - _fwl_jump_trajectory_origin_cm.xy()) * forward_ne;
            target_x_cms = desired_vel_neu_cms.xy() * forward_ne;
            target_x_cmss = target_accel_neu_cmss.xy() * forward_ne;
            target_z_cm = pos_control->get_pos_desired_z_cm() - _fwl_jump_trajectory_origin_cm.z;
            target_z_cms = desired_vel_neu_cms.z;
            target_z_cmss = target_accel_neu_cmss.z;

            const bool xy_stopped = actual_vel_neu_cms.xy().length() <= 10.0f
                                    && desired_vel_neu_cms.xy().length() <= 5.0f;
            // 下降期间继续等待水平速度和俯仰收敛，锁存更安全的落地后位置目标。
            const bool pitch_neutral = fabsf(copter.flywheel_leg.get_ahrs().pitch) <= radians(5.0f);
            if (!_fwl_step_jump_safe_position_valid && xy_stopped && pitch_neutral) {
                if (_fwl_step_jump_stopped_start_ms == 0U) {
                    _fwl_step_jump_stopped_start_ms = now_ms;
                } else if (now_ms - _fwl_step_jump_stopped_start_ms >= 100U) {
                    _fwl_step_jump_safe_position_ne_cm = actual_pos_neu_cm.xy();
                    _fwl_step_jump_safe_position_valid = true;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] step horizontal stopped");
                }
            } else if (!_fwl_step_jump_safe_position_valid) {
                _fwl_step_jump_stopped_start_ms = 0;
            }

        } else {
            if (!_fwl_jump_horizontal_inertial_active && q >= 0.5f) {
                _fwl_jump_horizontal_inertial_active = true;
                pos_control->stop_vel_xy_stabilisation();
            }

            Vector3f pos_target_neu_cm = _fwl_jump_trajectory_origin_cm;
            pos_target_neu_cm.xy() += forward_ne * target_x_cm;
            pos_target_neu_cm.z += target_z_cm;
            const Vector3f vel_target_neu_cms{forward_ne.x * target_x_cms,
                                              forward_ne.y * target_x_cms,
                                              target_z_cms};
            const Vector3f accel_target_neu_cmss{forward_ne.x * target_x_cmss,
                                                 forward_ne.y * target_x_cmss,
                                                 target_z_cmss};
            if (_fwl_jump_horizontal_inertial_active) {
                // 未检测到台阶前保持前向惯性，只对横向位置进行闭环修正。
                const Vector2f actual_from_origin_xy = actual_pos_from_origin_cm.xy();
                const float forward_pos_cm = actual_from_origin_xy * forward_ne;
                const float forward_vel_cms = actual_vel_neu_cms.xy() * forward_ne;
                pos_target_neu_cm = _fwl_jump_trajectory_origin_cm;
                pos_target_neu_cm.xy() += forward_ne * forward_pos_cm;
                const Vector3f inertial_vel_target_neu_cms{forward_ne.x * forward_vel_cms,
                                                           forward_ne.y * forward_vel_cms,
                                                           target_z_cms};
                const Vector3f lateral_accel_target_neu_cmss{0.0f, 0.0f, target_z_cmss};
                pos_control->set_pos_vel_accel(pos_target_neu_cm.topostype(),
                                               inertial_vel_target_neu_cms,
                                               lateral_accel_target_neu_cmss);
            }
            if (!_fwl_jump_horizontal_inertial_active) {
                pos_control->set_pos_vel_accel(pos_target_neu_cm.topostype(),
                                               vel_target_neu_cms,
                                               accel_target_neu_cmss);
            }
            pos_control->update_xy_controller();
            pos_control->update_z_controller();
            // 平台可能在规划最高点之后才进入测距视野，轨迹结束时作为后备触发油门回落。
            throttle_ramp_trigger = progress >= 1.0f;
        }
    }

    Vector3f thrust_vector = _fwl_jump_throttle_ramp_active
                             ? Vector3f{0.0f, 0.0f, -GRAVITY_MSS * 100.0f}
                             : pos_control->get_thrust_vector();
    if (_fwl_jump_horizontal_inertial_active && !_fwl_step_jump_braking_active) {
        // 未检测到台阶前只保留横向闭环推力，前向运动继续依靠惯性。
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
        _fwl_jump_throttle_ramp_start = attitude_control->get_throttle_in();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] step touchdown H=%.2f",
                      (double)(_fwl_step_jump_surface_height_cm * 0.01f));
    }

    const auto update_step_jump_log = [&]() {
        AP_Fly_Wheel_Leg::GroundJumpLogData data{};
        data.q = q;
        data.target_pos_x_m = target_x_cm * 0.01f;
        data.actual_pos_x_m = actual_pos_from_origin_cm.xy() * forward_ne * 0.01f;
        data.target_vel_x_m_s = target_x_cms * 0.01f;
        data.actual_vel_x_m_s = actual_vel_neu_cms.xy() * forward_ne * 0.01f;
        data.target_accel_x_mss = target_x_cmss * 0.01f;
        data.actual_accel_x_mss = actual_accel_ef_mss.xy() * forward_ne;
        data.target_pos_z_m = target_z_cm * 0.01f;
        data.actual_pos_z_m = actual_pos_from_origin_cm.z * 0.01f;
        data.target_vel_z_m_s = target_z_cms * 0.01f;
        data.actual_vel_z_m_s = actual_vel_neu_cms.z * 0.01f;
        data.target_accel_z_mss = target_z_cmss * 0.01f;
        data.actual_accel_z_mss = -(actual_accel_ef_mss.z + GRAVITY_MSS);
        data.throttle = attitude_control->get_throttle_in();
        data.range_m = range_valid ? range_vertical_cm * 0.01f : 0.0f;
        copter.flywheel_leg.set_ground_jump_log_data(data);
    };

    if (_fwl_jump_throttle_ramp_active) {
        const float ramp_duration_s = copter.flywheel_leg.ground_jump_throttle_ramp_down_s();
        const float ramp_progress = constrain_float((now_ms - _fwl_jump_throttle_ramp_start_ms) * 0.001f / ramp_duration_s,
                                                     0.0f,
                                                     1.0f);
        const float ramp_blend = sq(ramp_progress) * (3.0f - 2.0f * ramp_progress);
        const float ramp_throttle = _fwl_jump_throttle_ramp_start
                                    + (ground_rotor_throttle - _fwl_jump_throttle_ramp_start) * ramp_blend;
        attitude_control->set_throttle_out(ramp_throttle, false, g.throttle_filt);
        update_step_jump_log();
        if (ramp_progress < 1.0f) {
            return true;
        }

        if (!touchdown_detected) {
            return true;
        }

        pos_control->get_vel_xy_pid().reset_I();
        pos_control->get_vel_z_pid().reset_I();
        pos_control->get_accel_z_pid().reset_I();
        copter.flywheel_leg.complete_ground_jump_trajectory();
        reset_fwl_ground_jump_trajectory();
        return false;
    }

    update_step_jump_log();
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

    const bool jump_trajectory_active = copter.flywheel_leg.ground_jump_trajectory_active();
    if (!jump_trajectory_active) {
        reset_fwl_ground_jump_trajectory();
    }

    if (!motors->armed()) {
        _fwl_ground_rotor_height_reference_valid = false;
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (jump_trajectory_active) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    } else if (copter.ap.throttle_zero
               || (copter.air_mode == AirMode::AIRMODE_ENABLED && motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN)) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    if (motors->armed() && !_fwl_ground_rotor_height_reference_valid) {
        // 第一次进入已解锁的Ground旋翼辅助循环时锁存高度，供随后跳平台轨迹使用。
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
        const bool jump_running = copter.flywheel_leg.ground_step_jump_trajectory_active()
                                  ? run_fwl_ground_step_jump_trajectory(_fwl_jump_ground_throttle)
                                  : run_fwl_ground_jump_trajectory(_fwl_jump_ground_throttle);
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
