// Ground 跳跃状态机和腿高阶段目标。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>

namespace
{

constexpr uint16_t FWL_PWM_MIN = 1000;
constexpr uint16_t FWL_PWM_MAX = 2000;

}

// 参数组选择开关：高位(>1700us)使用第二组 HGT2/DST2，其余位置或通道无效时用第一组。
bool AP_Fly_Wheel_Leg::ground_jump_param_set2_selected() const
{
    const int8_t sel_channel = _ctrl_params.jump.set_select_channel.get();
    if (sel_channel <= 0) {
        return false;
    }
    return hal.rcin->read(sel_channel - 1) > 1700;
}

void AP_Fly_Wheel_Leg::update_ground_jump(uint32_t now_ms)
{
    const bool ground_mode = _wheel_control_mode == WheelControlMode_Ground;
    const bool rotors_armed = _motors != nullptr && _motors->armed();
    const int8_t jump_channel = _ctrl_params.jump.trigger_channel.get();
    const bool jump_enabled = _ctrl_params.jump.enable.get() > 0 && !rc().in_rc_failsafe();
    const bool jump_input_available = jump_enabled && jump_channel > 0;
    if (!ground_mode || !rotors_armed || !jump_input_available) {
        if (_ground_jump_control_active || _ground_jump_state != GroundJumpState::Idle) {
            reset_ground_jump_wheel_pitch_integrators();
            _ground_jump_rotor_integrator_reset_pending = true;
        }
        _ground_jump_state = GroundJumpState::Idle;
        _ground_jump_throttle_start_ms = 0;
        _ground_jump_trigger_high = jump_enabled && jump_channel > 0 && hal.rcin->read(jump_channel - 1) > 1700;
        _ground_jump_control_active = false;
        _ground_jump_rotor_boost_active = false;
        _ground_jump_takeoff_pitch_rad = 0.0f;
        _jump_energy_capture_active = false;
        yaw_target_valid = false;
        _ground_jump_param_set2_latched = false;
        _ground_jump_log_valid = false;
        return;
    }

    const bool jump_trigger_high = jump_channel > 0 && hal.rcin->read(jump_channel - 1) > 1700;
    const bool jump_trigger_rising = jump_trigger_high && !_ground_jump_trigger_high;
    _ground_jump_trigger_high = jump_trigger_high;

    if (!jump_trigger_high && _ground_jump_state == GroundJumpState::Preload) {
        _ground_jump_state = GroundJumpState::Idle;
        _ground_jump_control_active = false;
        _ground_jump_takeoff_pitch_rad = 0.0f;
        _forward_pos_target_valid = false;
        _jump_energy_capture_active = false;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump preload cancel");
        return;
    }

    switch (_ground_jump_state) {
    case GroundJumpState::Idle:
        if (jump_trigger_rising) {
            begin_ground_jump_preload(now_ms);
        }
        break;

    case GroundJumpState::Preload: {
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.preload_ms.get())) {
            // 最简跳跃（模式 0）不做轨迹跟踪，起跳不依赖 EKF 位置。
            if (ground_jump_trajectory_mode() != 0) {
                Vector2f pos_ne_m;
                Vector2f vel_ne_m_s;
                float pos_d_m;
                if (!get_position_velocity_ne_m(pos_ne_m, vel_ne_m_s)
                    || !_ahrs->get_relative_position_D_origin(pos_d_m)) {
                    _ground_jump_state = GroundJumpState::Idle;
                    _forward_pos_target_valid = false;
                    _jump_energy_capture_active = false;
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] jump trajectory EKF invalid");
                    break;
                }
            }
            begin_ground_jump_extend(now_ms);
        }
        break;
    }

    case GroundJumpState::Extend:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.extend_ms.get())) {
            _ground_jump_state = GroundJumpState::Hold;
            _ground_jump_state_start_ms = now_ms;
            // 最简跳跃：Hold（空中/落地等待）阶段继续保持航向角闭环，锁定起跳航向。
            if (ground_jump_trajectory_mode() != 0) {
                yaw_target_valid = false;
            }
            if (ground_jump_trajectory_mode() == 0) {
                // 最简跳跃：蹬腿窗口结束即退出跳跃控制，空中与落地全部交回常规平衡控制。
                _ground_jump_control_active = false;
                _ground_jump_rotor_boost_active = false;
                _ground_jump_takeoff_pitch_rad = 0.0f;
                _forward_pos_target_valid = false;
                reset_ground_jump_wheel_pitch_integrators();
                _ground_jump_rotor_integrator_reset_pending = true;
            }
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump hold");
        }
        break;

    case GroundJumpState::Hold:
        if (!jump_trigger_high && !_ground_jump_rotor_boost_active) {
            _ground_jump_state = GroundJumpState::Return;
            _ground_jump_state_start_ms = now_ms;
            if (ground_jump_trajectory_mode() == 0) {
                // 最简跳跃：拨下开关后不恢复高度，腿直接压到预压 PWM 保持压缩待命，
                // 再次拨上跳过预压立即蹬腿，实现连贯的连续跳跃。进入待命即交还航向控制。
                yaw_target_valid = false;
                _ground_jump_standby_height_pwm = get_radio_height_target();
                _jump_energy_capture_active = false;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                              "[FWL] jump standby E=%.1fJ Pk=%.1fW",
                              (double)_jump_energy_j,
                              (double)_jump_energy_peak_power_w);
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump return");
            }
        }
        break;

    case GroundJumpState::Return:
        if (ground_jump_trajectory_mode() == 0) {
            if (jump_trigger_rising) {
                // 连跳：腿已保持压缩，跳过预压直接蹬腿起跳。
                reset_ground_jump_wheel_pitch_integrators();
                _jump_energy_j = 0.0f;
                _jump_energy_peak_power_w = 0.0f;
                _jump_energy_capture_active = true;
                begin_ground_jump_extend(now_ms);
                break;
            }
            // 压缩待命无计时退出；驾驶员拨动腿高通道（偏离待命锁存值 >100us）即恢复正常高度。
            if (fabsf(get_radio_height_target() - _ground_jump_standby_height_pwm) > 100.0f) {
                _ground_jump_state = GroundJumpState::Idle;
                _ground_jump_throttle_start_ms = 0;
                _ground_jump_takeoff_pitch_rad = 0.0f;
                yaw_target_valid = false;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump standby exit");
            }
            break;
        }
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.return_ms.get())) {
            _ground_jump_state = GroundJumpState::Idle;
            _ground_jump_throttle_start_ms = 0;
            _ground_jump_takeoff_pitch_rad = 0.0f;
            yaw_target_valid = false;
            _jump_energy_capture_active = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] jump done E=%.1fJ Pk=%.1fW",
                          (double)_jump_energy_j,
                          (double)_jump_energy_peak_power_w);
        }
        break;
    }

    // 最简跳跃不走轨迹控制器，FWLJ/FWLP 跳跃日志数据在库内填充。
    if (ground_jump_trajectory_mode() == 0) {
        update_simple_jump_log_data();
    }
}

// 最简跳跃（模式 0）日志：没有轨迹目标，记录相对起跳点的实际运动学。
// q 字段复用为阶段标记：1=预压 2=蹬腿 3=空中/落地等待；目标列全为 0。
void AP_Fly_Wheel_Leg::update_simple_jump_log_data()
{
    if (_ground_jump_state == GroundJumpState::Idle
        || _ground_jump_state == GroundJumpState::Return) {
        _ground_jump_log_valid = false;
        return;
    }

    GroundJumpLogData data{};
    switch (_ground_jump_state) {
    case GroundJumpState::Preload:
        data.q = 1.0f;
        break;
    case GroundJumpState::Extend:
        data.q = 2.0f;
        break;
    case GroundJumpState::Hold:
        data.q = 3.0f;
        break;
    default:
        break;
    }

    Vector2f pos_ne_m;
    Vector2f vel_ne_m_s;
    float pos_d_m = 0.0f;
    if (_ground_jump_log_origin_valid
        && get_position_velocity_ne_m(pos_ne_m, vel_ne_m_s)
        && _ahrs->get_relative_position_D_origin(pos_d_m)) {
        const Vector2f rel_ne_m = pos_ne_m - _ground_jump_log_origin_ne_m;
        data.actual_pos_x_m = rel_ne_m.x * _ground_jump_log_forward_ne.x
                              + rel_ne_m.y * _ground_jump_log_forward_ne.y;
        data.actual_pos_z_m = -(pos_d_m - _ground_jump_log_origin_d_m);
        data.actual_vel_x_m_s = vel_ne_m_s.x * _ground_jump_log_forward_ne.x
                                + vel_ne_m_s.y * _ground_jump_log_forward_ne.y;
        Vector3f vel_ned_m_s;
        if (_ahrs->get_velocity_NED(vel_ned_m_s)) {
            data.actual_vel_z_m_s = -vel_ned_m_s.z;
        }
    }
    const Vector3f &accel_ef_mss = _ahrs->get_accel_ef();
    data.actual_accel_x_mss = accel_ef_mss.x * _ground_jump_log_forward_ne.x
                              + accel_ef_mss.y * _ground_jump_log_forward_ne.y;
    data.actual_accel_z_mss = -(accel_ef_mss.z + GRAVITY_MSS);
    if (_motors != nullptr) {
        data.throttle = _motors->get_throttle();
    }
    float range_cm = 0.0f;
    if (get_downward_range_cm(range_cm)) {
        data.range_m = range_cm * 0.01f;
    }
    set_ground_jump_log_data(data);
}

// 开始蹬腿：首跳（预压计时结束）与最简跳跃连跳（压缩待命中再次拨杆）共用。
void AP_Fly_Wheel_Leg::begin_ground_jump_extend(uint32_t now_ms)
{
    _ground_jump_state = GroundJumpState::Extend;
    _ground_jump_state_start_ms = now_ms;
    _ground_jump_throttle_start_ms = now_ms;
    _ground_jump_control_active = true;
    _ground_jump_rotor_gain_start = _rotor_pitch_gain;
    _ground_jump_rotor_boost_active = true;
    _ground_jump_takeoff_pitch_rad = _ahrs->pitch;
    if (ground_jump_trajectory_mode() == 0) {
        // 最简跳跃：平衡机器人静态俯仰角始终接近零，改用蹬腿瞬间的俯仰杆量
        // 按 PIT_DEG 上限比例锁存起跳前倾角，蹬腿窗口内保持该倾角，
        // 腿弹射力和旋翼推力沿倾斜后的机体轴产生水平分量，实现向前/向后跳。
        const float lean_limit_deg = constrain_float(_ctrl_params.jump.takeoff_pitch_deg.get(),
                                                     0.0f, 30.0f);
        const float stick_lean_rad = (_channel_params.pitch_target_channel.get() > 0)
                                     ? get_radio_pitch_target(lean_limit_deg)
                                     : get_radio_pitch_target_from_speed_channel(lean_limit_deg);
        _ground_jump_takeoff_pitch_rad += stick_lean_rad;
    }
    _forward_pos_target_valid = false;
    yaw_target = _ahrs->yaw;
    yaw_target_valid = true;
    if (ground_jump_trajectory_mode() == 0) {
        // 最简跳跃日志：锁存起跳点位置/高度和前向方向，日志输出相对起跳点的运动学。
        Vector2f pos_ne_m;
        Vector2f vel_ne_m_s;
        float pos_d_m;
        _ground_jump_log_origin_valid = false;
        if (get_position_velocity_ne_m(pos_ne_m, vel_ne_m_s)
            && _ahrs->get_relative_position_D_origin(pos_d_m)) {
            _ground_jump_log_origin_ne_m = pos_ne_m;
            _ground_jump_log_origin_d_m = pos_d_m;
            _ground_jump_log_forward_ne = Vector2f(cosf(_ahrs->yaw), sinf(_ahrs->yaw));
            _ground_jump_log_origin_valid = true;
        }
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump extend");
}

// 进入预压状态（Idle 中拨杆触发首跳）。
void AP_Fly_Wheel_Leg::begin_ground_jump_preload(uint32_t now_ms)
{
    reset_ground_jump_wheel_pitch_integrators();
    _ground_jump_control_active = false;
    _ground_jump_rotor_boost_active = false;
    _ground_jump_takeoff_pitch_rad = 0.0f;
    _ground_jump_return_pwm = get_radio_height_target();
    _ground_jump_state = GroundJumpState::Preload;
    _ground_jump_state_start_ms = now_ms;
    _ground_jump_throttle_start_ms = 0;
    _forward_pos_target_valid = false;
    yaw_target_valid = false;
    _jump_energy_j = 0.0f;
    _jump_energy_peak_power_w = 0.0f;
    _jump_energy_capture_active = true;
    // 预压瞬间锁存参数组选择，空中拨开关不影响本跳；播报本跳实际使用的高度/距离。
    _ground_jump_param_set2_latched = ground_jump_param_set2_selected();
    if (ground_jump_trajectory_mode() == 0) {
        // 最简跳跃：不使用 HGT/DIST，只播报蹬腿油门。
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] jump preload simple THR=%.2f",
                      (double)_ctrl_params.jump.extend_throttle.get());
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] jump preload P%d H=%.2f D=%.2f",
                      _ground_jump_param_set2_latched ? 2 : 1,
                      (double)ground_jump_trajectory_height_m(),
                      (double)ground_jump_trajectory_distance_m());
    }
}

void AP_Fly_Wheel_Leg::reset_ground_jump_wheel_pitch_integrators()
{
    _ctrl_params.balance.pitch_rate_pid.reset_I();
    _ctrl_params.assist_pitch.pitch_rate_pid.reset_I();
}

void AP_Fly_Wheel_Leg::complete_ground_jump_trajectory()
{
    if (!ground_jump_trajectory_active()) {
        return;
    }

    _ground_jump_control_active = false;
    _ground_jump_rotor_boost_active = false;
    _ground_jump_takeoff_pitch_rad = 0.0f;
    reset_controllers();
    _ground_jump_rotor_integrator_reset_pending = true;
    yaw_target_valid = false;
    _ground_jump_state = GroundJumpState::Hold;
    _ground_jump_state_start_ms = AP_HAL::millis();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump trajectory complete");
}

float AP_Fly_Wheel_Leg::get_ground_jump_height_target(float radio_height_pwm) const
{
    switch (_ground_jump_state) {
    case GroundJumpState::Preload:
        return constrain_float(_ctrl_params.jump.preload_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Extend:
        return constrain_float(_ctrl_params.jump.extend_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Hold:
        return constrain_float(_ctrl_params.jump.hold_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Return:
        if (ground_jump_trajectory_mode() == 0) {
            // 最简跳跃：Return 阶段为压缩待命，腿保持在预压 PWM，随时可再次起跳。
            return constrain_float(_ctrl_params.jump.preload_pwm.get(), (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
        }
        return constrain_float(_ground_jump_return_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Idle:
        return constrain_float(radio_height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    }

    return constrain_float(radio_height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
}
