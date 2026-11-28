// 飞轮腿控制器的仿真平台实现。
// 负责 SITL 轮速串口反馈、仿真舵机与轮子 PWM 输出。

#include "AP_Fly_Wheel_Leg.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>
#include <cstring>

namespace
{

constexpr uint16_t FWL_PWM_MIN                 = 1000;
constexpr uint16_t FWL_PWM_MIDDLE              = 1500;
constexpr uint16_t FWL_PWM_MAX                 = 2000;
constexpr uint16_t FWL_LEG_HEIGHT_MIRROR_CTR   = 1500;
constexpr uint8_t  FWL_WHEEL_UART_PORT         = 7;
constexpr uint8_t  FWL_WHEEL_UART_HEADER0      = 0xA5;
constexpr uint8_t  FWL_WHEEL_UART_HEADER1      = 0x5A;
constexpr uint32_t FWL_WHEEL_UART_TIMEOUT_MS   = 100;
constexpr uint32_t FWL_WHEEL_UART_HANDSHAKE_MS = 100;

uint16_t wheel_speed_cmd_to_pwm(float speed_cmd_rad_s, float speed_limit_rad_s)
{
    const float limit = MAX(1.0f, fabsf(speed_limit_rad_s));
    const float norm = constrain_float(speed_cmd_rad_s / limit, -1.0f, 1.0f);
    const int16_t pwm = (int16_t)lrintf((float)FWL_PWM_MIDDLE + norm * (float)(FWL_PWM_MAX - FWL_PWM_MIDDLE));
    return (uint16_t)constrain_int16(pwm, FWL_PWM_MIN, FWL_PWM_MAX);
}

} // namespace

uint16_t AP_Fly_Wheel_Leg::default_leg_height_pwm()
{
    return FWL_PWM_MIDDLE;
}

bool AP_Fly_Wheel_Leg::init_platform()
{
    _wheel_uart = hal.serial(FWL_WHEEL_UART_PORT);
    if (_wheel_uart != nullptr) {
        _wheel_uart->begin(115200);
    }
    hal.console->printf("[FWL] SITL wheel outputs use SRV_Channel\n");
    return true;
}

float AP_Fly_Wheel_Leg::update_yaw_turn_output(float dt_s)
{
    if (ground_rotor_yaw_hold_active()) {
        _yaw_turn_output = 0.0f;
        return _yaw_turn_output;
    }

    if (_wheel_control_mode != WheelControlMode_Ground) {
        yaw_target_valid = false;
        _yaw_turn_output = 0.0f;
        return 0.0f;
    }

    // 倒地/扶正阶段不做航向保持: 大俯仰下轮差速只会消耗平衡权威,
    // 且锁存的旧航向会在起立瞬间产生大误差满幅差速。站直后再闭环。
    if (fabsf(pitch) > radians(15.0f)) {
        yaw_target       = yaw;
        yaw_target_valid = true;
        _yaw_turn_output = 0.0f;
        return 0.0f;
    }

    const float safe_dt = constrain_float(dt_s, 0.001f, 0.1f);
    const float yaw_rate_target = get_radio_yaw_rate_target();

    if (!yaw_target_valid) {
        yaw_target       = yaw;
        yaw_target_valid = true;
    }

    yaw_target = wrap_PI(yaw_target + yaw_rate_target * safe_dt);

    const float yaw_error = wrap_PI(yaw_target - yaw);
    const float yaw_rate_limit_rad_s = radians(MAX(0.0f, _ctrl_params.yaw.turn_speed_limit.get()));
    const float yaw_output = _ctrl_params.yaw.yaw_p.get() * yaw_error - _ctrl_params.yaw.yaw_d.get() * yaw_rate;
    _yaw_turn_output = constrain_float(yaw_output, -yaw_rate_limit_rad_s, yaw_rate_limit_rad_s);
    return _yaw_turn_output;
}

void AP_Fly_Wheel_Leg::read_wheel_uart()
{
    if (_wheel_uart == nullptr) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _wheel_uart_last_handshake_ms >= FWL_WHEEL_UART_HANDSHAKE_MS) {
        const uint8_t handshake = 0x55;
        _wheel_uart->write(&handshake, 1);
        _wheel_uart_last_handshake_ms = now_ms;
    }

    uint32_t nbytes = MIN(_wheel_uart->available(), 64U);
    while (nbytes-- > 0) {
        const int16_t c = _wheel_uart->read();
        if (c < 0) {
            break;
        }

        const uint8_t b = (uint8_t)c;
        _wheel_uart_rx_bytes++;
        switch (_wheel_uart_parse_state) {
        case 0:
            _wheel_uart_parse_state = (b == FWL_WHEEL_UART_HEADER0) ? 1 : 0;
            break;
        case 1:
            if (b == FWL_WHEEL_UART_HEADER1) {
                _wheel_uart_parse_state = 2;
                _wheel_uart_payload_ofs = 0;
            } else {
                _wheel_uart_parse_state = (b == FWL_WHEEL_UART_HEADER0) ? 1 : 0;
            }
            break;
        case 2:
            _wheel_uart_payload[_wheel_uart_payload_ofs++] = b;
            if (_wheel_uart_payload_ofs >= sizeof(_wheel_uart_payload)) {
                float left_rate;
                float right_rate;
                memcpy(&left_rate, &_wheel_uart_payload[0], sizeof(left_rate));
                memcpy(&right_rate, &_wheel_uart_payload[4], sizeof(right_rate));
                if (isfinite(left_rate) && isfinite(right_rate)) {
                    const int8_t tire_l_dir = _sys_params.TIRE_L_DIR.get();
                    const int8_t tire_r_dir = _sys_params.TIRE_R_DIR.get();
                    _left_wheel_speed_body = (float)tire_l_dir * left_rate;
                    _right_wheel_speed_body = (float)tire_r_dir * right_rate;
                    _wheel_uart_last_ms = now_ms;
                    _wheel_uart_frames++;
                }
                _wheel_uart_parse_state = 0;
                _wheel_uart_payload_ofs = 0;
            }
            break;
        default:
            _wheel_uart_parse_state = 0;
            _wheel_uart_payload_ofs = 0;
            break;
        }
    }
}

float AP_Fly_Wheel_Leg::get_body_wheel_speed()
{
    read_wheel_uart();
    const uint32_t now_ms = AP_HAL::millis();
    const bool wheel_uart_fresh = _wheel_uart_last_ms != 0 &&
                                  now_ms - _wheel_uart_last_ms <= FWL_WHEEL_UART_TIMEOUT_MS;
    if (wheel_uart_fresh) {
        if (now_ms - _wheel_uart_last_debug_ms >= 1000) {
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                          "[FWL] wheel uart l=%.3f r=%.3f frames=%lu",
                          (double)_left_wheel_speed_body,
                          (double)_right_wheel_speed_body,
                          (unsigned long)_wheel_uart_frames);
            _wheel_uart_last_debug_ms = now_ms;
        }
        return 0.5f * (_left_wheel_speed_body + _right_wheel_speed_body);
    }

    _left_wheel_speed_body = 0.0f;
    _right_wheel_speed_body = 0.0f;
    if (now_ms - _wheel_uart_last_debug_ms >= 1000) {
        const uint32_t age_ms = _wheel_uart_last_ms == 0 ? 0 : now_ms - _wheel_uart_last_ms;
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                      "[FWL] wheel uart waiting rx=%lu frames=%lu age=%lu",
                      (unsigned long)_wheel_uart_rx_bytes,
                      (unsigned long)_wheel_uart_frames,
                      (unsigned long)age_ms);
        _wheel_uart_last_debug_ms = now_ms;
    }
    return 0.0f;
}

bool AP_Fly_Wheel_Leg::update_wheel_fault(bool wheel_control_enabled, uint32_t now_ms)
{
    // 仿真轮速走虚拟串口，无达妙状态码，不做电机故障判定，保持原有仿真行为。
    (void)wheel_control_enabled;
    (void)now_ms;
    _wheel_fault = false;
    return false;
}

float AP_Fly_Wheel_Leg::get_radio_height_target() const
{
    const int8_t height_channel = _channel_params.height_channel.get();
    if (height_channel <= 0) {
        return default_leg_height_pwm();
    }

    const uint16_t height_pwm = read_rc_pwm(height_channel, 0);
    if (height_pwm == 0) {
        return default_leg_height_pwm();
    }
    return constrain_float((float)height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
}

void AP_Fly_Wheel_Leg::write_leg_pwm_outputs()
{
    const auto clamp_leg_pwm = [](float pwm) {
        return (uint16_t)constrain_float(pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    };

    if (_wheel_control_mode == WheelControlMode_Flight) {
        _leg_height_target_pwm = (float)default_leg_height_pwm();
        _leg_balance_pwm        = 0.0f;
        _leg_pid_saturated_last = false;
        const float left_lb_out  = (float)FWL_PWM_MIDDLE + _sys_params.SERVO_L_OFS.get();
        const float left_lf_out  = (float)FWL_PWM_MIDDLE + _sys_params.SERVO_L_OFS.get();
        const float rf_out_pwm   = (float)FWL_PWM_MIDDLE + _sys_params.SERVO_R_OFS.get();
        const float rb_out_pwm   = (float)(2U * FWL_LEG_HEIGHT_MIRROR_CTR) - rf_out_pwm;

        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_leg_pwm(left_lb_out) + _sys_params.SERVO_LB_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_leg_pwm(left_lf_out) + _sys_params.SERVO_LF_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_leg_pwm(rb_out_pwm) + _sys_params.SERVO_RB_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_leg_pwm(rf_out_pwm) + _sys_params.SERVO_RF_OFS.get());
        return;
    }

    // 仿真主动杆以 1500us 为统一中位，直接由高度通道偏移生成四路 PWM。
    const float  height_pwm_cmd      = get_ground_jump_height_target(get_radio_height_target());
    _leg_height_target_pwm           = height_pwm_cmd;
    const float  height_travel       = height_pwm_cmd - (float)FWL_PWM_MIDDLE;
    const int8_t servo_l_dir         = (_sys_params.SERVO_L_DIR.get() < 0) ? -1 : 1;
    const int8_t servo_r_dir         = (_sys_params.SERVO_R_DIR.get() < 0) ? -1 : 1;
    const auto low_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0)
        {
            return (float)FWL_PWM_MIDDLE + ofs + travel;
        }
        return (float)FWL_PWM_MIDDLE + ofs - travel;
    };
    const auto high_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0)
        {
            return (float)FWL_PWM_MIDDLE + ofs - travel;
        }
        return (float)FWL_PWM_MIDDLE + ofs + travel;
    };

    const float left_height_travel  = height_travel + _roll_balance_pwm;
    const float right_height_travel = height_travel - _roll_balance_pwm;
    const float lb_pwm              = high_side_pwm_from_height(left_height_travel, servo_l_dir, (float)_sys_params.SERVO_L_OFS.get()) + _leg_balance_pwm;
    const float lf_pwm              = low_side_pwm_from_height(left_height_travel, servo_l_dir, (float)_sys_params.SERVO_L_OFS.get()) + _leg_balance_pwm;
    const float rb_pwm              = low_side_pwm_from_height(right_height_travel, servo_r_dir, (float)_sys_params.SERVO_R_OFS.get()) - _leg_balance_pwm;
    const float rf_pwm              = high_side_pwm_from_height(right_height_travel, servo_r_dir, (float)_sys_params.SERVO_R_OFS.get()) - _leg_balance_pwm;

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_leg_pwm(lb_pwm) + _sys_params.SERVO_LB_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_leg_pwm(lf_pwm) + _sys_params.SERVO_LF_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_leg_pwm(rb_pwm) + _sys_params.SERVO_RB_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_leg_pwm(rf_pwm) + _sys_params.SERVO_RF_OFS.get());
}

void AP_Fly_Wheel_Leg::send_wheel_outputs(bool wheel_output_enabled)
{
    const int8_t tire_l_dir = _sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _sys_params.TIRE_R_DIR.get();

    // QP 力控接管：轮通道直接发扭矩。Gazebo 侧 tire 通道本就按
    // (pwm-1500)/500 * tire_force_max 解释为关节扭矩，量程由 FWL_QP_WTQMX 对齐。
    if (_qp_force_control_engaged && wheel_output_enabled) {
        const float torque_full_nm = MAX(0.1f, _ctrl_params.qp.wheel_torque_full_nm.get());
        const auto torque_to_pwm = [torque_full_nm](float torque_nm) {
            const float norm = constrain_float(torque_nm / torque_full_nm, -1.0f, 1.0f);
            const int16_t pwm = (int16_t)lrintf((float)FWL_PWM_MIDDLE + norm * (float)(FWL_PWM_MAX - FWL_PWM_MIDDLE));
            return (uint16_t)constrain_int16(pwm, FWL_PWM_MIN, FWL_PWM_MAX);
        };
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l,
                                     torque_to_pwm(_qp_left_wheel_torque_cmd_nm * (float)tire_l_dir));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r,
                                     torque_to_pwm(_qp_right_wheel_torque_cmd_nm * (float)tire_r_dir));
        return;
    }

    const float left_motor_speed_cmd  = _left_wheel_speed_cmd * (float)tire_l_dir;
    const float right_motor_speed_cmd = _right_wheel_speed_cmd * (float)tire_r_dir;
    const float speed_limit           = _damiao_params.vel_max.get();

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l,
                                 wheel_output_enabled ? wheel_speed_cmd_to_pwm(left_motor_speed_cmd, speed_limit) : FWL_PWM_MIDDLE);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r,
                                 wheel_output_enabled ? wheel_speed_cmd_to_pwm(right_motor_speed_cmd, speed_limit) : FWL_PWM_MIDDLE);
}

void AP_Fly_Wheel_Leg::write_log(uint64_t now_us) const
{
    (void)now_us;
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL
