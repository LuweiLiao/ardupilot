// 飞轮腿平衡机器人公共控制器实现文件。
// 负责状态机、平衡控制、位置速度闭环和旋翼辅助，平台输入输出由独立后端实现。

#include "AP_Fly_Wheel_Leg.h"
#include <AP_Arming/AP_Arming.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_MotorsMulticopter.h>
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>

namespace {

constexpr uint32_t FWL_LOG_PERIOD_US        = 20000U; // FWLD 日志 50Hz，便于 MP 绘图
constexpr uint32_t FWL_SPEED_LOOP_PERIOD_US = 10000U; // 速度慢环 100Hz，角速度快环跟随主循环
constexpr uint32_t FWL_ANGLE_LOOP_PERIOD_US = 2500U;  // 角度慢环 400Hz，角速度快环跟随主循环

constexpr uint16_t FWL_PWM_MIN               = 1000;
constexpr uint16_t FWL_PWM_MIDDLE            = 1500; // 遥控杆量中位
constexpr uint16_t FWL_PWM_MAX               = 2000;
constexpr uint16_t FWL_RC_DEADZONE           = 20;
constexpr uint8_t  FWL_ROTOR_MOTOR_COUNT     = 4; // 当前轮腿机为四旋翼，AP_Motors 回调数组长度可能大于实际电机数
constexpr float    FWL_AIRBORNE_Z_G_MAX      = 0.30f;
constexpr float    FWL_TOUCHDOWN_Z_G_TRIGGER = 1.10f;
constexpr float    FWL_SPEED_REVERSAL_EPS    = 0.05f; // 目标轮速换向清积分阈值 (rad/s)
constexpr float    FWL_ROTOR_PITCH_GAIN_MIN  = 0.20f; // 机身直立时保留的最小旋翼俯仰增益
constexpr float    FWL_JUMP_ROTOR_PITCH_GAIN = 0.60f; // Ground 跳跃 Extend 后的旋翼俯仰目标增益
constexpr uint32_t FWL_JUMP_ROTOR_GAIN_RAMP_MS = 150U; // 跳跃旋翼俯仰增益斜坡时间 (ms)

int8_t speed_command_direction(float speed_rad_s)
{
    if (speed_rad_s > FWL_SPEED_REVERSAL_EPS) {
        return 1;
    }
    if (speed_rad_s < -FWL_SPEED_REVERSAL_EPS) {
        return -1;
    }
    return 0;
}

float slew_limit(float current, float target, float rate_limit, float dt_s)
{
    if (!is_positive(rate_limit)) {
        return target;
    }
    const float max_delta = rate_limit * MAX(dt_s, 0.0f);
    return current + constrain_float(target - current, -max_delta, max_delta);
}

} // namespace

/**
 * @brief 飞轮腿机器人参数表定义
 *
 * 参数通过AP_PARAM系统自动保存到EEPROM中
 */
const AP_Param::GroupInfo AP_Fly_Wheel_Leg::var_info[] = {
    // 索引 1/2/3 原为 ENABLE/TEST/TEST_SPD；极简模式下不再复用。

    // @Group: BAL_
    // @Description: 轮腿俯仰平衡和速度环参数
    AP_SUBGROUPINFO(_ctrl_params.balance, "BAL_", 10, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_BAL_Params),

    // @Group: LEG_
    // @Description: 腿部俯仰混控参数
    AP_SUBGROUPINFO(_ctrl_params.leg, "LEG_", 11, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_LEG_Params),

    // @Group: ROL_
    // @Description: 横滚腿控参数
    AP_SUBGROUPINFO(_ctrl_params.roll, "ROL_", 12, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_ROLL_Params),

    // @Group: YAW_
    // @Description: 转向和航向闭环参数
    AP_SUBGROUPINFO(_ctrl_params.yaw, "YAW_", 13, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_YAW_Params),

    // @Group: AST_
    // @Description: Ground 档旋翼辅助参数
    AP_SUBGROUPINFO(_ctrl_params.assist, "AST_", 14, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_ASSIST_Params),

    // @Group: FLT_
    // @Description: 飞行档轮部保护和触地检测参数
    AP_SUBGROUPINFO(_ctrl_params.flight, "FLT_", 15, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_FLIGHT_Params),

    // @Group: ASP_
    // @Description: Ground 旋翼辅助 pitch-only 下的轮腿俯仰控制参数
    AP_SUBGROUPINFO(_ctrl_params.assist_pitch, "ASP_", 16, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_ASSIST_PITCH_Params),

    // @Group: XP_
    // @Description: Ground 旋翼辅助 pitch-only 下的前进方向位置闭环参数
    AP_SUBGROUPINFO(_ctrl_params.xpos, "XP_", 17, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_XPOS_Params),

    // @Group: JMP_
    // @Description: Ground 档原地起跳参数
    AP_SUBGROUPINFO(_ctrl_params.jump, "JMP_", 18, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_JUMP_Params),

    // 通道参数组 (20-30)
    // @Group: CH_
    // @Description: 遥控器通道映射参数，定义各个功能对应的遥控通道
    AP_SUBGROUPINFO(_channel_params, "CH_", 20, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_CHANNEL_Params),

    // 机构参数组 (30-40)
    // @Group: SYS_
    // @Description: 五连杆机构与舵机参数
    AP_SUBGROUPINFO(_sys_params, "SYS_", 30, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_SYS_Params),

    // 达妙轮电机参数组 (40-50)
    // @Group: DM_
    // @Description: 达妙 CAN 速度协议轮电机参数
    AP_SUBGROUPINFO(_damiao_params, "DM_", 40, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_Damiao_Params),

    AP_GROUPEND
};

/**
 * @brief 默认构造函数
 */
AP_Fly_Wheel_Leg::AP_Fly_Wheel_Leg()
    : _ahrs(nullptr)
    , _motors(nullptr)
    , _rangefinder(nullptr)
    , _state {}
    , _wheel_control_enabled(true)
    , _wheel_control_mode(WheelControlMode_Ground)
    , wheel_speed_request(0.0f)
    , wheel_speed_target(0.0f)
    , pitch_target(0.0f)
    , pitch_rate_target(0.0f)
    , roll_target(0.0f)
    , yaw_target(0.0f)
    , pitch(0.0f)
    , roll(0.0f)
    , yaw(0.0f)
    , pitch_rate(0.0f)
    , yaw_rate(0.0f)
    , yaw_target_valid(false)
    , _yaw_turn_output(0.0f)
    , wheel_speed(0.0f)
    , initialised(false)
    , _last_log_us(0)
    , _last_rf_debug_ms(0)
    , _left_wheel_speed_body(0.0f)
    , _right_wheel_speed_body(0.0f)
    , _left_wheel_speed_cmd(0.0f)
    , _right_wheel_speed_cmd(0.0f)
    , _speed_error_integral(0.0f)
    , _speed_output(0.0f)
    , _angle_output(0.0f)
    , _speed_p_term(0.0f)
    , _speed_i_term(0.0f)
    , _pitch_angle_p_term(0.0f)
    , _pitch_rate_p_term(0.0f)
    , _wheel_pitch_gain(1.0f)
    , _rotor_pitch_gain(1.0f)
    , _wheel_pitch_output(0.0f)
    , _leg_balance_pwm(0.0f)
    , _leg_pid_saturated_last(false)
    , _roll_balance_pwm(0.0f)
    , _right_leg_lift_pwm(0.0f)
    , _roll_pid_saturated_last(false)
    , _wheel_airborne_inhibit(false)
    , _ground_rotor_assist_pitch_only_active(false)
    , _forward_pos_target_valid(false)
    , _forward_pos_target_ne_m {}
    , _forward_pos_error_i_m_s(0.0f)
    , _xpos_loop_active(false)
    , _xpos_pilot_vel_target_m_s(0.0f)
    , _xpos_target_pos_m(0.0f)
    , _xpos_pos_m(0.0f)
    , _xpos_pos_error_m(0.0f)
    , _xpos_vel_target_m_s(0.0f)
    , _xpos_forward_vel_m_s(0.0f)
    , _xpos_vel_error_m_s(0.0f)
    , _xpos_vel_i_term_rad(0.0f)
    , _xpos_vel_pid_saturated_last(false)
    , _xpos_forward_accel_mss(0.0f)
    , _xpos_pitch_cmd_rad(0.0f)
    , _rotor_thrust_raw {}
    , _rotor_thrust_limited {}
    , _rotor_thrust_sum_raw(0.0f)
    , _rotor_thrust_sum_limited(0.0f)
    , _rotor_thrust_scale(1.0f)
    , _last_touchdown_ms(0)
    , _last_unlock_ms(0)
    , _accel_z_mss(0.0f)
    , _accel_z_ef_g(1.0f)
    , _down_rf_cm(0)
    , _down_rf_healthy(false)
    , _down_rf_cm_filt(0.0f)
    , _ground_jump_state(GroundJumpState::Idle)
    , _ground_jump_state_start_ms(0)
    , _ground_jump_throttle_start_ms(0)
    , _ground_jump_trigger_high(false)
    , _ground_jump_step_trigger_high(false)
    , _ground_jump_step_mode(false)
    , _ground_jump_control_active(false)
    , _ground_jump_rotor_boost_active(false)
    , _ground_jump_rotor_integrator_reset_pending(false)
    , _ground_speed_rotor_pitch_integrator_reset_pending(false)
    , _ground_jump_rotor_gain_start(FWL_ROTOR_PITCH_GAIN_MIN)
    , _ground_jump_takeoff_pitch_rad(0.0f)
    , _ground_jump_return_pwm(default_leg_height_pwm())
    , _leg_height_target_pwm(default_leg_height_pwm())
    , _batt_voltage_v(0.0f)
    , _batt_current_a(0.0f)
    , _batt_power_w(0.0f)
    , _jump_energy_j(0.0f)
    , _jump_energy_peak_power_w(0.0f)
    , _jump_energy_capture_active(false)
    , _flight_energy_j(0.0f)
    , _flight_energy_peak_power_w(0.0f)
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    , _wheel_uart(nullptr)
    , _wheel_uart_parse_state(0)
    , _wheel_uart_payload {}
    , _wheel_uart_payload_ofs(0)
    , _wheel_uart_last_ms(0)
    , _wheel_uart_last_handshake_ms(0)
    , _wheel_uart_last_debug_ms(0)
    , _wheel_uart_rx_bytes(0)
    , _wheel_uart_frames(0)
#endif
    , _damiao_can(nullptr)
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief 初始化飞轮腿平衡控制器
 *
 * @param ahrs   姿态航向参考系统引用
 * @param motors 电机控制接口引用
 * @param rangefinder 测距接口引用
 * @return bool 初始化成功返回 true
 */
bool AP_Fly_Wheel_Leg::init(AP_AHRS_View& ahrs, AP_Motors& motors, RangeFinder& rangefinder)
{
    _ahrs        = &ahrs;
    _motors      = &motors;
    _rangefinder = &rangefinder;
    static_cast<AP_MotorsMulticopter&>(motors).set_thrust_compensation_callback(
        FUNCTOR_BIND_MEMBER(&AP_Fly_Wheel_Leg::limit_rotor_ground_thrust, void, float*, uint8_t));

    if (!init_platform()) {
        return false;
    }

    const uint64_t now_us     = AP_HAL::micros64();
    initialised               = true;
    _last_log_us              = now_us;
    _state.last_time_us       = now_us;
    _state.last_angle_loop_us = now_us;
    _state.last_speed_loop_us = now_us;
    _last_touchdown_ms        = AP_HAL::millis();

    reset_controllers();

    hal.console->printf("[FlyWheelLeg] Minimal balance controller init OK\n");
    return true;
}

/**
 * @brief 飞轮腿机器人主更新循环（100Hz）
 */
void AP_Fly_Wheel_Leg::update()
{
    if (!initialised) {
        return;
    }

    // 三段模式：低档上锁，中档轮腿控制，高档飞行。
    read_radio_input();
    update_ground_jump(AP_HAL::millis());
    write_leg_pwm_outputs();

    const uint64_t now_us = AP_HAL::micros64();
    const float    dt_s   = update_dt(now_us);

    get_attitude_and_wheel_feedback();
    update_rangefinder_feedback(dt_s);
    update_energy_accounting(dt_s);

    const bool     flight_mode_active   = _wheel_control_mode == WheelControlMode_Flight;
    const uint32_t now_ms               = AP_HAL::millis();
    const bool     flight_range_blocked = flight_wheel_range_blocked();
    const bool     hold_integrator      = flight_integrator_hold(now_ms) || unlock_integrator_hold(now_ms);
    const bool     wheel_base_enabled   = _wheel_control_enabled;
    const bool     ground_mode          = _wheel_control_mode == WheelControlMode_Ground;
    const AP_Arming *arming             = AP_Arming::get_singleton();
    const bool     vehicle_armed        = arming == nullptr || arming->is_armed();
    if (!ground_mode || !vehicle_armed) {
        _ground_rotor_assist_pitch_only_active = false;
        _forward_pos_target_valid              = false;
    } else {
        _ground_rotor_assist_pitch_only_active = true;
    }
    const bool     pitch_only_active = ground_mode && _ground_rotor_assist_pitch_only_active;

    if (pitch_only_active) {
        _ctrl_params.balance.speed_pid.reset_I();
        _ctrl_params.balance.speed_pid.reset_filter();
        _speed_output               = 0.0f;
    }

    // 速度目标是轮端速度模式的共同驱动量，与俯仰速度环输出保持不同物理量。
    // 即使 Ground 旋翼辅助处于 pitch-only，轮端仍需持续跟踪该目标速度。
    const float requested_wheel_speed_target = (ground_mode && _channel_params.speed_target_channel.get() > 0) ? get_radio_speed_target() : 0.0f;
    const int8_t previous_request_direction = speed_command_direction(wheel_speed_request);
    const int8_t requested_speed_direction  = speed_command_direction(requested_wheel_speed_target);
    const int8_t previous_target_direction  = speed_command_direction(wheel_speed_target);
    wheel_speed_request = requested_wheel_speed_target;
    wheel_speed_target = slew_limit(wheel_speed_target,
                                    wheel_speed_request,
                                    MAX(0.1f, _ctrl_params.balance.speed_slew_rate.get()),
                                    dt_s);
    const int8_t current_target_direction = speed_command_direction(wheel_speed_target);
    if (previous_request_direction != requested_speed_direction
        || previous_target_direction != current_target_direction) {
        // 遥控方向变化及斜坡过零时清除旧方向控制历史，随后由新目标重新建立平衡积分。
        reset_ground_speed_command_integrators();
    }
    if (wheel_base_enabled && !flight_range_blocked) {
        update_balance_controller(pitch, pitch_rate, wheel_speed, dt_s, hold_integrator);
    } else {
        reset_controllers();
    }

    update_wheel_air_state(wheel_base_enabled, flight_mode_active);
    const bool wheel_airborne_inhibit = flight_mode_active && _wheel_airborne_inhibit;
    if (!wheel_base_enabled || wheel_airborne_inhibit || flight_range_blocked) {
        reset_controllers();
    }

    const bool wheel_output_enabled = wheel_base_enabled && !wheel_airborne_inhibit && !flight_range_blocked;
    send_wheel_outputs(wheel_output_enabled);
    // Ground 档在完整跳跃轨迹期间允许旋翼 yaw 输出，轨迹结束后再交还轮部控制航向。
    _motors->set_yaw_scale(ground_mode ? (ground_jump_trajectory_active() ? 1.0f : 0.0f) : 1.0f);
    // 旋翼输出调度：Stop→SHUT_DOWN；Ground→允许辅助旋翼输出；Flight→不干预
    if (_wheel_control_mode == WheelControlMode_Stop) {
        inhibit_rotor_outputs();
    } else if (ground_mode) {
        apply_rotor_ground_assist();
    }
    write_log_if_needed(now_us);
}

/**
 * @brief 读取和处理遥控器输入
 */
void AP_Fly_Wheel_Leg::read_radio_input()
{
    WheelControlMode new_mode = WheelControlMode_Ground;

    if (rc().in_rc_failsafe()) {
        new_mode = WheelControlMode_Stop;
    } else {
        const int8_t mode_channel = _channel_params.emergency_lock_channel.get();
        if (mode_channel > 0) {
            const uint16_t mode_pwm = hal.rcin->read(mode_channel - 1);
            if (mode_pwm <= 1300) {
                new_mode = WheelControlMode_Stop;
            } else if (mode_pwm <= 1700) {
                new_mode = WheelControlMode_Ground;
            } else {
                new_mode = WheelControlMode_Flight;
            }
        }
    }

    if (new_mode != _wheel_control_mode) {
        const bool unlock_from_stop = _wheel_control_mode == WheelControlMode_Stop && new_mode != WheelControlMode_Stop;
        reset_controllers();
        if (unlock_from_stop) {
            _last_unlock_ms = AP_HAL::millis();
        }
        if (new_mode != WheelControlMode_Flight) {
            reset_wheel_air_state();
        }
        // 进入 Flight 档：视为一次“完整起飞”开始，能量窗口清零重新累计。
        if (new_mode == WheelControlMode_Flight) {
            _flight_energy_j            = 0.0f;
            _flight_energy_peak_power_w = 0.0f;
        }
        // 离开 Flight 档：本次起飞飞行结束，打印本次累计能量和峰值功率，便于与跳跃能量对比。
        if (_wheel_control_mode == WheelControlMode_Flight) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] flight session done E=%.1fJ Pk=%.1fW",
                          (double)_flight_energy_j,
                          (double)_flight_energy_peak_power_w);
        }
    }
    _wheel_control_mode    = new_mode;
    _wheel_control_enabled = _wheel_control_mode != WheelControlMode_Stop;
}

float AP_Fly_Wheel_Leg::update_dt(uint64_t now_us)
{
    float dt_s = 0.01f;
    if (_state.last_time_us != 0U) {
        dt_s = constrain_float((now_us - _state.last_time_us) * 1.0e-6f, 0.001f, 0.05f);
    }
    _state.last_time_us = now_us;
    return dt_s;
}

void AP_Fly_Wheel_Leg::get_attitude_and_wheel_feedback()
{
    const Vector3f& gyro_rad = _ahrs->get_gyro();
    roll                     = _ahrs->roll;
    pitch                    = _ahrs->pitch;
    yaw                      = _ahrs->yaw;
    pitch_rate               = gyro_rad.y;
    yaw_rate                 = gyro_rad.z;
    wheel_speed              = get_body_wheel_speed();
}

void AP_Fly_Wheel_Leg::update_rangefinder_feedback(float dt_s)
{
    _down_rf_cm      = 0;
    _down_rf_healthy = false;
    AP_RangeFinder_Backend *rf_backend = nullptr;

    if (_rangefinder != nullptr) {
        rf_backend = _rangefinder->get_backend(0);
        const AP_RangeFinder_Backend* sensor = rf_backend;
        if (sensor != nullptr) {
            const RangeFinder::Status rf_status = sensor->status();
            _down_rf_healthy                    = rf_status == RangeFinder::Status::Good;
            if (rf_status == RangeFinder::Status::Good || rf_status == RangeFinder::Status::OutOfRangeLow || rf_status == RangeFinder::Status::OutOfRangeHigh) {
                _down_rf_cm = sensor->distance_cm();
            }
        }
    }

    const float rf_lpf_hz = MAX(0.0f, _ctrl_params.flight.rf_lpf_hz.get());
    if (_down_rf_healthy) {
        if (rf_lpf_hz > 0.0f) {
            _rf_lpf.set_cutoff_frequency(rf_lpf_hz);
            _down_rf_cm_filt = _rf_lpf.apply((float)_down_rf_cm, dt_s);
        } else {
            _rf_lpf.reset((float)_down_rf_cm);
            _down_rf_cm_filt = (float)_down_rf_cm;
        }
    } else {
        _rf_lpf.reset(0.0f);
        _down_rf_cm_filt = 0.0f;
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _last_rf_debug_ms >= 1000U) {
        _last_rf_debug_ms = now_ms;
        if (rf_backend == nullptr) {
            hal.console->printf("[FWL][RF] backend0=null\r\n");
        } else {
            const char *status_str = "Unknown";
            switch (rf_backend->status()) {
            case RangeFinder::Status::NotConnected:
                status_str = "NotConnected";
                break;
            case RangeFinder::Status::NoData:
                status_str = "NoData";
                break;
            case RangeFinder::Status::OutOfRangeLow:
                status_str = "OutLow";
                break;
            case RangeFinder::Status::OutOfRangeHigh:
                status_str = "OutHigh";
                break;
            case RangeFinder::Status::Good:
                status_str = "Good";
                break;
            }

            hal.console->printf("[FWL][RF] type=%u status=%s raw_cm=%u filt_cm=%.1f healthy=%u\r\n",
                                 (unsigned)rf_backend->allocated_type(),
                                 status_str,
                                 (unsigned)_down_rf_cm,
                                 (double)_down_rf_cm_filt,
                                 _down_rf_healthy ? 1U : 0U);
        }
    }
}
