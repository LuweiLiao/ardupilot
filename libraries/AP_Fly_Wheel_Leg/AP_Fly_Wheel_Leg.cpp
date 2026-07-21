// 飞轮腿平衡机器人主控制器实现文件
// 负责管理极简零速自平衡、腿部中位 PWM、达妙 CAN 轮速输出和日志。

#include "AP_Fly_Wheel_Leg.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_Arming/AP_Arming.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>
#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>
#include <cstring>

namespace {

constexpr uint32_t FWL_LOG_PERIOD_US        = 20000U; // FWLD 日志 50Hz，便于 MP 绘图
constexpr uint32_t FWL_SPEED_LOOP_PERIOD_US = 10000U; // 速度慢环 100Hz，角速度快环跟随主循环
constexpr uint32_t FWL_ANGLE_LOOP_PERIOD_US = 2500U;  // 角度慢环 400Hz，角速度快环跟随主循环

constexpr uint16_t FWL_PWM_MIN               = 1000;
constexpr uint16_t FWL_PWM_MIDDLE            = 1500; // 遥控杆量中位
constexpr uint16_t FWL_LEG_HEIGHT_DEFAULT    =
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    1500; // 仿真未配置 HEG_CH 时回到主动杆中位
#else
    1600; // 实物未配置 HEG_CH 时回退 (us)
#endif
constexpr uint16_t FWL_LEG_HEIGHT_CH_MIN     = 1400; // 高度通道输入下限 (us)
constexpr uint16_t FWL_LEG_HEIGHT_CH_MAX     = 2000; // 高度通道输入上限 (us)
constexpr uint16_t FWL_LEG_HEIGHT_MIRROR_CTR = 1500; // lf/rb 与 lb/rf 镜像中心 (us)
constexpr uint16_t FWL_LEG_PWM_LOW_SIDE_CTR  = 1400; // 左前(lf)、右后(rb) 上电中位 (us)
constexpr uint16_t FWL_LEG_PWM_HIGH_SIDE_CTR = 1600; // 左后(lb)、右前(rf) 上电中位 (us)
// 低侧 lf+rb：1400~2000；高侧 lb+rf：1000~1600，关于 1500 镜像
constexpr uint16_t FWL_LEG_PWM_LOW_SIDE_MIN  = 1400;
constexpr uint16_t FWL_LEG_PWM_LOW_SIDE_MAX  = 2000;
constexpr uint16_t FWL_LEG_PWM_HIGH_SIDE_MIN = 1000;
constexpr uint16_t FWL_LEG_PWM_HIGH_SIDE_MAX = 1600;
constexpr uint16_t FWL_PWM_MAX               = 2000;
constexpr uint16_t FWL_RLFT_RC_MAP_MAX       = 1500; // RLFT 有效输入上限，映射后 offset=0
constexpr uint16_t FWL_RC_DEADZONE           = 20;
constexpr uint8_t  FWL_ROTOR_MOTOR_COUNT     = 4; // 当前轮腿机为四旋翼，AP_Motors 回调数组长度可能大于实际电机数
constexpr float    FWL_AIRBORNE_Z_G_MAX      = 0.30f;
constexpr float    FWL_TOUCHDOWN_Z_G_TRIGGER = 1.10f;
constexpr float    FWL_SPEED_REVERSAL_EPS    = 0.05f; // 目标轮速换向清积分阈值 (rad/s)
constexpr float    FWL_XPOS_HOLD_SPEED_M_S   = 0.05f; // 模式2停车后锁存位置的速度阈值 (m/s)

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
constexpr uint8_t  FWL_WHEEL_UART_PORT       = 7;
constexpr uint8_t  FWL_WHEEL_UART_HEADER0    = 0xA5;
constexpr uint8_t  FWL_WHEEL_UART_HEADER1    = 0x5A;
constexpr uint32_t FWL_WHEEL_UART_TIMEOUT_MS = 100;
constexpr uint32_t FWL_WHEEL_UART_HANDSHAKE_MS = 100;

uint16_t wheel_speed_cmd_to_pwm(float speed_cmd_rad_s, float speed_limit_rad_s)
{
    const float limit = MAX(1.0f, fabsf(speed_limit_rad_s));
    const float norm = constrain_float(speed_cmd_rad_s / limit, -1.0f, 1.0f);
    const int16_t pwm = (int16_t)lrintf((float)FWL_PWM_MIDDLE + norm * (float)(FWL_PWM_MAX - FWL_PWM_MIDDLE));
    return (uint16_t)constrain_int16(pwm, FWL_PWM_MIN, FWL_PWM_MAX);
}
#endif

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
    , _xpos_pos_d_term_m_s(0.0f)
    , _xpos_loop_active(false)
    , _xpos_pilot_vel_target_m_s(0.0f)
    , _xpos_target_pos_m(0.0f)
    , _xpos_pos_m(0.0f)
    , _xpos_pos_error_m(0.0f)
    , _xpos_vel_target_m_s(0.0f)
    , _xpos_forward_vel_m_s(0.0f)
    , _xpos_vel_error_m_s(0.0f)
    , _xpos_vel_i_term_rad(0.0f)
    , _xpos_forward_accel_mss(0.0f)
    , _xpos_vel_d_term_rad(0.0f)
    , _xpos_pitch_cmd_rad(0.0f)
    , _xpos_wheel_ff_rad_s(0.0f)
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
    , _ground_jump_return_pwm(FWL_LEG_HEIGHT_DEFAULT)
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

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    _wheel_uart = hal.serial(FWL_WHEEL_UART_PORT);
    if (_wheel_uart != nullptr) {
        _wheel_uart->begin(115200);
    }
    hal.console->printf("[FWL] SITL wheel outputs use SRV_Channel\n");
#elif HAL_MAX_CAN_PROTOCOL_DRIVERS
    _damiao_can = NEW_NOTHROW AP_Fly_Wheel_Leg_DamiaoCAN(_damiao_params);
    if (_damiao_can == nullptr) {
        hal.console->printf("[FWL] Failed to allocate Damiao CAN driver\n");
        return false;
    }
    _damiao_can->begin();
    hal.console->printf("[FWL] DamiaoCAN begin lid=%d rid=%d\n",
                        (int)_damiao_params.left_id.get(),
                        (int)_damiao_params.right_id.get());
#else
    hal.console->printf("[FWL] Damiao CAN driver unavailable on this board\n");
    return false;
#endif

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
        wheel_speed_request         = 0.0f;
        wheel_speed_target          = 0.0f;
    }

    const bool speed_loop_enabled = ground_mode && !pitch_only_active;
    const float requested_wheel_speed_target = (speed_loop_enabled && _channel_params.speed_target_channel.get() > 0) ? get_radio_speed_target() : 0.0f;
    if (fabsf(wheel_speed_request) > FWL_SPEED_REVERSAL_EPS
        && fabsf(requested_wheel_speed_target) > FWL_SPEED_REVERSAL_EPS
        && (wheel_speed_request < 0.0f) != (requested_wheel_speed_target < 0.0f)) {
        _ctrl_params.balance.speed_pid.reset_I();
    }
    wheel_speed_request = requested_wheel_speed_target;
    wheel_speed_target  = wheel_speed_request;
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
    }
    _wheel_control_mode    = new_mode;
    _wheel_control_enabled = _wheel_control_mode != WheelControlMode_Stop;
}

void AP_Fly_Wheel_Leg::reset_controllers()
{
    wheel_speed_target       = 0.0f;
    wheel_speed_request      = 0.0f;
    _left_wheel_speed_body   = 0.0f;
    _right_wheel_speed_body  = 0.0f;
    _left_wheel_speed_cmd    = 0.0f;
    _right_wheel_speed_cmd   = 0.0f;
    _speed_error_integral    = 0.0f;
    _speed_output            = 0.0f;
    _angle_output            = 0.0f;
    _speed_p_term            = 0.0f;
    _speed_i_term            = 0.0f;
    _pitch_angle_p_term      = 0.0f;
    _pitch_rate_p_term       = 0.0f;
    _leg_balance_pwm         = 0.0f;
    _leg_pid_saturated_last  = false;
    _roll_balance_pwm        = 0.0f;
    _roll_pid_saturated_last = false;
    pitch_target             = 0.0f;
    pitch_rate_target        = 0.0f;
    roll_target              = 0.0f;
    yaw_target               = yaw;
    yaw_target_valid         = false;
    _yaw_turn_output         = 0.0f;
    _forward_pos_target_valid = false;
    _forward_pos_target_ne_m.zero();
    _forward_pos_error_i_m_s = 0.0f;
    _xpos_pos_d_term_m_s     = 0.0f;
    _xpos_loop_active         = false;
    _xpos_pilot_vel_target_m_s = 0.0f;
    _xpos_target_pos_m        = 0.0f;
    _xpos_pos_m               = 0.0f;
    _xpos_pos_error_m         = 0.0f;
    _xpos_vel_target_m_s      = 0.0f;
    _xpos_forward_vel_m_s     = 0.0f;
    _xpos_vel_error_m_s       = 0.0f;
    _xpos_vel_i_term_rad      = 0.0f;
    _xpos_forward_accel_mss   = 0.0f;
    _xpos_vel_d_term_rad      = 0.0f;
    _xpos_pitch_cmd_rad       = 0.0f;
    _xpos_wheel_ff_rad_s      = 0.0f;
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

float AP_Fly_Wheel_Leg::get_radio_yaw_rate_target() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return 0.0f;
    }

    const int8_t turn_channel = _channel_params.turn_channel.get();
    if (turn_channel <= 0) {
        return 0.0f;
    }

    const uint16_t turn_pwm   = hal.rcin->read(turn_channel - 1);
    const float    turn_input = constrain_float(((float)turn_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                             -1.0f,
                                             1.0f);
    if (fabsf(turn_input) <= 0.05f) {
        return 0.0f;
    }

    return turn_input * radians(MAX(0.0f, _ctrl_params.yaw.turn_speed_limit.get()));
}

float AP_Fly_Wheel_Leg::update_yaw_turn_output(float dt_s)
{
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    // 实物使用转向杆开环差速，不用航向角误差闭环。
    if (ground_rotor_yaw_hold_active()) {
        _yaw_turn_output = 0.0f;
        return _yaw_turn_output;
    }
    const float yaw_open_loop = get_radio_yaw_rate_target();
    yaw_target       = yaw;
    yaw_target_valid = false;
    _yaw_turn_output = yaw_open_loop;
    return _yaw_turn_output;
#endif

    if (ground_rotor_yaw_hold_active()) {
        _yaw_turn_output = 0.0f;
        return _yaw_turn_output;
    }

    if (_wheel_control_mode != WheelControlMode_Ground) {
        yaw_target_valid = false;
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

void AP_Fly_Wheel_Leg::update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
                                                 float wheel_speed_rad_s,
                                                 float dt_s,
                                                 bool  hold_integrator)
{
    const float safe_dt = MAX(dt_s, 1.0e-3f);

    if (hold_integrator) {
        _ctrl_params.balance.speed_pid.reset_I();
        _ctrl_params.balance.pitch_rate_pid.reset_I();
        _ctrl_params.assist_pitch.pitch_rate_pid.reset_I();
        _ctrl_params.leg.leg_pid.reset_I();
        _ctrl_params.roll.roll_pid.reset_I();
    }

    // 速度环：Ground 旋翼辅助解锁后锁存 pitch-only，避免速度外环和旋翼俯仰辅助互相拉扯。
    const uint64_t now_us      = AP_HAL::micros64();
    const uint64_t speed_dt_us = now_us - _state.last_speed_loop_us;
    const bool speed_loop_enabled = _wheel_control_mode != WheelControlMode_Ground || !_ground_rotor_assist_pitch_only_active;
    if (speed_loop_enabled && speed_dt_us >= FWL_SPEED_LOOP_PERIOD_US) {
        const float speed_dt      = constrain_float(speed_dt_us * 1.0e-6f, 0.001f, 0.1f);
        _state.last_speed_loop_us = now_us;

        _speed_output = _ctrl_params.balance.speed_pid.update_all(wheel_speed_target,
                                                                  wheel_speed_rad_s,
                                                                  speed_dt,
                                                                  hold_integrator);
    } else if (!speed_loop_enabled) {
        _ctrl_params.balance.speed_pid.reset_I();
        _ctrl_params.balance.speed_pid.reset_filter();
        _speed_output = 0.0f;
    }

    const bool  assist_pitch_params_active = !speed_loop_enabled;
    const float active_pitch_limit_deg     = assist_pitch_params_active ? _ctrl_params.assist_pitch.pitch_limit_deg.get() : _ctrl_params.balance.pitch_limit_deg.get();

    const bool xpos_stick_pitch_mode = _ctrl_params.xpos.mode.get() == 2;
    if (!speed_loop_enabled && xpos_stick_pitch_mode) {
        if (!get_forward_position_pitch_target(active_pitch_limit_deg, safe_dt, pitch_target)) {
            pitch_target = get_radio_pitch_target_from_speed_channel(active_pitch_limit_deg);
        }
    } else if (_channel_params.pitch_target_channel.get() > 0) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_pos_d_term_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_loop_active = false;
        pitch_target = get_radio_pitch_target(active_pitch_limit_deg);
    } else if (!speed_loop_enabled) {
        if (!get_forward_position_pitch_target(active_pitch_limit_deg, safe_dt, pitch_target)) {
            pitch_target = get_radio_pitch_target_from_speed_channel(active_pitch_limit_deg);
        }
    } else {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_pos_d_term_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_loop_active = false;
        pitch_target = -_speed_output;
    }

    // 角度慢环：目标俯仰角 -> 目标俯仰角速度。
    const float pitch_error = degrees(pitch_target - pitch_rad);
    if (now_us - _state.last_angle_loop_us >= FWL_ANGLE_LOOP_PERIOD_US) {
        _state.last_angle_loop_us = now_us;
        const float pitch_p       = assist_pitch_params_active ? _ctrl_params.assist_pitch.pitch_p.get() : _ctrl_params.balance.pitch_p.get();
        _pitch_angle_p_term       = pitch_p * pitch_error;
        pitch_rate_target         = _pitch_angle_p_term;
    }

    // 角速度快环：目标俯仰角速度 -> 左右同向轮速修正。
    const float pitch_rate_deg_s = degrees(pitch_rate_rad_s);

    AC_PID &active_pitch_rate_pid = assist_pitch_params_active ? _ctrl_params.assist_pitch.pitch_rate_pid : _ctrl_params.balance.pitch_rate_pid;
    AC_PID &idle_pitch_rate_pid   = assist_pitch_params_active ? _ctrl_params.balance.pitch_rate_pid : _ctrl_params.assist_pitch.pitch_rate_pid;
    idle_pitch_rate_pid.reset_I();
    idle_pitch_rate_pid.reset_filter();

    _pitch_rate_p_term = active_pitch_rate_pid.update_all(pitch_rate_target, pitch_rate_deg_s, safe_dt, hold_integrator);
    _angle_output      = _pitch_rate_p_term;

    float wheel_balance_output = _angle_output;
    if (get_radio_balance_mix_enabled()) {
        const float  leg_mix_gain        = constrain_float(_ctrl_params.leg.mix_ratio.get(), 0.0f, 1.0f);
        const float  leg_pwm_max         = MAX(0.0f, _ctrl_params.leg.balance_pwm_max.get());
        const int8_t leg_dir             = (_ctrl_params.leg.balance_dir.get() < 0) ? -1 : 1;
        const bool   leg_hold_integrator = hold_integrator || _leg_pid_saturated_last;
        const float  leg_pid_out         = _ctrl_params.leg.leg_pid.update_all(pitch_target, pitch_rad, safe_dt, leg_hold_integrator);
        const float  leg_pwm_unclamped   = leg_mix_gain * (float)leg_dir * leg_pid_out;
        _leg_balance_pwm                 = constrain_float(leg_pwm_unclamped, -leg_pwm_max, leg_pwm_max);
        _leg_pid_saturated_last          = fabsf(leg_pwm_unclamped) >= leg_pwm_max;
    } else {
        _leg_balance_pwm        = 0.0f;
        _leg_pid_saturated_last = false;
        _ctrl_params.leg.leg_pid.reset_I();
        _ctrl_params.leg.leg_pid.reset_filter();
    }

    // 旋翼辅助 Ground 档只在跳跃期间启用腿部 roll 平衡：预压开始开启，回腿结束后关闭。
    const bool jump_roll_balance_active = _ground_jump_state != GroundJumpState::Idle;
    const bool roll_balance_enabled = _wheel_control_mode == WheelControlMode_Ground
                                      && (!_ground_rotor_assist_pitch_only_active || jump_roll_balance_active);
    if (roll_balance_enabled) {
        roll_target                       = get_radio_roll_target();
        const float  roll_pwm_max         = MAX(0.0f, _ctrl_params.roll.balance_pwm_max.get());
        const int8_t roll_dir             = (_ctrl_params.roll.balance_dir.get() < 0) ? -1 : 1;
        const bool   roll_hold_integrator = hold_integrator || _roll_pid_saturated_last;
        const float  roll_pid_out         = _ctrl_params.roll.roll_pid.update_all(roll_target, roll, safe_dt, roll_hold_integrator);
        const float  roll_pwm_unclamped   = (float)roll_dir * roll_pid_out;
        _roll_balance_pwm                 = constrain_float(roll_pwm_unclamped, -roll_pwm_max, roll_pwm_max);
        _roll_pid_saturated_last          = fabsf(roll_pwm_unclamped) >= roll_pwm_max;
    } else {
        roll_target              = 0.0f;
        _roll_balance_pwm        = 0.0f;
        _roll_pid_saturated_last = false;
        _ctrl_params.roll.roll_pid.reset_I();
        _ctrl_params.roll.roll_pid.reset_filter();
    }

    const float yaw_speed = update_yaw_turn_output(safe_dt);

    float wheel_ff_target_rad_s = 0.0f;
    const float wheel_ff_gain = constrain_float(_ctrl_params.xpos.wheel_ff_gain.get(), 0.0f, 1.0f);
    const float wheel_radius_m = 0.5f * MAX(0.0f, _sys_params.WHEEL_DIAMETER.get()) * 0.001f;
    if (_xpos_loop_active && wheel_ff_gain > 0.0f && wheel_radius_m > 0.001f) {
        wheel_ff_target_rad_s = wheel_ff_gain * _xpos_vel_target_m_s / wheel_radius_m;
        const float wheel_speed_limit_rad_s = MAX(0.0f, _damiao_params.vel_max.get());
        wheel_ff_target_rad_s = constrain_float(wheel_ff_target_rad_s,
                                                -wheel_speed_limit_rad_s,
                                                wheel_speed_limit_rad_s);
    }

    if (!_xpos_loop_active || wheel_ff_gain <= 0.0f) {
        _xpos_wheel_ff_rad_s = 0.0f;
    } else {
        const float wheel_ff_accel_rad_ss = MAX(0.0f, _ctrl_params.xpos.wheel_ff_accel.get());
        if (wheel_ff_accel_rad_ss > 0.0f) {
            const float wheel_ff_delta_max_rad_s = wheel_ff_accel_rad_ss * safe_dt;
            _xpos_wheel_ff_rad_s += constrain_float(wheel_ff_target_rad_s - _xpos_wheel_ff_rad_s,
                                                     -wheel_ff_delta_max_rad_s,
                                                     wheel_ff_delta_max_rad_s);
        } else {
            _xpos_wheel_ff_rad_s = wheel_ff_target_rad_s;
        }
    }

    const float wheel_speed_limit_rad_s = MAX(0.0f, _damiao_params.vel_max.get());
    const float wheel_ff_available_rad_s = MAX(0.0f, wheel_speed_limit_rad_s - fabsf(wheel_balance_output) - fabsf(yaw_speed));
    const float wheel_forward_output_rad_s = constrain_float(_xpos_wheel_ff_rad_s,
                                                             -wheel_ff_available_rad_s,
                                                             wheel_ff_available_rad_s);
    _left_wheel_speed_cmd = constrain_float(wheel_balance_output + wheel_forward_output_rad_s + yaw_speed,
                                            -wheel_speed_limit_rad_s,
                                            wheel_speed_limit_rad_s);
    _right_wheel_speed_cmd = constrain_float(wheel_balance_output + wheel_forward_output_rad_s - yaw_speed,
                                             -wheel_speed_limit_rad_s,
                                             wheel_speed_limit_rad_s);
    // _left_wheel_speed_cmd  = _angle_output - _speed_output;
    // _right_wheel_speed_cmd = _angle_output - _speed_output;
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

bool AP_Fly_Wheel_Leg::flight_wheel_range_blocked() const
{
    if (_wheel_control_mode != WheelControlMode_Flight) {
        return false;
    }
    if (!_down_rf_healthy) {
        return true;
    }

    const float flight_rf_limit_cm = MAX(0.0f, _ctrl_params.flight.flight_wheel_rf_cm.get());
    return _down_rf_cm_filt > flight_rf_limit_cm;
}

bool AP_Fly_Wheel_Leg::flight_integrator_hold(uint32_t now_ms) const
{
    if (_wheel_control_mode != WheelControlMode_Flight) {
        return false;
    }

    const uint32_t touchdown_i_hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.flight.touchdown_integrator_hold_ms.get());
    const bool     in_touchdown_grace  = _last_touchdown_ms != 0U && (now_ms - _last_touchdown_ms) < touchdown_i_hold_ms;
    return _wheel_airborne_inhibit || in_touchdown_grace;
}

bool AP_Fly_Wheel_Leg::unlock_integrator_hold(uint32_t now_ms) const
{
    if (_wheel_control_mode == WheelControlMode_Stop) {
        return false;
    }

    const uint32_t unlock_i_hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.flight.unlock_integrator_hold_ms.get());
    return _last_unlock_ms != 0U && (now_ms - _last_unlock_ms) < unlock_i_hold_ms;
}

void AP_Fly_Wheel_Leg::reset_wheel_air_state()
{
    _wheel_airborne_inhibit = false;
}

void AP_Fly_Wheel_Leg::update_wheel_air_state(bool wheel_control_enabled, bool flight_mode_active)
{
    const Vector3f& accel_body = AP::ins().get_accel();
    _accel_z_mss               = accel_body.z;
    _accel_z_ef_g              = fabsf(_accel_z_mss) / GRAVITY_MSS;

    if (!wheel_control_enabled || !flight_mode_active) {
        reset_wheel_air_state();
        return;
    }

    if (_ctrl_params.flight.airborne_detect_enable.get() <= 0) {
        reset_wheel_air_state();
        return;
    }

    const float flight_rf_limit_cm    = MAX(0.0f, _ctrl_params.flight.flight_wheel_rf_cm.get());
    const bool  rf_says_low           = _down_rf_healthy && _down_rf_cm_filt < flight_rf_limit_cm;
    const bool  az_up_hard_impact     = _accel_z_mss < -MAX(0.0f, _ctrl_params.flight.touchdown_az_up_ms2.get());
    const float airborne_rf_cm        = MAX(0.0f, _ctrl_params.flight.airborne_latch_rf_cm.get());
    const bool  rf_says_airborne      = _down_rf_healthy && _down_rf_cm_filt > airborne_rf_cm;
    const float airborne_z_g_max      = MAX(0.0f, _ctrl_params.flight.airborne_z_g_max.get());
    const float touchdown_z_g_trigger = MAX(0.0f, _ctrl_params.flight.touchdown_z_g_trigger.get());

    if (!_wheel_airborne_inhibit) {
        if (rf_says_airborne && _accel_z_ef_g < airborne_z_g_max) {
            _wheel_airborne_inhibit = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] AIRBORNE LATCH: rf=%.1f>%.0f azG=%.2f<%.2f",
                          (double)_down_rf_cm_filt,
                          (double)airborne_rf_cm,
                          (double)_accel_z_ef_g,
                          (double)airborne_z_g_max);
        }
        return;
    }

    const bool az_hard_impact = _accel_z_ef_g >= touchdown_z_g_trigger || az_up_hard_impact;
    if (az_hard_impact && rf_says_low) {
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                      "[FWL] TOUCHDOWN: azG=%.2f rf=%.1f",
                      (double)_accel_z_ef_g,
                      (double)_down_rf_cm_filt);
        force_disarm_on_touchdown();
        reset_wheel_air_state();
        reset_controllers();
        _last_touchdown_ms = AP_HAL::millis();
    }
}

void AP_Fly_Wheel_Leg::update_ground_jump(uint32_t now_ms)
{
    const bool ground_mode = _wheel_control_mode == WheelControlMode_Ground;
    const int8_t jump_channel = _ctrl_params.jump.trigger_channel.get();
    if (!ground_mode || _ctrl_params.jump.enable.get() <= 0 || jump_channel <= 0 || rc().in_rc_failsafe()) {
        _ground_jump_state = GroundJumpState::Idle;
        _ground_jump_throttle_start_ms = 0;
        _ground_jump_trigger_high = false;
        yaw_target_valid = false;
        return;
    }

    const uint16_t jump_pwm = hal.rcin->read(jump_channel - 1);
    const bool trigger_high = jump_pwm > 1700;
    const bool trigger_rising = trigger_high && !_ground_jump_trigger_high;
    _ground_jump_trigger_high = trigger_high;

    switch (_ground_jump_state) {
    case GroundJumpState::Idle:
        if (trigger_rising) {
            _ground_jump_return_pwm = get_radio_height_target();
            _ground_jump_state = GroundJumpState::Preload;
            _ground_jump_state_start_ms = now_ms;
            _ground_jump_throttle_start_ms = 0;
            yaw_target = _ahrs->yaw;
            yaw_target_valid = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump preload");
        }
        break;

    case GroundJumpState::Preload:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.preload_ms.get())) {
            _ground_jump_state = GroundJumpState::Extend;
            _ground_jump_state_start_ms = now_ms;
            _ground_jump_throttle_start_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump extend");
        }
        break;

    case GroundJumpState::Extend:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.extend_ms.get())) {
            const uint32_t hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.jump.hold_ms.get());
            if (hold_ms > 0U) {
                _ground_jump_state = GroundJumpState::Hold;
                _ground_jump_state_start_ms = now_ms;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump hold");
            } else {
                _ground_jump_state = GroundJumpState::Return;
                _ground_jump_state_start_ms = now_ms;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump return");
            }
        }
        break;

    case GroundJumpState::Hold:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.hold_ms.get())) {
            _ground_jump_state = GroundJumpState::Return;
            _ground_jump_state_start_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump return");
        }
        break;

    case GroundJumpState::Return:
        if (now_ms - _ground_jump_state_start_ms >= (uint32_t)MAX(0, (int)_ctrl_params.jump.return_ms.get())) {
            _ground_jump_state = GroundJumpState::Idle;
            _ground_jump_throttle_start_ms = 0;
            yaw_target_valid = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] jump done");
        }
        break;
    }
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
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
#endif

float AP_Fly_Wheel_Leg::get_body_wheel_speed()
{
    float   wheel_speed_sum = 0.0f;
    uint8_t wheel_count     = 0;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    read_wheel_uart();
    const uint32_t now_ms = AP_HAL::millis();
    const bool wheel_uart_fresh = _wheel_uart_last_ms != 0 &&
        now_ms - _wheel_uart_last_ms <= FWL_WHEEL_UART_TIMEOUT_MS;
    if (wheel_uart_fresh) {
        wheel_speed_sum += _left_wheel_speed_body;
        wheel_speed_sum += _right_wheel_speed_body;
        wheel_count = 2;
    } else {
        _left_wheel_speed_body = 0.0f;
        _right_wheel_speed_body = 0.0f;
    }
    if (now_ms - _wheel_uart_last_debug_ms >= 1000) {
        if (wheel_uart_fresh) {
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                          "[FWL] wheel uart l=%.3f r=%.3f frames=%lu",
                          (double)_left_wheel_speed_body,
                          (double)_right_wheel_speed_body,
                          (unsigned long)_wheel_uart_frames);
        } else {
            const uint32_t age_ms = _wheel_uart_last_ms == 0 ? 0 : now_ms - _wheel_uart_last_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                          "[FWL] wheel uart waiting rx=%lu frames=%lu age=%lu",
                          (unsigned long)_wheel_uart_rx_bytes,
                          (unsigned long)_wheel_uart_frames,
                          (unsigned long)age_ms);
        }
        _wheel_uart_last_debug_ms = now_ms;
    }
#else
    const int8_t tire_l_dir = _sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _sys_params.TIRE_R_DIR.get();

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr) {
        if (_damiao_can->healthy(0)) {
            _left_wheel_speed_body = (float)tire_l_dir * _damiao_can->get_velocity(0);
            wheel_speed_sum += _left_wheel_speed_body;
            wheel_count++;
        } else {
            _left_wheel_speed_body = 0.0f;
        }
        if (_damiao_can->healthy(1)) {
            _right_wheel_speed_body = (float)tire_r_dir * _damiao_can->get_velocity(1);
            wheel_speed_sum += _right_wheel_speed_body;
            wheel_count++;
        } else {
            _right_wheel_speed_body = 0.0f;
        }
    }
#endif
#endif

    return (wheel_count > 0) ? (wheel_speed_sum / (float)wheel_count) : 0.0f;
}

float AP_Fly_Wheel_Leg::get_radio_pitch_target(float pitch_limit_deg) const
{
    const int8_t pitch_channel = _channel_params.pitch_target_channel.get();
    if (pitch_channel <= 0) {
        return 0.0f;
    }

    const uint16_t pitch_pwm = hal.rcin->read(pitch_channel - 1);

    const float pitch_input = constrain_float(((float)pitch_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                              -1.0f,
                                              1.0f);
    return pitch_input * radians(MAX(0.0f, pitch_limit_deg));
}

float AP_Fly_Wheel_Leg::get_radio_pitch_target_from_speed_channel(float pitch_limit_deg) const
{
    const int8_t speed_channel = _channel_params.speed_target_channel.get();
    if (speed_channel <= 0) {
        return 0.0f;
    }

    uint16_t speed_pwm = hal.rcin->read(speed_channel - 1);

    if (speed_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE && speed_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE) {
        speed_pwm = FWL_PWM_MIDDLE;
    }

    const float speed_input = constrain_float(((float)speed_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                              -1.0f,
                                              1.0f);
    const int8_t speed_dir = (_channel_params.speed_target_dir.get() < 0) ? -1 : 1;
    return -(float)speed_dir * speed_input * radians(MAX(0.0f, pitch_limit_deg));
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

bool AP_Fly_Wheel_Leg::get_forward_position_pitch_target(float pitch_limit_deg, float dt_s, float &target_rad)
{
    if (_wheel_control_mode != WheelControlMode_Ground
        || !_ground_rotor_assist_pitch_only_active
        || _ctrl_params.xpos.enable.get() <= 0
        || _channel_params.speed_target_channel.get() <= 0) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_loop_active = false;
        return false;
    }

    uint16_t speed_pwm = hal.rcin->read(_channel_params.speed_target_channel.get() - 1);
    const bool stick_centered = speed_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE
                                && speed_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE;
    if (_ctrl_params.xpos.mode.get() == 2 && !stick_centered) {
        // 模式2有杆量时退出位置环；杆回中后从当前位置重新锁存，避免追赶旧目标。
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_pos_d_term_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_loop_active = false;
        return false;
    }
    if (stick_centered) {
        speed_pwm = FWL_PWM_MIDDLE;
    }

    Vector2f pos_ne_m;
    Vector2f vel_ne_m_s;
    if (!get_position_velocity_ne_m(pos_ne_m, vel_ne_m_s)) {
        _forward_pos_target_valid = false;
        _forward_pos_error_i_m_s = 0.0f;
        _xpos_vel_i_term_rad = 0.0f;
        _xpos_loop_active = false;
        return false;
    }

    const float speed_input = constrain_float(((float)speed_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                              -1.0f,
                                              1.0f);
    const int8_t speed_dir = (_channel_params.speed_target_dir.get() < 0) ? -1 : 1;
    const float  speed_max = MAX(0.0f, _ctrl_params.xpos.speed_max.get());
    const float  pilot_vel_target_m_s = (float)speed_dir * speed_input * speed_max;
    const Vector2f forward_ne(cosf(yaw), sinf(yaw));
    const float forward_vel_m_s = vel_ne_m_s.x * forward_ne.x + vel_ne_m_s.y * forward_ne.y;

    if (!_forward_pos_target_valid) {
        // 模式2松杆后先以零速度闭环制动，速度足够小时再锁存位置，避免返回松杆瞬间的位置。
        _forward_pos_target_ne_m = pos_ne_m;
        _forward_pos_error_i_m_s = 0.0f;
        if (_ctrl_params.xpos.mode.get() != 2 || fabsf(forward_vel_m_s) <= FWL_XPOS_HOLD_SPEED_M_S) {
            _forward_pos_target_valid = true;
        }
    }
    const bool waiting_for_position_hold = !_forward_pos_target_valid;

    const float safe_dt = constrain_float(dt_s, 0.001f, 0.1f);
    _forward_pos_target_ne_m += forward_ne * (pilot_vel_target_m_s * safe_dt);

    const Vector2f pos_error_ne_m = _forward_pos_target_ne_m - pos_ne_m;
    const float pos_error_m = pos_error_ne_m.x * forward_ne.x + pos_error_ne_m.y * forward_ne.y;
    const Vector3f &accel_ef_mss = _ahrs->get_accel_ef();
    const float forward_accel_mss = accel_ef_mss.x * forward_ne.x + accel_ef_mss.y * forward_ne.y;
    const float pos_i = MAX(0.0f, _ctrl_params.xpos.pos_i.get());
    if (pos_i > 0.0f && speed_max > 0.0f) {
        _forward_pos_error_i_m_s += pos_i * pos_error_m * safe_dt;
        _forward_pos_error_i_m_s = constrain_float(_forward_pos_error_i_m_s, -speed_max, speed_max);
    } else {
        _forward_pos_error_i_m_s = 0.0f;
    }
    // 目标位置沿前向以 pilot_vel_target_m_s 移动，位置误差导数为目标速度减实际速度。
    const float pos_d_term_m_s = waiting_for_position_hold ? 0.0f : MAX(0.0f, _ctrl_params.xpos.pos_d.get()) * (pilot_vel_target_m_s - forward_vel_m_s);
    const float vel_target_raw_m_s = constrain_float(pilot_vel_target_m_s + _ctrl_params.xpos.pos_p.get() * pos_error_m + _forward_pos_error_i_m_s + pos_d_term_m_s,
                                                     -speed_max,
                                                     speed_max);
    float vel_target_m_s = vel_target_raw_m_s;
    const float decel_max = MAX(0.0f, _ctrl_params.xpos.decel_max.get());
    if (is_zero(pilot_vel_target_m_s) && decel_max > 0.0f) {
        // 停车速度由剩余距离决定：v^2=2*a*s；到达位置目标时速度目标自然收敛到零。
        const float braking_speed_max_m_s = sqrtf(2.0f * decel_max * fabsf(pos_error_m));
        vel_target_m_s = constrain_float(vel_target_raw_m_s,
                                         -braking_speed_max_m_s,
                                         braking_speed_max_m_s);
    }
    const float vel_error_m_s = vel_target_m_s - forward_vel_m_s;
    const float pitch_limit_rad = radians(MAX(0.0f, pitch_limit_deg));
    const float vel_p_term_rad = -_ctrl_params.xpos.vel_p.get() * vel_error_m_s;
    const float vel_d_term_rad = MAX(0.0f, _ctrl_params.xpos.vel_d.get()) * forward_accel_mss;
    const float vel_i = MAX(0.0f, _ctrl_params.xpos.vel_i.get());
    if (vel_i > 0.0f && pitch_limit_rad > 0.0f) {
        const float vel_i_delta_rad = -vel_i * vel_error_m_s * safe_dt;
        const float vel_i_candidate_rad = constrain_float(_xpos_vel_i_term_rad + vel_i_delta_rad,
                                                           -pitch_limit_rad,
                                                           pitch_limit_rad);
        const float pitch_cmd_candidate_rad = vel_p_term_rad + vel_i_candidate_rad + vel_d_term_rad;
        const bool integrator_pushes_positive_limit = pitch_cmd_candidate_rad >= pitch_limit_rad && vel_i_delta_rad > 0.0f;
        const bool integrator_pushes_negative_limit = pitch_cmd_candidate_rad <= -pitch_limit_rad && vel_i_delta_rad < 0.0f;
        if (!integrator_pushes_positive_limit && !integrator_pushes_negative_limit) {
            _xpos_vel_i_term_rad = vel_i_candidate_rad;
        }
    } else {
        _xpos_vel_i_term_rad = 0.0f;
    }
    const float pitch_cmd = vel_p_term_rad + _xpos_vel_i_term_rad + vel_d_term_rad;
    _xpos_loop_active          = true;
    _xpos_pilot_vel_target_m_s = pilot_vel_target_m_s;
    _xpos_target_pos_m         = _forward_pos_target_ne_m.x * forward_ne.x + _forward_pos_target_ne_m.y * forward_ne.y;
    _xpos_pos_m                = pos_ne_m.x * forward_ne.x + pos_ne_m.y * forward_ne.y;
    _xpos_pos_error_m          = pos_error_m;
    _xpos_pos_d_term_m_s       = pos_d_term_m_s;
    _xpos_vel_target_m_s       = vel_target_m_s;
    _xpos_forward_vel_m_s      = forward_vel_m_s;
    _xpos_vel_error_m_s        = vel_error_m_s;
    _xpos_forward_accel_mss    = forward_accel_mss;
    _xpos_vel_d_term_rad       = vel_d_term_rad;
    _xpos_pitch_cmd_rad        = pitch_cmd;
    target_rad = constrain_float(pitch_cmd, -pitch_limit_rad, pitch_limit_rad);
    return true;
}

float AP_Fly_Wheel_Leg::get_radio_roll_target() const
{
    const int8_t roll_channel = _channel_params.roll_target_channel.get();
    if (roll_channel <= 0) {
        return 0.0f;
    }

    uint16_t roll_pwm = hal.rcin->read(roll_channel - 1);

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

    uint16_t speed_pwm = hal.rcin->read(speed_channel - 1);

    if (speed_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE && speed_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE) {
        speed_pwm = FWL_PWM_MIDDLE;
    }

    const float speed_input = constrain_float(((float)speed_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                              -1.0f,
                                              1.0f);
    const int8_t speed_dir = (_channel_params.speed_target_dir.get() < 0) ? -1 : 1;
    return (float)speed_dir * speed_input * _ctrl_params.balance.speed_limit.get();
}

float AP_Fly_Wheel_Leg::get_radio_height_target() const
{
    const int8_t height_channel = _channel_params.height_channel.get();
    if (height_channel <= 0) {
        return FWL_LEG_HEIGHT_DEFAULT;
    }

    const uint16_t height_pwm   = hal.rcin->read(height_channel - 1);
    const float    height_pwm_f = constrain_float((float)height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    return height_pwm_f;
#else
    return linear_interpolate((float)FWL_LEG_HEIGHT_CH_MIN,
                              (float)FWL_LEG_HEIGHT_CH_MAX,
                              height_pwm_f,
                              (float)FWL_PWM_MIN,
                              (float)FWL_PWM_MAX);
#endif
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
        return constrain_float(_ground_jump_return_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    case GroundJumpState::Idle:
        return constrain_float(radio_height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    }

    return constrain_float(radio_height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
}

#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
float AP_Fly_Wheel_Leg::get_radio_right_leg_lift_offset_pwm() const
{
    const int8_t lift_channel = _channel_params.right_leg_lift_channel.get();
    if (lift_channel <= 0) {
        return 0.0f;
    }

    const uint16_t lift_pwm   = hal.rcin->read(lift_channel - 1);
    const float    lift_pwm_f = constrain_float((float)lift_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    // 遥控 1000~2000 线性映射到原先有效的 1000~1500，舵机输出行程不变
    const float mapped_pwm = (float)FWL_PWM_MIN
        + (lift_pwm_f - (float)FWL_PWM_MIN) * ((float)FWL_RLFT_RC_MAP_MAX - (float)FWL_PWM_MIN)
            / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIN);
    const int8_t lift_dir = (_ctrl_params.leg.right_lift_dir.get() < 0) ? -1 : 1;
    return (mapped_pwm - (float)FWL_LEG_HEIGHT_MIRROR_CTR) * (float)lift_dir;
}
#endif

bool AP_Fly_Wheel_Leg::get_radio_balance_mix_enabled() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return false;
    }

    const int8_t mix_channel = _channel_params.balance_mix_channel.get();
    if (mix_channel <= 0) {
        return false;
    }

    const uint16_t mix_pwm = hal.rcin->read(mix_channel - 1);
    return mix_pwm > 1700;
}

void AP_Fly_Wheel_Leg::write_leg_pwm_outputs()
{
    // 直接 PWM 主动杆控制：高度通道给基准 PWM，左右方向/中心偏移用于机械校准。
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    const float left_rear_center_pwm   = (float)FWL_LEG_PWM_HIGH_SIDE_CTR + _sys_params.SERVO_L_OFS.get(); // lb
    const float left_front_center_pwm  = (float)FWL_LEG_PWM_LOW_SIDE_CTR + _sys_params.SERVO_L_OFS.get();  // lf
    const float right_front_center_pwm = (float)FWL_LEG_PWM_HIGH_SIDE_CTR + _sys_params.SERVO_R_OFS.get(); // rf
    const auto  clamp_low_side_pwm     = [](float pwm) {
        return (uint16_t)constrain_float(pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX);
    };
    const auto clamp_high_side_pwm = [](float pwm) {
        return (uint16_t)constrain_float(pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX);
    };
    const auto clamp_right_leg_pwm = [](float pwm, float max_pwm, float leg_min_pwm, float leg_max_pwm) {
        const float cap = MIN(max_pwm, leg_max_pwm);
        return (uint16_t)constrain_float(pwm, leg_min_pwm, cap);
    };
#endif

    if (_wheel_control_mode == WheelControlMode_Flight) {
        _leg_balance_pwm         = 0.0f;
        _leg_pid_saturated_last  = false;
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        const auto clamp_sitl_leg_pwm = [](float pwm) {
            return (uint16_t)constrain_float(pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
        };
        const float left_lb_out  = (float)FWL_PWM_MIDDLE + _sys_params.SERVO_L_OFS.get();
        const float left_lf_out  = (float)FWL_PWM_MIDDLE + _sys_params.SERVO_L_OFS.get();
        const float right_front_center_pwm_flight = (float)FWL_PWM_MIDDLE + _sys_params.SERVO_R_OFS.get();
#else
        const float left_lb_out  = (float)clamp_high_side_pwm(left_rear_center_pwm);
        const float left_lf_out  = (float)clamp_low_side_pwm(left_front_center_pwm);
        const float left_cap_pwm = MAX(left_lb_out, left_lf_out);
        const float right_front_center_pwm_flight = right_front_center_pwm;
#endif

        float right_leg_lift_pwm = 0.0f;
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        const float rf_out_pwm = right_front_center_pwm_flight;
#else
        right_leg_lift_pwm     = get_radio_right_leg_lift_offset_pwm();
        _right_leg_lift_pwm    = right_leg_lift_pwm;
        const float rf_out_pwm = right_front_center_pwm_flight - right_leg_lift_pwm;
#endif
        const float rb_out_pwm = (float)(2U * FWL_LEG_HEIGHT_MIRROR_CTR) - right_front_center_pwm_flight + right_leg_lift_pwm;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_sitl_leg_pwm(left_lb_out) + _sys_params.SERVO_LB_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_sitl_leg_pwm(left_lf_out) + _sys_params.SERVO_LF_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_sitl_leg_pwm(rb_out_pwm) + _sys_params.SERVO_RB_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_sitl_leg_pwm(rf_out_pwm) + _sys_params.SERVO_RF_OFS.get());
#else
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, (uint16_t)(left_lb_out + _sys_params.SERVO_LB_OFS.get()));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, (uint16_t)(left_lf_out + _sys_params.SERVO_LF_OFS.get()));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb,
                                     clamp_right_leg_pwm(rb_out_pwm, left_cap_pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX)
                                     + _sys_params.SERVO_RB_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf,
                                     clamp_right_leg_pwm(rf_out_pwm, left_cap_pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX)
                                     + _sys_params.SERVO_RF_OFS.get());
#endif
        return;
    }

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // 仿真主动杆以 1500us 为统一中位，直接由高度通道偏移生成四路 PWM。
    const float  height_pwm_cmd           = get_ground_jump_height_target(get_radio_height_target());
    const float  height_travel            = height_pwm_cmd - (float)FWL_PWM_MIDDLE;
    const int8_t servo_l_dir              = (_sys_params.SERVO_L_DIR.get() < 0) ? -1 : 1;
    const int8_t servo_r_dir              = (_sys_params.SERVO_R_DIR.get() < 0) ? -1 : 1;
    const auto   clamp_sitl_leg_pwm       = [](float pwm) {
        return (uint16_t)constrain_float(pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    };
    const auto low_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0) {
            return (float)FWL_PWM_MIDDLE + ofs + travel;
        }
        return (float)FWL_PWM_MIDDLE + ofs - travel;
    };
    const auto high_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0) {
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

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_sitl_leg_pwm(lb_pwm) + _sys_params.SERVO_LB_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_sitl_leg_pwm(lf_pwm) + _sys_params.SERVO_LF_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_sitl_leg_pwm(rb_pwm) + _sys_params.SERVO_RB_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_sitl_leg_pwm(rf_pwm) + _sys_params.SERVO_RF_OFS.get());
    return;
#else
    // 实物高度：直接把高度 PWM 作为主动杆目标。
    const float  height_input_pwm         = get_ground_jump_height_target(get_radio_height_target());
    const float  height_pwm_cmd           = height_input_pwm;
    const float  height_travel            = height_pwm_cmd - (float)FWL_LEG_PWM_LOW_SIDE_MIN;
    const int8_t servo_l_dir              = (_sys_params.SERVO_L_DIR.get() < 0) ? -1 : 1;
    const int8_t servo_r_dir              = (_sys_params.SERVO_R_DIR.get() < 0) ? -1 : 1;
    const auto   low_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0) {
            return (float)FWL_LEG_PWM_LOW_SIDE_CTR + ofs + travel;
        }
        return (float)FWL_LEG_PWM_LOW_SIDE_MAX + ofs - travel;
    };
    const auto high_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0) {
            return (float)FWL_LEG_PWM_HIGH_SIDE_CTR + ofs - travel;
        }
        return (float)FWL_LEG_PWM_HIGH_SIDE_MIN + ofs + travel;
    };

    const float left_height_travel  = height_travel + _roll_balance_pwm;
    const float right_height_travel = height_travel - _roll_balance_pwm;
    // 腿部 pitch 平衡在左右腿上反向叠加；高度仍保持前后主动杆镜像混控。
    const float lb_pwm       = high_side_pwm_from_height(left_height_travel, servo_l_dir, (float)_sys_params.SERVO_L_OFS.get()) + _leg_balance_pwm;
    const float lf_pwm       = low_side_pwm_from_height(left_height_travel, servo_l_dir, (float)_sys_params.SERVO_L_OFS.get()) + _leg_balance_pwm;
    const float left_lb_out  = (float)clamp_high_side_pwm(lb_pwm);
    const float left_lf_out  = (float)clamp_low_side_pwm(lf_pwm);
    const float left_cap_pwm = MAX(left_lb_out, left_lf_out);

    // RLFT：在方向校正后的 rf(高侧)上减去 (RLFT-1500)；rb(低侧) 与 rf 关于 1500 镜像
    const float rf_base_pwm = high_side_pwm_from_height(right_height_travel, servo_r_dir, (float)_sys_params.SERVO_R_OFS.get());
    _right_leg_lift_pwm     = get_radio_right_leg_lift_offset_pwm();
    const float rf_lift_pwm = rf_base_pwm - _right_leg_lift_pwm;
    const float rf_out_pwm  = rf_lift_pwm - _leg_balance_pwm;
    const float rb_out_pwm  = (float)(2U * FWL_LEG_HEIGHT_MIRROR_CTR) - rf_lift_pwm - _leg_balance_pwm;

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, (uint16_t)(left_lb_out + _sys_params.SERVO_LB_OFS.get()));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, (uint16_t)(left_lf_out + _sys_params.SERVO_LF_OFS.get()));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb,
                                 clamp_right_leg_pwm(rb_out_pwm, left_cap_pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX)
                                 + _sys_params.SERVO_RB_OFS.get());
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf,
                                 clamp_right_leg_pwm(rf_out_pwm, left_cap_pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX)
                                 + _sys_params.SERVO_RF_OFS.get());
#endif
}

void AP_Fly_Wheel_Leg::send_wheel_outputs(bool wheel_output_enabled)
{
    const int8_t tire_l_dir            = _sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir            = _sys_params.TIRE_R_DIR.get();
    const float  left_motor_speed_cmd  = _left_wheel_speed_cmd * (float)tire_l_dir;
    const float  right_motor_speed_cmd = _right_wheel_speed_cmd * (float)tire_r_dir;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    const float speed_limit = _damiao_params.vel_max.get();
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l,
                                 wheel_output_enabled ? wheel_speed_cmd_to_pwm(left_motor_speed_cmd, speed_limit) : FWL_PWM_MIDDLE);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r,
                                 wheel_output_enabled ? wheel_speed_cmd_to_pwm(right_motor_speed_cmd, speed_limit) : FWL_PWM_MIDDLE);
    return;
#endif

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can == nullptr) {
        return;
    }

    if (!wheel_output_enabled) {
        _damiao_can->stop();
        return;
    }

    _damiao_can->send_speed(left_motor_speed_cmd, right_motor_speed_cmd);
#else
    (void)wheel_output_enabled;
#endif
}

float AP_Fly_Wheel_Leg::map_ground_rotor_throttle(float throttle_in)
{
    if (!ground_rotor_assist_active()) {
        _ground_rotor_assist_pitch_only_active = false;
        return throttle_in;
    }

    const float throttle = constrain_float(throttle_in, 0.0f, 1.0f);
    float max_throttle = _ctrl_params.assist.max_stand_throttle.get();
    const bool jump_throttle_active = _ground_jump_state == GroundJumpState::Extend;
    if (jump_throttle_active && _ground_jump_throttle_start_ms != 0U && _ctrl_params.jump.extend_throttle_enable.get() > 0) {
        const uint32_t throttle_ms = (uint32_t)MAX(0, (int)_ctrl_params.jump.extend_throttle_ms.get());
        if (throttle_ms == 0U || AP_HAL::millis() - _ground_jump_throttle_start_ms < throttle_ms) {
            max_throttle = _ctrl_params.jump.extend_throttle.get();
        }
    }
    max_throttle = constrain_float(max_throttle, 0.0f, 1.0f);
    return throttle * max_throttle;
}

float AP_Fly_Wheel_Leg::ground_rotor_pitch_target_cd() const
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return 0.0f;
    }

    const float error_gain      = constrain_float(_ctrl_params.assist.pitch_error_gain.get(), 0.0f, 1.0f);
    const float rate_d          = MAX(0.0f, _ctrl_params.assist.pitch_rate_d.get());
    const float assist_limit    = radians(MAX(0.0f, _ctrl_params.assist.pitch_limit_deg.get()));
    const float pitch_error     = pitch_target - pitch;
    const float assist_pitch    = constrain_float(error_gain * pitch_error - rate_d * pitch_rate,
                                                  -assist_limit,
                                                  assist_limit);
    const float rotor_pitch_rad = pitch + assist_pitch;
    return degrees(rotor_pitch_rad) * 100.0f;
}

void AP_Fly_Wheel_Leg::apply_rotor_ground_assist()
{
    if (_motors == nullptr) {
        return;
    }

    if (_motors->get_throttle() > 0.0f) {
        _motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }
}

void AP_Fly_Wheel_Leg::limit_rotor_ground_thrust(float* thrust, uint8_t num_motors)
{
    _rotor_thrust_sum_raw     = 0.0f;
    _rotor_thrust_sum_limited = 0.0f;
    _rotor_thrust_scale       = 1.0f;
    for (uint8_t i = 0; i < ARRAY_SIZE(_rotor_thrust_raw); i++) {
        _rotor_thrust_raw[i]     = 0.0f;
        _rotor_thrust_limited[i] = 0.0f;
    }

    if (_wheel_control_mode != WheelControlMode_Ground
        || thrust == nullptr
        || num_motors == 0) {
        return;
    }

    const uint8_t rotor_count = MIN(num_motors, FWL_ROTOR_MOTOR_COUNT);
    float         thrust_sum  = 0.0f;
    for (uint8_t i = 0; i < rotor_count; i++) {
        const float raw_thrust = MAX(0.0f, thrust[i]);
        thrust_sum += raw_thrust;
        if (i < ARRAY_SIZE(_rotor_thrust_raw)) {
            _rotor_thrust_raw[i] = raw_thrust;
        }
    }
    _rotor_thrust_sum_raw = thrust_sum;
    for (uint8_t i = 0; i < rotor_count; i++) {
        if (i < ARRAY_SIZE(_rotor_thrust_limited)) {
            _rotor_thrust_limited[i] = _rotor_thrust_raw[i];
        }
    }
    _rotor_thrust_sum_limited = thrust_sum;
}

void AP_Fly_Wheel_Leg::inhibit_rotor_outputs()
{
    if (_motors == nullptr) {
        return;
    }

    _motors->set_throttle(0.0f);
    _motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
}

void AP_Fly_Wheel_Leg::force_disarm_on_touchdown()
{
    AP_Arming* arming = AP_Arming::get_singleton();
    if (arming == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] disarm: arming singleton null");
        return;
    }
    if (!arming->is_armed()) {
        return;
    }

    const bool ok = arming->disarm(AP_Arming::Method::TERMINATION, false);
    GCS_SEND_TEXT(ok ? MAV_SEVERITY_NOTICE : MAV_SEVERITY_ERROR,
                  "[FWL] disarm touchdown ret=%d",
                  (int)ok);
}

void AP_Fly_Wheel_Leg::write_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED && CONFIG_HAL_BOARD != HAL_BOARD_SITL
    const bool     range_blocked   = flight_wheel_range_blocked();
    const uint32_t now_ms          = AP_HAL::millis();
    const bool     integrator_hold = flight_integrator_hold(now_ms) || unlock_integrator_hold(now_ms);
    AP::logger().Write("FWLS",
                       "TimeUS,XEn,PvT,PT,P,PE,PI,PD,VT,V,VE,VI,VA,VD,PCd,PtT,Pit,RtT,RtO,Rate",
                       "Qfffffffffffffffffff",
                       now_us,                              // FWLS.TimeUS：系统启动后的时间，单位 us
                       _xpos_loop_active ? 1.0f : 0.0f,      // FWLS.XEn：位置/速度闭环有效标志
                       _xpos_pilot_vel_target_m_s,           // FWLS.PvT：遥控杆前向目标速度，单位 m/s
                       _xpos_target_pos_m,                   // FWLS.PT：前向目标位置，单位 m
                       _xpos_pos_m,                          // FWLS.P：前向实际位置，单位 m
                       _xpos_pos_error_m,                    // FWLS.PE：前向位置误差，单位 m
                       _forward_pos_error_i_m_s,             // FWLS.PI：位置环 I 项速度修正，单位 m/s
                       _xpos_pos_d_term_m_s,                 // FWLS.PD：位置环 D 项速度修正，单位 m/s
                       _xpos_vel_target_m_s,                 // FWLS.VT：最终前向目标速度，单位 m/s
                       _xpos_forward_vel_m_s,                // FWLS.V：前向实际速度，单位 m/s
                       _xpos_vel_error_m_s,                  // FWLS.VE：前向速度误差，单位 m/s
                       degrees(_xpos_vel_i_term_rad),        // FWLS.VI：速度环 I 项俯仰输出，单位 deg
                       _xpos_forward_accel_mss,              // FWLS.VA：前向实际加速度，单位 m/s/s
                       degrees(_xpos_vel_d_term_rad),        // FWLS.VD：速度环 D 项俯仰输出，单位 deg
                       degrees(_xpos_pitch_cmd_rad),         // FWLS.PCd：速度环原始俯仰命令，单位 deg
                       degrees(pitch_target),                // FWLS.PtT：最终目标俯仰角，单位 deg
                       degrees(pitch),                       // FWLS.Pit：实际俯仰角，单位 deg
                       pitch_rate_target,                    // FWLS.RtT：目标俯仰角速度，单位 deg/s
                       _pitch_rate_p_term,                   // FWLS.RtO：俯仰角速度 PID 输出
                       degrees(pitch_rate));                 // FWLS.Rate：实际俯仰角速度，单位 deg/s
    AP::logger().Write("FWLW",
                       "TimeUS,CmdL,CmdR,Mode,Rf,RfF,RfOK,AccZ,AzG,Air,RBlk,IHold",
                       "Qfffffffffff",
                       now_us,                               // FWLW.TimeUS：系统启动后的时间，单位 us
                       _left_wheel_speed_cmd,                // FWLW.CmdL：左轮速度命令，单位 rad/s
                       _right_wheel_speed_cmd,               // FWLW.CmdR：右轮速度命令，单位 rad/s
                       (float)_wheel_control_mode,           // FWLW.Mode：轮腿控制模式
                       (float)_down_rf_cm,                   // FWLW.Rf：原始下视测距值，单位 cm
                       _down_rf_cm_filt,                     // FWLW.RfF：滤波后的下视测距值，单位 cm
                       _down_rf_healthy ? 1.0f : 0.0f,       // FWLW.RfOK：下视测距有效标志
                       _accel_z_mss,                         // FWLW.AccZ：IMU 机体 Z 轴加速度，单位 m/s/s
                       _accel_z_ef_g,                        // FWLW.AzG：Z 轴加速度相对重力加速度的比值
                       _wheel_airborne_inhibit ? 1.0f : 0.0f,// FWLW.Air：轮子离地抑制锁存标志
                       range_blocked ? 1.0f : 0.0f,          // FWLW.RBlk：Flight 模式测距保护标志
                       integrator_hold ? 1.0f : 0.0f);       // FWLW.IHold：轮腿积分项冻结标志
    AP::logger().Write("FWLR",
                       "TimeUS,R1,R2,R3,R4,RS,L1,L2,L3,L4,LS,Scl",
                       "Qfffffffffff",
                       now_us,                               // FWLR.TimeUS：系统启动后的时间，单位 us
                       _rotor_thrust_raw[0],                 // FWLR.R1：1 号旋翼限制前归一化推力
                       _rotor_thrust_raw[1],                 // FWLR.R2：2 号旋翼限制前归一化推力
                       _rotor_thrust_raw[2],                 // FWLR.R3：3 号旋翼限制前归一化推力
                       _rotor_thrust_raw[3],                 // FWLR.R4：4 号旋翼限制前归一化推力
                       _rotor_thrust_sum_raw,                // FWLR.RS：限制前的总归一化推力
                       _rotor_thrust_limited[0],             // FWLR.L1：1 号旋翼限制后归一化推力
                       _rotor_thrust_limited[1],             // FWLR.L2：2 号旋翼限制后归一化推力
                       _rotor_thrust_limited[2],             // FWLR.L3：3 号旋翼限制后归一化推力
                       _rotor_thrust_limited[3],             // FWLR.L4：4 号旋翼限制后归一化推力
                       _rotor_thrust_sum_limited,            // FWLR.LS：限制后的总归一化推力
                       _rotor_thrust_scale);                 // FWLR.Scl：总推力缩放系数
#else
    (void)now_us;
#endif
}

void AP_Fly_Wheel_Leg::write_log_if_needed(uint64_t now_us)
{
    if (now_us - _last_log_us >= FWL_LOG_PERIOD_US) {
        _last_log_us = now_us;
        write_log(now_us);
    }
}
