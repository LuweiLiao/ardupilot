// 飞轮腿平衡机器人主控制器实现文件
// 负责管理极简零速自平衡、腿部中位 PWM、达妙 CAN 轮速输出和日志。

#include "AP_Fly_Wheel_Leg.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <RC_Channel/RC_Channel.h>

namespace {

constexpr uint32_t FWL_LOG_PERIOD_US        = 20000U; // FWLD 日志 50Hz，便于 MP 绘图
constexpr uint32_t FWL_SPEED_LOOP_PERIOD_US = 10000U; // 速度慢环 100Hz，角速度快环跟随主循环
constexpr uint32_t FWL_ANGLE_LOOP_PERIOD_US = 2500U;  // 角度慢环 400Hz，角速度快环跟随主循环

constexpr uint16_t FWL_PWM_MIN     = 1000;
constexpr uint16_t FWL_PWM_MIDDLE  = 1500;
constexpr uint16_t FWL_PWM_MAX     = 2000;
constexpr uint16_t FWL_RC_DEADZONE = 50;

} // namespace

/**
 * @brief 飞轮腿机器人参数表定义
 *
 * 参数通过AP_PARAM系统自动保存到EEPROM中
 */
const AP_Param::GroupInfo AP_Fly_Wheel_Leg::var_info[] = {
    // 索引 1/2/3 原为 ENABLE/TEST/TEST_SPD；极简模式下不再复用。

    // 控制参数组 (10-20)
    // @Group: CTL_
    // @Description: 双环PID平衡控制参数
    AP_SUBGROUPINFO(_ctrl_params, "CTL_", 10, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_CTRL_Params),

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
    , wheel_speed_target(0.0f)
    , pitch_target(0.0f)
    , pitch_rate_target(0.0f)
    , pitch(0.0f)
    , pitch_rate(0.0f)
    , wheel_speed(0.0f)
    , initialised(false)
    , _last_log_us(0)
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

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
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

    // 极简模式只检查 RC failsafe，腿部 PWM 始终保持中位。
    read_radio_input();
    write_leg_pwm_outputs();

    const uint64_t now_us = AP_HAL::micros64();
    const float    dt_s   = update_dt(now_us);

    get_attitude_and_wheel_feedback();

    const bool wheel_output_enabled = _wheel_control_enabled;

    wheel_speed_target = (_channel_params.speed_target_channel.get() > 0) ? get_radio_speed_target() : 0.0f;
    if (wheel_output_enabled) {
        update_balance_controller(pitch, pitch_rate, wheel_speed, dt_s);
    } else {
        reset_controllers();
    }

    send_wheel_outputs(wheel_output_enabled);
    write_log_if_needed(now_us);
}

/**
 * @brief 读取和处理遥控器输入
 */
void AP_Fly_Wheel_Leg::read_radio_input()
{
    if (rc().in_rc_failsafe()) {
        _wheel_control_enabled = false;
        return;
    }

    const int8_t lock_channel = _channel_params.emergency_lock_channel.get();
    if (lock_channel > 0) {
        const uint16_t lock_pwm = hal.rcin->read(lock_channel - 1);
        if (lock_pwm <= 1300) {
            _wheel_control_enabled = false;
            return;
        }
    }

    _wheel_control_enabled = true;
}

void AP_Fly_Wheel_Leg::reset_controllers()
{
    wheel_speed_target      = 0.0f;
    _left_wheel_speed_body  = 0.0f;
    _right_wheel_speed_body = 0.0f;
    _left_wheel_speed_cmd   = 0.0f;
    _right_wheel_speed_cmd  = 0.0f;
    _speed_error_integral   = 0.0f;
    _speed_output           = 0.0f;
    _angle_output           = 0.0f;
    _speed_p_term           = 0.0f;
    _speed_i_term           = 0.0f;
    _pitch_angle_p_term     = 0.0f;
    _pitch_rate_p_term      = 0.0f;
    pitch_target            = 0.0f;
    pitch_rate_target       = 0.0f;
    _ctrl_params.pitch_rate_pid.reset_I();
    _ctrl_params.pitch_rate_pid.reset_filter();
    _ctrl_params.speed_pid.reset_I();
    _ctrl_params.speed_pid.reset_filter();
}

float AP_Fly_Wheel_Leg::turn()
{
    const float  yaw_cmd_deadband = 0.2f;
    const int8_t turn_channel     = _channel_params.turn_channel.get();
    if (turn_channel <= 0) {
        return 0.0f;
    }

    const uint16_t turn_pwm = hal.rcin->read(turn_channel - 1);
    if (turn_pwm == 0) {
        // 通道配置存在但当前没有有效 PWM，禁止生成差速转向命令。
        return 0.0f;
    }

    const float turn_input = constrain_float(((float)turn_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                             -1.0f,
                                             1.0f);
    float turn_speed = turn_input * _ctrl_params.turn_speed_limit.get();
    if (fabsf(turn_speed) <= yaw_cmd_deadband) {
        return 0.0f;
    }
    turn_speed -= copysignf(yaw_cmd_deadband, turn_speed);
    return turn_speed;
}

void AP_Fly_Wheel_Leg::update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
                                                 float wheel_speed_rad_s,
                                                 float dt_s)
{
    const float safe_dt = MAX(dt_s, 1.0e-3f);

    // 速度环：固定零目标轮速 -> 等效轮速输出。
    const uint64_t now_us      = AP_HAL::micros64();
    const uint64_t speed_dt_us = now_us - _state.last_speed_loop_us;
    if (speed_dt_us >= FWL_SPEED_LOOP_PERIOD_US) {
        const float speed_dt      = constrain_float(speed_dt_us * 1.0e-6f, 0.001f, 0.1f);
        _state.last_speed_loop_us = now_us;

        _speed_output = _ctrl_params.speed_pid.update_all(wheel_speed_target, wheel_speed_rad_s, speed_dt);
    }

    if (_channel_params.pitch_target_channel.get() > 0) {
        pitch_target = get_radio_pitch_target();
    } else {
        pitch_target = -_speed_output;
    }

    // 角度慢环：目标俯仰角 -> 目标俯仰角速度。
    const float pitch_error = degrees(pitch_target - pitch_rad);
    if (now_us - _state.last_angle_loop_us >= FWL_ANGLE_LOOP_PERIOD_US) {
        _state.last_angle_loop_us = now_us;
        _pitch_angle_p_term       = _ctrl_params.pitch_p * pitch_error;
        pitch_rate_target         = _pitch_angle_p_term;
    }

    // 角速度快环：目标俯仰角速度 -> 左右同向轮速修正。
    const float pitch_rate_deg_s = degrees(pitch_rate_rad_s);

    _pitch_rate_p_term = _ctrl_params.pitch_rate_pid.update_all(pitch_rate_target, pitch_rate_deg_s, safe_dt);
    _angle_output      = _pitch_rate_p_term;

    const float yaw_speed = turn();

    _left_wheel_speed_cmd  = _angle_output + yaw_speed;
    _right_wheel_speed_cmd = _angle_output - yaw_speed;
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
    pitch                    = _ahrs->pitch;
    pitch_rate               = gyro_rad.y;
    wheel_speed              = get_body_wheel_speed();
}

float AP_Fly_Wheel_Leg::get_body_wheel_speed()
{
    float   wheel_speed_sum = 0.0f;
    uint8_t wheel_count     = 0;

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

    return (wheel_count > 0) ? (wheel_speed_sum / (float)wheel_count) : 0.0f;
}

float AP_Fly_Wheel_Leg::get_radio_pitch_target() const
{
    const int8_t pitch_channel = _channel_params.pitch_target_channel.get();
    if (pitch_channel <= 0) {
        return 0.0f;
    }

    uint16_t pitch_pwm = hal.rcin->read(pitch_channel - 1);
    if (pitch_pwm == 0) {
        return 0.0f;
    }

    const float pitch_input = constrain_float(((float)pitch_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                              -1.0f,
                                              1.0f);
    return pitch_input * radians(_ctrl_params.pitch_limit_deg.get());
}

float AP_Fly_Wheel_Leg::get_radio_speed_target() const
{
    const int8_t speed_channel = _channel_params.speed_target_channel.get();
    if (speed_channel <= 0) {
        return 0.0f;
    }

    uint16_t speed_pwm = hal.rcin->read(speed_channel - 1);
    if (speed_pwm == 0) {
        return 0.0f;
    }

    if (speed_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE && speed_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE) {
        speed_pwm = FWL_PWM_MIDDLE;
    }

    const float speed_input = constrain_float(((float)speed_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                              -1.0f,
                                              1.0f);
    return speed_input * _ctrl_params.speed_limit.get();
}

float AP_Fly_Wheel_Leg::get_radio_height_target() const
{
    const int8_t height_channel = _channel_params.height_channel.get();
    if (height_channel <= 0) {
        return FWL_PWM_MIDDLE;
    }

    const uint16_t height_pwm = hal.rcin->read(height_channel - 1);
    if (height_pwm == 0) {
        return FWL_PWM_MIDDLE;
    }

    return constrain_float((float)height_pwm, 1400.0f, 1800.0f);
}

void AP_Fly_Wheel_Leg::write_leg_pwm_outputs()
{
    // 直接 PWM 主动杆控制：高度通道给基准 PWM，左右方向/中心偏移用于机械校准。
    const uint16_t pwm_min          = get_leg_pwm_min();
    const uint16_t pwm_max          = get_leg_pwm_max();
    const float    right_center_pwm = FWL_PWM_MIDDLE + _sys_params.SERVO_R_OFS.get();
    const float    left_center_pwm  = FWL_PWM_MIDDLE + _sys_params.SERVO_L_OFS.get();

    const float base_pwm_cmd   = get_radio_height_target();
    const float base_signed_pwm = base_pwm_cmd - FWL_PWM_MIDDLE;
    const float right_delta     = (float)_sys_params.SERVO_R_DIR.get() * base_signed_pwm;
    const float left_delta      = (float)_sys_params.SERVO_L_DIR.get() * base_signed_pwm;
    const auto  clamp_leg_pwm   = [pwm_min, pwm_max](float pwm) {
        return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
    };

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_leg_pwm(right_center_pwm + right_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_leg_pwm(left_center_pwm + left_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_leg_pwm(left_center_pwm - left_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_leg_pwm(right_center_pwm - right_delta));
}

void AP_Fly_Wheel_Leg::send_wheel_outputs(bool wheel_output_enabled)
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can == nullptr) {
        return;
    }

    if (!wheel_output_enabled) {
        _damiao_can->stop();
        return;
    }

    const int8_t tire_l_dir            = _sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir            = _sys_params.TIRE_R_DIR.get();
    const float  left_motor_speed_cmd  = _left_wheel_speed_cmd * (float)tire_l_dir;
    const float  right_motor_speed_cmd = _right_wheel_speed_cmd * (float)tire_r_dir;
    _damiao_can->send_speed(left_motor_speed_cmd, right_motor_speed_cmd);
#else
    (void)wheel_output_enabled;
#endif
}

// @LoggerMessage: FWLD
// @Description: FlyWheelLeg speed and pitch loop debug data for balance tuning
// @Field: TimeUS: Time since system startup
// @Field: SpdT: Speed loop target in rad/s
// @Field: Spd: Speed loop feedback in rad/s
// @Field: SpdP: Speed loop P term
// @Field: SpdI: Speed loop I term
// @Field: SpdO: Speed loop output in rad/s
// @Field: PitT: Pitch loop target in radians
// @Field: Pit: Pitch loop feedback in radians
// @Field: RateT: Pitch rate target in deg/s
// @Field: RateO: Pitch rate PID output
// @Field: CmdL: Left wheel command in rad/s
// @Field: CmdR: Right wheel command in rad/s
void AP_Fly_Wheel_Leg::write_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().Write("FWLD",
                       "TimeUS,SpdT,Spd,SpdP,SpdI,SpdD,SpdO,PitT,Pit,RateT,RateO,Rate,CmdL,CmdR",
                       "Qfffffffffffff",
                       now_us,
                       wheel_speed_target,
                       wheel_speed,
                       _ctrl_params.speed_pid.get_p(),
                       _ctrl_params.speed_pid.get_i(),
                       _ctrl_params.speed_pid.get_d(),
                       _speed_output,
                       pitch_target,
                       pitch,
                       pitch_rate_target,
                       _pitch_rate_p_term,
                       degrees(pitch_rate),
                       _left_wheel_speed_body,
                       _right_wheel_speed_body);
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

uint16_t AP_Fly_Wheel_Leg::get_leg_pwm_min() const
{
    const float pwm_min = _channel_params.pwm_min.get();
    return (pwm_min > 0.0f) ? (uint16_t)pwm_min : FWL_PWM_MIN;
}

uint16_t AP_Fly_Wheel_Leg::get_leg_pwm_max() const
{
    const float pwm_max = _channel_params.pwm_max.get();
    return (pwm_max > 0.0f) ? (uint16_t)pwm_max : FWL_PWM_MAX;
}
