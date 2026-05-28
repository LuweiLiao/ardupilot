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

namespace {

constexpr uint32_t FWL_LOG_PERIOD_US        = 20000U; // FWLD 日志 50Hz，便于 MP 绘图
constexpr uint32_t FWL_SPEED_LOOP_PERIOD_US = 10000U; // 速度慢环 100Hz，角速度快环跟随主循环
constexpr uint32_t FWL_ANGLE_LOOP_PERIOD_US = 2500U;  // 角度慢环 400Hz，角速度快环跟随主循环

constexpr uint16_t FWL_PWM_MIN               = 1000;
constexpr uint16_t FWL_PWM_MIDDLE            = 1500;
constexpr uint16_t FWL_PWM_MAX               = 2000;
constexpr uint16_t FWL_RC_DEADZONE           = 20;
constexpr float    FWL_AIRBORNE_Z_G_MAX      = 0.30f;
constexpr float    FWL_TOUCHDOWN_Z_G_TRIGGER = 1.10f;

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
    , _wheel_control_mode(WheelControlMode_Ground)
    , wheel_speed_target(0.0f)
    , pitch_target(0.0f)
    , pitch_rate_target(0.0f)
    , roll_target(0.0f)
    , pitch(0.0f)
    , roll(0.0f)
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
    , _leg_balance_pwm(0.0f)
    , _leg_pid_saturated_last(false)
    , _roll_balance_pwm(0.0f)
    , _roll_pid_saturated_last(false)
    , _wheel_airborne_inhibit(false)
    , _rotor_ground_output_max(0.0f)
    , _last_touchdown_ms(0)
    , _last_unlock_ms(0)
    , _accel_z_mss(0.0f)
    , _accel_z_ef_g(1.0f)
    , _down_rf_cm(0)
    , _down_rf_healthy(false)
    , _down_rf_cm_filt(0.0f)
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
        FUNCTOR_BIND_MEMBER(&AP_Fly_Wheel_Leg::limit_rotor_ground_thrust, void, float *, uint8_t));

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

    wheel_speed_target = (ground_mode && _channel_params.speed_target_channel.get() > 0) ? get_radio_speed_target() : 0.0f;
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
    // 旋翼输出调度：Stop→SHUT_DOWN；Ground→辅助油门限幅；Flight→不干预
    if (_wheel_control_mode == WheelControlMode_Stop) {
        inhibit_rotor_outputs();
    } else if (_wheel_control_mode == WheelControlMode_Ground && wheel_base_enabled
               && _ctrl_params.assist_hover_limit.get() > 0.0f) {
        apply_rotor_ground_throttle_max(_ctrl_params.assist_hover_limit.get());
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
            if (mode_pwm == 0 || mode_pwm <= 1300) {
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
    _ctrl_params.pitch_rate_pid.reset_I();
    _ctrl_params.pitch_rate_pid.reset_filter();
    _ctrl_params.speed_pid.reset_I();
    _ctrl_params.speed_pid.reset_filter();
    _ctrl_params.leg_pid.reset_I();
    _ctrl_params.leg_pid.reset_filter();
    _ctrl_params.roll_pid.reset_I();
    _ctrl_params.roll_pid.reset_filter();
}

float AP_Fly_Wheel_Leg::turn()
{
    if (_wheel_control_mode != WheelControlMode_Ground) {
        return 0.0f;
    }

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
    float       turn_speed = turn_input * _ctrl_params.turn_speed_limit.get();
    if (fabsf(turn_speed) <= yaw_cmd_deadband) {
        return 0.0f;
    }
    turn_speed -= copysignf(yaw_cmd_deadband, turn_speed);
    return turn_speed;
}

void AP_Fly_Wheel_Leg::update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
                                                 float wheel_speed_rad_s,
                                                 float dt_s,
                                                 bool  hold_integrator)
{
    const float safe_dt = MAX(dt_s, 1.0e-3f);

    if (hold_integrator) {
        _ctrl_params.speed_pid.reset_I();
        _ctrl_params.pitch_rate_pid.reset_I();
        _ctrl_params.leg_pid.reset_I();
        _ctrl_params.roll_pid.reset_I();
    }

    // 速度环：固定零目标轮速 -> 等效轮速输出。
    const uint64_t now_us      = AP_HAL::micros64();
    const uint64_t speed_dt_us = now_us - _state.last_speed_loop_us;
    if (speed_dt_us >= FWL_SPEED_LOOP_PERIOD_US) {
        const float speed_dt      = constrain_float(speed_dt_us * 1.0e-6f, 0.001f, 0.1f);
        _state.last_speed_loop_us = now_us;

        _speed_output = _ctrl_params.speed_pid.update_all(wheel_speed_target, wheel_speed_rad_s, speed_dt, hold_integrator);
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

    _pitch_rate_p_term = _ctrl_params.pitch_rate_pid.update_all(pitch_rate_target, pitch_rate_deg_s, safe_dt, hold_integrator);
    _angle_output      = _pitch_rate_p_term;

    float wheel_balance_output = _angle_output;
    if (get_radio_balance_mix_enabled()) {
        const float  leg_mix_gain        = constrain_float(_ctrl_params.balance_mix_ratio.get(), 0.0f, 1.0f);
        const float  leg_pwm_max         = MAX(0.0f, _ctrl_params.leg_balance_pwm_max.get());
        const int8_t leg_dir             = (_ctrl_params.leg_balance_dir.get() < 0) ? -1 : 1;
        const bool   leg_hold_integrator = hold_integrator || _leg_pid_saturated_last;
        const float  leg_pid_out         = _ctrl_params.leg_pid.update_all(pitch_target, pitch_rad, safe_dt, leg_hold_integrator);
        const float  leg_pwm_unclamped   = leg_mix_gain * (float)leg_dir * leg_pid_out;
        _leg_balance_pwm                 = constrain_float(leg_pwm_unclamped, -leg_pwm_max, leg_pwm_max);
        _leg_pid_saturated_last          = fabsf(leg_pwm_unclamped) >= leg_pwm_max;
    } else {
        _leg_balance_pwm        = 0.0f;
        _leg_pid_saturated_last = false;
        _ctrl_params.leg_pid.reset_I();
        _ctrl_params.leg_pid.reset_filter();
    }

    if (_wheel_control_mode == WheelControlMode_Ground) {
        roll_target                     = get_radio_roll_target();
        const float  roll_pwm_max       = MAX(0.0f, _ctrl_params.roll_balance_pwm_max.get());
        const int8_t roll_dir           = (_ctrl_params.roll_balance_dir.get() < 0) ? -1 : 1;
        const float  roll_pid_out       = _ctrl_params.roll_pid.update_all(roll_target, roll, safe_dt);
        const float  roll_pwm_unclamped = (float)roll_dir * roll_pid_out;
        _roll_balance_pwm               = constrain_float(roll_pwm_unclamped, -roll_pwm_max, roll_pwm_max);
        _roll_pid_saturated_last        = fabsf(roll_pwm_unclamped) >= roll_pwm_max;
    } else {
        roll_target              = 0.0f;
        _roll_balance_pwm        = 0.0f;
        _roll_pid_saturated_last = false;
        _ctrl_params.roll_pid.reset_I();
        _ctrl_params.roll_pid.reset_filter();
    }

    const float yaw_speed = turn();

    _left_wheel_speed_cmd  = wheel_balance_output + yaw_speed;
    _right_wheel_speed_cmd = wheel_balance_output - yaw_speed;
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
    pitch_rate               = gyro_rad.y;
    wheel_speed              = get_body_wheel_speed();
}

void AP_Fly_Wheel_Leg::update_rangefinder_feedback(float dt_s)
{
    _down_rf_cm      = 0;
    _down_rf_healthy = false;

    if (_rangefinder != nullptr) {
        const AP_RangeFinder_Backend* sensor = _rangefinder->get_backend(0);
        if (sensor != nullptr) {
            const RangeFinder::Status rf_status = sensor->status();
            _down_rf_healthy                    = rf_status == RangeFinder::Status::Good;
            if (rf_status == RangeFinder::Status::Good || rf_status == RangeFinder::Status::OutOfRangeLow || rf_status == RangeFinder::Status::OutOfRangeHigh) {
                _down_rf_cm = sensor->distance_cm();
            }
        }
    }

    const float rf_lpf_hz = MAX(0.0f, _ctrl_params.rf_lpf_hz.get());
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
}

bool AP_Fly_Wheel_Leg::flight_wheel_range_blocked() const
{
    if (_wheel_control_mode != WheelControlMode_Flight) {
        return false;
    }
    if (!_down_rf_healthy) {
        return true;
    }

    const float flight_rf_limit_cm = MAX(0.0f, _ctrl_params.flight_wheel_rf_cm.get());
    return _down_rf_cm_filt > flight_rf_limit_cm;
}

bool AP_Fly_Wheel_Leg::flight_integrator_hold(uint32_t now_ms) const
{
    if (_wheel_control_mode != WheelControlMode_Flight) {
        return false;
    }

    const uint32_t touchdown_i_hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.touchdown_integrator_hold_ms.get());
    const bool     in_touchdown_grace  = _last_touchdown_ms != 0U && (now_ms - _last_touchdown_ms) < touchdown_i_hold_ms;
    return _wheel_airborne_inhibit || in_touchdown_grace;
}

bool AP_Fly_Wheel_Leg::unlock_integrator_hold(uint32_t now_ms) const
{
    if (_wheel_control_mode == WheelControlMode_Stop) {
        return false;
    }

    const uint32_t unlock_i_hold_ms = (uint32_t)MAX(0, (int)_ctrl_params.unlock_integrator_hold_ms.get());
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

    if (_ctrl_params.airborne_detect_enable.get() <= 0) {
        reset_wheel_air_state();
        return;
    }

    const float flight_rf_limit_cm    = MAX(0.0f, _ctrl_params.flight_wheel_rf_cm.get());
    const bool  rf_says_low           = _down_rf_healthy && _down_rf_cm_filt < flight_rf_limit_cm;
    const bool  az_up_hard_impact     = _accel_z_mss < -MAX(0.0f, _ctrl_params.touchdown_az_up_ms2.get());
    const float airborne_rf_cm        = MAX(0.0f, _ctrl_params.airborne_latch_rf_cm.get());
    const bool  rf_says_airborne      = _down_rf_healthy && _down_rf_cm_filt > airborne_rf_cm;
    const float airborne_z_g_max      = MAX(0.0f, _ctrl_params.airborne_z_g_max.get());
    const float touchdown_z_g_trigger = MAX(0.0f, _ctrl_params.touchdown_z_g_trigger.get());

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

float AP_Fly_Wheel_Leg::get_radio_roll_target() const
{
    const int8_t roll_channel = _channel_params.roll_target_channel.get();
    if (roll_channel <= 0) {
        return 0.0f;
    }

    uint16_t roll_pwm = hal.rcin->read(roll_channel - 1);
    if (roll_pwm == 0) {
        return 0.0f;
    }

    if (roll_pwm > FWL_PWM_MIDDLE - FWL_RC_DEADZONE && roll_pwm < FWL_PWM_MIDDLE + FWL_RC_DEADZONE) {
        roll_pwm = FWL_PWM_MIDDLE;
    }

    const float roll_input = constrain_float(((float)roll_pwm - (float)FWL_PWM_MIDDLE) / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIDDLE),
                                             -1.0f,
                                             1.0f);
    return roll_input * _ctrl_params.roll_limit_deg.get();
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
    const uint16_t pwm_min          = get_leg_pwm_min();
    const uint16_t pwm_max          = get_leg_pwm_max();
    const float    right_center_pwm = FWL_PWM_MIDDLE + _sys_params.SERVO_R_OFS.get();
    const float    left_center_pwm  = FWL_PWM_MIDDLE + _sys_params.SERVO_L_OFS.get();
    const auto     clamp_leg_pwm    = [pwm_min, pwm_max](float pwm) {
        return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
    };

    if (_wheel_control_mode == WheelControlMode_Flight) {
        _leg_balance_pwm        = 0.0f;
        _leg_pid_saturated_last = false;
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_leg_pwm(right_center_pwm));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_leg_pwm(left_center_pwm));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_leg_pwm(left_center_pwm));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_leg_pwm(right_center_pwm));
        return;
    }

    const float base_pwm_cmd       = get_radio_height_target();
    const float base_signed_pwm    = base_pwm_cmd - FWL_PWM_MIDDLE;
    const float rear_signed_pwm    = base_signed_pwm + _leg_balance_pwm;
    const float front_signed_pwm   = base_signed_pwm - _leg_balance_pwm;
    const float right_rear_signed  = rear_signed_pwm + _roll_balance_pwm;
    const float left_rear_signed   = rear_signed_pwm - _roll_balance_pwm;
    const float right_front_signed = front_signed_pwm + _roll_balance_pwm;
    const float left_front_signed  = front_signed_pwm - _roll_balance_pwm;
    const float right_rear_delta   = (float)_sys_params.SERVO_R_DIR.get() * right_rear_signed;
    const float left_rear_delta    = (float)_sys_params.SERVO_L_DIR.get() * left_rear_signed;
    const float right_front_delta  = (float)_sys_params.SERVO_R_DIR.get() * right_front_signed;
    const float left_front_delta   = (float)_sys_params.SERVO_L_DIR.get() * left_front_signed;

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_leg_pwm(right_center_pwm + right_rear_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_leg_pwm(left_center_pwm + left_rear_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_leg_pwm(left_center_pwm - left_front_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_leg_pwm(right_center_pwm - right_front_delta));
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

void AP_Fly_Wheel_Leg::apply_rotor_ground_throttle_max(float hover_limit)
{
    if (_motors == nullptr) {
        return;
    }

    const float stick_limit = constrain_float(hover_limit, 0.0f, 1.0f);
    const float thr_max     = constrain_float(_motors->get_throttle_hover() * stick_limit, 0.0f, 1.0f);
    const float thr_out     = MIN(_motors->get_throttle(), thr_max);

    const float output_limit = constrain_float(_ctrl_params.assist_output_limit.get(), 0.0f, 1.0f);
    _rotor_ground_output_max = constrain_float(_motors->get_throttle_hover() * output_limit, 0.0f, 1.0f);
    _motors->set_throttle(thr_out);
    if (thr_out > 0.0f) {
        _motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }
}

void AP_Fly_Wheel_Leg::limit_rotor_ground_thrust(float *thrust, uint8_t num_motors)
{
    if (_wheel_control_mode != WheelControlMode_Ground
        || _ctrl_params.assist_hover_limit.get() <= 0.0f
        || _ctrl_params.assist_output_limit.get() <= 0.0f
        || _rotor_ground_output_max <= 0.0f) {
        return;
    }

    const float thrust_max = constrain_float(_rotor_ground_output_max, 0.0f, 1.0f);
    for (uint8_t i = 0; i < num_motors; i++) {
        thrust[i] = constrain_float(thrust[i], 0.0f, thrust_max);
    }
}

void AP_Fly_Wheel_Leg::inhibit_rotor_outputs()
{
    if (_motors == nullptr) {
        return;
    }

    _rotor_ground_output_max = 0.0f;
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
// @Field: RolT: Roll target in radians
// @Field: Rol: Roll feedback in radians
// @Field: RolP: Roll leg PWM correction in us
// @Field: RateT: Pitch rate target in deg/s
// @Field: RateO: Pitch rate PID output
// @Field: CmdL: Left wheel command in rad/s
// @Field: CmdR: Right wheel command in rad/s
// @Field: Mode: Wheel control mode, 0=stop, 1=ground, 2=flight
// @Field: Rf: Raw downward rangefinder reading in cm
// @Field: RfF: Filtered downward rangefinder reading in cm
// @Field: RfOK: Rangefinder healthy flag
// @Field: AccZ: IMU body-frame Z acceleration in m/s/s
// @Field: AzG: Absolute IMU Z acceleration normalized by gravity
// @Field: Air: Airborne wheel inhibit latch
// @Field: RBlk: Flight range gate blocked flag
// @Field: IHold: Flight integrator hold flag
void AP_Fly_Wheel_Leg::write_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    const bool     range_blocked   = flight_wheel_range_blocked();
    const uint32_t now_ms          = AP_HAL::millis();
    const bool     integrator_hold = flight_integrator_hold(now_ms) || unlock_integrator_hold(now_ms);
    AP::logger().Write("FWLD",
                       "TimeUS,SpdT,Spd,SpdP,SpdI,SpdD,SpdO,PitT,Pit,RolT,Rol,RolP,RateT,RateO,Rate,CmdL,CmdR,Mode,Rf,RfF,RfOK,AccZ,AzG,Air,RBlk,IHold",
                       "Qfffffffffffffffffffffffff",
                       now_us,
                       wheel_speed_target,
                       wheel_speed,
                       _ctrl_params.speed_pid.get_p(),
                       _ctrl_params.speed_pid.get_i(),
                       _ctrl_params.speed_pid.get_d(),
                       _speed_output,
                       pitch_target,
                       pitch,
                       roll_target,
                       roll,
                       _roll_balance_pwm,
                       pitch_rate_target,
                       _pitch_rate_p_term,
                       degrees(pitch_rate),
                       _left_wheel_speed_cmd,
                       _right_wheel_speed_cmd,
                       (float)_wheel_control_mode,
                       (float)_down_rf_cm,
                       _down_rf_cm_filt,
                       _down_rf_healthy ? 1.0f : 0.0f,
                       _accel_z_mss,
                       _accel_z_ef_g,
                       _wheel_airborne_inhibit ? 1.0f : 0.0f,
                       range_blocked ? 1.0f : 0.0f,
                       integrator_hold ? 1.0f : 0.0f);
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
