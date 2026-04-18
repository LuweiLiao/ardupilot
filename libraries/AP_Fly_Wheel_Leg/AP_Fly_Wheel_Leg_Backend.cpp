#include "AP_Fly_Wheel_Leg_Backend.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <SITL/SITL.h>
#endif

extern const AP_HAL::HAL& hal;

namespace {

constexpr float FWL_SPEED_LOOP_PERIOD_S    = 0.01f;          // 速度外环 50Hz，低于姿态内环
constexpr uint32_t FWL_STREAM_LOG_PERIOD_US = 20000U;        // FWLD 日志 50Hz，便于 MP 绘图
constexpr float FWL_AIRBORNE_Z_G_MAX        = 0.30f;         // 绝对 Z 向比力小于该值，视为接近失重
constexpr float FWL_TOUCHDOWN_Z_G_TRIGGER   = 1.10f;         // 落地瞬间冲击峰值阈值
constexpr float FWL_TOUCHDOWN_Z_G_MIN       = 0.80f;         // 触地后绝对 Z 向比力下界
constexpr float FWL_TOUCHDOWN_Z_G_MAX       = 1.20f;         // 触地后绝对 Z 向比力上界
constexpr float FWL_TOUCHDOWN_HOLD_S        = 0.05f;         // 触地确认持续时间 50ms
constexpr float FWL_PITCH_I_SAT_RATIO       = 0.95f;         // 姿态环积分达到 IMAX 的该比例时视为接近饱和
constexpr float FWL_AIRBORNE_WHEEL_CMD_RATIO = 0.25f;        // 轮速命令达到最大值该比例后，视为“明显顶轮”

} // namespace


// ================= 构造函数 =================
// 仿照 AP_QuadRuped_Backend 的构造签名：frontend / state / ahrs / motors
AP_Fly_Wheel_Leg_Backend::AP_Fly_Wheel_Leg_Backend(
    AP_Fly_Wheel_Leg&                    frontend,
    AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& state,
    AP_AHRS_View&                         ahrs,
    AP_Motors&                            motors)
    : _frontend(frontend)
    , _state(state)
    , _ctrl_params(nullptr)
    , _channel_params(nullptr)
    , wheel_speed_target(0.0f)
    , pitch_target(0.0f)
    , turn_command(0.0f)
    , _ahrs(ahrs)
    , _motors(motors)
    , initialised(false)
    , _last_log_ms(0)
    , _last_stream_log_us(0)
    , _speed_loop_accum_s(0.0f)
    , _last_wheel_speed_target(0.0f)
    , _left_wheel_speed_body(0.0f)
    , _right_wheel_speed_body(0.0f)
    , _left_wheel_speed_cmd(0.0f)
    , _right_wheel_speed_cmd(0.0f)
    , _wheel_air_inhibit(false)
    , _touchdown_impact_seen(false)
    , _pitch_i_saturated(false)
    , _rotor_idle_request(false)
    , _touchdown_confirm_s(0.0f)
    , _accel_z_ef_g(1.0f)
    , _damiao_can(nullptr)
{
    // 参数会在 AP_Param::setup_object_var_info 中初始化
}

// ================== 参数设置 ==================
void AP_Fly_Wheel_Leg_Backend::set_params(AP_Fly_Wheel_Leg_CTRL_Params*          ctrl_params,
                                          const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params)
{
    _ctrl_params    = ctrl_params;
    _channel_params = channel_params;
    reset_controllers();
}

// ================== 目标设置 ==================
void AP_Fly_Wheel_Leg_Backend::set_targets(float wheel_speed_target_rad_s, float turn_command_in)
{
    // 目标量定义：
    // wheel_speed_target_rad_s:
    //   机体前进方向的目标轮速，单位 rad/s；正值表示机体前进。
    // turn_command_in:
    //   开环转向指令幅值，来自偏航通道映射，正负号决定左右差速方向。
    wheel_speed_target = wheel_speed_target_rad_s;
    turn_command       = turn_command_in;
}

// ================== 初始化 ==================
bool AP_Fly_Wheel_Leg_Backend::init()
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (damiao_enabled()) {
        _damiao_can = NEW_NOTHROW AP_Fly_Wheel_Leg_DamiaoCAN(_frontend._damiao_params);
        if (_damiao_can != nullptr) {
            _damiao_can->begin();
            hal.console->printf("[FWL] DamiaoCAN begin en=%d lid=%d rid=%d\n",
                                (int)_frontend._damiao_params.enable.get(),
                                (int)_frontend._damiao_params.left_id.get(),
                                (int)_frontend._damiao_params.right_id.get());
        } else {
            hal.console->printf("[FWL] Failed to allocate Damiao CAN driver\n");
        }
    }
#endif
    initialised  = true;
    _last_log_ms = AP_HAL::millis();
    _last_stream_log_us = AP_HAL::micros64();
    _state.last_time_ms = _last_log_ms;
    reset_controllers();
    return true;
}

void AP_Fly_Wheel_Leg_Backend::reset_controllers()
{
    _speed_loop_accum_s = 0.0f;
    _last_wheel_speed_target = wheel_speed_target;
    _left_wheel_speed_body = 0.0f;
    _right_wheel_speed_body = 0.0f;
    _left_wheel_speed_cmd = 0.0f;
    _right_wheel_speed_cmd = 0.0f;
    _pitch_i_saturated = false;
    pitch_target = 0.0f;
    if (_ctrl_params != nullptr) {
        _ctrl_params->speed_pid.reset_I();
        _ctrl_params->speed_pid.reset_filter();
        _ctrl_params->pitch_pid.reset_I();
        _ctrl_params->pitch_pid.reset_filter();
    }
}

void AP_Fly_Wheel_Leg_Backend::stop()
{
    reset_controllers();
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr) {
        _damiao_can->stop();
    }
#endif
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l, FWL_PWM_MIDDLE);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r, FWL_PWM_MIDDLE);
}

float AP_Fly_Wheel_Leg_Backend::get_pitch_limit_rad() const
{
    if (_ctrl_params == nullptr) {
        return radians(10.0f);
    }
    const float pitch_limit_deg = _ctrl_params->pitch_limit_deg.get();
    return radians((pitch_limit_deg > 0.0f) ? pitch_limit_deg : 10.0f);
}

// ================== 开环转向 ==================
float AP_Fly_Wheel_Leg_Backend::compute_turn_speed(float yaw_rate_rad_s) const
{
    // 当前阶段先不做偏航角速度闭环。
    // turn_command 已经是偏航通道直接映射出来的最终差速速度指令，
    // 这里只保留死区处理，避免中位附近轻微抖动造成转向。
    // yaw_rate_rad_s 保留在接口里，便于后续恢复闭环偏航控制时无需改动调用链。
    (void)yaw_rate_rad_s;
    const float yaw_cmd_deadband = radians(1.0f);
    float yaw_cmd = turn_command;
    if (fabsf(yaw_cmd) <= yaw_cmd_deadband) {
        return 0.0f;
    }
    yaw_cmd -= copysignf(yaw_cmd_deadband, yaw_cmd);
    return yaw_cmd;
}

void AP_Fly_Wheel_Leg_Backend::apply_integrator_reset_logic(float pitch_rad)
{
    if (_ctrl_params == nullptr) {
        _last_wheel_speed_target = wheel_speed_target;
        return;
    }

    const float pitch_limit_rad = get_pitch_limit_rad();
    const bool speed_target_reversed =
        (wheel_speed_target * _last_wheel_speed_target) < 0.0f;
    const bool pitch_near_limit =
        fabsf(pitch_rad) >= (0.8f * pitch_limit_rad);
    const bool pitch_target_saturated =
        fabsf(pitch_target) >= (0.98f * pitch_limit_rad);

    // 当前只在“目标速度反向切换”或“外环目标俯仰已顶到极限”时清速度环积分，
    // 防止前后切换和持续饱和时旧积分继续残留。
    if (speed_target_reversed || pitch_target_saturated) {
        _ctrl_params->speed_pid.reset_I();
    }

    // 机身已经接近允许俯仰极限时，清姿态环积分，避免快倒下时 I 项继续顶着输出。
    if (pitch_near_limit || speed_target_reversed) {
        _ctrl_params->pitch_pid.reset_I();
    }

    _last_wheel_speed_target = wheel_speed_target;
}

bool AP_Fly_Wheel_Leg_Backend::pitch_integrator_saturated() const
{
    if (_ctrl_params == nullptr) {
        return false;
    }
    const float imax = fabsf(_ctrl_params->pitch_pid.imax());
    if (imax <= 0.0f) {
        return false;
    }
    return fabsf(_ctrl_params->pitch_pid.get_i()) >= (FWL_PITCH_I_SAT_RATIO * imax);
}

void AP_Fly_Wheel_Leg_Backend::reset_wheel_air_state()
{
    _wheel_air_inhibit = false;
    _touchdown_impact_seen = false;
    _touchdown_confirm_s = 0.0f;
}

void AP_Fly_Wheel_Leg_Backend::update_wheel_air_state(float dt_s, bool balance_armed, bool wheel_auto_mode,
                                                      bool flight_mode_active,
                                                      float left_speed_cmd, float right_speed_cmd)
{
    const Vector3f& accel_ef = _ahrs.get_accel_ef();
    _accel_z_ef_g = fabsf(accel_ef.z) / GRAVITY_MSS;
    _pitch_i_saturated = pitch_integrator_saturated();

    if (!balance_armed || !wheel_auto_mode) {
        reset_wheel_air_state();
        _rotor_idle_request = false;
        return;
    }

    if (!flight_mode_active) {
        _rotor_idle_request = false;
    }

    if (_ctrl_params != nullptr && _ctrl_params->airborne_detect_enable.get() <= 0) {
        reset_wheel_air_state();
        return;
    }

    const float airborne_z_g_max = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->airborne_z_g_max.get()) : FWL_AIRBORNE_Z_G_MAX;
    const float touchdown_z_g_trigger = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->touchdown_z_g_trigger.get()) : FWL_TOUCHDOWN_Z_G_TRIGGER;
    const float touchdown_z_g_min = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->touchdown_z_g_min.get()) : FWL_TOUCHDOWN_Z_G_MIN;
    const float touchdown_z_g_max = (_ctrl_params != nullptr) ?
        MAX(touchdown_z_g_min, _ctrl_params->touchdown_z_g_max.get()) : FWL_TOUCHDOWN_Z_G_MAX;
    const float touchdown_hold_s = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->touchdown_stable_ms.get() * 1.0e-3f) : FWL_TOUCHDOWN_HOLD_S;

    if (!_wheel_air_inhibit) {
        // 离地判据：
        // 1. 地理系 Z 向比力接近 0，说明机体处于接近失重/离地状态
        // 2. 姿态环积分已经顶到边界，说明平衡器持续在“扶车”
        // 3. 同时轮速命令已经明显顶大，说明控制器确实在拼命让轮子补偿
        const bool near_weightless = _accel_z_ef_g <= airborne_z_g_max;
        const float wheel_cmd_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
        const float wheel_cmd_abs = MAX(fabsf(left_speed_cmd), fabsf(right_speed_cmd));
        const bool wheel_cmd_large = wheel_cmd_abs >= (FWL_AIRBORNE_WHEEL_CMD_RATIO * wheel_cmd_limit);
        if (near_weightless && _pitch_i_saturated && wheel_cmd_large) {
            _wheel_air_inhibit = true;
            _touchdown_impact_seen = false;
            _touchdown_confirm_s = 0.0f;
            _rotor_idle_request = false;
        }
        return;
    }

    // 已锁存离地后，先等待一次落地冲击峰值，再等待 Z 向加速度回稳到约 1g。
    if (!_touchdown_impact_seen) {
        if (_accel_z_ef_g >= touchdown_z_g_trigger) {
            _touchdown_impact_seen = true;
            _touchdown_confirm_s = 0.0f;
        }
        return;
    }

    if (_accel_z_ef_g >= touchdown_z_g_min && _accel_z_ef_g <= touchdown_z_g_max) {
        _touchdown_confirm_s = MIN(_touchdown_confirm_s + MAX(dt_s, 0.0f), touchdown_hold_s);
        if (_touchdown_confirm_s >= touchdown_hold_s) {
            reset_wheel_air_state();
            reset_controllers();
            if (flight_mode_active) {
                _rotor_idle_request = true;
            }
        }
    } else {
        _touchdown_confirm_s = 0.0f;
    }
}

// ================== 双环 PID 平衡控制 ==================
void AP_Fly_Wheel_Leg_Backend::dualPIDBalance(float pitch_rad, float pitch_rate_rad_s,
                                              float yaw_rate_rad_s, float wheel_speed_rad_s,
                                              float dt_s, float& left_speed_cmd, float& right_speed_cmd)
{
    // 姿态/速度量定义：
    // pitch_rad:
    //   机体俯仰角，来自 AHRS.pitch，单位 rad。正方向与 ArduPilot 机体系定义一致。
    // pitch_rate_rad_s:
    //   机体俯仰角速度，来自 gyro.y，单位 rad/s。
    // yaw_rate_rad_s:
    //   机体偏航角速度，来自 gyro.z，单位 rad/s。
    // wheel_speed_rad_s:
    //   左右轮速换算到“机体前进方向”后的平均角速度，单位 rad/s。
    // dt_s:
    //   控制周期，单位 s。
    // left_speed_cmd / right_speed_cmd:
    //   平衡器输出给左右轮的目标速度命令，单位 rad/s。
    // (void)pitch_rate_rad_s;
    const float speed_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
    const float pitch_limit_rad = get_pitch_limit_rad();
    const float safe_dt = MAX(dt_s, 1.0e-3f);

    if (_ctrl_params == nullptr) {
        left_speed_cmd = 0.0f;
        right_speed_cmd = 0.0f;
        return;
    }

    // 外环：目标轮速 -> 目标俯仰角
    // 速度环按较低频率更新，姿态环每周期更新，形成明确的串级快慢关系。
    _speed_loop_accum_s = MIN(_speed_loop_accum_s + safe_dt, 0.1f);
    if (_speed_loop_accum_s >= FWL_SPEED_LOOP_PERIOD_S) {
        // 这里显式取反号：正的前进速度目标需要对应机体前倾，而 AHRS 的正俯仰角定义为机头上仰。
        // 因此前进目标速度与目标俯仰角在当前坐标定义下天然反号。
        pitch_target = -_ctrl_params->speed_pid.update_all(wheel_speed_target,
                                                           wheel_speed_rad_s,
                                                           _speed_loop_accum_s);
        pitch_target = constrain_float(pitch_target, -pitch_limit_rad, pitch_limit_rad);
        _speed_loop_accum_s = 0.0f;
    }

    apply_integrator_reset_logic(pitch_rad);

    // 内环：目标俯仰角 -> 平衡速度修正
    const float balance_speed = constrain_float(_ctrl_params->pitch_pid.update_all(pitch_target, pitch_rad, safe_dt) - pitch_rate_rad_s * _ctrl_params->pitch_kd_rate,
                                                -speed_limit, speed_limit);

    const float turn_speed = constrain_float(compute_turn_speed(yaw_rate_rad_s), -speed_limit, speed_limit);
    left_speed_cmd = constrain_float(balance_speed + turn_speed, -speed_limit, speed_limit);
    right_speed_cmd = constrain_float(balance_speed - turn_speed, -speed_limit, speed_limit);
}

float AP_Fly_Wheel_Leg_Backend::get_wheel_velocity(uint8_t encoder_index) const
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr && _damiao_can->healthy(encoder_index)) {
        return _damiao_can->get_velocity(encoder_index);
    }
#endif

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    const auto *sitl = AP::sitl();
    if (sitl != nullptr && encoder_index < 2U) {
        const double wheel_rate = sitl->state.wheelEncoderRate[encoder_index];
        if (isfinite(wheel_rate)) {
            return wheel_rate;
        }
    }
#endif
    return 0.0f;
}

float AP_Fly_Wheel_Leg_Backend::get_body_wheel_speed()
{
    float wheel_speed_sum = 0.0f;
    uint8_t wheel_count = 0;

    const float left_wheel_speed = get_wheel_velocity(0);
    const float right_wheel_speed = get_wheel_velocity(1);
    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();

    // body wheel speed 定义为：
    // 原始编码器/达妙反馈轮速 * 左右轮方向参数(TIRE_L_DIR/TIRE_R_DIR)，
    // 使得“正轮速”统一表示机体前进。
    _left_wheel_speed_body = (float)tire_l_dir * left_wheel_speed;
    _right_wheel_speed_body = (float)tire_r_dir * right_wheel_speed;

    if (wheel_feedback_healthy(0)) {
        wheel_speed_sum += _left_wheel_speed_body;
        wheel_count++;
    }
    if (wheel_feedback_healthy(1)) {
        wheel_speed_sum += _right_wheel_speed_body;
        wheel_count++;
    }

    return (wheel_count > 0) ? (wheel_speed_sum / (float)wheel_count) : 0.0f;
}

// ================== 速度命令转PWM ==================
uint16_t AP_Fly_Wheel_Leg_Backend::speed_to_pwm(float speed_cmd, float speed_limit) const
{
    const uint16_t pwm_min   = get_pwm_min();
    const uint16_t pwm_max   = get_pwm_max();

    if (speed_limit <= 0.0f || pwm_max <= pwm_min) {
        return FWL_PWM_MIDDLE;
    }

    float normalized = constrain_float(speed_cmd / speed_limit, -1.0f, 1.0f);
    float pwm        = pwm_min + (normalized + 1.0f) * 0.5f * (pwm_max - pwm_min);
    return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
}

void AP_Fly_Wheel_Leg_Backend::update_leg_pose(uint16_t& rb_pwm, uint16_t& rf_pwm,
                                               uint16_t& lb_pwm, uint16_t& lf_pwm)
{
    // 直接 PWM 主动杆控制：
    // 1. 前端输入的是“基准 PWM 命令”和“左右差分 PWM 偏置”，不再经过五连杆逆解。
    // 2. 1500us 视为主动杆几何中位。
    // 3. 同侧前后主动杆在机械上镜像安装，因此仍保持后杆 +u、前杆 -u 的对称输出。
    const uint16_t pwm_min = get_pwm_min();
    const uint16_t pwm_max = get_pwm_max();
    const float right_center_pwm = FWL_PWM_MIDDLE + _frontend._sys_params.SERVO_R_OFS.get();
    const float left_center_pwm = FWL_PWM_MIDDLE + _frontend._sys_params.SERVO_L_OFS.get();

    const float base_pwm_cmd = constrain_float(_frontend._leg_base_pwm_cmd_us, 1400, 1800);
    // 将用户输入的绝对 PWM 转成相对 1500us 的对称量。
    const float base_signed_pwm = base_pwm_cmd - FWL_PWM_MIDDLE;
    const float right_signed_pwm = base_signed_pwm;
    const float left_signed_pwm = base_signed_pwm;


    rb_pwm = (uint16_t)constrain_float(right_center_pwm +
                                       _frontend._sys_params.SERVO_R_DIR.get() * right_signed_pwm,
                                       pwm_min, pwm_max);
    rf_pwm = (uint16_t)constrain_float(right_center_pwm -
                                       _frontend._sys_params.SERVO_R_DIR.get() * right_signed_pwm,
                                       pwm_min, pwm_max);
    lb_pwm = (uint16_t)constrain_float(left_center_pwm +
                                       _frontend._sys_params.SERVO_L_DIR.get() * left_signed_pwm,
                                       pwm_min, pwm_max);
    lf_pwm = (uint16_t)constrain_float(left_center_pwm -
                                       _frontend._sys_params.SERVO_L_DIR.get() * left_signed_pwm,
                                       pwm_min, pwm_max);

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, rb_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, lb_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, lf_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, rf_pwm);
}

// ================== 主控制函数 ==================
//
// 通道路由（与 model.sdf 中 ArduRotorFlyWheelLeg 插件配置对应）：
//   motor_start=0   → SERVO1-4  → 螺旋桨电机（由飞控姿态控制器自动输出）
//   active_rod_start=4 → SERVO5-8 → 腿关节位置
//                       joint0 -> k_flywheel_leg_rb
//                       joint1 -> k_flywheel_leg_lb
//                       joint2 -> k_flywheel_leg_lf
//                       joint3 -> k_flywheel_leg_rf
//   tire_start=8    → SERVO9-10 → 驱动轮控制输出 (k_flywheel_leg_tire_l / k_flywheel_leg_tire_r)
//

// @LoggerMessage: FWLD
// @Description: FlyWheelLeg wheel command and feedback debug data for balance tuning
// @Field: TimeUS: Time since system startup
// @Field: Pitch: Current body pitch angle in degrees
// @Field: PitchT: Pitch target from the outer speed loop in degrees
// @Field: CmdL: Left wheel command in rad/s, positive for body forward
// @Field: CmdR: Right wheel command in rad/s, positive for body forward
// @Field: FbL: Left wheel feedback in rad/s, positive for body forward
// @Field: FbR: Right wheel feedback in rad/s, positive for body forward
void AP_Fly_Wheel_Leg_Backend::write_streaming_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().WriteStreaming("FWLD",
                                "TimeUS,Pitch,PitchT,CmdL,CmdR,FbL,FbR,SpdT,AccZG,Air,PitI",
                                "Qfffffffffbf",
                                now_us,
                                degrees(pitch),
                                degrees(pitch_target),
                                _left_wheel_speed_cmd,
                                _right_wheel_speed_cmd,
                                _left_wheel_speed_body,
                                _right_wheel_speed_body,
                                wheel_speed_target,
                                _accel_z_ef_g,
                                _wheel_air_inhibit,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.get_i() : 0.0f
                            );
#else
    (void)now_us;
#endif
}

void AP_Fly_Wheel_Leg_Backend::update()
{
    if (!initialised) {
        return;
    }

    uint16_t rb_pwm = FWL_PWM_MIDDLE;
    uint16_t rf_pwm = FWL_PWM_MIDDLE;
    uint16_t lb_pwm = FWL_PWM_MIDDLE;
    uint16_t lf_pwm = FWL_PWM_MIDDLE;
    update_leg_pose(rb_pwm, rf_pwm, lb_pwm, lf_pwm);

    const uint32_t now_ms = AP_HAL::millis();
    const uint64_t now_us = AP_HAL::micros64();
    float dt_s = 0.01f;
    if (_state.last_time_ms != 0U) {
        dt_s = constrain_float((now_ms - _state.last_time_ms) * 1.0e-3f, 0.001f, 0.05f);
    }
    _state.last_time_ms = now_ms;

    // ====== 驱动轮：双环 PID 自平衡控制 ======
    // AHRS 机体系定义：
    // gyro.x / gyro.y / gyro.z 分别对应滚转、俯仰、偏航角速度，单位 rad/s。
    // 这里平衡器只使用 pitch / pitch_rate / yaw_rate。
    const Vector3f& gyro_rad = _ahrs.get_gyro();
    pitch      = _ahrs.pitch;
    pitch_rate = gyro_rad.y;
    yaw_rate   = gyro_rad.z;
    wheel_speed = get_body_wheel_speed();
    const bool wheel_speed_test_mode = _frontend._wheel_speed_test_mode.get() > 0;
    const bool wheel_drive_mode = (_frontend._wheel_control_mode == AP_Fly_Wheel_Leg::WheelControlMode_Auto);
    const bool wheel_balance_flight_mode = (_frontend._wheel_control_mode == AP_Fly_Wheel_Leg::WheelControlMode_Full);

    float wheel_speed_cmd_left = 0.0f;
    float wheel_speed_cmd_right = 0.0f;
    float balance_speed_cmd_log = 0.0f;
    float turn_speed_cmd_log = 0.0f;
    const float speed_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
    if (wheel_speed_test_mode) {
        wheel_speed_target = 0.0f;
        pitch_target = 0.0f;
        const float test_speed_cmd = constrain_float(_frontend._wheel_test_speed_cmd.get(), -30.0f, 30.0f);
        wheel_speed_cmd_left = test_speed_cmd;
        wheel_speed_cmd_right = test_speed_cmd;
        balance_speed_cmd_log = test_speed_cmd;
    } else {
        // 仿真调试阶段不做大俯仰角停控，保持控制器持续输出，便于观察闭环行为。
        dualPIDBalance(pitch, pitch_rate, yaw_rate, wheel_speed, dt_s,
                       wheel_speed_cmd_left, wheel_speed_cmd_right);
        balance_speed_cmd_log = 0.5f * (wheel_speed_cmd_left + wheel_speed_cmd_right);
        turn_speed_cmd_log = 0.5f * (wheel_speed_cmd_left - wheel_speed_cmd_right);
    }

    const bool flight_mode_active = (_frontend._master_mode == AP_Fly_Wheel_Leg::MasterMode_Flight);
    const bool balance_armed = _frontend._balance_armed;
    update_wheel_air_state(dt_s, balance_armed, wheel_balance_flight_mode, flight_mode_active,
                           wheel_speed_cmd_left, wheel_speed_cmd_right);
    const bool wheel_air_inhibit = wheel_balance_flight_mode && _wheel_air_inhibit;
    if (!balance_armed || wheel_air_inhibit) {
        reset_controllers();
        wheel_speed_target = 0.0f;
        pitch_target = 0.0f;
        wheel_speed_cmd_left = 0.0f;
        wheel_speed_cmd_right = 0.0f;
        balance_speed_cmd_log = 0.0f;
        turn_speed_cmd_log = 0.0f;
    }

    wheel_speed_cmd_left = constrain_float(wheel_speed_cmd_left, -speed_limit, speed_limit);
    wheel_speed_cmd_right = constrain_float(wheel_speed_cmd_right, -speed_limit, speed_limit);
    _left_wheel_speed_cmd = wheel_speed_cmd_left;
    _right_wheel_speed_cmd = wheel_speed_cmd_right;

    // 三段逻辑：
    // 1. LOCK  低档：轮部完全关断，同时禁飞
    // 2. AUTO  中档：正常轮腿模式，可前进/后退/转向，同时禁飞
    // 3. FULL  高档：零速自平衡，进入飞行后靠离地检测停轮，摇杆留给四旋翼
    const bool wheel_output_enabled = balance_armed &&
                                      (wheel_drive_mode || wheel_balance_flight_mode) &&
                                      !wheel_air_inhibit;

    // 左右轮方向参数用于统一“正轮速 = 机体前进”的符号约定。
    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();
    const float left_motor_speed_cmd = wheel_output_enabled ? (_left_wheel_speed_cmd * (float)tire_l_dir) : 0.0f;
    const float right_motor_speed_cmd = wheel_output_enabled ? (_right_wheel_speed_cmd * (float)tire_r_dir) : 0.0f;

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    bool damiao_tx_ok = false;
    if (_damiao_can != nullptr) {
        if (!wheel_output_enabled) {
            _damiao_can->stop();
        } else {
            damiao_tx_ok = _damiao_can->send_speed(left_motor_speed_cmd, right_motor_speed_cmd);
        }
    } else
#endif
    {
        const float left_cmd = left_motor_speed_cmd;
        const float right_cmd = right_motor_speed_cmd;
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l, speed_to_pwm(left_cmd, speed_limit));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r, speed_to_pwm(right_cmd, speed_limit));
    }

    // 只有高档允许四旋翼工作。
    // 低档和中档持续把旋翼期望状态压回 SHUT_DOWN，这样不会进入飞行输出。
    if (!wheel_balance_flight_mode) {
        _motors.set_throttle(0.0f);
        _motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    } else if (_rotor_idle_request && _motors.armed()) {
        _motors.set_throttle(0.0f);
        _motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    }

    if (now_us - _last_stream_log_us >= FWL_STREAM_LOG_PERIOD_US) {
        _last_stream_log_us = now_us;
        write_streaming_log(now_us);
    }

    // 每秒打印一次最关键的闭环诊断量，便于判断：
    // 1. 俯仰是否被正确感知
    // 2. 平衡器是否生成了目标俯仰角
    // 3. 平衡器是否输出了平衡速度修正
    // 4. 达妙链路是否成功发包
    if (now_ms - _last_log_ms >= 1000U) {
        _last_log_ms = now_ms;
        hal.console->printf("[FWL] mode=%d fmode=%d wmode=%d arm=%d air=%d rid=%d dm_tx=%d pitch=%.2f pitch_t=%.2f vb=%.2f vy=%.2f ws=%.2f azg=%.2f pi=%.2f vcl=%.2f vcr=%.2f\r\n",
                            (int)_frontend._master_mode,
                            (int)_frontend._flight_leg_mode,
                            (int)_frontend._wheel_control_mode,
                            (int)balance_armed,
                            (int)wheel_air_inhibit,
                            (int)_rotor_idle_request,
                            (int)damiao_tx_ok,
                            degrees(pitch),
                            degrees(pitch_target),
                            balance_speed_cmd_log,
                            turn_speed_cmd_log,
                            wheel_speed,
                            _accel_z_ef_g,
                            (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.get_i() : 0.0f,
                            _left_wheel_speed_cmd,
                            _right_wheel_speed_cmd);
    }
}

bool AP_Fly_Wheel_Leg_Backend::damiao_enabled() const
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // In SITL/Gazebo, wheel actuation comes from SRV PWM outputs consumed by the
    // simulator plugin. Do not switch the wheel path over to physical Damiao CAN.
    return false;
#endif
    return _frontend._damiao_params.enable.get() > 0;
}

bool AP_Fly_Wheel_Leg_Backend::wheel_feedback_healthy(uint8_t index) const
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr) {
        return _damiao_can->healthy(index);
    }
#endif

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    const auto *sitl = AP::sitl();
    if (sitl != nullptr && index < 2U) {
        const double wheel_angle = sitl->state.wheelEncoderAngle[index];
        const double wheel_rate = sitl->state.wheelEncoderRate[index];
        return isfinite(wheel_angle) && isfinite(wheel_rate);
    }
    return false;
#endif
    return false;
}

uint16_t AP_Fly_Wheel_Leg_Backend::get_pwm_min() const
{
    if (_channel_params == nullptr) {
        return FWL_PWM_MIN;
    }
    const float pwm_min = _channel_params->pwm_min.get();
    return (pwm_min > 0.0f) ? (uint16_t)pwm_min : FWL_PWM_MIN;
}

uint16_t AP_Fly_Wheel_Leg_Backend::get_pwm_max() const
{
    if (_channel_params == nullptr) {
        return FWL_PWM_MAX;
    }
    const float pwm_max = _channel_params->pwm_max.get();
    return (pwm_max > 0.0f) ? (uint16_t)pwm_max : FWL_PWM_MAX;
}
