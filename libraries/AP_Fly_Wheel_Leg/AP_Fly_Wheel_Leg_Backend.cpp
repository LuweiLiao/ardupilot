#include "AP_Fly_Wheel_Leg_Backend.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;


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
    , pitch_target(0.0f)
    , yaw_target(0.0f)
    , _ahrs(ahrs)
    , initialised(false)
{
    // 参数会在 AP_Param::setup_object_var_info 中初始化
}

// ================== 参数设置 ==================
void AP_Fly_Wheel_Leg_Backend::set_params(const AP_Fly_Wheel_Leg_CTRL_Params*    ctrl_params,
                                          const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params)
{
    _ctrl_params    = ctrl_params;
    _channel_params = channel_params;
}

// ================== 目标设置 ==================
void AP_Fly_Wheel_Leg_Backend::set_targets(float pitch_target_rad, float yaw_rate_target_rad_s)
{
    pitch_target = pitch_target_rad;
    yaw_target   = yaw_rate_target_rad_s;
}

// ================== 初始化 ==================
bool AP_Fly_Wheel_Leg_Backend::init()
{
    initialised  = true;
    _init_ms     = AP_HAL::millis();
    _last_log_ms = _init_ms;
    return true;
}

// ================== 限幅函数 ==================
float AP_Fly_Wheel_Leg_Backend::clip(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

// ================== 转向 PID ==================
float AP_Fly_Wheel_Leg_Backend::turnPID(float yaw_rate_rad_s)
{
    const float k_turn = (_channel_params != nullptr) ? _channel_params->k_turn.get() : 0.0f;
    return k_turn * (yaw_target - yaw_rate_rad_s);
}

// ================== 轮子速度获取 ==================
float AP_Fly_Wheel_Leg_Backend::get_wheel_velocity(uint8_t encoder_index)
{
    if (!encoder_enabled()) {
        return 0.0f;
    }

    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    if (wheel_encoder == nullptr || !wheel_encoder->healthy(encoder_index)) {
        return 0.0f;
    }

    float wheel_radius_m = wheel_encoder->get_wheel_radius(encoder_index);
    if (wheel_radius_m <= 0.0f) {
        wheel_radius_m = get_wheel_radius();
    }

    float linear_vel = wheel_encoder->get_rate(encoder_index);
    return linear_vel / wheel_radius_m; // 返回角速度 (rad/s)
}

// ================== 轮子位置获取 ==================
float AP_Fly_Wheel_Leg_Backend::get_wheel_position(uint8_t encoder_index)
{
    if (!encoder_enabled()) {
        return 0.0f;
    }

    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    if (wheel_encoder == nullptr || !wheel_encoder->healthy(encoder_index)) {
        return 0.0f;
    }

    float wheel_radius_m = wheel_encoder->get_wheel_radius(encoder_index);
    if (wheel_radius_m <= 0.0f) {
        wheel_radius_m = get_wheel_radius();
    }

    float linear_pos = wheel_encoder->get_distance(encoder_index);
    return linear_pos / wheel_radius_m; // 返回角位置 (rad)
}

// ================== LQR 平衡控制 ==================
void AP_Fly_Wheel_Leg_Backend::lqrBalance(float pitch_rad, float pitch_rate_rad_s,
                                          float left_vel_rad_s, float right_vel_rad_s,
                                          float left_pos_rad, float right_pos_rad,
                                          float& T_left, float& T_right)
{
    const float K_lqr_0 = (_ctrl_params != nullptr) ? _ctrl_params->K_lqr_0.get() : 0.0f;
    const float K_lqr_1 = (_ctrl_params != nullptr) ? _ctrl_params->K_lqr_1.get() : 0.0f;
    const float K_lqr_2 = (_ctrl_params != nullptr) ? _ctrl_params->K_lqr_2.get() : 0.0f;
    const float K_lqr_3 = (_ctrl_params != nullptr) ? _ctrl_params->K_lqr_3.get() : 0.0f;
    const float torque_max = get_torque_max();

    // 左轮扭矩 (LQR 状态反馈)
    T_left = -(K_lqr_0 * (pitch_rad - pitch_target)
               + K_lqr_1 * pitch_rate_rad_s
               + K_lqr_2 * left_pos_rad
               + K_lqr_3 * left_vel_rad_s);

    // 右轮扭矩 (LQR 状态反馈)
    T_right = -(K_lqr_0 * (pitch_rad - pitch_target)
                + K_lqr_1 * pitch_rate_rad_s
                + K_lqr_2 * right_pos_rad
                + K_lqr_3 * right_vel_rad_s);

    // 扭矩限幅
    T_left  = clip(T_left,  -torque_max, torque_max);
    T_right = clip(T_right, -torque_max, torque_max);
}

// ================== 扭矩转PWM ==================
uint16_t AP_Fly_Wheel_Leg_Backend::torque_to_pwm(float torque)
{
    const float    torque_max = get_torque_max();
    const uint16_t pwm_min   = get_pwm_min();
    const uint16_t pwm_max   = get_pwm_max();

    if (torque_max <= 0.0f || pwm_max <= pwm_min) {
        return FWL_PWM_MIDDLE;
    }

    float normalized = torque / torque_max;                            // 归一化到 [-1, +1]
    float pwm        = pwm_min + (normalized + 1.0f) * 0.5f * (pwm_max - pwm_min);
    return (uint16_t)clip(pwm, pwm_min, pwm_max);
}

// ================== 主控制函数 ==================
//
// 通道路由（与 model.sdf 中 ArduRotorFlyWheelLeg 插件配置对应）：
//   motor_start=0   → SERVO1-4  → 螺旋桨电机（由飞控姿态控制器自动输出）
//   short_leg1_start=4 → SERVO5-6 → 腿关节位置 (k_flywheel_leg_rb / k_flywheel_leg_lb)
//   tire_start=8    → SERVO9-10 → 驱动轮扭矩 (k_flywheel_leg_tire_l / k_flywheel_leg_tire_r)
//
// 允许 LQR 控制轮子的最大 |pitch| 阈值（超过此值认为机器人已倒下）
#define FWL_PITCH_LIMIT_RAD  (0.8727f)   // 50°
// 解锁后等待模型稳定的时间（ms）
#define FWL_STARTUP_SETTLE_MS (3000U)

void AP_Fly_Wheel_Leg_Backend::update()
{
    if (!initialised) {
        return;
    }

    // ====== 关节位置控制（遥控器 Pitch/Yaw 通道，无需解锁）======
    //
    // 插件映射关系（ArduRotorFlyWheelLeg.cc ApplyMotorForces）：
    //   joint_angle(rad) = (pwm - 1500) / 500 * 2.094   (± 120°)
    // 反算：
    //   pwm = 1500 + joint_angle_rad * 500 / 2.094 ≈ 1500 + rad * 238.8
    //
    // pitch_target (rad) 由前端 read_radio_input() → set_targets() 传入
    // Pitch 通道（CH3/FWL_CH_PIT）→ 双腿同向旋转（蹲起）
    // Yaw   通道（CH4/FWL_CH_YAW）→ 双腿差动旋转（独立测试）

    const float SCALE_RAD_TO_PWM = 500.0f / 2.094f;   // ≈ 238.8 PWM/rad
    const float rb_pwm_f = FWL_PWM_MIDDLE + (pitch_target + yaw_target) * SCALE_RAD_TO_PWM;
    const float lb_pwm_f = FWL_PWM_MIDDLE + (pitch_target - yaw_target) * SCALE_RAD_TO_PWM;

    const uint16_t rb_pwm = (uint16_t)clip(rb_pwm_f, FWL_PWM_MIN, FWL_PWM_MAX);
    const uint16_t lb_pwm = (uint16_t)clip(lb_pwm_f, FWL_PWM_MIN, FWL_PWM_MAX);

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, rb_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, lb_pwm);

    // ====== 驱动轮：锁定（PWM=1500，零扭矩）======
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l, FWL_PWM_MIDDLE);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r, FWL_PWM_MIDDLE);

    // 每秒打印一次调试信息，方便确认控制链路是否正常
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _last_log_ms >= 1000U) {
        _last_log_ms = now_ms;
        hal.console->printf("[FWL] pitch_tgt=%.3f yaw_tgt=%.3f rb_pwm=%u lb_pwm=%u\n",
                            pitch_target, yaw_target, rb_pwm, lb_pwm);
    }

    // ====== 以下为预留 LQR 控制块（已注释，关节测试通过后恢复）======
    /*
    const Vector3f& gyro_rad = _ahrs.get_gyro();
    pitch      = _ahrs.pitch;
    pitch_rate = gyro_rad.y;
    yaw_rate   = gyro_rad.z;

    if (fabsf(pitch) > FWL_PITCH_LIMIT_RAD) {
        output_neutral();
        return;
    }

    left_wheel_vel  = get_wheel_velocity(0);
    right_wheel_vel = get_wheel_velocity(1);
    left_wheel_pos  = get_wheel_position(0);
    right_wheel_pos = get_wheel_position(1);

    float T_left_balance, T_right_balance;
    lqrBalance(pitch, pitch_rate,
               left_wheel_vel, right_wheel_vel,
               left_wheel_pos, right_wheel_pos,
               T_left_balance, T_right_balance);

    const float T_lqr  = 0.5f * (T_left_balance + T_right_balance);
    const float T_turn = turnPID(yaw_rate);
    torque_left  = clip(T_lqr - T_turn, -get_torque_max(), get_torque_max());
    torque_right = clip(T_lqr + T_turn, -get_torque_max(), get_torque_max());

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l, torque_to_pwm(torque_left));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r, torque_to_pwm(torque_right));
    */
}

// ================== 辅助函数 ==================
bool AP_Fly_Wheel_Leg_Backend::encoder_enabled() const
{
    if (_channel_params == nullptr) {
        return false;
    }
    return _channel_params->use_encoder.get() > 0.5f;
}

float AP_Fly_Wheel_Leg_Backend::get_torque_max() const
{
    if (_channel_params == nullptr) {
        return FWL_MAX_TORQUE_Nm;
    }
    const float torque_max = _channel_params->torque_max.get();
    return (torque_max > 0.0f) ? torque_max : FWL_MAX_TORQUE_Nm;
}

float AP_Fly_Wheel_Leg_Backend::get_wheel_radius() const
{
    if (_channel_params == nullptr) {
        return FWL_WHEEL_RADIUS_M;
    }
    const float radius = _channel_params->wheel_radius.get();
    return (radius > 0.0f) ? radius : FWL_WHEEL_RADIUS_M;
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
