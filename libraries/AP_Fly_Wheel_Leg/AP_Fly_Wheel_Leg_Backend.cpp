#include "AP_Fly_Wheel_Leg_Backend.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

namespace {

// 与 Gazebo fly_wheel_leg/model.rsdf 保持一致的机构安装参数。
constexpr float FWL_MODEL_ACTIVE_MOUNT_DEG = 10.52f;
constexpr float FWL_MODEL_SERVO_SPAN_RAD   = 120.0f / 57.3f; // ArduRotorFlyWheelLeg.cc
constexpr float FWL_MODEL_ACTIVE_Q_MIN_RAD = -M_PI_2;
constexpr float FWL_MODEL_ACTIVE_Q_MAX_RAD =  50.0f * M_PI / 180.0f;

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
float AP_Fly_Wheel_Leg_Backend::clip(float v, float lo, float hi) const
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

// ================== 腿关节角转PWM ==================
uint16_t AP_Fly_Wheel_Leg_Backend::leg_angle_to_pwm(float angle_rad, int8_t dir, int16_t offset_us) const
{
    const uint16_t pwm_min = get_pwm_min();
    const uint16_t pwm_max = get_pwm_max();
    const float pwm_mid = 0.5f * (float)(pwm_min + pwm_max);
    const float pwm_half = 0.5f * (float)(pwm_max - pwm_min);
    const float safe_span = (FWL_MODEL_SERVO_SPAN_RAD > 0.0f) ? FWL_MODEL_SERVO_SPAN_RAD : 1.0f;

    float pwm = pwm_mid + (float)dir * angle_rad / safe_span * pwm_half + (float)offset_us;
    return (uint16_t)clip(pwm, pwm_min, pwm_max);
}

// ================== 五连杆前向几何 ==================
bool AP_Fly_Wheel_Leg_Backend::leg_endpoint_from_angle(float angle_rad,
                                                       float active_len, float passive_len,
                                                       float& foot_x_m, float& foot_z_m,
                                                       float& leg_length_m) const
{
    const float centre_offset = MAX(_frontend._sys_params.BASE_DIST.get() * 0.0005f, 0.0f);
    const float mount_angle = radians(FWL_MODEL_ACTIVE_MOUNT_DEG);

    if (centre_offset <= 0.0f || active_len <= 0.0f || passive_len <= 0.0f) {
        return false;
    }

    // 参照参考实现的五连杆定义：两根主动杆绕机体两侧对称安装，
    // 同一侧前后两关节使用同一命令，但安装方向相反，因此后关节角取反号。
    const float alpha_front = mount_angle + angle_rad;
    const float alpha_rear  = (float)M_PI - mount_angle - angle_rad;

    const float rear_x  = -centre_offset + active_len * cosf(alpha_rear);
    const float rear_z  = active_len * sinf(alpha_rear);
    const float front_x =  centre_offset + active_len * cosf(alpha_front);
    const float front_z =  active_len * sinf(alpha_front);

    const float dx = front_x - rear_x;
    const float dz = front_z - rear_z;
    const float dist = sqrtf(dx * dx + dz * dz);
    if (dist < 1.0e-6f || dist > 2.0f * passive_len) {
        return false;
    }

    const float mx = 0.5f * (rear_x + front_x);
    const float mz = 0.5f * (rear_z + front_z);
    const float half_dist = 0.5f * dist;
    const float h_sq = passive_len * passive_len - half_dist * half_dist;
    if (h_sq < 0.0f) {
        return false;
    }
    const float h = sqrtf(MAX(h_sq, 0.0f));
    const float ux = dx / dist;
    const float uz = dz / dist;

    const float cand1_x = mx + uz * h;
    const float cand1_z = mz - ux * h;
    const float cand2_x = mx - uz * h;
    const float cand2_z = mz + ux * h;

    // 选择机体下方的交点，对应轮轴中心。
    if (cand1_z <= cand2_z) {
        foot_x_m = cand1_x;
        foot_z_m = cand1_z;
    } else {
        foot_x_m = cand2_x;
        foot_z_m = cand2_z;
    }

    leg_length_m = sqrtf(foot_x_m * foot_x_m + foot_z_m * foot_z_m);
    return true;
}

// ================== 五连杆逆解 ==================
bool AP_Fly_Wheel_Leg_Backend::solve_leg_angle_from_length(float target_length_m,
                                                           float foot_x_target_m,
                                                           float active_len_m,
                                                           float passive_len_m,
                                                           float& angle_rad) const
{
    float q_lo = FWL_MODEL_ACTIVE_Q_MIN_RAD;
    float q_hi = FWL_MODEL_ACTIVE_Q_MAX_RAD;

    float x_lo = 0.0f, z_lo = 0.0f, len_lo = 0.0f;
    float x_hi = 0.0f, z_hi = 0.0f, len_hi = 0.0f;
    if (!leg_endpoint_from_angle(q_lo, active_len_m, passive_len_m, x_lo, z_lo, len_lo) ||
        !leg_endpoint_from_angle(q_hi, active_len_m, passive_len_m, x_hi, z_hi, len_hi)) {
        return false;
    }

    const float len_min = MIN(len_lo, len_hi);
    const float len_max = MAX(len_lo, len_hi);
    const float clamped_length = constrain_float(target_length_m, len_min, len_max);

    for (uint8_t i = 0; i < 32; i++) {
        const float q_mid = 0.5f * (q_lo + q_hi);
        float x_mid = 0.0f, z_mid = 0.0f, len_mid = 0.0f;
        if (!leg_endpoint_from_angle(q_mid, active_len_m, passive_len_m, x_mid, z_mid, len_mid)) {
            return false;
        }

        if (len_mid > clamped_length) {
            q_lo = q_mid;
        } else {
            q_hi = q_mid;
        }
    }

    // 同一腿长存在前/后两个分支，用 foot_x_target_m 选择更接近的分支。
    const float q_mag = fabsf(0.5f * (q_lo + q_hi));
    const float q_candidates[2] = {-q_mag, q_mag};

    float best_q = q_candidates[0];
    float best_err = 1.0e9f;
    for (float q_candidate : q_candidates) {
        float foot_x = 0.0f, foot_z = 0.0f, leg_length = 0.0f;
        if (!leg_endpoint_from_angle(q_candidate, active_len_m, passive_len_m,
                                     foot_x, foot_z, leg_length)) {
            continue;
        }
        const float err = fabsf(foot_x - foot_x_target_m);
        if (err < best_err) {
            best_err = err;
            best_q = q_candidate;
        }
    }

    angle_rad = best_q;
    return true;
}

// ================== 主控制函数 ==================
//
// 通道路由（与 model.sdf 中 ArduRotorFlyWheelLeg 插件配置对应）：
//   motor_start=0   → SERVO1-4  → 螺旋桨电机（由飞控姿态控制器自动输出）
//   short_leg1_start=4 → SERVO5-8 → 腿关节位置
//                       joint0 -> k_flywheel_leg_rb
//                       joint1 -> k_flywheel_leg_lb
//                       joint2 -> k_flywheel_leg_lf
//                       joint3 -> k_flywheel_leg_rf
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

    // ====== 腿部关节控制（目标腿长 + 横滚偏置）======
    const float right_active_len_m = MAX(_frontend._sys_params.ACT_LEN_R.get() * 0.001f, 0.0f);
    const float left_active_len_m  = MAX(_frontend._sys_params.ACT_LEN_L.get() * 0.001f, 0.0f);
    const float right_passive_len_m = MAX(_frontend._sys_params.PAS_LEN_R.get() * 0.001f, 0.0f);
    const float left_passive_len_m  = MAX(_frontend._sys_params.PAS_LEN_L.get() * 0.001f, 0.0f);
    const float foot_x_target_m = _frontend._sys_params.FOOT_X_OFS.get() * 0.001f;

    float neutral_foot_x = 0.0f, neutral_foot_z = 0.0f, neutral_len_m = 0.0978115f;
    const float avg_active_len_m = 0.5f * (right_active_len_m + left_active_len_m);
    const float avg_passive_len_m = 0.5f * (right_passive_len_m + left_passive_len_m);
    if (leg_endpoint_from_angle(0.0f, avg_active_len_m, avg_passive_len_m,
                                neutral_foot_x, neutral_foot_z, neutral_len_m)) {
        // neutral_len_m 已由模型参数更新
    }

    const float base_leg_length_m = ((_frontend._body_height_cmd_mm > 1.0f)
                                     ? (_frontend._body_height_cmd_mm * 0.001f)
                                     : neutral_len_m);
    const float roll_bias_m = _frontend._lift_cmd_mm * 0.001f;

    const float target_right_leg_m = base_leg_length_m + roll_bias_m;
    const float target_left_leg_m  = base_leg_length_m - roll_bias_m;

    float right_leg_angle_rad = 0.0f;
    float left_leg_angle_rad  = 0.0f;
    const bool right_ok = solve_leg_angle_from_length(target_right_leg_m, foot_x_target_m,
                                                      right_active_len_m, right_passive_len_m,
                                                      right_leg_angle_rad);
    const bool left_ok  = solve_leg_angle_from_length(target_left_leg_m, foot_x_target_m,
                                                      left_active_len_m, left_passive_len_m,
                                                      left_leg_angle_rad);

    const uint16_t rb_pwm = right_ok
        ? leg_angle_to_pwm(right_leg_angle_rad,
                           _frontend._sys_params.SERVO_R_DIR.get(),
                           _frontend._sys_params.SERVO_R_OFS.get())
        : FWL_PWM_MIDDLE;
    const uint16_t rf_pwm = right_ok
        ? leg_angle_to_pwm(-right_leg_angle_rad,
                           _frontend._sys_params.SERVO_R_DIR.get(),
                           _frontend._sys_params.SERVO_R_OFS.get())
        : FWL_PWM_MIDDLE;
    const uint16_t lb_pwm = left_ok
        ? leg_angle_to_pwm(left_leg_angle_rad,
                           _frontend._sys_params.SERVO_L_DIR.get(),
                           _frontend._sys_params.SERVO_L_OFS.get())
        : FWL_PWM_MIDDLE;
    const uint16_t lf_pwm = left_ok
        ? leg_angle_to_pwm(-left_leg_angle_rad,
                           _frontend._sys_params.SERVO_L_DIR.get(),
                           _frontend._sys_params.SERVO_L_OFS.get())
        : FWL_PWM_MIDDLE;

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, rb_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, lb_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, lf_pwm);
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, rf_pwm);

    // ====== 驱动轮：RC 手动控制（FWL_CH_THR 通道）======
    //
    // 通道中立（1500）→ 零扭矩，轮子静止
    // 通道推前（>1500）→ 正向扭矩，轮子向前
    // 通道拉后（<1500）→ 负向扭矩，轮子向后
    // 死区：±50 us（1450~1550 强制归零）
    float wheel_norm = 0.0f;
    {
        const int8_t wheel_ch = (_channel_params != nullptr)
                                ? (int8_t)_channel_params->throttle_channel.get()
                                : -1;
        if (wheel_ch > 0) {
            int16_t pwm = (int16_t)hal.rcin->read(wheel_ch - 1);
            if (pwm > 1450 && pwm < 1550) {
                pwm = 1500;   // 死区归零
            }
            wheel_norm = constrain_float((pwm - 1500.0f) / 500.0f, -1.0f, 1.0f);
        }
    }

    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();
    torque_left  = (float)tire_l_dir * wheel_norm * get_torque_max();
    torque_right = (float)tire_r_dir * wheel_norm * get_torque_max();

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l, torque_to_pwm(torque_left));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r, torque_to_pwm(torque_right));

    // 每秒打印一次调试信息
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _last_log_ms >= 1000U) {
        _last_log_ms = now_ms;
        hal.console->printf("[FWL] len=%.1fmm roll=%.1fmm qr=%.2f ql=%.2f rb=%u rf=%u lb=%u lf=%u wh=%.2f tl=%u tr=%u\n",
                            base_leg_length_m * 1000.0f,
                            roll_bias_m * 1000.0f,
                            degrees(right_leg_angle_rad),
                            degrees(left_leg_angle_rad),
                            rb_pwm, rf_pwm, lb_pwm, lf_pwm,
                            wheel_norm,
                            torque_to_pwm(torque_left), torque_to_pwm(torque_right));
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
