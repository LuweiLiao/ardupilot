#include "AP_Fly_Wheel_Leg_Backend.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <SITL/SITL.h>
#endif

extern const AP_HAL::HAL& hal;

namespace {

// 与 Gazebo fly_wheel_leg/model.rsdf 保持一致的机构安装参数。
//
// 几何/角度约定：
// 1. 本文件中的腿部几何在“单条腿的二维平面”内计算。
// 2. 该二维平面坐标系定义为：
//    - x: 机体前向为正
//    - z: 机体下方为负，上方为正
//    也就是说，正常站立时轮轴中心通常落在 z<0 的区域。
// 3. angle_rad 表示同侧主动杆的等幅命令角：
//    - 前主动关节角 alpha_front = mount_angle + angle_rad
//    - 后主动关节角 alpha_rear  = pi - mount_angle - angle_rad
//    因此前/后关节在机构上是镜像安装，后续输出到舵机时会出现 +angle / -angle。
// 4. 这里的安装角、关节极限、舵机跨度都是“模型空间”的定义，必须与 Gazebo/SDF
//    和实物装配零位保持一致，否则低腿长区域可能选错五连杆分支。
constexpr float FWL_MODEL_ACTIVE_MOUNT_DEG = 10.52f;
constexpr float FWL_MODEL_SERVO_SPAN_RAD   = 180.0f / 57.3f; // ArduRotorFlyWheelLeg.cc
constexpr float FWL_MODEL_ACTIVE_Q_MIN_RAD = -M_PI_2;
constexpr float FWL_MODEL_ACTIVE_Q_MAX_RAD =  50.0f * M_PI / 180.0f;
constexpr float FWL_MODEL_TIRE_FORCE_MAX_NM = 12.5f;         // 峰值扭矩，对齐 model.sdf tire_force_max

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
    , yaw_target(0.0f)
    , _ahrs(ahrs)
    , initialised(false)
    , _speed_i_term(0.0f)
    , _pitch_i_term(0.0f)
    , _last_wheel_speed(0.0f)
    , _speed_error(0.0f)
    , _balance_torque_cmd(0.0f)
    , _turn_torque_cmd(0.0f)
    , _left_wheel_speed_raw(0.0f)
    , _right_wheel_speed_raw(0.0f)
    , _left_wheel_speed_body(0.0f)
    , _right_wheel_speed_body(0.0f)
    , _left_balance_torque_cmd(0.0f)
    , _right_balance_torque_cmd(0.0f)
    , _damiao_can(nullptr)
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
void AP_Fly_Wheel_Leg_Backend::set_targets(float wheel_speed_target_rad_s, float yaw_rate_target_rad_s)
{
    // 目标量定义：
    // wheel_speed_target_rad_s:
    //   机体前进方向的目标轮速，单位 rad/s；正值表示机体前进。
    // yaw_rate_target_rad_s:
    //   机体绕机体 z 轴的目标偏航角速度，单位 rad/s；正方向与 AHRS yaw_rate 一致。
    wheel_speed_target = wheel_speed_target_rad_s;
    yaw_target         = yaw_rate_target_rad_s;
}

// ================== 初始化 ==================
bool AP_Fly_Wheel_Leg_Backend::init()
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (damiao_enabled()) {
        _damiao_can = NEW_NOTHROW AP_Fly_Wheel_Leg_DamiaoCAN(_frontend._damiao_params);
        if (_damiao_can != nullptr) {
            _damiao_can->begin();
        } else {
            hal.console->printf("[FWL] Failed to allocate Damiao CAN driver\n");
        }
    }
#endif
    initialised  = true;
    _init_ms     = AP_HAL::millis();
    _last_log_ms = _init_ms;
    _state.last_time_ms = _init_ms;
    reset_controllers();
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

void AP_Fly_Wheel_Leg_Backend::reset_controllers()
{
    _speed_i_term = 0.0f;
    _pitch_i_term = 0.0f;
    _last_wheel_speed = 0.0f;
    _speed_error = 0.0f;
    _balance_torque_cmd = 0.0f;
    _turn_torque_cmd = 0.0f;
    _left_wheel_speed_raw = 0.0f;
    _right_wheel_speed_raw = 0.0f;
    _left_wheel_speed_body = 0.0f;
    _right_wheel_speed_body = 0.0f;
    _left_balance_torque_cmd = 0.0f;
    _right_balance_torque_cmd = 0.0f;
    pitch_target = 0.0f;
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

// ================== 转向 PID ==================
float AP_Fly_Wheel_Leg_Backend::turnPID(float yaw_rate_rad_s)
{
    // yaw_rate_rad_s 为机体实测偏航角速度，来自 AHRS gyro.z，单位 rad/s。
    const float k_turn = (_channel_params != nullptr) ? _channel_params->k_turn.get() : 0.0f;
    if (k_turn <= 0.0f) {
        return 0.0f;
    }

    const float yaw_rate_deadband = radians(1.0f);
    float yaw_rate_err = yaw_target - yaw_rate_rad_s;
    if (fabsf(yaw_rate_err) <= yaw_rate_deadband) {
        return 0.0f;
    }
    yaw_rate_err -= copysignf(yaw_rate_deadband, yaw_rate_err);
    return k_turn * yaw_rate_err;
}

// ================== 双环 PID 平衡控制 ==================
void AP_Fly_Wheel_Leg_Backend::dualPIDBalance(float pitch_rad, float pitch_rate_rad_s,
                                              float yaw_rate_rad_s, float wheel_speed_rad_s,
                                              float dt_s, float& T_left, float& T_right)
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
    // T_left / T_right:
    //   平衡器输出给左右轮的目标扭矩，单位 Nm。
    const float pitch_kp = (_ctrl_params != nullptr) ? fabsf(_ctrl_params->pitch_kp.get()) : 0.0f;
    const float pitch_ki = (_ctrl_params != nullptr) ? fabsf(_ctrl_params->pitch_ki.get()) : 0.0f;
    const float pitch_kd = (_ctrl_params != nullptr) ? fabsf(_ctrl_params->pitch_kd.get()) : 0.0f;
    const float speed_kp = (_ctrl_params != nullptr) ? fabsf(_ctrl_params->speed_kp.get()) : 0.0f;
    const float speed_ki = (_ctrl_params != nullptr) ? fabsf(_ctrl_params->speed_ki.get()) : 0.0f;
    const float speed_kd = (_ctrl_params != nullptr) ? fabsf(_ctrl_params->speed_kd.get()) : 0.0f;
    const float pitch_limit_rad = get_pitch_limit_rad();
    const float torque_max = get_torque_max();
    const float safe_dt = MAX(dt_s, 1.0e-3f);

    const float wheel_speed_err = wheel_speed_target - wheel_speed_rad_s;
    const float wheel_accel = (wheel_speed_rad_s - _last_wheel_speed) / safe_dt;
    _last_wheel_speed = wheel_speed_rad_s;
    _speed_error = wheel_speed_err;

    _speed_i_term += speed_ki * wheel_speed_err * safe_dt;
    _speed_i_term = clip(_speed_i_term, -pitch_limit_rad, pitch_limit_rad);

    pitch_target = speed_kp * wheel_speed_err
                 + _speed_i_term
                 - speed_kd * wheel_accel;
    pitch_target = clip(pitch_target, -pitch_limit_rad, pitch_limit_rad);

    const float pitch_err = pitch_target - pitch_rad;
    _pitch_i_term += pitch_ki * pitch_err * safe_dt;
    _pitch_i_term = clip(_pitch_i_term, -torque_max, torque_max);

    const float balance_torque = clip(pitch_kp * pitch_err
                                    + _pitch_i_term
                                    - pitch_kd * pitch_rate_rad_s,
                                      -torque_max, torque_max);
    const float turn_torque = clip(turnPID(yaw_rate_rad_s), -torque_max, torque_max);
    _balance_torque_cmd = balance_torque;
    _turn_torque_cmd = turn_torque;

    T_left = clip(balance_torque - turn_torque, -torque_max, torque_max);
    T_right = clip(balance_torque + turn_torque, -torque_max, torque_max);
    _left_balance_torque_cmd = T_left;
    _right_balance_torque_cmd = T_right;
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

    if (!encoder_enabled()) {
        return 0.0f;
    }

    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    if (wheel_encoder == nullptr || !wheel_encoder->healthy(encoder_index)) {
        return 0.0f;
    }

    // AP_WheelEncoder::get_rate() already returns angular rate in rad/s.
    return wheel_encoder->get_rate(encoder_index);
}

float AP_Fly_Wheel_Leg_Backend::get_body_wheel_speed() const
{
    float wheel_speed_sum = 0.0f;
    uint8_t wheel_count = 0;

    const float left_wheel_speed = get_wheel_velocity(0);
    const float right_wheel_speed = get_wheel_velocity(1);
    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();

    AP_Fly_Wheel_Leg_Backend* self = const_cast<AP_Fly_Wheel_Leg_Backend*>(this);
    self->_left_wheel_speed_raw = left_wheel_speed;
    self->_right_wheel_speed_raw = right_wheel_speed;
    // body wheel speed 定义为：
    // 原始编码器/达妙反馈轮速 * 左右轮方向参数(TIRE_L_DIR/TIRE_R_DIR)，
    // 使得“正轮速”统一表示机体前进。
    self->_left_wheel_speed_body = (float)tire_l_dir * left_wheel_speed;
    self->_right_wheel_speed_body = (float)tire_r_dir * right_wheel_speed;

    if (wheel_feedback_healthy(0)) {
        wheel_speed_sum += self->_left_wheel_speed_body;
        wheel_count++;
    }
    if (wheel_feedback_healthy(1)) {
        wheel_speed_sum += self->_right_wheel_speed_body;
        wheel_count++;
    }

    return (wheel_count > 0) ? (wheel_speed_sum / (float)wheel_count) : 0.0f;
}

// ================== 扭矩转PWM ==================
uint16_t AP_Fly_Wheel_Leg_Backend::torque_to_pwm(float torque)
{
    const float    torque_max = FWL_MODEL_TIRE_FORCE_MAX_NM;
    const uint16_t pwm_min   = get_pwm_min();
    const uint16_t pwm_max   = get_pwm_max();

    if (torque_max <= 0.0f || pwm_max <= pwm_min) {
        return FWL_PWM_MIDDLE;
    }

    float normalized = clip(torque / torque_max, -1.0f, 1.0f);         // 归一化到 [-1, +1]
    float pwm        = pwm_min + (normalized + 1.0f) * 0.5f * (pwm_max - pwm_min);
    return (uint16_t)clip(pwm, pwm_min, pwm_max);
}

// ================== 腿关节角转PWM ==================
uint16_t AP_Fly_Wheel_Leg_Backend::leg_angle_to_pwm(float angle_rad, int8_t dir, int16_t offset_us) const
{
    // angle_rad:
    //   逆解得到的主动关节命令角，单位 rad。
    // dir:
    //   侧向舵机方向参数，通常为 +1 或 -1，用于修正左右安装反向。
    // offset_us:
    //   舵机中位零偏，单位 us，用于修正机械装配零位。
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
    // 输入参数：
    // angle_rad:
    //   同侧前后主动杆的等幅命令角，单位 rad。
    // active_len:
    //   主动杆长度，单位 m。
    // passive_len:
    //   从动杆长度，单位 m。
    //
    // 输出参数：
    // foot_x_m / foot_z_m:
    //   轮轴中心（也可视作足端等效点）在腿部二维平面坐标系中的位置，单位 m。
    // leg_length_m:
    //   轮轴中心到机体参考原点的距离，单位 m。
    //
    // 坐标系定义：
    // - 原点：机体中心线附近的腿部几何参考点
    // - x 正：机体前方
    // - z 正：机体上方
    // 因此站立时 foot_z_m 通常为负值。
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

    // 两圆相交会得到上下两个候选点；这里固定选择机体下方(z 更小)的交点，
    // 将其作为轮轴中心/足端等效点。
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
    // 输入参数：
    // target_length_m:
    //   目标腿长，单位 m。这里的腿长是“机体参考原点到轮轴中心”的距离。
    // foot_x_target_m:
    //   用于分支选择的目标前后位置，单位 m。它不直接决定长度，只决定同一腿长下选前支还是后支。
    // active_len_m / passive_len_m:
    //   主动杆/从动杆长度，单位 m。
    //
    // 输出参数：
    // angle_rad:
    //   该腿的主动关节命令角，单位 rad。
    //
    // 注意：
    // 同一 target_length_m 可能存在两个几何解（前支/后支），因此本函数先按腿长二分，
    // 再用 foot_x_target_m 从 ±q 两个候选中选出更接近目标前后位置的分支。
    float q_lo = FWL_MODEL_ACTIVE_Q_MIN_RAD;
    float q_hi = FWL_MODEL_ACTIVE_Q_MAX_RAD;

    float x_lo = 0.0f, z_lo = 0.0f, len_lo = 0.0f;
    float x_hi = 0.0f, z_hi = 0.0f, len_hi = 0.0f;
    if (!leg_endpoint_from_angle(q_lo, active_len_m, passive_len_m, x_lo, z_lo, len_lo) ||
        !leg_endpoint_from_angle(q_hi, active_len_m, passive_len_m, x_hi, z_hi, len_hi)) {
        return false;
    }

    // 将目标腿长限制在当前几何可达区间内，避免逆解跑到机构不可达区域。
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
    // 若这里几何参数、零位或 foot_x_target_m 设定与实物不一致，可能在低腿长区域跳支。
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

bool AP_Fly_Wheel_Leg_Backend::solve_leg_angle_from_height(float target_height_m,
                                                           float foot_x_target_m,
                                                           float active_len_m,
                                                           float passive_len_m,
                                                           float& angle_rad) const
{
    // target_height_m:
    //   目标机体高度，单位 m。定义为轮轴中心相对腿部参考原点的 z 轴投影绝对值，
    //   即站立时的 -foot_z_m。
    // foot_x_target_m:
    //   用于分支选择的目标前后位置，单位 m。
    float q_lo = FWL_MODEL_ACTIVE_Q_MIN_RAD;
    float q_hi = FWL_MODEL_ACTIVE_Q_MAX_RAD;

    float x_lo = 0.0f, z_lo = 0.0f, len_lo = 0.0f;
    float x_hi = 0.0f, z_hi = 0.0f, len_hi = 0.0f;
    if (!leg_endpoint_from_angle(q_lo, active_len_m, passive_len_m, x_lo, z_lo, len_lo) ||
        !leg_endpoint_from_angle(q_hi, active_len_m, passive_len_m, x_hi, z_hi, len_hi)) {
        return false;
    }

    float height_lo = -z_lo;
    float height_hi = -z_hi;
    const float height_min = MIN(height_lo, height_hi);
    const float height_max = MAX(height_lo, height_hi);
    const float clamped_height = constrain_float(target_height_m, height_min, height_max);

    for (uint8_t i = 0; i < 32; i++) {
        const float q_mid = 0.5f * (q_lo + q_hi);
        float x_mid = 0.0f, z_mid = 0.0f, len_mid = 0.0f;
        if (!leg_endpoint_from_angle(q_mid, active_len_m, passive_len_m, x_mid, z_mid, len_mid)) {
            return false;
        }

        const float height_mid = -z_mid;
        const bool target_in_lo_mid =
            (clamped_height >= MIN(height_lo, height_mid)) &&
            (clamped_height <= MAX(height_lo, height_mid));
        if (target_in_lo_mid) {
            q_hi = q_mid;
            height_hi = height_mid;
        } else {
            q_lo = q_mid;
            height_lo = height_mid;
        }
    }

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

void AP_Fly_Wheel_Leg_Backend::update_leg_pose(float& right_leg_angle_rad, float& left_leg_angle_rad,
                                               uint16_t& rb_pwm, uint16_t& rf_pwm,
                                               uint16_t& lb_pwm, uint16_t& lf_pwm)
{
    // 量纲说明：
    // *_len_m     : 长度，单位 m
    // *_cmd_mm    : 前端传入的机体高度/横滚高度偏置命令，单位 mm
    // *_angle_rad : 逆解得到的主动关节角，单位 rad
    // *_pwm       : 最终输出给飞控 SERVO 功能口的 PWM，单位 us
    const float right_active_len_m = MAX(_frontend._sys_params.ACT_LEN_R.get() * 0.001f, 0.0f);
    const float left_active_len_m  = MAX(_frontend._sys_params.ACT_LEN_L.get() * 0.001f, 0.0f);
    const float right_passive_len_m = MAX(_frontend._sys_params.PAS_LEN_R.get() * 0.001f, 0.0f);
    const float left_passive_len_m  = MAX(_frontend._sys_params.PAS_LEN_L.get() * 0.001f, 0.0f);
    // FOOT_X_OFS 定义为轮轴中心在腿平面内的目标前后位置，x>0 表示在机体前方。
    const float foot_x_target_m = _frontend._sys_params.FOOT_X_OFS.get() * 0.001f;

    float neutral_foot_x = 0.0f, neutral_foot_z = -0.0799851f, neutral_len_m = 0.0799851f;
    const float avg_active_len_m = 0.5f * (right_active_len_m + left_active_len_m);
    const float avg_passive_len_m = 0.5f * (right_passive_len_m + left_passive_len_m);
    if (leg_endpoint_from_angle(0.0f, avg_active_len_m, avg_passive_len_m,
                                neutral_foot_x, neutral_foot_z, neutral_len_m)) {
        // neutral_foot_z / neutral_len_m updated from current geometry
    }
    const float neutral_height_m = -neutral_foot_z;

    // _body_height_cmd_mm:
    //   前端给出的整体机体高度命令，单位 mm。
    // _lift_cmd_mm:
    //   左右腿的差分高度偏置，单位 mm；正值表示右侧更高、左侧更低。
    const float base_body_height_m = ((_frontend._body_height_cmd_mm > 1.0f)
                                      ? (_frontend._body_height_cmd_mm * 0.001f)
                                      : neutral_height_m);
    const float roll_bias_m = _frontend._lift_cmd_mm * 0.001f;

    // 左右腿目标高度定义：
    // 右侧 = 基准高度 + 横滚偏置
    // 左侧 = 基准高度 - 横滚偏置
    const float target_right_height_m = MAX(base_body_height_m + roll_bias_m, 0.0f);
    const float target_left_height_m  = MAX(base_body_height_m - roll_bias_m, 0.0f);

    const bool right_ok = solve_leg_angle_from_height(target_right_height_m, foot_x_target_m,
                                                      right_active_len_m, right_passive_len_m,
                                                      right_leg_angle_rad);
    const bool left_ok  = solve_leg_angle_from_height(target_left_height_m, foot_x_target_m,
                                                      left_active_len_m, left_passive_len_m,
                                                      left_leg_angle_rad);
    // 舵机映射定义：
    // rb/rf: 右后 / 右前主动关节
    // lb/lf: 左后 / 左前主动关节
    // 同一侧前后主动关节在机械上镜像安装，因此使用 +angle 和 -angle。
    rb_pwm = right_ok
        ? leg_angle_to_pwm(right_leg_angle_rad,
                           _frontend._sys_params.SERVO_R_DIR.get(),
                           _frontend._sys_params.SERVO_R_OFS.get())
        : FWL_PWM_MIDDLE;
    rf_pwm = right_ok
        ? leg_angle_to_pwm(-right_leg_angle_rad,
                           _frontend._sys_params.SERVO_R_DIR.get(),
                           _frontend._sys_params.SERVO_R_OFS.get())
        : FWL_PWM_MIDDLE;
    lb_pwm = left_ok
        ? leg_angle_to_pwm(left_leg_angle_rad,
                           _frontend._sys_params.SERVO_L_DIR.get(),
                           _frontend._sys_params.SERVO_L_OFS.get())
        : FWL_PWM_MIDDLE;
    lf_pwm = left_ok
        ? leg_angle_to_pwm(-left_leg_angle_rad,
                           _frontend._sys_params.SERVO_L_DIR.get(),
                           _frontend._sys_params.SERVO_L_OFS.get())
        : FWL_PWM_MIDDLE;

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
//   tire_start=8    → SERVO9-10 → 驱动轮扭矩 (k_flywheel_leg_tire_l / k_flywheel_leg_tire_r)
//
void AP_Fly_Wheel_Leg_Backend::update()
{
    if (!initialised) {
        return;
    }

    float right_leg_angle_rad = 0.0f;
    float left_leg_angle_rad  = 0.0f;
    uint16_t rb_pwm = FWL_PWM_MIDDLE;
    uint16_t rf_pwm = FWL_PWM_MIDDLE;
    uint16_t lb_pwm = FWL_PWM_MIDDLE;
    uint16_t lf_pwm = FWL_PWM_MIDDLE;
    update_leg_pose(right_leg_angle_rad, left_leg_angle_rad, rb_pwm, rf_pwm, lb_pwm, lf_pwm);

    const uint32_t now_ms = AP_HAL::millis();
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

    float T_left_balance = 0.0f;
    float T_right_balance = 0.0f;
    // 仿真调试阶段不做大俯仰角停控，保持控制器持续输出，便于观察闭环行为。
    dualPIDBalance(pitch, pitch_rate, yaw_rate, wheel_speed, dt_s,
                   T_left_balance, T_right_balance);

    // 左右轮方向参数用于统一“正扭矩/正轮速 = 机体前进”的符号约定。
    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();
    torque_left  = (float)tire_l_dir * T_left_balance;
    torque_right = (float)tire_r_dir * T_right_balance;
    bool motors_armed = _frontend.get_motors().armed();
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // Gazebo consumes SRV outputs directly; allow continuous wheel control in
    // simulation without depending on the vehicle arming state.
    motors_armed = true;
#endif

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr) {
        if (!motors_armed) {
            _damiao_can->stop();
        } else {
            _damiao_can->send_torque(torque_left, torque_right);
        }
    } else
#endif
    {
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l, torque_to_pwm(motors_armed ? torque_left : 0.0f));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r, torque_to_pwm(motors_armed ? torque_right : 0.0f));
    }

    // 每秒打印一次调试信息
    if (now_ms - _last_log_ms >= 1000U) {
        _last_log_ms = now_ms;
        hal.console->printf("[FWL] h_cmd=%.1fmm roll_cmd=%.1fmm qr=%.2f ql=%.2f rb=%u rf=%u lb=%u lf=%u pitch=%.2f pitch_t=%.2f rate=%.2f ws=%.2f ws_t=%.2f ws_e=%.2f wl=%.2f wr=%.2f wbl=%.2f wbr=%.2f dl=%d dr=%d tb=%.2f ty=%.2f tbl=%.2f tbr=%.2f tl=%.2f tr=%.2f pwm_l=%u pwm_r=%u\n",
                            _frontend._body_height_cmd_mm,
                            _frontend._lift_cmd_mm,
                            degrees(right_leg_angle_rad),
                            degrees(left_leg_angle_rad),
                            rb_pwm, rf_pwm, lb_pwm, lf_pwm,
                            degrees(pitch),
                            degrees(pitch_target),
                            degrees(pitch_rate),
                            wheel_speed,
                            wheel_speed_target,
                            _speed_error,
                            _left_wheel_speed_raw,
                            _right_wheel_speed_raw,
                            _left_wheel_speed_body,
                            _right_wheel_speed_body,
                            (int)_frontend._sys_params.TIRE_L_DIR.get(),
                            (int)_frontend._sys_params.TIRE_R_DIR.get(),
                            _balance_torque_cmd,
                            _turn_torque_cmd,
                            _left_balance_torque_cmd,
                            _right_balance_torque_cmd,
                            torque_left,
                            torque_right,
                            torque_to_pwm(torque_left), torque_to_pwm(torque_right));
    }
}

// ================== 辅助函数 ==================
bool AP_Fly_Wheel_Leg_Backend::encoder_enabled() const
{
    if (_channel_params == nullptr) {
        return false;
    }
    return _channel_params->use_encoder.get() > 0.5f;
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

    if (!encoder_enabled()) {
        return false;
    }
    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    return wheel_encoder != nullptr && wheel_encoder->healthy(index);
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
        return 0.0625f;
    }
    const float radius = _channel_params->wheel_radius.get();
    return (radius > 0.0f) ? radius : 0.0625f;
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
