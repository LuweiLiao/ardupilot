#include "AP_Fly_Wheel_Leg_Backend.h"
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;



// ================= 构造函数 =================
AP_FlyWheelLeg_Backend::AP_FlyWheelLeg_Backend()
    : _ctrl_params(nullptr)
    , _channel_params(nullptr)
    , pitch_target(0.0f)
    , yaw_target(0.0f)
    , _ahrs_view(nullptr)
    , initialised(false)
{
    // 参数会在 AP_Param::setup_object_var_info 中初始化
}

// ================== 参数设置 ==================
void AP_FlyWheelLeg_Backend::set_params(const AP_Fly_Wheel_Leg_CTRL_Params* ctrl_params,
                                        const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params)
{
    _ctrl_params    = ctrl_params;
    _channel_params = channel_params;
}

// ================== 目标设置 ==================
void AP_FlyWheelLeg_Backend::set_targets(float pitch_target_rad, float yaw_rate_target_rad_s)
{
    pitch_target = pitch_target_rad;
    yaw_target   = yaw_rate_target_rad_s;
}

// ================== 初始化 ==================
bool AP_FlyWheelLeg_Backend::init(AP_AHRS_View& ahrs_view)
{
    // 保存 AHRS View 引用
    _ahrs_view = &ahrs_view;

    // 检查轮子编码器是否可用
    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    if (wheel_encoder == nullptr || wheel_encoder->num_sensors() < 2) {
        hal.console->printf("[FlyWheelLeg] Warning: Less than 2 wheel encoders available\n");
    } else {
        hal.console->printf("[FlyWheelLeg] %d wheel encoders found\n", wheel_encoder->num_sensors());
    }

    initialised = true;
    hal.console->printf("[FlyWheelLeg] Init OK!\n");
    return true;
}

// ================== 限幅函数 ==================
float AP_FlyWheelLeg_Backend::clip(float v, float lo, float hi)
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
float AP_FlyWheelLeg_Backend::turnPID(float yaw_rate_rad_s)
{
    const float k_turn = (_channel_params != nullptr) ? _channel_params->k_turn.get() : 0.0f;
    return k_turn * (yaw_target - yaw_rate_rad_s);
}

// ================== 轮子速度获取 ==================
float AP_FlyWheelLeg_Backend::get_wheel_velocity(uint8_t encoder_index)
{
    // 如果未启用编码器，返回 0
    if (!encoder_enabled()) {
        return 0.0f;
    }

    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    if (wheel_encoder == nullptr || !wheel_encoder->healthy(encoder_index)) {
        return 0.0f;
    }

    // 获取轮子的线速度 (m/s)，转换为角速度 (rad/s)
    float wheel_radius_m = wheel_encoder->get_wheel_radius(encoder_index);
    if (wheel_radius_m <= 0.0f) {
        wheel_radius_m = get_wheel_radius(); // 使用配置值作为后备
    }

    float linear_vel = wheel_encoder->get_rate(encoder_index);
    return linear_vel / wheel_radius_m; // 返回角速度 (rad/s)
}

// ================== 轮子位置获取 ==================
float AP_FlyWheelLeg_Backend::get_wheel_position(uint8_t encoder_index)
{
    // 如果未启用编码器，返回 0
    if (!encoder_enabled()) {
        return 0.0f;
    }

    AP_WheelEncoder* wheel_encoder = AP::wheelencoder();
    if (wheel_encoder == nullptr || !wheel_encoder->healthy(encoder_index)) {
        return 0.0f;
    }

    // 获取轮子的线位置 (m)，转换为角位置 (rad)
    float wheel_radius_m = wheel_encoder->get_wheel_radius(encoder_index);
    if (wheel_radius_m <= 0.0f) {
        wheel_radius_m = get_wheel_radius(); // 使用配置值作为后备
    }

    float linear_pos = wheel_encoder->get_distance(encoder_index);
    return linear_pos / wheel_radius_m; // 返回角位置 (rad)
}

// ================== LQR 平衡控制 ==================
void AP_FlyWheelLeg_Backend::lqrBalance(float pitch_rad, float pitch_rate_rad_s,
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
    T_left  = clip(T_left, -torque_max, torque_max);
    T_right = clip(T_right, -torque_max, torque_max);
}

// ================== 扭矩转PWM ==================
uint16_t AP_FlyWheelLeg_Backend::torque_to_pwm(float torque)
{
    const float torque_max = get_torque_max();
    const uint16_t pwm_min = get_pwm_min();
    const uint16_t pwm_max = get_pwm_max();

    // 将扭矩映射到PWM范围
    // 扭矩范围: [-torque_max, +torque_max] -> PWM范围: [pwm_min, pwm_max]
    if (torque_max <= 0.0f || pwm_max <= pwm_min) {
        return FWL_PWM_MIDDLE;
    }

    float normalized = torque / torque_max; // 归一化到 [-1, +1]
    float pwm = pwm_min + (normalized + 1.0f) * 0.5f * (pwm_max - pwm_min);
    return (uint16_t)clip(pwm, pwm_min, pwm_max);
}

// ================== 主控制函数 ==================
void AP_FlyWheelLeg_Backend::update()
{
    if (!initialised) {
        return;
    }

    // ====== 读取姿态数据 ======
    if (_ahrs_view == nullptr) {
        return;
    }

    // 从 AHRS View 获取姿态和角速度
    // pitch 和 yaw 已经是弧度单位的欧拉角
    // gyro 是机体框架的角速度 (弧度/秒)
    const Vector3f& gyro_rad = _ahrs_view->get_gyro();

    // 提取俯仰角 (绕Y轴旋转)
    pitch      = _ahrs_view->pitch; // 俯仰角 (弧度)
    pitch_rate = gyro_rad.y;        // 俯仰角速率 (弧度/秒)
    yaw_rate   = gyro_rad.z;        // 偏航角速率 (弧度/秒)

    // ====== 读取轮子编码器数据 ======
    // 使用真实的编码器反馈
    left_wheel_vel  = get_wheel_velocity(0); // 左轮角速度 (rad/s)
    right_wheel_vel = get_wheel_velocity(1); // 右轮角速度 (rad/s)
    left_wheel_pos  = get_wheel_position(0); // 左轮角位置 (rad)
    right_wheel_pos = get_wheel_position(1); // 右轮角位置 (rad)

    // ====== 控制计算 ======
    // 计算转向扭矩
    float T_turn = turnPID(yaw_rate);

    // 计算 LQR 平衡扭矩
    float T_left_balance, T_right_balance;
    lqrBalance(pitch, pitch_rate, left_wheel_vel, right_wheel_vel, left_wheel_pos, right_wheel_pos, T_left_balance, T_right_balance);

    // 合并平衡和转向控制
    float T_lqr = 0.5f * (T_left_balance + T_right_balance);

    // 计算最终扭矩输出
    torque_left  = T_lqr - T_turn;
    torque_right = T_lqr + T_turn;

    // 扭矩限幅
    const float torque_max = get_torque_max();
    torque_left  = clip(torque_left, -torque_max, torque_max);
    torque_right = clip(torque_right, -torque_max, torque_max);

    // ====== 输出PWM到飞轮腿专用通道 ======
    // 避免占用多旋翼的 k_motor* 通道，防止与主电机混用
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, torque_to_pwm(torque_left));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, torque_to_pwm(torque_right));
}

bool AP_FlyWheelLeg_Backend::encoder_enabled() const
{
    if (_channel_params == nullptr) {
        return false;
    }
    return _channel_params->use_encoder.get() > 0.5f;
}

float AP_FlyWheelLeg_Backend::get_torque_max() const
{
    if (_channel_params == nullptr) {
        return FWL_MAX_TORQUE_Nm;
    }
    const float torque_max = _channel_params->torque_max.get();
    return (torque_max > 0.0f) ? torque_max : FWL_MAX_TORQUE_Nm;
}

float AP_FlyWheelLeg_Backend::get_wheel_radius() const
{
    if (_channel_params == nullptr) {
        return FWL_WHEEL_RADIUS_M;
    }
    const float radius = _channel_params->wheel_radius.get();
    return (radius > 0.0f) ? radius : FWL_WHEEL_RADIUS_M;
}

uint16_t AP_FlyWheelLeg_Backend::get_pwm_min() const
{
    if (_channel_params == nullptr) {
        return FWL_PWM_MIN;
    }
    const float pwm_min = _channel_params->pwm_min.get();
    return (pwm_min > 0.0f) ? (uint16_t)pwm_min : FWL_PWM_MIN;
}

uint16_t AP_FlyWheelLeg_Backend::get_pwm_max() const
{
    if (_channel_params == nullptr) {
        return FWL_PWM_MAX;
    }
    const float pwm_max = _channel_params->pwm_max.get();
    return (pwm_max > 0.0f) ? (uint16_t)pwm_max : FWL_PWM_MAX;
}
