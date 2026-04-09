#include "AP_Fly_Wheel_Leg_Backend.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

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
constexpr float FWL_SPEED_LOOP_PERIOD_S    = 0.02f;          // 速度外环 50Hz，低于姿态内环
constexpr uint32_t FWL_STREAM_LOG_PERIOD_US = 20000U;        // FWLD 日志 50Hz，便于 MP 绘图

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
    , initialised(false)
    , _last_stream_log_us(0)
    , _speed_loop_accum_s(0.0f)
    , _speed_error(0.0f)
    , _balance_speed_cmd(0.0f)
    , _turn_speed_cmd(0.0f)
    , _left_wheel_speed_raw(0.0f)
    , _right_wheel_speed_raw(0.0f)
    , _left_wheel_speed_body(0.0f)
    , _right_wheel_speed_body(0.0f)
    , _left_wheel_speed_cmd(0.0f)
    , _right_wheel_speed_cmd(0.0f)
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
    _speed_error = 0.0f;
    _balance_speed_cmd = 0.0f;
    _turn_speed_cmd = 0.0f;
    _left_wheel_speed_raw = 0.0f;
    _right_wheel_speed_raw = 0.0f;
    _left_wheel_speed_body = 0.0f;
    _right_wheel_speed_body = 0.0f;
    _left_wheel_speed_cmd = 0.0f;
    _right_wheel_speed_cmd = 0.0f;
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
    // turn_command 只作为“转向指令幅值”使用，直接通过 k_turn 映射成左右轮差动速度。
    // yaw_rate_rad_s 保留在接口里，便于后续恢复闭环偏航控制时无需改动调用链。
    (void)yaw_rate_rad_s;
    const float k_turn = (_channel_params != nullptr) ? _channel_params->k_turn.get() : 0.0f;
    if (k_turn <= 0.0f) {
        return 0.0f;
    }

    const float yaw_cmd_deadband = radians(1.0f);
    float yaw_cmd = turn_command;
    if (fabsf(yaw_cmd) <= yaw_cmd_deadband) {
        return 0.0f;
    }
    yaw_cmd -= copysignf(yaw_cmd_deadband, yaw_cmd);
    return k_turn * yaw_cmd;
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

    const float wheel_speed_err = wheel_speed_target - wheel_speed_rad_s;
    _speed_error = wheel_speed_err;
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

    // 内环：目标俯仰角 -> 平衡速度修正
    const float balance_speed = constrain_float(_ctrl_params->pitch_pid.update_all(pitch_target, pitch_rad, safe_dt) - pitch_rate_rad_s * _ctrl_params->pitch_kd_rate,
                                                -speed_limit, speed_limit);

    const float turn_speed = constrain_float(compute_turn_speed(yaw_rate_rad_s), -speed_limit, speed_limit);
    _balance_speed_cmd = balance_speed;
    _turn_speed_cmd = turn_speed;

    left_speed_cmd = constrain_float(balance_speed - turn_speed, -speed_limit, speed_limit);
    right_speed_cmd = constrain_float(balance_speed + turn_speed, -speed_limit, speed_limit);

    // gcs().send_text(MAV_SEVERITY_NOTICE, "spd=%f", wheel_speed_rad_s);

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
    return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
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
                                "TimeUS,Pitch,PitchT,CmdL,CmdR,FbL,FbR,SpdT,SpdKp,SpdKi,SpdKd,PitKp,PitKi,PitKd,SpdPout,SpdIout,SpdDout,PitPout,PitIout,PitDout",
                                "Qffffffffffffffffffff",
                                now_us,
                                degrees(pitch),
                                degrees(pitch_target),
                                _left_wheel_speed_cmd,
                                _right_wheel_speed_cmd,
                                _left_wheel_speed_body,
                                _right_wheel_speed_body,
                                wheel_speed_target,
                                (_ctrl_params != nullptr) ? _ctrl_params->speed_pid.kP().get() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->speed_pid.kI().get() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->speed_pid.kD().get() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.kP().get() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.kI().get() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.kD().get() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->speed_pid.get_p() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->speed_pid.get_i() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->speed_pid.get_d() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.get_p() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.get_i() : 0.0f,
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.get_d() : 0.0f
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

    float right_leg_angle_rad = 0.0f;
    float left_leg_angle_rad  = 0.0f;
    uint16_t rb_pwm = FWL_PWM_MIDDLE;
    uint16_t rf_pwm = FWL_PWM_MIDDLE;
    uint16_t lb_pwm = FWL_PWM_MIDDLE;
    uint16_t lf_pwm = FWL_PWM_MIDDLE;
    update_leg_pose(right_leg_angle_rad, left_leg_angle_rad, rb_pwm, rf_pwm, lb_pwm, lf_pwm);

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

    float wheel_speed_cmd_left = 0.0f;
    float wheel_speed_cmd_right = 0.0f;
    const float speed_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
    if (wheel_speed_test_mode) {
        wheel_speed_target = 0.0f;
        pitch_target = 0.0f;
        _speed_error = 0.0f;
        _balance_speed_cmd = 0.0f;
        _turn_speed_cmd = 0.0f;
        const float test_speed_cmd = constrain_float(_frontend._wheel_test_speed_cmd.get(), -30.0f, 30.0f);
        wheel_speed_cmd_left = test_speed_cmd;
        wheel_speed_cmd_right = test_speed_cmd;
    } else {
        // 仿真调试阶段不做大俯仰角停控，保持控制器持续输出，便于观察闭环行为。
        dualPIDBalance(pitch, pitch_rate, yaw_rate, wheel_speed, dt_s,
                       wheel_speed_cmd_left, wheel_speed_cmd_right);
    }

    wheel_speed_cmd_left = constrain_float(wheel_speed_cmd_left, -speed_limit, speed_limit);
    wheel_speed_cmd_right = constrain_float(wheel_speed_cmd_right, -speed_limit, speed_limit);
    _left_wheel_speed_cmd = wheel_speed_cmd_left;
    _right_wheel_speed_cmd = wheel_speed_cmd_right;

    // 轮部输出门控与无人机 arm 逻辑解耦：
    // 当前阶段只要飞轮腿模块处于工作状态，就允许轮部输出。
    // 后续若加入飞行/地面主模式状态机，再把这个量挂到地面模式使能条件上。
    const bool wheel_output_enabled = true;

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
        hal.console->printf("[FWL] dm_tx=%d pitch=%.2f pitch_t=%.2f vb=%.2f vy=%.2f ws=%.2f vcl=%.2f vcr=%.2f\r\n",
                            (int)damiao_tx_ok,
                            degrees(pitch),
                            degrees(pitch_target),
                            _balance_speed_cmd,
                            _turn_speed_cmd,
                            wheel_speed,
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
