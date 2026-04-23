#include "AP_Fly_Wheel_Leg_Backend.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_Arming/AP_Arming.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>
#include <GCS_MAVLink/GCS.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <SITL/SITL.h>
#endif

extern const AP_HAL::HAL& hal;

namespace {

constexpr float FWL_SPEED_LOOP_PERIOD_S    = 0.01f;          // 速度外环 50Hz，低于姿态内环
constexpr uint32_t FWL_STREAM_LOG_PERIOD_US = 20000U;        // FWLD 日志 50Hz，便于 MP 绘图
constexpr float FWL_AIRBORNE_Z_G_MAX        = 0.30f;         // 绝对 Z 向比力小于该值，视为接近失重
constexpr float FWL_TOUCHDOWN_Z_G_TRIGGER   = 1.10f;         // 落地瞬间冲击峰值阈值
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
    , wheel_speed_target_raw(0.0f)
    , pitch_target(0.0f)
    , turn_command(0.0f)
    , _ahrs(ahrs)
    , _motors(motors)
    , initialised(false)
    , _last_stream_log_us(0)
    , _speed_loop_accum_s(0.0f)
    , _last_wheel_speed_target(0.0f)
    , _wheel_speed_target_slewed(0.0f)
    , _left_wheel_speed_body(0.0f)
    , _right_wheel_speed_body(0.0f)
    , _left_wheel_speed_cmd(0.0f)
    , _right_wheel_speed_cmd(0.0f)
    , _wheel_air_inhibit(false)
    , _pitch_i_saturated(false)
    , _rotor_idle_request(false)
    , _last_touchdown_ms(0U)
    , _dbg_last_status_ms(0U)
    , _dbg_last_air_inhibit(false)
    , _accel_z_ef_g(1.0f)
    , _down_rf_cm(0)
    , _down_rf_healthy(false)
    , _down_rf_cm_filt(0.0f)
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
    wheel_speed_target_raw = wheel_speed_target_rad_s;
    turn_command           = turn_command_in;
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
    const uint32_t now_ms = AP_HAL::millis();
    initialised  = true;
    _last_stream_log_us = AP_HAL::micros64();
    _state.last_time_ms = now_ms;
    // 开机即视为"刚触地"，给一段 TD_I_MS 的积分冻结窗口，避免启动瞬态把 I 项打爆
    _last_touchdown_ms = now_ms;
    reset_controllers();
    return true;
}

void AP_Fly_Wheel_Leg_Backend::reset_controllers()
{
    _speed_loop_accum_s = 0.0f;
    wheel_speed_target = 0.0f;
    wheel_speed_target_raw = 0.0f;
    _last_wheel_speed_target = wheel_speed_target;
    _wheel_speed_target_lpf.reset(0.0f);
    _wheel_speed_target_slewed = 0.0f;
    _left_wheel_speed_body = 0.0f;
    _right_wheel_speed_body = 0.0f;
    _left_wheel_speed_cmd = 0.0f;
    _right_wheel_speed_cmd = 0.0f;
    _pitch_i_saturated = false;
    // 注意：_down_rf_cm / _down_rf_healthy / _down_rf_cm_filt / _rf_lpf 属于传感器测量状态，
    // 每拍在 update() 开头会重新读取和滤波，不归 reset_controllers() 管；
    // 这里一并清掉会让 1Hz 调试打印永远显示 rfok=0、FWLD 里的 RfF 恒为 0，以及 LPF 反复复位。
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
    const bool pitch_over_limit =
        fabsf(pitch_rad) >= pitch_limit_rad;

    // 速度环积分只在“目标速度反向切换”或“实际俯仰已经超过允许极限”时清零，
    // 避免 pitch_target 因速度环输出较大而过早触发误清。
    if (speed_target_reversed || pitch_over_limit) {
        _ctrl_params->speed_pid.reset_I();
    }

    // 姿态环积分同样只在换向或实际姿态越界时清零，避免正常前进时 I 项被过早打掉。
    if (pitch_over_limit || speed_target_reversed) {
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
}

void AP_Fly_Wheel_Leg_Backend::update_wheel_air_state(float dt_s, bool balance_armed, bool wheel_auto_mode,
                                                      bool flight_mode_active,
                                                      float left_speed_cmd, float right_speed_cmd)
{
    (void)dt_s;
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
    // 触地高度阈值复用 FL_RF_CM（同时也是"允许轮子转动"的上限）
    const float touchdown_rf_cm = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->flight_balance_rf_cm.get()) : 20.0f;
    const float touchdown_az_up_ms2 = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->touchdown_az_up_ms2.get()) : 15.0f;

    // 触地证据两项（均要求测距健康，保证"真的靠近地面"）：
    //   rf_says_low       : 滤后高度 < FL_RF_CM。
    //   az_up_hard_impact : NED 下真正触地会把机身向上狠推，accel_ef.z 会比 -g 更负。
    const bool rf_says_low       = _down_rf_healthy && (_down_rf_cm_filt < touchdown_rf_cm);
    const bool az_up_hard_impact = (accel_ef.z < -touchdown_az_up_ms2);

    const uint32_t now_ms_dbg = AP_HAL::millis();

    if (!_wheel_air_inhibit) {
        // 离地锁存条件，两条并联：
        //
        // 主路径（测距高度，四旋翼正常起飞用）：
        //   测距健康 && 滤后高度 > AIR_CM（默认 60cm）。
        //   四旋翼悬停时 |accel_ef.z|/g ≈ 1.0（推力顶住重力），永远不会"接近失重"。
        //   所以纯靠加速度无法识别"起飞"，必须借助测距高度。
        //   注意：这里使用 AIR_CM 而非 FL_RF_CM；AIR_CM 明显高于机器人站立高度，
        //   保证地面静止 / 起桨抖动阶段不会被误锁存，进而避免紧接而来的 touchdown-disarm 误触发。
        //
        // 备用路径（加速度 + 轮速 + I 饱和，用于"手抱起来晃"等无推力支撑场景）：
        //   地理系 Z 向比力接近 0 （自由落体/无推力）
        //   && 姿态环积分接近饱和
        //   && 轮速命令顶大
        //   三条同时成立认为轮子在空转，锁存离地。
        const float airborne_rf_cm = (_ctrl_params != nullptr) ?
            MAX(0.0f, _ctrl_params->airborne_latch_rf_cm.get()) : 60.0f;
        const bool rf_says_airborne = flight_mode_active &&
                                      _down_rf_healthy &&
                                      (_down_rf_cm_filt > airborne_rf_cm);

        const bool near_weightless = _accel_z_ef_g <= airborne_z_g_max;
        const float wheel_cmd_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
        const float wheel_cmd_abs = MAX(fabsf(left_speed_cmd), fabsf(right_speed_cmd));
        const bool wheel_cmd_large = wheel_cmd_abs >= (FWL_AIRBORNE_WHEEL_CMD_RATIO * wheel_cmd_limit);
        const bool wheel_spin_air = near_weightless && _pitch_i_saturated && wheel_cmd_large;

        if (rf_says_airborne || wheel_spin_air) {
            _wheel_air_inhibit = true;
            _rotor_idle_request = false;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] AIRBORNE LATCH: rf=%.1f>%.0f rfOK=%d wSpin=%d",
                          (double)_down_rf_cm_filt, (double)airborne_rf_cm,
                          (int)_down_rf_healthy, (int)wheel_spin_air);
        } else if ((now_ms_dbg - _dbg_last_status_ms) >= 2000U) {
            // 未锁存状态下 0.5Hz 播报一次：当前为什么还没进入"空中"判定
            _dbg_last_status_ms = now_ms_dbg;
            GCS_SEND_TEXT(MAV_SEVERITY_DEBUG,
                          "[FWL] NoLatch: fly=%d rfOK=%d rf=%.1f<=%.0f azG=%.2f",
                          (int)flight_mode_active, (int)_down_rf_healthy,
                          (double)_down_rf_cm_filt, (double)airborne_rf_cm,
                          (double)_accel_z_ef_g);
        }
        _dbg_last_air_inhibit = _wheel_air_inhibit;
        return;
    }

    // 已锁存离地后，唯一的触地路径（毫秒级）：
    //   (|a_z|/g >= AIR_TD_G  或  accel_ef.z < -TD_AZ_M) 且 测距滤后 < FL_RF_CM
    //   → 立即 reset_wheel_air_state + force_disarm + reset_controllers。
    // 不再保留"冲击 + 1g 稳态"慢路径：四旋翼正常机动就能产生 ≥1.1g 过载，
    // 叠加悬停 ≈1g 会把该路径在空中误触发并直接断电。
    // 已锁存空中状态下 1Hz 播报一次触地条件的当前值，定位"为什么还没 disarm"
    if ((now_ms_dbg - _dbg_last_status_ms) >= 1000U) {
        _dbg_last_status_ms = now_ms_dbg;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "[FWL] AIR: azG=%.2f/%.2f azEF=%.1f/%.0f rf=%.1f/%.0f rfOK=%d fly=%d",
                      (double)_accel_z_ef_g, (double)touchdown_z_g_trigger,
                      (double)accel_ef.z, (double)(-touchdown_az_up_ms2),
                      (double)_down_rf_cm_filt, (double)touchdown_rf_cm,
                      (int)_down_rf_healthy, (int)flight_mode_active);
    }

    const bool az_hard_impact = (_accel_z_ef_g >= touchdown_z_g_trigger) || az_up_hard_impact;
    if (az_hard_impact && rf_says_low) {
        const char *impact_src = (_accel_z_ef_g >= touchdown_z_g_trigger) ? "MAG" : "DIR";
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                      "[FWL] TOUCHDOWN %s: azG=%.2f azEF=%.1f rf=%.1f fly=%d",
                      impact_src, (double)_accel_z_ef_g, (double)accel_ef.z,
                      (double)_down_rf_cm_filt, (int)flight_mode_active);
        if (flight_mode_active) {
            _rotor_idle_request = true;
            force_disarm_on_touchdown();
        }
        reset_wheel_air_state();
        reset_controllers();
        _last_touchdown_ms = AP_HAL::millis();
        _dbg_last_air_inhibit = false;
    }
}

// ================== 触地紧急强制上锁旋翼 ==================
// 调用 AP_Arming::disarm(Method::TERMINATION, do_disarm_checks=false) 等价于 GCS force-disarm (21196)：
//   - TERMINATION 语义 = 紧急飞行终止，check_forced_logging() 归"异常下电"保留长日志便于事后追溯；
//   - do_disarm_checks=false 跳过 Copter 派生类的 !ap.land_complete 等前置检查，
//     保证即便旋翼还在转、land_complete 还未置位也能立即切断。
// 该函数只应在"FULL 档已确认触地"路径里调用，调用方已做 flight_mode_active 判断。
void AP_Fly_Wheel_Leg_Backend::force_disarm_on_touchdown()
{
    AP_Arming *arming = AP_Arming::get_singleton();
    if (arming == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] disarm: arming singleton null");
        return;
    }
    if (!arming->is_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "[FWL] disarm: already disarmed");
        return;
    }
    const bool ok = arming->disarm(AP_Arming::Method::TERMINATION, false);
    GCS_SEND_TEXT(ok ? MAV_SEVERITY_NOTICE : MAV_SEVERITY_ERROR,
                  "[FWL] disarm(TERMINATION,force) ret=%d", (int)ok);
}

// ================== 双环 PID 平衡控制 ==================
void AP_Fly_Wheel_Leg_Backend::dualPIDBalance(float pitch_rad, float pitch_rate_rad_s,
                                              float yaw_rate_rad_s, float wheel_speed_rad_s,
                                              float dt_s, bool hold_integrator,
                                              float& left_speed_cmd, float& right_speed_cmd)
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
        float speed_pid_out = _ctrl_params->speed_pid.update_all(wheel_speed_target,
                                                                 wheel_speed_rad_s,
                                                                 _speed_loop_accum_s);
        if (hold_integrator) {
            speed_pid_out -= _ctrl_params->speed_pid.get_i();
            _ctrl_params->speed_pid.reset_I();
        }
        // 这里显式取反号：正的前进速度目标需要对应机体前倾，而 AHRS 的正俯仰角定义为机头上仰。
        // 因此前进目标速度与目标俯仰角在当前坐标定义下天然反号。
        pitch_target = constrain_float(-speed_pid_out,
                                       -pitch_limit_rad, pitch_limit_rad);
        _speed_loop_accum_s = 0.0f;
    }

    if (hold_integrator) {
        _ctrl_params->speed_pid.reset_I();
        _ctrl_params->pitch_pid.reset_I();
        _last_wheel_speed_target = wheel_speed_target;
    } else {
        apply_integrator_reset_logic(pitch_rad);
    }

    // 内环：目标俯仰角 -> 平衡速度修正
    float pitch_pid_out = _ctrl_params->pitch_pid.update_all(pitch_target, pitch_rad, safe_dt);
    if (hold_integrator) {
        pitch_pid_out -= _ctrl_params->pitch_pid.get_i();
        _ctrl_params->pitch_pid.reset_I();
    }
    const float balance_speed = constrain_float(pitch_pid_out - pitch_rate_rad_s * _ctrl_params->pitch_kd_rate,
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
// @Field: SpdT: Filtered wheel speed target in rad/s
// @Field: AccZG: Earth-frame abs(a_z) normalized by gravity
// @Field: Air: Wheel-air inhibit flag (1 = treated as airborne)
// @Field: PitI: Pitch PID integrator value
// @Field: RfF: Filtered downward rangefinder reading in cm
void AP_Fly_Wheel_Leg_Backend::write_streaming_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().WriteStreaming("FWLD",
                                "TimeUS,Pitch,PitchT,CmdL,CmdR,FbL,FbR,SpdT,AccZG,Air,PitI,RfF",
                                "QffffffffBff",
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
                                (_ctrl_params != nullptr) ? _ctrl_params->pitch_pid.get_i() : 0.0f,
                                _down_rf_cm_filt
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
    const float speed_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
    if (wheel_speed_test_mode) {
        wheel_speed_target = 0.0f;
        wheel_speed_target_raw = 0.0f;
        _wheel_speed_target_lpf.reset(0.0f);
        _wheel_speed_target_slewed = 0.0f;
        pitch_target = 0.0f;
        const float test_speed_cmd = constrain_float(_frontend._wheel_test_speed_cmd.get(), -30.0f, 30.0f);
        wheel_speed_cmd_left = test_speed_cmd;
        wheel_speed_cmd_right = test_speed_cmd;
    } else {
        // 目标轮速平滑分两级：
        //   第一级：硬性斜率限幅（SPD_ACC，单位 rad/s^2）。即使杆量瞬间到底，
        //           送入第二级的中间量 _wheel_speed_target_slewed 也只能按 accel_max 线性爬升；
        //           这保证了速度环的 (target - actual) 有上界，pitch_target 不会因一步阶跃而顶到 ANG_LIM。
        //           accel_max <= 0 时退化为直通（保持旧行为）。
        //   第二级：一阶低通（SPD_HZ），对残余抖动进一步平滑。
        const float accel_max = (_ctrl_params != nullptr) ?
            MAX(0.0f, _ctrl_params->speed_target_accel_max.get()) : 0.0f;
        float target_in = wheel_speed_target_raw;
        if (accel_max > 0.0f && dt_s > 0.0f) {
            const float dv_max = accel_max * dt_s;
            const float delta = target_in - _wheel_speed_target_slewed;
            _wheel_speed_target_slewed += constrain_float(delta, -dv_max, dv_max);
            target_in = _wheel_speed_target_slewed;
        } else {
            _wheel_speed_target_slewed = target_in;
        }

        const float filt_hz = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->speed_target_filt_hz.get()) : 0.0f;
        if (filt_hz > 0.0f) {
            _wheel_speed_target_lpf.set_cutoff_frequency(filt_hz);
            wheel_speed_target = _wheel_speed_target_lpf.apply(target_in, dt_s);
        } else {
            _wheel_speed_target_lpf.reset(target_in);
            wheel_speed_target = target_in;
        }
    }

    const bool flight_mode_active = (_frontend._master_mode == AP_Fly_Wheel_Leg::MasterMode_Flight);
    const bool balance_armed = _frontend._balance_armed;
    // ====== 下视测距读数（保持直接读 get_backend(0) 原始距离）======
    // 同时维护一个库内自洽的一阶低通 rf_cm_filt，用于触地/飞行高度判定。
    // 原始 _down_rf_cm 继续保留用于快速响应/调试。
    _down_rf_cm = 0;
    _down_rf_healthy = false;
    {
        RangeFinder &rangefinder = _frontend.get_rangefinder();
        const AP_RangeFinder_Backend *sensor = rangefinder.get_backend(0);
        if (sensor != nullptr) {
            const RangeFinder::Status rf_status = sensor->status();
            _down_rf_healthy = (rf_status == RangeFinder::Status::Good);
            if (rf_status == RangeFinder::Status::Good ||
                rf_status == RangeFinder::Status::OutOfRangeLow ||
                rf_status == RangeFinder::Status::OutOfRangeHigh) {
                _down_rf_cm = sensor->distance_cm();
            }
        }
    }
    {
        const float rf_lpf_hz = (_ctrl_params != nullptr) ?
            MAX(0.0f, _ctrl_params->rf_lpf_hz.get()) : 0.0f;
        if (_down_rf_healthy) {
            if (rf_lpf_hz > 0.0f) {
                _rf_lpf.set_cutoff_frequency(rf_lpf_hz);
                _down_rf_cm_filt = _rf_lpf.apply((float)_down_rf_cm, dt_s);
            } else {
                _rf_lpf.reset((float)_down_rf_cm);
                _down_rf_cm_filt = (float)_down_rf_cm;
            }
        } else {
            // 测距不健康时视为“未知高度”，滤波器复位，避免回到健康时跳变。
            _rf_lpf.reset(0.0f);
            _down_rf_cm_filt = 0.0f;
        }
    }

    const float flight_rf_limit_cm = (_ctrl_params != nullptr) ?
        MAX(0.0f, _ctrl_params->flight_balance_rf_cm.get()) : 20.0f;
    // 飞行档"禁轮"门：测距不健康 / 高度超过 FL_RF_CM 上限。
    //   地面静止时 rf 远小于阈值，flight_range_blocked==false，PID 正常工作，
    //   解锁瞬间不会因此失去自平衡。
    //   "先旋翼停转再启轮子"的时序不在此门实现，而是由 _wheel_air_inhibit 在触地后
    //   延迟到 _motors.armed()==false 再清零来保证（见 update_wheel_air_state()）。
    const bool flight_range_blocked = flight_mode_active &&
                                      (!_down_rf_healthy ||
                                       (_down_rf_cm_filt > flight_rf_limit_cm));
    // ====== 积分冻结策略 ======
    // 飞行档下冻结 I 项的条件：
    //   (1) _wheel_air_inhibit == true，即已判定离地锁存
    //   (2) 刚触地后仍处在 TD_I_MS 的 grace 窗口内
    // 地面档（AUTO）始终放开积分，依赖 PID 正常累积纠正稳态误差。
    const uint32_t td_i_hold_ms = (_ctrl_params != nullptr) ?
        (uint32_t)MAX(0, (int)_ctrl_params->touchdown_integrator_hold_ms.get()) : 3000U;
    const bool in_touchdown_grace = (_last_touchdown_ms != 0U) &&
                                    ((now_ms - _last_touchdown_ms) < td_i_hold_ms);
    const bool hold_integrator = flight_mode_active &&
                                 (_wheel_air_inhibit || in_touchdown_grace);
    if (!wheel_speed_test_mode && !flight_range_blocked) {
        // 仿真调试阶段不做大俯仰角停控，保持控制器持续输出，便于观察闭环行为。
        dualPIDBalance(pitch, pitch_rate, yaw_rate, wheel_speed, dt_s,
                       hold_integrator,
                       wheel_speed_cmd_left, wheel_speed_cmd_right);
    }
    update_wheel_air_state(dt_s, balance_armed, wheel_balance_flight_mode, flight_mode_active,
                           wheel_speed_cmd_left, wheel_speed_cmd_right);
    const bool wheel_air_inhibit = wheel_balance_flight_mode && _wheel_air_inhibit;

    // reset_controllers() 内部已清零 wheel_speed_target / pitch_target，
    // 这里只需要额外把本拍的局部轮速命令一起清零。
    if (!balance_armed || wheel_air_inhibit || flight_range_blocked) {
        reset_controllers();
        wheel_speed_cmd_left = 0.0f;
        wheel_speed_cmd_right = 0.0f;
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
                                      !wheel_air_inhibit &&
                                      !flight_range_blocked;

    // 左右轮方向参数用于统一“正轮速 = 机体前进”的符号约定。
    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();
    const float left_motor_speed_cmd = wheel_output_enabled ? (_left_wheel_speed_cmd * (float)tire_l_dir) : 0.0f;
    const float right_motor_speed_cmd = wheel_output_enabled ? (_right_wheel_speed_cmd * (float)tire_r_dir) : 0.0f;

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr) {
        if (!wheel_output_enabled) {
            _damiao_can->stop();
        } else {
            _damiao_can->send_speed(left_motor_speed_cmd, right_motor_speed_cmd);
        }
    } else
#endif
    {
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_l,
                                     speed_to_pwm(left_motor_speed_cmd, speed_limit));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_tire_r,
                                     speed_to_pwm(right_motor_speed_cmd, speed_limit));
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
