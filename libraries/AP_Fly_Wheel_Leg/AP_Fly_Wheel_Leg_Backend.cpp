#include "AP_Fly_Wheel_Leg_Backend.h"
#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_Arming/AP_Arming.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

namespace {

constexpr float    FWL_SPEED_LOOP_PERIOD_S   = 0.01f;  // 速度外环 100Hz
constexpr uint32_t FWL_STREAM_LOG_PERIOD_US  = 20000U; // FWLD 日志 50Hz，便于 MP 绘图
constexpr float    FWL_AIRBORNE_Z_G_MAX      = 0.30f;  // 绝对 Z 向比力小于该值，视为接近失重
constexpr float    FWL_TOUCHDOWN_Z_G_TRIGGER = 1.10f;  // 落地瞬间冲击峰值阈值

} // namespace

// ================= 构造函数 =================
// 仿照 AP_QuadRuped_Backend 的构造签名：frontend / state / ahrs / motors
AP_Fly_Wheel_Leg_Backend::AP_Fly_Wheel_Leg_Backend(
    AP_Fly_Wheel_Leg&                      frontend,
    AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& state,
    AP_AHRS_View&                          ahrs,
    AP_Motors&                             motors)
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
    , _speed_error_last(0.0f)
    , _speed_error_integral(0.0f)
    , _pitch_error_last(0.0f)
    , _pitch_error_integral(0.0f)
    , _wheel_airborne_inhibit(false)
    , _last_touchdown_ms(0U)
    , _speed_pid_saturated_last(false)
    , _pitch_pid_saturated_last(false)
    , _dbg_last_status_ms(0U)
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
    _damiao_can = NEW_NOTHROW AP_Fly_Wheel_Leg_DamiaoCAN(_frontend._damiao_params);
    if (_damiao_can != nullptr) {
        _damiao_can->begin();
        hal.console->printf("[FWL] DamiaoCAN begin lid=%d rid=%d\n",
                            (int)_frontend._damiao_params.left_id.get(),
                            (int)_frontend._damiao_params.right_id.get());
    } else {
        hal.console->printf("[FWL] Failed to allocate Damiao CAN driver\n");
        return false;
    }
#else
    hal.console->printf("[FWL] Damiao CAN driver unavailable on this board\n");
    return false;
#endif
    const uint32_t now_ms = AP_HAL::millis();
    const uint64_t now_us = AP_HAL::micros64();
    initialised           = true;
    _last_stream_log_us   = now_us;
    _state.last_time_us   = now_us;
    // 开机即视为"刚触地"，给一段 TD_I_MS 的积分冻结窗口，避免启动瞬态把 I 项打爆
    _last_touchdown_ms = now_ms;
    // 注意：这里不再调用 reset_controllers()。
    // init() 阶段 _ctrl_params 仍为 nullptr，调用只会清空已在构造初始化列表里置 0 的浮点成员；
    // 真正复位（含两个 AC_PID 的 I 项 / filter）发生在紧随其后的 set_params() 里。
    return true;
}

void AP_Fly_Wheel_Leg_Backend::reset_controllers()
{
    _speed_loop_accum_s      = 0.0f;
    wheel_speed_target       = 0.0f;
    wheel_speed_target_raw   = 0.0f;
    _last_wheel_speed_target = wheel_speed_target;
    _wheel_speed_target_lpf.reset(0.0f);
    _wheel_speed_target_slewed = 0.0f;
    _left_wheel_speed_body     = 0.0f;
    _right_wheel_speed_body    = 0.0f;
    _left_wheel_speed_cmd      = 0.0f;
    _right_wheel_speed_cmd     = 0.0f;
    // 注意：_down_rf_cm / _down_rf_healthy / _down_rf_cm_filt / _rf_lpf 属于传感器测量状态，
    // 每拍在 update() 开头会重新读取和滤波，不归 reset_controllers() 管；
    // 这里一并清掉会让 1Hz 调试打印永远显示 rfok=0、FWLD 里的 RfF 恒为 0，以及 LPF 反复复位。
    pitch_target              = 0.0f;
    _speed_pid_saturated_last = false;
    _pitch_pid_saturated_last = false;
    if (_ctrl_params != nullptr) {
        _ctrl_params->speed_pid.reset_I();
        _ctrl_params->speed_pid.reset_filter();
        _ctrl_params->pitch_pid.reset_I();
        _ctrl_params->pitch_pid.reset_filter();
    }
}

void AP_Fly_Wheel_Leg_Backend::inhibit_rotor_outputs()
{
    _motors.set_throttle(0.0f);
    _motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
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
float AP_Fly_Wheel_Leg_Backend::compute_open_loop_turn_speed() const
{
    // 当前阶段先不做偏航角速度闭环。
    // turn_command 已经是偏航通道直接映射出来的最终差速速度指令，
    // 这里只保留死区处理，避免中位附近轻微抖动造成转向。
    const float yaw_cmd_deadband = radians(1.0f);
    float       yaw_cmd          = turn_command;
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

    const float pitch_limit_rad       = get_pitch_limit_rad();
    const bool  speed_target_reversed = (wheel_speed_target * _last_wheel_speed_target) < 0.0f;
    const bool  pitch_over_limit      = fabsf(pitch_rad) >= pitch_limit_rad;

    // 只在“目标速度反向切换”或“实际俯仰已经超过允许极限”时同时清两个环的 I：
    // 避免正常前进时 I 项被过早打掉，以及避免 pitch_target 因速度环输出较大过早触发误清。
    if (speed_target_reversed || pitch_over_limit) {
        _ctrl_params->speed_pid.reset_I();
        _ctrl_params->pitch_pid.reset_I();
    }

    _last_wheel_speed_target = wheel_speed_target;
}

void AP_Fly_Wheel_Leg_Backend::reset_wheel_air_state()
{
    _wheel_airborne_inhibit = false;
}

void AP_Fly_Wheel_Leg_Backend::update_wheel_air_state(bool wheel_control_enabled, bool wheel_flight_mode,
                                                      bool flight_mode_active)
{
    const Vector3f& accel_ef = _ahrs.get_accel_ef();
    _accel_z_ef_g            = fabsf(accel_ef.z) / GRAVITY_MSS;

    if (!wheel_control_enabled || !wheel_flight_mode) {
        reset_wheel_air_state();
        return;
    }

    if (_ctrl_params != nullptr && _ctrl_params->airborne_detect_enable.get() <= 0) {
        reset_wheel_air_state();
        return;
    }

    const float airborne_z_g_max      = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->airborne_z_g_max.get()) : FWL_AIRBORNE_Z_G_MAX;
    const float touchdown_z_g_trigger = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->touchdown_z_g_trigger.get()) : FWL_TOUCHDOWN_Z_G_TRIGGER;
    // 触地高度阈值复用 FL_RF_CM（同时也是 Flight 档轮子允许输出的高度上限）
    const float touchdown_rf_cm     = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->touchdown_rf_cm.get()) : 20.0f;
    const float touchdown_az_up_ms2 = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->touchdown_az_up_ms2.get()) : 15.0f;

    // 触地证据两项（均要求测距健康，保证"真的靠近地面"）：
    //   rf_says_low       : 滤后高度 < FL_RF_CM。
    //   az_up_hard_impact : NED 下真正触地会把机身向上狠推，accel_ef.z 会比 -g 更负。
    const bool rf_says_low       = _down_rf_healthy && (_down_rf_cm_filt < touchdown_rf_cm);
    const bool az_up_hard_impact = (accel_ef.z < -touchdown_az_up_ms2);

    const uint32_t now_ms_dbg = AP_HAL::millis();

    if (!_wheel_airborne_inhibit) {
        // 离地锁存使用下视测距高度 + Z 向加速度：
        //   Flight 档 && 测距健康 && 滤后高度 > AIR_CM（默认 60cm）
        //   && Z 向比力已脱离接近失重区间。
        // 这里使用 AIR_CM 而非 FL_RF_CM，形成明显高度迟滞，避免地面起桨抖动误锁存。
        // 触地恢复再使用测距高度 + Z 向加速度冲击共同确认。
        const float airborne_rf_cm   = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->airborne_latch_rf_cm.get()) : 60.0f;
        const bool  rf_says_airborne = flight_mode_active && _down_rf_healthy && (_down_rf_cm_filt > airborne_rf_cm);
        const bool  accel_supported  = _accel_z_ef_g > airborne_z_g_max;

        if (rf_says_airborne && accel_supported) {
            _wheel_airborne_inhibit = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "[FWL] AIRBORNE LATCH: rf=%.1f>%.0f azG=%.2f>%.2f rfOK=%d",
                          (double)_down_rf_cm_filt,
                          (double)airborne_rf_cm,
                          (double)_accel_z_ef_g,
                          (double)airborne_z_g_max,
                          (int)_down_rf_healthy);
        } else if ((now_ms_dbg - _dbg_last_status_ms) >= 2000U) {
            // 未锁存状态下 0.5Hz 播报一次：当前为什么还没进入"空中"判定
            _dbg_last_status_ms = now_ms_dbg;
            GCS_SEND_TEXT(MAV_SEVERITY_DEBUG,
                          "[FWL] NoLatch: fly=%d rfOK=%d rf=%.1f/%.0f azG=%.2f/%.2f",
                          (int)flight_mode_active,
                          (int)_down_rf_healthy,
                          (double)_down_rf_cm_filt,
                          (double)airborne_rf_cm,
                          (double)_accel_z_ef_g,
                          (double)airborne_z_g_max);
        }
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
                      (double)_accel_z_ef_g,
                      (double)touchdown_z_g_trigger,
                      (double)accel_ef.z,
                      (double)(-touchdown_az_up_ms2),
                      (double)_down_rf_cm_filt,
                      (double)touchdown_rf_cm,
                      (int)_down_rf_healthy,
                      (int)flight_mode_active);
    }

    const bool az_hard_impact = (_accel_z_ef_g >= touchdown_z_g_trigger) || az_up_hard_impact;
    if (az_hard_impact && rf_says_low) {
        const char* impact_src = (_accel_z_ef_g >= touchdown_z_g_trigger) ? "MAG" : "DIR";
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE,
                      "[FWL] TOUCHDOWN %s: azG=%.2f azEF=%.1f rf=%.1f fly=%d",
                      impact_src,
                      (double)_accel_z_ef_g,
                      (double)accel_ef.z,
                      (double)_down_rf_cm_filt,
                      (int)flight_mode_active);
        if (flight_mode_active) {
            force_disarm_on_touchdown();
        }
        reset_wheel_air_state();
        reset_controllers();
        _last_touchdown_ms = AP_HAL::millis();
    }
}

// ================== 触地紧急强制上锁旋翼 ==================
// 调用 AP_Arming::disarm(Method::TERMINATION, do_disarm_checks=false) 等价于 GCS force-disarm (21196)：
//   - TERMINATION 语义 = 紧急飞行终止，check_forced_logging() 归"异常下电"保留长日志便于事后追溯；
//   - do_disarm_checks=false 跳过 Copter 派生类的 !ap.land_complete 等前置检查，
//     保证即便旋翼还在转、land_complete 还未置位也能立即切断。
// 该函数只应在 Flight 档已确认触地路径里调用，调用方已做 flight_mode_active 判断。
void AP_Fly_Wheel_Leg_Backend::force_disarm_on_touchdown()
{
    AP_Arming* arming = AP_Arming::get_singleton();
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
                  "[FWL] disarm(TERMINATION,force) ret=%d",
                  (int)ok);
}

// ================== 双环 PID 平衡控制 ==================
void AP_Fly_Wheel_Leg_Backend::update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
                                                         float wheel_speed_rad_s,
                                                         float dt_s, bool hold_integrator,
                                                         float& left_speed_cmd, float& right_speed_cmd)
{
    // 姿态/速度量定义：
    // pitch_rad:
    //   机体俯仰角，来自 AHRS.pitch，单位 rad。正方向与 ArduPilot 机体系定义一致。
    // pitch_rate_rad_s:
    //   机体俯仰角速度，来自 gyro.y，单位 rad/s。
    // wheel_speed_rad_s:
    //   左右轮速换算到“机体前进方向”后的平均角速度，单位 rad/s。
    // dt_s:
    //   控制周期，单位 s。
    // left_speed_cmd / right_speed_cmd:
    //   平衡器输出给左右轮的目标速度命令，单位 rad/s。
    const float speed_limit     = MAX(0.01f, _frontend._damiao_params.vel_max.get());
    const float pitch_limit_rad = get_pitch_limit_rad();
    const float safe_dt         = MAX(dt_s, 1.0e-3f);

    if (_ctrl_params == nullptr) {
        left_speed_cmd  = 0.0f;
        right_speed_cmd = 0.0f;
        return;
    }

    // 积分冻结预处理：
    // hold_integrator==true 时先把两个环的 I 项强制清零；
    // 紧随其后的 update_all 第 4 形参 limit 也传 true。
    // AC_PID::update_i 在 limit=true 且 _integrator==0 时不会再让 I 项累积
    // （仅允许 I 项朝 0 收缩，已为 0 时保持不动），
    // 等价于"完全冻结 I + 本帧仅输出 P+D"，无需再"先 update 再 -= get_i()"。
    // 该段前移到外环之前，使切换瞬间外环本帧也用干净的 I 起算。
    if (hold_integrator) {
        _ctrl_params->speed_pid.reset_I();
        _ctrl_params->pitch_pid.reset_I();
        _last_wheel_speed_target = wheel_speed_target;
    } else {
        apply_integrator_reset_logic(pitch_rad);
    }

    // 反 windup（条件性积分）：
    // 当上一帧 PID 未截幅输出已经触及外部限幅（外环 ANG_LIM / 内环 vel_max）时，
    // 本帧 limit=true 传给 update_all。AC_PID::update_i 在该模式下仅允许 I 项
    // 朝 0 收缩（误差与 I 异号才更新），从而避免饱和期间 I 项失控积累。
    // hold_integrator 与饱和标志取或，二者任一成立即冻结 I 增长。
    const bool speed_pid_limit_now = hold_integrator || _speed_pid_saturated_last;
    const bool pitch_pid_limit_now = hold_integrator || _pitch_pid_saturated_last;

    // 外环：目标轮速 -> 目标俯仰角
    _speed_loop_accum_s = MIN(_speed_loop_accum_s + safe_dt, 0.1f);
    if (_speed_loop_accum_s >= FWL_SPEED_LOOP_PERIOD_S) {
        float       speed_error   = wheel_speed_target - wheel_speed_rad_s;
        // const float speed_pid_out = _ctrl_params->speed_pid.update_all(wheel_speed_target,
        //                                                                wheel_speed_rad_s,
        //                                                                _speed_loop_accum_s,
        //                                                                speed_pid_limit_now);
        const float speed_kp = _ctrl_params->speed_pid.kP().get();
        const float speed_kd = _ctrl_params->speed_pid.kD().get();
        const float speed_ki = _ctrl_params->speed_pid.kI().get();
        const float speed_error_derivative = (speed_error - _speed_error_last) / _speed_loop_accum_s;

        if (hold_integrator) {
            _speed_error_integral = 0.0f;
        } else if (!speed_pid_limit_now) {
            _speed_error_integral += speed_error * _speed_loop_accum_s;
            // 让 I 项的独立贡献不超过最终俯仰限幅，避免积分长期累积后一次性打满输出。
            const float integral_limit = (speed_ki > 1.0e-6f) ? (pitch_limit_rad / speed_ki) : 0.0f;
            _speed_error_integral      = constrain_float(_speed_error_integral,
                                                    -integral_limit,
                                                    integral_limit);
        }

        const float speed_pid_out = speed_kp * speed_error + speed_ki * _speed_error_integral + speed_kd * speed_error_derivative;
        _speed_error_last         = speed_error;

        // 这里显式取反号：正的前进速度目标需要对应机体前倾，而 AHRS 的正俯仰角定义为机头上仰。
        // 因此前进目标速度与目标俯仰角在当前坐标定义下天然反号。
        pitch_target = constrain_float(-speed_pid_out,
                                       -pitch_limit_rad,
                                       pitch_limit_rad);
        // 饱和判据：未截幅 PID 输出绝对值是否达到 pitch_limit_rad（即 pitch_target 是否被截）。
        _speed_pid_saturated_last = (fabsf(speed_pid_out) >= pitch_limit_rad);
        _speed_loop_accum_s       = 0.0f;
    }

    // 内环：目标俯仰角 -> 平衡速度修正
    const float pitch_error            = pitch_target - pitch_rad;
    const float pitch_error_derivative = (pitch_error - _pitch_error_last) / safe_dt;
    const float pitch_kp               = _ctrl_params->pitch_pid.kP().get();
    const float pitch_ki               = _ctrl_params->pitch_pid.kI().get();
    const float pitch_kd               = _ctrl_params->pitch_pid.kD().get();
    const float pitch_imax             = fabsf(_ctrl_params->pitch_pid.imax());

    if (hold_integrator) {
        _pitch_error_integral = 0.0f;
    } else if (!pitch_pid_limit_now || ((_pitch_error_integral > 0.0f) && (pitch_error < 0.0f)) ||
               ((_pitch_error_integral < 0.0f) && (pitch_error > 0.0f))) {
        _pitch_error_integral += pitch_error * pitch_ki * safe_dt;
        _pitch_error_integral = constrain_float(_pitch_error_integral,
                                                -pitch_imax,
                                                pitch_imax);
    }

    const float pitch_pid_out = pitch_kp * pitch_error + _pitch_error_integral + pitch_kd * pitch_error_derivative;
    _pitch_error_last         = pitch_error;
    // balance_speed_unclamped = "PID 输出 + 微分前馈"在 constrain_float 之前的真实期望，
    // 用它与 ±speed_limit 比较来判定本帧内环是否被电机物理上限截断。
    const float balance_speed_unclamped = pitch_pid_out - pitch_rate_rad_s * _ctrl_params->pitch_kd_rate;
    const float balance_speed           = constrain_float(balance_speed_unclamped,
                                                -speed_limit,
                                                speed_limit);
    _pitch_pid_saturated_last           = (fabsf(balance_speed_unclamped) >= speed_limit);

    const float turn_speed = constrain_float(compute_open_loop_turn_speed(), -speed_limit, speed_limit);
    left_speed_cmd         = constrain_float(balance_speed + turn_speed, -speed_limit, speed_limit);
    right_speed_cmd        = constrain_float(balance_speed - turn_speed, -speed_limit, speed_limit);
}

float AP_Fly_Wheel_Leg_Backend::get_body_wheel_speed()
{
    float   wheel_speed_sum = 0.0f;
    uint8_t wheel_count     = 0;

    const int8_t tire_l_dir = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir = _frontend._sys_params.TIRE_R_DIR.get();

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can != nullptr) {
        // 原始达妙反馈轮速乘方向参数，使“正轮速”统一表示机体前进。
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

void AP_Fly_Wheel_Leg_Backend::write_leg_pwm_outputs()
{
    // 直接 PWM 主动杆控制：
    // 1. 前端输入的是“基准 PWM 命令”，不再经过五连杆逆解。
    // 2. 1500us 视为主动杆几何中位。
    // 3. 同侧前后主动杆在机械上镜像安装，因此仍保持后杆 +u、前杆 -u 的对称输出。
    const uint16_t pwm_min          = get_leg_pwm_min();
    const uint16_t pwm_max          = get_leg_pwm_max();
    const float    right_center_pwm = FWL_PWM_MIDDLE + _frontend._sys_params.SERVO_R_OFS.get();
    const float    left_center_pwm  = FWL_PWM_MIDDLE + _frontend._sys_params.SERVO_L_OFS.get();

    const float base_pwm_cmd = constrain_float(_frontend._leg_base_pwm_cmd_us, 1400, 1800);
    // 将用户输入的绝对 PWM 转成相对 1500us 的对称量。
    const float base_signed_pwm = base_pwm_cmd - FWL_PWM_MIDDLE;

    const float right_delta   = (float)_frontend._sys_params.SERVO_R_DIR.get() * base_signed_pwm;
    const float left_delta    = (float)_frontend._sys_params.SERVO_L_DIR.get() * base_signed_pwm;
    const auto  clamp_leg_pwm = [pwm_min, pwm_max](float pwm) {
        return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
    };

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, clamp_leg_pwm(right_center_pwm + right_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, clamp_leg_pwm(left_center_pwm + left_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, clamp_leg_pwm(left_center_pwm - left_delta));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, clamp_leg_pwm(right_center_pwm - right_delta));
}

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
void AP_Fly_Wheel_Leg_Backend::write_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().Write("FWLD",
                       "TimeUS,Pitch,PitchT,CmdL,CmdR,FbL,FbR,SpdT",
                       "Qfffffffff",
                       now_us,
                       pitch,
                       pitch_target,
                       _left_wheel_speed_cmd,
                       _right_wheel_speed_cmd,
                       _left_wheel_speed_body,
                       _right_wheel_speed_body,
                       wheel_speed_target);
#else
    (void)now_us;
#endif
}

float AP_Fly_Wheel_Leg_Backend::update_dt(uint64_t now_us)
{
    float dt_s = 0.01f;
    if (_state.last_time_us != 0U) {
        dt_s = constrain_float((now_us - _state.last_time_us) * 1.0e-6f, 0.001f, 0.05f);
    }
    _state.last_time_us = now_us;
    return dt_s;
}

void AP_Fly_Wheel_Leg_Backend::get_attitude_and_wheel_feedback()
{
    // AHRS 机体系定义：
    // gyro.x / gyro.y / gyro.z 分别对应滚转、俯仰、偏航角速度，单位 rad/s。
    // 这里平衡器只使用 pitch / pitch_rate。
    const Vector3f& gyro_rad = _ahrs.get_gyro();
    pitch                    = radians(_ahrs.pitch);
    pitch_rate               = radians(gyro_rad.y);
    wheel_speed              = get_body_wheel_speed();
}

void AP_Fly_Wheel_Leg_Backend::update_wheel_speed_target(float dt_s, bool wheel_speed_test_mode,
                                                         float& left_speed_cmd,
                                                         float& right_speed_cmd)
{
    if (wheel_speed_test_mode) {
        wheel_speed_target     = 0.0f;
        wheel_speed_target_raw = 0.0f;
        _wheel_speed_target_lpf.reset(0.0f);
        _wheel_speed_target_slewed = 0.0f;
        pitch_target               = 0.0f;
        const float test_speed_cmd = constrain_float(_frontend._wheel_test_speed_cmd.get(), -30.0f, 30.0f);
        left_speed_cmd             = test_speed_cmd;
        right_speed_cmd            = test_speed_cmd;
        return;
    }

    // 目标轮速平滑分两级：
    //   1. SPD_ACC 硬性斜率限幅，给速度环误差设置上界；
    //   2. SPD_HZ 一阶低通，对残余抖动继续平滑。
    const float accel_max = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->speed_target_accel_max.get()) : 0.0f;
    float       target_in = wheel_speed_target_raw;
    if (accel_max > 0.0f && dt_s > 0.0f) {
        const float dv_max = accel_max * dt_s;
        const float delta  = target_in - _wheel_speed_target_slewed;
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

void AP_Fly_Wheel_Leg_Backend::update_downward_rangefinder(float dt_s)
{
    // 保持直接读 get_backend(0) 原始距离，同时维护库内自洽的一阶低通高度。
    _down_rf_cm      = 0;
    _down_rf_healthy = false;

    RangeFinder&                  rangefinder = _frontend.get_rangefinder();
    const AP_RangeFinder_Backend* sensor      = rangefinder.get_backend(0);
    if (sensor != nullptr) {
        const RangeFinder::Status rf_status = sensor->status();
        _down_rf_healthy                    = (rf_status == RangeFinder::Status::Good);
        if (rf_status == RangeFinder::Status::Good || rf_status == RangeFinder::Status::OutOfRangeLow || rf_status == RangeFinder::Status::OutOfRangeHigh) {
            _down_rf_cm = sensor->distance_cm();
        }
    }

    const float rf_lpf_hz = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->rf_lpf_hz.get()) : 0.0f;
    if (_down_rf_healthy) {
        if (rf_lpf_hz > 0.0f) {
            _rf_lpf.set_cutoff_frequency(rf_lpf_hz);
            _down_rf_cm_filt = _rf_lpf.apply((float)_down_rf_cm, dt_s);
        } else {
            _rf_lpf.reset((float)_down_rf_cm);
            _down_rf_cm_filt = (float)_down_rf_cm;
        }
    } else {
        // 测距不健康时视为未知高度，滤波器复位，避免回到健康时跳变。
        _rf_lpf.reset(0.0f);
        _down_rf_cm_filt = 0.0f;
    }
}

bool AP_Fly_Wheel_Leg_Backend::is_flight_range_blocked(bool flight_mode_active) const
{
    const float flight_rf_limit_cm = (_ctrl_params != nullptr) ? MAX(0.0f, _ctrl_params->touchdown_rf_cm.get()) : 20.0f;
    // 飞行档禁轮门：测距不健康 / 高度超过 FL_RF_CM 上限。
    return flight_mode_active && (!_down_rf_healthy || (_down_rf_cm_filt > flight_rf_limit_cm));
}

bool AP_Fly_Wheel_Leg_Backend::should_hold_integrator(uint32_t now_ms, bool flight_mode_active) const
{
    // 飞行档下冻结 I 项：
    //   1. 已判定离地停轮锁存；
    //   2. 刚触地后仍处在 TD_I_MS 的 grace 窗口内。
    const uint32_t td_i_hold_ms       = (_ctrl_params != nullptr) ? (uint32_t)MAX(0, (int)_ctrl_params->touchdown_integrator_hold_ms.get()) : 3000U;
    const bool     in_touchdown_grace = (_last_touchdown_ms != 0U) && ((now_ms - _last_touchdown_ms) < td_i_hold_ms);
    return flight_mode_active && (_wheel_airborne_inhibit || in_touchdown_grace);
}

void AP_Fly_Wheel_Leg_Backend::apply_wheel_output_gates(bool   wheel_control_enabled,
                                                        bool   wheel_airborne_inhibit,
                                                        bool   flight_range_blocked,
                                                        float& left_speed_cmd,
                                                        float& right_speed_cmd)
{
    // reset_controllers() 内部已清零 wheel_speed_target / pitch_target，
    // 这里只需要额外把本拍的局部轮速命令一起清零。
    if (!wheel_control_enabled || wheel_airborne_inhibit || flight_range_blocked) {
        reset_controllers();
        left_speed_cmd  = 0.0f;
        right_speed_cmd = 0.0f;
    }
}

void AP_Fly_Wheel_Leg_Backend::constrain_and_store_wheel_commands(float& left_speed_cmd,
                                                                  float& right_speed_cmd)
{
    const float speed_limit = MAX(0.01f, _frontend._damiao_params.vel_max.get());
    left_speed_cmd          = constrain_float(left_speed_cmd, -speed_limit, speed_limit);
    right_speed_cmd         = constrain_float(right_speed_cmd, -speed_limit, speed_limit);
    _left_wheel_speed_cmd   = left_speed_cmd;
    _right_wheel_speed_cmd  = right_speed_cmd;
}

void AP_Fly_Wheel_Leg_Backend::send_wheel_outputs(bool wheel_output_enabled)
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can == nullptr) {
        return;
    }

    // 三段逻辑：
    // 1. STOP   低档：轮部完全关断，同时禁飞
    // 2. GROUND 中档：正常轮腿模式，可前进/后退/转向，同时禁飞
    // 3. FLIGHT 高档：零速自平衡，进入飞行后靠离地检测停轮，摇杆留给四旋翼
    if (!wheel_output_enabled) {
        _damiao_can->stop();
        return;
    }

    // 左右轮方向参数用于统一“正轮速 = 机体前进”的符号约定。
    const int8_t tire_l_dir            = _frontend._sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir            = _frontend._sys_params.TIRE_R_DIR.get();
    const float  left_motor_speed_cmd  = _left_wheel_speed_cmd * (float)tire_l_dir;
    const float  right_motor_speed_cmd = _right_wheel_speed_cmd * (float)tire_r_dir;
    _damiao_can->send_speed(left_motor_speed_cmd, right_motor_speed_cmd);
#else
    (void)wheel_output_enabled;
#endif
}

void AP_Fly_Wheel_Leg_Backend::update_rotor_outputs()
{
    // 只有高档允许四旋翼工作。低档/中档持续把旋翼期望状态压回 SHUT_DOWN，避免进入飞行输出。
    // 触地后的旋翼收油直接由 force_disarm_on_touchdown() 完成，不再维护 GROUND_IDLE 中间态。
    if (_frontend._wheel_control_mode != AP_Fly_Wheel_Leg::WheelControlMode_Flight) {
        inhibit_rotor_outputs();
    }
}

void AP_Fly_Wheel_Leg_Backend::write_log_if_needed(uint64_t now_us)
{
    if (now_us - _last_stream_log_us >= FWL_STREAM_LOG_PERIOD_US) {
        _last_stream_log_us = now_us;
        write_log(now_us);
    }
}

void AP_Fly_Wheel_Leg_Backend::update()
{
    if (!initialised) {
        return;
    }

    write_leg_pwm_outputs();

    const uint32_t now_ms = AP_HAL::millis();
    const uint64_t now_us = AP_HAL::micros64();
    const float    dt_s   = update_dt(now_us);

    get_attitude_and_wheel_feedback();

    const bool wheel_speed_test_mode = _frontend._wheel_speed_test_mode.get() > 0;
    float      wheel_speed_cmd_left  = 0.0f;
    float      wheel_speed_cmd_right = 0.0f;

    update_wheel_speed_target(dt_s, wheel_speed_test_mode, wheel_speed_cmd_left, wheel_speed_cmd_right);

    const bool flight_mode_active    = (_frontend._wheel_control_mode == AP_Fly_Wheel_Leg::WheelControlMode_Flight);
    const bool wheel_control_enabled = _frontend._wheel_control_enabled;

    update_downward_rangefinder(dt_s);

    const bool range_blocked   = is_flight_range_blocked(flight_mode_active);
    const bool hold_integrator = should_hold_integrator(now_ms, flight_mode_active);
    if (!wheel_speed_test_mode && !range_blocked) {
        // 当前不做大俯仰角停控，保持控制器持续输出，便于观察闭环行为。
        update_balance_controller(pitch, pitch_rate, wheel_speed, dt_s, hold_integrator, wheel_speed_cmd_left, wheel_speed_cmd_right);
    }

    update_wheel_air_state(wheel_control_enabled, flight_mode_active, flight_mode_active);
    const bool wheel_airborne_inhibit = flight_mode_active && _wheel_airborne_inhibit;
    const bool wheel_output_enabled   = wheel_control_enabled && !wheel_airborne_inhibit && !range_blocked;

    apply_wheel_output_gates(wheel_control_enabled, wheel_airborne_inhibit, range_blocked, wheel_speed_cmd_left, wheel_speed_cmd_right);
    constrain_and_store_wheel_commands(wheel_speed_cmd_left, wheel_speed_cmd_right);
    send_wheel_outputs(wheel_output_enabled);
    update_rotor_outputs();
    write_log_if_needed(now_us);
}

uint16_t AP_Fly_Wheel_Leg_Backend::get_leg_pwm_min() const
{
    if (_channel_params == nullptr) {
        return FWL_PWM_MIN;
    }
    const float pwm_min = _channel_params->pwm_min.get();
    return (pwm_min > 0.0f) ? (uint16_t)pwm_min : FWL_PWM_MIN;
}

uint16_t AP_Fly_Wheel_Leg_Backend::get_leg_pwm_max() const
{
    if (_channel_params == nullptr) {
        return FWL_PWM_MAX;
    }
    const float pwm_max = _channel_params->pwm_max.get();
    return (pwm_max > 0.0f) ? (uint16_t)pwm_max : FWL_PWM_MAX;
}
