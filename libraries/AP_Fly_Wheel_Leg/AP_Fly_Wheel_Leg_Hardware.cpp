// 飞轮腿控制器的实物平台实现。
// 负责达妙 CAN 轮电机、实物五连杆舵机输出和板载日志。

#include "AP_Fly_Wheel_Leg.h"

#if CONFIG_HAL_BOARD != HAL_BOARD_SITL

#include "AP_Fly_Wheel_Leg_DamiaoCAN.h"
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

namespace
{

constexpr uint16_t FWL_PWM_MIN               = 1000;
constexpr uint16_t FWL_PWM_MAX               = 2000;
constexpr uint16_t FWL_LEG_HEIGHT_DEFAULT    = 1600;
constexpr uint16_t FWL_LEG_HEIGHT_CH_MIN     = 1400;
constexpr uint16_t FWL_LEG_HEIGHT_CH_MAX     = 2000;
constexpr uint16_t FWL_LEG_HEIGHT_MIRROR_CTR = 1500;
constexpr uint16_t FWL_LEG_PWM_LOW_SIDE_CTR  = 1400;
constexpr uint16_t FWL_LEG_PWM_HIGH_SIDE_CTR = 1600;
// 低侧 lf+rb：1400~2000；高侧 lb+rf：1000~1600，关于 1500 镜像。
constexpr uint16_t FWL_LEG_PWM_LOW_SIDE_MIN  = 1400;
constexpr uint16_t FWL_LEG_PWM_LOW_SIDE_MAX  = 2000;
constexpr uint16_t FWL_LEG_PWM_HIGH_SIDE_MIN = 1000;
constexpr uint16_t FWL_LEG_PWM_HIGH_SIDE_MAX = 1600;
constexpr uint16_t FWL_RLFT_RC_MAP_MAX       = 1500;
// 轮电机故障条件持续该时长才判故障，覆盖解锁瞬间电机从失能到使能的过渡
constexpr uint32_t FWL_WHEEL_FAULT_DEBOUNCE_MS = 50;

} // namespace

uint16_t AP_Fly_Wheel_Leg::default_leg_height_pwm()
{
    return FWL_LEG_HEIGHT_DEFAULT;
}

bool AP_Fly_Wheel_Leg::init_platform()
{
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
    return true;
#else
    hal.console->printf("[FWL] Damiao CAN driver unavailable on this board\n");
    return false;
#endif
}

float AP_Fly_Wheel_Leg::update_yaw_turn_output(float dt_s)
{
    (void)dt_s;

    // 实物使用转向杆开环差速，不用航向角误差闭环。
    if (ground_rotor_yaw_hold_active()) {
        if (ground_jump_trajectory_mode() == 0) {
            // 最简跳跃：轮部转向始终不被屏蔽——空中轮子失能打杆无效果，
            // 落地后轮部自然恢复转向权。驾驶员打杆时旋翼航向锁目标跟随
            // 当前航向，不与轮部对抗；松杆后旋翼继续保持新航向。
            const float yaw_open_loop = get_radio_yaw_rate_target();
            if (!is_zero(yaw_open_loop)) {
                yaw_target = yaw;
            }
            _yaw_turn_output = yaw_open_loop;
            return _yaw_turn_output;
        }
        _yaw_turn_output = 0.0f;
        return _yaw_turn_output;
    }
    const float yaw_open_loop = get_radio_yaw_rate_target();
    yaw_target       = yaw;
    yaw_target_valid = false;
    _yaw_turn_output = yaw_open_loop;
    return _yaw_turn_output;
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
            _left_wheel_torque_nm  = (float)tire_l_dir * _damiao_can->get_torque(0);
            wheel_speed_sum += _left_wheel_speed_body;
            wheel_count++;
        } else {
            _left_wheel_speed_body = 0.0f;
            _left_wheel_torque_nm  = 0.0f;
        }
        if (_damiao_can->healthy(1)) {
            _right_wheel_speed_body = (float)tire_r_dir * _damiao_can->get_velocity(1);
            _right_wheel_torque_nm  = (float)tire_r_dir * _damiao_can->get_torque(1);
            wheel_speed_sum += _right_wheel_speed_body;
            wheel_count++;
        } else {
            _right_wheel_speed_body = 0.0f;
            _right_wheel_torque_nm  = 0.0f;
        }
    }
#endif

    return (wheel_count > 0) ? (wheel_speed_sum / (float)wheel_count) : 0.0f;
}

bool AP_Fly_Wheel_Leg::update_wheel_fault(bool wheel_control_enabled, uint32_t now_ms)
{
#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can == nullptr) {
        return false;
    }
    for (uint8_t i = 0; i < 2; i++) {
        _wheel_status[i]        = _damiao_can->get_status(i);
        _wheel_recover_count[i] = _damiao_can->recover_count(i);
    }
    const bool fault_condition = !_damiao_can->motor_ok(0) || !_damiao_can->motor_ok(1);

    if (!wheel_control_enabled || !fault_condition) {
        _wheel_fault_cond_ms = 0;
        if (_wheel_fault) {
            _wheel_fault = false;
            if (wheel_control_enabled) {
                // 恢复后按刚解锁处理：积分冻结 FWL_FLT_UNL_MS，控制器从零重新建立
                _last_unlock_ms = now_ms;
                GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "[FWL] wheel recovered rc=%u/%u",
                              (unsigned)_wheel_recover_count[0], (unsigned)_wheel_recover_count[1]);
            }
        }
        return false;
    }

    if (_wheel_fault_cond_ms == 0) {
        _wheel_fault_cond_ms = now_ms;
    }
    if (!_wheel_fault && now_ms - _wheel_fault_cond_ms >= FWL_WHEEL_FAULT_DEBOUNCE_MS) {
        _wheel_fault = true;
        // 状态码：FF=反馈超时 0=失能 8=过压 9=欠压 A=过流 B=MOS过温 C=线圈过温 D=通讯丢失 E=过载
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "[FWL] wheel fault L=%X R=%X",
                      (unsigned)_wheel_status[0], (unsigned)_wheel_status[1]);
    }
    return _wheel_fault;
#else
    (void)wheel_control_enabled;
    (void)now_ms;
    return false;
#endif
}

float AP_Fly_Wheel_Leg::get_radio_height_target() const
{
    const int8_t height_channel = _channel_params.height_channel.get();
    if (height_channel <= 0) {
        return default_leg_height_pwm();
    }

    const uint16_t height_pwm   = read_rc_pwm(height_channel, 0);
    if (height_pwm == 0) {
        return default_leg_height_pwm();
    }
    const float    height_pwm_f = constrain_float((float)height_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    return linear_interpolate((float)FWL_LEG_HEIGHT_CH_MIN,
                              (float)FWL_LEG_HEIGHT_CH_MAX,
                              height_pwm_f,
                              (float)FWL_PWM_MIN,
                              (float)FWL_PWM_MAX);
}

float AP_Fly_Wheel_Leg::get_radio_right_leg_lift_offset_pwm() const
{
    const int8_t lift_channel = _channel_params.right_leg_lift_channel.get();
    if (lift_channel <= 0) {
        return 0.0f;
    }

    const uint16_t lift_pwm   = read_rc_pwm(lift_channel, FWL_PWM_MAX);
    const float    lift_pwm_f = constrain_float((float)lift_pwm, (float)FWL_PWM_MIN, (float)FWL_PWM_MAX);
    // 遥控 1000~2000 线性映射到原先有效的 1000~1500，舵机输出行程不变。
    const float mapped_pwm = (float)FWL_PWM_MIN
                             + (lift_pwm_f - (float)FWL_PWM_MIN) * ((float)FWL_RLFT_RC_MAP_MAX - (float)FWL_PWM_MIN)
                             / ((float)FWL_PWM_MAX - (float)FWL_PWM_MIN);
    const int8_t lift_dir = (_ctrl_params.leg.right_lift_dir.get() < 0) ? -1 : 1;
    return (mapped_pwm - (float)FWL_LEG_HEIGHT_MIRROR_CTR) * (float)lift_dir;
}

void AP_Fly_Wheel_Leg::write_leg_pwm_outputs()
{
    // 实物直接 PWM 主动杆控制：高度通道给基准 PWM，方向和偏移用于机械校准。
    const float left_rear_center_pwm   = (float)FWL_LEG_PWM_HIGH_SIDE_CTR + _sys_params.SERVO_L_OFS.get();
    const float left_front_center_pwm  = (float)FWL_LEG_PWM_LOW_SIDE_CTR + _sys_params.SERVO_L_OFS.get();
    const float right_front_center_pwm = (float)FWL_LEG_PWM_HIGH_SIDE_CTR + _sys_params.SERVO_R_OFS.get();
    const auto clamp_low_side_pwm = [](float pwm) {
        return (uint16_t)constrain_float(pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX);
    };
    const auto clamp_high_side_pwm = [](float pwm) {
        return (uint16_t)constrain_float(pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX);
    };
    const auto clamp_right_leg_pwm = [](float pwm, float max_pwm, float leg_min_pwm, float leg_max_pwm) {
        const float cap = MIN(max_pwm, leg_max_pwm);
        return (uint16_t)constrain_float(pwm, leg_min_pwm, cap);
    };

    if (_wheel_control_mode == WheelControlMode_Flight) {
        _leg_height_target_pwm = (float)default_leg_height_pwm();
        _leg_balance_pwm         = 0.0f;
        _leg_pid_saturated_last  = false;
        const float left_lb_out  = (float)clamp_high_side_pwm(left_rear_center_pwm);
        const float left_lf_out  = (float)clamp_low_side_pwm(left_front_center_pwm);
        const float left_cap_pwm = MAX(left_lb_out, left_lf_out);
        _right_leg_lift_pwm      = get_radio_right_leg_lift_offset_pwm();
        const float rf_out_pwm   = right_front_center_pwm - _right_leg_lift_pwm;
        const float rb_out_pwm   = (float)(2U * FWL_LEG_HEIGHT_MIRROR_CTR) - right_front_center_pwm + _right_leg_lift_pwm;

        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, (uint16_t)(left_lb_out + _sys_params.SERVO_LB_OFS.get()));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, (uint16_t)(left_lf_out + _sys_params.SERVO_LF_OFS.get()));
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb,
                                     clamp_right_leg_pwm(rb_out_pwm, left_cap_pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX)
                                     + _sys_params.SERVO_RB_OFS.get());
        SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf,
                                     clamp_right_leg_pwm(rf_out_pwm, left_cap_pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX)
                                     + _sys_params.SERVO_RF_OFS.get());
        return;
    }

    // 手动 CH7 腿高加一阶低通（3Hz）和斜率限制（350us/s），消除拨杆/旋钮升降顿挫；
    // 跳跃状态机在 get_ground_jump_height_target 内部直接输出目标 PWM，不受此平滑拖慢。
    const float raw_radio_height = get_radio_height_target();
    if (!_leg_height_smooth_init) {
        _leg_height_lpf.reset(raw_radio_height);
        _leg_height_smooth_pwm  = raw_radio_height;
        _leg_height_smooth_init = true;
    } else {
        constexpr float FWL_LEG_HEIGHT_DT_S     = 0.0025f; // 400Hz 快循环
        constexpr float FWL_LEG_HEIGHT_LPF_HZ   = 3.0f;
        constexpr float FWL_LEG_HEIGHT_SLEW_UPS = 350.0f;
        _leg_height_lpf.set_cutoff_frequency(FWL_LEG_HEIGHT_LPF_HZ);
        const float filt_h = _leg_height_lpf.apply(raw_radio_height, FWL_LEG_HEIGHT_DT_S);
        const float max_dh = FWL_LEG_HEIGHT_SLEW_UPS * FWL_LEG_HEIGHT_DT_S;
        _leg_height_smooth_pwm += constrain_float(filt_h - _leg_height_smooth_pwm, -max_dh, max_dh);
    }
    const float  height_pwm_cmd = get_ground_jump_height_target(_leg_height_smooth_pwm);
    _leg_height_target_pwm      = height_pwm_cmd;
    const float  height_travel  = height_pwm_cmd - (float)FWL_LEG_PWM_LOW_SIDE_MIN;
    const int8_t servo_l_dir    = (_sys_params.SERVO_L_DIR.get() < 0) ? -1 : 1;
    const int8_t servo_r_dir    = (_sys_params.SERVO_R_DIR.get() < 0) ? -1 : 1;
    const auto low_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0)
        {
            return (float)FWL_LEG_PWM_LOW_SIDE_CTR + ofs + travel;
        }
        return (float)FWL_LEG_PWM_LOW_SIDE_MAX + ofs - travel;
    };
    const auto high_side_pwm_from_height = [](float travel, int8_t dir, float ofs) -> float {
        if (dir > 0)
        {
            return (float)FWL_LEG_PWM_HIGH_SIDE_CTR + ofs - travel;
        }
        return (float)FWL_LEG_PWM_HIGH_SIDE_MIN + ofs + travel;
    };

    const float left_height_travel  = height_travel + _roll_balance_pwm;
    const float right_height_travel = height_travel - _roll_balance_pwm;
    const float left_lb_base = high_side_pwm_from_height(left_height_travel, servo_l_dir, (float)_sys_params.SERVO_L_OFS.get());
    const float left_lf_base = low_side_pwm_from_height(left_height_travel, servo_l_dir, (float)_sys_params.SERVO_L_OFS.get());
    // 腿部 pitch 平衡在左右腿上反向叠加；高度仍保持前后主动杆镜像混控。
    const float lb_pwm       = left_lb_base + _leg_balance_pwm;
    const float lf_pwm       = left_lf_base + _leg_balance_pwm;
    const float left_lb_out  = constrain_float(lb_pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX);
    const float left_lf_out  = constrain_float(lf_pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX);

    // RLFT：在方向校正后的 rf(高侧)上减去 (RLFT-1500)，rb(低侧) 与 rf 关于 1500 镜像。
    // 右腿高度上限仅在叠加 _leg_balance_pwm 前约束 RLFT；若拿已加 _leg_balance_pwm 的左腿去卡右腿，
    // _leg_balance_pwm < 0 时 rb 会被错误截断到低值，导致右腿下蹲而非与左腿对称前后摆动。
    const float rf_base_pwm = high_side_pwm_from_height(right_height_travel, servo_r_dir, (float)_sys_params.SERVO_R_OFS.get());
    _right_leg_lift_pwm     = get_radio_right_leg_lift_offset_pwm();
    float rf_lift_pwm       = rf_base_pwm - _right_leg_lift_pwm;
    float rb_lift_pwm       = (float)(2U * FWL_LEG_HEIGHT_MIRROR_CTR) - rf_lift_pwm;
    if (!is_zero(_right_leg_lift_pwm)) {
        const float left_base_cap = MAX((float)clamp_high_side_pwm(left_lb_base),
                                        (float)clamp_low_side_pwm(left_lf_base));
        rf_lift_pwm = MIN(rf_lift_pwm, left_base_cap);
        rb_lift_pwm = MIN(rb_lift_pwm, left_base_cap);
    }
    const float rf_out_pwm  = constrain_float(rf_lift_pwm - _leg_balance_pwm, (float)FWL_LEG_PWM_HIGH_SIDE_MIN, (float)FWL_LEG_PWM_HIGH_SIDE_MAX);
    const float rb_out_pwm  = constrain_float(rb_lift_pwm - _leg_balance_pwm, (float)FWL_LEG_PWM_LOW_SIDE_MIN, (float)FWL_LEG_PWM_LOW_SIDE_MAX);

    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lb, (uint16_t)lrintf(left_lb_out + _sys_params.SERVO_LB_OFS.get()));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_lf, (uint16_t)lrintf(left_lf_out + _sys_params.SERVO_LF_OFS.get()));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rb, (uint16_t)lrintf(rb_out_pwm + _sys_params.SERVO_RB_OFS.get()));
    SRV_Channels::set_output_pwm(SRV_Channel::k_flywheel_leg_rf, (uint16_t)lrintf(rf_out_pwm + _sys_params.SERVO_RF_OFS.get()));
}

void AP_Fly_Wheel_Leg::send_wheel_outputs(bool wheel_output_enabled)
{
    const int8_t tire_l_dir            = _sys_params.TIRE_L_DIR.get();
    const int8_t tire_r_dir            = _sys_params.TIRE_R_DIR.get();
    const float  left_motor_speed_cmd  = _left_wheel_speed_cmd * (float)tire_l_dir;
    const float  right_motor_speed_cmd = _right_wheel_speed_cmd * (float)tire_r_dir;

#if HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_damiao_can == nullptr) {
        return;
    }

    if (!wheel_output_enabled) {
        _damiao_can->stop();
        return;
    }

    _damiao_can->send_speed(left_motor_speed_cmd, right_motor_speed_cmd);
#else
    (void)wheel_output_enabled;
#endif
}

void AP_Fly_Wheel_Leg::write_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    const bool     range_blocked   = flight_wheel_range_blocked();
    const uint32_t now_ms          = AP_HAL::millis();
    const bool     integrator_hold = flight_integrator_hold(now_ms) || unlock_integrator_hold(now_ms);
    AP::logger().Write("FWLS",
                       "TimeUS,XEn,PvT,PT,P,PE,VT,V,VE,VA,PCd,PtT,Pit,RtT,RtO,Rate",
                       "Qfffffffffffffff",
                       now_us,                              // FWLS.TimeUS：系统启动后的时间，单位 us
                       _xpos_loop_active ? 1.0f : 0.0f,      // FWLS.XEn：位置/速度闭环有效标志
                       _xpos_pilot_vel_target_m_s,           // FWLS.PvT：遥控杆前向目标速度，单位 m/s
                       _xpos_target_pos_m,                   // FWLS.PT：前向目标位置，单位 m
                       _xpos_pos_m,                          // FWLS.P：前向实际位置，单位 m
                       _xpos_pos_error_m,                    // FWLS.PE：前向位置误差，单位 m
                       _xpos_vel_target_m_s,                 // FWLS.VT：最终前向目标速度，单位 m/s
                       _xpos_forward_vel_m_s,                // FWLS.V：前向实际速度，单位 m/s
                       _xpos_vel_error_m_s,                  // FWLS.VE：前向速度误差，单位 m/s
                       _xpos_forward_accel_mss,              // FWLS.VA：前向实际加速度，单位 m/s/s
                       degrees(_xpos_pitch_cmd_rad),         // FWLS.PCd：速度环原始俯仰命令，单位 deg
                       degrees(pitch_target),                // FWLS.PtT：最终目标俯仰角，单位 deg
                       degrees(pitch),                       // FWLS.Pit：实际俯仰角，单位 deg
                       pitch_rate_target,                    // FWLS.RtT：目标俯仰角速度，单位 deg/s
                       _pitch_rate_p_term,                   // FWLS.RtO：俯仰角速度 PID 输出
                       degrees(pitch_rate));                 // FWLS.Rate：实际俯仰角速度，单位 deg/s
    AP::logger().Write("FWLA",
                       "TimeUS,PAbs,PLim,WG,RG,WRaw,WOut",
                       "Qffffff",
                       now_us,                                      // FWLA.TimeUS：系统启动后的时间，单位us
                       fabsf(degrees(pitch)),                        // FWLA.PAbs：实际俯仰角绝对值，单位deg
                       MAX(0.0f, _ctrl_params.assist_pitch.pitch_limit_deg.get()), // FWLA.PLim：旋翼增益达到1的俯仰角，单位deg
                       _wheel_pitch_gain,                            // FWLA.WG：轮部俯仰控制增益
                       _rotor_pitch_gain,                            // FWLA.RG：旋翼俯仰控制增益
                       _angle_output,                                // FWLA.WRaw：轮部增益调整前俯仰输出，单位rad/s
                       _wheel_pitch_output);                         // FWLA.WOut：轮部增益调整后俯仰输出，单位rad/s
    AP::logger().Write("FWLW",
                       "TimeUS,CmdL,CmdR,Mode,Rf,RfF,RfOK,AccZ,AzG,Air,RBlk,IHold",
                       "Qfffffffffff",
                       now_us,                               // FWLW.TimeUS：系统启动后的时间，单位 us
                       _left_wheel_speed_cmd,                // FWLW.CmdL：左轮速度命令，单位 rad/s
                       _right_wheel_speed_cmd,               // FWLW.CmdR：右轮速度命令，单位 rad/s
                       (float)_wheel_control_mode,           // FWLW.Mode：轮腿控制模式
                       (float)_down_rf_cm,                   // FWLW.Rf：原始下视测距值，单位 cm
                       _down_rf_cm_filt,                     // FWLW.RfF：滤波后的下视测距值，单位 cm
                       _down_rf_healthy ? 1.0f : 0.0f,       // FWLW.RfOK：下视测距有效标志
                       _accel_z_mss,                         // FWLW.AccZ：IMU 机体 Z 轴加速度，单位 m/s/s
                       _accel_z_ef_g,                        // FWLW.AzG：Z 轴加速度相对重力加速度的比值
                       _wheel_airborne_inhibit ? 1.0f : 0.0f,// FWLW.Air：轮子离地抑制锁存标志
                       range_blocked ? 1.0f : 0.0f,          // FWLW.RBlk：Flight 模式测距保护标志
                       integrator_hold ? 1.0f : 0.0f);       // FWLW.IHold：轮腿积分项冻结标志
    AP::logger().Write("FWLR",
                       "TimeUS,R1,R2,R3,R4,RS,L1,L2,L3,L4,LS,Scl",
                       "Qfffffffffff",
                       now_us,                               // FWLR.TimeUS：系统启动后的时间，单位 us
                       _rotor_thrust_raw[0],                 // FWLR.R1：1 号旋翼限制前归一化推力
                       _rotor_thrust_raw[1],                 // FWLR.R2：2 号旋翼限制前归一化推力
                       _rotor_thrust_raw[2],                 // FWLR.R3：3 号旋翼限制前归一化推力
                       _rotor_thrust_raw[3],                 // FWLR.R4：4 号旋翼限制前归一化推力
                       _rotor_thrust_sum_raw,                // FWLR.RS：限制前的总归一化推力
                       _rotor_thrust_limited[0],             // FWLR.L1：1 号旋翼限制后归一化推力
                       _rotor_thrust_limited[1],             // FWLR.L2：2 号旋翼限制后归一化推力
                       _rotor_thrust_limited[2],             // FWLR.L3：3 号旋翼限制后归一化推力
                       _rotor_thrust_limited[3],             // FWLR.L4：4 号旋翼限制后归一化推力
                       _rotor_thrust_sum_limited,            // FWLR.LS：限制后的总归一化推力
                       _rotor_thrust_scale);                 // FWLR.Scl：总推力缩放系数
#else
    (void)now_us;
#endif
}

#endif // CONFIG_HAL_BOARD != HAL_BOARD_SITL
