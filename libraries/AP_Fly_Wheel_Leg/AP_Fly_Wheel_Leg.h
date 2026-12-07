#pragma once

#include "AP_Fly_Wheel_Leg_Param.h"
#include "AP_Fly_Wheel_Leg_QP.h"
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Param/AP_Param.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <Filter/LowPassFilter.h>

extern const AP_HAL::HAL& hal;

class AP_Fly_Wheel_Leg_DamiaoCAN;

/**
 * @brief 飞轮腿平衡机器人主控制器类
 *
 * 负责管理飞轮腿平衡机器人的整体控制逻辑：
 * - 读取遥控器输入
 * - 调用双环 PID 平衡控制器
 * - 输出腿部舵机 PWM 和达妙 CAN 轮速命令
 * - 状态监控和调试
 */
class AP_Fly_Wheel_Leg
{
public:
    enum WheelControlMode : int8_t {
        WheelControlMode_Stop = 0,
        WheelControlMode_Ground,
        WheelControlMode_Flight,
    };

    enum class GroundJumpState : uint8_t {
        Idle = 0,
        Preload,
        Extend,
        Hold,
        Return,
    };

    // 后端状态结构体（仿照 AP_QuadRuped::QuadRuped_State）
    struct Fly_Wheel_Leg_State {
        uint64_t last_time_us;       // 上次更新时间戳，单位 us，用于高频控制周期 dt 计算
        uint64_t last_angle_loop_us; // 上次角度慢环更新时间戳
        uint64_t last_speed_loop_us; // 上次角度慢环更新时间戳
    };

    // 自动跳跃轨迹日志，X 沿起跳航向为正，Z 向上为正。
    struct GroundJumpLogData {
        float q;
        float target_pos_x_m;
        float actual_pos_x_m;
        float target_vel_x_m_s;
        float actual_vel_x_m_s;
        float target_accel_x_mss;
        float actual_accel_x_mss;
        float target_pos_z_m;
        float actual_pos_z_m;
        float target_vel_z_m_s;
        float actual_vel_z_m_s;
        float target_accel_z_mss;
        float actual_accel_z_mss;
        float throttle;
        float range_m;
    };

    struct QPBenchmarkStats {
        uint64_t last_report_us;
        uint32_t runs;
        uint32_t feasible_runs;
        uint32_t total_us;
        uint32_t max_us;
        uint32_t late_runs;
        uint32_t sequence;
        uint32_t histogram[64];
        AP_Fly_Wheel_Leg_QP::Output last_output;
    };

    // 构造函数
    AP_Fly_Wheel_Leg();

    // 析构函数
    ~AP_Fly_Wheel_Leg() = default;

    // 初始化函数 - 设置姿态传感器、电机控制接口和测距接口
    bool init(AP_AHRS_View& ahrs, AP_Motors& motors, RangeFinder& rangefinder);

    // 主更新循环 - 需要周期性调用
    void update();

    // Ground 档默认启用旋翼辅助，会让电机在地面进入推力输出状态，供 Copter 着陆检测识别该特殊工况。
    bool ground_rotor_assist_active() const
    {
        return _wheel_control_mode == WheelControlMode_Ground;
    }

    // 当前是否处于飞轮腿 Ground 档。
    bool ground_mode_active() const
    {
        return _wheel_control_mode == WheelControlMode_Ground;
    }

    // 访问旋翼辅助/跳跃专用姿态参数组。
    AP_Fly_Wheel_Leg_ATC_Params &ground_attitude_params()
    {
        return _ctrl_params.atc;
    }

    // Ground 档轮腿控制中：不按“在地面/未起飞”(land_complete) 惯例清零旋翼角速度环积分
    bool ground_preserve_rotor_integrator() const
    {
        return _wheel_control_mode == WheelControlMode_Ground && _wheel_control_enabled;
    }

    // 消费跳跃落地或安全退出时产生的旋翼角速度积分清零请求。
    bool consume_ground_jump_rotor_integrator_reset()
    {
        const bool reset_pending = _ground_jump_rotor_integrator_reset_pending;
        _ground_jump_rotor_integrator_reset_pending = false;
        return reset_pending;
    }

    // 消费 Ground 换向、归中或重新起步时产生的旋翼 pitch 积分清零请求。
    bool consume_ground_speed_rotor_pitch_integrator_reset()
    {
        const bool reset_pending = _ground_speed_rotor_pitch_integrator_reset_pending;
        _ground_speed_rotor_pitch_integrator_reset_pending = false;
        return reset_pending;
    }

    // Ground 档旋翼 yaw 速率输入保持为零；跳跃时使用锁存航向角闭环。
    float ground_rotor_yaw_rate_cd() const
    {
        return 0.0f;
    }

    // 轨迹模式：仅伸腿起跳阶段启用旋翼航向角闭环（空中由轨迹控制器锁航向）。
    // 最简跳跃（模式 0）：蹬腿和空中（Hold）全程启用航向角闭环，拨下开关进入待命才交还。
    bool ground_rotor_yaw_hold_active() const
    {
        if (_wheel_control_mode != WheelControlMode_Ground || !yaw_target_valid) {
            return false;
        }
        if (ground_jump_trajectory_mode() == 0) {
            return _ground_jump_state == GroundJumpState::Extend
                   || _ground_jump_state == GroundJumpState::Hold;
        }
        return _ground_jump_control_active
               && _ground_jump_state == GroundJumpState::Extend;
    }

    // Ground 档伸腿起跳时使用进入 Extend 瞬间锁存的航向角目标。
    float ground_rotor_yaw_target_cd() const
    {
        return degrees(yaw_target) * 100.0f;
    }

    // 正式起跳后由 Copter 原生位置控制器接管旋翼姿态和总油门。
    // 模式 0（最简跳跃）不做轨迹跟踪，永远不激活轨迹控制器。
    bool ground_jump_trajectory_active() const
    {
        return _wheel_control_mode == WheelControlMode_Ground
               && _ground_jump_control_active
               && ground_jump_trajectory_mode() != 0
               && (_ground_jump_state == GroundJumpState::Extend
                   || _ground_jump_state == GroundJumpState::Hold);
    }

    // 最简跳跃（模式 0）：蹬腿窗口内直接增大旋翼油门，无轨迹跟踪。
    bool ground_jump_simple_boost_active() const
    {
        return _wheel_control_mode == WheelControlMode_Ground
               && _ground_jump_control_active
               && _ground_jump_state == GroundJumpState::Extend
               && ground_jump_trajectory_mode() == 0;
    }

    // 预压瞬间锁存了第二组参数时返回 HGT2/DST2，否则返回第一组。
    float ground_jump_trajectory_distance_m() const
    {
        return _ground_jump_param_set2_latched ? _ctrl_params.jump.trajectory_distance2_m.get()
                                               : _ctrl_params.jump.trajectory_distance_m.get();
    }

    float ground_jump_trajectory_height_m() const
    {
        return MAX(0.0f, _ground_jump_param_set2_latched
                             ? _ctrl_params.jump.trajectory_height2_m.get()
                             : _ctrl_params.jump.trajectory_height_m.get());
    }

    // 伸腿弹射阶段时长（秒）；轨迹速度同步必须避开这段瞬态。
    float ground_jump_extend_s() const
    {
        return MAX(0, _ctrl_params.jump.extend_ms.get()) * 0.001f;
    }

    float ground_jump_throttle_ramp_down_s() const
    {
        return MAX(0.05f, _ctrl_params.jump.throttle_ramp_down_ms.get() * 0.001f);
    }

    float ground_jump_trajectory_accel_z_cmss() const
    {
        return constrain_float(_ctrl_params.jump.trajectory_accel_z_cmss.get(), 50.0f, 750.0f);
    }

    float ground_jump_throttle_ramp_trigger_descent_speed_cms() const
    {
        return constrain_float(_ctrl_params.jump.throttle_ramp_trigger_descent_speed_cms.get(), 0.0f, 100.0f);
    }

    int8_t ground_jump_trajectory_mode() const
    {
        return (int8_t)constrain_int16(_ctrl_params.jump.trajectory_mode.get(), 0, 3);
    }

    float ground_jump_surface_height_trigger_cm() const
    {
        return constrain_float(_ctrl_params.jump.surface_height_trigger_cm.get(), 2.0f, 200.0f);
    }

    // 表面事件确认后允许下降/刹车前需继续前飞的安全余量距离。
    float ground_jump_clearance_forward_cm() const
    {
        return constrain_float(_ctrl_params.jump.clearance_forward_cm.get(), 0.0f, 200.0f);
    }

    float ground_jump_touchdown_az_up_mss() const
    {
        return MAX(0.0f, _ctrl_params.flight.touchdown_az_up_ms2.get());
    }

    // 触地轮扭矩判据阈值；0=禁用该判据。
    float ground_jump_touchdown_torque_nm() const
    {
        return MAX(0.0f, _ctrl_params.jump.touchdown_torque_nm.get());
    }

    // 轮电机反馈扭矩（机体前进方向为正，N·m）；反馈不可用时保持 0。
    float left_wheel_torque_nm() const { return _left_wheel_torque_nm; }
    float right_wheel_torque_nm() const { return _right_wheel_torque_nm; }

    // QP 力控是否正在接管轮扭矩和旋翼推力/俯仰力矩输出。
    bool qp_force_control_engaged() const { return _qp_force_control_engaged; }

    bool get_downward_range_cm(float &range_cm) const
    {
        if (!_down_rf_healthy || !is_positive(_down_rf_cm_filt)) {
            return false;
        }
        range_cm = _down_rf_cm_filt;
        return true;
    }

    void set_ground_jump_log_data(const GroundJumpLogData &data)
    {
        _ground_jump_log_data = data;
        _ground_jump_log_valid = true;
    }

    void clear_ground_jump_log_data()
    {
        _ground_jump_log_valid = false;
    }

    // 油门平滑回落完成后结束跳跃，并请求统一清除轮腿和旋翼积分。
    void complete_ground_jump_trajectory();

    // 使用指定的EKF水平位置初始化Ground前向位置闭环目标。
    void set_forward_position_target_ne_m(const Vector2f &target_ne_m);

    // Ground 档旋翼油门输入映射：按 Stabilize 油门曲线输入，再由 FWL_AST_THR_MAX 限制最大辅助油门。
    float map_ground_rotor_throttle(float throttle_in);
    float ground_rotor_pitch_target_cd() const;

    // 参数表定义
    static const struct AP_Param::GroupInfo var_info[];

    // 硬件接口访问（供 Backend 使用）
    AP_AHRS_View& get_ahrs()
    {
        return *_ahrs;
    }
    AP_Motors&    get_motors()
    {
        return *_motors;
    }
    RangeFinder&  get_rangefinder()
    {
        return *_rangefinder;
    }

private:
    // 硬件接口
    AP_AHRS_View* _ahrs;        // 姿态航向参考系统
    AP_Motors*    _motors;      // 电机控制接口
    RangeFinder*  _rangefinder; // 测距接口

    // 控制周期状态
    Fly_Wheel_Leg_State _state;

    bool _wheel_control_enabled;
    WheelControlMode _wheel_control_mode;

    // 自平衡内部状态
    float    wheel_speed_request; // 遥控器原始目标轮速请求 (rad/s)
    float    wheel_speed_target;  // 经过斜率限制后的目标轮速 (rad/s)
    float    wheel_speed_target_accel; // 斜率限制后目标轮速的变化率 (rad/s^2)，用于俯仰前馈
    float    pitch_target;       // 目标俯仰角 (rad)，可由遥控通道映射
    float    pitch_rate_target;  // 角度慢环输出的目标俯仰角速度 (rad/s)
    float    roll_target;        // 目标滚转角 (rad)，可由遥控通道映射
    float    yaw_target;         // 目标航向角 (rad)，由转向杆积分得到
    float    pitch;              // 当前俯仰角 (rad)
    float    roll;               // 当前滚转角 (rad)
    float    yaw;                // 当前航向角 (rad)
    float    pitch_rate;         // 当前俯仰角速率 (rad/s)
    float    yaw_rate;           // 当前偏航角速率 (rad/s)
    bool     yaw_target_valid;   // 是否已捕获轮部闭环航向目标
    float    _yaw_turn_output;   // 统一航向闭环输出，轮部差速/旋翼 yaw 共用 (rad/s)
    float    wheel_speed;        // 机体前进方向平均轮速 (rad/s)
    bool     initialised;
    uint64_t _last_log_us;            // 上次 FWLD 日志时间
    uint32_t _last_rf_debug_ms;       // 测距仪调试打印节流
    float    _left_wheel_speed_body;  // 左轮反馈，机体前进方向为正 (rad/s)
    float    _right_wheel_speed_body; // 右轮反馈，机体前进方向为正 (rad/s)
    float    _left_wheel_speed_cmd;   // 左轮命令，机体前进方向为正 (rad/s)
    float    _right_wheel_speed_cmd;  // 右轮命令，机体前进方向为正 (rad/s)
    float    _left_wheel_torque_nm{0.0f};  // 左轮反馈扭矩，机体前进方向为正 (N·m)
    float    _right_wheel_torque_nm{0.0f}; // 右轮反馈扭矩，机体前进方向为正 (N·m)
    // 轮电机故障检测：反馈超时/失能/报错持续超过去抖时间即判故障，期间冻结平衡控制
    bool     _wheel_fault{false};
    uint32_t _wheel_fault_cond_ms{0};       // 故障条件首次出现的时间，0=当前无故障条件
    uint8_t  _wheel_status[2]{0xFF, 0xFF};  // 左右轮达妙状态码，0xFF=反馈超时/未知
    uint16_t _wheel_recover_count[2]{};     // 左右轮累计自动清错/重新使能次数
    // Ground 起步保护：扶正前不接管平衡，倒地后自动停轮
    bool     _balance_engaged{false};
    uint32_t _upright_since_ms{0};          // 俯仰首次进入接管范围的时间，0=当前不在范围内
    // 平衡用姿态来自 DCM；AHRS 主估计器（通常为 EKF）姿态单独保存：旋翼辅助的姿态目标必须相对姿态控制器的反馈给出
    float    _ekf_roll{0.0f};
    float    _ekf_pitch{0.0f};
    float    _att_diff_deg{0.0f};           // EKF 与 DCM 俯仰/横滚最大偏差 (deg)，仅用于日志诊断
    uint32_t _last_debug_telem_ms{0};       // 上次发送实时调试遥测的时间
    // LQR 全状态反馈状态
    float    _lqr_wheel_cmd{0.0f};          // 积分得到的轮速命令 (rad/s)
    float    _lqr_x{0.0f};                  // 轮转角位置误差 ∫(ω-ω_t)dt (rad)
    float    _lqr_accel{0.0f};              // 最近一次轮角加速度命令 (rad/s^2)
    bool     _lqr_active_last{false};       // 上一周期是否处于 LQR 模式，用于切入时初始化
    bool     _lqr_x_armed{false};           // 位置项是否已开始积分（车停下后才开始）
    float    _lqr_entry_speed{0.0f};        // 切入 LQR 时的轮速，用于判断过零
    LowPassFilterFloat _lqr_rate_lpf;       // LQR 用俯仰角速度低通
    LowPassFilterFloat _accel_ff_lpf;       // 目标轮速加速度前馈低通
    LowPassFilterFloat _leg_pt_lpf;         // 腿部俯仰目标低通，消除串级<->LQR切换阶跃反甩
    LowPassFilterFloat _leg_out_lpf;        // 腿部俯仰平衡输出低通
    LowPassFilterFloat _leg_height_lpf;     // CH7 手动腿高输出低通，升降更顺滑
    float    _leg_height_smooth_pwm{0.0f};  // 平滑后的手动腿高 PWM
    bool     _leg_height_smooth_init{false};
    float    _speed_error_integral;   // 速度环积分项状态
    float    _speed_output;           // 速度环输出，单位为目标俯仰角 (rad)
    float    _angle_output;           // 俯仰环输出，单位为等效目标轮速 (rad/s)
    float    _speed_p_term;           // 速度环 P 项
    float    _speed_i_term;           // 速度环 I 项
    float    _pitch_angle_p_term;     // 角度慢环 P 项，单位 rad/s
    float    _pitch_rate_p_term;      // 角速度 PID 输出，单位为等效目标轮速 (rad/s)
    float    _wheel_pitch_gain;       // 轮部俯仰控制增益，旋翼辅助时固定为1
    float    _rotor_pitch_gain;       // 旋翼俯仰控制增益，由实际俯仰角绝对值生成
    float    _wheel_pitch_output;     // 增益调整后的轮部俯仰输出，单位rad/s
    float    _leg_balance_pwm;        // 腿部平衡 PWM 修正量
    bool     _leg_pid_saturated_last; // 上一拍腿部 PID 是否限幅
    float    _roll_balance_pwm;       // 滚转腿控 PWM 修正量
    float    _right_leg_lift_pwm;     // 实物 Ground 档 RLFT 通道相对 1500us 的偏移 (us)
    bool     _roll_pid_saturated_last;// 上一拍滚转 PID 是否限幅
    bool     _wheel_airborne_inhibit;
    bool     _ground_rotor_assist_pitch_only_active;
    bool     _forward_pos_target_valid;
    Vector2f _forward_pos_target_ne_m;
    float    _forward_pos_error_i_m_s;  // 位置外环积分生成的目标速度修正量 (m/s)
    bool     _xpos_loop_active;          // 旋翼辅助位置/速度闭环是否有效
    float    _xpos_pilot_vel_target_m_s; // 遥控杆生成的前向目标速度 (m/s)
    float    _xpos_target_pos_m;         // 目标位置在机体前向方向上的投影 (m)
    float    _xpos_pos_m;                // 当前位置在机体前向方向上的投影 (m)
    float    _xpos_pos_error_m;          // 前向位置误差 (m)
    float    _xpos_vel_target_m_s;       // 最终前向目标速度 (m/s)
    float    _xpos_forward_vel_m_s;      // 实际前向速度 (m/s)
    float    _xpos_vel_error_m_s;        // 前向速度误差 (m/s)
    float    _xpos_vel_i_term_rad;       // 速度环 I 项输出 (rad)
    bool     _xpos_vel_pid_saturated_last; // 上一拍速度 PID 输出是否达到 pitch 限幅
    float    _xpos_forward_accel_mss;    // 实际前向加速度 (m/s/s)
    float    _xpos_pitch_cmd_rad;        // 速度环输出的原始 pitch 命令 (rad)
    float    _rotor_thrust_raw[4];     // 旋翼混控后、总升力限制前的归一化推力
    float    _rotor_thrust_limited[4]; // 总升力限制后的归一化推力
    float    _rotor_thrust_sum_raw;
    float    _rotor_thrust_sum_limited;
    float    _rotor_thrust_scale;
    uint32_t _last_touchdown_ms;
    uint32_t _last_unlock_ms;
    float    _accel_z_mss;
    float    _accel_z_ef_g;
    uint16_t _down_rf_cm;
    bool     _down_rf_healthy;
    float    _down_rf_cm_filt;
    LowPassFilterFloat _rf_lpf;
    GroundJumpState _ground_jump_state;
    uint32_t _ground_jump_state_start_ms;
    uint32_t _ground_jump_throttle_start_ms;
    bool     _ground_jump_trigger_high;
    bool     _ground_jump_control_active;
    bool     _ground_jump_rotor_boost_active;
    // 最简跳跃压缩待命时锁存的腿高通道 PWM：驾驶员拨动该通道即退出待命恢复正常高度。
    float    _ground_jump_standby_height_pwm{1500.0f};
    // 最简跳跃日志的起跳点锁存（蹬腿瞬间的位置/高度/前向方向），日志输出相对运动学。
    bool     _ground_jump_log_origin_valid{false};
    Vector2f _ground_jump_log_origin_ne_m;
    float    _ground_jump_log_origin_d_m{0.0f};
    Vector2f _ground_jump_log_forward_ne{1.0f, 0.0f};
    bool     _ground_jump_rotor_integrator_reset_pending;
    bool     _ground_speed_rotor_pitch_integrator_reset_pending;
    float    _ground_jump_rotor_gain_start;
    float    _ground_jump_takeoff_pitch_rad;
    float    _ground_jump_return_pwm;
    float    _leg_height_target_pwm; // 当前腿高目标，单位 PWM；暂时没有腿长传感器时作为腿长曲线代理量
    GroundJumpLogData _ground_jump_log_data{};
    bool     _ground_jump_log_valid{false};
    bool     _ground_jump_param_set2_latched{false}; // 预压瞬间锁存：本跳是否使用第二组 HGT2/DST2

    // 能量消耗统计：跳跃窗口和飞行(起飞)窗口分别独立累计，便于对比峰值功率短时冲击与长时间持续耗能。
    float    _batt_voltage_v;          // 电池瞬时电压 (V)
    float    _batt_current_a;          // 电池瞬时电流 (A)
    float    _batt_power_w;            // 电池瞬时功率 (W)，= 电压*电流
    float    _jump_energy_j;           // 本次起跳窗口累计消耗能量 (J)，起跳预压触发时清零，跳跃流程结束后保持
    float    _jump_energy_peak_power_w;// 本次起跳窗口内的峰值功率 (W)
    bool     _jump_energy_capture_active; // 起跳能量统计窗口是否正在累计
    float    _flight_energy_j;         // 本次 Flight 档(起飞飞行)累计消耗能量 (J)，进入 Flight 档时清零
    float    _flight_energy_peak_power_w; // 本次 Flight 档窗口内的峰值功率 (W)
    void     update_energy_accounting(float dt_s);
    bool     _qp_self_test_passed;
    QPBenchmarkStats _qp_benchmark {};

    // QP 力控状态（影子/接管两模式共用）
    bool     _qp_force_control_engaged{false};   // 是否正在接管执行器
    bool     _qp_output_valid{false};            // 已有至少一拍可行解
    uint64_t _qp_last_solve_us{0};               // 上次 QP 求解时间
    uint32_t _qp_infeasible_start_ms{0};         // 连续不可行起始时间
    uint32_t _qp_last_status_ms{0};              // 1Hz 状态摘要节流
    AP_Fly_Wheel_Leg_QP::Output _qp_last_output {}; // 最近一拍可行解 [Ft, Tr, Mr]
    float    _qp_desired_force_x_n{0.0f};        // 期望前向力 F_x,d
    float    _qp_desired_pitch_moment_nm{0.0f};  // 期望俯仰力矩 M_theta,d
    float    _qp_normal_min_n{0.0f};             // 当前拍的 N_min（跳跃接触段按进度调度）
    float    _qp_accel_down_mss{0.0f};           // 滤波后的竖直向下加速度
    float    _qp_thrust_reference_n{0.0f};       // 推力参考（驾驶员油门映射）
    float    _qp_pilot_thrust_n{0.0f};           // 驾驶员油门对应的物理推力
    float    _qp_left_wheel_torque_cmd_nm{0.0f}; // 左轮扭矩命令（机体前进为正）
    float    _qp_right_wheel_torque_cmd_nm{0.0f};// 右轮扭矩命令（机体前进为正）
    LowPassFilterFloat _qp_accel_down_lpf;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    AP_HAL::UARTDriver *_wheel_uart;
    uint8_t _wheel_uart_parse_state;
    uint8_t _wheel_uart_payload[8];
    uint8_t _wheel_uart_payload_ofs;
    uint32_t _wheel_uart_last_ms;
    uint32_t _wheel_uart_last_handshake_ms;
    uint32_t _wheel_uart_last_debug_ms;
    uint32_t _wheel_uart_rx_bytes;
    uint32_t _wheel_uart_frames;
#endif

    AP_Fly_Wheel_Leg_DamiaoCAN* _damiao_can;

    // 参数组
    AP_Fly_Wheel_Leg_CTRL_Params    _ctrl_params;    // 双环 PID 控制参数
    AP_Fly_Wheel_Leg_CHANNEL_Params _channel_params; // 通道配置
    AP_Fly_Wheel_Leg_SYS_Params     _sys_params;     // 机构参数
    AP_Fly_Wheel_Leg_Damiao_Params  _damiao_params;  // 达妙 CAN 速度协议轮电机参数

    // 遥控输入处理
    void read_radio_input();

    bool     init_platform();
    static uint16_t default_leg_height_pwm();
    void     reset_controllers();
    void     update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
                                       float wheel_speed_rad_s, float dt_s,
                                       bool hold_integrator);
    float    update_dt(uint64_t now_us);
    void     get_attitude_and_wheel_feedback();
    void     update_rangefinder_feedback(float dt_s);
    bool     flight_wheel_range_blocked() const;
    bool     flight_integrator_hold(uint32_t now_ms) const;
    bool     unlock_integrator_hold(uint32_t now_ms) const;
    void     reset_wheel_air_state();
    void     update_wheel_air_state(bool wheel_control_enabled, bool flight_mode_active);
    void     update_ground_jump(uint32_t now_ms);
    bool     ground_jump_param_set2_selected() const;
    void     reset_ground_jump_wheel_pitch_integrators();
    void     begin_ground_jump_preload(uint32_t now_ms);
    void     begin_ground_jump_extend(uint32_t now_ms);
    void     update_simple_jump_log_data();
    void     reset_ground_speed_command_integrators();
    float    get_ground_jump_height_target(float radio_height_pwm) const;
    void     force_disarm_on_touchdown();
    void     send_wheel_outputs(bool wheel_output_enabled);
    void     apply_rotor_ground_assist();
    void     limit_rotor_ground_thrust(float *thrust, uint8_t num_motors);
    void     inhibit_rotor_outputs();
    void     write_log_if_needed(uint64_t now_us);
    void     write_ground_jump_log(uint64_t now_us) const;
    void     write_energy_log(uint64_t now_us) const;
    void     write_wheel_torque_log(uint64_t now_us) const;
    void     write_paper_log(uint64_t now_us) const;
    void     update_qp_benchmark(uint64_t now_us);
    void     write_qp_benchmark_log(uint64_t now_us);
    void     reset_qp_benchmark(uint64_t now_us);
    void     update_qp_force_control(uint64_t now_us, float dt_s);
    void     reset_qp_force_control();
    void     write_qp_control_log(uint64_t now_us) const;
    void     write_leg_pwm_outputs();
    float    get_body_wheel_speed();
    // 更新轮电机故障状态，返回 true 表示当前处于轮电机故障（应冻结平衡控制）
    bool     update_wheel_fault(bool wheel_control_enabled, uint32_t now_ms);
    // 更新 Ground 起步保护状态，返回 true 表示平衡控制已接管
    bool     update_balance_engage(uint32_t now_ms);
    // 10Hz 实时调试遥测，仅发往 USB 通道
    void     send_debug_telemetry(uint32_t now_ms);
    // 速度伺服 LQR 全状态反馈，更新 _lqr_wheel_cmd
    void     update_lqr_balance(float pitch_rad, float pitch_rate_rad_s, float wheel_speed_rad_s, float dt_s);
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    void     read_wheel_uart();
#endif
    // 读取 1 起始编号的遥控通道 PWM；经 RC_Channel 层读取，MAVLink RC override 同样生效。
    // 通道无有效输入（未接收机/开机后从未收到，radio_in 为 0）时返回调用方给定的安全值 invalid_pwm
    static uint16_t read_rc_pwm(int8_t channel, uint16_t invalid_pwm);
    float    get_radio_pitch_target(float pitch_limit_deg) const;
    float    get_radio_pitch_target_from_speed_channel(float pitch_limit_deg) const;
    bool     get_position_velocity_ne_m(Vector2f &pos_ne_m, Vector2f &vel_ne_m_s) const;
    bool     get_forward_position_pitch_target(float pitch_limit_deg, float dt_s, bool hold_integrator, float &target_rad);
    float    get_radio_roll_target() const;
    float    get_radio_speed_target() const;
    float    get_radio_height_target() const;
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    float    get_radio_right_leg_lift_offset_pwm() const;
#endif
    bool     get_radio_balance_mix_enabled() const;
    float    get_radio_yaw_rate_target() const;
    float    update_yaw_turn_output(float dt_s);
    void     write_log(uint64_t now_us) const;
};
