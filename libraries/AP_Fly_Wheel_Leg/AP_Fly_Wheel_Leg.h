#pragma once

#include "AP_Fly_Wheel_Leg_Param.h"
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Motors/AP_MotorsMulticopter.h>
#include <AP_Param/AP_Param.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <Filter/LowPassFilter.h>
#include <SRV_Channel/SRV_Channel.h>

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
class AP_Fly_Wheel_Leg {
public:
    enum WheelControlMode : int8_t {
        WheelControlMode_Stop = 0,
        WheelControlMode_Ground,
        WheelControlMode_Flight,
    };

    // 后端状态结构体（仿照 AP_QuadRuped::QuadRuped_State）
    struct Fly_Wheel_Leg_State {
        uint64_t last_time_us;       // 上次更新时间戳，单位 us，用于高频控制周期 dt 计算
        uint64_t last_angle_loop_us; // 上次角度慢环更新时间戳
        uint64_t last_speed_loop_us; // 上次角度慢环更新时间戳
    };

    // 构造函数
    AP_Fly_Wheel_Leg();

    // 析构函数
    ~AP_Fly_Wheel_Leg() = default;

    // 初始化函数 - 设置姿态传感器、电机控制接口和测距接口
    bool init(AP_AHRS_View& ahrs, AP_Motors& motors, RangeFinder& rangefinder);

    // 主更新循环 - 需要周期性调用
    void update();

    // Ground 档旋翼辅助会让电机在地面进入推力输出状态，供 Copter 着陆检测识别该特殊工况。
    bool ground_rotor_assist_active() const {
        return _wheel_control_mode == WheelControlMode_Ground && _ctrl_params.assist_hover_limit.get() > 0.0f;
    }

    // 当前是否处于飞轮腿 Ground 档。
    bool ground_mode_active() const {
        return _wheel_control_mode == WheelControlMode_Ground;
    }

    // Ground 档是否启用 Stabilize x 方向位置闭环。
    bool ground_x_position_hold_active() const {
        if (_wheel_control_mode != WheelControlMode_Ground) {
            return false;
        }
        const int8_t channel = _channel_params.x_pos_hold_channel.get();
        if (channel <= 0) {
            return false;
        }
        const uint16_t pwm = hal.rcin->read(channel - 1);
        return pwm > 1700;
    }

    // 参数表定义
    static const struct AP_Param::GroupInfo var_info[];

    // 硬件接口访问（供 Backend 使用）
    AP_AHRS_View& get_ahrs() { return *_ahrs; }
    AP_Motors&    get_motors() { return *_motors; }
    RangeFinder&  get_rangefinder() { return *_rangefinder; }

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
    float    wheel_speed_target; // 极简模式固定为 0 的目标轮速 (rad/s)
    float    pitch_target;       // 目标俯仰角 (rad)，可由遥控通道映射
    float    pitch_rate_target;  // 角度慢环输出的目标俯仰角速度 (rad/s)
    float    roll_target;        // 目标滚转角 (rad)，可由遥控通道映射
    float    pitch;              // 当前俯仰角 (rad)
    float    roll;               // 当前滚转角 (rad)
    float    pitch_rate;         // 当前俯仰角速率 (rad/s)
    float    wheel_speed;        // 机体前进方向平均轮速 (rad/s)
    bool     initialised;
    uint64_t _last_log_us;            // 上次 FWLD 日志时间
    float    _left_wheel_speed_body;  // 左轮反馈，机体前进方向为正 (rad/s)
    float    _right_wheel_speed_body; // 右轮反馈，机体前进方向为正 (rad/s)
    float    _left_wheel_speed_cmd;   // 左轮命令，机体前进方向为正 (rad/s)
    float    _right_wheel_speed_cmd;  // 右轮命令，机体前进方向为正 (rad/s)
    float    _speed_error_integral;   // 速度环积分项状态
    float    _speed_output;           // 速度环输出，单位为等效目标轮速 (rad/s)
    float    _angle_output;           // 俯仰环输出，单位为等效目标轮速 (rad/s)
    float    _speed_p_term;           // 速度环 P 项
    float    _speed_i_term;           // 速度环 I 项
    float    _pitch_angle_p_term;     // 角度慢环 P 项，单位 rad/s
    float    _pitch_rate_p_term;      // 角速度 PID 输出，单位为等效目标轮速 (rad/s)
    float    _leg_balance_pwm;        // 腿部平衡 PWM 修正量
    bool     _leg_pid_saturated_last; // 上一拍腿部 PID 是否限幅
    float    _roll_balance_pwm;       // 滚转腿控 PWM 修正量
    bool     _roll_pid_saturated_last;// 上一拍滚转 PID 是否限幅
    float    _height;
    bool     _wheel_airborne_inhibit;
    float    _rotor_ground_output_max;
    uint32_t _last_touchdown_ms;
    uint32_t _last_unlock_ms;
    float    _accel_z_mss;
    float    _accel_z_ef_g;
    uint16_t _down_rf_cm;
    bool     _down_rf_healthy;
    float    _down_rf_cm_filt;
    LowPassFilterFloat _rf_lpf;

    AP_Fly_Wheel_Leg_DamiaoCAN* _damiao_can;

    // 参数组
    AP_Fly_Wheel_Leg_CTRL_Params    _ctrl_params;    // 双环 PID 控制参数
    AP_Fly_Wheel_Leg_CHANNEL_Params _channel_params; // 通道配置
    AP_Fly_Wheel_Leg_SYS_Params     _sys_params;     // 机构参数
    AP_Fly_Wheel_Leg_Damiao_Params  _damiao_params;  // 达妙 CAN 速度协议轮电机参数

    // 遥控输入处理
    void read_radio_input();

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
    void     force_disarm_on_touchdown();
    void     send_wheel_outputs(bool wheel_output_enabled);
    void     apply_rotor_ground_throttle_max(float hover_limit);
    void     limit_rotor_ground_thrust(float *thrust, uint8_t num_motors);
    void     inhibit_rotor_outputs();
    void     write_log_if_needed(uint64_t now_us);
    void     write_leg_pwm_outputs();
    float    get_body_wheel_speed();
    float    get_radio_pitch_target() const;
    float    get_radio_roll_target() const;
    float    get_radio_speed_target() const;
    float    get_radio_height_target() const;
    bool     get_radio_balance_mix_enabled() const;
    float    turn();
    uint16_t get_leg_pwm_min() const;
    uint16_t get_leg_pwm_max() const;
    void     write_log(uint64_t now_us) const;
};
