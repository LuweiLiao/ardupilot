#pragma once

// Backend.h 反向 include 前端头文件（仿照 AP_QuadRuped_Backend.h 的模式）
// 前端头文件（AP_Fly_Wheel_Leg.h）只做前向声明，不再 include 本文件
#include "AP_Fly_Wheel_Leg.h"
#include "AP_Fly_Wheel_Leg_Param.h"
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <Filter/LowPassFilter.h>
#include <SRV_Channel/SRV_Channel.h>

class AP_Fly_Wheel_Leg_DamiaoCAN;

// 飞轮腿参数定义
#define FWL_PWM_MIN    (1000) // 最小PWM值
#define FWL_PWM_MIDDLE (1500) // 中间PWM值
#define FWL_PWM_MAX    (2000) // 最大PWM值

/**
 * @brief 飞轮腿平衡+转向控制器后端类（双环 PID）
 *
 * 仿照 AP_QuadRuped_Backend 的前后端分离模式：
 * - 构造函数接收前端引用、状态引用、AHRS引用、电机引用
 * - 通过 _frontend 访问前端参数和硬件接口
 */
class AP_Fly_Wheel_Leg_Backend {
public:
    // 构造函数（仿照 AP_QuadRuped_Backend 的签名）
    AP_Fly_Wheel_Leg_Backend(AP_Fly_Wheel_Leg&                      frontend,
                             AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& state,
                             AP_AHRS_View&                          ahrs,
                             AP_Motors&                             motors);

    virtual ~AP_Fly_Wheel_Leg_Backend() { }

    /**
     * @brief 初始化控制器
     * @return true 初始化成功, false 初始化失败
     */
    virtual bool init();

    // 设置外部参数引用
    void set_params(AP_Fly_Wheel_Leg_CTRL_Params*          ctrl_params,
                    const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params);

    // 设置控制目标
    void set_targets(float wheel_speed_target_rad_s, float turn_command);

    /**
     * @brief 控制循环：读取传感器 → 计算平衡输出/测试速度 → 输出到轮电机与舵机
     */
    void update();

private:
    // ====== 前端与状态引用（仿照 AP_QuadRuped_Backend） ======
    AP_Fly_Wheel_Leg&                      _frontend;
    AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& _state;

    // ====== 参数引用 ======
    AP_Fly_Wheel_Leg_CTRL_Params*          _ctrl_params;
    const AP_Fly_Wheel_Leg_CHANNEL_Params* _channel_params;

    // ====== 内部状态变量 ======
    float wheel_speed_target;     // 目标轮速 (rad/s)
    float wheel_speed_target_raw; // 原始目标轮速 (rad/s)
    float pitch_target;           // 速度环输出的目标俯仰角 (弧度)
    float turn_command;           // 开环转向指令幅值

    // ====== AHRS 引用（引用类型，不可为空） ======
    AP_AHRS_View& _ahrs;
    AP_Motors&    _motors;

    // ====== 传感器数据 ======
    float pitch;       // 当前俯仰角 (弧度)
    float pitch_rate;  // 当前俯仰角速率 (弧度/秒)
    float wheel_speed; // 机体前进方向平均轮速 (rad/s)

    // ====== 初始化标志 ======
    bool                        initialised;
    uint64_t                    _last_stream_log_us;        // 上次 FWLD 流式日志输出时间
    float                       _speed_loop_accum_s;        // 外环速度环累计周期，达到阈值后再更新一次
    float                       _last_wheel_speed_target;   // 上一拍目标轮速，用于检测目标回中/反向时清积分
    LowPassFilterFloat          _wheel_speed_target_lpf;    // 目标轮速一阶低通滤波，平滑油门跳变
    float                       _wheel_speed_target_slewed; // 目标轮速经过硬性斜率限幅（SPD_ACC）后的瞬时值，送入 LPF 前的中间量
    float                       _left_wheel_speed_body;     // 左轮换算到机体前进方向后的轮速 (rad/s)
    float                       _right_wheel_speed_body;    // 右轮换算到机体前进方向后的轮速 (rad/s)
    float                       _left_wheel_speed_cmd;      // 左轮目标速度，按“机体前进方向为正”统一后的命令 (rad/s)
    float                       _right_wheel_speed_cmd;     // 右轮目标速度，按“机体前进方向为正”统一后的命令 (rad/s)
    float                       _speed_error_last;          // 外环速度误差上次值，用于手写 D 项
    float                       _speed_error_integral;      // 外环速度误差积分，用于手写 I 项
    float                       _pitch_error_last;          // 内环俯仰误差上次值，用于手写 D 项
    float                       _pitch_error_integral;      // 内环 I 项输出累计值，语义对齐 AC_PID::get_i()
    bool                        _wheel_airborne_inhibit;    // 离地停轮锁存标志；置位后轮子停转，直到重新触地确认
    uint32_t                    _last_touchdown_ms;         // 上次触地（锁存解除）的系统时间，用于触地后积分冻结 grace 计时
    bool                        _speed_pid_saturated_last;  // 上一帧速度环 PID 未截幅输出是否触及 ANG_LIM 限幅（反 windup 标志）
    bool                        _pitch_pid_saturated_last;  // 上一帧姿态环 PID+微分前馈合并输出是否触及 vel_max 限幅（反 windup 标志）
    uint32_t                    _dbg_last_status_ms;        // 触地检测 1Hz 调试输出节流戳
    float                       _accel_z_ef_g;              // 地理系 Z 向加速度绝对值，按 g 归一化
    uint16_t                    _down_rf_cm;                // 第0个测距后端当前距离(cm)
    bool                        _down_rf_healthy;           // 下视测距是否健康
    float                       _down_rf_cm_filt;           // 测距一阶低通滤波后的高度(cm)；仅在健康时累积
    LowPassFilterFloat          _rf_lpf;                    // 测距原始值的一阶低通滤波器
    AP_Fly_Wheel_Leg_DamiaoCAN* _damiao_can;

    // ====== 内部函数 ======
    void  reset_controllers();
    float get_pitch_limit_rad() const;

    float compute_open_loop_turn_speed() const;
    void  apply_integrator_reset_logic(float pitch_rad);

    void  update_balance_controller(float pitch_rad, float pitch_rate_rad_s,
                                    float wheel_speed_rad_s, float dt_s, bool hold_integrator,
                                    float& left_speed_cmd, float& right_speed_cmd);
    float update_dt(uint64_t now_us);
    void  get_attitude_and_wheel_feedback();
    void  update_wheel_speed_target(float dt_s, bool wheel_speed_test_mode,
                                    float& left_speed_cmd, float& right_speed_cmd);
    void  update_downward_rangefinder(float dt_s);
    bool  is_flight_range_blocked(bool flight_mode_active) const;
    bool  should_hold_integrator(uint32_t now_ms, bool flight_mode_active) const;
    void  apply_wheel_output_gates(bool wheel_control_enabled, bool wheel_airborne_inhibit,
                                   bool flight_range_blocked, float& left_speed_cmd,
                                   float& right_speed_cmd);
    void  constrain_and_store_wheel_commands(float& left_speed_cmd, float& right_speed_cmd);
    void  send_wheel_outputs(bool wheel_output_enabled);
    void  update_rotor_outputs();
    void  write_log_if_needed(uint64_t now_us);
    void  write_leg_pwm_outputs();

    void     inhibit_rotor_outputs();
    float    get_body_wheel_speed();
    uint16_t get_leg_pwm_min() const;
    uint16_t get_leg_pwm_max() const;
    void     write_log(uint64_t now_us) const;
    void     reset_wheel_air_state();
    void     update_wheel_air_state(bool wheel_control_enabled, bool wheel_flight_mode,
                                    bool flight_mode_active);
    // 触地后使用 TERMINATION 方法强制解除旋翼锁定（disarm）
    void force_disarm_on_touchdown();
};
