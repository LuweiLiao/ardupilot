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
#define FWL_PWM_MIN                      (1000)  // 最小PWM值
#define FWL_PWM_MIDDLE                   (1500)  // 中间PWM值
#define FWL_PWM_MAX                      (2000)  // 最大PWM值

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
    AP_Fly_Wheel_Leg_Backend(AP_Fly_Wheel_Leg&                   frontend,
                             AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& state,
                              AP_AHRS_View&                        ahrs,
                              AP_Motors&                           motors);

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

    // 停止轮电机输出
    void stop();

    /**
     * @brief 控制循环：读取传感器 → 计算平衡输出/测试速度 → 输出到轮电机与舵机
     */
    void update();

private:
    // ====== 前端与状态引用（仿照 AP_QuadRuped_Backend） ======
    AP_Fly_Wheel_Leg&                    _frontend;
    AP_Fly_Wheel_Leg::Fly_Wheel_Leg_State& _state;

    // ====== 参数引用 ======
    AP_Fly_Wheel_Leg_CTRL_Params*          _ctrl_params;
    const AP_Fly_Wheel_Leg_CHANNEL_Params* _channel_params;

    // ====== 内部状态变量 ======
    float wheel_speed_target; // 目标轮速 (rad/s)
    float wheel_speed_target_raw; // 原始目标轮速 (rad/s)
    float pitch_target;       // 速度环输出的目标俯仰角 (弧度)
    float turn_command;       // 开环转向指令幅值

    // ====== AHRS 引用（引用类型，不可为空） ======
    AP_AHRS_View& _ahrs;
    AP_Motors& _motors;

    // ====== 传感器数据 ======
    float pitch;           // 当前俯仰角 (弧度)
    float pitch_rate;      // 当前俯仰角速率 (弧度/秒)
    float yaw_rate;        // 当前偏航角速率 (弧度/秒)
    float wheel_speed;     // 机体前进方向平均轮速 (rad/s)

    // ====== 初始化标志 ======
    bool     initialised;
    uint64_t _last_stream_log_us; // 上次 FWLD 流式日志输出时间
    float    _speed_loop_accum_s; // 外环速度环累计周期，达到阈值后再更新一次
    float    _last_wheel_speed_target; // 上一拍目标轮速，用于检测目标回中/反向时清积分
    LowPassFilterFloat _wheel_speed_target_lpf; // 目标轮速一阶低通滤波，平滑油门跳变
    float    _wheel_speed_target_slewed; // 目标轮速经过硬性斜率限幅（SPD_ACC）后的瞬时值，送入 LPF 前的中间量
    float    _left_wheel_speed_body;  // 左轮换算到机体前进方向后的轮速 (rad/s)
    float    _right_wheel_speed_body; // 右轮换算到机体前进方向后的轮速 (rad/s)
    float    _left_wheel_speed_cmd;   // 左轮目标速度，按“机体前进方向为正”统一后的命令 (rad/s)
    float    _right_wheel_speed_cmd;  // 右轮目标速度，按“机体前进方向为正”统一后的命令 (rad/s)
    bool     _wheel_air_inhibit;      // 离地锁存标志；置位后轮子停转，直到重新触地确认
    bool     _pitch_i_saturated;      // 姿态环积分是否接近饱和
    bool     _rotor_idle_request;     // 落地接管后持续请求旋翼收油到地面怠速
    uint32_t _last_touchdown_ms;      // 上次触地（锁存解除）的系统时间，用于触地后积分冻结 grace 计时
    uint32_t _dbg_last_status_ms;     // 触地检测 1Hz 调试输出节流戳
    bool     _dbg_last_air_inhibit;   // 上拍 _wheel_air_inhibit 状态，用于边沿检测打印
    float    _accel_z_ef_g;           // 地理系 Z 向加速度绝对值，按 g 归一化
    uint16_t _down_rf_cm;             // 第0个测距后端当前距离(cm)
    bool     _down_rf_healthy;        // 下视测距是否健康
    float    _down_rf_cm_filt;        // 测距一阶低通滤波后的高度(cm)；仅在健康时累积
    LowPassFilterFloat _rf_lpf;       // 测距原始值的一阶低通滤波器
    AP_Fly_Wheel_Leg_DamiaoCAN *_damiao_can;

    // ====== 内部函数 ======
    void  reset_controllers();
    float get_pitch_limit_rad() const;

    float compute_turn_speed(float yaw_rate_rad_s) const;
    void  apply_integrator_reset_logic(float pitch_rad);

    void dualPIDBalance(float pitch_rad, float pitch_rate_rad_s, float yaw_rate_rad_s,
                        float wheel_speed_rad_s, float dt_s, bool hold_integrator,
                        float& left_speed_cmd, float& right_speed_cmd);
    void update_leg_pose(uint16_t& rb_pwm, uint16_t& rf_pwm,
                         uint16_t& lb_pwm, uint16_t& lf_pwm);

    uint16_t speed_to_pwm(float speed_cmd, float speed_limit) const;
    float    get_wheel_velocity(uint8_t encoder_index) const;
    float    get_body_wheel_speed();
    bool     damiao_enabled() const;
    bool     wheel_feedback_healthy(uint8_t index) const;
    uint16_t get_pwm_min() const;
    uint16_t get_pwm_max() const;
    void     write_streaming_log(uint64_t now_us) const;
    bool     pitch_integrator_saturated() const;
    void     reset_wheel_air_state();
    void     update_wheel_air_state(float dt_s, bool balance_armed, bool wheel_auto_mode,
                                    bool flight_mode_active,
                                    float left_speed_cmd, float right_speed_cmd);
    // 触地后强制解除旋翼锁定（disarm），使用 ArduCopter 标准 LANDED 方法
    void     force_disarm_on_touchdown();
};
