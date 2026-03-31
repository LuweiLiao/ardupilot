#pragma once

// 不再直接 include Backend.h，改用前向声明，避免循环依赖
// AP_Fly_Wheel_Leg_Backend.h 会反向 include 本头文件
#include "AP_Fly_Wheel_Leg_Leg.h"
#include "AP_Fly_Wheel_Leg_Param.h"
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Param/AP_Param.h>
#include <RC_Channel/RC_Channel.h>
#include <Filter/Filter.h>
#include <stdio.h>

extern const AP_HAL::HAL& hal;

// 前向声明，避免循环 include（仿照 AP_QuadRuped 的模式）
class AP_Fly_Wheel_Leg_Backend;

/**
 * @brief 飞轮腿平衡机器人主控制器类
 *
 * 负责管理飞轮腿平衡机器人的整体控制逻辑：
 * - 读取遥控器输入
 * - 调用平衡控制器（LQR）
 * - 输出PWM信号到电机
 * - 状态监控和调试
 */
class AP_Fly_Wheel_Leg {
    // 允许后端类访问私有/保护成员（仿照 AP_QuadRuped 的 friend 模式）
    friend class AP_Fly_Wheel_Leg_Backend;

public:
    // 后端状态结构体（仿照 AP_QuadRuped::QuadRuped_State）
    struct Fly_Wheel_Leg_State {
        uint32_t last_time_ms; // 上次更新时间戳
        uint8_t  instance;     // 后端实例编号
    };

    // 构造函数
    AP_Fly_Wheel_Leg();

    // 析构函数
    ~AP_Fly_Wheel_Leg() = default;

    // 初始化函数 - 设置姿态传感器和电机控制接口
    bool init(AP_AHRS_View& ahrs, AP_Motors& motors);

    // 主更新循环 - 需要周期性调用
    void update();

    // 参数表定义
    static const struct AP_Param::GroupInfo var_info[];

    // 使能状态控制
    bool enabled() const { return _enabled; }

    // 控制输入接口
    void set_target_pitch(float pitch) { _target_pitch = pitch; }
    void set_target_yaw_rate(float yaw_rate) { _target_yaw_rate = yaw_rate; }

    // ====== 单关节直接控制接口 ======
    void set_leg_servo_angle(float angle_deg) { _leg_controller.set_servo_angle(angle_deg); }
    void set_leg_servo_pwm(uint16_t pwm) { _leg_controller.set_servo_pwm(pwm); }

    // 状态查询接口
    float get_target_pitch() const { return _target_pitch; }
    float get_target_yaw_rate() const { return _target_yaw_rate; }

    // 硬件接口访问（供 Backend 使用）
    AP_AHRS_View& get_ahrs()   { return *_ahrs; }
    AP_Motors&    get_motors() { return *_motors; }

    // 发送自定义MAVLink数据
    void send_custom_mavlink_data();

private:
    // 硬件接口
    AP_AHRS_View* _ahrs;        // 姿态航向参考系统
    AP_Motors*    _motors;      // 电机控制接口

    // 后端状态（对应 AP_QuadRuped 中的 _state 数组，这里只有一个后端）
    Fly_Wheel_Leg_State _state;

    // 平衡控制器后端（前向声明，真正的类型由 Backend.h 提供）
    AP_Fly_Wheel_Leg_Backend* _balance_controller;

    // 使能状态
    AP_Int8 _enabled;

    // 腿部控制目标（五连杆 2-DOF）
    float _leg_height_angle;   // 高度角(rad)：双腿差动 → 改变机体高度，来自油门通道(CH8)
    float _leg_roll_angle;     // 侧倾角(rad)：双腿同向 → 改变机体滚转，来自偏航通道(CH7)

    // LQR 平衡控制目标（轮子，未来使用）
    float _target_pitch;       // 目标俯仰角 (弧度)，来自俯仰通道(CH6)
    float _target_yaw_rate;    // 目标偏航角速率 (弧度/秒)

    // 备用（五连杆 IK 用，当前未启用）
    float _body_height_cmd_mm; // 目标腿高 (mm)
    float _lift_cmd_mm;        // 目标抬腿量 (mm)

    // 参数组
    AP_Fly_Wheel_Leg_CTRL_Params    _ctrl_params;    // LQR控制参数
    AP_Fly_Wheel_Leg_CHANNEL_Params _channel_params; // 通道配置
    AP_Fly_Wheel_Leg_SYS_Params     _sys_params;     // 机构参数

    // 遥控输入处理
    void read_radio_input();

    // 五连杆腿控制
    AP_FlyWheelLeg_Leg _leg_controller;
};
