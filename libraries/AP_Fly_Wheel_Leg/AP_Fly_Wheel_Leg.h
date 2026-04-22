#pragma once

// 不再直接 include Backend.h，改用前向声明，避免循环依赖
// AP_Fly_Wheel_Leg_Backend.h 会反向 include 本头文件
#include "AP_Fly_Wheel_Leg_Param.h"
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Param/AP_Param.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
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
 * - 调用双环 PID 平衡控制器
 * - 输出PWM信号到电机
 * - 状态监控和调试
 */
class AP_Fly_Wheel_Leg {
    // 允许后端类访问私有/保护成员（仿照 AP_QuadRuped 的 friend 模式）
    friend class AP_Fly_Wheel_Leg_Backend;

public:
    enum MasterMode : uint8_t {
        MasterMode_Ground = 0,
        MasterMode_Flight = 1,
    };

    enum WheelControlMode : uint8_t {
        WheelControlMode_Lock = 0,   // 低档：轮部全停，同时禁飞
        WheelControlMode_Auto = 1,   // 中档：正常轮腿地面模式，可前进/后退/转向，同时禁飞
        WheelControlMode_Full = 2,   // 高档：零速自平衡，屏蔽轮部摇杆占用，允许进入四旋翼飞行
    };

    // 后端状态结构体（仿照 AP_QuadRuped::QuadRuped_State）
    struct Fly_Wheel_Leg_State {
        uint32_t last_time_ms; // 上次更新时间戳
        uint8_t  instance;     // 后端实例编号
    };

    // 构造函数
    AP_Fly_Wheel_Leg();

    // 析构函数
    ~AP_Fly_Wheel_Leg() = default;

    // 初始化函数 - 设置姿态传感器、电机控制接口和测距接口
    bool init(AP_AHRS_View& ahrs, AP_Motors& motors, RangeFinder& rangefinder);

    // 主更新循环 - 需要周期性调用
    void update();

    // 参数表定义
    static const struct AP_Param::GroupInfo var_info[];

    // 使能状态控制
    bool enabled() const { return _enabled; }

    // 硬件接口访问（供 Backend 使用）
    AP_AHRS_View& get_ahrs()   { return *_ahrs; }
    AP_Motors&    get_motors() { return *_motors; }
    RangeFinder&  get_rangefinder() { return *_rangefinder; }

private:
    // 硬件接口
    AP_AHRS_View* _ahrs;        // 姿态航向参考系统
    AP_Motors*    _motors;      // 电机控制接口
    RangeFinder*  _rangefinder; // 测距接口

    // 后端状态（对应 AP_QuadRuped 中的 _state 数组，这里只有一个后端）
    Fly_Wheel_Leg_State _state;

    // 平衡控制器后端（前向声明，真正的类型由 Backend.h 提供）
    AP_Fly_Wheel_Leg_Backend* _balance_controller;

    // 使能状态
    AP_Int8 _enabled;
    AP_Int8 _wheel_speed_test_mode;
    AP_Float _wheel_test_speed_cmd;
    bool _balance_armed;
    WheelControlMode _wheel_control_mode;
    MasterMode _master_mode;

    // 双环 PID 平衡控制目标（轮子）
    float _target_wheel_speed; // 目标轮速 (rad/s)
    float _turn_command;       // 开环转向指令幅值

    float _leg_base_pwm_cmd_us; // 主动杆基准 PWM 命令，1500 为中位，单位 us

    // 参数组
    AP_Fly_Wheel_Leg_CTRL_Params    _ctrl_params;    // 双环 PID 控制参数
    AP_Fly_Wheel_Leg_CHANNEL_Params _channel_params; // 通道配置
    AP_Fly_Wheel_Leg_SYS_Params     _sys_params;     // 机构参数
    AP_Fly_Wheel_Leg_Damiao_Params  _damiao_params;  // 达妙 CAN 速度协议轮电机参数

    // 遥控输入处理
    void read_radio_input();
};
