#pragma once

#include "AP_Fly_Wheel_Leg_Backend.h"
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
public:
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

    // 状态查询接口
    float get_target_pitch() const { return _target_pitch; }
    float get_target_yaw_rate() const { return _target_yaw_rate; }

    // 发送自定义MAVLink数据
    void send_custom_mavlink_data();

private:
    // 硬件接口
    AP_AHRS_View* _ahrs;        // 姿态航向参考系统
    AP_Motors*    _motors;      // 电机控制接口

    // 平衡控制器后端
    AP_FlyWheelLeg_Backend* _balance_controller;

    // 使能状态
    AP_Int8 _enabled;

    // 控制目标
    float _target_pitch;      // 目标俯仰角 (弧度)
    float _target_yaw_rate;   // 目标偏航角速率 (弧度/秒)
    float _body_height_cmd_mm; // 目标腿高 (mm)
    float _lift_cmd_mm;        // 目标抬腿量 (mm)

    // 参数组
    AP_Fly_Wheel_Leg_CTRL_Params    _ctrl_params; // LQR控制参数
    AP_Fly_Wheel_Leg_CHANNEL_Params _channel_params; // 通道配置
    AP_Fly_Wheel_Leg_SYS_Params     _sys_params; // 机构参数

    // 遥控输入处理
    void read_radio_input();

    // 平衡控制器访问
    AP_FlyWheelLeg_Backend& get_balance_controller() { return *_balance_controller; }

    // 五连杆腿控制
    AP_FlyWheelLeg_Leg _leg_controller;
};
