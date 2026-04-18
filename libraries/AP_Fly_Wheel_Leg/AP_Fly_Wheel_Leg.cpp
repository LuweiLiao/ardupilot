// 飞轮腿平衡机器人主控制器实现文件
// 负责管理飞轮腿平衡机器人的整体控制逻辑，包括双环 PID 平衡控制、遥控器输入处理等

#include "AP_Fly_Wheel_Leg.h"
// 在 .cpp 中 include Backend.h（.h 只做前向声明，避免循环依赖）
#include "AP_Fly_Wheel_Leg_Backend.h"
#include <AP_Math/AP_Math.h>

/**
 * @brief 飞轮腿机器人参数表定义
 *
 * 参数通过AP_PARAM系统自动保存到EEPROM中
 */
const AP_Param::GroupInfo AP_Fly_Wheel_Leg::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: 飞轮腿功能使能
    // @Description: 启用或禁用飞轮腿平衡功能
    // @Values: 0:禁用, 1:启用
    // @User: Advanced
    AP_GROUPINFO("ENABLE", 1, AP_Fly_Wheel_Leg, _enabled, 1),

    // @Param: TEST
    // @DisplayName: 轮部速度测试模式
    // @Description: 置1后关闭自平衡，固定腿部高度，直接使用 TEST_SPD 作为左右轮测试速度命令，便于测试达妙CAN速度链路
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("TEST", 2, AP_Fly_Wheel_Leg, _wheel_speed_test_mode, 0),

    // @Param: TEST_SPD
    // @DisplayName: 轮部测试速度
    // @Description: 轮部速度测试模式下直接发送给左右轮的目标速度命令，正负号决定前进或后退
    // @Units: rad/s
    // @Range: -30 30
    // @User: Advanced
    AP_GROUPINFO("TEST_SPD", 3, AP_Fly_Wheel_Leg, _wheel_test_speed_cmd, 0.0f),

    // 控制参数组 (10-20)
    // @Group: CTL_
    // @Description: 双环PID平衡控制参数
    AP_SUBGROUPINFO(_ctrl_params, "CTL_", 10, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_CTRL_Params),

    // 通道参数组 (20-30)
    // @Group: CH_
    // @Description: 遥控器通道映射参数，定义各个功能对应的遥控通道
    AP_SUBGROUPINFO(_channel_params, "CH_", 20, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_CHANNEL_Params),

    // 机构参数组 (30-40)
    // @Group: SYS_
    // @Description: 五连杆机构与舵机参数
    AP_SUBGROUPINFO(_sys_params, "SYS_", 30, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_SYS_Params),

    // 达妙轮电机参数组 (40-50)
    // @Group: DM_
    // @Description: 达妙 CAN 速度协议轮电机参数
    AP_SUBGROUPINFO(_damiao_params, "DM_", 40, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_Damiao_Params),

    AP_GROUPEND
};

/**
 * @brief 默认构造函数
 */
AP_Fly_Wheel_Leg::AP_Fly_Wheel_Leg()
    : _ahrs(nullptr)
    , _motors(nullptr)
    , _state{}
    , _balance_controller(nullptr)
    , _balance_armed(true)
    , _wheel_control_mode(WheelControlMode_Auto)
    , _master_mode(MasterMode_Ground)
    , _flight_leg_mode(FlightLegMode_Flying)
    , _target_wheel_speed(0.0f)
    , _turn_command(0.0f)
    , _leg_base_pwm_cmd_us(1500.0f)
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief 初始化飞轮腿平衡控制器
 *
 * @param ahrs   姿态航向参考系统引用
 * @param motors 电机控制接口引用
 * @return bool 初始化成功返回 true
 */
bool AP_Fly_Wheel_Leg::init(AP_AHRS_View& ahrs, AP_Motors& motors)
{
    _ahrs   = &ahrs;
    _motors = &motors;

    // 初始化双环 PID 平衡控制器后端
    _balance_controller = new AP_Fly_Wheel_Leg_Backend(*this, _state, ahrs, motors);
    if (_balance_controller == nullptr) {
        hal.console->printf("[FlyWheelLeg] Failed to create balance controller\n");
        return false;
    }
    if (!_balance_controller->init()) {
        hal.console->printf("[FlyWheelLeg] Balance controller init failed\n");
        delete _balance_controller;
        _balance_controller = nullptr;
        return false;
    }
    _balance_controller->set_params(&_ctrl_params, &_channel_params);

    hal.console->printf("[FlyWheelLeg] Dual PID Balance Controller - Init OK!\n");
    return true;
}

/**
 * @brief 飞轮腿机器人主更新循环（100Hz）
 */
void AP_Fly_Wheel_Leg::update()
{
    if (!_enabled) {
        if (_balance_controller != nullptr) {
            _balance_controller->stop();
        }
        return;
    }

    if (_balance_controller == nullptr) {
        return;
    }

    // 读取遥控器输入，更新 _target_wheel_speed / _turn_command
    read_radio_input();

    // 双环 PID 平衡控制 + 驱动轮 PWM 输出
    _balance_controller->set_targets(_target_wheel_speed, _turn_command);
    _balance_controller->update();

}

/**
 * @brief 读取和处理遥控器输入
 */
void AP_Fly_Wheel_Leg::read_radio_input()
{
    const bool wheel_speed_test_mode = (_wheel_speed_test_mode.get() > 0);

    // 遥控器故障保护检测
    if (rc().in_rc_failsafe() && !wheel_speed_test_mode) {
        _balance_armed = false;
        _wheel_control_mode = WheelControlMode_Lock;
        _master_mode = MasterMode_Ground;
        _flight_leg_mode = FlightLegMode_Flying;
        _leg_base_pwm_cmd_us = 1500.0f;
        _target_wheel_speed = 0.0f;
        _turn_command = 0.0f;
        return;
    }

    // 读取各通道（hal.rcin 直读，通道号无效时默认 1500）
    // [0]=轮部三段模式  [1]=腿部基准PWM  [2]=油门(前进/后退目标轮速)  [3]=偏航(差速转向)
    // [4]=飞行子模式
    const bool has_arm_channel = _channel_params.arm_channel > 0;
    const bool has_height_channel = _channel_params.height_channel > 0;
    const bool has_throttle_channel = _channel_params.throttle_channel > 0;
    const bool has_fly_mode_channel = _channel_params.fly_mode_channel > 0;
    uint16_t input_chan[5] = {
        has_arm_channel ? hal.rcin->read(_channel_params.arm_channel - 1) : (uint16_t)2000,
        has_height_channel ? hal.rcin->read(_channel_params.height_channel - 1) : (uint16_t)1500,
        has_throttle_channel ? hal.rcin->read(_channel_params.throttle_channel - 1) : (uint16_t)1500,
        (_channel_params.yaw_channel > 0) ? hal.rcin->read(_channel_params.yaw_channel - 1) : (uint16_t)1500,
        has_fly_mode_channel ? hal.rcin->read(_channel_params.fly_mode_channel - 1) : (uint16_t)1000,
    };

    for (uint8_t i = 1; i < 5; i++) {
        if (input_chan[i] > 1450 && input_chan[i] < 1550) {
            input_chan[i] = 1500;
        }
    }

    if (has_arm_channel) {
        if (input_chan[0] <= 1300) {
            _wheel_control_mode = WheelControlMode_Lock;
        } else if (input_chan[0] >= 1700) {
            _wheel_control_mode = WheelControlMode_Full;
        } else {
            _wheel_control_mode = WheelControlMode_Auto;
        }
    } else {
        _wheel_control_mode = WheelControlMode_Auto;
    }
    _balance_armed = (_wheel_control_mode != WheelControlMode_Lock);

    const bool wheel_drive_mode = (_wheel_control_mode == WheelControlMode_Auto);
    const bool wheel_balance_flight_mode = (_wheel_control_mode == WheelControlMode_Full);

    // 不再使用独立的地面/飞行主模式通道。
    // 三段拨杆高档即进入飞行联动态，低档/中档都保持地面态。
    _master_mode = wheel_balance_flight_mode ? MasterMode_Flight : MasterMode_Ground;
    _flight_leg_mode = (input_chan[4] >= 1500) ? FlightLegMode_LandingReady : FlightLegMode_Flying;

    float throttle_norm = ((float)input_chan[2] - 1500.0f) / 500.0f;
    const float yaw_norm = ((float)input_chan[3] - 1500.0f) / 500.0f;
    throttle_norm = constrain_float(throttle_norm, -1.0f, 1.0f);

    // ====== 腿部控制（主动杆直接 PWM）======
    const float leg_pwm_from_rc_us = constrain_float((float)input_chan[1], 1000.0f, 2000.0f);

    if (_master_mode == MasterMode_Flight) {
        // 飞行模式下仍允许操纵腿部舵机：
        // 1. 如果配置了独立腿部通道，则继续直接读取该通道的 PWM；
        // 2. 若未配置腿部通道，才退回到固定飞行/降落姿态。
        if (has_height_channel) {
            _leg_base_pwm_cmd_us = leg_pwm_from_rc_us;
        } else {
            const float flight_pose_pwm = (_flight_leg_mode == FlightLegMode_LandingReady) ?
                                              (float)_sys_params.FLY_LAND_PWM.get() :
                                              (float)_sys_params.FLY_PWM.get();
            _leg_base_pwm_cmd_us = constrain_float(flight_pose_pwm, 1000.0f, 2000.0f);
        }
    } else {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        // SITL 下仅在中档轮腿地面模式保留“油门微调腿部PWM”的旧调试行为。
        // 高档需要把摇杆留给四旋翼，因此即使没有独立腿部通道也不再占用油门杆。
        if (has_height_channel) {
            _leg_base_pwm_cmd_us = leg_pwm_from_rc_us;
        } else if (wheel_drive_mode) {
            const float leg_pwm_delta_us = throttle_norm * MAX(0.0f, _channel_params.throttle_pitch_max.get());
            _leg_base_pwm_cmd_us = 1500.0f + leg_pwm_delta_us;
        } else {
            _leg_base_pwm_cmd_us = 1500.0f;
        }
#else
        _leg_base_pwm_cmd_us = has_height_channel ? leg_pwm_from_rc_us : 1500.0f;
#endif
    }

    // ====== 双环 PID 平衡目标（轮子）======
    // 地面模式: 油门通道 → 目标轮速，偏航通道 → 开环转向指令
    // 飞行模式: 轮部只保留“站立/联动”职责，不再把飞行油门和偏航映射给轮子
    // 速度测试模式: 后端直接用 TEST_SPD 生成轮速命令，此处清零闭环目标
    if (!_balance_armed) {
        _target_wheel_speed = 0.0f;
        _turn_command = 0.0f;
    } else if (wheel_speed_test_mode) {
        _target_wheel_speed = 0.0f;
        _turn_command = 0.0f;
    } else if (wheel_drive_mode) {
        const float speed_max_rad_s = MAX(0.0f, _channel_params.speed_max.get());
        const float turn_command_max = MAX(0.0f, _channel_params.turn_command_max.get());
        _target_wheel_speed = throttle_norm * speed_max_rad_s;
        _turn_command = yaw_norm * turn_command_max;
    } else {
        // 高档只保留零速自平衡，不再读取会与四旋翼冲突的左右手摇杆。
        _target_wheel_speed = 0.0f;
        _turn_command = 0.0f;
    }
}
