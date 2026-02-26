// 飞轮腿平衡机器人主控制器实现文件
// 负责管理飞轮腿平衡机器人的整体控制逻辑，包括LQR平衡控制、遥控器输入处理等

#include "AP_Fly_Wheel_Leg.h"
// 在 .cpp 中 include Backend.h（.h 只做前向声明，避免循环依赖）
#include "AP_Fly_Wheel_Leg_Backend.h"
#include <GCS_MAVLink/GCS.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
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

    // 控制参数组 (10-20)
    // @Group: CTL_
    // @Description: LQR平衡控制参数
    AP_SUBGROUPINFO(_ctrl_params, "CTL_", 10, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_CTRL_Params),

    // 通道参数组 (20-30)
    // @Group: CH_
    // @Description: 遥控器通道映射参数，定义各个功能对应的遥控通道
    AP_SUBGROUPINFO(_channel_params, "CH_", 20, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_CHANNEL_Params),

    // 机构参数组 (30-40)
    // @Group: SYS_
    // @Description: 五连杆机构与舵机参数
    AP_SUBGROUPINFO(_sys_params, "SYS_", 30, AP_Fly_Wheel_Leg, AP_Fly_Wheel_Leg_SYS_Params),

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
    , _target_pitch(0.0f)
    , _target_yaw_rate(0.0f)
    , _body_height_cmd_mm(0.0f)
    , _lift_cmd_mm(0.0f)
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief 初始化飞轮腿平衡控制器
 *
 * 签名与 system.cpp 调用侧保持一致：flywheel_leg.init(*ahrs_view, *motors)
 *
 * @param ahrs   姿态航向参考系统引用
 * @param motors 电机控制接口引用
 * @return bool 初始化成功返回 true
 */
bool AP_Fly_Wheel_Leg::init(AP_AHRS_View& ahrs, AP_Motors& motors)
{
    // 保存硬件接口引用
    _ahrs   = &ahrs;
    _motors = &motors;

    // 创建平衡控制器后端实例（仿照 AP_QuadRuped 的 Backend 创建方式）
    _balance_controller = new AP_Fly_Wheel_Leg_Backend(*this, _state, ahrs, motors);
    if (_balance_controller == nullptr) {
        hal.console->printf("[FlyWheelLeg] Failed to create balance controller\n");
        return false;
    }

    // 初始化平衡控制器
    if (!_balance_controller->init()) {
        hal.console->printf("[FlyWheelLeg] Balance controller init failed\n");
        delete _balance_controller;
        _balance_controller = nullptr;
        return false;
    }

    // 绑定参数引用
    _balance_controller->set_params(&_ctrl_params, &_channel_params);
    _leg_controller.set_params(&_sys_params, &_channel_params);
    // body_height <= 0 表示 EEPROM 中存的是旧默认值（-1），回退到 80mm 安全高度
    {
        const float h = _channel_params.body_height.get();
        _body_height_cmd_mm = (h > 0.0f) ? h : 80.0f;
    }
    _lift_cmd_mm = MAX(0.0f, _channel_params.left_lift.get());

    hal.console->printf("[FlyWheelLeg] Init OK!\n");
    return true;
}

/**
 * @brief 飞轮腿机器人主更新循环
 */
void AP_Fly_Wheel_Leg::update()
{
    // 检查飞轮腿功能是否已启用
    if (!_enabled) {
        return;
    }

    // 检查平衡控制器是否已初始化
    if (_balance_controller == nullptr) {
        return;
    }

    // 读取并处理遥控器输入数据
    read_radio_input();

    // 调用平衡控制器进行LQR平衡控制
    _balance_controller->set_targets(_target_pitch, _target_yaw_rate);
    _balance_controller->update();

    // 五连杆腿控制
    // 未解锁时也保持默认高度悬停（不跟随遥控器的抬腿指令），避免上电瞬间腿部乱动
    const float lift_cmd = (_motors != nullptr && _motors->armed()) ? _lift_cmd_mm : 0.0f;
    _leg_controller.set_target_height(_body_height_cmd_mm, lift_cmd);
    _leg_controller.update();

    // 发送自定义MAVLink数据（状态信息）
    send_custom_mavlink_data();
}

/**
 * @brief 读取和处理遥控器输入
 */
void AP_Fly_Wheel_Leg::read_radio_input()
{
    // 遥控器故障保护检测
    if (rc().in_rc_failsafe()) {
        _target_pitch    = 0.0f;
        _target_yaw_rate = 0.0f;
        // body_height <= 0 表示 EEPROM 中存的是旧默认值，回退到 80mm 安全高度
        {
            const float h = _channel_params.body_height.get();
            _body_height_cmd_mm = (h > 0.0f) ? h : 80.0f;
        }
        _lift_cmd_mm = 0.0f;
        return;
    }

    auto read_channel_norm = [&](int8_t channel) -> float {
        if (channel <= 0) {
            return 0.0f;
        }
        int16_t pwm = hal.rcin->read(channel - 1);
        if (pwm <= 0) {
            pwm = 1500;
        }
        if (pwm > 1450 && pwm < 1550) {
            pwm = 1500;
        }
        const float norm = ((float)pwm - 1500.0f) / 500.0f;
        return constrain_float(norm, -1.0f, 1.0f);
    };

    const float throttle_norm = read_channel_norm(_channel_params.throttle_channel.get());
    float       pitch_norm    = read_channel_norm(_channel_params.pitch_channel.get());
    const float yaw_norm      = read_channel_norm(_channel_params.yaw_channel.get());
    const float roll_norm     = read_channel_norm(_channel_params.roll_channel.get());

    // 若未配置独立俯仰通道，用油门通道替代
    if (_channel_params.pitch_channel.get() <= 0) {
        pitch_norm = throttle_norm;
    }

    const float pitch_max_deg = MAX(0.0f, _channel_params.throttle_pitch_max.get());
    const float yaw_max_deg_s = MAX(0.0f, _channel_params.throttle_yaw_max.get());

    _target_pitch    = radians(pitch_norm * pitch_max_deg);
    _target_yaw_rate = radians(yaw_norm * yaw_max_deg_s);

    // 腿高与抬腿输入映射
    // body_height <= 0 表示 EEPROM 旧值，回退到 80mm 安全高度
    const float h_param      = _channel_params.body_height.get();
    const float body_base_mm = (h_param > 0.0f) ? h_param : 80.0f;
    const float lift_base_mm = MAX(0.0f, _channel_params.left_lift.get());
    const float body_dyn_mm  = fabsf(_channel_params.throttle_x_max.get());
    const float lift_dyn_mm  = fabsf(_channel_params.throttle_roll_max.get());

    _body_height_cmd_mm = MAX(0.0f, body_base_mm + throttle_norm * body_dyn_mm);
    _lift_cmd_mm        = MAX(0.0f, lift_base_mm + roll_norm * lift_dyn_mm);
}

/**
 * @brief 发送自定义MAVLink数据（2Hz）
 */
void AP_Fly_Wheel_Leg::send_custom_mavlink_data()
{
    static uint32_t _last_custom_send_ms;
    static const char name_enable[10]   = {'F','W','L','_','E','N',0,0,0,0};
    static const char name_yaw_rate[10] = {'F','W','L','_','Y','A','W','_','R','T'};

    if (AP_HAL::millis() - _last_custom_send_ms < 500) {
        return;
    }
    _last_custom_send_ms = AP_HAL::millis();

    uint32_t time_boot_ms = AP_HAL::millis();

    for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
        if (!(GCS_MAVLINK::active_channel_mask() & (1U << i))) {
            continue;
        }
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);

        mavlink_msg_named_value_int_send(
            chan, time_boot_ms, name_enable,
            (int32_t)(_enabled ? 1 : 0));

        mavlink_msg_named_value_float_send(
            chan, time_boot_ms, name_yaw_rate,
            _target_yaw_rate);
    }
}
