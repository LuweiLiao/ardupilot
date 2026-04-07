// 飞轮腿平衡机器人主控制器实现文件
// 负责管理飞轮腿平衡机器人的整体控制逻辑，包括双环 PID 平衡控制、遥控器输入处理等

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

    // @Param: TEST
    // @DisplayName: 轮部直通测试模式
    // @Description: 置1后关闭自平衡，固定腿部高度，油门直接映射为左右轮相同扭矩，便于测试达妙CAN链路
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("TEST", 2, AP_Fly_Wheel_Leg, _wheel_test_mode, 0),

    // @Param: TEST_TAU
    // @DisplayName: 轮部测试最大扭矩
    // @Description: 轮部直通测试模式下，油门满量程对应的单侧电机最大扭矩
    // @Units: Nm
    // @Range: 0.1 20
    // @User: Advanced
    AP_GROUPINFO("TEST_TAU", 3, AP_Fly_Wheel_Leg, _wheel_test_torque_max, 2.0f),

    // @Param: TEST_THR
    // @DisplayName: 轮部测试固定油门
    // @Description: 轮部直通测试模式下，若未配置油门遥控通道，则使用该参数作为固定油门输入，范围为-1到1
    // @Range: -1 1
    // @User: Advanced
    AP_GROUPINFO("TEST_THR", 4, AP_Fly_Wheel_Leg, _wheel_test_throttle_param, 0.0f),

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
    // @Description: 达妙 MIT CAN 轮电机参数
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
    , _target_wheel_speed(0.0f)
    , _target_yaw_rate(0.0f)
    , _wheel_test_throttle_norm(0.0f)
    , _body_height_cmd_mm(0.0f)
    , _lift_cmd_mm(0.0f)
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

    // 读取遥控器输入，更新 _target_wheel_speed / _target_yaw_rate
    read_radio_input();

    // 双环 PID 平衡控制 + 驱动轮 PWM 输出
    _balance_controller->set_targets(_target_wheel_speed, _target_yaw_rate);
    _balance_controller->update();

    // 发送自定义 MAVLink 状态数据（2Hz）
    send_custom_mavlink_data();
}

/**
 * @brief 读取和处理遥控器输入
 */
void AP_Fly_Wheel_Leg::read_radio_input()
{
    const float neutral_body_height_mm = 80.0f;
    const bool wheel_test_without_rc = (_wheel_test_mode.get() > 0) && (_channel_params.throttle_channel <= 0);

    // 遥控器故障保护检测
    if (rc().in_rc_failsafe() && !wheel_test_without_rc) {
        _body_height_cmd_mm = neutral_body_height_mm;
        _lift_cmd_mm        = 0.0f;
        _target_wheel_speed = 0.0f;
        _target_yaw_rate  = 0.0f;
        _wheel_test_throttle_norm = 0.0f;
        return;
    }

    // 读取各通道（hal.rcin 直读，通道号无效时默认 1500）
    // [0]=油门(前进/后退目标轮速)  [1]=俯仰(暂未使用)  [2]=偏航(差速转向)
    const bool has_throttle_channel = _channel_params.throttle_channel > 0;
    uint16_t input_chan[3] = {
        has_throttle_channel ? hal.rcin->read(_channel_params.throttle_channel - 1) : (uint16_t)1500,
        (_channel_params.pitch_channel    > 0) ? hal.rcin->read(_channel_params.pitch_channel    - 1) : (uint16_t)1500,
        (_channel_params.yaw_channel      > 0) ? hal.rcin->read(_channel_params.yaw_channel      - 1) : (uint16_t)1500,
    };

    for (uint8_t i = 0; i < 3; i++) {
        if (input_chan[i] > 1450 && input_chan[i] < 1550) {
            input_chan[i] = 1500;
        }
    }

    float throttle_norm = ((float)input_chan[0] - 1500.0f) / 500.0f;
    const float yaw_norm      = ((float)input_chan[2] - 1500.0f) / 500.0f;
    throttle_norm = constrain_float(throttle_norm, -1.0f, 1.0f);
    if (_wheel_test_mode.get() > 0 && !has_throttle_channel) {
        _wheel_test_throttle_norm = constrain_float(_wheel_test_throttle_param.get(), -1.0f, 1.0f);
    } else {
        _wheel_test_throttle_norm = throttle_norm;
    }

    // ====== 腿部控制（五连杆 2-DOF）======
    // CH_HGH: 基准机体高度(mm)
    // CH_LIFT: 静态横滚高度偏置(mm)
    const float base_body_height_mm = (_channel_params.body_height.get() > 1.0f)
        ? _channel_params.body_height.get()
        : neutral_body_height_mm;
    const float roll_bias_base_mm = _channel_params.left_lift.get();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // Keep the original Gazebo debugging behavior in SITL so leg pose remains
    // adjustable while the wheel speed/yaw loops are exercised.
    const float body_height_delta_mm = throttle_norm * MAX(0.0f, _channel_params.throttle_pitch_max.get());
    const float roll_bias_delta_mm = yaw_norm * MAX(0.0f, _channel_params.throttle_yaw_max.get());
    _body_height_cmd_mm = base_body_height_mm + body_height_delta_mm;
    _lift_cmd_mm = roll_bias_base_mm + roll_bias_delta_mm;
#else
    _body_height_cmd_mm = base_body_height_mm;
    _lift_cmd_mm = roll_bias_base_mm;
#endif

    // ====== 双环 PID 平衡目标（轮子）======
    // 常规模式: 油门通道 → 目标轮速，偏航通道 → 目标偏航角速度
    // 测试模式: 轮扭矩由 _wheel_test_throttle_norm 直接驱动，此处清零速度/偏航目标
    if (_wheel_test_mode.get() > 0) {
        _target_wheel_speed = 0.0f;
        _target_yaw_rate = 0.0f;
    } else {
        const float speed_max_rad_s = MAX(0.0f, _channel_params.speed_max.get());
        const float yaw_rate_max_rad_s = MAX(0.0f, _channel_params.yaw_rate_max.get());
        _target_wheel_speed = throttle_norm * speed_max_rad_s;
        _target_yaw_rate = yaw_norm * yaw_rate_max_rad_s;
    }
}

/**
 * @brief 发送自定义MAVLink数据（2Hz）
 */
void AP_Fly_Wheel_Leg::send_custom_mavlink_data()
{
    static uint32_t _last_custom_send_ms;
    static const char name_enable[10]    = {'F','W','L','_','E','N',0,0,0,0};
    static const char name_speed_tgt[10] = {'F','W','L','_','S','P','D','_','T','G'};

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
            chan, time_boot_ms, name_speed_tgt,
            _target_wheel_speed);
    }
}
