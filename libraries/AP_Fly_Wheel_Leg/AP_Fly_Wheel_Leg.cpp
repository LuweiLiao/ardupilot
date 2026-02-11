// 飞轮腿平衡机器人主控制器实现文件
// 负责管理飞轮腿平衡机器人的整体控制逻辑，包括LQR平衡控制、遥控器输入处理等

#include "AP_Fly_Wheel_Leg.h"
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
 *
 * 初始化飞轮腿平衡机器人的所有成员变量：
 * - 将硬件接口指针设为nullptr，等待init()函数设置
 * - 初始化平衡控制器指针
 * - 设置初始控制目标为零
 * - 加载参数默认值
 */
AP_Fly_Wheel_Leg::AP_Fly_Wheel_Leg()
    : _ahrs(nullptr)           // 姿态航向参考系统指针初始化
    , _motors(nullptr)         // 电机控制接口指针初始化
    , _balance_controller(nullptr) // 平衡控制器指针初始化
    , _target_pitch(0.0f)     // 目标俯仰角（默认0，保持竖直）
    , _target_yaw_rate(0.0f)   // 目标偏航角速率（默认0，不转向）
    , _body_height_cmd_mm(0.0f)
    , _lift_cmd_mm(0.0f)
{
    // 从参数表中加载默认值到成员变量
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief 初始化飞轮腿平衡控制器
 *
 * 设置硬件接口引用，创建平衡控制器实例。
 * 这是系统启动后必须调用的关键函数。
 *
 * @param ahrs 姿态航向参考系统引用，用于获取机体姿态
 * @param motors 电机控制接口引用，用于控制轮子电机
 * @return bool 初始化是否成功，true表示平衡控制器创建成功
 */
bool AP_Fly_Wheel_Leg::init(AP_AHRS_View& ahrs, AP_Motors& motors)
{
    // 保存硬件接口引用
    _ahrs = &ahrs;        // 姿态传感器接口
    _motors = &motors;      // 电机控制接口

    // 创建平衡控制器实例
    _balance_controller = new AP_FlyWheelLeg_Backend();
    if (_balance_controller == nullptr) {
        hal.console->printf("[FlyWheelLeg] Failed to create balance controller\n");
        return false;
    }

    // 初始化平衡控制器
    if (!_balance_controller->init(ahrs)) {
        hal.console->printf("[FlyWheelLeg] Balance controller init failed\n");
        delete _balance_controller;
        _balance_controller = nullptr;
        return false;
    }

    // 绑定参数引用
    _balance_controller->set_params(&_ctrl_params, &_channel_params);
    _leg_controller.set_params(&_sys_params, &_channel_params);
    _body_height_cmd_mm = MAX(0.0f, _channel_params.body_height.get());
    _lift_cmd_mm = MAX(0.0f, _channel_params.left_lift.get());

    hal.console->printf("[FlyWheelLeg] Init OK!\n");
    return true;
}

/**
 * @brief 飞轮腿机器人主更新循环
 *
 * 这是系统的核心更新函数，以固定频率调用（通常200-400Hz），负责：
 * 1. 检查系统使能状态
 * 2. 读取和处理遥控器输入
 * 3. 调用平衡控制器进行LQR控制
 * 4. 输出PWM信号到电机
 * 5. 发送状态信息到地面站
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
    // 这会读取IMU数据和轮子编码器，计算输出扭矩，并输出到电机
    _balance_controller->set_targets(_target_pitch, _target_yaw_rate);
    _balance_controller->update();

    // 五连杆腿控制（使用参数中的高度/抬腿值作为目标）
    _leg_controller.set_target_height(_body_height_cmd_mm, _lift_cmd_mm);
    _leg_controller.update();

    // 发送自定义MAVLink数据（状态信息）
    send_custom_mavlink_data();
}

/**
 * @brief 读取和处理遥控器输入
 *
 * 这是飞轮腿遥控输入处理的核心函数，每周期调用一次，负责：
 * 1. 故障保护检测和安全响应
 * 2. 偏航控制输入处理
 * 3. 俯仰目标调整（可选）
 *
 * PWM信号规范：
 * - 1000μs: 最小值（完全反向）
 * - 1500μs: 中位值（零输入/停止）
 * - 2000μs: 最大值（完全正向）
 * - 1450-1550μs: 死区范围，视为1500μs处理
 *
 * @note 故障保护状态下会立即停止所有运动
 */
void AP_Fly_Wheel_Leg::read_radio_input()
{
    ////////////////////////////////////////////////////////////////////////////////////
    // 第一部分：遥控器故障保护检测
    ////////////////////////////////////////////////////////////////////////////////////
    // 检查遥控器是否处于故障保护状态（信号丢失或超出范围）
    if (rc().in_rc_failsafe()) {
        // 故障保护响应：立即清零所有控制指令，确保机器人安全停止
        _target_pitch    = 0.0f; // 清零俯仰目标
        _target_yaw_rate = 0.0f; // 清零偏航目标
        _body_height_cmd_mm = MAX(0.0f, _channel_params.body_height.get());
        _lift_cmd_mm = 0.0f;
        return;                        // 直接返回，不处理后续输入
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

    ////////////////////////////////////////////////////////////////////////////////////
    // 第二部分：姿态与偏航输入映射
    ////////////////////////////////////////////////////////////////////////////////////
    const float throttle_norm = read_channel_norm(_channel_params.throttle_channel.get());
    float pitch_norm = read_channel_norm(_channel_params.pitch_channel.get());
    const float yaw_norm = read_channel_norm(_channel_params.yaw_channel.get());
    const float roll_norm = read_channel_norm(_channel_params.roll_channel.get());

    // 若未配置独立俯仰通道，则用油门通道给平衡器提供前后倾目标
    if (_channel_params.pitch_channel.get() <= 0) {
        pitch_norm = throttle_norm;
    }

    const float pitch_max_deg = MAX(0.0f, _channel_params.throttle_pitch_max.get());
    const float yaw_max_deg_s = MAX(0.0f, _channel_params.throttle_yaw_max.get());

    _target_pitch = radians(pitch_norm * pitch_max_deg);
    _target_yaw_rate = radians(yaw_norm * yaw_max_deg_s);

    ////////////////////////////////////////////////////////////////////////////////////
    // 第三部分：腿高与抬腿输入映射
    ////////////////////////////////////////////////////////////////////////////////////
    const float body_base_mm = MAX(0.0f, _channel_params.body_height.get());
    const float lift_base_mm = MAX(0.0f, _channel_params.left_lift.get());
    const float body_dyn_mm = fabsf(_channel_params.throttle_x_max.get());
    const float lift_dyn_mm = fabsf(_channel_params.throttle_roll_max.get());

    _body_height_cmd_mm = MAX(0.0f, body_base_mm + throttle_norm * body_dyn_mm);
    _lift_cmd_mm = MAX(0.0f, lift_base_mm + roll_norm * lift_dyn_mm);
}

/**
 * @brief 发送自定义MAVLink数据
 *
 * 定期发送飞轮腿机器人的状态信息到地面站，主要用于：
 * 1. 实时监控平衡状态
 * 2. 提供调试和诊断信息
 * 3. 支持地面站显示和日志记录
 *
 * 发送频率限制为2Hz（每500ms一次），避免过多占用通信带宽
 */
void AP_Fly_Wheel_Leg::send_custom_mavlink_data()
{
    static uint32_t _last_custom_send_ms;
    static const char name_enable[10] = {'F','W','L','_','E','N',0,0,0,0};
    static const char name_yaw_rate[10] = {'F','W','L','_','Y','A','W','_','R','T'};

    // 频率控制：限制发送频率为2Hz，避免通信拥塞
    if (AP_HAL::millis() - _last_custom_send_ms < 500) {
        return;
    }
    _last_custom_send_ms = AP_HAL::millis();

    // 获取当前系统时间（毫秒）
    uint32_t time_boot_ms = AP_HAL::millis();

    // 遍历所有MAVLink通信通道
    for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
        // 检查该通道是否活跃（有设备连接）
        if (!(GCS_MAVLINK::active_channel_mask() & (1U << i))) {
            continue;
        }

        // 获取通道标识符
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);

        // 发送使能状态
        mavlink_msg_named_value_int_send(
            chan,                    // MAVLink通道
            time_boot_ms,            // 时间戳
            name_enable,            // 数据名称标识符（飞轮腿使能状态）
            (int32_t)(_enabled ? 1 : 0) // 使能状态的整数值
        );

        // 发送目标偏航角速率
        mavlink_msg_named_value_float_send(
            chan,                        // MAVLink通道
            time_boot_ms,                // 时间戳
            name_yaw_rate,               // 数据名称标识符（目标偏航角速率）
            _target_yaw_rate             // 目标偏航角速率（弧度/秒）
        );
    }
}
