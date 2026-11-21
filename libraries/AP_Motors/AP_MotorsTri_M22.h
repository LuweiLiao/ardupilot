/// @file	AP_MotorsTri_M22.h
/// @brief	M22 倾转三旋翼：左右臂各有 pitch + roll 两级倾转、臂端共轴双桨；后臂固定单桨，可正反转
#pragma once

#include "AP_Motors_config.h"

#if AP_MOTORS_TRI_M22_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <SRV_Channel/SRV_Channel.h>
#include "AP_MotorsMatrix.h"

// 倾转舵机默认输出口，可用 SERVOx_FUNCTION 覆盖
// 专用功能号（SRV_Channel.h 中 190-193）：右 pitch=k_m22_rightPitch，右 roll=k_m22_rightRoll，
//                左 pitch=k_m22_leftPitch，左 roll=k_m22_leftRoll
#define AP_MOTORS_TRI_M22_SERVO_RP   CH_6
#define AP_MOTORS_TRI_M22_SERVO_RR   CH_7
#define AP_MOTORS_TRI_M22_SERVO_LP   CH_8
#define AP_MOTORS_TRI_M22_SERVO_LR   CH_9

// 倾转角物理上限（度）
#define AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX  180
#define AP_MOTORS_TRI_M22_ROLL_ANGLE_MAX   90

/// @class      AP_MotorsTri_M22
/// @details    电机：0 右上、1 右下、2 左上、3 左下（共轴，上下反转）、4 后桨（可正反转，PWM 1500 停转）
///             舵机：0 右 pitch、1 右 roll、2 左 pitch、3 左 roll（roll 挂在 pitch 件上）
///             定点变姿：pitch 舵机反向补偿机体俯仰，推力矢量保持朝上；前向力/侧向力由倾转角给出
class AP_MotorsTri_M22 : public AP_MotorsMatrix {
public:

    AP_MotorsTri_M22(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT) :
        AP_MotorsMatrix(speed_hz)
    {
        AP_Param::setup_object_defaults(this, var_info);
    };

    enum MotorIndex {
        R_UP   = 0,   // 右臂上桨
        R_DOWN = 1,   // 右臂下桨
        L_UP   = 2,   // 左臂上桨
        L_DOWN = 3,   // 左臂下桨
        REAR   = 4,   // 后桨（可正反转）
        MotorIndex_COUNT,
    };

    enum TiltIndex {
        R_PITCH = 0,  // 右臂 pitch
        R_ROLL  = 1,  // 右臂 roll
        L_PITCH = 2,  // 左臂 pitch
        L_ROLL  = 3,  // 左臂 roll
        TiltIndex_COUNT,
    };

    void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
    void set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type) override;
    void set_update_rate(uint16_t speed_hz) override;
    void output_to_motors() override;
    uint32_t get_motor_mask() override;
    bool arming_checks(size_t buflen, char *buffer) const override;

    static const struct AP_Param::GroupInfo var_info[];

    // 与 AP_MotorsTri_Tilt 相同的接口，6DoF 姿态控制器和 tritilt_update() 通过它们工作
    void set_roll_pitch(float roll_deg, float pitch_deg) override;
    virtual int8_t get_tilt_enable() override { return _tilt_enable.get(); }
    virtual int8_t get_lateral_enable() override { return _lateral_enable.get(); }
    virtual float get_tilt_max_deg() override { return _tilt_pitch_off_max_deg.get(); }
    float get_est_body_x_thrust_ratio() const override { return _est_body_x_thrust_ratio; }
    float get_tilt_arm_pitch_rad() const override { return 0.5f * (_tilt_angle_rad[R_PITCH] + _tilt_angle_rad[L_PITCH]); }
    void set_tilt_servo_cal(bool active, float arm_pitch_rad) override { _servo_cal_active = active; _servo_cal_pitch_rad = arm_pitch_rad; }
    bool thrust_dir_supported() const override { return _alloc_enable.get() == 1 && _alloc_force3d.get() == 1; }

    // 输出一路倾转舵机，svo_out_cd 单位厘度，内部处理反向和零位偏置
    void servoOutput(enum TiltIndex servo_index, float svo_out_cd);

protected:
    void setup_motors(motor_frame_class frame_class, motor_frame_type frame_type) override;
    void output_armed_stabilizing() override;
    void thrust_compensation(void) override;

    const char* _get_frame_string() const override { return "TRI_M22"; }
    const char* get_type_string() const override { return "M22-Tilt"; }

    // motor_seq 1-5 测电机，6-9 测舵机
    virtual void _output_test_seq(uint8_t motor_seq, int16_t pwm) override;

    // 当前姿态偏置，弧度
    float _roll_offset;
    float _pitch_offset;

private:

    // 参数
    AP_Float _pitch_angle_max;        // pitch 舵机角度限幅（度）
    AP_Float _roll_angle_max;         // roll 舵机角度限幅（度）
    AP_Float _yaw_torque_factor;      // 共轴差速偏航系数
    AP_Int8  _servo_rev[TiltIndex_COUNT];   // 4 路舵机反向（0 正常，1 反向）
    AP_Float _servo_offset[TiltIndex_COUNT]; // 4 路舵机零位偏置（厘度）
    AP_Float _tilt_pitch_off_max_deg; // RC7 最大俯仰偏置（度）
    AP_Int8  _tilt_enable;            // 定点变姿总开关
    AP_Int8  _lateral_enable;         // 侧向力开关
    AP_Float _forward_factor;         // 前向力系数
    AP_Float _lateral_factor;         // 侧向力系数
    AP_Int8  _rear_reversible;        // 后桨是否按可正反转输出（1 是，PWM 1500 停转）

    // 力和力矩分配（MOT_ALC_EN=1）的参数，位置都相对质心，前右下机体系，单位 m
    AP_Int8  _alloc_enable;           // 0 用旧混控，1 用力和力矩分配
    AP_Float _alloc_tangential_w;     // 臂端切向力的权重，越大越少用差动倾转出偏航
    AP_Float _arm_x;                  // 右臂推力作用点（左臂 y 取反）
    AP_Float _arm_y;
    AP_Float _arm_z;
    AP_Float _rear_x;                 // 后桨推力作用点
    AP_Float _rear_z;
    AP_Float _alloc_km;               // 反扭矩和推力之比，m
    AP_Float _rear_thrust_ratio;      // 后桨最大推力 / 单个前桨最大推力
    AP_Int8  _alloc_force3d;          // 1 时位置环直接给三维推力方向（6DoF 姿态控制器按当前姿态转到控制系）

    // 力和力矩分配；矩阵求逆失败时返回 false，由调用方退回旧混控
    bool output_armed_wrench_alloc();

    // 计算结果
    float _thrust[MotorIndex_COUNT];          // 4 个共轴电机 0..1；后桨为 -1..1
    float _tilt_angle_rad[TiltIndex_COUNT];   // 4 路舵机角度，弧度
    float _rpy_out[MotorIndex_COUNT];         // 混控后的 RPY 输出（不含油门）

    float _est_body_x_thrust_ratio;
    bool  _servos_assigned;
    uint32_t _servo_log_us;
    bool  _servo_cal_active;          // 上锁时的舵机学习覆盖（set_tilt_servo_cal）
    float _servo_cal_pitch_rad;

    // 旧混控；output_armed_stabilizing 在力和力矩分配不可用时调用
    void output_armed_legacy();
    // 记录 M22S 日志
    void log_servo_cmd();

    // 当前俯仰偏置（度），兼容 IMU 旋转和 AHRS 视图两种实现
    float frame_pitch_offset_deg() const;
};

#endif  // AP_MOTORS_TRI_M22_ENABLED
