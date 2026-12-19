#pragma once

#include <AP_Param/AP_Param.h>

/// M22 定点变姿和关节舵机参数。
/// 存放在 Copter 的 TriTiltState 里，参数组 TTLT_（ArduCopter/tri_tilt_params.cpp），
/// 电机后端 AP_MotorsTri_M22 通过 set_tilt_params() 拿到指针后只读。
/// 不再挂在 MOT_ 下：MOT_ 只留电机混控参数。
struct AP_MotorsTri_M22_TiltParams {
    // 关节顺序和 AP_MotorsTri_M22::TiltIndex 一致：0 右 pitch、1 右 roll、2 左 pitch、3 左 roll
    static constexpr uint8_t NUM_JOINTS = 4;

    // Measured roll stops are -14.6/+15.6 deg. Keep a margin in both directions.
    static constexpr float ROLL_JOINT_LIMIT_DEG = 12.0f;

    AP_Int8  enable;                    // TTLT_ENABLE：定点变姿总开关（pitch 补偿 + 前向力）
    AP_Float pit_max;                   // TTLT_PIT_MAX：俯仰偏置最大值（度）
    AP_Float fwd_fact;                  // TTLT_FWD_FACT：前向力系数
    AP_Int8  lat_en;                    // TTLT_LAT_EN：侧向力开关
    AP_Float lat_fact;                  // TTLT_LAT_FACT：侧向力系数
    AP_Float jnt_pit_max;               // TTLT_JNT_PIT_MAX：pitch 关节角度限幅（度）
    AP_Float jnt_rol_max;               // TTLT_JNT_ROL_MAX：roll 关节角度限幅（度）
    AP_Int8  svo_rev[NUM_JOINTS];       // TTLT_SVO_xx_REV：关节反向
    AP_Float svo_off[NUM_JOINTS];       // TTLT_SVO_xx_OFF：关节零位偏置（厘度）
};
