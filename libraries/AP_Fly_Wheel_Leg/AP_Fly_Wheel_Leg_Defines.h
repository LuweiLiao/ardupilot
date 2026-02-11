#pragma once

// 腿部索引枚举
enum AP_Fly_Wheel_Leg_Index {
    AP_FLY_WHEEL_LEG_L = 0, // 左腿 (Right Front)
    AP_FLY_WHEEL_LEG_R,     // 右腿 (Left Back)
    AP_FLY_WHEEL_LEG_ALL,   // 腿的总数（2条腿）
};

// 步态类型枚举
enum AP_Fly_Wheel_Leg_GaitType {
    AP_FLY_WHEEL_LEG_GAIT_SCROLL = 0, // 对角步态（trot步态）
    AP_FLY_WHEEL_LEG_GAIT_WALK   = 1, // 波浪步态（crawl步态）

    AP_FLY_WHEEL_LEG_GAIT_COUNT, // 步态总数
};

// 使用 AP_FLY_WHEEL_LEG_Defines.h 中定义的枚举类型
typedef AP_Fly_Wheel_Leg_GaitType FlyWheelLeg_GaitType;
typedef AP_Fly_Wheel_Leg_Index    FlyWheelLeg_LegIndex;

// 统一的常量定义
#define AP_FLY_WHEEL_LEG_SPEED_HZ_DEFAULT   25.0f // 默认步态频率（Hz）
#define AP_FLY_WHEEL_LEG_STEP_TOTAL_DEFAULT 24    // 默认步态总步数
