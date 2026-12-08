#pragma once

#include <AP_LKJoint/AP_LKJoint_config.h>
#include <AP_Motors/AP_Motors_config.h>

#ifdef HAL_BUILD_AP_PERIPH
#undef AP_VESC_CAN_ENABLED
#define AP_VESC_CAN_ENABLED 0
#elif !defined(AP_VESC_CAN_ENABLED)
#define AP_VESC_CAN_ENABLED (AP_LKJOINT_ENABLED && HAL_CANMANAGER_ENABLED && AP_MOTORS_TRI_M22_ENABLED)
#endif
