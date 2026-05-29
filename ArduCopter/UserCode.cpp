#include "Copter.h"

// 钩子（Hook）机制：允许在 ArduPilot 默认流程中插入自定义代码，用于扩展/修改功能。
// 典型用途：初始化自定义硬件、注入高频控制逻辑、响应遥控开关等。

// 定义点：AP_MotorsTailsitter.cpp 通过 extern 引用此全局，用于
// "机体模式通道 < 1800 且处于低 spool 状态时禁用 tilt 执行器" 的门控。
// 当前默认 0；若需生效，用户可在 userhook_init/userhook_FastLoop 中赋值为对应 RC 通道号。
uint16_t qrud_mode_channel;

#ifdef USERHOOK_INIT
void Copter::userhook_init()
{
    // put your initialisation code here
    // this will be called once at start-up
}
#endif

#ifdef USERHOOK_FASTLOOP
void Copter::userhook_FastLoop()
{
    // 飞行轮腿：500Hz 快循环驱动 AP_Fly_Wheel_Leg 的自平衡/轮控/腿部 PWM 输出链路
    flywheel_leg.update();
}
#endif

#ifdef USERHOOK_50HZLOOP
void Copter::userhook_50Hz()
{
    static uint32_t last_flight_state_report_ms;
    static int8_t   last_flying_state = -1;

    const bool    flying = !ap.land_complete;
    const int8_t  flying_state = flying ? 1 : 0;
    const uint32_t now_ms = AP_HAL::millis();

    if (flying_state != last_flying_state || now_ms - last_flight_state_report_ms >= 1000U) {
        last_flying_state = flying_state;
        last_flight_state_report_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_INFO,
                        "[FWL] %s lc=%d",
                        flying ? "TAKEOFF" : "NOT_TAKEOFF",
                        (int)ap.land_complete);
    }
}
#endif

#ifdef USERHOOK_MEDIUMLOOP
void Copter::userhook_MediumLoop()
{
    // put your 10Hz code here
}
#endif

#ifdef USERHOOK_SLOWLOOP
void Copter::userhook_SlowLoop()
{
    // put your 3.3Hz code here
}
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
void Copter::userhook_SuperSlowLoop()
{
    // put your 1Hz code here
}
#endif

#ifdef USERHOOK_AUXSWITCH
void Copter::userhook_auxSwitch1(const RC_Channel::AuxSwitchPos ch_flag)
{
    // put your aux switch #1 handler here (CHx_OPT = 47)
}

void Copter::userhook_auxSwitch2(const RC_Channel::AuxSwitchPos ch_flag)
{
    // put your aux switch #2 handler here (CHx_OPT = 48)
}

void Copter::userhook_auxSwitch3(const RC_Channel::AuxSwitchPos ch_flag)
{
    // put your aux switch #3 handler here (CHx_OPT = 49)
}
#endif
