// 飞轮腿机器人日志和能耗统计实现。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>

namespace
{

constexpr uint32_t FWL_LOG_PERIOD_US = 20000U;

}

void AP_Fly_Wheel_Leg::write_log_if_needed(uint64_t now_us)
{
    if (now_us - _last_log_us >= FWL_LOG_PERIOD_US) {
        _last_log_us = now_us;
        write_ground_jump_log(now_us);
        write_energy_log(now_us);
        write_paper_log(now_us);
        write_wheel_torque_log(now_us);
        write_qp_benchmark_log(now_us);
        write_log(now_us);
    }
}

/**
 * @brief 电池瞬时功率采样与两个独立能量窗口的累计积分
 *
 * 每个主循环周期调用一次，使用实际 dt 积分，避免短时跳跃功率脉冲被漏采。
 */
void AP_Fly_Wheel_Leg::update_energy_accounting(float dt_s)
{
    const AP_BattMonitor &battery = AP::battery();
    _batt_voltage_v = battery.voltage();
    if (!battery.current_amps(_batt_current_a)) {
        _batt_current_a = 0.0f;
    }
    _batt_power_w = MAX(0.0f, _batt_voltage_v) * _batt_current_a;

    const float safe_dt = MAX(dt_s, 0.0f);
    if (_jump_energy_capture_active) {
        _jump_energy_j += _batt_power_w * safe_dt;
        _jump_energy_peak_power_w = MAX(_jump_energy_peak_power_w, _batt_power_w);
    }
    if (_wheel_control_mode == WheelControlMode_Flight) {
        _flight_energy_j += _batt_power_w * safe_dt;
        _flight_energy_peak_power_w = MAX(_flight_energy_peak_power_w, _batt_power_w);
    }
}

void AP_Fly_Wheel_Leg::write_energy_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().Write("FWLE",
                       "TimeUS,Volt,Curr,Pow,EJ,JPk,JAct,EF,FPk,FAct",
                       "Qfffffffff",
                       now_us,
                       _batt_voltage_v,
                       _batt_current_a,
                       _batt_power_w,
                       _jump_energy_j,
                       _jump_energy_peak_power_w,
                       _jump_energy_capture_active ? 1.0f : 0.0f,
                       _flight_energy_j,
                       _flight_energy_peak_power_w,
                       (_wheel_control_mode == WheelControlMode_Flight) ? 1.0f : 0.0f);
#else
    (void)now_us;
#endif
}

void AP_Fly_Wheel_Leg::write_paper_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    const bool jump_valid = _ground_jump_log_valid;
    AP::logger().Write("FWLP",
                       "TimeUS,PtT,PtA,XRef,ZRef,XAct,ZAct,ThSum,LegPWM,JV",
                       "Qfffffffff",
                       now_us,
                       degrees(pitch_target),
                       degrees(pitch),
                       jump_valid ? _ground_jump_log_data.target_pos_x_m : 0.0f,
                       jump_valid ? _ground_jump_log_data.target_pos_z_m : 0.0f,
                       jump_valid ? _ground_jump_log_data.actual_pos_x_m : 0.0f,
                       jump_valid ? _ground_jump_log_data.actual_pos_z_m : 0.0f,
                       _rotor_thrust_sum_limited,
                       _leg_height_target_pwm,
                       jump_valid ? 1.0f : 0.0f);
#else
    (void)now_us;
#endif
}

// 轮电机扭矩/转速反馈日志：TqL/TqR 为达妙反馈扭矩(N·m)，VL/VR 为轮速反馈(rad/s)，
// 均已按 TIRE_*_DIR 转成机体前进方向为正，可直接相乘得到单轮机械功率。
void AP_Fly_Wheel_Leg::write_wheel_torque_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    AP::logger().Write("FWLT",
                       "TimeUS,TqL,TqR,VL,VR,SL,SR,Flt,RcL,RcR,Eng,AtD",
                       "QffffBBBHHBf",
                       now_us,
                       _left_wheel_torque_nm,
                       _right_wheel_torque_nm,
                       _left_wheel_speed_body,
                       _right_wheel_speed_body,
                       _wheel_status[0],                     // FWLT.SL：左轮达妙状态码，1=使能 0=失能 8~E=故障 255=反馈超时
                       _wheel_status[1],                     // FWLT.SR：右轮达妙状态码
                       (uint8_t)(_wheel_fault ? 1 : 0),      // FWLT.Flt：轮电机故障标志（平衡控制冻结）
                       _wheel_recover_count[0],              // FWLT.RcL：左轮累计自动清错/重新使能次数
                       _wheel_recover_count[1],              // FWLT.RcR：右轮累计自动清错/重新使能次数
                       (uint8_t)(_balance_engaged ? 1 : 0),  // FWLT.Eng：起步保护已接管平衡标志
                       _att_diff_deg);                       // FWLT.AtD：EKF 与 DCM（平衡用姿态）俯仰/横滚最大偏差，单位 deg
#else
    (void)now_us;
#endif
}

void AP_Fly_Wheel_Leg::write_ground_jump_log(uint64_t now_us) const
{
#if HAL_LOGGING_ENABLED
    if (!_ground_jump_log_valid) {
        return;
    }

    AP::logger().Write("FWLJ",
                       "TimeUS,Q,XPt,XP,XVt,XV,XAt,XA,ZPt,ZP,ZVt,ZV,ZAt,ZA,Thr,Rf",
                       "Qfffffffffffffff",
                       now_us,
                       _ground_jump_log_data.q,
                       _ground_jump_log_data.target_pos_x_m,
                       _ground_jump_log_data.actual_pos_x_m,
                       _ground_jump_log_data.target_vel_x_m_s,
                       _ground_jump_log_data.actual_vel_x_m_s,
                       _ground_jump_log_data.target_accel_x_mss,
                       _ground_jump_log_data.actual_accel_x_mss,
                       _ground_jump_log_data.target_pos_z_m,
                       _ground_jump_log_data.actual_pos_z_m,
                       _ground_jump_log_data.target_vel_z_m_s,
                       _ground_jump_log_data.actual_vel_z_m_s,
                       _ground_jump_log_data.target_accel_z_mss,
                       _ground_jump_log_data.actual_accel_z_mss,
                       _ground_jump_log_data.throttle,
                       _ground_jump_log_data.range_m);
#else
    (void)now_us;
#endif
}
