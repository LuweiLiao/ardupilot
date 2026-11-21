#include "Copter.h"

#if AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)

const AP_Param::GroupInfo TriTiltState::var_info[] = {

    // @Param: RATE_MAX
    // @DisplayName: Tilt pitch max rate
    // @Description: Maximum tilt servo pitch rate for manual RC control. RC stick full deflection commands this rate.
    // @Units: deg/s
    // @Range: 0.5 90
    // @User: Standard
    AP_GROUPINFO("RATE_MAX", 1, TriTiltState, rate_max, 10.0f),

    // @Param: RTZ_RATE
    // @DisplayName: Tilt return to zero rate
    // @Description: Tilt servo pitch rate used when returning to the zero position.
    // @Units: deg/s
    // @Range: 0.5 30
    // @User: Standard
    AP_GROUPINFO("RTZ_RATE", 2, TriTiltState, rtz_rate, 5.0f),

    // @Param: EST
    // @DisplayName: 俯仰偏置的实现方式
    // @Description: 0 旋转 IMU 和罗盘读数，EKF 估计虚拟姿态；1 EKF 估计真实姿态，偏置加在控制器使用的 AHRS 视图上。只对 M22 生效，上锁时切换才起作用
    // @Values: 0:Rotate IMU and compass, 1:AHRS view trim
    // @User: Advanced
    AP_GROUPINFO("EST", 3, TriTiltState, est_mode, 0),

    // @Param: MAGB_YAW
    // @DisplayName: 大角度变姿前要求的航向变化
    // @Description: EKF 用磁力计定航向时，只俯仰不转航向，航向误差和机体 Y 轴磁零偏分不开，EKF 学磁零偏时航向会漂。起飞后（EKF 空中航向对准之后）航向转离起点超过这个角度，才允许俯仰偏置超过 TTLT_MAGB_PIT。EKF 航向重置或 COMPASS_OFS 改变后重新计算。用 GPS 等非磁力计航向时不检查。0 不检查。只对 M22 生效
    // @Units: deg
    // @Range: 0 180
    // @User: Advanced
    AP_GROUPINFO("MAGB_YAW", 4, TriTiltState, magb_yaw, 90.0f),

    // @Param: MAGB_PIT
    // @DisplayName: 航向变化不够时的最大俯仰偏置
    // @Description: 见 TTLT_MAGB_YAW。如果已经超过这个角度（例如飞行中 EKF 航向重置），保持当前角度，只是不让继续增大
    // @Units: deg
    // @Range: 0 90
    // @User: Advanced
    AP_GROUPINFO("MAGB_PIT", 5, TriTiltState, magb_pit, 20.0f),

    // @Param: MAGB_SAVE
    // @DisplayName: 上锁时保存学到的磁零偏
    // @Description: 1 时，航向已经转够 TTLT_MAGB_YAW、俯仰偏置为 0、EKF 机体磁零偏方差足够小（各轴标准差小于 6 mGauss）时记下学到的零偏，上锁时写入 EKF 正在用的那个磁力计的 COMPASS_OFS，下次开机从更准的值开始。只对 M22 生效
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("MAGB_SAVE", 6, TriTiltState, magb_save, 0),

    // @Param: MAGC_RUN
    // @DisplayName: 开始地面磁干扰学习
    // @Description: 设为 1 开始。要求上锁、电机不转、飞机放稳并远离钢铁。两臂 pitch 舵机依次转到 0、-15...-90、0、15...90、0 度，每个角度停 3.5 s，记录各磁力计读数，拟合干扰 = A·(1-cosα) + B·sinα + C·(1-cos2α) + D·sin2α，保存到 TTLT_MCn_A~D 并把 TTLT_MAGC_EN 设为 1。飞机被移动、三次 0° 读数相差超过 3 mGauss、或拟合残差超过 5 mGauss 时失败，不保存。结束后自动回 0。只对 M22 生效
    // @Values: 0:Idle, 1:Start
    // @User: Advanced
    AP_GROUPINFO("MAGC_RUN", 7, TriTiltState, magc_run, 0),

    // @Param: MAGC_EN
    // @DisplayName: 按舵机角补偿电机舱磁干扰
    // @Description: 1 时按两臂 pitch 舵机指令角和 TTLT_MCn_A~D 从磁力计读数里减掉电机舱干扰。地面学习成功后自动设为 1
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("MAGC_EN", 8, TriTiltState, magc_en, 0),

    // @Param: MC1_A
    // @DisplayName: 磁力计 1 电机舱干扰 cos 项
    // @Description: 干扰 = A·(1-cosα) + B·sinα + C·(1-cos2α) + D·sin2α，α 为两臂 pitch 舵机角，由 TTLT_MAGC_RUN 学习
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC1_A", 9, TriTiltState, magc_a[0], 0),

    // @Param: MC1_B
    // @DisplayName: 磁力计 1 电机舱干扰 sin 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC1_B", 10, TriTiltState, magc_b[0], 0),

    // @Param: MC2_A
    // @DisplayName: 磁力计 2 电机舱干扰 cos 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC2_A", 11, TriTiltState, magc_a[1], 0),

    // @Param: MC2_B
    // @DisplayName: 磁力计 2 电机舱干扰 sin 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC2_B", 12, TriTiltState, magc_b[1], 0),

    // @Param: MC3_A
    // @DisplayName: 磁力计 3 电机舱干扰 cos 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC3_A", 13, TriTiltState, magc_a[2], 0),

    // @Param: MC3_B
    // @DisplayName: 磁力计 3 电机舱干扰 sin 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC3_B", 14, TriTiltState, magc_b[2], 0),

    // @Param: MC1_C
    // @DisplayName: 磁力计 1 电机舱干扰二阶 cos 项
    // @Description: 干扰的二阶项 C·(1-cos2α) + D·sin2α，磁源中心离 pitch 转轴有距离时不为 0
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC1_C", 15, TriTiltState, magc_c[0], 0),

    // @Param: MC1_D
    // @DisplayName: 磁力计 1 电机舱干扰二阶 sin 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC1_D", 16, TriTiltState, magc_d[0], 0),

    // @Param: MC2_C
    // @DisplayName: 磁力计 2 电机舱干扰二阶 cos 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC2_C", 17, TriTiltState, magc_c[1], 0),

    // @Param: MC2_D
    // @DisplayName: 磁力计 2 电机舱干扰二阶 sin 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC2_D", 18, TriTiltState, magc_d[1], 0),

    // @Param: MC3_C
    // @DisplayName: 磁力计 3 电机舱干扰二阶 cos 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC3_C", 19, TriTiltState, magc_c[2], 0),

    // @Param: MC3_D
    // @DisplayName: 磁力计 3 电机舱干扰二阶 sin 项
    // @Units: mGauss
    // @User: Advanced
    AP_GROUPINFO("MC3_D", 20, TriTiltState, magc_d[2], 0),

    AP_GROUPEND
};

TriTiltState::TriTiltState()
    : state(State::IDLE),
      pitch_off_deg(0.0f),
      cmd_pending(false),
      cmd_value(0.0f),
      cmd_rate(0.0f),
      pitch_stick_armed(false),
      rtz_needs_reset(false),
      warn_stick_not_armed_ms(0),
      warn_center_stick_ms(0),
      warn_switch_low_ms(0),
      named_float_send_ms(0),
      contact_float_send_ms(0),
      upper_limit_reported(false),
      lower_limit_reported(false),
      zero_position_reported(false),
      est_view(false),
      magb_observable(false),
      magb_tracking(false),
      magb_yaw_ref_deg(0.0f),
      magb_reset_ms(0),
      magb_was_armed(false),
      magb_save_valid(false),
      magb_save_idx(0),
      warn_magb_ms(0),
      magc_step(0),
      magc_step_ms(0)
{
    AP_Param::setup_object_defaults(this, var_info);
}

#endif  // AP_SCRIPTING_ENABLED && (AP_MOTORS_TRI_TILT_ENABLED || AP_MOTORS_QUAD_TILT_ENABLED || AP_MOTORS_TRI_M22_ENABLED)
