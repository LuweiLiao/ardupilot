/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
   M22 倾转三旋翼

   电机：0 右上、1 右下、2 左上、3 左下（共轴，上下反转），4 后桨（可正反转）
   舵机：0 右 pitch、1 右 roll、2 左 pitch、3 左 roll

   这是骨架，各段用 SECTION 标出，后续逐段填写。
*/

#include "AP_Motors_config.h"

#if AP_MOTORS_TRI_M22_ENABLED

# include <AP_HAL/AP_HAL.h>
# include <AP_BattMonitor/AP_BattMonitor.h>
# include <AP_Math/AP_Math.h>
# include <AP_Math/m22_route2_math.h>
# include <AP_Vehicle/AP_Vehicle_Type.h>
# include <GCS_MAVLink/GCS.h>
# include <AP_AHRS/AP_AHRS.h>
# include <AP_InertialSensor/AP_InertialSensor.h>
# include <AP_LKJoint/AP_LKJoint.h>

# include "AP_MotorsTri_M22.h"
#if HAL_LOGGING_ENABLED
# include <AP_Logger/AP_Logger.h>
#endif

extern const AP_HAL::HAL& hal;

AP_MotorsTri_M22 *AP_MotorsTri_M22::_singleton;

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 1: 参数 var_info
////////////////////////////////////////////////////////////////////////////////////////////////////////////
const AP_Param::GroupInfo AP_MotorsTri_M22::var_info[] = {
    // 先链入父类 Multicopter 参数（MOT_YAW_HEADROOM、MOT_THST_EXPO 等），再接本类参数
    AP_NESTEDGROUPINFO(AP_MotorsMulticopter, 0),

    // 4、5、11~19、22~25 原来是变姿和关节参数（PIT_ANG_MAX、ROL_ANG_MAX、SVO_xx_REV、
    // PIT_OFF_MAX、TILT_EN、FORW_FACT、SVO_xx_OFF、LAT_FACT、LAT_ENABLE），已搬到 TTLT_，编号不要再用

    // @Param: TILT_YAW_FAC
    // @DisplayName: 偏航力矩因子
    // @Description: 共轴对差分推力产生偏航力矩的比例因子
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("TILT_YAW_FAC", 8, AP_MotorsTri_M22, _yaw_torque_factor, 1.0f),

    // @Param: REAR_REV
    // @DisplayName: 后桨可正反转
    // @Description: 1 表示后桨用 3D 电调，指令 0.5（PWM 1500）停转，小于 0.5 反转
    // @Values: 0:Unidirectional, 1:Reversible
    // @User: Advanced
    AP_GROUPINFO("REAR_REV", 26, AP_MotorsTri_M22, _rear_reversible, 1),

    // @Param: ALC_EN
    // @DisplayName: 力和力矩分配使能
    // @Description: 0 用旧混控；1 按两臂推力矢量、后桨推力和共轴反扭矩做加权伪逆分配，带后桨水平力等耦合补偿，要求 REAR_REV=1
    // @Values: 0:Legacy mixer, 1:Wrench allocation
    // @User: Advanced
    AP_GROUPINFO("ALC_EN", 27, AP_MotorsTri_M22, _alloc_enable, 0),

    // @Param: ALC_WT
    // @DisplayName: 臂端切向力权重
    // @Description: 分配时臂端推力切向分量的代价倍数。越大越少用两臂差动倾转产生偏航，偏航主要靠共轴差速。小于 1 时按 1 计算
    // @Range: 1 1000
    // @User: Advanced
    AP_GROUPINFO("ALC_WT", 28, AP_MotorsTri_M22, _alloc_tangential_w, 20.0f),

    // @Param: ARM_X
    // @DisplayName: 右臂推力作用点 X
    // @Description: 右臂共轴桨推力作用点相对质心的位置，前右下机体系，左臂 Y 取反
    // @Range: -1 1
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("ARM_X", 29, AP_MotorsTri_M22, _arm_x, 0.031f),

    // @Param: ARM_Y
    // @DisplayName: 右臂推力作用点 Y
    // @Description: 相对装机质心向右为正，必须大于 0.05 m
    // @Range: 0.05 1
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("ARM_Y", 30, AP_MotorsTri_M22, _arm_y, 0.36f),

    // @Param: ARM_Z
    // @DisplayName: 右臂推力作用点 Z
    // @Description: 相对装机质心向下为正，绝对值必须小于 0.2 m
    // @Range: -0.2 0.2
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("ARM_Z", 31, AP_MotorsTri_M22, _arm_z, 0.003f),

    // @Param: REAR_X
    // @DisplayName: 后桨推力作用点 X
    // @Description: 后桨推力作用点相对质心的位置，前右下机体系。必须小于 -0.1 m，并且在 ARM_X 后方超过 0.1 m
    // @Range: -2 -0.1
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("REAR_X", 32, AP_MotorsTri_M22, _rear_x, -0.559f),

    // @Param: REAR_Z
    // @DisplayName: 后桨推力作用点 Z
    // @Description: 相对装机质心向下为正，绝对值必须小于 0.2 m
    // @Range: -0.2 0.2
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("REAR_Z", 33, AP_MotorsTri_M22, _rear_z, -0.049f),

    // @Param: ALC_KM
    // @DisplayName: 反扭矩系数
    // @Description: 单个桨的反扭矩和推力之比，默认 0.1 m
    // @Range: 0.01 0.5
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("ALC_KM", 34, AP_MotorsTri_M22, _alloc_km, 0.1f),

    // @Param: REAR_TR
    // @DisplayName: 后桨推力比
    // @Description: 后桨最大推力除以单个前桨最大推力
    // @Range: 0.1 2.0
    // @User: Advanced
    AP_GROUPINFO("REAR_TR", 35, AP_MotorsTri_M22, _rear_thrust_ratio, 1.0f),

    // @Param: ALC_F3D
    // @DisplayName: 三维力输入
    // @Description: 需要 ALC_EN=1。0 位置环输出倾角，换成前向/侧向倾转角；1 位置环直接输出三维推力方向（竖直分量等于油门，水平分量为期望水平加速度/g），按当前姿态转到控制系后分配，倾转后不掉升力，姿态误差不变成水平力
    // @Values: 0:Tilt angles, 1:3D force
    // @User: Advanced
    AP_GROUPINFO("ALC_F3D", 36, AP_MotorsTri_M22, _alloc_force3d, 0),

    // @Param: REAR_FILT
    // @DisplayName: 后桨推力指令低通滤波截止频率
    // @Description: 对可正反转后桨的有符号推力指令做低通滤波，设为 0 关闭滤波。
    // @Units: Hz
    // @Range: 0 50
    // @User: Advanced
    AP_GROUPINFO("REAR_FILT", 37, AP_MotorsTri_M22, _rear_filt_hz, 6.0f),

    // @Param: COAX_DW
    // @DisplayName: 共轴下洗偏航解耦系数
    // @Description: 补偿共轴上桨下洗对下桨推力的削弱，抑制偏航引起的滚转耦合。正值增大上桨偏航差速（1+k）、减小下桨偏航差速（1-k），保持总偏航力矩和总升力不变。设为 0 关闭。
    // @Range: -0.5 0.5
    // @User: Advanced
    AP_GROUPINFO("COAX_DW", 38, AP_MotorsTri_M22, _coax_downwash, 0.0f),

    // @Param: ARM_JFF
    // @DisplayName: 前臂倾转惯性反作用力矩前馈
    // @Description: 补偿左右前臂俯仰倾转角加速度产生的反作用力矩（归一化俯仰推力 / (rad/s^2)）。前臂前倾加速（alpha_ddot<0）产生抬头扰动，正值提前施加低头前馈（增大后桨推力）抵消。设为 0 关闭。
    // @Units: s2/rad
    // @Range: 0 0.03
    // @User: Advanced
    AP_GROUPINFO("ARM_JFF", 39, AP_MotorsTri_M22, _arm_jff, 0.0f),

    // @Param: PITCH_VFF
    // @DisplayName: 前飞速度俯仰气动下洗前馈
    // @Description: 补偿前向平移时前桨挥舞/下洗吹袭后桨产生的抬头力矩（归一化俯仰推力 / (m/s)）。正值在前向运动（v_fwd>0）时施加低头前馈（增大后桨推力）。仅在 EKF 速度有效时生效，设为 0 关闭。
    // @Units: s/m
    // @Range: -0.25 0.25
    // @User: Advanced
    AP_GROUPINFO("PITCH_VFF", 40, AP_MotorsTri_M22, _pitch_vff, 0.0f),

    // @Param: CG_X
    // @DisplayName: 实际质心 X 偏移
    // @Description: 实际质心相对名义装机质心的 X 坐标偏移（前右下机体系，向前为正）。保持 MOT_ARM_X 和 MOT_REAR_X 不变，载荷变化时只调整此参数。
    // @Range: -0.08 0.08
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("CG_X", 41, AP_MotorsTri_M22, _cg_x, 0.0f),

    // @Param: CG_Y
    // @DisplayName: 实际质心 Y 偏移
    // @Description: 实际质心相对名义装机质心的 Y 坐标偏移（前右下机体系，向右为正）。
    // @Range: -0.05 0.05
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("CG_Y", 42, AP_MotorsTri_M22, _cg_y, 0.0f),

    // @Param: CG_Z
    // @DisplayName: 实际质心 Z 偏移
    // @Description: 实际质心相对名义装机质心的 Z 坐标偏移（前右下机体系，向下为正）。
    // @Range: -0.08 0.08
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("CG_Z", 43, AP_MotorsTri_M22, _cg_z, 0.0f),

    // @Param: REAR_EXPO
    // @DisplayName: 后桨独立推力曲线指数
    // @Description: 后桨独立推力曲线指数。设为负数（默认 -1）时沿用 MOT_THST_EXPO；设为 0~0.95 时后桨使用独立推力曲线，与前共轴桨分别对齐，消除升降俯仰耦合。
    // @Range: -1.0 0.95
    // @User: Advanced
    AP_GROUPINFO("REAR_EXPO", 44, AP_MotorsTri_M22, _rear_expo, -1.0f),

    // @Param: ALC_QSPLIT
    // @DisplayName: 左右臂共轴自旋分摊上限
    // @Description: 固定机体系分配器中左右臂共轴差速（自旋）的分摊系数上限 beta_max。q_r = q(1+beta)、q_l = q(1-beta)，q_r + q_l 恒等于 2q，总自旋力矩不变。每拍在 [-beta_max, beta_max] 内精确求解使四个前桨最大推力最小的 beta。两侧横滚关节差大于 3 度、横滚锥被夹、或侧向推力分量 |d_hat_B.y| 大于 0.20 时自动归零。0 关闭（与旧分配完全一致），推荐 0.5。
    // @Range: 0.0 0.5
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("ALC_QSPLIT", 45, AP_MotorsTri_M22, _alloc_qsplit, 0.0f),

    AP_GROUPEND
};


////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 2: init / set_frame_class_and_type / set_update_rate / setup_motors / get_motor_mask / arming_checks

void AP_MotorsTri_M22::init(motor_frame_class frame_class, motor_frame_type frame_type)
{
    // 5 个电机：0 右上、1 右下、2 左上、3 左下、4 后桨（可正反转）
    add_motor_num(AP_MOTORS_MOT_1);
    add_motor_num(AP_MOTORS_MOT_2);
    add_motor_num(AP_MOTORS_MOT_3);
    add_motor_num(AP_MOTORS_MOT_4);
    add_motor_num(AP_MOTORS_MOT_5);

    set_update_rate(_speed_hz);

    for (uint8_t i = 0; i < MotorIndex_COUNT; i++) {
        motor_enabled[i] = true;
    }

    // 默认舵机映射，可用 SERVOx_FUNCTION 覆盖
    // 右 pitch=k_m22_rightPitch，右 roll=k_m22_rightRoll，左 pitch=k_m22_leftPitch，左 roll=k_m22_leftRoll
    const bool ok_rp = SRV_Channels::set_aux_channel_default(SRV_Channel::k_m22_rightPitch, AP_MOTORS_TRI_M22_SERVO_RP);
    const bool ok_rr = SRV_Channels::set_aux_channel_default(SRV_Channel::k_m22_rightRoll, AP_MOTORS_TRI_M22_SERVO_RR);
    const bool ok_lp = SRV_Channels::set_aux_channel_default(SRV_Channel::k_m22_leftPitch, AP_MOTORS_TRI_M22_SERVO_LP);
    const bool ok_lr = SRV_Channels::set_aux_channel_default(SRV_Channel::k_m22_leftRoll, AP_MOTORS_TRI_M22_SERVO_LR);

    // 舵机角度范围（厘度）：pitch ±180 度，roll ±90 度
    // 这里是固定值，舵机实际行程与 PWM 的对应关系要按硬件确认
    const uint16_t pitch_range_cd = uint16_t(AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX * 100);
    const uint16_t roll_range_cd  = uint16_t(AP_MOTORS_TRI_M22_ROLL_ANGLE_MAX * 100);
    SRV_Channels::set_angle(SRV_Channel::k_m22_rightPitch, pitch_range_cd);
    SRV_Channels::set_angle(SRV_Channel::k_m22_leftPitch, pitch_range_cd);
    SRV_Channels::set_angle(SRV_Channel::k_m22_rightRoll, roll_range_cd);
    SRV_Channels::set_angle(SRV_Channel::k_m22_leftRoll, roll_range_cd);

    // 舵机默认 PWM 范围 500~2500us，只改默认值，不覆盖用户设置的 SERVOx_MIN/MAX
    SRV_Channels::set_output_min_max_defaults(SRV_Channel::k_m22_rightPitch, 500, 2500);
    SRV_Channels::set_output_min_max_defaults(SRV_Channel::k_m22_leftPitch, 500, 2500);
    SRV_Channels::set_output_min_max_defaults(SRV_Channel::k_m22_rightRoll, 500, 2500);
    SRV_Channels::set_output_min_max_defaults(SRV_Channel::k_m22_leftRoll, 500, 2500);

    // 4 路舵机都已分配（默认或用户映射）才算就绪
    _servos_assigned = (ok_rp || SRV_Channels::function_assigned(SRV_Channel::k_m22_rightPitch))
        && (ok_rr || SRV_Channels::function_assigned(SRV_Channel::k_m22_rightRoll))
        && (ok_lp || SRV_Channels::function_assigned(SRV_Channel::k_m22_leftPitch))
        && (ok_lr || SRV_Channels::function_assigned(SRV_Channel::k_m22_leftRoll));

    setup_motors(frame_class, frame_type);
    _rear_thrust_lpf.reset(0.0f);
    reset_pitch_ff_state();
    _achieved_rpy.zero();
    _achieved_rpy_sat_mask = 0;
    _achieved_rpy_valid = false;

    _mav_type = MAV_TYPE_TRICOPTER;

    set_initialised_ok(frame_class == MOTOR_FRAME_TRI && _servos_assigned);
}

void AP_MotorsTri_M22::set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type)
{
    // 机架变化时重新配置
    if (frame_class != _active_frame_class || frame_type != _active_frame_type) {
        _active_frame_class = frame_class;
        _active_frame_type  = frame_type;
        setup_motors(frame_class, frame_type);
    }

    set_initialised_ok((frame_class == MOTOR_FRAME_TRI) && _servos_assigned);
}

void AP_MotorsTri_M22::set_update_rate(uint16_t speed_hz)
{
    _speed_hz = speed_hz;

    // 5 个电机统一更新频率
    const uint32_t mask = 1U << AP_MOTORS_MOT_1
        | 1U << AP_MOTORS_MOT_2
        | 1U << AP_MOTORS_MOT_3
        | 1U << AP_MOTORS_MOT_4
        | 1U << AP_MOTORS_MOT_5;

    rc_set_freq(mask, _speed_hz);
}

void AP_MotorsTri_M22::setup_motors(motor_frame_class frame_class, motor_frame_type frame_type)
{
    // 不要在这里调用 AP_MotorsMatrix::remove_motor()：它会清空 motor_enabled[]，
    // 本后端靠 motor_enabled[] 判断是否输出（与 AP_MotorsTri_Tilt 相同）
    for (uint8_t i = 0; i < MotorIndex_COUNT; i++) {
        motor_enabled[i] = true;
    }

    memset(_thrust, 0, sizeof(_thrust));
    memset(_tilt_angle_rad, 0, sizeof(_tilt_angle_rad));
    memset(_rpy_out, 0, sizeof(_rpy_out));
    _roll_offset  = 0.0f;
    _pitch_offset = 0.0f;
    _est_body_x_thrust_ratio = 0.0f;

    _frame_class_string = "TRI_M22";
    _frame_type_string  = "M22-Tilt";
}

uint32_t AP_MotorsTri_M22::get_motor_mask()
{
    uint32_t mask = AP_MotorsMatrix::get_motor_mask();

    // 加入 4 路倾转舵机输出
    uint8_t chan;
    if (SRV_Channels::find_channel(SRV_Channel::k_m22_rightPitch, chan)) {
        mask |= 1U << chan;
    }
    if (SRV_Channels::find_channel(SRV_Channel::k_m22_rightRoll, chan)) {
        mask |= 1U << chan;
    }
    if (SRV_Channels::find_channel(SRV_Channel::k_m22_leftPitch, chan)) {
        mask |= 1U << chan;
    }
    if (SRV_Channels::find_channel(SRV_Channel::k_m22_leftRoll, chan)) {
        mask |= 1U << chan;
    }

    return mask;
}

#if HAL_LOGGING_ENABLED
void AP_MotorsTri_M22::Log_Write()
{
    AP_MotorsMatrix::Log_Write();
    const uint8_t limits = _log_limits.exchange(0, std::memory_order_relaxed);
    // @LoggerMessage: M22S
    // @Description: M22 allocation limits accumulated between motor log samples
    // @Field: TimeUS: Time since startup
    // @Field: Axes: Roll, pitch, yaw saturation (bits 0-2)
    // @Field: Src: Yaw limit, rear clipping, roll/pitch scaling, legacy mixer, wrench mixer (bits 0-4)
    const uint64_t now_us = AP_HAL::micros64();
    AP::logger().WriteStreaming("M22S", "TimeUS,Axes,Src", "QBB", now_us,
                                uint8_t(limits & 7U), uint8_t(limits >> 3));
    const AllocDiag &d = _alloc_diag;
    // @LoggerMessage: M22A
    // @Description: M22 wrench allocator diagnostics
    // @Field: TimeUS: Time since system startup
    // @Field: ThR: Requested throttle before voltage compensation
    // @Field: ThA: Allocated throttle after limiting
    // @Field: CGn: Thrust linearization voltage compensation gain
    // @Field: PIn: Normalized pitch command (PID + ESO + rate FF)
    // @Field: JFF: Arm tilt inertia pitch feedforward
    // @Field: VFF: Forward velocity pitch feedforward
    // @Field: RrR: Requested rear thrust before LPF (-1..1)
    // @Field: RrF: Filtered rear thrust after LPF (-1..1)
    // @Field: SRP: Roll/pitch allocator scaling factor (0..1)
    // @Field: SY: Yaw allocator scaling factor (0..1)
    // @Field: Lim: Bitmask: bit0=wrench_active, bit1=any_limited, bit2=thr_lim, bit3=rp_scaled, bit4=yaw_scaled, bit5=rear_clip, bit6=joint_clip
    // @Field: Beta: Applied left/right coax spin split beta (MOT_ALC_QSPLIT)
    // @Field: FMx: Max raw front motor thrust (normalized, >1 = clipped)
    AP::logger().WriteStreaming("M22A", "TimeUS,ThR,ThA,CGn,PIn,JFF,VFF,RrR,RrF,SRP,SY,Lim,Beta,FMx", "QffffffffffBff",
                                now_us, d.tho_req, d.tho_alloc, d.comp_gain, d.pitch_in, d.pitch_jff, d.pitch_vff,
                                d.rear_req, _rear_filt_last, d.s_rp, d.s_y, d.lim_mask, d.beta_qsplit, d.front_max_T);
}
#endif

void AP_MotorsTri_M22::set_body_frame_active(bool active)
{
    WITH_SEMAPHORE(_achieved_sem);
    if (active != _body_frame_active.load(std::memory_order_relaxed)) {
        _body_frame_active.store(active, std::memory_order_release);
        _body_alloc_fault_latched = false;
        _body_alloc_failsafe_cycle = false;
        _t2_prev_valid = false;
        _arm_pitch_prev_valid = false;
        _qsplit_prev_valid = false;
        _qsplit_beta_prev = 0.0f;
        _qsplit_gate_off_prev = true;
        _xz_c_state = 1.0f;
        _xz_s_state = 0.0f;
        _xz_frozen = false;
        _xz_recovering = false;
        _body_ctx = {};
        _body_diag = {};
        _headroom = {};
        _headroom_ms = 0;
        _achieved_rpy_valid = false;
    }
}

AP_MotorsTri_M22::ContactHeadroom AP_MotorsTri_M22::get_contact_headroom() const
{
    WITH_SEMAPHORE(_achieved_sem);
    ContactHeadroom hr = _headroom;
    const uint32_t now_ms = AP_HAL::millis();
    hr.valid = hr.valid && _body_frame_active.load(std::memory_order_acquire) &&
               !_body_alloc_failsafe_cycle && (_headroom_ms != 0U) && (now_ms - _headroom_ms) <= 100U &&
               isfinite(hr.front_max_T) && isfinite(hr.s_par) && isfinite(hr.s_perp) && isfinite(hr.beta_qsplit);
    return hr;
}

bool AP_MotorsTri_M22::get_achieved_rpy_output(Vector3f &rpy_out, uint8_t &sat_mask) const
{
    WITH_SEMAPHORE(_achieved_sem);
    if (!_achieved_rpy_valid) {
        return false;
    }
    if (_body_frame_active.load(std::memory_order_acquire) && _body_alloc_failsafe_cycle) {
        return false;
    }
    // A short encoder dropout is represented by the last clamped physical
    // angle and a saturated mask.  Keep the achieved snapshot available so
    // LESO can damp its disturbance state instead of hard-resetting in one tick.
    rpy_out = _achieved_rpy;
    sat_mask = _achieved_rpy_sat_mask;
    return true;
}

Vector3f AP_MotorsTri_M22::get_achieved_rpy_b0_scale() const
{
    WITH_SEMAPHORE(_achieved_sem);
    if (!_body_frame_active.load(std::memory_order_acquire) || !_body_ctx.valid ||
        !is_positive(_body_ctx.k_x_ref) || !is_positive(_body_ctx.k_z_ref)) {
        return Vector3f(1.0f, 1.0f, 1.0f);
    }
    return Vector3f(
        constrain_float(_body_ctx.k_x / _body_ctx.k_x_ref, 0.05f, 20.0f),
        1.0f,
        constrain_float(_body_ctx.k_z / _body_ctx.k_z_ref, 0.05f, 20.0f));
}

bool AP_MotorsTri_M22::get_body_axis_gain_blend(float &w_spin_x, float &w_spin_z,
                                                float &k_x, float &k_z,
                                                float &k_diff, float &k_spin) const
{
    WITH_SEMAPHORE(_achieved_sem);
    if (!_body_frame_active.load(std::memory_order_acquire) || !_body_ctx.valid ||
        !is_positive(_body_ctx.k_x) || !is_positive(_body_ctx.k_z) ||
        !is_positive(_body_ctx.k_x_ref) || !is_positive(_body_ctx.k_z_ref)) {
        return false;
    }
    w_spin_x = constrain_float(_body_ctx.d_hat_B.x * _body_ctx.d_hat_B.x, 0.0f, 1.0f);
    w_spin_z = constrain_float(_body_ctx.d_hat_B.z * _body_ctx.d_hat_B.z, 0.0f, 1.0f);
    k_x = _body_ctx.k_x;
    k_z = _body_ctx.k_z;
    k_diff = _body_ctx.k_x_ref;
    k_spin = _body_ctx.k_z_ref;
    return true;
}

float AP_MotorsTri_M22::get_alloc_spin_scale() const
{
    const float km = _alloc_km.get();
    const float yf = MAX(float(_yaw_torque_factor), 0.1f);
    return 2.0f * MAX(km, 1.0e-4f) * yf;
}

bool AP_MotorsTri_M22::arming_checks(size_t buflen, char *buffer) const
{
    // 4 路舵机必须都已分配
    if (!_servos_assigned) {
        hal.util->snprintf(buffer, buflen, "TRI_M22: Servos not assigned");
        return false;
    }

    // 变姿和关节参数（TTLT_）必须已接上
    if (_tp == nullptr) {
        hal.util->snprintf(buffer, buflen, "TRI_M22: tilt params not set");
        return false;
    }

    // 角度限幅必须在物理范围内
    const float pit_max = _tp->jnt_pit_max;
    const float rol_max = _tp->jnt_rol_max;
    if (!(pit_max >= 0.0f && pit_max <= AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX &&
          rol_max >= 0.0f && rol_max <= AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG)) {
        hal.util->snprintf(buffer, buflen, "TRI_M22: Invalid angle limits");
        return false;
    }

    if (_body_frame_active) {
        if (_tp->enable.get() != 1 || _tp->lat_en.get() != 1) {
            hal.util->snprintf(buffer, buflen, "M22 body-frame requires TTLT_ENABLE=1 & TTLT_LAT_EN=1");
            return false;
        }
        if (_alloc_enable.get() != 1 || _alloc_force3d.get() != 1 || _rear_reversible.get() != 1) {
            hal.util->snprintf(buffer, buflen, "M22 body-frame requires ALC_EN=1,ALC_F3D=1,REAR_REV=1");
            return false;
        }
        if (!isfinite(_alloc_tangential_w.get()) || _alloc_tangential_w.get() < 20.0f) {
            hal.util->snprintf(buffer, buflen, "M22 body-frame requires MOT_ALC_WT >= 20");
            return false;
        }
        if (_body_alloc_fault_latched) {
            hal.util->snprintf(buffer, buflen, "M22 body-frame alloc fault latched");
            return false;
        }
        if (!wrench_alloc_body_envelope_check()) {
            hal.util->snprintf(buffer, buflen, "M22 body-frame 21-pt envelope check failed");
            return false;
        }
    } else if (_alloc_enable.get() == 1) {
        if (_rear_reversible.get() != 1) {
            hal.util->snprintf(buffer, buflen, "M22 alloc requires MOT_REAR_REV=1");
            return false;
        }
        if (!wrench_alloc_hover_check()) {
            hal.util->snprintf(buffer, buflen, "Invalid M22 alloc params");
            return false;
        }
    }

    return true;
}
////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 3: servoOutput / output_to_motors / thrust_compensation / set_roll_pitch
////////////////////////////////////////////////////////////////////////////////////////////////////////////

// 输出一路倾转舵机：svo_out_cd 为厘度，TTLT_SVO_xx_REV 为 1 时取反，再加零位偏置 TTLT_SVO_xx_OFF
void AP_MotorsTri_M22::servoOutput(enum TiltIndex servo_index, float svo_out_cd)
{
    SRV_Channel::Function func;
    switch (servo_index) {
    case R_PITCH:
        func = SRV_Channel::k_m22_rightPitch;
        break;
    case R_ROLL:
        func = SRV_Channel::k_m22_rightRoll;
        break;
    case L_PITCH:
        func = SRV_Channel::k_m22_leftPitch;
        break;
    case L_ROLL:
        func = SRV_Channel::k_m22_leftRoll;
        break;
    default:
        return;
    }
    if (_tp == nullptr) {
        SRV_Channels::set_output_scaled(func, 0);
        return;
    }
    const bool is_roll = (servo_index == R_ROLL || servo_index == L_ROLL);
    const float max_deg = is_roll
        ? constrain_float(_tp->jnt_rol_max.get(), 0.0f, AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG)
        : constrain_float(_tp->jnt_pit_max.get(), 0.0f, float(AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX));
    const float sign = (_tp->svo_rev[servo_index].get() != 0) ? -1.0f : 1.0f;
    const float off_cd = _tp->svo_off[servo_index].get();
    const float output_cd = sign * svo_out_cd + off_cd;
    const float lim_cd = max_deg * 100.0f;
    if (fabsf(output_cd) > lim_cd + 1e-2f) {
        _joint_limited_cycle = true;
    }
    const float clamped_cd = constrain_float(output_cd, -lim_cd, lim_cd);
    SRV_Channels::set_output_scaled(func, clamped_cd);
    _tilt_clamped_phys_rad[servo_index] = radians(sign * (clamped_cd - off_cd) * 0.01f);
}

// output_to_motors - 发送电机与舵机指令
// 前 4 个电机指令 0..1。可反转后桨以 0.5 为停转点，正负推力分别映射到中点两侧。
float AP_MotorsTri_M22::apply_rear_thrust_curve(float thrust_mag) const
{
    const float re = _rear_expo.get();
    if (!isfinite(re) || re < 0.0f) {
        return thr_lin.apply_thrust_curve_and_volt_scaling(thrust_mag);
    }
    return thr_lin.apply_thrust_curve_and_volt_scaling_with_expo(thrust_mag, constrain_float(re, 0.0f, 0.95f));
}

float AP_MotorsTri_M22::remove_rear_thrust_curve(float throttle_mag) const
{
    const float re = _rear_expo.get();
    if (!isfinite(re) || re < 0.0f) {
        return thr_lin.remove_thrust_curve_and_volt_scaling(throttle_mag);
    }
    return thr_lin.remove_thrust_curve_and_volt_scaling_with_expo(throttle_mag, constrain_float(re, 0.0f, 0.95f));
}

void AP_MotorsTri_M22::output_to_motors()
{
    _rear_test_pwm = 0;
    if (!initialised_ok()) {
        return;
    }

    const bool rear_rev = (_rear_reversible.get() != 0);

    switch (_spool_state) {
    case SpoolState::SHUT_DOWN:
        for (uint8_t i = 0; i < REAR; i++) {
            if (motor_enabled[i]) {
                _actuator[i] = 0.0f;
            }
        }
        _rear_thrust_lpf.reset(0.0f);
        reset_pitch_ff_state();
        _achieved_rpy.zero();
        _achieved_rpy_sat_mask = 0;
        _achieved_rpy_valid = false;
        _alloc_diag = {};
        _rear_filt_last = 0.0f;
        _actuator[REAR] = rear_rev ? 0.5f : 0.0f;
        break;

    case SpoolState::GROUND_IDLE: {
        // 解锁但未起飞：共轴电机怠速，可反转后桨保持停转
        const float spin_up = actuator_spin_up_to_ground_idle();
        for (uint8_t i = 0; i < REAR; i++) {
            if (motor_enabled[i]) {
                set_actuator_with_slew(_actuator[i], spin_up);
            }
        }
        _rear_thrust_lpf.reset(0.0f);
        reset_pitch_ff_state();
        _achieved_rpy.zero();
        _achieved_rpy_sat_mask = 0;
        _achieved_rpy_valid = false;
        _alloc_diag = {};
        _rear_filt_last = 0.0f;
        if (rear_rev) {
            // 进入地面怠速后，后桨直接回中停转，不受 MOT_SLEW_DN_TIME 限制。
            _actuator[REAR] = 0.5f;
        } else {
            set_actuator_with_slew(_actuator[REAR], spin_up);
        }
        break;
    }

    case SpoolState::SPOOLING_UP:
    case SpoolState::THROTTLE_UNLIMITED:
    case SpoolState::SPOOLING_DOWN: {
        for (uint8_t i = 0; i < REAR; i++) {
            set_actuator_with_slew(_actuator[i], thr_lin.thrust_to_actuator(_thrust[i]));
        }
        if (_body_frame_active && _body_alloc_failsafe_cycle) {
            // P1-V3-5: bypass rear LPF and slew to IMMEDIATELY center reversible rear prop at 0.5 (PWM 1500)
            _rear_thrust_lpf.reset(0.0f);
            _rear_filt_last = 0.0f;
            _actuator[REAR] = rear_rev ? 0.5f : 0.0f;
        } else {
            const float t = _thrust[REAR];
            float rear_act;
            if (rear_rev) {
                const float filt_hz = constrain_float(_rear_filt_hz.get(), 0.0f, 50.0f);
                float t_filt = t;
                if (is_positive(filt_hz)) {
                    _rear_thrust_lpf.set_cutoff_frequency(filt_hz);
                    // Hold the filter state until a valid motor loop interval is available.
                    t_filt = is_positive(_dt_s) && isfinite(_dt_s)
                        ? _rear_thrust_lpf.apply(t, _dt_s)
                        : _rear_thrust_lpf.get();
                    t_filt = constrain_float(t_filt, -1.0f, 1.0f);
                } else {
                    _rear_thrust_lpf.reset(t);
                }
                _rear_filt_last = t_filt;
                rear_act = 0.5f;
                if (!is_zero(t_filt)) {
                    const float rear_mag = constrain_float(apply_rear_thrust_curve(fabsf(t_filt)), 0.0f, 1.0f);
                    rear_act += copysignf(0.5f * rear_mag, t_filt);
                }
            } else {
                _rear_filt_last = t;
                rear_act = thr_lin.thrust_to_actuator(t);
            }
            set_actuator_with_slew(_actuator[REAR], rear_act);
        }
        break;
    }
    }

    for (uint8_t i = 0; i < MotorIndex_COUNT; i++) {
        if (!motor_enabled[i]) {
            continue;
        }
        if (i == REAR && rear_rev) {
            // 可反转后桨：output_to_pwm() 在 SHUT_DOWN 时固定输出最小 PWM，对 3D 电调就是满速反转，
            // 所以这里自己算 PWM，关机时输出中点（停转）
            const int16_t pwm_min = get_pwm_output_min();
            const int16_t pwm_max = get_pwm_output_max();
            const int16_t pwm = (_spool_state == SpoolState::SHUT_DOWN) ? int16_t((pwm_min + pwm_max) / 2) : int16_t(pwm_min + (pwm_max - pwm_min) * _actuator[i]);
            rc_write(i, pwm);
        } else {
            rc_write(i, output_to_pwm(_actuator[i]));
        }
    }

    if (_body_frame_active) {
        _joint_limited_cycle = false;
    }
    servoOutput(R_PITCH, degrees(_tilt_angle_rad[R_PITCH]) * 100.0f);
    servoOutput(R_ROLL,  degrees(_tilt_angle_rad[R_ROLL])  * 100.0f);
    servoOutput(L_PITCH, degrees(_tilt_angle_rad[L_PITCH]) * 100.0f);
    servoOutput(L_ROLL,  degrees(_tilt_angle_rad[L_ROLL])  * 100.0f);

    if (_body_frame_active) {
        update_body_achieved_torque(rear_rev);
    }
}

void AP_MotorsTri_M22::thrust_compensation(void)
{
    // 调用父类推力补偿
    AP_MotorsMatrix::thrust_compensation();
}

// 设置姿态偏置：旋转机体系下的推力矢量，通常让油门推力矢量在地球系朝上
void AP_MotorsTri_M22::set_roll_pitch(float roll_deg, float pitch_deg)
{
    _roll_offset  = radians(roll_deg);
    _pitch_offset = radians(pitch_deg);
}

void AP_MotorsTri_M22::reset_pitch_ff_state()
{
    _arm_pitch_lpf1 = 0.0f;
    _arm_pitch_lpf2 = 0.0f;
    _arm_pitch_ff_init = false;
    _fwd_vel_lpf.reset(0.0f);
    _fwd_vel_ff_init = false;
}

// 前臂俯仰倾转惯性反作用力矩前馈：
// 使用二阶限带微分 H(s) = s^2 / (1 + s/wc)^2（fc = 12 Hz），零代数环、阶跃有界。
// 约定 alpha_cmd_rad 为机体系绕 +Y 右手倾转角（前飞推力前倾时 < 0）。
// alpha_ddot < 0 对机身产生 +Y（抬头）反作用力矩，需叠加负 pitch_thrust（增大后桨推力）抵消。
float AP_MotorsTri_M22::calc_arm_inertia_ff(float alpha_cmd_rad)
{
    const float raw = _arm_jff.get();
    const float jff = isfinite(raw) ? constrain_float(raw, 0.0f, 0.03f) : 0.0f;
    if (!is_positive(jff) || !isfinite(alpha_cmd_rad) ||
        !is_positive(_dt_s) || !isfinite(_dt_s) || _dt_s > 0.1f ||
        _spool_state == SpoolState::SHUT_DOWN ||
        _spool_state == SpoolState::GROUND_IDLE) {
        if (isfinite(alpha_cmd_rad)) {
            _arm_pitch_lpf1 = alpha_cmd_rad;
            _arm_pitch_ff_init = true;
        } else {
            _arm_pitch_lpf1 = 0.0f;
            _arm_pitch_ff_init = false;
        }
        _arm_pitch_lpf2 = 0.0f;
        return 0.0f;
    }
    if (!_arm_pitch_ff_init) {
        _arm_pitch_lpf1 = alpha_cmd_rad;
        _arm_pitch_lpf2 = 0.0f;
        _arm_pitch_ff_init = true;
        return 0.0f;
    }
    constexpr float wc = M_2PI * 12.0f;
    const float a = (_dt_s * wc) / (1.0f + _dt_s * wc);
    const float err1 = wrap_PI(alpha_cmd_rad - _arm_pitch_lpf1);
    _arm_pitch_lpf1 = wrap_PI(_arm_pitch_lpf1 + a * err1);
    const float alpha_dot = wrap_PI(alpha_cmd_rad - _arm_pitch_lpf1) * wc;
    _arm_pitch_lpf2 += a * (alpha_dot - _arm_pitch_lpf2);
    const float alpha_ddot = (alpha_dot - _arm_pitch_lpf2) * wc;
    if (!isfinite(alpha_ddot)) {
        _arm_pitch_lpf1 = alpha_cmd_rad;
        _arm_pitch_lpf2 = 0.0f;
        return 0.0f;
    }
    return constrain_float(jff * alpha_ddot, -0.25f, 0.25f);
}

// 前向速度俯仰气动/下洗前馈：
// 前向速度 v_fwd > 0 时产生 +Y（抬头）气动及后桨下洗扰动，正增益叠加负 pitch_thrust（增大后桨推力）。
float AP_MotorsTri_M22::calc_pitch_vel_ff()
{
    const float raw = _pitch_vff.get();
    const float vff = isfinite(raw) ? constrain_float(raw, -0.25f, 0.25f) : 0.0f;
    if (is_zero(vff) ||
        !is_positive(_dt_s) || !isfinite(_dt_s) || _dt_s > 0.1f ||
        _spool_state == SpoolState::SHUT_DOWN ||
        _spool_state == SpoolState::GROUND_IDLE) {
        _fwd_vel_lpf.reset(0.0f);
        _fwd_vel_ff_init = false;
        return 0.0f;
    }
    const AP_AHRS *ahrs = AP_AHRS::get_singleton();
    Vector3f vel_ned;
    if (ahrs == nullptr || !ahrs->get_velocity_NED(vel_ned) ||
        !isfinite(vel_ned.x) || !isfinite(vel_ned.y)) {
        _fwd_vel_lpf.reset(0.0f);
        _fwd_vel_ff_init = false;
        return 0.0f;
    }
    float cy, sy;
    if (_body_frame_active) {
        // Gate off forward-velocity pitch FF near |phi_312| >= 50 deg singular zone (R1-A P1-1)
        const Vector3f e312 = ahrs->get_euler312_rad();
        if (fabsf(e312.x) >= radians(50.0f)) {
            _fwd_vel_lpf.reset(0.0f);
            _fwd_vel_ff_init = false;
            return 0.0f;
        }
        ahrs->get_heading_312_trig(cy, sy);
    } else {
        cy = ahrs->cos_yaw();
        sy = ahrs->sin_yaw();
    }
    const float v_fwd = vel_ned.x * cy + vel_ned.y * sy;
    if (!isfinite(v_fwd)) {
        return 0.0f;
    }
    _fwd_vel_lpf.set_cutoff_frequency(5.0f);
    float v_filt;
    if (!_fwd_vel_ff_init) {
        _fwd_vel_lpf.reset(v_fwd);
        _fwd_vel_ff_init = true;
        v_filt = v_fwd;
    } else {
        v_filt = _fwd_vel_lpf.apply(v_fwd, _dt_s);
    }
    if (!isfinite(v_filt)) {
        _fwd_vel_lpf.reset(0.0f);
        _fwd_vel_ff_init = false;
        return 0.0f;
    }
    return constrain_float(-vff * v_filt, -0.25f, 0.25f);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 4: output_armed_stabilizing（定点变姿混控）
////////////////////////////////////////////////////////////////////////////////////////////////////////////

// 流程：RPY 输入 -> 前臂 4 个共轴电机推力 + 后桨推力 -> 4 路倾转角
// 定点变姿：pitch 舵机取 -imu_pitch_rot，机体俯仰变化时推力矢量保持朝上
// 第一版：未按前后臂长做力矩归一化，侧向力符号待 SITL 验证
void AP_MotorsTri_M22::output_armed_stabilizing()
{
    if (_body_frame_active) {
        if (_spool_state == SpoolState::SHUT_DOWN || _spool_state == SpoolState::GROUND_IDLE) {
            {
                WITH_SEMAPHORE(_achieved_sem);
                _body_alloc_failsafe_cycle = false;
                _body_ctx.valid = false;
                _headroom.valid = false;
                _xz_c_state = 1.0f;
                _xz_s_state = 0.0f;
                _xz_frozen = false;
                _xz_recovering = false;
            }
            _body_diag = {};
            _t2_prev_valid = false;
            _arm_pitch_prev_valid = false;
            _qsplit_prev_valid = false;
            _qsplit_beta_prev = 0.0f;
            _qsplit_gate_off_prev = true;
            for (uint8_t i = 0; i < MotorIndex_COUNT; i++) {
                _thrust[i] = 0.0f;
            }
            for (uint8_t i = 0; i < TiltIndex_COUNT; i++) {
                _tilt_angle_rad[i] = 0.0f;
            }
            _throttle_out = 0.0f;
            _est_body_x_thrust_ratio = 0.0f;
            return;
        }
        if (!output_armed_wrench_alloc_body()) {
            output_body_frame_alloc_failsafe();
        }
        return;  // P0-V2-4 hard exit: body-frame mode NEVER falls back to legacy virtual mixer
    }
    if (_alloc_enable == 1 && output_armed_wrench_alloc()) {
        return;
    }

    // 倾转角目标（提前计算供臂端惯性前馈使用）
    const float pitch_comp = (get_tilt_enable() != 0) ? -radians(AP::ins().get_imu_pitch_rot_deg()) : 0.0f;
    const float forward = (get_tilt_enable() != 0 && _tp != nullptr) ? _forward_in * _tp->fwd_fact : 0.0f;
    const float lateral = (get_lateral_enable() == 1 && _tp != nullptr) ? _lateral_in * _tp->lat_fact : 0.0f;
    const float alpha_cmd_rad = pitch_comp - forward;
    const float pitch_ff = calc_arm_inertia_ff(alpha_cmd_rad) + calc_pitch_vel_ff();

    // 电压和高度补偿
    const float gain = thr_lin.get_compensation_gain();
    const float compensation_gain = is_positive(gain) && isfinite(gain) ? gain : 1.0f;
    const float roll_thrust  = (_roll_in + _roll_in_ff) * compensation_gain;
    const float pitch_thrust = (_pitch_in + _pitch_in_ff + pitch_ff) * compensation_gain;
    float yaw_thrust         = (_yaw_in + _yaw_in_ff) * compensation_gain;
    float throttle_thrust    = get_throttle() * compensation_gain;

    // 油门限制
    const float throttle_thrust_max = _throttle_thrust_max * compensation_gain;
    float throttle_avg_max = _throttle_avg_max * compensation_gain;
    if (throttle_thrust <= 0.0f) {
        throttle_thrust = 0.0f;
        limit.throttle_lower = true;
    }
    if (throttle_thrust >= throttle_thrust_max) {
        throttle_thrust = throttle_thrust_max;
        limit.throttle_upper = true;
    }
    throttle_avg_max = constrain_float(throttle_avg_max, throttle_thrust, throttle_thrust_max);

    // 偏航限制
    if (fabsf(yaw_thrust) > 1.0f) {
        yaw_thrust = constrain_float(yaw_thrust, -1.0f, 1.0f);
        limit.yaw = true;
    }

    // 前臂 4 个共轴电机的 RPY：滚转左右差速，不出俯仰（前桨离质心近，俯仰只靠后桨正反转），偏航上下桨差速（左右符号相反）
    const float coax_dw      = coax_downwash();
    const float right_thrust = -0.5f * roll_thrust;
    const float left_thrust  =  0.5f * roll_thrust;
    const float yaw_diff     = 0.5f * yaw_thrust * _yaw_torque_factor;
    const float yaw_up       = yaw_diff * (1.0f + coax_dw);
    const float yaw_dn       = yaw_diff * (1.0f - coax_dw);
    _rpy_out[R_UP]   = right_thrust + yaw_up;
    _rpy_out[R_DOWN] = right_thrust - yaw_dn;
    _rpy_out[L_UP]   = left_thrust - yaw_up;
    _rpy_out[L_DOWN] = left_thrust + yaw_dn;
    // 后桨只出俯仰力矩，不带油门，带符号
    _rpy_out[REAR] = -1.0f * pitch_thrust;

    // 前臂 4 电机 RPY 范围，超出 1.0 时整体缩放
    float rpy_low = 1.0f;
    float rpy_high = -1.0f;
    for (uint8_t i = 0; i < REAR; i++) {
        rpy_low = MIN(rpy_low, _rpy_out[i]);
        rpy_high = MAX(rpy_high, _rpy_out[i]);
    }
    float rpy_scale = 1.0f;
    if (rpy_high - rpy_low > 1.0f) {
        rpy_scale = 1.0f / (rpy_high - rpy_low);
    }
    if (throttle_avg_max + rpy_low < 0.0f) {
        rpy_scale = MIN(rpy_scale, -throttle_avg_max / rpy_low);
    }
    rpy_low *= rpy_scale;
    rpy_high *= rpy_scale;
    for (uint8_t i = 0; i < REAR; i++) {   // 后桨不随前臂缩放
        _rpy_out[i] *= rpy_scale;
    }

    // 油门调整：基座取 -rpy_low，保证最低的电机不小于 0
    const float throttle_best_rpy = -rpy_low;
    float thr_adj = throttle_thrust - throttle_best_rpy;
    float total_rpy_scale = rpy_scale;
    if (rpy_scale < 1.0f) {
        limit.roll = true;
        limit.pitch = true;
        limit.yaw = true;
        if (thr_adj > 0.0f) {
            limit.throttle_upper = true;
        }
        thr_adj = 0.0f;
    } else if (thr_adj < 0.0f) {
        // 基座高于飞行员油门：缩小 RPY，总推力不超过油门指令
        if (throttle_best_rpy > 1e-6f) {
            const float scale2 = MIN(1.0f, throttle_thrust / throttle_best_rpy);
            total_rpy_scale *= scale2;
            for (uint8_t i = 0; i < REAR; i++) {
                _rpy_out[i] *= scale2;
            }
        }
        thr_adj = throttle_thrust - throttle_best_rpy;
    } else if (thr_adj > 1.0f - (throttle_best_rpy + rpy_high)) {
        thr_adj = 1.0f - (throttle_best_rpy + rpy_high);
        limit.throttle_upper = true;
    }
    const float throttle_base = throttle_best_rpy + thr_adj;

    // 最终推力
    for (uint8_t i = 0; i < REAR; i++) {
        _thrust[i] = constrain_float(throttle_base + _rpy_out[i], 0.0f, 1.0f);
    }
    if (_rear_reversible.get() != 0) {
        _thrust[REAR] = constrain_float(_rpy_out[REAR], -1.0f, 1.0f);
        if (fabsf(_rpy_out[REAR]) >= 1.0f ||
            apply_rear_thrust_curve(fabsf(_thrust[REAR])) >= 1.0f) {
            limit.pitch = true;
        }
    } else {
        _thrust[REAR] = constrain_float(throttle_base + _rpy_out[REAR], 0.0f, 1.0f);
    }

    // 倾转角：pitch 反向补偿机体俯仰，前向力叠加在 pitch 上；侧向力靠 roll，左右同号（前右下系，roll 绕机体 +X 为正）
    _tilt_angle_rad[R_PITCH] = alpha_cmd_rad;
    _tilt_angle_rad[L_PITCH] = alpha_cmd_rad;
    _tilt_angle_rad[R_ROLL]  = lateral;
    _tilt_angle_rad[L_ROLL]  = lateral;

    const float rear_raw = (_rear_reversible.get() != 0) ? _rpy_out[REAR] : (throttle_base + _rpy_out[REAR]);
    const float rear_clip_delta = _thrust[REAR] - rear_raw;
    _achieved_rpy.x = total_rpy_scale * (_roll_in + _roll_in_ff);
    _achieved_rpy.y = (_pitch_in + _pitch_in_ff) - (rear_clip_delta / compensation_gain);
    _achieved_rpy.z = total_rpy_scale * (yaw_thrust / compensation_gain);
    uint8_t leg_sat = 0;
    if (total_rpy_scale < 0.9999f || limit.roll) {
        leg_sat |= (1U << 0);
    }
    if (fabsf(rear_clip_delta) > 1e-4f || limit.pitch) {
        leg_sat |= (1U << 1);
    }
    if (total_rpy_scale < 0.9999f || limit.yaw) {
        leg_sat |= (1U << 2);
    }
    _achieved_rpy_sat_mask = leg_sat;
#if HAL_LOGGING_ENABLED
    _log_limits.fetch_or(leg_sat | (limit.yaw ? 8U : 0U) | (fabsf(rear_clip_delta) > 1e-4f ? 16U : 0U) |
                         (total_rpy_scale < 0.9999f ? 32U : 0U) | 64U, std::memory_order_relaxed);
#endif
    _achieved_rpy_valid = !_achieved_rpy.is_nan() && !_achieved_rpy.is_inf();

    _est_body_x_thrust_ratio = 0.0f;

    // 记录输出，用于谐波陷波滤波器
    _throttle_out = throttle_base / compensation_gain;
    _alloc_diag = {};
    _alloc_diag.tho_req = get_throttle();
    _alloc_diag.tho_alloc = _throttle_out;
    _alloc_diag.comp_gain = compensation_gain;
    _alloc_diag.pitch_in = _pitch_in + _pitch_in_ff;
    _alloc_diag.rear_req = _thrust[REAR];
    _alloc_diag.wrench_active = false;
    _alloc_diag.any_limited = true;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 4b: 力和力矩分配（MOT_ALC_EN=1）
////////////////////////////////////////////////////////////////////////////////////////////////////////////

// 在"推力朝上"的虚拟系里分配。虚拟系相对真实机体低头 θ（θ 为俯仰偏置，机体抬头为正），
// A 方案下就是 IMU 旋转后的机体系，姿态环和位置环的输入都在这个系里。
// 中间量 u（8 个）：u0..2 右臂推力矢量、u3..5 左臂推力矢量（虚拟系），u6 后桨推力（沿机体 -Z，
// 以后桨最大推力为 1），u7 共轴反扭矩（沿总推力反方向，即虚拟系偏航轴）。
// 推力以单个前桨最大推力为 1，力矩单位为 推力×m。
// 期望力矩由归一化的 RPY 输入乘换算系数得到，系数取旧混控在 θ=0 时的等效值，原有 PID 参数可以沿用。
// 求解用加权伪逆 u = W⁻¹Bᵀ(BW⁻¹Bᵀ)⁻¹v，再由各臂推力矢量反算推力大小、pitch 和 roll 舵机角。

namespace {

// 机体系 -> 虚拟系
Vector3f m22_body_to_virtual(const Vector3f &b, float c, float s)
{
    return Vector3f(b.x * c + b.z * s, b.y, -b.x * s + b.z * c);
}

// 虚拟系 -> 机体系
Vector3f m22_virtual_to_body(const Vector3f &v, float c, float s)
{
    return Vector3f(v.x * c - v.z * s, v.y, v.x * s + v.z * c);
}

constexpr uint8_t M22_NU = 8;   // 中间量个数
constexpr uint8_t M22_NW = 6;   // 力 3 + 力矩 3

// 在 [lo, hi] 里二分，找 feasible 的边界；feasible_at_lo 为真时返回最大可行值，否则返回最小可行值
template <typename F>
float m22_bisect(float lo, float hi, bool feasible_at_lo, const F &feasible)
{
    for (uint8_t it = 0; it < 10; it++) {
        const float mid = 0.5f * (lo + hi);
        if (feasible(mid) == feasible_at_lo) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return feasible_at_lo ? lo : hi;
}

// 加权最小范数解 u = W⁻¹Bᵀy，其中 (BW⁻¹Bᵀ)y = v。
// 只用 B 的前 nrows 行。对称正定时用 Cholesky 分解，同一分解复用给多个右端项。
bool m22_wls(const float B[M22_NW][M22_NU], const float winv[M22_NU], uint8_t nrows,
             const float *const v[], float *const u[], uint8_t nv)
{
    float L[M22_NW][M22_NW];
    for (uint8_t i = 0; i < nrows; i++) {
        for (uint8_t k = 0; k <= i; k++) {
            float sum = 0.0f;
            for (uint8_t j = 0; j < M22_NU; j++) {
                sum += B[i][j] * winv[j] * B[k][j];
            }
            const float diagonal = sum;
            for (uint8_t j = 0; j < k; j++) {
                sum -= L[i][j] * L[k][j];
            }
            if (!isfinite(sum)) {
                return false;
            }
            if (i == k) {
                // 主元接近零时退出，避免奇异或病态矩阵导致除零或放大误差。
                if (sum <= MAX(1.0e-6f * diagonal, 1.0e-12f)) {
                    return false;
                }
                L[i][i] = sqrtf(sum);
            } else {
                L[i][k] = sum / L[k][k];
            }
        }
    }
    for (uint8_t n = 0; n < nv; n++) {
        float y[M22_NW];
        for (uint8_t i = 0; i < nrows; i++) {
            float sum = v[n][i];
            for (uint8_t k = 0; k < i; k++) {
                sum -= L[i][k] * y[k];
            }
            y[i] = sum / L[i][i];
        }
        for (int8_t i = nrows - 1; i >= 0; i--) {
            float sum = y[i];
            for (uint8_t k = i + 1; k < nrows; k++) {
                sum -= L[k][i] * y[k];
            }
            y[i] = sum / L[i][i];
        }
        for (uint8_t j = 0; j < M22_NU; j++) {
            float sum = 0.0f;
            for (uint8_t i = 0; i < nrows; i++) {
                sum += B[i][j] * y[i];
            }
            u[n][j] = winv[j] * sum;
            if (!isfinite(u[n][j])) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace

struct AP_MotorsTri_M22::WrenchAllocParams {
    Vector3f r_right_b;   // 右臂相对当前质心（真实机体系 FRD）
    Vector3f r_left_b;    // 左臂相对当前质心（真实机体系 FRD，显式独立减 cg_y）
    Vector3f r_rear_b;    // 后桨相对当前质心（真实机体系 FRD）
    Vector3f cg_b;        // 当前质心偏移（相对名义 CAD 质心）
    float nom_arm_y;      // 名义右臂 Y，用于固定 k_roll，避免随 CG 改变姿态环增益
    float nom_rear_x;     // 名义后桨 X，用于固定 k_pitch，避免随 CG 改变姿态环增益
    float km;
    float rear_tr;
    float tangential_weight;

    bool valid() const;
    void build_matrix(float c, float s, const Vector3f &d_v, float B[M22_NW][M22_NU], float winv[M22_NU]) const;
};

bool AP_MotorsTri_M22::WrenchAllocParams::valid() const
{
    return !r_right_b.is_nan() && !r_right_b.is_inf() &&
           !r_left_b.is_nan() && !r_left_b.is_inf() &&
           !r_rear_b.is_nan() && !r_rear_b.is_inf() &&
           !cg_b.is_nan() && !cg_b.is_inf() &&
           fabsf(cg_b.x) <= 0.10f && fabsf(cg_b.y) <= 0.06f && fabsf(cg_b.z) <= 0.10f &&
           isfinite(nom_arm_y) && nom_arm_y > 0.05f &&
           isfinite(nom_rear_x) && nom_rear_x < -0.1f &&
           r_right_b.y > 0.05f && r_left_b.y < -0.05f &&
           r_rear_b.x < -0.1f && r_right_b.x - r_rear_b.x > 0.1f &&
           fabsf(r_right_b.z) < 0.25f && fabsf(r_rear_b.z) < 0.25f &&
           isfinite(km) && km >= 0.01f && km <= 0.5f &&
           isfinite(rear_tr) && rear_tr >= 0.1f && rear_tr <= 2.0f &&
           isfinite(tangential_weight) && tangential_weight >= 0.01f;
}

void AP_MotorsTri_M22::WrenchAllocParams::build_matrix(float c, float s, const Vector3f &d_v,
                                                       float B[M22_NW][M22_NU], float winv[M22_NU]) const
{
    // 几何：在真实机体系下先减去质心偏移，再旋到虚拟系
    const Vector3f r_right = m22_body_to_virtual(r_right_b, c, s);
    const Vector3f r_left  = m22_body_to_virtual(r_left_b, c, s);
    const Vector3f r_rear  = m22_body_to_virtual(r_rear_b, c, s);
    const Vector3f e_rear  = m22_body_to_virtual(Vector3f(0.0f, 0.0f, -1.0f), c, s);

    // 效率矩阵 B（行：Fx Fy Fz τx τy τz；列：中间量），按列填
    for (uint8_t j = 0; j < 3; j++) {
        Vector3f e;
        e[j] = 1.0f;
        const Vector3f tr = r_right % e;
        const Vector3f tl = r_left % e;
        for (uint8_t i = 0; i < 3; i++) {
            B[i][j] = e[i];
            B[i + 3][j] = tr[i];
            B[i][j + 3] = e[i];
            B[i + 3][j + 3] = tl[i];
        }
    }
    // 后桨：推力沿机体 -Z；ccw 桨的反扭矩沿机体 +Z，即 -e_rear
    const Vector3f t_rear = (r_rear % e_rear) - e_rear * km;
    for (uint8_t i = 0; i < 3; i++) {
        B[i][6] = e_rear[i] * rear_tr;
        B[i + 3][6] = t_rear[i] * rear_tr;
        B[i + 3][7] = -d_v[i];
    }

    // 权重的倒数：臂端切向（虚拟系 x、y）代价为 ALC_WT，其余为 1
    const float wt_inv = 1.0f / MAX(tangential_weight, 1.0f);
    for (uint8_t j = 0; j < M22_NU; j++) {
        winv[j] = 1.0f;
    }
    winv[0] = winv[1] = winv[3] = winv[4] = wt_inv;
}

AP_MotorsTri_M22::WrenchAllocParams AP_MotorsTri_M22::wrench_alloc_params() const
{
    const Vector3f cg = get_active_cg();
    return {Vector3f(_arm_x.get() - cg.x,  _arm_y.get() - cg.y, _arm_z.get() - cg.z),
            Vector3f(_arm_x.get() - cg.x, -_arm_y.get() - cg.y, _arm_z.get() - cg.z),
            Vector3f(_rear_x.get() - cg.x, -cg.y,               _rear_z.get() - cg.z),
            cg,
            _arm_y.get(),
            _rear_x.get(),
            _alloc_km.get(), _rear_thrust_ratio.get(), _alloc_tangential_w.get()};
}

bool AP_MotorsTri_M22::wrench_alloc_hover_check() const
{
    const WrenchAllocParams params = wrench_alloc_params();
    if (!params.valid()) {
        return false;
    }

    float B[M22_NW][M22_NU] {};
    float winv[M22_NU];
    params.build_matrix(1.0f, 0.0f, Vector3f(0.0f, 0.0f, -1.0f), B, winv);
    const float v_force[M22_NW] {0.0f, 0.0f, -4.0f, 0.0f, 0.0f, 0.0f};
    float u_force[M22_NU];
    const float *const v[] {v_force};
    float *const u[] {u_force};
    return m22_wls(B, winv, M22_NW, v, u, 1);
}

bool AP_MotorsTri_M22::output_armed_wrench_alloc()
{
    const WrenchAllocParams params = wrench_alloc_params();
    const float compensation_gain = thr_lin.get_compensation_gain();
    if (_rear_reversible.get() != 1 || !params.valid() ||
        !is_positive(compensation_gain) || !isfinite(compensation_gain)) {
        return false;
    }
    auto alloc_limit = limit;
    const float roll_thrust  = (_roll_in + _roll_in_ff) * compensation_gain;
    float yaw_thrust         = (_yaw_in + _yaw_in_ff) * compensation_gain;
    float throttle_thrust    = get_throttle() * compensation_gain;

    // 油门和偏航限幅，与旧混控相同
    const float throttle_thrust_max = _throttle_thrust_max * compensation_gain;
    float throttle_avg_max = _throttle_avg_max * compensation_gain;
    if (throttle_thrust <= 0.0f) {
        throttle_thrust = 0.0f;
        alloc_limit.throttle_lower = true;
    }
    if (throttle_thrust >= throttle_thrust_max) {
        throttle_thrust = throttle_thrust_max;
        alloc_limit.throttle_upper = true;
    }
    throttle_avg_max = constrain_float(throttle_avg_max, throttle_thrust, throttle_thrust_max);
    if (fabsf(yaw_thrust) > 1.0f) {
        yaw_thrust = constrain_float(yaw_thrust, -1.0f, 1.0f);
        alloc_limit.yaw = true;
    }

    // 俯仰偏置：A 方案下取 IMU 旋转角
    const float theta = (get_tilt_enable() != 0) ? radians(AP::ins().get_imu_pitch_rot_deg()) : 0.0f;
    const float c = cosf(theta);
    const float s = sinf(theta);

    // 期望总推力方向（虚拟系）：前向力和侧向力输入沿用旧混控的含义，即推力矢量的倾角。
    // 三维力方式（ALC_F3D=1）下直接用姿态控制器给的方向，长度不是 1：竖直分量约为 -1，即竖直推力等于油门
    const float fwd = (get_tilt_enable() != 0 && _tp != nullptr) ? _forward_in * _tp->fwd_fact.get() : 0.0f;
    const float lat = (get_lateral_enable() == 1 && _tp != nullptr) ? _lateral_in * _tp->lat_fact.get() : 0.0f;
    const bool use_dir = _thrust_dir_valid && thrust_dir_supported() && (get_tilt_enable() != 0) &&
                         (get_lateral_enable() == 1) && !_thrust_dir.is_nan() && !_thrust_dir.is_inf() &&
                         is_negative(_thrust_dir.z);
    const Vector3f d_v = use_dir ? _thrust_dir : Vector3f(cosf(lat) * sinf(fwd), sinf(lat), -cosf(lat) * cosf(fwd));
    const Vector3f d_b = m22_virtual_to_body(d_v, c, s);
    const float alpha_cmd_rad = atan2f(-d_b.x, -d_b.z);
    const float pitch_jff = calc_arm_inertia_ff(alpha_cmd_rad);
    const float pitch_vff = calc_pitch_vel_ff();
    const float pitch_ff = pitch_jff + pitch_vff;
    const float pitch_thrust = (_pitch_in + _pitch_in_ff + pitch_ff) * compensation_gain;

    float B[M22_NW][M22_NU] {};
    float winv[M22_NU];
    params.build_matrix(c, s, d_v, B, winv);

    // 期望力（油门为 1 时）和期望力矩，固定采用名义臂长换算，避免随 CG 改变姿态环开环增益
    const float k_roll  = 2.0f * params.nom_arm_y;
    const float k_pitch = -params.nom_rear_x * params.rear_tr;
    const float k_yaw   = 2.0f * params.km * _yaw_torque_factor;
    const float v_force[M22_NW] {4.0f * d_v.x, 4.0f * d_v.y, 4.0f * d_v.z, 0.0f, 0.0f, 0.0f};
    const float v_rp[M22_NW] {0.0f, 0.0f, 0.0f, k_roll * roll_thrust, k_pitch * pitch_thrust, 0.0f};
    const float v_yaw[M22_NW] {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, k_yaw * yaw_thrust};

    // 力、滚转俯仰力矩、偏航力矩三部分分开解，饱和时按优先级分别缩放。
    // 力的分配本身会附带抵消耦合偏航力矩（如侧向力作用点在质心前方、后桨反扭矩），这部分
    // u_force_yaw 和偏航指令一起按偏航优先级缩放。u_force_noyaw 是不约束偏航力矩、也不用共轴
    // 反扭矩时的解；不去掉反扭矩这一列的话，侧向力使推力倾斜后反扭矩带滚转分量，会被拿去配平滚转
    float u_force[M22_NU];
    float u_rp[M22_NU];
    float u_yaw[M22_NU];
    float u_force_noyaw[M22_NU];
    {
        const float *const vs[3] {v_force, v_rp, v_yaw};
        float *const us[3] {u_force, u_rp, u_yaw};
        const float *const vs_ny[1] {v_force};
        float *const us_ny[1] {u_force_noyaw};
        float winv_ny[M22_NU];
        memcpy(winv_ny, winv, sizeof(winv_ny));
        winv_ny[7] = 0.0f;
        if (!m22_wls(B, winv, M22_NW, vs, us, 3) || !m22_wls(B, winv_ny, M22_NW - 1, vs_ny, us_ny, 1)) {
            return false;
        }
    }
    float u_force_yaw[M22_NU];
    for (uint8_t j = 0; j < M22_NU; j++) {
        u_force_yaw[j] = u_force[j] - u_force_noyaw[j];
    }

    // 检查一组 (油门 k, 滚转俯仰比例 s_rp, 偏航比例 s_y) 能否实现。upper：有桨超过满推力；
    // lower：有桨推力为负，或某臂推力和总推力方向相反（舵机要翻转很大角度才能实现，不允许）
    const float q_scale = 1.0f / (4.0f * params.km);
    const float coax_dw = coax_downwash();
    const float coax_up = 1.0f + coax_dw;
    const float coax_dn = 1.0f - coax_dw;
    struct Eval {
        bool upper;
        bool lower;
        bool ok() const { return !upper && !lower; }
    };
    auto evaluate = [&](float k, float s_rp, float s_y, float *u) -> Eval {
        for (uint8_t j = 0; j < M22_NU; j++) {
            u[j] = k * (u_force_noyaw[j] + s_y * u_force_yaw[j]) + s_rp * u_rp[j] + s_y * u_yaw[j];
        }
        const Vector3f f_r(u[0], u[1], u[2]);
        const Vector3f f_l(u[3], u[4], u[5]);
        const float half_r = 0.5f * f_r.length();
        const float half_l = 0.5f * f_l.length();
        const float q = u[7] * q_scale;
        const float q_up = q * coax_up;
        const float q_dn = q * coax_dn;
        const float t_ru = half_r + q_up;
        const float t_rd = half_r - q_dn;
        const float t_lu = half_l - q_up;
        const float t_ld = half_l + q_dn;
        Eval e;
        e.upper = (MAX(MAX(t_ru, t_rd), MAX(t_lu, t_ld)) > 1.0f) || (fabsf(u[6]) > 1.0f);
        e.lower = (MIN(MIN(t_ru, t_rd), MIN(t_lu, t_ld)) < 0.0f) || (f_r * d_v < 0.0f) || (f_l * d_v < 0.0f);
        return e;
    };

    // 优先级和 AP_MotorsMatrix 一致：滚转俯仰 > 油门 > 偏航（偏航至少保留 MOT_YAW_HEADROOM）
    float u[M22_NU];
    float k = throttle_thrust;
    float s_rp = 1.0f;
    float s_y = 1.0f;
    const float q_yaw_full = MAX(coax_up, coax_dn) * fabsf((k * u_force_yaw[7] + u_yaw[7]) * q_scale);
    const float s_y_min = (q_yaw_full > 1e-6f) ? MIN(1.0f, _yaw_headroom * 0.001f / q_yaw_full) : 1.0f;
    Eval e = evaluate(k, s_rp, s_y, u);
    if (fabsf(u[6]) >= 1.0f) {
        alloc_limit.pitch = true;
    }

    if (e.upper) {
        // 1. 先缩偏航，最少到 s_y_min
        if (evaluate(k, s_rp, s_y_min, u).ok()) {
            s_y = m22_bisect(s_y_min, 1.0f, true, [&](float x) { return evaluate(k, s_rp, x, u).ok(); });
            alloc_limit.yaw = true;
        } else {
            // 2. 偏航到下限后再降油门
            s_y = s_y_min;
            if (s_y < 1.0f) {
                alloc_limit.yaw = true;
            }
            k = m22_bisect(0.0f, k, true, [&](float x) { return !evaluate(x, s_rp, s_y, u).upper; });
            alloc_limit.throttle_upper = true;
        }
        e = evaluate(k, s_rp, s_y, u);
    }
    // 3. 低油门时推力不够出力矩：油门最多抬到 throttle_avg_max，和旧混控一样
    if (e.lower && !e.upper && throttle_avg_max > k && evaluate(throttle_avg_max, s_rp, s_y, u).ok()) {
        k = m22_bisect(k, throttle_avg_max, false, [&](float x) { return evaluate(x, s_rp, s_y, u).ok(); });
        e = evaluate(k, s_rp, s_y, u);
    }
    // 4. 仍不可行：滚转俯仰和偏航一起按比例缩小
    if (!e.ok()) {
        const float s_y0 = s_y;
        const float scale = m22_bisect(0.0f, 1.0f, true, [&](float x) { return evaluate(k, x, x * s_y0, u).ok(); });
        s_rp = scale;
        s_y = scale * s_y0;
        alloc_limit.roll = true;
        alloc_limit.pitch = true;
        alloc_limit.yaw = true;
    }
    evaluate(k, s_rp, s_y, u);
    for (float value : u) {
        if (!isfinite(value)) {
            return false;
        }
    }

    // 输出：两臂推力矢量 -> 推力大小、pitch 和 roll 舵机角
    const float q = u[7] * q_scale;
    const float q_up = q * coax_up;
    const float q_dn = q * coax_dn;
    const Vector3f f_r_b = m22_virtual_to_body(Vector3f(u[0], u[1], u[2]), c, s);
    const Vector3f f_l_b = m22_virtual_to_body(Vector3f(u[3], u[4], u[5]), c, s);
    // 推力方向 d = (-cosβ sinα, sinβ, -cosβ cosα)，推力很小时方向不可信，改用期望总推力方向
    auto arm_angles = [&](const Vector3f &f, float &pitch_rad, float &roll_rad) {
        const Vector3f &dir = (f.length() > 0.02f) ? f : d_b;
        // 以 -theta 为中心取角，机体俯仰接近 180 度时关节指令不会跳一整圈
        pitch_rad = -theta + wrap_PI(atan2f(-dir.x, -dir.z) + theta);
        roll_rad = atan2f(dir.y, norm(dir.x, dir.z));
    };
    arm_angles(f_r_b, _tilt_angle_rad[R_PITCH], _tilt_angle_rad[R_ROLL]);
    arm_angles(f_l_b, _tilt_angle_rad[L_PITCH], _tilt_angle_rad[L_ROLL]);

    const float half_r = 0.5f * f_r_b.length();
    const float half_l = 0.5f * f_l_b.length();
    _thrust[R_UP]   = constrain_float(half_r + q_up, 0.0f, 1.0f);
    _thrust[R_DOWN] = constrain_float(half_r - q_dn, 0.0f, 1.0f);
    _thrust[L_UP]   = constrain_float(half_l - q_up, 0.0f, 1.0f);
    _thrust[L_DOWN] = constrain_float(half_l + q_dn, 0.0f, 1.0f);
    _thrust[REAR]   = constrain_float(u[6], -1.0f, 1.0f);
    if (fabsf(u[6]) >= 1.0f ||
        apply_rear_thrust_curve(fabsf(_thrust[REAR])) >= 1.0f) {
        alloc_limit.pitch = true;
    }

    const float u6_clip_delta = _thrust[REAR] - u[6];
    float yaw_force_resid = 0.0f;
    if (s_y < 0.9999f && is_positive(k_yaw)) {
        // s_y < 1 时，未完全抵消的 u_force_noyaw 偏航分量 = -k*(1 - s_y)*(B_yaw · u_force_yaw)
        float tau_z_fy = 0.0f;
        for (uint8_t j = 0; j < M22_NU; j++) {
            tau_z_fy += B[5][j] * u_force_yaw[j];
        }
        yaw_force_resid = -k * (1.0f - s_y) * tau_z_fy / k_yaw;
    }
    _achieved_rpy.x = s_rp * (_roll_in + _roll_in_ff);
    _achieved_rpy.y = s_rp * (_pitch_in + _pitch_in_ff) - (u6_clip_delta / compensation_gain);
    _achieved_rpy.z = (s_y * yaw_thrust + yaw_force_resid) / compensation_gain;
    uint8_t wa_sat = 0;
    if (s_rp < 0.9999f || alloc_limit.roll) {
        wa_sat |= (1U << 0);
    }
    if (s_rp < 0.9999f || fabsf(u6_clip_delta) > 1e-4f || alloc_limit.pitch) {
        wa_sat |= (1U << 1);
    }
    if (s_y < 0.9999f || fabsf(u6_clip_delta) > 1e-4f || alloc_limit.yaw) {
        wa_sat |= (1U << 2);
    }
    _achieved_rpy_sat_mask = wa_sat;
#if HAL_LOGGING_ENABLED
    _log_limits.fetch_or(wa_sat | ((s_y < 0.9999f || alloc_limit.yaw) ? 8U : 0U) |
                         (fabsf(u6_clip_delta) > 1e-4f ? 16U : 0U) |
                         (s_rp < 0.9999f ? 32U : 0U) | 128U, std::memory_order_relaxed);
#endif
    _achieved_rpy_valid = !_achieved_rpy.is_nan() && !_achieved_rpy.is_inf();

    _est_body_x_thrust_ratio = 0.0f;
    _throttle_out = k / compensation_gain;
    limit = alloc_limit;

    const bool thr_lim = alloc_limit.throttle_lower || alloc_limit.throttle_upper;
    const bool rp_scaled = s_rp < 0.9999f || alloc_limit.roll || alloc_limit.pitch;
    const bool yaw_scaled = s_y < 0.9999f || alloc_limit.yaw;
    const bool rear_clip = fabsf(u6_clip_delta) > 1e-4f;
    const bool joint_clip = _joint_limited_cycle;
    _joint_limited_cycle = false;
    const bool any_lim = thr_lim || rp_scaled || yaw_scaled || rear_clip || joint_clip;
    uint8_t lim_mask = (1U << 0); // bit0 = wrench_active
    if (any_lim)    { lim_mask |= (1U << 1); }
    if (thr_lim)    { lim_mask |= (1U << 2); }
    if (rp_scaled)  { lim_mask |= (1U << 3); }
    if (yaw_scaled) { lim_mask |= (1U << 4); }
    if (rear_clip)  { lim_mask |= (1U << 5); }
    if (joint_clip) { lim_mask |= (1U << 6); }

    _alloc_diag.tho_req = get_throttle();
    _alloc_diag.tho_alloc = _throttle_out;
    _alloc_diag.comp_gain = compensation_gain;
    _alloc_diag.pitch_in = _pitch_in + _pitch_in_ff;
    _alloc_diag.pitch_jff = pitch_jff;
    _alloc_diag.pitch_vff = pitch_vff;
    _alloc_diag.rear_req = _thrust[REAR];
    _alloc_diag.rear_filt = _rear_filt_last;
    _alloc_diag.s_rp = s_rp;
    _alloc_diag.s_y = s_y;
    _alloc_diag.lim_mask = lim_mask;
    _alloc_diag.beta_qsplit = 0.0f;
    _alloc_diag.front_max_T = MAX(MAX(_thrust[R_UP], _thrust[R_DOWN]), MAX(_thrust[L_UP], _thrust[L_DOWN]));
    _alloc_diag.wrench_active = true;
    _alloc_diag.any_limited = any_lim;
    return true;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 4c: Route-2 Fixed Physical Body-Frame Wrench Allocation, Failsafe & Post-Actuator Torque
////////////////////////////////////////////////////////////////////////////////////////////////////////////

bool AP_MotorsTri_M22::get_body_thrust_xz_basis(float &c, float &s,
                                                float &k_x, float &k_z,
                                                float &k_diff, float &k_spin,
                                                bool &lim_diff, bool &lim_spin) const
{
    WITH_SEMAPHORE(_achieved_sem);
    if (!_body_frame_active.load(std::memory_order_acquire) || _body_alloc_failsafe_cycle) {
        return false;
    }
    const WrenchAllocParams params = wrench_alloc_params();
    if (!params.valid()) {
        return false;
    }
    const float yaw_fac = MAX(float(_yaw_torque_factor), 0.1f);
    k_diff = 2.0f * params.nom_arm_y;
    k_spin = 2.0f * params.km * yaw_fac;
    if (!is_positive(k_diff) || !is_positive(k_spin)) {
        return false;
    }

    // Use the CURRENT _thrust_dir (just published by 6DoF rate_controller_run) so k_x/k_z
    // cancels output_armed_wrench_alloc_body() to machine precision on the exact same tick!
    Vector3f dh(0.0f, 0.0f, -1.0f);
    const float d_len = _thrust_dir.length();
    if (_thrust_dir_valid && !_thrust_dir.is_nan() && !_thrust_dir.is_inf() &&
        isfinite(d_len) && d_len >= 0.99f && d_len <= 2.5f) {
        dh = _thrust_dir / d_len;
    } else if (_body_ctx.valid) {
        dh = _body_ctx.d_hat_B;
    } else {
        return false;
    }

    M22Route2::BodyAllocGeom g_tmp {};
    g_tmp.nom_arm_y = params.nom_arm_y;
    g_tmp.r_rear_b = params.r_rear_b;
    g_tmp.km = params.km;
    g_tmp.rear_tr = params.rear_tr;
    const Vector3f ks = M22Route2::body_torque_scales(g_tmp, dh, yaw_fac);
    k_x = ks.x;
    k_z = ks.z;

    M22Route2::ThrustXZBasisState st {}; st.c = _xz_c_state; st.s = _xz_s_state; st.frozen = _xz_frozen; st.recovering = _xz_recovering;
    M22Route2::update_thrust_xz_basis(dh, _dt_s, st);
    c = st.c;
    s = st.s;
    lim_diff = _body_ctx.valid ? _body_ctx.lim_perp : limit.roll;
    lim_spin = _body_ctx.valid ? _body_ctx.lim_par  : limit.yaw;
    return true;
}


bool AP_MotorsTri_M22::wrench_alloc_body_envelope_check() const
{
    if (_tp == nullptr) {
        return false;
    }
    const WrenchAllocParams params = wrench_alloc_params();
    if (!params.valid()) {
        return false;
    }
    M22Route2::BodyAllocGeom g {};
    g.r_right_b = params.r_right_b;
    g.r_left_b = params.r_left_b;
    g.r_rear_b = params.r_rear_b;
    g.nom_arm_y = params.nom_arm_y;
    g.nom_rear_x = params.nom_rear_x;
    if (!isfinite(params.tangential_weight) || params.tangential_weight < 20.0f) {
        return false;
    }
    g.km = params.km;
    g.rear_tr = params.rear_tr;
    g.tangential_weight = MAX(params.tangential_weight, 20.0f);
    g.coax_dw = coax_downwash();
    g.roll_joint_max_deg = constrain_float(_tp->jnt_rol_max.get(), 0.0f, AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG);
    g.pitch_joint_max_deg = constrain_float(_tp->jnt_pit_max.get(), 0.0f, float(AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX));
    const float hov_chk = constrain_float(get_throttle_hover(), 0.35f, 0.80f);
    const float yaw_hr_chk = constrain_float(_yaw_headroom * 0.001f, 0.05f, 0.50f);
    float cg_chk = thr_lin.get_compensation_gain();
#if AP_BATTERY_ENABLED
    const int8_t bidx = thr_lin.get_battery_index();
    if (bidx >= 0 && AP::battery().healthy(uint8_t(bidx))) {
        const float low_v = AP::battery().get_low_voltage(uint8_t(bidx));
        if (is_positive(low_v)) {
            cg_chk = MAX(cg_chk, thr_lin.get_compensation_gain_at_voltage(low_v));
        }
    }
#endif
    cg_chk = constrain_float(cg_chk, 1.0f, 1.50f);
    return M22Route2::body_envelope_check(g, nullptr, hov_chk, cg_chk, yaw_hr_chk);
}

bool AP_MotorsTri_M22::output_armed_wrench_alloc_body()
{
    if (_tp == nullptr || _alloc_enable.get() != 1 || _alloc_force3d.get() != 1 ||
        _rear_reversible.get() != 1 || get_tilt_enable() == 0 || get_lateral_enable() != 1) {
        return false;
    }
    const WrenchAllocParams params = wrench_alloc_params();
    const float compensation_gain = thr_lin.get_compensation_gain();
    if (!params.valid() || !is_positive(compensation_gain) || !isfinite(compensation_gain)) {
        return false;
    }

    const float d_len = _thrust_dir.length();
    if (!_thrust_dir_valid || _thrust_dir.is_nan() || _thrust_dir.is_inf() ||
        !isfinite(d_len) || d_len < 0.99f || d_len > 2.5f) {
        return false;
    }
    const Vector3f d_hat_B = _thrust_dir / d_len;
    const float alpha_cmd_rad = atan2f(-d_hat_B.x, -d_hat_B.z);
    const float pitch_jff = calc_arm_inertia_ff(alpha_cmd_rad);
    const float pitch_vff = calc_pitch_vel_ff();
    const float pitch_ff = pitch_jff + pitch_vff;

    M22Route2::BodyAllocGeom g {};
    g.r_right_b = params.r_right_b;
    g.r_left_b = params.r_left_b;
    g.r_rear_b = params.r_rear_b;
    g.nom_arm_y = params.nom_arm_y;
    g.nom_rear_x = params.nom_rear_x;
    g.km = params.km;
    g.rear_tr = params.rear_tr;
    if (params.tangential_weight < 20.0f) {
        g.tangential_weight = 20.0f;
        const uint32_t now_ms = AP_HAL::millis();
        if (now_ms - _warn_wt_clamp_ms >= 2000U) {
            _warn_wt_clamp_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "M22: MOT_ALC_WT<20 clamped to 20");
        }
    } else {
        g.tangential_weight = params.tangential_weight;
    }
    g.coax_dw = coax_downwash();
    g.roll_joint_max_deg = constrain_float(_tp->jnt_rol_max.get(), 0.0f, AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG);
    g.pitch_joint_max_deg = constrain_float(_tp->jnt_pit_max.get(), 0.0f, float(AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX));
    // Pre-arm body_envelope_check() keeps qsplit_max = 0 (conservative); only the live allocator splits.
    g.qsplit_max = isfinite(_alloc_qsplit.get()) ? constrain_float(_alloc_qsplit.get(), 0.0f, 0.5f) : 0.0f;
    // P2-7: gate hysteresis and beta slew (<= 2.0 /s at the 400 Hz motor rate, measured dt if available).
    // The window is passed into the solver so every bisection feasibility test sees the same beta limits.
    if (_qsplit_prev_valid && isfinite(_qsplit_beta_prev)) {
        const float dt_q = (isfinite(_dt_s) && _dt_s > 0.0f && _dt_s < 0.05f) ? _dt_s : (1.0f / 400.0f);
        const float dbeta = 2.0f * dt_q;
        g.qsplit_gate_hyst = _qsplit_gate_off_prev;
        g.qsplit_win = true;
        g.qsplit_win_lo = _qsplit_beta_prev - dbeta;
        g.qsplit_win_hi = _qsplit_beta_prev + dbeta;
    } else {
        // first cycle after (re)activation: start from 0, closed gate -> tight re-open thresholds
        g.qsplit_gate_hyst = true;
        g.qsplit_win = true;
        g.qsplit_win_lo = -2.0f / 400.0f;
        g.qsplit_win_hi = 2.0f / 400.0f;
    }

    // Physical thrust-direction torque authority scales (closes R1-B P0 & R1-E P0-1):
    // 0 deg: k_x=2*arm_y, k_z=2*km*yaw_fac (matches legacy 1:1); 90 deg: k_x=2*km*yaw_fac, k_z=2*arm_y.
    const float yaw_fac = MAX(float(_yaw_torque_factor), 0.1f);
    const Vector3f k_scales = M22Route2::body_torque_scales(g, d_hat_B, yaw_fac);
    const float k_x = k_scales.x;
    const float k_y = k_scales.y;
    const float k_z = k_scales.z;
    const float roll_thrust  = (_roll_in  + _roll_in_ff) * compensation_gain;
    const float pitch_thrust = (_pitch_in + _pitch_in_ff + pitch_ff) * compensation_gain;
    const float yaw_thrust   = (_yaw_in   + _yaw_in_ff) * compensation_gain;
    const Vector3f tau_des_B(k_x * roll_thrust, k_y * pitch_thrust, k_z * yaw_thrust);

    const M22Route2::BodyAllocResult res = M22Route2::solve_body_wrench(
        g, _thrust_dir, get_throttle(), compensation_gain,
        _throttle_thrust_max, _throttle_avg_max,
        tau_des_B, _yaw_headroom * 0.001f,
        _t2_prev, _t2_prev_valid,
        _arm_pitch_prev_rad, _arm_pitch_prev_valid);
    if (!res.ok) {
        _qsplit_prev_valid = false;
        _qsplit_beta_prev = 0.0f;
        _qsplit_gate_off_prev = true;
        return false;
    }
    _qsplit_beta_prev = isfinite(res.beta_qsplit) ? res.beta_qsplit : 0.0f;
    _qsplit_gate_off_prev = res.qsplit_gate_off;
    _qsplit_prev_valid = true;

    _body_alloc_failsafe_cycle = false;
    for (uint8_t i = 0; i < MotorIndex_COUNT; i++) {
        _thrust[i] = res.thrust[i];
    }
    for (uint8_t i = 0; i < TiltIndex_COUNT; i++) {
        _tilt_angle_rad[i] = res.tilt_rad[i];
    }

    // Closed 5-variable throttle contract: _throttle_out strictly preserves vertical semantics
    _throttle_out = res.tc.throttle_out;
    _est_body_x_thrust_ratio = 0.0f;

    auto alloc_limit = limit;
    alloc_limit.roll |= res.lim_roll;
    alloc_limit.pitch |= res.lim_pitch;
    alloc_limit.yaw |= res.lim_yaw;
    alloc_limit.throttle_upper |= res.lim_thr_upper;
    alloc_limit.throttle_lower |= res.lim_thr_lower;
    const bool rear_curve_sat = res.rear_cmd_sat || (apply_rear_thrust_curve(fabsf(_thrust[REAR])) >= 1.0f - 1.0e-4f);
    if (rear_curve_sat) {
        alloc_limit.pitch = true;
    }
    limit = alloc_limit;

    // Cache allocator context atomically for rate-thread LESO snapshot consistency (REAUDIT-1 P1-2)
    {
        WITH_SEMAPHORE(_achieved_sem);
        _body_ctx.valid = true;
        _body_ctx.comp_gain = compensation_gain;
        _body_ctx.k_x = k_x;
        _body_ctx.k_y = k_y;
        _body_ctx.k_z = k_z;
        _body_ctx.k_x_ref = 2.0f * params.nom_arm_y;
        _body_ctx.k_z_ref = 2.0f * params.km * yaw_fac;
        _body_ctx.pitch_jff = pitch_jff;
        _body_ctx.pitch_vff = pitch_vff;
        _body_ctx.k_tot = res.tc.k_tot_alloc;
        _body_ctx.thr_out = _throttle_out;
        _body_ctx.sigma_min = res.sigma_min;
        _body_ctx.s_perp = res.s_perp;
        _body_ctx.s_par = res.s_par;
        _body_ctx.d_hat_B = res.d_hat_B;
        _body_ctx.tau_des_B = tau_des_B;
        _body_ctx.r_right_b = params.r_right_b;
        _body_ctx.r_left_b = params.r_left_b;
        _body_ctx.r_rear_b = params.r_rear_b;
        _body_ctx.rear_tr = params.rear_tr;
        _body_ctx.km = params.km;
        _body_ctx.coax_dw = g.coax_dw;
        _body_ctx.u6_cmd = _thrust[REAR];
        _body_ctx.front_cmd_sat = res.front_cmd_sat;
        _body_ctx.rear_cmd_sat = rear_curve_sat;
        _body_ctx.lim_perp = res.lim_perp || rear_curve_sat;
        _body_ctx.lim_par  = res.lim_par;
        M22Route2::ThrustXZBasisState xz_st {}; xz_st.c = _xz_c_state; xz_st.s = _xz_s_state; xz_st.frozen = _xz_frozen; xz_st.recovering = _xz_recovering;
        M22Route2::update_thrust_xz_basis(res.d_hat_B, _dt_s, xz_st);
        _xz_c_state = xz_st.c;
        _xz_s_state = xz_st.s;
        _xz_frozen = xz_st.frozen;
        _xz_recovering = xz_st.recovering;
        _body_ctx.c_xz = xz_st.c;
        _body_ctx.s_xz = xz_st.s;

        _headroom.front_max_T = res.front_max_T;
        _headroom.s_par = res.s_par;
        _headroom.s_perp = res.s_perp;
        _headroom.beta_qsplit = res.beta_qsplit;
        _headroom.rear_sat = rear_curve_sat;
        _headroom.valid = true;
        _headroom_ms = MAX(AP_HAL::millis(), 1U);
    }

    // Populate M22A AllocDiag snapshot
    const bool thr_lim = alloc_limit.throttle_lower || alloc_limit.throttle_upper;
    const bool rp_scaled = res.s_perp < 0.9999f || alloc_limit.roll || alloc_limit.pitch;
    const bool yaw_scaled = res.s_par < 0.9999f || alloc_limit.yaw;
    const bool joint_clip = _joint_limited_cycle || res.roll_joint_sat;
    const bool any_lim = thr_lim || rp_scaled || yaw_scaled || rear_curve_sat || joint_clip;
    uint8_t lim_mask = (1U << 0);
    if (any_lim)              { lim_mask |= (1U << 1); }
    if (thr_lim)              { lim_mask |= (1U << 2); }
    if (rp_scaled)            { lim_mask |= (1U << 3); }
    if (yaw_scaled)           { lim_mask |= (1U << 4); }
    if (rear_curve_sat)       { lim_mask |= (1U << 5); }
    if (joint_clip)           { lim_mask |= (1U << 6); }

    _alloc_diag.tho_req = get_throttle();
    _alloc_diag.tho_alloc = _throttle_out;
    _alloc_diag.comp_gain = compensation_gain;
    _alloc_diag.pitch_in = _pitch_in + _pitch_in_ff;
    _alloc_diag.pitch_jff = pitch_jff;
    _alloc_diag.pitch_vff = pitch_vff;
    _alloc_diag.rear_req = _thrust[REAR];
    _alloc_diag.rear_filt = _rear_filt_last;
    _alloc_diag.s_rp = res.s_perp;
    _alloc_diag.s_y = res.s_par;
    _alloc_diag.lim_mask = lim_mask;
    _alloc_diag.beta_qsplit = res.beta_qsplit;
    _alloc_diag.front_max_T = res.front_max_T;
    _alloc_diag.wrench_active = true;
    _alloc_diag.any_limited = any_lim;
    return true;
}

void AP_MotorsTri_M22::output_body_frame_alloc_failsafe()
{
    _body_alloc_fault_latched = true;
    _body_alloc_failsafe_cycle = true;
    _body_ctx.valid = false;
    {
        WITH_SEMAPHORE(_achieved_sem);
        _headroom.valid = false;
    }

    _achieved_rpy.zero();
    _achieved_rpy_sat_mask = 0x07;
    _achieved_rpy_valid = false;

    limit.roll = true;
    limit.pitch = true;
    limit.yaw = true;
    limit.throttle_upper = true;
    if (get_throttle() <= 0.0f) {
        limit.throttle_lower = true;
    }

    Vector3f d_safe(0.0f, 0.0f, -1.0f);
    const AP_AHRS *ahrs = AP_AHRS::get_singleton();
    if (ahrs != nullptr) {
        const Vector3f d_cand = ahrs->get_rotation_body_to_ned().mul_transpose(Vector3f(0.0f, 0.0f, -1.0f));
        const float n = d_cand.length();
        if (!d_cand.is_nan() && !d_cand.is_inf() && n > 0.5f) {
            d_safe = d_cand / n;
        }
    }

    const float roll_lim_rad = (_tp != nullptr)
        ? radians(constrain_float(_tp->jnt_rol_max.get(), 0.0f, AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG))
        : radians(12.0f);
    const float a_safe = atan2f(-d_safe.x, -d_safe.z);
    const float b_safe = constrain_float(atan2f(d_safe.y, norm(d_safe.x, d_safe.z)), -roll_lim_rad, roll_lim_rad);

    _tilt_angle_rad[R_PITCH] = a_safe;
    _tilt_angle_rad[R_ROLL]  = b_safe;
    _tilt_angle_rad[L_PITCH] = a_safe;
    _tilt_angle_rad[L_ROLL]  = b_safe;

    // Keep the basic voltage compensation in the degraded path.  The four
    // front motors remain balanced, and the rear prop keeps the static pitch
    // trim caused by the front/rear lever arms instead of being hard-zeroed.
    const float comp_gain = constrain_float(thr_lin.get_compensation_gain(), 1.0f, 1.50f);
    const float t_front = constrain_float(get_throttle() * comp_gain, 0.0f, 0.95f);
    _thrust[R_UP]   = t_front;
    _thrust[R_DOWN] = t_front;
    _thrust[L_UP]   = t_front;
    _thrust[L_DOWN] = t_front;
    // output_to_motors() explicitly centers the reversible rear prop at 0.5 (PWM 1500)
    // during _body_alloc_failsafe_cycle; keep _thrust[REAR] consistent with that action.
    _thrust[REAR] = 0.0f;

    // P1-V3-5: reset rear LPF immediately; output_to_motors() also bypasses LPF & slew
    _rear_thrust_lpf.reset(0.0f);
    _rear_filt_last = 0.0f;

    // Keep _throttle_out in pre-voltage-compensation semantic matching normal path (REAUDIT-1 P2-2)
    _throttle_out = constrain_float(t_front / comp_gain, 0.0f, 0.95f);
    _est_body_x_thrust_ratio = 0.0f;

    _alloc_diag = {};
    _alloc_diag.tho_req = get_throttle();
    _alloc_diag.tho_alloc = _throttle_out;
    _alloc_diag.comp_gain = comp_gain;
    _alloc_diag.wrench_active = false;
    _alloc_diag.any_limited = true;
    _alloc_diag.lim_mask = 0x7E;

    _body_diag = {};
    _body_diag.k_tot = t_front;
    _body_diag.thr_out = _throttle_out;
    _body_diag.sigma_min = 0.0f;
    _body_diag.sat_mask = 0x87;  // bits 0..2 all saturated + bit7 failsafe active
    _body_diag.failsafe_active = true;
    _body_diag.valid = true;

#if HAL_LOGGING_ENABLED
    _log_limits.fetch_or(0x07 | 8U | 16U | 32U, std::memory_order_relaxed);
#endif
}

void AP_MotorsTri_M22::update_body_achieved_torque(bool rear_rev)
{
    if (_spool_state == SpoolState::SHUT_DOWN ||
        _spool_state == SpoolState::GROUND_IDLE ||
        _body_alloc_failsafe_cycle ||
        !_body_ctx.valid) {
        _achieved_rpy.zero();
        _achieved_rpy_sat_mask = _body_alloc_failsafe_cycle ? 0x07 : 0;
        _achieved_rpy_valid = false;
        return;
    }

    // 1. Recover final actual front-4 normalized thrust (covers curve, volt, spin_min/max, MOT_SLEW)
    const float T_ru = thr_lin.actuator_to_thrust(_actuator[R_UP]);
    const float T_rd = thr_lin.actuator_to_thrust(_actuator[R_DOWN]);
    const float T_lu = thr_lin.actuator_to_thrust(_actuator[L_UP]);
    const float T_ld = thr_lin.actuator_to_thrust(_actuator[L_DOWN]);

    // 2. Recover final actual rear normalized thrust (covers 6 Hz LPF, rear curve, volt, MOT_SLEW)
    float u6_act = 0.0f;
    if (rear_rev) {
        const float diff = _actuator[REAR] - 0.5f;
        if (fabsf(diff) > 1.0e-6f) {
            u6_act = copysignf(remove_rear_thrust_curve(constrain_float(2.0f * fabsf(diff), 0.0f, 1.0f)), diff);
        }
    } else {
        u6_act = thr_lin.actuator_to_thrust(_actuator[REAR]);
    }

    // 3. Query AP_LKJoint measured angles (STATE_ON && err==0 && age<50 ms) by SRV_Channel::Function (P1-V3-4)
    float phys_rad[TiltIndex_COUNT];
    for (uint8_t k = 0; k < TiltIndex_COUNT; k++) {
        phys_rad[k] = _tilt_clamped_phys_rad[k];
    }
    bool meas_ok = false;
#if AP_LKJOINT_ENABLED
    const AP_LKJoint *lkj = AP_LKJoint::get_singleton();
    if (lkj != nullptr && _tp != nullptr) {
        static const int16_t funcs[TiltIndex_COUNT] = {
            int16_t(SRV_Channel::k_m22_rightPitch),
            int16_t(SRV_Channel::k_m22_rightRoll),
            int16_t(SRV_Channel::k_m22_leftPitch),
            int16_t(SRV_Channel::k_m22_leftRoll),
        };
        float meas_deg[TiltIndex_COUNT];
        bool all_ok = true;
        for (uint8_t k = 0; k < TiltIndex_COUNT; k++) {
            if (!lkj->get_angle_deg_for_func_checked(funcs[k], meas_deg[k], 50U)) {
                all_ok = false;
                break;
            }
        }
        if (all_ok) {
            for (uint8_t k = 0; k < TiltIndex_COUNT; k++) {
                const float sign = (_tp->svo_rev[k].get() != 0) ? -1.0f : 1.0f;
                const float off_deg = _tp->svo_off[k].get() * 0.01f;
                phys_rad[k] = radians(sign * (meas_deg[k] - off_deg));
            }
            meas_ok = true;
        }
    }
#endif

    // 4. Exact per-arm body-frame torque reconstruction (P0-V2-2, P1-V2-4, zero col-7 approx)
    const Vector3f e_R_act = M22Route2::arm_dir_body(phys_rad[R_PITCH], phys_rad[R_ROLL]);
    const Vector3f e_L_act = M22Route2::arm_dir_body(phys_rad[L_PITCH], phys_rad[L_ROLL]);
    const Vector3f tau_ach_B = M22Route2::reconstruct_body_torque(
        _body_ctx.r_right_b,
        _body_ctx.r_left_b,
        _body_ctx.r_rear_b,
        e_R_act, e_L_act,
        T_ru, T_rd, T_lu, T_ld,
        u6_act,
        _body_ctx.rear_tr,
        _body_ctx.km,
        _body_ctx.coax_dw);

    // Project achieved and desired torques into the exact orthogonal (diff-lift, pitch, coax-spin)
    // eigenbasis used by AC_AttitudeControl_Multi so LESO (ax=0 diff, ax=1 pitch, ax=2 spin)
    // has invariant physical units & saturation flags across 0..+-120 deg!
    const float cg = _body_ctx.comp_gain;
    float tau_ach_diff = 0.0f, tau_ach_spin = 0.0f;
    float tau_des_diff = 0.0f, tau_des_spin = 0.0f;
    M22Route2::xz_to_diff_spin(_body_ctx.c_xz, _body_ctx.s_xz, tau_ach_B.x, tau_ach_B.z, tau_ach_diff, tau_ach_spin);
    M22Route2::xz_to_diff_spin(_body_ctx.c_xz, _body_ctx.s_xz, _body_ctx.tau_des_B.x, _body_ctx.tau_des_B.z, tau_des_diff, tau_des_spin);

    const Vector3f ach_new(
        tau_ach_diff / (MAX(_body_ctx.k_x_ref, 1.0e-4f) * cg),
        tau_ach_B.y  / (MAX(_body_ctx.k_y,     1.0e-4f) * cg) - (_body_ctx.pitch_jff + _body_ctx.pitch_vff),
        tau_ach_spin / (MAX(_body_ctx.k_z_ref, 1.0e-4f) * cg));

    // Normal rear LPF and motor slew lag are expected dynamics, not saturation.
    // Only allocator/curve saturation freezes the corresponding LESO axis.
    const bool rear_lag_or_sat = _body_ctx.rear_cmd_sat;
    const bool front_lag_or_sat = _body_ctx.front_cmd_sat;

    uint8_t sat_mask = 0;
    const bool diff_sat = (fabsf(tau_des_diff - tau_ach_diff) > MAX(0.02f * _body_ctx.k_x_ref * cg, 0.005f)) ||
                          _body_ctx.lim_perp || (_body_ctx.s_perp < 0.9999f) || front_lag_or_sat;
    const bool pit_sat  = (fabsf(_body_ctx.tau_des_B.y - tau_ach_B.y) > MAX(0.02f * _body_ctx.k_y * cg, 0.005f)) ||
                          _body_ctx.lim_perp || (_body_ctx.s_perp < 0.9999f) || rear_lag_or_sat;
    const bool spin_sat = (fabsf(tau_des_spin - tau_ach_spin) > MAX(0.02f * _body_ctx.k_z_ref * cg, 0.005f)) ||
                          _body_ctx.lim_par  || (_body_ctx.s_par  < 0.9999f) || front_lag_or_sat;
    if (diff_sat) { sat_mask |= (1U << 0); }
    if (pit_sat)  { sat_mask |= (1U << 1); }
    if (spin_sat) { sat_mask |= (1U << 2); }
    if (_joint_limited_cycle) {
        sat_mask |= 0x07;
        _alloc_diag.lim_mask |= (1U << 6) | (1U << 1);
        _alloc_diag.any_limited = true;
    }
    if (!meas_ok) {
        // Use the last clamped angle snapshot and let LESO apply its gentle
        // saturated-state decay.  Do not make a one-cycle encoder dropout look
        // like a hard observer reset.
        sat_mask |= 0x07;
    }

    {
        WITH_SEMAPHORE(_achieved_sem);
        _achieved_rpy = ach_new;
        _achieved_rpy_sat_mask = sat_mask;
        _achieved_rpy_valid = !ach_new.is_nan() && !ach_new.is_inf();
    }

    _body_diag.k_tot = _body_ctx.k_tot;
    _body_diag.thr_out = _body_ctx.thr_out;
    _body_diag.sigma_min = _body_ctx.sigma_min;
    _body_diag.tau_des = _body_ctx.tau_des_B;
    _body_diag.tau_ach = tau_ach_B;
    _body_diag.meas_ang_ok = meas_ok ? 1U : 0U;
    _body_diag.sat_mask = sat_mask;
    _body_diag.failsafe_active = false;
    _body_diag.valid = _achieved_rpy_valid;

#if HAL_LOGGING_ENABLED
    _log_limits.fetch_or(sat_mask | ((_body_ctx.s_par < 0.9999f) ? 8U : 0U) |
                         (rear_lag_or_sat ? 16U : 0U) |
                         ((_body_ctx.s_perp < 0.9999f) ? 32U : 0U) | 128U,
                         std::memory_order_relaxed);
#endif
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 5: _output_test_seq
////////////////////////////////////////////////////////////////////////////////////////////////////////////

// motor_seq 1-5 测电机（5 为后桨，可反转时 PWM 量程中点停转）
// motor_seq 6-9 测舵机：6 右 pitch、7 右 roll、8 左 pitch、9 左 roll
void AP_MotorsTri_M22::set_throttle_passthrough_for_esc_calibration(float throttle_input)
{
    _rear_test_pwm = 0;
    output_esc_calibration_passthrough(throttle_input, rear_reversible() ? REAR : AP_MOTORS_MAX_NUM_MOTORS);
}

bool AP_MotorsTri_M22::rear_motor_test_active(uint16_t pwm) const
{
    // Only the PWM written by a recent rear motor test may bypass shutdown.
    return _rear_test_pwm != 0 && pwm == _rear_test_pwm && AP_HAL::millis() - _rear_test_ms < 250U;
}

void AP_MotorsTri_M22::_output_test_seq(uint8_t motor_seq, int16_t pwm)
{
    _rear_test_pwm = 0;
    if (rear_reversible() && motor_enabled[REAR]) {
        const int16_t pwm_min = get_pwm_output_min();
        const int16_t pwm_max = get_pwm_output_max();
        const int16_t mid = (int32_t(pwm_min) + pwm_max) / 2;
        if (motor_seq == REAR + 1) {
            // Motor test inputs are unidirectional, including raw PWM and pilot throttle.
            if (pwm_max > pwm_min) {
                const int32_t throttle = constrain_int16(pwm, pwm_min, pwm_max) - pwm_min;
                pwm = mid + throttle * (pwm_max - mid) / (pwm_max - pwm_min);
                _rear_test_pwm = pwm;
                _rear_test_ms = AP_HAL::millis();
            } else {
                pwm = mid;
            }
        } else {
            // Clear a previous rear motor command when the operator selects another output.
            rc_write(REAR, mid);
        }
    }

    if (motor_seq >= 1 && motor_seq <= MotorIndex_COUNT) {
        const uint8_t motor_num = motor_seq - 1;
        if (motor_enabled[motor_num]) {
            rc_write(motor_num, pwm);
        }
        return;
    }

    // 舵机测试：PWM 1500 为 0 度，1000 和 2000 为 -90 度和 +90 度
    const float out_cd = constrain_float((pwm - 1500) / 500.0f * 90.0f, -90.0f, 90.0f) * 100.0f;
    switch (motor_seq) {
    case 6:
        servoOutput(R_PITCH, out_cd);
        break;
    case 7:
        servoOutput(R_ROLL, out_cd);
        break;
    case 8:
        servoOutput(L_PITCH, out_cd);
        break;
    case 9:
        servoOutput(L_ROLL, out_cd);
        break;
    default:
        // 无效的测试序号
        return;
    }
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////

#endif  // AP_MOTORS_TRI_M22_ENABLED
