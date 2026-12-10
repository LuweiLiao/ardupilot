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
# include <AP_Math/AP_Math.h>
# include <AP_Vehicle/AP_Vehicle_Type.h>
# include <GCS_MAVLink/GCS.h>
# include <AP_InertialSensor/AP_InertialSensor.h>

# include "AP_MotorsTri_M22.h"

extern const AP_HAL::HAL& hal;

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

    // 27~36 留给 wrench-alloc 分支的 MOT_ALC_* 参数。
    // @Param: REAR_FILT
    // @DisplayName: 后桨推力指令低通滤波截止频率
    // @Description: 对可正反转后桨的有符号推力指令做低通滤波，设为 0 关闭滤波。
    // @Units: Hz
    // @Range: 0 50
    // @User: Advanced
    AP_GROUPINFO("REAR_FILT", 37, AP_MotorsTri_M22, _rear_filt_hz, 6.0f),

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

// Measured roll stops are -14.6/+15.6 deg. Use a symmetric limit inside both stops.
static constexpr float ROLL_JOINT_LIMIT_DEG = 14.0f;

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
          rol_max >= 0.0f && rol_max <= ROLL_JOINT_LIMIT_DEG)) {
        hal.util->snprintf(buffer, buflen, "TRI_M22: Invalid angle limits");
        return false;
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
        ? constrain_float(_tp->jnt_rol_max.get(), 0.0f, ROLL_JOINT_LIMIT_DEG)
        : constrain_float(_tp->jnt_pit_max.get(), 0.0f, float(AP_MOTORS_TRI_M22_PITCH_ANGLE_MAX));
    const float sign = (_tp->svo_rev[servo_index].get() != 0) ? -1.0f : 1.0f;
    const float output_cd = sign * svo_out_cd + _tp->svo_off[servo_index].get();
    SRV_Channels::set_output_scaled(func, constrain_float(output_cd, -max_deg * 100.0f, max_deg * 100.0f));
}

// output_to_motors - 发送电机与舵机指令
// 前 4 个电机指令 0..1。可反转后桨以 0.5 为停转点，正负推力分别映射到中点两侧。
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
            rear_act = 0.5f;
            if (!is_zero(t_filt)) {
                const float rear_mag = constrain_float(thr_lin.apply_thrust_curve_and_volt_scaling(fabsf(t_filt)), 0.0f, 1.0f);
                rear_act += copysignf(0.5f * rear_mag, t_filt);
            }
        } else {
            rear_act = thr_lin.thrust_to_actuator(t);
        }
        set_actuator_with_slew(_actuator[REAR], rear_act);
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

    servoOutput(R_PITCH, degrees(_tilt_angle_rad[R_PITCH]) * 100.0f);
    servoOutput(R_ROLL,  degrees(_tilt_angle_rad[R_ROLL])  * 100.0f);
    servoOutput(L_PITCH, degrees(_tilt_angle_rad[L_PITCH]) * 100.0f);
    servoOutput(L_ROLL,  degrees(_tilt_angle_rad[L_ROLL])  * 100.0f);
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

////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SECTION 4: output_armed_stabilizing（定点变姿混控）
////////////////////////////////////////////////////////////////////////////////////////////////////////////

// 流程：RPY 输入 -> 前臂 4 个共轴电机推力 + 后桨推力 -> 4 路倾转角
// 定点变姿：pitch 舵机取 -imu_pitch_rot，机体俯仰变化时推力矢量保持朝上
// 第一版：未按前后臂长做力矩归一化，侧向力符号待 SITL 验证
void AP_MotorsTri_M22::output_armed_stabilizing()
{
    // 电压和高度补偿
    const float compensation_gain = thr_lin.get_compensation_gain();
    const float roll_thrust  = (_roll_in + _roll_in_ff) * compensation_gain;
    const float pitch_thrust = (_pitch_in + _pitch_in_ff) * compensation_gain;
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
    const float right_thrust = -0.5f * roll_thrust;
    const float left_thrust  =  0.5f * roll_thrust;
    const float yaw_diff     = 0.5f * yaw_thrust * _yaw_torque_factor;
    _rpy_out[R_UP]   = right_thrust + yaw_diff;
    _rpy_out[R_DOWN] = right_thrust - yaw_diff;
    _rpy_out[L_UP]   = left_thrust - yaw_diff;
    _rpy_out[L_DOWN] = left_thrust + yaw_diff;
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
            thr_lin.apply_thrust_curve_and_volt_scaling(fabsf(_thrust[REAR])) >= 1.0f) {
            limit.pitch = true;
        }
    } else {
        _thrust[REAR] = constrain_float(throttle_base + _rpy_out[REAR], 0.0f, 1.0f);
    }

    // 倾转角：pitch 反向补偿机体俯仰，前向力叠加在 pitch 上；侧向力靠 roll，左右同号（前右下系，roll 绕机体 +X 为正）
    const float pitch_comp = (get_tilt_enable() != 0) ? -radians(AP::ins().get_imu_pitch_rot_deg()) : 0.0f;
    const float forward = (get_tilt_enable() != 0) ? _forward_in * _tp->fwd_fact : 0.0f;
    const float lateral = (get_lateral_enable() == 1) ? _lateral_in * _tp->lat_fact : 0.0f;
    _tilt_angle_rad[R_PITCH] = pitch_comp - forward;
    _tilt_angle_rad[L_PITCH] = pitch_comp - forward;
    _tilt_angle_rad[R_ROLL]  = lateral;
    _tilt_angle_rad[L_ROLL]  = lateral;

    _est_body_x_thrust_ratio = 0.0f;

    // 记录输出，用于谐波陷波滤波器
    _throttle_out = throttle_base / compensation_gain;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////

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
