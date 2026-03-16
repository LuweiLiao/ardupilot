#include "AP_Fly_Wheel_Leg_Leg.h"

AP_FlyWheelLeg_Leg::AP_FlyWheelLeg_Leg()
    : _sys_params(nullptr)
    , _channel_params(nullptr)
    , _servo_angle_deg(0.0f)
    , _servo_pwm(1500)
    , _use_direct_pwm(false)
{
}

void AP_FlyWheelLeg_Leg::set_params(const AP_Fly_Wheel_Leg_SYS_Params* sys_params,
                                    const AP_Fly_Wheel_Leg_CHANNEL_Params* channel_params)
{
    _sys_params     = sys_params;
    _channel_params = channel_params;
}

// ====== 逆运动学接口（暂时注释） ======
// void AP_FlyWheelLeg_Leg::set_target_height(float body_height_mm, float lift_mm)
// {
//     _target_height_mm = body_height_mm;
//     _target_lift_mm   = lift_mm;
// }

// ====== 直接控制接口实现 ======
void AP_FlyWheelLeg_Leg::set_servo_angle(float angle_deg)
{
    _servo_angle_deg = angle_deg;
    _use_direct_pwm = false;
}

void AP_FlyWheelLeg_Leg::set_servo_pwm(uint16_t pwm)
{
    _servo_pwm = pwm;
    _use_direct_pwm = true;
}

void AP_FlyWheelLeg_Leg::update()
{
    // ====== 最小实现：单关节舵机直接控制 ======
    if (_sys_params == nullptr || _channel_params == nullptr) {
        return;
    }

    uint16_t pwm_output;

    if (_use_direct_pwm) {
        // 直接使用 PWM 值
        pwm_output = _servo_pwm;
    } else {
        // 角度转 PWM
        pwm_output = angle_to_pwm(_servo_angle_deg,
                                  _sys_params->SERVO_L_DIR.get(),
                                  _sys_params->SERVO_L_OFS.get());
    }

    // 输出到左侧舵机
    SRV_Channels::set_output_pwm(servo_function_left(), pwm_output);
}

// ====== 逆运动学函数（暂时注释） ======
// void AP_FlyWheelLeg_Leg::compute_servo_angles()
// {
//     // 优先使用新的五连杆参数，若未配置则回退到旧参数兼容
//     const float base_dist = (_sys_params->BASE_DIST.get() > 1.0f) ? _sys_params->BASE_DIST.get() : _sys_params->FRAME_WIDTH.get();
//     float act_l = _sys_params->ACT_LEN_L.get();
//     float act_r = _sys_params->ACT_LEN_R.get();
//     float pas_l = _sys_params->PAS_LEN_L.get();
//     float pas_r = _sys_params->PAS_LEN_R.get();
//
//     if (act_l <= 1.0f) {
//         act_l = _sys_params->LONG_LEG.get();
//     }
//     if (act_r <= 1.0f) {
//         act_r = _sys_params->LONG_LEG.get();
//     }
//     if (pas_l <= 1.0f) {
//         pas_l = _sys_params->SHORT_LEG1.get();
//     }
//     if (pas_r <= 1.0f) {
//         pas_r = _sys_params->SHORT_LEG2.get();
//     }
//
//     // 足端目标点，使用机体中心系：X向右，Y向下
//     const float foot_x = _sys_params->FOOT_X_OFS.get();
//     float foot_y = _target_height_mm + _target_lift_mm;
//
//     // 可达高度上界：避免进入不可解区
//     const float max_reach_l = act_l + pas_l;
//     const float max_reach_r = act_r + pas_r;
//     const float max_reach = MAX(max_reach_l, max_reach_r);
//     foot_y = constrain_float(foot_y, 0.0f, MAX(1.0f, max_reach - 1.0f));
//
//     float left_deg = _servo_left_deg;
//     float right_deg = _servo_right_deg;
//     const bool left_ok = solve_single_side(-0.5f * base_dist, foot_x, foot_y, act_l, pas_l, true, left_deg);
//     const bool right_ok = solve_single_side(0.5f * base_dist, foot_x, foot_y, act_r, pas_r, false, right_deg);
//
//     // 任一侧不可解时保持上一次结果，避免瞬时跳变
//     if (left_ok) {
//         _servo_left_deg = left_deg;
//     }
//     if (right_ok) {
//         _servo_right_deg = right_deg;
//     }
// }

// bool AP_FlyWheelLeg_Leg::solve_single_side(float base_x_mm,
//                                            float foot_x_mm,
//                                            float foot_y_mm,
//                                            float active_len_mm,
//                                            float passive_len_mm,
//                                            bool left_side,
//                                            float& servo_deg) const
// {
//     if (active_len_mm <= 1.0f || passive_len_mm <= 1.0f) {
//         return false;
//     }
//
//     const float dx = foot_x_mm - base_x_mm;
//     const float dy = foot_y_mm;
//     float r = sqrtf(dx * dx + dy * dy);
//     if (r < 1e-3f) {
//         r = 1e-3f;
//     }
//
//     // 将目标距离限制到连杆可达区域内，避免 acos 数值错误
//     const float r_min = fabsf(active_len_mm - passive_len_mm) + 1e-3f;
//     const float r_max = active_len_mm + passive_len_mm - 1e-3f;
//     r = constrain_float(r, r_min, r_max);
//
//     const float phi = atan2f(dy, dx);
//     const float c_beta = constrain_float((active_len_mm * active_len_mm + r * r - passive_len_mm * passive_len_mm) /
//                                              (2.0f * active_len_mm * r),
//                                          -1.0f,
//                                          1.0f);
//     const float beta = acosf(c_beta);
//
//     // 左右两侧采用镜像装配，选择相反分支
//     const float theta = left_side ? (phi - beta) : (phi + beta);
//     servo_deg = wrap_180(degrees(theta));
//     return true;
// }

uint16_t AP_FlyWheelLeg_Leg::angle_to_pwm(float angle_deg, int8_t dir, int16_t offset_us) const
{
    const float pwm_min = get_pwm_min();
    const float pwm_max = get_pwm_max();
    const float pwm_mid = 0.5f * (pwm_min + pwm_max);
    const float pwm_half = 0.5f * (pwm_max - pwm_min);

    float angle = angle_deg * (float)dir;
    float pwm = pwm_mid + (angle / 90.0f) * pwm_half;
    pwm += (float)offset_us;

    return (uint16_t)constrain_float(pwm, pwm_min, pwm_max);
}

SRV_Channel::Aux_servo_function_t AP_FlyWheelLeg_Leg::servo_function_left() const
{
    return SRV_Channel::k_flywheel_leg_lf;
}

// ====== 右侧舵机接口（暂时注释） ======
// SRV_Channel::Aux_servo_function_t AP_FlyWheelLeg_Leg::servo_function_right() const
// {
//     return SRV_Channel::k_flywheel_leg_rf;
// }

float AP_FlyWheelLeg_Leg::get_pwm_min() const
{
    const float pwm_min = _channel_params->pwm_min.get();
    return (pwm_min > 0.0f) ? pwm_min : 1000.0f;
}

float AP_FlyWheelLeg_Leg::get_pwm_max() const
{
    const float pwm_max = _channel_params->pwm_max.get();
    return (pwm_max > 0.0f) ? pwm_max : 2000.0f;
}
