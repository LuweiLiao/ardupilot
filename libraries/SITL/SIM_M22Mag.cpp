#include "SIM_M22Mag.h"
#include "SIM_Aircraft.h"
#include <AP_HAL/AP_HAL.h>

using namespace SITL;

const AP_Param::GroupInfo M22MagParams::var_info[] = {
    // @Param: EN
    // @DisplayName: M22 磁干扰模型
    // @Description: 1 打开（只对 gazebo-m22 有效）
    // @Values: 0:Disabled, 1:Enabled
    AP_GROUPINFO("EN", 1, M22MagParams, enable, 0),

    // @Param: ST
    // @DisplayName: 电机舱磁场强度
    // @Description: 0° 时每个电机舱偶极子在磁力计处产生的场强
    // @Units: mGauss
    AP_GROUPINFO("ST", 2, M22MagParams, strength, 40.0f),

    // @Param: DIR
    // @DisplayName: 0° 时右舱偶极子方向
    // @Description: 机体系前右下，会归一化；左舱 Y 分量取反
    AP_GROUPINFO("DIR", 3, M22MagParams, dir, 0),

    // @Param: POS
    // @DisplayName: 0° 时右舱偶极子位置
    // @Description: 相对磁力计，机体系前右下；左舱 Y 取反
    // @Units: m
    AP_GROUPINFO("POS", 4, M22MagParams, pos, 0),

    // @Param: PIV
    // @DisplayName: 偶极子到 pitch 转轴的距离
    // @Description: 偶极子中心在转轴上方（机体 -Z 方向）多远，转动时偶极子位置跟着变
    // @Units: m
    AP_GROUPINFO("PIV", 5, M22MagParams, pivot, 0.02f),

    // @Param: IMAX
    // @DisplayName: 单个前桨满油门电流
    // @Description: 电流按 IMAX × 油门^1.5 估算，后桨按一半。和 SIM_MAG_MOT 一起产生机体固定的电流干扰
    // @Units: A
    AP_GROUPINFO("IMAX", 6, M22MagParams, imax, 20.0f),

    // @Param: TAU
    // @DisplayName: 舵机滞后
    // @Units: s
    AP_GROUPINFO("TAU", 7, M22MagParams, tau, 0.05f),

    // @Param: DIRL
    // @DisplayName: 0° 时左舱偶极子方向
    // @Description: 机体系前右下，会归一化；全 0 时取右舱方向的镜像（Y 取反）
    AP_GROUPINFO("DIRL", 8, M22MagParams, dirl, 0),

    AP_GROUPEND
};

// 磁偶极子 m 在相对位置 pos 处，对原点（磁力计）产生的场，未乘常数：(3(m·r̂)r̂ - m)/|r|³，r = -pos
Vector3f M22Mag::dipole_field(const Vector3f &pos, const Vector3f &m)
{
    const Vector3f r = -pos;
    const float len = r.length();
    if (len < 0.01f) {
        return Vector3f();
    }
    const Vector3f rh = r / len;
    return (rh * (3.0f * (m * rh)) - m) / (len * len * len);
}

float M22Mag::update(const struct sitl_input &input, const M22MagParams &p, Vector3f &mag_bf)
{
    // 舵机角：插件按 1000 us 对应 135°，SERVO6~9 = 右 pitch、右 roll、左 pitch、左 roll
    const uint64_t now_us = AP_HAL::micros64();
    const float dt = init ? constrain_float((now_us - last_us) * 1.0e-6f, 0.0f, 0.1f) : 0.0f;
    last_us = now_us;
    const float alpha = (p.tau.get() > 0.0f && init) ? constrain_float(dt / p.tau.get(), 0.0f, 1.0f) : 1.0f;
    for (uint8_t i = 0; i < 4; i++) {
        const float cmd = (input.servos[5 + i] - 1500) * 1.0e-3f * radians(135.0f);
        angle[i] = init ? angle[i] + alpha * (cmd - angle[i]) : cmd;
    }
    init = true;

    // 电流：前 4 个电机 0..1，后桨可正反转（1500 停）
    float current = 0.0f;
    for (uint8_t i = 0; i < 4; i++) {
        const float t = constrain_float((input.servos[i] - 1000) * 1.0e-3f, 0.0f, 1.0f);
        current += p.imax.get() * powf(t, 1.5f);
    }
    const float tr = constrain_float(fabsf(input.servos[4] - 1500.0f) / 500.0f, 0.0f, 1.0f);
    current += 0.5f * p.imax.get() * powf(tr, 1.5f);

    if (p.enable.get() != 1 || p.dir.get().length() < 1.0e-3f || p.pos.get().length() < 1.0e-3f) {
        return current;
    }

    // 两个电机舱：0° 时偶极子在 pos、方向 dir；转动 R = R_y(pitch)·R_x(roll)，转轴在 pos 下方 PIV 处
    const Vector3f off(0.0f, 0.0f, -p.pivot.get());
    Vector3f total;
    for (uint8_t side = 0; side < 2; side++) {
        const float sy = (side == 0) ? 1.0f : -1.0f;
        const Vector3f pos0(p.pos.get().x, sy * p.pos.get().y, p.pos.get().z);
        Vector3f m0;
        if (side == 1 && p.dirl.get().length() > 1.0e-3f) {
            m0 = p.dirl.get().normalized();
        } else {
            const Vector3f d = p.dir.get().normalized();
            m0 = Vector3f(d.x, sy * d.y, d.z);
        }
        const Vector3f pivot = pos0 - off;
        // 0° 时的场强归一化到 ST
        const float norm0 = dipole_field(pos0, m0).length();
        if (norm0 < 1.0e-6f) {
            continue;
        }
        Matrix3f R;
        R.from_euler(angle[side * 2 + 1], angle[side * 2], 0.0f);
        const Vector3f pos_now = pivot + R * off;
        total += dipole_field(pos_now, R * m0) * (p.strength.get() / norm0);
    }
    mag_bf += total;
    return current;
}
