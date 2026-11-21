/*
  M22 倾转三旋翼的磁干扰模型（只给 gazebo-m22 用）

  两臂电机舱各有一个磁偶极子（电机磁钢、舵机等），跟着 pitch、roll 舵机转动；
  偶极子中心离 pitch 转轴有一段距离，转动时位置也会变。磁力计放在原点（机体系，前右下）。
  另外按电机输出估算电池电流，SIM_MAG_MOT（机体固定、按电流缩放）的干扰随之生效。
 */
#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>

struct sitl_input;

namespace SITL {

class M22MagParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    M22MagParams() {
        AP_Param::setup_object_defaults(this, var_info);
    }
    AP_Int8     enable;     // SIM_M22M_EN
    AP_Float    strength;   // SIM_M22M_ST：0° 时每个电机舱在磁力计处的场强，mGauss
    AP_Vector3f dir;        // SIM_M22M_DIR：0° 时右舱偶极子方向（机体系，会归一化）
    AP_Vector3f dirl;       // SIM_M22M_DIRL：0° 时左舱偶极子方向，全 0 时取右舱的镜像（Y 取反）
    AP_Vector3f pos;        // SIM_M22M_POS：0° 时右舱偶极子相对磁力计的位置，m（左舱 Y 取反）
    AP_Float    pivot;      // SIM_M22M_PIV：偶极子中心在 pitch 转轴上方（机体 -Z）多远，m
    AP_Float    imax;       // SIM_M22M_IMAX：单个前桨满油门电流，A（后桨按一半）
    AP_Float    tau;        // SIM_M22M_TAU：舵机实际角度相对指令的一阶滞后，s
};

class M22Mag {
public:
    // 按当前舵机、电机 PWM 更新：给 mag_bf 加电机舱干扰，返回估算的电池电流
    float update(const struct sitl_input &input, const M22MagParams &p, Vector3f &mag_bf);

private:
    float angle[4];         // 滤波后的舵机角，弧度：右 pitch、右 roll、左 pitch、左 roll
    bool  init;
    uint64_t last_us;

    static Vector3f dipole_field(const Vector3f &pos, const Vector3f &m);
};

}  // namespace SITL
