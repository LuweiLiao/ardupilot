#pragma once

#include <stdint.h>

// 论文中的接触阶段三变量 QP。该类不依赖飞控状态和执行器，便于单独验证。
class AP_Fly_Wheel_Leg_QP
{
public:
    struct Input {
        float mass_kg;
        float gravity_mss;
        float pitch_rad;
        float accel_down_mss;
        float contact_arm_m;
        float friction_mu;
        float traction_margin;
        float normal_min_n;
        float thrust_max_n;
        float pitch_moment_max_nm;
        float traction_max_n;
        float desired_force_x_n;
        float desired_pitch_moment_nm;
        float thrust_reference_n;
        float previous_traction_n;
        float previous_thrust_n;
        float previous_pitch_moment_nm;
        float wrench_force_weight;
        float wrench_moment_weight;
        float reference_traction_weight;
        float reference_thrust_weight;
        float reference_moment_weight;
        float slew_traction_weight;
        float slew_thrust_weight;
        float slew_moment_weight;
    };

    struct Output {
        bool feasible;
        float traction_n;
        float thrust_n;
        float pitch_moment_nm;
        float objective;
        float max_constraint_violation;
        uint16_t active_constraint_mask;
    };

    bool solve(const Input &input, Output &output) const;

    // 覆盖正常、受限和不可行工况，用于固件启动时确认求解器基本正确性。
    static bool self_test();

private:
    static constexpr uint8_t kVariableCount = 3;
    static constexpr uint8_t kConstraintCount = 9;
    static constexpr uint8_t kMaxKktSize = kVariableCount + kVariableCount;

    static bool solve_linear_system(float matrix[kMaxKktSize][kMaxKktSize + 1],
                                    uint8_t size,
                                    float result[kMaxKktSize]);
    static uint8_t bit_count(uint16_t value);
    static bool finite_input(const Input &input);
};
