// 飞轮腿接触阶段固定维度 QP 求解器。

#include "AP_Fly_Wheel_Leg_QP.h"

#include <AP_Math/AP_Math.h>

namespace
{

constexpr float FWL_QP_EPSILON = 1.0e-5f;
constexpr float FWL_QP_CONSTRAINT_TOLERANCE = 2.0e-4f;

AP_Fly_Wheel_Leg_QP::Input default_test_input()
{
    return {
        .mass_kg = 4.0f,
        .gravity_mss = GRAVITY_MSS,
        .pitch_rad = radians(5.0f),
        .accel_down_mss = 0.0f,
        .contact_arm_m = -0.12f,
        .friction_mu = 0.8f,
        .traction_margin = 0.8f,
        .normal_min_n = 4.0f,
        .thrust_max_n = 55.0f,
        .pitch_moment_max_nm = 2.5f,
        .traction_max_n = 20.0f,
        .desired_force_x_n = 4.0f,
        .desired_pitch_moment_nm = 0.3f,
        .thrust_reference_n = 8.0f,
        .previous_traction_n = 0.0f,
        .previous_thrust_n = 8.0f,
        .previous_pitch_moment_nm = 0.0f,
        .wrench_force_weight = 1.0f,
        .wrench_moment_weight = 2.0f,
        .reference_traction_weight = 0.02f,
        .reference_thrust_weight = 0.05f,
        .reference_moment_weight = 0.02f,
        .slew_traction_weight = 0.05f,
        .slew_thrust_weight = 0.05f,
        .slew_moment_weight = 0.05f,
    };
}

} // namespace

bool AP_Fly_Wheel_Leg_QP::finite_input(const Input &input)
{
    const float *values = &input.mass_kg;
    constexpr uint8_t value_count = sizeof(Input) / sizeof(float);
    for (uint8_t i = 0; i < value_count; i++) {
        if (!isfinite(values[i])) {
            return false;
        }
    }
    return input.mass_kg > 0.0f
           && input.gravity_mss > 0.0f
           && input.friction_mu >= 0.0f
           && input.traction_margin >= 0.0f
           && input.normal_min_n >= 0.0f
           && input.thrust_max_n >= 0.0f
           && input.pitch_moment_max_nm >= 0.0f
           && input.traction_max_n >= 0.0f;
}

uint8_t AP_Fly_Wheel_Leg_QP::bit_count(uint16_t value)
{
    uint8_t count = 0;
    while (value != 0U) {
        count += value & 1U;
        value >>= 1U;
    }
    return count;
}

bool AP_Fly_Wheel_Leg_QP::solve_linear_system(float matrix[kMaxKktSize][kMaxKktSize + 1],
        uint8_t size,
        float result[kMaxKktSize])
{
    for (uint8_t pivot = 0; pivot < size; pivot++) {
        uint8_t best_row = pivot;
        for (uint8_t row = pivot + 1; row < size; row++) {
            if (fabsf(matrix[row][pivot]) > fabsf(matrix[best_row][pivot])) {
                best_row = row;
            }
        }
        if (fabsf(matrix[best_row][pivot]) < FWL_QP_EPSILON) {
            return false;
        }
        if (best_row != pivot) {
            for (uint8_t column = pivot; column <= size; column++) {
                const float value = matrix[pivot][column];
                matrix[pivot][column] = matrix[best_row][column];
                matrix[best_row][column] = value;
            }
        }

        const float divisor = matrix[pivot][pivot];
        for (uint8_t column = pivot; column <= size; column++) {
            matrix[pivot][column] /= divisor;
        }
        for (uint8_t row = 0; row < size; row++) {
            if (row == pivot) {
                continue;
            }
            const float scale = matrix[row][pivot];
            if (fabsf(scale) < FWL_QP_EPSILON) {
                continue;
            }
            for (uint8_t column = pivot; column <= size; column++) {
                matrix[row][column] -= scale * matrix[pivot][column];
            }
        }
    }

    for (uint8_t row = 0; row < size; row++) {
        result[row] = matrix[row][size];
    }
    return true;
}

bool AP_Fly_Wheel_Leg_QP::solve(const Input &input, Output &output) const
{
    output = {};
    if (!finite_input(input)) {
        return false;
    }

    const float cos_pitch = cosf(input.pitch_rad);
    if (!is_positive(cos_pitch)) {
        return false;
    }

    const float normal_without_thrust = input.mass_kg * (input.gravity_mss - input.accel_down_mss);
    const float contact_thrust_max = constrain_float((normal_without_thrust - input.normal_min_n) / cos_pitch,
                                     0.0f,
                                     input.thrust_max_n);
    const float traction_limit_gain = input.traction_margin * input.friction_mu;

    float hessian[kVariableCount][kVariableCount] {};
    float gradient[kVariableCount] {};
    const float wrench_map[2][kVariableCount] = {
        { 1.0f, sinf(input.pitch_rad), 0.0f },
        { input.contact_arm_m, 0.0f, 1.0f },
    };
    const float wrench_weight[2] = {
        MAX(input.wrench_force_weight, 0.0f),
        MAX(input.wrench_moment_weight, 0.0f),
    };
    const float desired_wrench[2] = {
        input.desired_force_x_n,
        input.desired_pitch_moment_nm,
    };
    for (uint8_t row = 0; row < 2; row++) {
        for (uint8_t i = 0; i < kVariableCount; i++) {
            gradient[i] -= wrench_map[row][i] * wrench_weight[row] * desired_wrench[row];
            for (uint8_t j = 0; j < kVariableCount; j++) {
                hessian[i][j] += wrench_map[row][i] * wrench_weight[row] * wrench_map[row][j];
            }
        }
    }

    const float reference[kVariableCount] = { 0.0f, input.thrust_reference_n, 0.0f };
    const float previous[kVariableCount] = {
        input.previous_traction_n,
        input.previous_thrust_n,
        input.previous_pitch_moment_nm,
    };
    const float reference_weight[kVariableCount] = {
        MAX(input.reference_traction_weight, 0.0f),
        MAX(input.reference_thrust_weight, 0.0f),
        MAX(input.reference_moment_weight, 0.0f),
    };
    const float slew_weight[kVariableCount] = {
        MAX(input.slew_traction_weight, 0.0f),
        MAX(input.slew_thrust_weight, 0.0f),
        MAX(input.slew_moment_weight, 0.0f),
    };
    for (uint8_t i = 0; i < kVariableCount; i++) {
        hessian[i][i] += reference_weight[i] + slew_weight[i] + FWL_QP_EPSILON;
        gradient[i] -= reference_weight[i] * reference[i] + slew_weight[i] * previous[i];
    }

    float constraint[kConstraintCount][kVariableCount] {};
    float bound[kConstraintCount] {};
    constraint[0][0] = 1.0f;
    constraint[0][1] = traction_limit_gain * cos_pitch;
    bound[0] = traction_limit_gain * normal_without_thrust;
    constraint[1][0] = -1.0f;
    constraint[1][1] = traction_limit_gain * cos_pitch;
    bound[1] = traction_limit_gain * normal_without_thrust;
    constraint[2][1] = cos_pitch;
    bound[2] = normal_without_thrust - input.normal_min_n;
    constraint[3][1] = 1.0f;
    bound[3] = contact_thrust_max;
    constraint[4][1] = -1.0f;
    constraint[5][2] = 1.0f;
    bound[5] = input.pitch_moment_max_nm;
    constraint[6][2] = -1.0f;
    bound[6] = input.pitch_moment_max_nm;
    constraint[7][0] = 1.0f;
    bound[7] = input.traction_max_n;
    constraint[8][0] = -1.0f;
    bound[8] = input.traction_max_n;

    float best_solution[kVariableCount] {};
    float best_objective = 0.0f;
    uint16_t best_mask = 0;
    bool found = false;

    for (uint16_t active_mask = 0; active_mask < (1U << kConstraintCount); active_mask++) {
        const uint8_t active_count = bit_count(active_mask);
        if (active_count > kVariableCount) {
            continue;
        }
        const uint8_t system_size = kVariableCount + active_count;
        float kkt[kMaxKktSize][kMaxKktSize + 1] {};
        for (uint8_t row = 0; row < kVariableCount; row++) {
            for (uint8_t column = 0; column < kVariableCount; column++) {
                kkt[row][column] = hessian[row][column];
            }
            kkt[row][system_size] = -gradient[row];
        }

        uint8_t active_index = 0;
        for (uint8_t constraint_index = 0; constraint_index < kConstraintCount; constraint_index++) {
            if ((active_mask & (1U << constraint_index)) == 0U) {
                continue;
            }
            const uint8_t kkt_row = kVariableCount + active_index;
            for (uint8_t variable = 0; variable < kVariableCount; variable++) {
                kkt[variable][kkt_row] = constraint[constraint_index][variable];
                kkt[kkt_row][variable] = constraint[constraint_index][variable];
            }
            kkt[kkt_row][system_size] = bound[constraint_index];
            active_index++;
        }

        float solution[kMaxKktSize] {};
        if (!solve_linear_system(kkt, system_size, solution)) {
            continue;
        }

        bool feasible = true;
        for (uint8_t constraint_index = 0; constraint_index < kConstraintCount; constraint_index++) {
            float residual = -bound[constraint_index];
            for (uint8_t variable = 0; variable < kVariableCount; variable++) {
                residual += constraint[constraint_index][variable] * solution[variable];
            }
            if (residual > FWL_QP_CONSTRAINT_TOLERANCE) {
                feasible = false;
                break;
            }
        }
        for (uint8_t multiplier = 0; feasible && multiplier < active_count; multiplier++) {
            if (solution[kVariableCount + multiplier] < -FWL_QP_CONSTRAINT_TOLERANCE) {
                feasible = false;
            }
        }
        if (!feasible) {
            continue;
        }

        float objective = 0.0f;
        for (uint8_t row = 0; row < kVariableCount; row++) {
            objective += gradient[row] * solution[row];
            for (uint8_t column = 0; column < kVariableCount; column++) {
                objective += 0.5f * solution[row] * hessian[row][column] * solution[column];
            }
        }
        if (!found || objective < best_objective) {
            found = true;
            best_objective = objective;
            best_mask = active_mask;
            for (uint8_t variable = 0; variable < kVariableCount; variable++) {
                best_solution[variable] = solution[variable];
            }
        }
    }

    if (!found) {
        return false;
    }

    output.feasible = true;
    output.traction_n = best_solution[0];
    output.thrust_n = best_solution[1];
    output.pitch_moment_nm = best_solution[2];
    output.objective = best_objective;
    output.active_constraint_mask = best_mask;
    output.max_constraint_violation = 0.0f;
    for (uint8_t constraint_index = 0; constraint_index < kConstraintCount; constraint_index++) {
        float residual = -bound[constraint_index];
        for (uint8_t variable = 0; variable < kVariableCount; variable++) {
            residual += constraint[constraint_index][variable] * best_solution[variable];
        }
        output.max_constraint_violation = MAX(output.max_constraint_violation, residual);
    }
    return true;
}

bool AP_Fly_Wheel_Leg_QP::self_test()
{
    AP_Fly_Wheel_Leg_QP solver;
    Output output {};
    Input input = default_test_input();
    if (!solver.solve(input, output) || !output.feasible
        || output.max_constraint_violation > FWL_QP_CONSTRAINT_TOLERANCE) {
        return false;
    }

    input.desired_force_x_n = 100.0f;
    if (!solver.solve(input, output) || !output.feasible
        || fabsf(output.traction_n) > input.traction_max_n + FWL_QP_CONSTRAINT_TOLERANCE) {
        return false;
    }

    input.normal_min_n = input.mass_kg * input.gravity_mss + 1.0f;
    return !solver.solve(input, output);
}
