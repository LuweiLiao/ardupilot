// 飞轮腿论文 QP 的板载运行时间基准。

#include "AP_Fly_Wheel_Leg.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>

namespace
{

constexpr uint32_t FWL_QP_REPORT_PERIOD_US = 1000000U;
constexpr uint32_t FWL_QP_PERIOD_BUDGET_US = 2500U;
constexpr uint32_t FWL_QP_HISTOGRAM_BIN_US = 5U;
constexpr uint8_t FWL_QP_HISTOGRAM_BINS = 64;

AP_Fly_Wheel_Leg_QP::Input make_benchmark_input(uint32_t sequence)
{
    AP_Fly_Wheel_Leg_QP::Input input {};
    input.mass_kg = 4.0f;
    input.gravity_mss = GRAVITY_MSS;
    input.pitch_rad = radians(5.0f);
    input.accel_down_mss = 0.0f;
    input.contact_arm_m = -0.12f;
    input.friction_mu = 0.8f;
    input.traction_margin = 0.8f;
    input.normal_min_n = 4.0f;
    input.thrust_max_n = 55.0f;
    input.pitch_moment_max_nm = 2.5f;
    input.traction_max_n = 20.0f;
    input.thrust_reference_n = 8.0f;
    input.previous_traction_n = 0.0f;
    input.previous_thrust_n = 8.0f;
    input.previous_pitch_moment_nm = 0.0f;
    input.wrench_force_weight = 1.0f;
    input.wrench_moment_weight = 2.0f;
    input.reference_traction_weight = 0.02f;
    input.reference_thrust_weight = 0.05f;
    input.reference_moment_weight = 0.02f;
    input.slew_traction_weight = 0.05f;
    input.slew_thrust_weight = 0.05f;
    input.slew_moment_weight = 0.05f;

    // 四组均可行的代表工况，使活动约束集合和矩阵求解路径均被覆盖。
    switch (sequence & 3U) {
    case 0:
        input.desired_force_x_n = 4.0f;
        input.desired_pitch_moment_nm = 0.3f;
        break;
    case 1:
        input.desired_force_x_n = 30.0f;
        input.desired_pitch_moment_nm = 0.0f;
        break;
    case 2:
        input.desired_force_x_n = -15.0f;
        input.desired_pitch_moment_nm = -1.0f;
        break;
    default:
        input.desired_force_x_n = 0.0f;
        input.desired_pitch_moment_nm = 3.0f;
        break;
    }
    return input;
}

} // namespace

void AP_Fly_Wheel_Leg::reset_qp_benchmark(uint64_t now_us)
{
    _qp_benchmark = {};
    _qp_benchmark.last_report_us = now_us;
}

void AP_Fly_Wheel_Leg::update_qp_benchmark(uint64_t now_us)
{
    if (!_qp_self_test_passed || _ctrl_params.qp.benchmark_enable.get() <= 0) {
        if (_qp_benchmark.last_report_us != 0U) {
            reset_qp_benchmark(0U);
        }
        return;
    }
    if (_qp_benchmark.last_report_us == 0U) {
        reset_qp_benchmark(now_us);
    }

    const uint8_t repeat_count = (uint8_t)constrain_int16(_ctrl_params.qp.benchmark_runs.get(), 1, 20);
    AP_Fly_Wheel_Leg_QP solver;
    for (uint8_t run = 0; run < repeat_count; run++) {
        const AP_Fly_Wheel_Leg_QP::Input input = make_benchmark_input(_qp_benchmark.sequence++);
        AP_Fly_Wheel_Leg_QP::Output output {};
        const uint32_t begin_us = AP_HAL::micros();
        const bool feasible = solver.solve(input, output);
        const uint32_t elapsed_us = AP_HAL::micros() - begin_us;

        _qp_benchmark.runs++;
        _qp_benchmark.total_us += elapsed_us;
        _qp_benchmark.max_us = MAX(_qp_benchmark.max_us, elapsed_us);
        _qp_benchmark.late_runs += elapsed_us >= FWL_QP_PERIOD_BUDGET_US;
        _qp_benchmark.feasible_runs += feasible && output.feasible;
        _qp_benchmark.last_output = output;
        const uint8_t histogram_index = MIN((uint32_t)(FWL_QP_HISTOGRAM_BINS - 1U), elapsed_us / FWL_QP_HISTOGRAM_BIN_US);
        _qp_benchmark.histogram[histogram_index]++;
    }
}

void AP_Fly_Wheel_Leg::write_qp_benchmark_log(uint64_t now_us)
{
    if (_ctrl_params.qp.benchmark_enable.get() <= 0
        || _qp_benchmark.last_report_us == 0U
        || now_us - _qp_benchmark.last_report_us < FWL_QP_REPORT_PERIOD_US) {
        return;
    }
    if (_qp_benchmark.runs == 0U) {
        reset_qp_benchmark(now_us);
        return;
    }

    const uint32_t percentile_rank = (_qp_benchmark.runs * 99U + 99U) / 100U;
    uint32_t cumulative_count = 0U;
    uint32_t p99_us = FWL_QP_HISTOGRAM_BINS * FWL_QP_HISTOGRAM_BIN_US;
    for (uint8_t index = 0; index < FWL_QP_HISTOGRAM_BINS; index++) {
        cumulative_count += _qp_benchmark.histogram[index];
        if (cumulative_count >= percentile_rank) {
            p99_us = index == FWL_QP_HISTOGRAM_BINS - 1U
                     ? _qp_benchmark.max_us
                     : ((uint32_t)index + 1U) * FWL_QP_HISTOGRAM_BIN_US;
            break;
        }
    }

#if HAL_LOGGING_ENABLED
    AP::logger().Write("FWLQ",
                       "TimeUS,Runs,Feas,AvgUs,MaxUs,P99Us,Late,AMask,Ft,Tr,Mr,Vio",
                       "QIIfffIIffff",
                       now_us,
                       _qp_benchmark.runs,
                       _qp_benchmark.feasible_runs,
                       (float)_qp_benchmark.total_us / (float)_qp_benchmark.runs,
                       (float)_qp_benchmark.max_us,
                       (float)p99_us,
                       _qp_benchmark.late_runs,
                       (uint32_t)_qp_benchmark.last_output.active_constraint_mask,
                       _qp_benchmark.last_output.traction_n,
                       _qp_benchmark.last_output.thrust_n,
                       _qp_benchmark.last_output.pitch_moment_nm,
                       _qp_benchmark.last_output.max_constraint_violation);
#else
    (void)p99_us;
#endif
    reset_qp_benchmark(now_us);
}
