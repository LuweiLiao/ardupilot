#include "Copter.h"

#if AP_SCRIPTING_ENABLED && AP_MOTORS_TRI_M22_ENABLED

/*
  M22 电机舱磁干扰：地面学习和飞行中补偿

  电机磁钢、舵机等装在电机舱上，跟着 pitch 舵机绕转轴转。磁源绕自己所在位置转动时，
  磁力计处的场是磁矩的线性函数，磁矩随角度 α 按 R_y(α) 变化，所以干扰变化正好是
      Δb(α) = A·(1 - cosα) + B·sinα
  磁源中心离转轴有距离时，位置也跟着转，会多出高次项。再加上二阶项
      + C·(1 - cos2α) + D·sin2α
  仿真里磁源离转轴 0.10 m 时，一阶拟合残差 10.6 mGauss，加二阶后 1.0 mGauss。
  A~D 为三维向量，每个磁力计一组。拟合残差太大说明模型不适用，不保存。

  学习（TTLT_MAGC_RUN=1，上锁、电机不转、飞机放稳）：两臂 pitch 舵机依次转到下面的角度，
  每个角度先等 2 s 让舵机到位，再把 1.5 s 内的磁力计读数取平均。地球磁场不变，所以读数相对
  0° 的变化就是干扰。三次 0° 读数用来检查飞机有没有被动过。
  补偿（TTLT_MAGC_EN=1）：每个周期按两臂 pitch 舵机指令角算出干扰，通过 Compass::set_tilt_offset
  从读数里减掉。学习时补偿关掉。
 */

namespace {
constexpr int8_t magc_angles_deg[] = {0, -15, -30, -45, -60, -75, -90, 0, 15, 30, 45, 60, 75, 90, 0};
constexpr uint8_t MAGC_NSTEP = ARRAY_SIZE(magc_angles_deg);
constexpr uint32_t MAGC_SETTLE_MS = 2000;
constexpr uint32_t MAGC_STEP_MS = 3500;
constexpr float MAGC_ZERO_TOL = 3.0f;    // 三次 0° 读数允许的差，mGauss
constexpr float MAGC_RESID_TOL = 5.0f;   // 拟合残差上限，mGauss
constexpr uint8_t MAGC_NMAG = 3;
constexpr uint8_t MAGC_NBASIS = 4;

// 基函数：1-cosα、sinα、1-cos2α、sin2α（都在 α=0 时为 0）
void magc_basis(float a, float h[MAGC_NBASIS])
{
    h[0] = 1.0f - cosf(a);
    h[1] = sinf(a);
    h[2] = 1.0f - cosf(2.0f * a);
    h[3] = sinf(2.0f * a);
}

Vector3f magc_model(const Vector3f c[MAGC_NBASIS], float a)
{
    float h[MAGC_NBASIS];
    magc_basis(a, h);
    Vector3f d;
    for (uint8_t r = 0; r < MAGC_NBASIS; r++) {
        d += c[r] * h[r];
    }
    return d;
}
}

void Copter::m22_magcal_update()
{
    TriTiltState &t = _tritilt;
    Compass &comp = AP::compass();
    const uint8_t nmag = MIN(comp.get_count(), MAGC_NMAG);

    // ---------------- 学习 ----------------
    if (t.magc_step == 0 && t.magc_run.get() == 1) {
        if (motors->armed() || !is_zero(t.pitch_off_deg)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "MagCal: disarm and set tilt to 0 first");
            t.magc_run.set_and_notify(0);
        } else if (nmag == 0) {
            gcs().send_text(MAV_SEVERITY_WARNING, "MagCal: no compass");
            t.magc_run.set_and_notify(0);
        } else if (!AP::ins().gyro_calibrated_ok_all() || AP::ins().calibrating()) {
            // 开机陀螺校准还没完成，舵机转动会让它失败（之后无法解锁），等校准完再开始
            static uint32_t warn_ms;
            const uint32_t now_ms = AP_HAL::millis();
            if (now_ms - warn_ms > 5000) {
                warn_ms = now_ms;
                gcs().send_text(MAV_SEVERITY_INFO, "MagCal: waiting for gyro calibration");
            }
        } else {
            gcs().send_text(MAV_SEVERITY_INFO, "MagCal: start, keep vehicle still, props off");
            t.magc_step = 1;
            t.magc_step_ms = AP_HAL::millis();
            t.magc_moved = false;
            t.magc_acc_sum.zero();
            t.magc_acc_n = 0;
            t.magc_acc0.zero();
            t.magc_gyro_max = 0.0f;
            t.magc_tilt_max = 0.0f;
            for (uint8_t i = 0; i < MAGC_NMAG; i++) {
                t.magc_sum[i].zero();
                t.magc_n[i] = 0;
                t.magc_last_us[i] = 0;
            }
        }
    }

    if (t.magc_step > 0) {
        const uint32_t now_ms = AP_HAL::millis();
        const uint8_t k = t.magc_step - 1;
        bool fail = false;
        const char *why = "";
        if (motors->armed() || t.magc_run.get() != 1) {
            fail = true;
            why = "aborted";
        }
        // 飞机被动过：采样窗口里（舵机已停稳）角速度超过 5 °/s，或这个角度的平均重力方向（加速度计）
        // 和第一个角度相差 2° 以上。不用 EKF 姿态：舵机转动带来的磁场变化会让 EKF 姿态估计偏 1° 以上
        const bool sampling = (now_ms - t.magc_step_ms > MAGC_SETTLE_MS);
        if (sampling) {
            t.magc_gyro_max = MAX(t.magc_gyro_max, degrees(AP::ins().get_gyro().length()));
            t.magc_acc_sum += AP::ins().get_accel();
            t.magc_acc_n++;
        }
        motors->set_tilt_servo_cal(true, radians(float(magc_angles_deg[k])));
        for (uint8_t i = 0; i < nmag; i++) {
            comp.set_tilt_offset(i, Vector3f());
        }
        if (!fail && sampling) {
            for (uint8_t i = 0; i < nmag; i++) {
                const uint32_t us = comp.last_update_usec(i);
                if (comp.healthy(i) && us != t.magc_last_us[i]) {
                    t.magc_last_us[i] = us;
                    t.magc_sum[i] += comp.get_field(i);
                    t.magc_n[i]++;
                }
            }
        }
        if (!fail && now_ms - t.magc_step_ms > MAGC_STEP_MS) {
            if (t.magc_acc_n > 0) {
                const Vector3f acc = t.magc_acc_sum / t.magc_acc_n;
                if (k == 0) {
                    t.magc_acc0 = acc;
                } else if (acc.length() > 1.0f && t.magc_acc0.length() > 1.0f) {
                    t.magc_tilt_max = MAX(t.magc_tilt_max, degrees(acc.angle(t.magc_acc0)));
                }
            }
            t.magc_acc_sum.zero();
            t.magc_acc_n = 0;
            t.magc_moved = (t.magc_gyro_max > 5.0f) || (t.magc_tilt_max > 2.0f);
            for (uint8_t i = 0; i < nmag; i++) {
                t.magc_field[k][i] = (t.magc_n[i] > 0) ? t.magc_sum[i] / t.magc_n[i] : Vector3f();
                t.magc_sum[i].zero();
                t.magc_n[i] = 0;
            }
#if HAL_LOGGING_ENABLED
            AP::logger().WriteStreaming("M22C", "TimeUS,St,Ang,X,Y,Z", "QBbfff", AP_HAL::micros64(), k,
                                        magc_angles_deg[k], t.magc_field[k][0].x, t.magc_field[k][0].y,
                                        t.magc_field[k][0].z);
#endif
            t.magc_step++;
            t.magc_step_ms = now_ms;
        }

        if (!fail && t.magc_step > MAGC_NSTEP) {
            // 拟合：每个磁力计解 4 元最小二乘（4 个基函数共用一个法方程矩阵，3 个轴各一个右端）
            Vector3f coef[MAGC_NMAG][MAGC_NBASIS];
            float resid_max = 0.0f;
            float zero_diff = 0.0f;
            float amp_max = 0.0f;
            float M[MAGC_NBASIS * MAGC_NBASIS] {};
            float Minv[MAGC_NBASIS * MAGC_NBASIS];
            for (uint8_t j = 0; j < MAGC_NSTEP; j++) {
                float h[MAGC_NBASIS];
                magc_basis(radians(float(magc_angles_deg[j])), h);
                for (uint8_t r = 0; r < MAGC_NBASIS; r++) {
                    for (uint8_t c = 0; c < MAGC_NBASIS; c++) {
                        M[r * MAGC_NBASIS + c] += h[r] * h[c];
                    }
                }
            }
            if (!mat_inverse(M, Minv, MAGC_NBASIS)) {
                fail = true;
                why = "fit singular";
            }
            for (uint8_t i = 0; i < nmag && !fail; i++) {
                Vector3f f0;
                uint8_t n0 = 0;
                for (uint8_t j = 0; j < MAGC_NSTEP; j++) {
                    if (magc_angles_deg[j] == 0) {
                        f0 += t.magc_field[j][i];
                        n0++;
                    }
                }
                f0 /= n0;
                for (uint8_t j = 0; j < MAGC_NSTEP; j++) {
                    if (magc_angles_deg[j] == 0) {
                        zero_diff = MAX(zero_diff, (t.magc_field[j][i] - f0).length());
                    }
                }
                Vector3f rhs[MAGC_NBASIS];
                for (uint8_t j = 0; j < MAGC_NSTEP; j++) {
                    float h[MAGC_NBASIS];
                    magc_basis(radians(float(magc_angles_deg[j])), h);
                    const Vector3f d = t.magc_field[j][i] - f0;
                    for (uint8_t r = 0; r < MAGC_NBASIS; r++) {
                        rhs[r] += d * h[r];
                    }
                }
                for (uint8_t r = 0; r < MAGC_NBASIS; r++) {
                    coef[i][r].zero();
                    for (uint8_t c = 0; c < MAGC_NBASIS; c++) {
                        coef[i][r] += rhs[c] * Minv[r * MAGC_NBASIS + c];
                    }
                }
                float amp_i = 0.0f;
                for (uint8_t j = 0; j < MAGC_NSTEP; j++) {
                    const Vector3f d = t.magc_field[j][i] - f0;
                    resid_max = MAX(resid_max, (d - magc_model(coef[i], radians(float(magc_angles_deg[j])))).length());
                    amp_i = MAX(amp_i, d.length());
                }
                amp_max = MAX(amp_max, amp_i);
                gcs().send_text(MAV_SEVERITY_INFO, "MagCal: compass%u max %.0f mG", unsigned(i), amp_i);
            }
            if (!fail && t.magc_moved) {
                fail = true;
                why = "vehicle moved";
            } else if (!fail && zero_diff > MAGC_ZERO_TOL) {
                fail = true;
                why = "0 deg readings differ";
            } else if (!fail && resid_max > MAGC_RESID_TOL) {
                fail = true;
                why = "fit residual too large";
            }
            gcs().send_text(MAV_SEVERITY_INFO, "MagCal: max %.0f mG, resid %.1f mG, 0deg diff %.1f mG",
                            amp_max, resid_max, zero_diff);
            gcs().send_text(MAV_SEVERITY_INFO, "MagCal: gyro max %.1f deg/s, tilt change %.1f deg",
                            t.magc_gyro_max, t.magc_tilt_max);
            if (!fail) {
                for (uint8_t i = 0; i < nmag; i++) {
                    t.magc_a[i].set_and_save(coef[i][0]);
                    t.magc_b[i].set_and_save(coef[i][1]);
                    t.magc_c[i].set_and_save(coef[i][2]);
                    t.magc_d[i].set_and_save(coef[i][3]);
                }
                t.magc_en.set_and_save(1);
                t.magc_run.set_and_save(0);
                t.magc_step = 0;
                motors->set_tilt_servo_cal(false, 0.0f);
                gcs().send_text(MAV_SEVERITY_NOTICE, "MagCal: done, saved, TTLT_MAGC_EN=1");
            }
        }
        if (fail) {
            gcs().send_text(MAV_SEVERITY_WARNING, "MagCal: failed, %s, not saved", why);
            t.magc_run.set_and_save(0);
            t.magc_step = 0;
            motors->set_tilt_servo_cal(false, 0.0f);
        }
        return;
    }

    // ---------------- 补偿 ----------------
    const float a = motors->get_tilt_arm_pitch_rad();
    const bool en = (t.magc_en.get() == 1);
    for (uint8_t i = 0; i < nmag; i++) {
        const Vector3f c[MAGC_NBASIS] {t.magc_a[i].get(), t.magc_b[i].get(), t.magc_c[i].get(), t.magc_d[i].get()};
        const Vector3f d = en ? magc_model(c, a) : Vector3f();
        comp.set_tilt_offset(i, -d);
    }
}

#endif  // AP_SCRIPTING_ENABLED && AP_MOTORS_TRI_M22_ENABLED
