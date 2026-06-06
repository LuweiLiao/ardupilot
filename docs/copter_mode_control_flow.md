# Copter 飞行模式控制流程说明

本文档描述 **Stabilize**、**AltHold**、**Loiter** 三种模式下，从遥控器/传感器输入到电机 PWM 输出的控制链路。流程图风格与 Loiter 推力向量说明一致。

> **调度时序（约 400Hz 主循环）**  
> 同一周期内：`run_rate_controller_main` → `motors_output_main` → … → `update_flight_mode`。  
> 因此本帧 `update_flight_mode` 算出的 `_ang_vel_body`，在**下一帧**才进入 rate 环并输出到电机（约 2.5ms 延迟）。

---

## 三种模式对比

| 模式 | 水平（Roll/Pitch） | 航向（Yaw） | 竖直（Throttle） | 姿态输入函数 |
|---|---|---|---|---|
| **Stabilize** | 遥控杆 → 目标倾角 | 遥控杆 → 角速度 | 油门杆开环 | `input_euler_angle_roll_pitch_euler_rate_yaw` |
| **AltHold** | 遥控杆 → 目标倾角 | 遥控杆 → 角速度 | 油门杆 → Z 位置环 | `input_euler_angle_roll_pitch_euler_rate_yaw` |
| **Loiter（悬空）** | 杆 → XY 位置环 → 推力向量 | 遥控杆 → 角速度 | 油门杆 → Z 位置环 | `input_thrust_vector_rate_heading` |
| **Loiter（FWL Ground）** | 遥控 roll + 轮腿 pitch 角度 | 轮腿航向环角速度 | 油门杆映射（开环） | `input_euler_angle_roll_pitch_euler_rate_yaw` |

---

## 1. Stabilize 模式

**源文件**：`ArduCopter/mode_stabilize.cpp`

手飞模式：roll/pitch 直接映射倾角，yaw 映射角速度，油门开环。

```mermaid
flowchart TD
    subgraph IN["输入"]
        A1[遥控 Roll/Pitch 杆]
        A2[遥控 Yaw 杆]
        A3[遥控油门杆]
        A4[AHRS 姿态 / 陀螺]
    end

    subgraph MODE["ModeStabilize::run()"]
        B1[get_pilot_desired_lean_angles<br/>→ target_roll, target_pitch]
        B2[get_pilot_desired_yaw_rate<br/>→ target_yaw_rate]
        B3[get_pilot_desired_throttle<br/>→ pilot_throttle]
    end

    subgraph ATT["姿态控制"]
        C1["input_euler_angle_roll_pitch_euler_rate_yaw<br/>(roll°, pitch°, yaw_rate)"]
        C2[input_shaping_angle / input_shaping_ang_vel]
        C3[attitude_controller_run_quat]
        C4["_ang_vel_body（目标角速度）"]
    end

    subgraph THR["油门"]
        D1["set_throttle_out(pilot_throttle)<br/>含 angle_boost"]
        D2[motors.set_throttle]
    end

    subgraph NEXT["下一帧"]
        E1[rate_controller_run]
        E2["set_roll / set_pitch / set_yaw"]
        E3[output_armed_stabilizing 混控]
        E4[output_to_motors → PWM]
    end

    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> C3

    B1 --> C1
    B2 --> C1
    C1 --> C2 --> C3 --> C4
    B3 --> D1 --> D2

    C4 --> E1 --> E2
    D2 --> E3
    E2 --> E3 --> E4
```

**要点**：
- 无位置环（XY/Z 均不闭环）。
- Roll/Pitch 输入为**角度**（cd），经 `input_shaping` 平滑后写入内部目标姿态。
- Yaw 输入为**角速度**（cds），松杆即停转，不锁绝对航向。

---

## 2. AltHold 模式

**源文件**：`ArduCopter/mode_althold.cpp`

在 Stabilize 基础上增加**高度保持**：油门杆改为爬升率指令，由 Z 位置环输出油门。

```mermaid
flowchart TD
    subgraph IN["输入"]
        A1[遥控 Roll/Pitch 杆]
        A2[遥控 Yaw 杆]
        A3[遥控油门杆]
        A4[GPS/惯导 高度/速度]
        A5[AHRS 姿态 / 陀螺]
    end

    subgraph MODE["ModeAltHold::run()"]
        B1[get_pilot_desired_lean_angles<br/>→ target_roll, target_pitch]
        B2[get_pilot_desired_yaw_rate]
        B3[get_pilot_desired_climb_rate<br/>→ target_climb_rate]
        B4[状态机: MotorStopped / Flying / Takeoff ...]
    end

    subgraph ATT["姿态控制（水平）"]
        C1["input_euler_angle_roll_pitch_euler_rate_yaw<br/>(roll°, pitch°, yaw_rate)"]
        C2[input_shaping → attitude_controller_run_quat]
        C3["_ang_vel_body"]
    end

    subgraph Z["竖直位置环"]
        D1["set_pos_target_z_from_climb_rate_cm<br/>(target_climb_rate)"]
        D2[pos_control.update_z_controller]
        D3[Z 加速度 PID]
        D4["set_throttle_out(thr_out)<br/>hover + PID 输出"]
        D5[motors.set_throttle]
    end

    subgraph NEXT["下一帧"]
        E1[rate_controller_run]
        E2[set_roll / set_pitch / set_yaw]
        E3[output_armed_stabilizing 混控]
        E4[output_to_motors → PWM]
    end

    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> D2
    A5 --> C2

    B1 --> C1
    B2 --> C1
    B4 --> D1
    B3 --> D1
    C1 --> C2 --> C3

    D1 --> D2 --> D3 --> D4 --> D5

    C3 --> E1 --> E2
    D5 --> E3
    E2 --> E3 --> E4
```

**与 Stabilize 的差异**：
- 水平通道相同（欧拉角 + yaw 角速度）。
- 油门不再直接映射杆量，而是：油门杆 → 目标爬升率 → `update_z_controller()` → `set_throttle_out()`。

---

## 3. Loiter 模式（悬空定点）

**源文件**：`ArduCopter/mode_loiter.cpp`（`ground_mode_active()` 为假时）

水平方向由 **XY 位置环**驱动，姿态接口为**推力向量**；竖直与 AltHold 相同。

```mermaid
flowchart TD
    subgraph IN["输入"]
        A1[遥控 Roll/Pitch 杆]
        A2[遥控 Yaw 杆]
        A3[遥控油门杆]
        A4[GPS/惯导 位置/速度/高度]
        A5[AHRS 姿态 / 陀螺]
    end

    subgraph MODE["ModeLoiter::run()"]
        B1[get_pilot_desired_lean_angles]
        B2[get_pilot_desired_yaw_rate]
        B3[get_pilot_desired_climb_rate]
        B4["loiter_nav.set_pilot_desired_acceleration<br/>(杆量 → 水平加速度期望)"]
    end

    subgraph XY["水平位置环"]
        C1[loiter_nav.update]
        C2[pos_control.update_xy_controller]
        C3["get_thrust_vector()<br/>NED 期望推力方向"]
    end

    subgraph ATT["姿态控制（水平）"]
        D1["input_thrust_vector_rate_heading<br/>(thrust_vector, yaw_rate)"]
        D2[attitude_from_thrust_vector]
        D3[input_shaping_angle → _ang_vel_target]
        D4[attitude_controller_run_quat]
        D5["_ang_vel_body"]
    end

    subgraph Z["竖直位置环"]
        E1["set_pos_target_z_from_climb_rate_cm"]
        E2[pos_control.update_z_controller]
        E3["set_throttle_out(thr_out)"]
        E4[motors.set_throttle]
    end

    subgraph NEXT["下一帧"]
        F1[rate_controller_run]
        F2[set_roll / set_pitch / set_yaw]
        F3[output_armed_stabilizing 混控]
        F4[output_to_motors → PWM]
    end

    A1 --> B1 --> B4
    A2 --> B2
    A3 --> B3
    A4 --> C2
    A4 --> E2
    A5 --> D4

    B4 --> C1 --> C2 --> C3
    B2 --> D1
    C3 --> D1
    D1 --> D2 --> D3 --> D4 --> D5

    B3 --> E1 --> E2 --> E3 --> E4

    D5 --> F1 --> F2
    E4 --> F3
    F2 --> F3 --> F4
```

**要点**：
- Roll/Pitch 杆不直接给倾角，而是给**水平加速度期望**，位置环算出**推力向量**。
- `input_thrust_vector_rate_heading` 将推力方向与 yaw 角速度解耦：先扶正推力，大倾角时抑制 yaw 修正。
- 竖直通道与 AltHold 相同。

---

## 4. Loiter 模式（FWL Ground 档）

**源文件**：`ArduCopter/mode_loiter.cpp` → `run_fwl_ground_loiter()`

轮腿 Ground 时提前 `return`，不走悬空 Loiter 的 XY/Z 位置环。

```mermaid
flowchart TD
    subgraph IN["输入"]
        A1[遥控 Roll 杆]
        A2[轮腿 pitch_target]
        A3[轮腿航向环 yaw_rate]
        A4[遥控油门杆]
        A5[AHRS 姿态 / 陀螺]
    end

    subgraph FWL["AP_Fly_Wheel_Leg::update() 400Hz"]
        B1[速度环 → pitch_target]
        B2[ground_rotor_pitch_target_cd]
        B3[ground_rotor_yaw_rate_cd]
    end

    subgraph MODE["run_fwl_ground_loiter()"]
        C1["input_euler_angle_roll_pitch_euler_rate_yaw<br/>(target_roll, rotor_pitch_target, yaw_rate_target)"]
        C2[attitude_controller_run_quat]
        C3["_ang_vel_body"]
        C4["set_throttle_out<br/>(map_ground_rotor_throttle)"]
        C5[motors.set_throttle]
    end

    subgraph NEXT["下一帧"]
        D1[rate_controller_run]
        D2[set_roll / set_pitch / set_yaw]
        D3[output_armed_stabilizing 混控]
        D4[output_to_motors → PWM]
    end

    A1 --> C1
    A2 --> B1 --> B2 --> C1
    A3 --> B3 --> C1
    A4 --> C4
    A5 --> C2

    C1 --> C2 --> C3
    C4 --> C5

    C3 --> D1 --> D2
    C5 --> D3
    D2 --> D3 --> D4
```

**与悬空 Loiter 的差异**：
- 关闭 `loiter_nav` XY 环与 Z 高度环（`relax_z_controller`）。
- Pitch 来自轮腿速度环，非推力向量。
- 油门为开环映射（`FWL_CTL_MID_THR` / `MAX_THR`），非 `update_z_controller`。

---

## 5. 共用下游：姿态 → 电机（所有模式相同）

无论哪种模式，`_ang_vel_body` 确定后的路径一致：

```mermaid
flowchart TD
    A["_ang_vel_body<br/>（本帧 update_flight_mode 输出）"]
    B["下一帧 run_rate_controller_main()"]
    C["rate_controller_run()<br/>Roll/Pitch/Yaw PID"]
    D["motors.set_roll / set_pitch / set_yaw<br/>归一化力矩 ±1"]
    E["motors.set_throttle<br/>归一化油门 0~1"]
    F["motors_output() → AP_Motors::output()"]
    G["output_armed_stabilizing()<br/>混控矩阵"]
    H["每电机: roll×factor + pitch×factor<br/>+ yaw×factor + throttle×factor"]
    I["thrust_to_actuator() 推力线性化"]
    J["output_to_pwm() → rc_write()"]
    K[ESC PWM]

    A --> B --> C --> D
    E --> G
    D --> G
    G --> H --> I --> J --> K
    F --> G
```

**关键文件**：

| 阶段 | 文件 |
|---|---|
| 模式逻辑 | `ArduCopter/mode_*.cpp` |
| 姿态输入/P 环 | `libraries/AC_AttitudeControl/AC_AttitudeControl.cpp` |
| 角速度环 | `libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp` |
| 位置环 | `libraries/AC_AttitudeControl/AC_PosControl.cpp` |
| 混控 / PWM | `libraries/AP_Motors/AP_MotorsMatrix.cpp` |
| 调度 | `ArduCopter/Copter.cpp`（FAST_TASK 顺序） |

---

## 6. 姿态输入函数速查

| 函数 | Roll | Pitch | Yaw | 用于 |
|---|---|---|---|---|
| `input_euler_angle_roll_pitch_euler_rate_yaw` | 角度 | 角度 | 角速度 | Stabilize、AltHold、FWL Ground Loiter |
| `input_thrust_vector_rate_heading` | 推力向量 | （含于向量） | 角速度 | Loiter/Guided/Brake 等定点类 |
| `input_euler_angle_roll_pitch_yaw` | 角度 | 角度 | 角度 | Auto 任务、Flip 等需锁航向 |
| `input_rate_bf_roll_pitch_yaw` | 角速度 | 角速度 | 角速度 | Acro（机体轴） |

---

## 7. 日志对照

| 日志字段 | 含义 | 主要模式 |
|---|---|---|
| FWLD `PitT` | 轮腿 pitch 期望（度） | FWL Ground |
| ATT `DesPitch` | 姿态控制器内部目标俯仰 `_euler_angle_target.y` | 全部 |
| ATT `Pitch` | AHRS 实测俯仰 | 全部 |
| 模式入参 `rotor_pitch_target` | 传给 `input_euler` 的 pitch（cd） | FWL Ground |

`DesPitch` 经 `input_shaping` 平滑，瞬态时滞后于 `PitT` / `rotor_pitch_target`，稳态应接近。
