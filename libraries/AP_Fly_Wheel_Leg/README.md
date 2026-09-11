# AP_Fly_Wheel_Leg 说明

这份说明是写给后面继续改这部分代码的自己看的，目的是快速回忆 `AP_Fly_Wheel_Leg` 这一库当前到底在做什么，以及仿真模型文件放在哪里。

## 这部分代码在干什么

`AP_Fly_Wheel_Leg` 是 ArduPilot 里的一个飞轮腿机器人控制库，当前主要承担两件事：

1. 读遥控器输入，把用户输入转换成机体高度命令、横滚高度偏置命令、目标轮速。
2. 根据姿态和轮速反馈做双环 PID 平衡控制，并把结果输出到腿部舵机和左右轮。

当前控制主线是：

`AP_Fly_Wheel_Leg::update()`
-> `read_radio_input()`
-> `_balance_controller->set_targets(...)`
-> `_balance_controller->update()`

## 姿态参数分组

普通飞行使用 ArduPilot 原生的 `ATC_*` 和 `INS_*` 参数。请在地面站参数界面中将这些参数设置为普通飞行所需的值，推荐使用对应 ArduCopter 版本的默认值。

旋翼辅助平衡和跳跃使用独立的 `FWL_ATC_*` 参数组。这些参数的默认值是当前轮腿调参值，包括角度环、角加速度限制、输入时间常数、三轴角速度 PID 以及当前的惯导滤波频率。Ground 档进入时加载 `FWL_ATC_*`，退出 Ground 档或进入 Flight 档时从 EEPROM 重新加载标准 `ATC_*`，并恢复标准 `INS_*` 滤波频率；参数切换只发生在档位变化时，不会把任何运行值写回 EEPROM。

例如：

- `FWL_ATC_PIT_P`：轮腿/跳跃俯仰角度环 P，默认 `3.2`。
- `FWL_ATC_RP_P`：轮腿/跳跃滚转角速度环 P，默认 `0.15`。
- `FWL_ATC_PP_P`：轮腿/跳跃俯仰角速度环 P，默认 `0.16`。
- `FWL_ATC_YP_P`：轮腿/跳跃偏航角速度环 P，默认 `0.32`。

## 统一跳跃逻辑

三种实验（跳过坑、越过凸台、跳上高台）共用一个跳跃触发通道和一套轨迹函数：

```text
FWL_JMP_EN = 1
FWL_JMP_CH = 有效遥控器通道号
FWL_JMP_MODE = 1
```

`FWL_JMP_DIST` 和 `FWL_JMP_HGT` 分别设置起跳点到计划落点的水平距离和相对起跳点的最高高度。高台不再使用独立触发通道；统一触地检测会在下降阶段监测下视测距的稳定高度变化。`FWL_JMP_SURF_DH` 是判定新落地表面的最小测距变化，普通地面、坑和凸台则继续使用起跳时的地面高度参考。

`FWL_JMP_MODE` 选择统一轨迹的表面事件策略：

- `0`：最简跳跃。无轨迹跟踪、不依赖 EKF 位置：蹬腿窗口内旋翼直接输出 `FWL_JMP_EXT_THR` 固定油门（`FWL_JMP_THR_MS` 限定窗口时长，0=整个 Extend 阶段），蹬腿结束立即退出跳跃控制，空中与落地全部交回常规平衡控制；`FWL_JMP_HGT`/`FWL_JMP_DIST` 不参与。预压期间不锁杆量；蹬腿瞬间按俯仰杆量比例锁存起跳前倾角（满杆对应 `FWL_JMP_PIT_DEG`，默认 8°，0=固定垂直起跳），蹬腿窗口内轮部平衡环和旋翼共同保持该倾角，腿弹射力与旋翼推力沿倾斜机体轴产生水平分量——推杆越多向前跳越远，杆回中即垂直跳。支持连续跳跃：落地后拨下开关腿不恢复高度而是压到预压 PWM 保持压缩待命，再次拨上跳过预压直接蹬腿；拨动腿高通道（偏离待命值 >100us）退出压缩待命、恢复正常高度。航向控制：蹬腿瞬间锁存航向，蹬腿+空中（至拨下开关）由旋翼闭环保持；轮部转向始终不被屏蔽——空中轮子失能打杆无效果，落地后自然恢复转向权，打杆时旋翼航向锁目标跟随当前航向不与轮部对抗，松杆后旋翼保持新航向。
- `1`：越障。检测到测距变小后继续前进，测距恢复后才允许下降。
- `2`：跳高台。检测到测距变小并稳定后立即允许下降。
- `3`：跳坑。检测到测距变大后继续前进，测距恢复变小后才允许下降。

如果下视测距无效或事件在轨迹时间内未出现，轨迹到达末端时会强制进入油门回落，避免一直等待传感器而悬停。

下降阶段的触地确认使用三条并列的运动证据，任一成立（且测距高度合理）即立即交还地面平衡控制：

- 冲击加速度超过 `FWL_FLT_TD_AZ`（硬着陆）；
- 持续命令下降但机体静止超过 0.2s（腿已被地面支撑）；
- 任一轮反馈扭矩持续约 60ms 超过 `FWL_JMP_TD_TQ`（默认 0.8 N·m，0=禁用）。空中地速预旋扭矩通常不超过 0.3 N·m，轮子承重接触后负载扭矩立即跳到 1 N·m 以上，这是软着陆最快的触地信号（383 号日志：软着陆无冲击、随后倾倒不静止，两条旧判据拖到机头砸地才触发，交接窗口内机体无控倒地）。该判据依赖达妙电机扭矩反馈（`FWL_DM_T_MX` 需与上位机 TMAX 一致）。

## 双参数组连续跳跃

连续两跳（例如地面→矮箱→高箱，两跳都是 `MODE=2` 跳高台）需要不同的高度/距离，现场无地面站时用一个开关通道切换参数组：

```text
FWL_JMP_SEL_CH = 空余开关通道号（-1=固定用第一组）
FWL_JMP_HGT  / FWL_JMP_DIST   # 第一组：开关低/中位使用
FWL_JMP_HGT2 / FWL_JMP_DST2   # 第二组：开关高位(>1700us)使用
```

参数组在预压瞬间锁存，空中拨开关不影响本跳；预压时 GCS 播报本跳实际使用的参数组和数值，如 `[FWL] jump preload P2 H=0.80 D=1.00`。模式和其余跳跃参数两组共用。

## 论文 QP 的板载验证

论文中的 Ground/Jump 接触阶段 QP 已实现为独立的三变量求解器：

`u = [F_t, T_r, M_r]^T`

其中 `F_t` 是轮端牵引力，`T_r` 是旋翼总推力，`M_r` 是旋翼俯仰力矩。求解器包含法向力、摩擦、最小法向力、推力、俯仰力矩和轮端牵引力约束。它没有接入轮子、旋翼或腿部命令链路，因此启用基准不会改变现有飞行、平衡或跳跃行为。

固件启动时串口会输出：

```text
[FWL][QP] self-test passed
```

该自检覆盖正常可行工况、牵引力受限工况和不可行工况。若显示 `failed`，基准不会启动。

在 Pixhawk6C 上刷入 `build/Pixhawk6C/bin/arducopter.apj` 后，保持飞控未解锁，设置：

```text
FWL_QP_BEN = 1
FWL_QP_RUN = 1
LOG_DISARMED = 1
```

`FWL_QP_BEN` 默认是 `0`。`LOG_DISARMED=1` 使未解锁的飞控也保存 `FWLQ`；完成测量后可恢复原值。`FWL_QP_RUN` 表示每个 400 Hz `userhook_FastLoop()` 中重复求解的次数；应先保持为 `1`，测量一份真实控制周期中的单次求解耗时。增加这个数值只用于测量批量吞吐量，会主动消耗更多 fast loop 时间。

开启数据记录后，DataFlash 每秒写入一条 `FWLQ`：

| 字段 | 含义 |
| --- | --- |
| `Runs` | 本秒内实际完成的 QP 求解次数；`FWL_QP_RUN=1` 时应接近 400 |
| `Feas` | 返回可行解的次数；应等于 `Runs` |
| `AvgUs` | 单次求解平均耗时，单位 us |
| `MaxUs` | 单次求解最大耗时，单位 us |
| `P99Us` | 单次耗时 P99 的保守上界；通常为 5 us 分箱上界，落入最后桶时取该窗口 `MaxUs`，单位 us |
| `Late` | 单次求解耗时不小于 2500 us 的次数 |
| `AMask` | 最后一次求解的活动约束位掩码 |
| `Ft`、`Tr`、`Mr` | 最后一次 QP 输出的牵引力、总推力和俯仰力矩 |
| `Vio` | 最后一次解的最大约束违反量；可行解应为 0 或很小的数值 |

400 Hz 的周期预算是 2500 us。判断 QP 可稳定置于该周期内，至少要求 `Runs` 接近 400、`Feas=Runs`、`Late=0` 且 `MaxUs<2500`。为了给姿态、EKF、CAN 和日志任务留下余量，建议进一步要求 `P99Us<1000`；仅以 `AvgUs` 小于 2500 不能说明能够稳定运行。

该基准验证的是固定维度 QP 的数值正确性、板载可行率和目标飞控上的执行时间。它不验证实际机器人的质量、摩擦系数、轮端力矩、接触臂长或执行器映射是否准确；这些物理参数在后续将 QP 输出正式接入 Ground/Jump 接触控制前，必须按实物或 Gazebo 模型标定。

## 各文件职责

### `AP_Fly_Wheel_Leg.h/.cpp`

这是前端管理层，主要负责：

- 初始化 AHRS、电机接口和后端控制器。
- 在 `update()` 里按周期驱动整套控制流程。
- 在 `read_radio_input()` 里把遥控器通道映射成控制目标。
- 发送简单的 MAVLink 调试数据。

当前遥控输入逻辑大致是：

- `CH_THR` 对应油门通道，用来生成目标轮速。
- `CH_YAW` 对应偏航通道，用来生成差速转向指令。
- 机体高度和左右高度偏置当前主要由 `CH_HGH`、`CH_LIFT` 参数给定。

这里有几个关键内部量：

- `_body_height_cmd_mm`：目标基准机体高度，单位 mm。
- `_lift_cmd_mm`：左右高度差的偏置量，单位 mm。
- `_target_wheel_speed`：目标轮速，单位 rad/s。
- `_turn_command`：开环转向指令幅值，来自偏航通道。

### `AP_Fly_Wheel_Leg_Backend.h/.cpp`

这是当前真正的控制核心，负责：

- 从 AHRS 读取 `pitch`、`pitch_rate`、`yaw_rate`。
- 从轮编码器读取左右轮速度。
- 做双环 PID 平衡控制：
  - 外环：轮速误差 -> 目标俯仰角 `pitch_target`
  - 内环：俯仰角误差 -> 左右轮速度命令
- 做简单开环差速转向 `compute_turn_speed()`。
- 根据五连杆几何，把目标机体高度反解成左右腿主动关节角。
- 把腿角和轮控制量输出到 `SRV_Channels` 或达妙 CAN 速度链路。

这个文件里最重要的函数是：

- `dualPIDBalance()`：双环 PID 的主体。
- `update_leg_pose()`：按目标机体高度和横滚偏置算左右腿关节角，再转 PWM。
- `solve_leg_angle_from_height()`：按目标机体高度做五连杆逆解。
- `leg_endpoint_from_angle()`：五连杆前向几何。
- `update()`：整套控制循环总入口。

另外要注意，`AP_Fly_Wheel_Leg_Backend.cpp` 里有一组常量明确写了“与 Gazebo fly_wheel_leg/model.rsdf 保持一致”，说明这边的几何和仿真模型是强绑定的。改模型时，这里的常量和参数通常也要一起检查。

### `AP_Fly_Wheel_Leg_Param.h/.cpp`

这里定义了三组参数：

- `CTL_`：平衡控制参数，主要是姿态环和速度环 PID。
- `CH_`：通道映射、高度范围、轮速范围、转向增益、PWM 范围。
- `SYS_`：机构参数和方向参数，例如主动杆长度、从动杆长度、舵机方向、轮子方向、足端前后偏移等。

如果仿真里腿的长度、舵机方向、轮子正反转不对，优先看 `SYS_` 参数。

## 当前输出通道含义

`AP_Fly_Wheel_Leg_Backend.cpp` 里写得比较清楚，当前和模型插件的通道路由大致对应为：

- `SERVO1-4`：螺旋桨电机
- `SERVO5-8`：腿部四个关节
- `SERVO9-10`：左右驱动轮

腿部和轮子最终通过这些 `SRV_Channel` 功能号输出：

- `k_flywheel_leg_rb`
- `k_flywheel_leg_lb`
- `k_flywheel_leg_lf`
- `k_flywheel_leg_rf`
- `k_flywheel_leg_tire_l`
- `k_flywheel_leg_tire_r`

## 模型文件在哪里

飞轮腿仿真模型不在 ArduPilot 仓库里，而是在下面这个仿真工程里：

`/home/ckkkkk/uavros_ws/src/uav_simulator`

最核心的几个文件位置如下。

### 主模型文件

- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg/model.sdf`
- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg/model.rsdf`

这里是整机装配模型，主机体、腿、轮子、桨叶模型都会从这里被 include 进来。

### 子模型目录

这些目录里放的是组成飞轮腿整机的子模型：

- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg_body`
- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg_active_rod`：主动杆子模型
- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg_passive_rod`：从动杆子模型
- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg_tire`
- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/models/fly_wheel_leg/models/fly_wheel_leg_prop`

### 世界文件

- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo/worlds/fly_wheel_leg.world`

如果要直接启动这个仿真场景，通常先看这个 world 文件。

### Gazebo 插件代码

- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo_plugin/src/ArduRotorFlyWheelLeg.cc`
- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo_plugin/include/ArduRotorFlyWheelLeg.hh`

这个插件负责把 Gazebo 模型和 ArduPilot 的伺服/状态接口连起来。`model.sdf` 里的插件配置、ArduPilot 输出通道和这里的通道处理逻辑是联动的。

## 后面改代码时优先记住的事

1. 如果高度不对，先看 `read_radio_input()` 给出的目标高度，再看 `update_leg_pose()` 的逆解和 `SYS_` 几何参数。
2. 如果轮子方向反了，先查 `TIRE_L_DIR` 和 `TIRE_R_DIR`。
3. 如果舵机方向反了，先查 `SERVO_L_DIR`、`SERVO_R_DIR` 和偏移量。
4. 如果改了 Gazebo 模型几何，记得同时回头检查 `AP_Fly_Wheel_Leg_Backend.cpp` 里的机构常量和 `SYS_` 默认参数。
5. `AP_FlyWheelLeg_Leg` 不是当前主控制链路，不要误以为改它就能改完整腿部控制。
