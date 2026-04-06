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
-> `send_custom_mavlink_data()`

## 各文件职责

### `AP_Fly_Wheel_Leg.h/.cpp`

这是前端管理层，主要负责：

- 初始化 AHRS、电机接口和后端控制器。
- 在 `update()` 里按周期驱动整套控制流程。
- 在 `read_radio_input()` 里把遥控器通道映射成控制目标。
- 发送简单的 MAVLink 调试数据。

当前遥控输入逻辑大致是：

- `CH_THR` 对应油门通道，用来动态调节机体高度。
- `CH_PIT` 对应俯仰通道，用来生成目标轮速。
- `CH_YAW` 对应偏航通道，用来生成左右高度差，也就是横滚偏置。

这里有几个关键内部量：

- `_body_height_cmd_mm`：目标基准机体高度，单位 mm。
- `_lift_cmd_mm`：左右高度差的偏置量，单位 mm。
- `_target_wheel_speed`：目标轮速，单位 rad/s。
- `_target_yaw_rate`：目标偏航角速度，目前这里基本被置为 `0.0f`。

### `AP_Fly_Wheel_Leg_Backend.h/.cpp`

这是当前真正的控制核心，负责：

- 从 AHRS 读取 `pitch`、`pitch_rate`、`yaw_rate`。
- 从轮编码器读取左右轮速度。
- 做双环 PID 平衡控制：
  - 外环：轮速误差 -> 目标俯仰角 `pitch_target`
  - 内环：俯仰角误差 -> 左右轮扭矩
- 做简单转向控制 `turnPID()`。
- 根据五连杆几何，把目标机体高度反解成左右腿主动关节角。
- 把腿角和轮扭矩都转成 PWM，通过 `SRV_Channels` 输出。

这个文件里最重要的函数是：

- `dualPIDBalance()`：双环 PID 的主体。
- `update_leg_pose()`：按目标机体高度和横滚偏置算左右腿关节角，再转 PWM。
- `solve_leg_angle_from_length()`：五连杆逆解。
- `leg_endpoint_from_angle()`：五连杆前向几何。
- `update()`：整套控制循环总入口。

另外要注意，`AP_Fly_Wheel_Leg_Backend.cpp` 里有一组常量明确写了“与 Gazebo fly_wheel_leg/model.rsdf 保持一致”，说明这边的几何和仿真模型是强绑定的。改模型时，这里的常量和参数通常也要一起检查。

### `AP_Fly_Wheel_Leg_Param.h/.cpp`

这里定义了三组参数：

- `CTL_`：平衡控制参数，主要是姿态环和速度环 PID。
- `CH_`：通道映射、高度范围、轮速范围、转向增益、PWM 范围、编码器开关。
- `SYS_`：机构参数和方向参数，例如主动杆长度、从动杆长度、舵机方向、轮子方向、足端前后偏移等。

如果仿真里腿的长度、舵机方向、轮子正反转不对，优先看 `SYS_` 参数。

### `AP_Fly_Wheel_Leg_Leg.h/.cpp`

这个类目前更像一个遗留/调试辅助模块，提供单舵机直接角度控制或直接 PWM 控制。

需要特别记住：

- 主控制流程现在并不依赖 `AP_FlyWheelLeg_Leg::update()`。
- 当前真正驱动四个腿舵机输出的是 `AP_Fly_Wheel_Leg_Backend::update_leg_pose()`。
- 也就是说，这个 `Leg` 类现在不是主通路，更像早期调试接口或保留接口。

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
