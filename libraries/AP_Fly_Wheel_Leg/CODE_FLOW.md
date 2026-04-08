# AP_Fly_Wheel_Leg 执行链路与阅读顺序

这份文档的目标不是解释某一个函数，而是告诉后面继续改这部分代码时，应该按什么顺序看，才能最快建立整体执行链路。

当前这套飞轮腿代码不是独立线程，也不是 `arm` 之后才启动。
它的真实运行方式是：

1. 飞控启动
2. ArduCopter 初始化各模块
3. 调到 `flywheel_leg.init(...)`
4. 进入主循环
5. 调度器周期性执行 `userhook_FastLoop()`
6. `userhook_FastLoop()` 里再执行 `flywheel_leg.update()`
7. `flywheel_leg.update()` 内部再去读遥控器、设目标、跑 backend、发舵机/轮子命令

如果只想最快搞清楚“代码到底怎么跑”，建议严格按下面顺序阅读。

## 1. 先看初始化入口

文件：

- `ArduCopter/system.cpp`

关键位置：

- `qrupd.init(*ahrs_view, *motors, rangefinder);`
- `flywheel_leg.init(*ahrs_view, *motors);`

当前代码位置：

- `ArduCopter/system.cpp:184`
- `ArduCopter/system.cpp:185`

这里的作用是：

- 飞控启动时初始化轮腿模块
- 把 `AHRS` 和 `AP_Motors` 句柄传给 `AP_Fly_Wheel_Leg`

这一步只做一次，所以它回答的是：

- 模块什么时候创建
- 模块一开始拿到了哪些硬件接口

看完这里以后，就知道 `flywheel_leg` 不是后来临时创建的，而是飞控启动阶段就已经初始化好的。

## 2. 再看调度器是怎么周期调用它的

文件：

- `ArduCopter/Copter.cpp`

关键位置：

- `SCHED_TASK(userhook_FastLoop, 100, 75, 153),`

当前代码位置：

- `ArduCopter/Copter.cpp:246`

这里的作用是：

- 把 `userhook_FastLoop()` 挂进 ArduCopter 的调度器
- 说明 `flywheel_leg` 不是自己开线程，而是作为调度任务的一部分被周期调用

这一步回答的是：

- 谁在调它
- 它属于哪一级主循环任务

## 3. 再看用户钩子里真正调了什么

文件：

- `ArduCopter/UserCode.cpp`

关键位置：

- `void Copter::userhook_FastLoop()`
- `flywheel_leg.update();`

当前代码位置：

- `ArduCopter/UserCode.cpp:24`
- `ArduCopter/UserCode.cpp:28`

这里是主调度链路里真正把执行权交给轮腿模块的地方。

到这里为止，外层执行顺序已经清楚了：

1. `system.cpp` 里初始化
2. `Copter.cpp` 里注册调度任务
3. `UserCode.cpp` 里每次调度时调用 `flywheel_leg.update()`

如果你想知道“为什么不 arm 代码也还在跑”，答案也在这一级：

- 调度器照样会周期调用 `flywheel_leg.update()`
- `arm` 只影响后面某些输出分支是否允许真正发轮电机命令
- `arm` 不是启动轮腿控制线程的开关

## 4. 再看轮腿前端主入口

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg.cpp`

关键位置：

- `bool AP_Fly_Wheel_Leg::init(...)`
- `void AP_Fly_Wheel_Leg::update()`

当前代码位置：

- `AP_Fly_Wheel_Leg.cpp:93`
- `AP_Fly_Wheel_Leg.cpp:119`

建议先看 `init()`，再看 `update()`。

### 4.1 `AP_Fly_Wheel_Leg::init()` 看什么

`init()` 里主要做三件事：

1. 保存 `AHRS` 和 `motors` 指针
2. 创建后端控制器 `AP_Fly_Wheel_Leg_Backend`
3. 调后端 `init()`，并把参数结构体绑定进去

对应代码：

- `AP_Fly_Wheel_Leg.cpp:95` 到 `AP_Fly_Wheel_Leg.cpp:110`

这一步回答的是：

- 前端和后端是怎么连接起来的
- 后端什么时候被创建
- 参数结构体是在什么阶段绑定进去的

### 4.2 `AP_Fly_Wheel_Leg::update()` 看什么

`update()` 是前端总入口。当前执行顺序是：

1. 如果模块未启用，则调用 `stop()` 并返回
2. 调 `read_radio_input()`
3. 把目标量传给 backend
4. 调 backend 的 `update()`
5. 发自定义 MAVLink 调试数据

对应代码：

- `AP_Fly_Wheel_Leg.cpp:119` 到 `AP_Fly_Wheel_Leg.cpp:140`

你以后看不清主线时，就回到这个函数。
因为这个函数定义了“这一拍控制周期到底做哪些大步骤”。

## 5. 再看前端输入是如何变成控制目标的

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg.cpp`

关键位置：

- `void AP_Fly_Wheel_Leg::read_radio_input()`

当前代码位置：

- `AP_Fly_Wheel_Leg.cpp:146`

这是前端最关键的输入映射函数。

建议按下面顺序看：

### 5.1 先看 failsafe 和无遥控测试逻辑

对应代码：

- `AP_Fly_Wheel_Leg.cpp:148` 到 `AP_Fly_Wheel_Leg.cpp:159`

这里定义了：

- 遥控器失效时目标怎么回中
- `FWL_TEST` 开启且没有油门通道时，是否允许继续测试

### 5.2 再看通道读取和归一化

对应代码：

- `AP_Fly_Wheel_Leg.cpp:161` 到 `AP_Fly_Wheel_Leg.cpp:183`

这里完成：

- 读取油门/俯仰/偏航通道
- 死区处理
- 归一化成 `[-1, 1]`
- 在测试模式下决定 `_wheel_test_throttle_norm`

### 5.3 再看腿部目标是怎么生成的

对应代码：

- `AP_Fly_Wheel_Leg.cpp:185` 到 `AP_Fly_Wheel_Leg.cpp:203`

这里生成：

- `_body_height_cmd_mm`
- `_lift_cmd_mm`

也就是后面五连杆逆解的输入目标。

### 5.4 最后看轮子目标是怎么生成的

对应代码：

- `AP_Fly_Wheel_Leg.cpp:205` 到 `AP_Fly_Wheel_Leg.cpp:216`

这里区分两种模式：

- 常规模式：
  - 油门映射到 `_target_wheel_speed`
  - 偏航映射到 `_turn_command`
- 测试模式：
  - 不走速度环
  - `_target_wheel_speed = 0`
  - `_turn_command = 0`
  - 轮扭矩后面直接由 `_wheel_test_throttle_norm` 驱动

看完 `read_radio_input()`，你就知道前端到底给 backend 准备了什么目标量。

## 6. 然后看参数定义，不要一边看控制一边猜参数

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Param.h`
- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Param.cpp`

建议在看 backend 之前先扫一遍这里。

当前参数大致分三类：

1. `CTL_`
   平衡控制参数，主要是速度环和姿态环 PID
2. `CH_`
   通道映射和控制范围
3. `SYS_`
   机构参数和方向参数
4. `DM_`
   达妙电机 MIT/CAN 参数

如果不先看参数定义，后面看到 `pitch_kp`、`TIRE_L_DIR`、`DM_KP_MX` 这一类量会很容易混。

## 7. 然后进入后端，先看 backend 的初始化和目标接口

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`

建议先看这几个函数：

1. `set_params()`
2. `set_targets()`
3. `init()`
4. `stop()`

对应代码位置：

- `AP_Fly_Wheel_Leg_Backend.cpp:70`
- `AP_Fly_Wheel_Leg_Backend.cpp:78`
- `AP_Fly_Wheel_Leg_Backend.cpp:90`
- `AP_Fly_Wheel_Leg_Backend.cpp:142`

### 7.1 `set_targets()` 看什么

这里定义 backend 本周期收到的两个主目标：

- `wheel_speed_target`
- `turn_command`

也就是说，前端真正传给平衡器的轮部目标量只有这两个。

### 7.2 `init()` 看什么

这里主要看两件事：

1. 是否启用 Damiao CAN 驱动
2. 是否做后端状态初始化

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:92` 到 `AP_Fly_Wheel_Leg_Backend.cpp:110`

如果物理轮电机不动，先看这里是否真的创建了 `_damiao_can`。

## 8. 再看后端核心控制算法

还是这个文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`

建议按下面顺序读：

1. `compute_turn_torque()`
2. `dualPIDBalance()`
3. `get_wheel_velocity()`
4. `get_body_wheel_speed()`

对应代码位置：

- `AP_Fly_Wheel_Leg_Backend.cpp:164`
- `AP_Fly_Wheel_Leg_Backend.cpp:182`
- `AP_Fly_Wheel_Leg_Backend.cpp:240`
- `AP_Fly_Wheel_Leg_Backend.cpp:260`

### 8.1 `compute_turn_torque()` 看什么

当前阶段这部分先按开环差速使用。
`turn_command` 本质上是偏航通道生成的转向指令幅值，经过 `k_turn` 直接映射成左右轮差动扭矩。

也就是说：

- 现在先不使用 `yaw_rate` 做闭环纠偏

### 8.2 `dualPIDBalance()` 看什么

这是轮腿平衡器主算法。
它的逻辑是：

1. 外环：
   `wheel_speed_target - wheel_speed` -> `pitch_target`
2. 内环：
   `pitch_target - pitch` -> `balance_torque`
3. 转向通道：
   `turn_command` 开环映射 -> `turn_torque`
4. 混合左右轮输出：
   - 左轮：`balance_torque - turn_torque`
   - 右轮：`balance_torque + turn_torque`

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:209` 到 `AP_Fly_Wheel_Leg_Backend.cpp:237`

如果你调自平衡，这个函数必须熟。

### 8.3 `get_wheel_velocity()` 看什么

当前轮速来源已经统一成两条：

1. 实物优先读达妙反馈
2. 仿真读 `SITL wheelEncoderRate`

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:240` 到 `AP_Fly_Wheel_Leg_Backend.cpp:257`

也就是说，当前已经不再走外接编码器路径。

### 8.4 `get_body_wheel_speed()` 看什么

这里负责把左右轮原始反馈统一成“机体前进方向轮速”。

关键点：

- 左右轮原始轮速先乘 `TIRE_L_DIR` / `TIRE_R_DIR`
- 统一符号后再求平均
- 只有 healthy 的轮子才参与平均

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:265` 到 `AP_Fly_Wheel_Leg_Backend.cpp:285`

如果你发现“轮子明明在转但速度环方向不对”，第一反应就是看这里和 `SYS_.T_L_DIR / T_R_DIR`。

## 9. 再看腿部逆解和舵机输出

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`

建议按下面顺序读：

1. `leg_endpoint_from_angle()`
2. `solve_leg_angle_from_height()`
3. `update_leg_pose()`

其中当前最关键的是：

- `solve_leg_angle_from_height()`
- `update_leg_pose()`

对应代码位置：

- `AP_Fly_Wheel_Leg_Backend.cpp:416`
- `AP_Fly_Wheel_Leg_Backend.cpp:485`

### 9.1 `solve_leg_angle_from_height()` 看什么

这是当前实际在用的五连杆逆解。

输入：

- 目标机体高度
- 足端前后偏移
- 主动杆长度
- 从动杆长度

输出：

- 同侧主动关节角

注意：

- 当前实际在用的是“按高度逆解”
- 不是“按腿长逆解”

### 9.2 `update_leg_pose()` 看什么

这是腿部执行层主函数。

它做的事情是：

1. 读结构参数
2. 计算左右目标高度
3. 对左右侧分别做五连杆逆解
4. 把逆解角度映射成 4 个舵机 PWM
5. 通过 `SRV_Channels` 输出到 `SERVO5-8`

关键映射是：

- `rb` = 右后主动关节
- `rf` = 右前主动关节
- `lb` = 左后主动关节
- `lf` = 左前主动关节

同侧前后关节是镜像安装，所以当前代码里同侧用同一个角度幅值，但一个取正、一个取负。

## 10. 最后看 backend 的总更新函数

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`

关键位置：

- `void AP_Fly_Wheel_Leg_Backend::update()`

当前代码位置：

- `AP_Fly_Wheel_Leg_Backend.cpp:562`

这是后端总入口，也是最值得反复看的函数。

建议按下面顺序读：

### 10.1 先看腿部

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:568` 到 `AP_Fly_Wheel_Leg_Backend.cpp:574`

这一拍先算腿姿态，再算轮控制。

### 10.2 再看控制周期 `dt`

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:576` 到 `AP_Fly_Wheel_Leg_Backend.cpp:581`

### 10.3 再看姿态和轮速反馈采样

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:587` 到 `AP_Fly_Wheel_Leg_Backend.cpp:592`

这里读到的是：

- `pitch`
- `pitch_rate`
- `yaw_rate`
- `wheel_speed`

### 10.4 再看模式分支

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:594` 到 `AP_Fly_Wheel_Leg_Backend.cpp:612`

这里分成两种：

- `FWL_TEST > 0`
  直接走开环扭矩测试
- 正常模式
  走 `dualPIDBalance()`

### 10.5 再看左右轮方向统一

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:614` 到 `AP_Fly_Wheel_Leg_Backend.cpp:618`

这里很关键，因为它决定：

- “正扭矩”到底是不是机体前进
- 如果方向参数设反，速度环就会变成正反馈

### 10.6 再看轮部输出门控

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:622` 到 `AP_Fly_Wheel_Leg_Backend.cpp:626`

这部分非常重要：

- 代码周期仍然一直在跑
- 当前版本里，轮部输出门控已经和无人机 `arm` 逻辑解耦
- 只要飞轮腿模块处于工作状态，轮部就允许输出
- 后续如果加入飞行/地面主模式状态机，再把轮部输出门控挂到“地面模式允许输出”这类条件上

所以：

- `arm` 不决定轮腿代码是否执行
- 当前版本里，`arm` 也不再决定轮部输出是否放行
- 轮部输出已经独立于无人机解锁逻辑

### 10.7 最后看输出分支

对应代码：

- `AP_Fly_Wheel_Leg_Backend.cpp:629` 到 `AP_Fly_Wheel_Leg_Backend.cpp:650`

这里是实物与仿真的分叉点：

1. 如果 `_damiao_can != nullptr`
   走实物达妙 CAN 输出
2. 否则
   走 `SRV_Channel` PWM 输出

## 11. 如果是实物，继续往下看达妙驱动

文件：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_DamiaoCAN.cpp`

建议按下面顺序读：

1. `begin()`
2. `send_mit_command()`
3. `ensure_enabled()`
4. `send_torque()` / `send_torque_openloop()`
5. `handle_frame()`
6. `healthy()` / `get_velocity()`

关键位置：

- `AP_Fly_Wheel_Leg_DamiaoCAN.cpp:16`
- `AP_Fly_Wheel_Leg_DamiaoCAN.cpp:61`
- `AP_Fly_Wheel_Leg_DamiaoCAN.cpp:115`
- `AP_Fly_Wheel_Leg_DamiaoCAN.cpp:129`
- `AP_Fly_Wheel_Leg_DamiaoCAN.cpp:139`
- `AP_Fly_Wheel_Leg_DamiaoCAN.cpp:202`

阅读重点是：

### 11.1 命令是怎么发出去的

`send_mit_command()` 负责 MIT 协议打包。
`send_torque()` 和 `send_torque_openloop()` 负责把左右轮扭矩命令发出去。

### 11.2 电机是怎么使能的

`ensure_enabled()` 会在第一次发送前自动发使能命令。

### 11.3 反馈是怎么回来的

`handle_frame()` 收到 CAN 报文后会解析出：

- 位置
- 速度
- 力矩

然后写入内部状态。

`healthy()` 和 `get_velocity()` 再被 backend 调用，变成控制器的轮速反馈输入。

这就是实物链路里“电机自带编码器反馈怎么进控制器”的完整入口。

## 12. 如果是仿真，继续往下看 Gazebo 插件

仿真模型和插件不在 ArduPilot 仓库里，而在：

- `/home/ckkkkk/uavros_ws/src/uav_simulator`

关键插件文件：

- `/home/ckkkkk/uavros_ws/src/uav_simulator/uav_gazebo_plugin/src/ArduRotorFlyWheelLeg.cc`

建议重点看两段：

### 12.1 ArduPilot 输出是怎么被 Gazebo 消费的

对应代码：

- `ArduRotorFlyWheelLeg.cc:797` 到 `ArduRotorFlyWheelLeg.cc:835`

这里把 ArduPilot 发来的通道值按下面几组映射：

- `active_rod_start` -> 腿关节
- `tire_start` -> 左右轮
- `motor_start` -> 螺旋桨

### 12.2 Gazebo 状态是怎么反馈回 ArduPilot 的

对应代码：

- `ArduRotorFlyWheelLeg.cc:840`
- 其中轮子状态计算在 `ArduRotorFlyWheelLeg.cc:888` 之后

这里会把轮角度、轮角速度等状态打包回传给飞控。
然后 ArduPilot 在 SITL 下通过 `sitl->state.wheelEncoderRate[]` 读取。

## 13. 推荐的实际阅读顺序

如果今天重新接手这部分代码，推荐用下面这个顺序看：

1. `ArduCopter/system.cpp`
   看模块什么时候初始化
2. `ArduCopter/Copter.cpp`
   看调度器什么时候调用用户钩子
3. `ArduCopter/UserCode.cpp`
   看轮腿模块在哪个循环里被执行
4. `AP_Fly_Wheel_Leg.cpp`
   先看 `init()`，再看 `update()`
5. `AP_Fly_Wheel_Leg.cpp`
   看 `read_radio_input()`
6. `AP_Fly_Wheel_Leg_Param.h/.cpp`
   搞清楚参数含义
7. `AP_Fly_Wheel_Leg_Backend.cpp`
   看 `set_targets()`、`init()`、`stop()`
8. `AP_Fly_Wheel_Leg_Backend.cpp`
   看 `dualPIDBalance()`、`get_body_wheel_speed()`
9. `AP_Fly_Wheel_Leg_Backend.cpp`
   看 `solve_leg_angle_from_height()`、`update_leg_pose()`
10. `AP_Fly_Wheel_Leg_Backend.cpp`
   最后再通读 `update()`
11. `AP_Fly_Wheel_Leg_DamiaoCAN.cpp`
   看实物 CAN 发送与反馈
12. `ArduRotorFlyWheelLeg.cc`
   看仿真通道映射和状态回传

## 14. 调试时按什么顺序排查

如果以后不是看代码，而是排问题，推荐按下面顺序排：

1. `system.cpp`
   确认模块是否初始化
2. `UserCode.cpp`
   确认周期更新是否真的在跑
3. `AP_Fly_Wheel_Leg.cpp::read_radio_input()`
   确认目标量是否正确生成
4. `AP_Fly_Wheel_Leg_Backend.cpp::get_body_wheel_speed()`
   确认轮速反馈是否正常
5. `AP_Fly_Wheel_Leg_Backend.cpp::dualPIDBalance()`
   确认扭矩是否算出来
6. `AP_Fly_Wheel_Leg_Backend.cpp::update_leg_pose()`
   确认腿部逆解和舵机输出是否正常
7. `AP_Fly_Wheel_Leg_DamiaoCAN.cpp`
   确认实物 CAN 发收链路
8. `ArduRotorFlyWheelLeg.cc`
   确认仿真插件是否正确消费输出、正确回传状态

## 15. 一句话总结主线

如果后面只想快速回忆主线，就记这一句：

`system.cpp` 初始化 `flywheel_leg`，`Copter.cpp` 调度 `userhook_FastLoop()`，`UserCode.cpp` 每周期调 `flywheel_leg.update()`，前端把遥控器输入变成腿高/轮速目标，后端完成五连杆逆解、双环平衡控制和轮电机输出，实物通过 `DamiaoCAN` 收发，仿真通过 `ArduRotorFlyWheelLeg` 插件对接 Gazebo。

## 16. 后续补四旋翼飞行部分时，先建立正确分工

后续要加“飞行相关代码”时，最重要的一点不是去 `AP_Fly_Wheel_Leg` 里再写一套四旋翼控制器，而是先明确分工：

1. 四旋翼飞行控制：
   继续由 ArduCopter 原生飞行栈负责
2. 轮腿模块：
   只负责腿/轮机构状态、地面模式、自平衡模式、飞行姿态模式之间的切换
3. 螺旋桨输出：
   继续走 `AP_Motors` 和 Copter 原生姿态控制器

也就是说，后面要补的不是“自己重新实现四旋翼飞控”，而是“给轮腿模块增加飞行模式下的机构管理逻辑，并正确让出螺旋桨控制权给 ArduCopter”。

这是你后续实现时最容易走偏、但也最关键的一条原则。

## 17. 四旋翼原生飞行链路应该怎么看

如果你后面要补飞行相关逻辑，建议先单独把 Copter 原生飞行链路看一遍。

### 17.1 先看调度器里的飞行核心任务

文件：

- `ArduCopter/Copter.cpp`

关键位置：

- `FAST_TASK(run_rate_controller_main),`
- `FAST_TASK(motors_output_main),`
- `FAST_TASK(update_flight_mode),`

当前代码位置：

- `ArduCopter/Copter.cpp:117`
- `ArduCopter/Copter.cpp:125`
- `ArduCopter/Copter.cpp:136`

这三项说明：

- 飞行模式逻辑是 Copter 自己在跑
- 姿态速率控制器是 Copter 自己在跑
- 螺旋桨最终输出也是 Copter 自己在跑

所以后续你做飞行轮腿时，不应该在 `AP_Fly_Wheel_Leg` 里直接重写四旋翼姿态闭环。

### 17.2 再看飞行模式是怎么驱动姿态目标的

文件：

- `ArduCopter/mode.cpp`

关键位置：

- `void Copter::update_flight_mode()`
- `flightmode->run();`

当前代码位置：

- `ArduCopter/mode.cpp:406`
- `ArduCopter/mode.cpp:413`

这部分的含义是：

- 当前飞行模式 `Stabilize / AltHold / Loiter / Guided ...`
- 决定本周期应该给姿态控制器什么目标

也就是说：

- 飞行员或导航层先通过 `flightmode->run()` 生成飞行目标
- 再由姿态控制器把这些目标变成电机输出

### 17.3 再看姿态速率控制器

文件：

- `ArduCopter/Attitude.cpp`

关键位置：

- `void Copter::run_rate_controller_main()`
- `attitude_control->rate_controller_run();`

当前代码位置：

- `ArduCopter/Attitude.cpp:10`
- `ArduCopter/Attitude.cpp:20`

这部分负责：

- 把飞行模式给出的目标姿态/角速度
- 变成四旋翼电机混控前的控制量

所以：

- 这是原生飞控的姿态闭环
- 不应该在轮腿库里重复做一份

### 17.4 最后看螺旋桨输出

文件：

- `ArduCopter/motors.cpp`

关键位置：

- `void Copter::motors_output_main()`
- `motors_output();`

当前代码位置：

- `ArduCopter/motors.cpp:197`
- `ArduCopter/motors.cpp:200`

这里最终把飞行控制器的结果发到螺旋桨电机。

对于你现在这套飞轮腿，`SERVO1-4` 仍然应该继续由这条原生路径负责。

## 18. 参照 AP_QuadRuped，后面应该补的不是飞控本身，而是“主模式分层”

如果参照四足蜘蛛机器人的方法，最值得借鉴的不是它的步态细节，而是它对“行走”和“飞行姿态”的分层方式。

### 18.1 先看 AP_QuadRuped 的主模式分层

文件：

- `libraries/AP_QuadRuped/AP_QuadRuped.cpp`

关键位置：

- `AP_QuadRuped::read_radio_input()`
- `set_master_mode(Flying_Mode);`
- `set_master_mode(Walking_Mode);`
- `AP_QuadRuped::update()`

当前代码位置：

- `AP_QuadRuped.cpp:436`
- `AP_QuadRuped.cpp:529`
- `AP_QuadRuped.cpp:532`
- `AP_QuadRuped.cpp:263`

这套逻辑的核心是：

1. 遥控输入先决定“主模式”
   - 行走模式
   - 飞行模式
2. `update()` 再根据主模式分支
   - 行走时：执行步态、逆解、落地运动
   - 飞行时：不再执行地面行走逻辑，而是切到收腿/爪形/飞行姿态

### 18.2 再看它在飞行模式里做了什么

文件：

- `libraries/AP_QuadRuped/AP_QuadRuped.cpp`

关键位置：

- `case Flying_Mode:`

当前代码位置：

- `AP_QuadRuped.cpp:305`

这里要注意一个很关键的设计思想：

- 四足代码进入飞行模式后，并没有去生成螺旋桨姿态控制输出
- 它只是切换腿部姿态
- 例如 `x_up_sleep_leg()`、`x_sleep_leg()`、`zhongxiang_claw_leg()`、`hengxiang_claw_leg()`

也就是说，四足蜘蛛机器人的“飞行模式”本质上是：

- 四旋翼飞行仍由 Copter 飞行栈负责
- 四足模块只负责腿部在飞行状态下应该摆成什么样

这个思路很适合你现在的飞轮腿。

## 19. 对 AP_Fly_Wheel_Leg 来说，后续补飞行代码的正确方向

后续给飞轮腿补飞行相关代码时，建议你也采用和 `AP_QuadRuped` 一样的“主模式分层”。

建议至少拆成下面几类模式：

1. `Ground_Balance_Mode`
   地面轮腿平衡模式
   当前这套双环 PID + 五连杆逆解主要属于这一类
2. `Ground_Test_Mode`
   地面开环测试模式
   当前 `FWL_TEST` 本质上就是这一类
3. `Flight_Mode`
   飞行模式
   不再做地面自平衡，不再驱动轮部前进，而是把腿切到飞行姿态
4. `Transition_Mode`
   如果后面需要地面起飞或落地过渡，再单独加这一层

注意：

- 前三类已经足够完成大多数开发
- `Transition_Mode` 可以后加，不要一开始就把问题做复杂

## 20. 飞轮腿补飞行代码时，建议的具体逻辑结构

下面这套结构是后面最推荐的补法。

### 20.1 第一层：在前端增加主模式状态机

位置建议：

- `AP_Fly_Wheel_Leg.h`
- `AP_Fly_Wheel_Leg.cpp`

建议新增的内容：

1. `MasterMode` 枚举
   - `GROUND_BALANCE`
   - `GROUND_TEST`
   - `FLIGHT`
   - 后续可加 `TRANSITION`
2. `read_radio_input()` 里先解码主模式
3. 再分别生成各模式需要的目标量

这里参考 `AP_QuadRuped::read_radio_input()` 的做法最合适，因为它已经把“模式输入层”和“执行层”分开了。

### 20.2 第二层：在前端 `update()` 里先分模式，再下发 backend

当前 `AP_Fly_Wheel_Leg::update()` 是统一执行：

1. `read_radio_input()`
2. `set_targets()`
3. `backend->update()`

后面建议改成：

1. `read_radio_input()`
2. 根据主模式决定本周期要不要跑地面平衡控制
3. 决定腿部目标姿态
4. 决定是否允许轮部输出
5. 最后再调 backend

也就是说，`backend->update()` 仍然可以保留，但它内部需要知道当前是地面模式还是飞行模式。

### 20.3 第三层：在 backend 里显式分成“地面逻辑”和“飞行逻辑”

位置建议：

- `AP_Fly_Wheel_Leg_Backend::update()`

建议结构：

1. 不论任何模式，都先更新腿姿态输出
2. 如果是 `GROUND_BALANCE`
   - 跑 `dualPIDBalance()`
   - 轮部闭环控制
3. 如果是 `GROUND_TEST`
   - 跑开环扭矩测试
4. 如果是 `FLIGHT`
   - 轮部扭矩直接清零
   - 只输出飞行姿态下的腿部舵机命令
   - 不再调用地面平衡控制器

这一步的重点是：

- 飞行模式下必须停掉地面平衡器
- 否则它会继续拿 `pitch` 和 `wheel_speed` 去算地面自平衡扭矩，逻辑上是冲突的

## 21. 飞行模式下 AP_Fly_Wheel_Leg 自己应该管什么

飞行模式下，轮腿库建议只管下面这些内容：

1. 腿部收腿/展开姿态
2. 轮部电机是否停转
3. 轮部电机是否允许轻微阻尼或完全失能
4. 起飞/落地前后的腿部目标姿态切换

不建议它自己去管下面这些内容：

1. 四旋翼姿态闭环
2. 四旋翼角速度闭环
3. 四旋翼推力混控
4. 导航模式控制

这些都应该继续交给 Copter 原生模块。

## 22. 飞行模式下的腿部实现，建议先做“固定姿态版本”

参考 `AP_QuadRuped` 的思路，飞行模式第一版不要一开始就做复杂的腿部动态控制。

建议分三步走：

### 22.1 第一步：固定飞行收腿姿态

先给飞行模式定义一套固定腿姿态，例如：

- 目标高度固定
- `lift_cmd` 固定
- 或者直接给四个舵机固定角度

先保证：

- 地面模式和飞行模式切换后，机构姿态是可预期的
- 不和四旋翼飞控抢控制权

### 22.2 第二步：根据离地状态切换飞行姿态

等固定姿态跑通以后，再加入：

- `motors->armed()`
- `rangefinder`
- `land_complete`
- 油门阈值

去决定：

- 已起飞后是否收得更紧
- 着陆前是否展开到缓冲姿态

这个思路和 `AP_QuadRuped` 里根据测距决定 `x_up_sleep_leg()` / `x_sleep_leg()` 很像。

### 22.3 第三步：再考虑飞行中机构主动调形

例如后面如果你想做：

- 飞行中减阻姿态
- 前飞姿态下前后腿角度不同
- 落地预备展开

这些都应该在固定飞行姿态版本稳定之后再做。

## 23. 飞轮腿飞行部分和四旋翼输出的边界应该怎么划

后面代码里建议保持下面这个边界：

### 23.1 `SERVO1-4`

继续由 ArduCopter 原生飞行控制输出。

也就是说：

- `update_flight_mode()`
- `run_rate_controller_main()`
- `motors_output_main()`

这三段链路继续负责四个螺旋桨。

### 23.2 `SERVO5-8`

继续由 `AP_Fly_Wheel_Leg` 负责腿部舵机。

但是不同模式下，输出语义不同：

- 地面模式：按五连杆逆解输出
- 飞行模式：按飞行收腿姿态输出

### 23.3 轮部 CAN / `SERVO9-10`

继续由 `AP_Fly_Wheel_Leg` 负责，但飞行模式下建议直接停掉。

## 24. 后续实际补代码时，推荐的阅读顺序

如果你准备开始补飞行相关代码，推荐按这个顺序看：

1. `ArduCopter/Copter.cpp`
   看飞行核心任务注册
2. `ArduCopter/mode.cpp`
   看 `update_flight_mode()` 和 `flightmode->run()`
3. `ArduCopter/Attitude.cpp`
   看 `run_rate_controller_main()`
4. `ArduCopter/motors.cpp`
   看 `motors_output_main()`
5. `AP_QuadRuped.cpp`
   看 `read_radio_input()` 如何切主模式
6. `AP_QuadRuped.cpp`
   看 `update()` 如何在 Walking/Flying 之间分支
7. `AP_Fly_Wheel_Leg.cpp`
   再设计自己的主模式输入层
8. `AP_Fly_Wheel_Leg_Backend.cpp`
   最后把地面逻辑和飞行逻辑分开

## 25. 给 AP_Fly_Wheel_Leg 补飞行功能时，最推荐的实现顺序

建议严格按下面顺序做，不要反过来。

1. 先定义 `MasterMode`
   先把地面模式和飞行模式分开
2. 先让飞行模式只做“收腿 + 轮停转”
   不要一开始就加复杂动态机构控制
3. 先确认四旋翼原生飞控仍然正常工作
   也就是 `SERVO1-4` 完全不受轮腿库干扰
4. 再加入起飞/落地姿态切换
5. 最后再考虑过渡模式和飞行中机构调形

这个顺序的原因很简单：

- 先保证边界清楚
- 再保证模式互不冲突
- 最后再提高功能复杂度

## 26. 一句话总结飞行部分后续怎么补

参照 `AP_QuadRuped` 的正确做法，后续给 `AP_Fly_Wheel_Leg` 补四旋翼相关代码时，不是去重写飞控，而是：

- 在轮腿库里增加“地面模式 / 飞行模式”的主模式分层
- 地面模式继续走当前轮腿逆解和自平衡逻辑
- 飞行模式只负责收腿、停轮、机构姿态切换
- 四旋翼姿态控制和螺旋桨输出继续完全交给 ArduCopter 原生飞行栈

如果后面只记一句话，就记：

`AP_Fly_Wheel_Leg` 负责“机构形态和地面运动”，`ArduCopter` 原生飞行栈负责“飞行姿态和四旋翼输出”。不要把这两套控制器混在一起。
