# 飞行轮腿机器人四旋翼部分调用链

这份文档只讲“四旋翼飞行部分”的代码调用链，也就是：

- ArduCopter 原生飞行控制是怎么跑起来的
- 它和 `AP_Fly_Wheel_Leg` 在哪里发生交界
- 你后续如果要继续补飞行轮腿的飞行逻辑，应该按什么顺序看代码

注意一件事：

- 当前工程里，四旋翼姿态控制、速率控制、电机混控，仍然是 `ArduCopter` 原生链路负责
- `AP_Fly_Wheel_Leg` 目前只负责轮腿机构部分
- 在你已经加入的“飞行模式”下，`AP_Fly_Wheel_Leg` 会把轮子关掉，并把腿切到固定飞行姿态
- 它并没有在库里重写一套四旋翼控制器

所以，后续看代码时，千万不要从 `AP_Fly_Wheel_Leg` 里找完整的四旋翼闭环，那一套主体在 `ArduCopter`。

---

## 1. 总体分工

当前飞行轮腿机器人的分工可以直接理解为两条链：

### A. 四旋翼飞行链

负责：

- 读取飞行模式
- 读取飞行员四旋翼控制输入
- 生成姿态目标和角速度目标
- 跑姿态/角速度控制器
- 做电机混控
- 输出到四旋翼电机

核心位置：

- `ArduCopter/system.cpp`
- `ArduCopter/Copter.cpp`
- `ArduCopter/mode.cpp`
- `ArduCopter/mode_stabilize.cpp` 或其他具体模式文件
- `ArduCopter/Attitude.cpp`
- `ArduCopter/motors.cpp`

### B. 轮腿机构链

负责：

- 读取轮腿相关遥控通道
- 地面模式下做轮子自平衡与差速
- 飞行模式下关闭轮子
- 飞行模式下给腿部一个固定收腿姿态或降落准备姿态

核心位置：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg.cpp`
- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`

---

## 2. 先看初始化入口

第一步先看：

- `ArduCopter/system.cpp`

关键位置：

- `flywheel_leg.init(*ahrs_view, *motors);`

这句在 `init_ardupilot()` 里，说明飞行轮腿库是在 ArduCopter 启动阶段被初始化的。

这里你要建立一个概念：

- `AP_Fly_Wheel_Leg` 不是单独启动的程序
- 它是挂在 `Copter` 里的一个模块
- 它拿到的是飞控已经创建好的 `AHRS` 和 `AP_Motors`

也就是说，从初始化关系上看：

1. 飞控先初始化自己的飞行相关基础设施
2. 然后把姿态和电机接口交给 `flywheel_leg`
3. 从此以后，`flywheel_leg` 和 `ArduCopter` 共享同一套姿态数据和输出框架

---

## 3. 再看调度器谁先跑

第二步看：

- `ArduCopter/Copter.cpp`

这里最重要的是调度表 `scheduler_tasks[]`。

你当前需要特别关注这几项：

- `FAST_TASK(run_rate_controller_main),`
- `FAST_TASK(motors_output_main),`
- `FAST_TASK(update_flight_mode),`
- `SCHED_TASK(userhook_FastLoop, 500, 75, 153),`

这说明当前系统里有两条并行但相关的执行路径：

### ArduCopter 原生飞行路径

- `update_flight_mode()`
- `run_rate_controller_main()`
- `motors_output_main()`

### 你自定义的轮腿路径

- `userhook_FastLoop()`
- `flywheel_leg.update()`

这两条路径都在同一个飞控主循环框架里被调度。

要点是：

- 四旋翼部分不是在 `flywheel_leg.update()` 里算出来的
- `flywheel_leg.update()` 只是你的轮腿机构控制
- 四旋翼主电机输出走的是 ArduCopter 自己的 `flightmode -> attitude_control -> motors`

---

## 4. 轮腿模块是从哪里被周期调用的

第三步看：

- `ArduCopter/UserCode.cpp`

关键函数：

- `void Copter::userhook_FastLoop()`

当前逻辑非常直接：

```cpp
void Copter::userhook_FastLoop()
{
    flywheel_leg.update();
}
```

这表示：

- 轮腿库不是主飞行控制必经链路的一部分
- 它是通过 `USERHOOK_FASTLOOP` 插进来的自定义扩展逻辑

所以你要分清两件事：

- 四旋翼飞控主链在 ArduCopter 本体里
- 轮腿机构链在 `userhook_FastLoop()` 里

---

## 5. 四旋翼飞行模式控制从哪开始

第四步看：

- `ArduCopter/mode.cpp`

关键函数：

- `void Copter::update_flight_mode()`

它的核心就一句：

```cpp
flightmode->run();
```

这意味着：

- 当前是什么飞行模式，就执行对应模式类的 `run()`
- 例如 `STABILIZE` 会进 `ModeStabilize::run()`
- `ALT_HOLD`、`LOITER`、`GUIDED` 等也是同样的模式分发结构

所以想看“飞行员遥控输入如何变成飞行目标”，要从这里往下追。

---

## 6. 具体飞行模式里做了什么

第五步建议先看最简单的：

- `ArduCopter/mode_stabilize.cpp`

关键函数：

- `void ModeStabilize::run()`

这类具体模式文件里，主要做几件事：

1. 读取飞行员的滚转、俯仰、偏航、油门输入
2. 生成姿态目标和偏航角速度目标
3. 设置电机的 `spool state`
4. 调用姿态控制器输入接口
5. 设置油门输出

在 `STABILIZE` 里，你可以把逻辑粗略理解为：

- 遥控器摇杆
  ->
- 目标横滚角 / 目标俯仰角 / 目标偏航角速度 / 油门
  ->
- 喂给 `attitude_control`

这一步是“飞行控制目标生成”。

---

## 7. 姿态和角速度闭环在哪里跑

第六步看：

- `ArduCopter/Attitude.cpp`

关键函数：

- `void Copter::run_rate_controller_main()`

里面的关键调用：

```cpp
attitude_control->rate_controller_run();
```

这一步负责的是：

- 用当前姿态控制器内部保存的目标
- 配合 IMU 当前姿态/角速度
- 跑四旋翼姿态/角速度闭环
- 生成给电机混控层的控制输出

因此：

- `mode_xxx.cpp` 是“给目标”
- `Attitude.cpp` 是“跑控制器”

这两个层级不要混掉。

---

## 8. 四旋翼最终怎么输出到电机

第七步看：

- `ArduCopter/motors.cpp`
- `ArduCopter/mode.cpp`

关键函数链：

1. `Copter::motors_output_main()`
2. `Copter::motors_output()`
3. `flightmode->output_to_motors()`
4. `Mode::output_to_motors()`
5. `motors->output()`

默认实现里：

```cpp
void Mode::output_to_motors()
{
    motors->output();
}
```

也就是说，正常四旋翼模式下，最后是 `AP_Motors` 把控制量混成具体电机输出。

这条链最终对应的是：

- `SERVO1-4`
- 四个旋翼电机

所以当前飞行轮腿系统里，四旋翼飞行输出仍然完全走原生 `AP_Motors`。

---

## 9. 当前 `AP_Fly_Wheel_Leg` 和飞行链在哪里交界

第八步看：

- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg.cpp`
- `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`

### 前端交界：`read_radio_input()`

你现在已经加了主模式和飞行子模式：

- `MasterMode_Ground`
- `MasterMode_Flight`
- `FlightLegMode_Flying`
- `FlightLegMode_LandingReady`

在 `read_radio_input()` 里：

- 飞行模式下，腿部 PWM 被切到固定姿态
- 飞行模式下，`_target_wheel_speed = 0`
- 飞行模式下，`_turn_command = 0`

也就是说，前端在“目标层”就已经告诉后端：

- 不要再做地面轮子运动
- 腿切到飞行姿态

### 后端交界：`AP_Fly_Wheel_Leg_Backend::update()`

关键逻辑是：

- 先更新腿部姿态输出
- 再看当前是不是飞行模式
- 如果是飞行模式：
  - `reset_controllers()`
  - 左右轮命令清零
  - 轮部输出禁用

你现在代码里控制条件是：

- `flight_mode_active`
- `balance_armed`
- `wheel_output_enabled`

其中飞行模式下：

- `wheel_output_enabled = false`

结果就是：

- 轮子不会再参与平衡和行驶
- 腿保持飞行姿态
- 四旋翼部分继续走 ArduCopter 自己的飞控链

---

## 10. 你应该按什么顺序读代码

如果你的目标是“理解飞行轮腿机器人四旋翼部分如何工作”，最推荐的阅读顺序是下面这个：

1. `ArduCopter/system.cpp`
   先看 `flywheel_leg.init(*ahrs_view, *motors);`

2. `ArduCopter/Copter.cpp`
   看调度表，先理解 `update_flight_mode()`、`run_rate_controller_main()`、`motors_output_main()` 和 `userhook_FastLoop()` 都在跑

3. `ArduCopter/UserCode.cpp`
   看 `flywheel_leg.update()` 是怎么被挂进去的

4. `ArduCopter/mode.cpp`
   看 `update_flight_mode()` 和 `flightmode->run()`

5. `ArduCopter/mode_stabilize.cpp`
   先用 `STABILIZE` 理解“飞行员输入 -> 飞行目标”这一步

6. `ArduCopter/Attitude.cpp`
   看 `run_rate_controller_main()` 怎么跑姿态/角速度控制器

7. `ArduCopter/motors.cpp`
   看 `motors_output_main()` 怎么把控制量输出到四旋翼电机

8. `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg.cpp`
   看飞行模式下轮腿模块怎么切换到“飞行姿态 + 轮子停转”

9. `libraries/AP_Fly_Wheel_Leg/AP_Fly_Wheel_Leg_Backend.cpp`
   看飞行模式下后端如何真正门控轮子输出

---

## 11. 当前完整调用链，按执行关系写成一条线

### 四旋翼主链

1. 飞控启动
2. `Copter::init_ardupilot()`
3. 初始化飞控基础模块
4. 初始化 `flywheel_leg`
5. 主循环调度
6. `update_flight_mode()`
7. `flightmode->run()`
8. 具体模式 `ModeStabilize::run()` 或其他模式 `run()`
9. `attitude_control` 接收姿态目标/油门目标
10. `run_rate_controller_main()`
11. `attitude_control->rate_controller_run()`
12. `motors_output_main()`
13. `motors_output()`
14. `flightmode->output_to_motors()`
15. `motors->output()`
16. 输出到四旋翼电机

### 轮腿机构链

1. 主循环调度
2. `userhook_FastLoop()`
3. `flywheel_leg.update()`
4. `read_radio_input()`
5. 判断当前是地面模式还是飞行模式
6. 地面模式：
   - 跑轮子平衡/差速
   - 控腿部 PWM
7. 飞行模式：
   - 腿切固定飞行姿态
   - 轮子命令清零
   - 停掉轮子输出

---

## 12. 后续如果要继续补“四旋翼相关部分”，正确的加法是什么

当前最容易走偏的点是：

- 不要在 `AP_Fly_Wheel_Leg` 里重写一套四旋翼姿态控制器

正确方向是继续补“模式衔接和机构衔接”，而不是重写飞控主体。

后续最合理的扩展项通常是：

1. 飞行模式切换和 `motors->armed()` 联动
   例如只有四旋翼已解锁或准备起飞时，才强制收腿

2. 飞行姿态和降落准备姿态之间增加平滑过渡
   不要一步跳 PWM

3. 落地检测后自动从飞行模式切回地面模式
   然后再启用轮腿控制

4. 明确飞行状态下腿部的目标姿态集合
   例如：
   - 巡航收腿
   - 降落展开
   - 地面待机

5. 如果以后做“空地切换”
   应该做状态机，而不是在多个地方各写一段 if

---

## 13. 一句话总结

当前这套飞行轮腿机器人的“四旋翼部分”调用链，本质上还是：

`ArduCopter flightmode -> attitude_control -> AP_Motors -> 四旋翼电机`

而你写的 `AP_Fly_Wheel_Leg` 当前只是在旁边负责：

- 地面时管轮腿
- 飞行时把轮子关掉、把腿收起来

这就是你现在应该带着去读代码的总框架。
