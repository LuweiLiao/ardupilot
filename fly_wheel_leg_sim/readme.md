# 飞行轮腿机器人 SITL 仿真说明

## 系统架构

```
ArduPilot SITL (ArduCopter)
    ↕ UDP 9002/9003
Gazebo (fly_wheel_leg.world)
    ← libArduRotorFlyWheelLeg.so 插件
```

## 仿真通道映射

| ArduPilot 通道 | Gazebo 插件通道 | 功能 |
|---|---|---|
| SERVO1-4 | channel 0-3 (motor_start=0) | 四旋翼螺旋桨 |
| SERVO5 (k_flywheel_leg_rb) | channel 4 (short_leg1_joint_0) | 右后腿主动关节 |
| SERVO6 (k_flywheel_leg_lb) | channel 5 (short_leg1_joint_1) | 左后腿主动关节 |
| SERVO7 (k_flywheel_leg_lf) | channel 6 (short_leg1_joint_2) | 左前腿主动关节 |
| SERVO8 (k_flywheel_leg_rf) | channel 7 (short_leg1_joint_3) | 右前腿主动关节 |
| SERVO9 (k_flywheel_leg_tire_l) | channel 8 (tire_0) | 左驱动轮扭矩 |
| SERVO10 (k_flywheel_leg_tire_r) | channel 9 (tire_1) | 右驱动轮扭矩 |

## 运行步骤

### 前提条件

1. 编译 Gazebo 插件：
```bash
cd ~/uavros_ws
catkin build uav_gazebo_plugin
source devel/setup.bash
```

2. 编译 ArduPilot SITL：
```bash
cd ~/ardupilot
./waf configure --board sitl
./waf copter
```

### 启动仿真

**终端 1：启动 Gazebo**
```bash
cd ~/uavros_ws
source devel/setup.bash
roslaunch uav_gazebo spawn.launch world:=$(rospack find uav_gazebo)/worlds/fly_wheel_leg.world
```

**终端 2：启动 ArduPilot SITL**
```bash
cd ~/ardupilot/fly_wheel_leg_sim
../Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --console --add-param=fly_wheel_leg.param
```

## 控制逻辑（当前：腿长 IK + 关节测试）

```
100Hz 主循环
    └─ AP_Fly_Wheel_Leg::update()
          ├─ read_radio_input()
          │       ├─ CH8 (THR) → target_leg_length(mm)
          │       ├─ CH7 (YAW) → roll_bias(mm)
          │       └─ CH6 (PIT) → pitch_target(rad)
          └─ balance_controller->update()
                  ├─ 五连杆 IK：目标腿长/横滚偏置 → 左右侧主动关节角
                  ├─ SERVO5 (rb) → 右后腿关节角 → PWM
                  ├─ SERVO6 (lb) → 左后腿关节角 → PWM
                  ├─ SERVO7 (lf) → 左前腿关节角 → PWM
                  ├─ SERVO8 (rf) → 右前腿关节角 → PWM
                  ├─ SERVO9  → 1500（轮子锁定）
                  └─ SERVO10 → 1500（轮子锁定）
```

## 遥控通道映射（腿长控制）

| RC通道 | ArduPilot参数 | 功能 | 幅值 |
|--------|-------------|------|------|
| CH8 (油门) | `FWL_CH_THR=8`, `FWL_CH_PIT_MX=25` | 在基准腿长上做 ±25 mm 调节 | ±25 mm |
| CH7 (偏航) | `FWL_CH_YAW=7`, `FWL_CH_YAW_MX=12` | 左右腿长度差动 | ±12 mm |
| CH6 (俯仰) | `FWL_CH_PIT=6` | LQR 俯仰目标 | 按 `FWL_CH_PIT_MX` |

## LQR 参数（待关节测试通过后启用）

| 参数 | 当前值 | 含义 |
|---|---|---|
| FWL_CTL_LQR_K0 | -25.0 | 俯仰角增益 |
| FWL_CTL_LQR_K1 | -10.0 | 俯仰角速率阻尼 |
| FWL_CTL_LQR_K2 | 0.0   | 轮子位置增益（无编码器时为0）|
| FWL_CTL_LQR_K3 | 0.0   | 轮子速度增益（无编码器时为0）|

## 文件说明

| 文件 | 说明 |
|---|---|
| `fly_wheel_leg.param` | ArduPilot SITL 覆盖参数文件 |
| `readme.md` | 本文件 |
| `logs/` | SITL 飞行日志（运行后自动生成）|
