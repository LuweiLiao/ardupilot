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
| SERVO5 (k_flywheel_leg_rb) | channel 4 (short_leg1_joint_0) | 右腿关节位置 |
| SERVO6 (k_flywheel_leg_lb) | channel 5 (short_leg1_joint_1) | 左腿关节位置 |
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

## 控制逻辑（当前：关节测试模式）

```
100Hz 主循环
    └─ AP_Fly_Wheel_Leg::update()
          ├─ read_radio_input()
          │       ├─ CH3 (Pitch) → pitch_target (rad)  → 双腿同向旋转（蹲起）
          │       └─ CH4 (Yaw)   → yaw_target  (rad/s) → 双腿差动旋转（独立响应）
          └─ balance_controller->update()
                  ├─ SERVO5 (rb) → PWM = 1500 + (pitch + yaw_diff) × 238.8
                  ├─ SERVO6 (lb) → PWM = 1500 + (pitch - yaw_diff) × 238.8
                  ├─ SERVO9  → 1500（轮子锁定）
                  └─ SERVO10 → 1500（轮子锁定）
```

## 遥控通道映射（关节测试）

| RC通道 | ArduPilot参数 | 功能 | 最大角度 |
|--------|-------------|------|---------|
| CH3 (油门/俯仰) | FWL_CH_PIT=3, FWL_CH_PIT_MX=60 | 双腿**同向**旋转 | ±60° |
| CH4 (偏航) | FWL_CH_YAW=4, FWL_CH_YAW_MX=30 | 双腿**差动**旋转 | ±30° |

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
