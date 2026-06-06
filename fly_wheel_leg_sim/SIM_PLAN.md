# 飞行轮腿机器人仿真规划

> 目标：在已有 Gazebo 模型基础上，跑通 **ArduPilot SITL + Gazebo 物理引擎 + AP_Fly_Wheel_Leg** 全链路，并支持 Ground / Loiter 分阶段验证。

---

## 1. 推荐方案（沿用现有栈）

你仓库里已经具备完整仿真骨架，**优先走这条路径**，不要从零换仿真器：

```
┌─────────────────────────────────────────────────────────────┐
│  Gazebo Classic (fly_wheel_leg.world)                       │
│    物理引擎 + SDF 模型 + libArduRotorFlyWheelLeg.so         │
└───────────────────────────┬─────────────────────────────────┘
                            │ UDP
              ArduPilot → Gazebo : 9002 (servo_packet, 16 路 0~1)
              Gazebo → ArduPilot : 9003 (fdm_packet: IMU/GPS/轮速)
┌───────────────────────────▼─────────────────────────────────┐
│  ArduPilot SITL (ArduCopter, -f gazebo-iris)                │
│    EKF3 / 姿态控制 / Loiter / AP_Fly_Wheel_Leg (400Hz)      │
└─────────────────────────────────────────────────────────────┘
```

| 组件 | 路径 |
|---|---|
| 仿真模型 | `~/uavros_ws/src/uav_simulator/uav_gazebo/.../fly_wheel_leg/` |
| Gazebo 插件 | `~/uavros_ws/.../uav_gazebo_plugin/ArduRotorFlyWheelLeg.cc` |
| SITL 接口 | `libraries/SITL/SIM_Gazebo.cpp` |
| 轮速反馈 | `libraries/AP_WheelEncoder/WheelEncoder_SITL_Gazebo.cpp` |
| 仿真参数 | `fly_wheel_leg_sim/fly_wheel_leg.param` |
| 启动说明 | `fly_wheel_leg_sim/readme.md` |

**不推荐现阶段改用**：纯内置 SITL（无腿/轮）、JSON SITL（需重写插件）、Isaac Sim（迁移成本高）。模型已有且插件已写好，Gazebo 路径 ROI 最高。

---

## 2. 数据流（与实机对应关系）

### 2.1 ArduPilot → Gazebo（执行器）

| SITL 通道 | SERVO 功能 | 仿真执行器 |
|---|---|---|
| 1–4 | Motor1–4 | 四旋翼桨叶推力/转速 |
| 5–8 | k_flywheel_leg_* | 四条主动杆关节（位置/力矩） |
| 9–10 | k_flywheel_leg_tire_l/r | 左右驱动轮扭矩 |

插件把 `servo_packet.motor_speed[i]`（`(pwm-1000)/1000`）映射到关节命令。

### 2.2 Gazebo → ArduPilot（传感器）

| fdm_packet 字段 | ArduPilot 消费方 |
|---|---|
| imu_* | AHRS / 姿态环 |
| position/velocity | EKF3 / Loiter 位置环 |
| wheel_angle/rate[0,1] | `sitl->state.wheelEncoder*` → `WENC_TYPE=11` |

### 2.3 轮腿控制（FWL）

```
userhook_FastLoop 400Hz
  → flywheel_leg.update()
      → 读 AHRS pitch/roll/yaw
      → 读轮速（实机：达妙 CAN；仿真：**应读 WENC**）
      → 速度/俯仰/航向环
      → SRV_Channels PWM → 插件 → Gazebo 关节
```

---

## 3. 分阶段实施计划

### 阶段 0：环境确认（0.5 天）

**目标**：两套工程能独立编译。

```bash
# ArduPilot SITL
cd ~/ardupilot
./waf configure --board sitl
./waf copter

# Gazebo 插件
cd ~/uavros_ws
catkin build uav_gazebo_plugin
source devel/setup.bash
```

**检查项**：
- [ ] `build/sitl/bin/arducopter` 存在
- [ ] `devel/lib/libArduRotorFlyWheelLeg.so`（或等价路径）存在
- [ ] Gazebo 能加载 `fly_wheel_leg.world`（无 missing model）

---

### 阶段 1：模型与参数对齐（1–2 天）

**目标**：Gazebo 几何与 `FWL_SYS_*` 五连杆参数一致，否则 IK/腿长不对。

| 检查对象 | ArduPilot 参数 | Gazebo/插件 |
|---|---|---|
| 主动杆长 | `FWL_SYS_ACT_L/R` | `model.sdf` / `active_rod` |
| 从动杆长 | `FWL_SYS_PAS_L/R` | `passive_rod` |
| 基座距离 | `FWL_SYS_BASE_D` | 关节间距 |
| 轮半径 | `FWL_CH_W_RAD` / `WENC_RADIUS` | `tire` 碰撞体半径 |
| 舵机方向/偏置 | `FWL_SYS_S_*_DIR/OFS` | 插件 SCALE、关节轴 |

**若你的新模型是「2 个 PWM 舵机 + 五连杆约束」**（实机方案），而 Gazebo 仍是 **4 主动关节**：

- **方案 A（快）**：仿真继续用 4 关节，FWL 仍输出 SERVO5–8；用 IK 把 2 虚拟舵机角展开为 4 关节（保持现有代码）。
- **方案 B（真）**：改 SDF 为 2 个驱动关节 + 闭环约束；同步改插件 `active_rod_num=2` 和 `fly_wheel_leg.param` 通道映射。

**交付物**：一份模型尺寸对照表（建议记在 `FWL_SYS_*` 注释或本文件附录）。

---

### 阶段 2：通信链路打通（1 天）

**目标**：SITL 与 Gazebo 双向 UDP 正常，不涉及控制稳定性。

**终端 1**：
```bash
cd ~/uavros_ws && source devel/setup.bash
roslaunch uav_gazebo spawn.launch \
  world:=$(rospack find uav_gazebo)/worlds/fly_wheel_leg.world
```

**终端 2**：
```bash
cd ~/ardupilot/fly_wheel_leg_sim
../Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris \
  --console --map --add-param=fly_wheel_leg.param
```

**验证清单**：
- [ ] SITL 控制台无 `Gazebo timeout`
- [ ] MP/QGC 姿态随 Gazebo 模型倾斜变化
- [ ] `motor test` 1–4 桨叶转速变化
- [ ] `servo test` 5–10 对应关节/轮子动作
- [ ] 日志中 `WENC` 或 `wheelRate` 非零（推车轮转）

**常见问题**：
- 插件未 `source devel/setup.bash` → 找不到 `.so`
- 端口被占用 → 检查 9002/9003
- 模型 spawn 高度/碰撞穿地 → 调 `world` 初始位姿

---

### 阶段 3：固件仿真适配（1–2 天，当前关键缺口）

**目标**：`AP_Fly_Wheel_Leg` 在 SITL 下能读到轮速、输出腿/轮 PWM。

#### 缺口 1：轮速反馈仅走达妙 CAN

当前 `get_body_wheel_speed()` 只读 `_damiao_can`，SITL 无 CAN 时 **轮速恒为 0**，速度环/平衡环失效。

**建议改法**（优先级 P0）：
```
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
  读 AP::wheelencoder().get_rate(0/1)
#else
  读达妙 CAN
#endif
```
或：CAN 不可用时 fallback 到 `wheel_encoder`。

`fly_wheel_leg.param` 已配置 `WENC_TYPE=11`（SITL Gazebo），缺的是 FWL 侧接线。

#### 缺口 2：仿真参数与现网 Ground Loiter 不一致

`fly_wheel_leg.param` 里部分 `FWL_CH_*` 与当前 Ground 测试配置（speed 复用 pitch 通道等）可能过期，需从实机 `.param` 同步一份 **SITL 专用** 覆盖文件。

建议新增：`fly_wheel_leg_ground_loiter.param`（含 `FLTMODE`、`FWL_CH_SPD_CH`、`FWL_CTL_MID_THR` 等）。

#### 缺口 3：文档与代码不同步

`readme.md` / `README.md` 仍引用已删除的 `AP_Fly_Wheel_Leg_Backend`，以 `AP_Fly_Wheel_Leg.cpp` 为准。

**交付物**：
- [ ] SITL 下 FWLD 日志 `Spd` 随轮子转动变化
- [ ] 编译 `./waf copter` 与 `./waf configure --board sitl && ./waf copter` 均通过

---

### 阶段 4：分模块仿真验证（2–3 天）

按风险从低到高：

| 步骤 | 模式 | 验证内容 | 通过标准 |
|---|---|---|---|
| 4.1 | Stabilize | 仅旋翼 | 加锁后桨叶响应杆量，姿态稳定 |
| 4.2 | Stabilize + FWL Stop | 腿收拢 PWM | SERVO5–8 到中位，轮无输出 |
| 4.3 | FWL Ground | 轮腿平衡 | 推车体 pitch 环能恢复；FWLD Pit/PitT 合理 |
| 4.4 | FWL Ground | 速度杆 | `FWL_CH_SPD_CH` 驱动 `pitch_target` |
| 4.5 | Loiter + Ground | 旋翼辅助 | `run_fwl_ground_loiter`：pitch 跟随轮腿，yaw 闭环 |
| 4.6 | Loiter 悬空 | 定点 | 推力向量 + Z 环，XY 定点 |

**日志**：每步保存 `logs/*.bin`，用 FWLD / ATT / RATE 对照。

---

### 阶段 5：Ground Loiter 联调与调参（持续）

仿真重点验证（与实机对照）：

1. `rotor_pitch_target` vs ATT `DesPitch`（input_shaping 滞后）
2. 轮腿速度环 I 项 vs 旋翼 rate I 项（当前每帧清旋翼 I）
3. 进入 Ground 航向跳变（`yaw_target` 锁定）
4. 油门 `map_ground_rotor_throttle` 与倾角 `angle_boost`

**建议仿真参数**：
- `ARMING_CHECK=0`（仅仿真）
- `SIM_SPEEDUP=1`（稳定后再试 2–4 加速）
- `ATC_RATE_FF_ENAB=1`（保持默认，观察 DesPitch 滞后）

---

### 阶段 6：回归与自动化（可选）

- [ ] 脚本 `fly_wheel_leg_sim/launch_sim.sh`：一键起 Gazebo + SITL
- [ ] SITL `autotest` 冒烟：解锁 → Ground → 读 FWLD
- [ ] 模型变更 CI：对比 `FWL_SYS_*` 与 SDF 尺寸

---

## 4. 验收标准（最小可用仿真）

满足以下全部即可认为「仿真跑通」：

1. Gazebo 模型稳定站立/悬浮，无爆炸穿模
2. SITL 姿态与 Gazebo 一致（ATT Roll/Pitch 跟随）
3. 轮速反馈非零且方向正确（FWLD `Spd`）
4. Ground 档平衡：轻推机体可恢复
5. Loiter + Ground：旋翼 pitch 跟随 `PitT`，油门可控
6. 日志可回放，参数可从仿真导出到实机

---

## 5. 你「已有模型」时的决策树

```
你的模型在哪里？
├─ 已在 uavros_ws/fly_wheel_leg → 直接阶段 0–2
├─ 新模型（URDF/SDF/STEP）未接入
│    ├─ 替换 uav_gazebo 子模型 → 阶段 1 对齐 FWL_SYS_*
│    └─ 在 model.sdf 挂 ArduRotorFlyWheelLeg 插件（复制原配置）
└─ 仅 CAD 无 SDF → 先用 SolidWorks/SW2URDF 或手动写 SDF，再阶段 1
```

---

## 6. 任务优先级总览

| 优先级 | 任务 | 预估 |
|---|---|---|
| **P0** | SITL 轮速反馈接入 FWL（WENC fallback） | 0.5–1 天 |
| **P0** | 阶段 2 通信打通 + motor/servo test | 1 天 |
| **P1** | 新模型与 `FWL_SYS_*` 几何对齐 | 1–2 天 |
| **P1** | 更新 `fly_wheel_leg.param` 匹配 Ground Loiter | 0.5 天 |
| **P2** | 2 舵机实机 vs 4 关节仿真统一方案 | 1–2 天 |
| **P2** | 测距仪 / 激光仿真（若恢复 Z 闭环） | 1 天 |
| **P3** | 一键启动脚本、文档同步 | 0.5 天 |

---

## 7. 相关文档

| 文档 | 内容 |
|---|---|
| `fly_wheel_leg_sim/readme.md` | 启动命令与通道表（部分过时，以本文为准） |
| `docs/copter_mode_control_flow.md` | Stabilize/AltHold/Loiter 控制流 |
| `libraries/AP_Fly_Wheel_Leg/CODE_FLOW.md` | FWL 代码流（含 Gazebo 反馈路径） |
| `libraries/AP_Fly_Wheel_Leg/FLIGHT_CALL_CHAIN.md` | 四旋翼与 FWL 交界 |

---

## 8. 下一步建议（立即执行）

1. 跑 **阶段 0 + 阶段 2**，确认 Gazebo ↔ SITL 连通  
2. 实现 **P0 轮速反馈**，否则 Ground 平衡仿真无效  
3. 用 **阶段 4.3** 单独验证轮腿，再开 **4.5 Ground Loiter**  

如需我直接改代码，从 **P0 `get_body_wheel_speed()` 接 WENC** 开始即可。
