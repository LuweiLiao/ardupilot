# CUAV-X25-EVO-M22HIL：M22 半实物仿真固件

## 1. 这是做什么的

验证硬件能力时，希望仿真照常闭环飞行，同时让真实的执行机构跟着动：

- Gazebo + SITL 跑正常的变姿飞行（和不接硬件时完全一样）
- 4 个瓴控关节电机按 SITL 的指令转，可以看真电机跟不跟得上、零位和方向对不对
- 5 个电调按 SITL 的油门转（**不装桨**），可以看通道、方向、DShot/PWM 设置对不对

这叫半实物仿真里的"执行机构在环"：控制器和飞机动力学在仿真里，真执行机构跟着动。电调这部分是开环的（真电机的转速不回到仿真）；关节电机的回复只显示和记录，也不回到仿真。

X25 在这里不跑飞控，只当中转：刷本固件（ArduPilot 的外设固件 AP_Periph）后，它把以太网上的 CAN 指令转到自己的 CAN 口和 PWM 口上。

```
mech 容器 mk22_sim：Gazebo + SITL
  vcan0（瓴控指令，Gazebo 模拟电机照常回复）─┐
  vcan1（DroneCAN 电调指令）──────────────────┤ Tools/m22_sitl/hil_bridge.py
                                                │ 以太网组播 239.65.82.0（电调）/ .1（关节），端口 57732
X25（本固件，IP 192.168.144.25）                ▼
  CAN2：网络 ↔ 物理总线双向桥接 ──→ 4 个瓴控关节电机（1 Mbit/s）
  CAN1：DroneCAN，本机收电调指令 ──→ OUT1~4 前桨 DShot600，OUT5 后桨 VESC PWM（1500 停转）；物理口接 DroneCAN 电源计

  参数：CAN_PROTOCOL 1、CAN2_PROTOCOL 0、NET_OPTIONS 22（bit1 CAN1 端点、bit2 CAN2 端点、bit4 CAN2 桥接）。
  关节要改回 CAN1：CAN_PROTOCOL 0、CAN2_PROTOCOL 1、NET_OPTIONS 14，桥接程序加 --lk-bus 1。
```

## 2. 为什么这样分

- **关节指令要换算整圈**：瓴控电机上电后的多圈角度不确定（可能差几圈）。SITL 的指令是按 Gazebo 模拟电机的圈数算的，直接发给真电机，真电机可能要转好几圈去追。桥接程序先读真电机的多圈角度，按 AP_LKJoint 同样的规则（臂角在 ±180° 内）定整圈，再把指令换到真电机上。例：真电机上电读到输出端 723°，定为第 2 圈、臂角 3°；SITL 要 -90°，发给真电机的目标是 -90 + 720 = 630°。
- **后桨不走 ESC 指令**：AP_Periph 处理 DroneCAN ESC 指令时不支持反转（负值截成 0），而后桨 VESC 要 1500 停转、两边转。所以后桨按"舵机 5"发 PWM 原值（`CAN_D2_UC_OPTION` 的 SendServoAsPWM），X25 的 OUT5 原样输出。
- **参数分开存**：飞行固件的参数在板上 FRAM，本固件的参数在 MCU 内部 flash 最后两个扇区，来回刷不会互相覆盖。
- **不换 bootloader**：本固件板子 ID 和飞行固件相同，原来的 bootloader 直接能刷。

## 3. 安全

- 不装桨。SITL 解锁、推油门时电调会转。
- 桥接程序只转发瓴控 0xA4 位置指令（加角度、速度限幅），不会把写 Flash（0x19）、设零（0x95）、关机（0x80/0x81）等发给真电机。真电机 OFF 时会自动发开启（0x88），不要可以加 `--no-enable`。
- 桥接程序退出或网线断开：X25 200 ms 收不到电调指令就停转（`ESC_CMD_TIMO`），后桨回 1500；关节电机停在最后的位置。

## 4. 第一次准备（只做一次）

1. **mech 仿真环境**：X25 的 USB 和网线接 mech。容器 `mk22_sim` 用 host 网络 + NET_ADMIN；enp3s0 已设 `192.168.144.100/24`、不设网关；vcan/can_raw 由宿主机加载。进入容器：`~/Projects/MK22/mk22_container.sh sh`。
2. **编译本固件**：容器里 `cd ~/firmare/m22-apm-up && ./waf configure --board CUAV-X25-EVO-M22HIL && ./waf AP_Periph`。Python 3.11 venv 和 ARM 工具链已配置。
3. **备份飞行参数**：Mission Planner 连 X25 → 全部参数 → 保存成 .param（参数本身不会被覆盖，备份是保险）。
4. **刷本固件**：`build/CUAV-X25-EVO-M22HIL/bin/AP_Periph.apj`，用 Mission Planner 的"加载自定义固件"或 `Tools/scripts/uploader.py`。
5. **检查网络**：`ping 192.168.144.25`。

## 5. 每次使用

```bash
# 终端 1：仿真（会自动建 vcan0、vcan1）
cd ~/firmare/m22-apm-up
M22_HIL=1 EXTRA_DEFAULTS=~/m22_sitl_run/rtk.parm,~/m22_sitl_run/gpsyaw.parm Tools/m22_sitl/run.sh --tag hil

# 终端 2：桥接（run.sh 打印"半实物仿真"后再开；先不接电调可加 --no-esc）
python3 Tools/m22_sitl/hil_bridge.py --iface-ip 192.168.144.100 --x25-ip 192.168.144.25 --log hil.csv
```

手动飞（sim_vehicle.py）：先自己建 vcan1（`sudo ip link add dev vcan1 type vcan && sudo ip link set vcan1 up`），再加 `--add-param-file=Tools/autotest/default_params/gazebo-m22-hil.parm`。

桥接程序每秒显示一行：每个关节是否在线、ON/OFF、指令角、实际角、温度、整圈数，以及电调帧数。`hil.csv` 里有 50 Hz 的指令和实际角，可以看真电机的跟踪误差。

真机方向或零位和仿真不一样时，不改 SITL，用桥接程序的参数修正：`--sign 2:-1`（2 号反向）、`--offset 1:1.5`（1 号加 1.5°）。

## 6. 切回飞行

刷 `CUAV-X25-EVO` 的 ArduCopter 固件（`staging/m22-vf-upstream` 编出来的）。飞行参数还在 FRAM 里，一般不用重新导入；如果发现参数变了，导入第 4 步的备份。

## 7. 还没在真机上验证的

- mech host 网络下组播能否经 enp3s0 与真实 X25 通信
- （已解决 2026-12-07）不跑 DroneCAN 的 CAN 口原来没人取接收队列，桥接收不到电机回复。已在 AP_Periph processRx() 里补上取帧；真机上 CAN2 已收到 1 号电机回复
- 真电机的方向、零位和 Gazebo 是否一致
- DShot 速率要和真机 `MOT_PWM_TYPE` 一致（本固件默认 DShot600，参数 `ESC_PWM_TYPE`）

离线测试（2026-12-07，用假的 X25 程序代替硬件，带整圈偏移）：WSL 和 mech 均通过。关节跟随 0°→-90°→0°，整圈偏移正确扣除；后桨 PWM 1500~1746；仿真飞行结果不变。mech 的隔离回环回归中，4 个关节跟踪误差中位数均为 0°、最大 2.85°，高度偏差最大约 0.15 m。
