#!/usr/bin/env bash
# M22 Gazebo + SITL 自动测试：无界面启动 Gazebo 和 SITL，跑 pitch_test.py，结束后关掉本脚本启动的进程
# 用法: Tools/m22_sitl/run.sh [pitch_test.py 的参数]
#   例: Tools/m22_sitl/run.sh --tag nominal
#       Tools/m22_sitl/run.sh --tag force --force 4
#       Tools/m22_sitl/run.sh --tag bias --gyro-bias 0.5
# 环境变量: GUI=1 打开 Gazebo 界面；EXTRA_DEFAULTS=a.parm,b.parm 追加参数文件
#   M22_LK_CAN=0 倾转关节用舵机 PWM（默认 1，用瓴控 CAN 关节电机），Gazebo 和飞控一起切
#   M22_LK_TRANSPORT=mcast 虚拟 CAN 用组播 UDP（默认 socketcan，用 vcan0），Gazebo 和飞控一起切
#   M22_HIL=1 半实物仿真：再建 vcan1、加载 gazebo-m22-hil.parm（电调指令走 DroneCAN），
#     另开终端运行 Tools/m22_sitl/hil_bridge.py 把指令经以太网转给 X25（只支持 socketcan）
APM="$(cd "$(dirname "$0")/../.." && pwd)"
RUN_DIR=$HOME/m22_sitl_run
mkdir -p "$RUN_DIR"

source /opt/ros/noetic/setup.bash
source ~/uavros_ws/devel/setup.bash
export GAZEBO_MODEL_DATABASE_URI=""

# 不清理别人的进程：已有 Gazebo 或 SITL 在跑就退出
if pgrep -x gzserver >/dev/null || pgrep -f 'build/sitl/bin/arducopter' >/dev/null; then
    echo "已有 gzserver 或 arducopter 在运行，请先关闭" >&2
    exit 1
fi

# 倾转关节：默认瓴控 CAN。M22_LK_CAN 和 M22_LK_TRANSPORT 由 Gazebo 插件读，飞控这边按同样的值加载参数
export M22_LK_CAN=${M22_LK_CAN:-1}
export M22_LK_TRANSPORT=${M22_LK_TRANSPORT:-socketcan}
CAN_DEFAULTS=""
if [ "$M22_LK_CAN" = "0" ]; then
    CAN_DEFAULTS="$APM/Tools/autotest/default_params/gazebo-m22-pwm.parm"
    echo "倾转关节: 舵机 PWM"
elif [ "$M22_LK_TRANSPORT" = "mcast" ]; then
    CAN_DEFAULTS="$RUN_DIR/m22_can_mcast.parm"
    echo "SIM_CAN_TYPE1 1" > "$CAN_DEFAULTS"
    echo "倾转关节: 瓴控 CAN，组播 UDP"
elif [ "$M22_LK_TRANSPORT" = "socketcan" ]; then
    # SocketCAN 要内核的 CAN 协议模块（can、can_raw），没加载时打开 CAN 套接字会报
    # "Address family not supported"；WSL 开机不会自动加载
    if [ ! -d /sys/module/can_raw ]; then
        sudo -n modprobe can_raw || { echo "加载 can_raw 模块失败（需要 sudo）" >&2; exit 1; }
    fi
    # SITL 用的接口名固定是 vcan0，没有就建
    if ! ip link show vcan0 >/dev/null 2>&1; then
        # 模块已加载（例如 mech 宿主机开机自动加载，容器里没有 modprobe）就不再加载
        { [ -d /sys/module/vcan ] || sudo -n modprobe vcan; } && sudo -n ip link add dev vcan0 type vcan || {
            echo "建 vcan0 失败（需要 sudo）：sudo ip link add dev vcan0 type vcan && sudo ip link set vcan0 up" >&2
            exit 1
        }
    fi
    ip link show vcan0 | grep -q ',UP' || sudo -n ip link set vcan0 up || { echo "vcan0 启用失败" >&2; exit 1; }
    echo "倾转关节: 瓴控 CAN，SocketCAN vcan0"
    if [ "${M22_HIL:-0}" = "1" ]; then
        # 半实物仿真：第 2 路 CAN（DroneCAN 电调指令）用 vcan1
        if ! ip link show vcan1 >/dev/null 2>&1; then
            sudo -n ip link add dev vcan1 type vcan || { echo "建 vcan1 失败（需要 sudo）" >&2; exit 1; }
        fi
        ip link show vcan1 | grep -q ',UP' || sudo -n ip link set vcan1 up || { echo "vcan1 启用失败" >&2; exit 1; }
        CAN_DEFAULTS="$APM/Tools/autotest/default_params/gazebo-m22-hil.parm"
        echo "半实物仿真: 电调指令 DroneCAN vcan1，另开终端运行 Tools/m22_sitl/hil_bridge.py"
    fi
else
    echo "M22_LK_TRANSPORT 只能是 socketcan 或 mcast" >&2
    exit 1
fi
if [ "${M22_HIL:-0}" = "1" ] && [ "$M22_LK_TRANSPORT" != "socketcan" -o "$M22_LK_CAN" = "0" ]; then
    echo "M22_HIL=1 要用瓴控 CAN + socketcan" >&2
    exit 1
fi

GZ_PGID=""
SITL_PGID=""
cleanup() {
    [ -n "$SITL_PGID" ] && kill -- "-$SITL_PGID" 2>/dev/null
    [ -n "$GZ_PGID" ] && kill -INT -- "-$GZ_PGID" 2>/dev/null
    sleep 3
    [ -n "$GZ_PGID" ] && kill -9 -- "-$GZ_PGID" 2>/dev/null
}
trap cleanup EXIT

GUI_ARG=false
[ "${GUI:-0}" = "1" ] && GUI_ARG=true
setsid roslaunch uav_gazebo spawn.launch world_name:=m22_tricopter gui:=$GUI_ARG > "$RUN_DIR/gazebo.log" 2>&1 &
GZ_PGID=$!

for _ in $(seq 1 60); do
    sleep 2
    rosservice list 2>/dev/null | grep -q /gazebo/get_link_state && ss -ulpn | grep -q ':9002 ' && break
done
if ! ss -ulpn | grep -q ':9002 '; then
    echo "Gazebo 没有起来，见 $RUN_DIR/gazebo.log" >&2
    exit 1
fi

cd "$RUN_DIR"
# EXTRA_DEFAULTS: 额外的参数文件（逗号分隔），在 gazebo-m22.parm 之后加载，用于上电前就要生效的参数（如 SIM_ACC 零偏）
DEFAULTS="$APM/Tools/autotest/default_params/copter.parm,$APM/Tools/autotest/default_params/gazebo-m22.parm"
[ -n "$CAN_DEFAULTS" ] && DEFAULTS="$DEFAULTS,$CAN_DEFAULTS"
[ -n "${EXTRA_DEFAULTS:-}" ] && DEFAULTS="$DEFAULTS,$EXTRA_DEFAULTS"
# 物理模型走官方 SITL JSON 接口（同 sim_vehicle.py -f gazebo-m22 --model JSON），参数文件用 --defaults 给出
setsid "$APM/build/sitl/bin/arducopter" --model JSON --speedup 1 -w \
    --defaults "$DEFAULTS" \
    --sim-address=127.0.0.1 -I0 > "$RUN_DIR/sitl.log" 2>&1 &
SITL_PGID=$!
sleep 5

# 测试脚本要用 ROS Noetic 的 Python 库（rospy 等，在系统 Python 3.8 里），不能用编译用的 venv
/usr/bin/python3 "$APM/Tools/m22_sitl/pitch_test.py" "$@"
