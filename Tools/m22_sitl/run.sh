#!/usr/bin/env bash
# M22 Gazebo + SITL 自动测试：无界面启动 Gazebo 和 SITL，跑 pitch_test.py，结束后关掉本脚本启动的进程
# 用法: Tools/m22_sitl/run.sh [pitch_test.py 的参数]
#   例: Tools/m22_sitl/run.sh --tag nominal
#       Tools/m22_sitl/run.sh --tag force --force 4
#       Tools/m22_sitl/run.sh --tag bias --gyro-bias 0.5
# 环境变量: GUI=1 打开 Gazebo 界面；EXTRA_DEFAULTS=a.parm,b.parm 追加参数文件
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
[ -n "${EXTRA_DEFAULTS:-}" ] && DEFAULTS="$DEFAULTS,$EXTRA_DEFAULTS"
setsid "$APM/build/sitl/bin/arducopter" --model gazebo-m22 --speedup 1 -w \
    --defaults "$DEFAULTS" \
    --sim-address=127.0.0.1 -I0 > "$RUN_DIR/sitl.log" 2>&1 &
SITL_PGID=$!
sleep 5

python3 "$APM/Tools/m22_sitl/pitch_test.py" "$@"
