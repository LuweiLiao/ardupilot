#!/usr/bin/env python3
"""M22 俯仰变姿自动测试（Gazebo + SITL），由 run.sh 调用。

流程：解锁 -> Loiter 起飞到 6 m -> 0° 悬停 -> [0° 外力扰动] -> 0°→90°
     -> 90° 悬停 -> [90° 外力扰动] -> 90°→0° -> 0° 悬停 -> 降落
姿态误差和位置误差用 Gazebo 真值计算，和飞控内部用哪种姿态估计方式无关，不同方案可以直接对比。
结果写到 ~/m22_sitl_results/<时间>_<tag>/，包括 samples.csv 和 summary.json。
"""
import argparse
import csv
import glob
import json
import math
import os
import shutil
import subprocess
import time

import rospy
from gazebo_msgs.srv import ApplyBodyWrench, GetLinkState
from geometry_msgs.msg import Point, Vector3, Wrench
from pymavlink import mavutil

BASE_LINK = 'm22_tricopter::m22_tricopter_base::base'
MODE_ALTHOLD = 2
MODE_LOITER = 5
MODE_LAND = 9
CMD_TILT = 31010  # MAV_CMD_USER_1: param1=1 goto, param2 目标角度, param3 速度 deg/s

ap = argparse.ArgumentParser()
ap.add_argument('--tag', default='run', help='结果目录名后缀')
ap.add_argument('--url', default='tcp:127.0.0.1:5760')
ap.add_argument('--target', type=float, default=90.0, help='变姿目标角度 deg')
ap.add_argument('--rate', type=float, default=10.0, help='变姿速度 deg/s')
ap.add_argument('--alt', type=float, default=6.0, help='悬停高度 m')
ap.add_argument('--hold', type=float, default=15.0, help='目标角度下静止悬停时长 s')
ap.add_argument('--hover', type=float, default=10.0, help='变姿前 0° 悬停时长 s（加零偏后 EKF 收敛用）')
ap.add_argument('--cycles', type=int, default=1, help='0°→目标角→0° 往返次数')
ap.add_argument('--force', type=float, default=0.0, help='外力扰动大小 N，0 表示不加')
ap.add_argument('--force-time', type=float, default=5.0, help='每次外力持续时间 s')
ap.add_argument('--gyro-bias', type=float, default=0.0, help='起飞后给两路 IMU 三轴都加的陀螺零偏 deg/s')
ap.add_argument('--yaw-spin', type=float, default=360.0,
                help='起飞后、变姿前用偏航杆转航向的总角度 deg（如 360），让 EKF 机体磁零偏可观测（固件 TTLT_MAGB_YAW 默认要求转过 90°），0 表示不转')
ap.add_argument('--magcal', action='store_true',
                help='解锁前先做地面电机舱磁干扰学习（TTLT_MAGC_RUN=1），学到的参数本次飞行生效')
ap.add_argument('--magc-scale', type=float, default=1.0,
                help='学习成功后把 TTLT_MCn_A/B 乘这个比例（如 0.75 表示真实干扰比学到的大 33%%），用于鲁棒性测试')
ap.add_argument('--stick', type=int, default=0,
                help='0° 悬停后切 AltHold 打杆测试：杆量 PWM 偏移（如 150），先推俯仰杆前飞、再打滚转杆右飞，0 表示不做')
ap.add_argument('--stick-at-target', action='store_true',
                help='与 --stick 一起用，在变姿目标角再做一次 AltHold 打杆测试')
ap.add_argument('--param', action='append', default=[], help='额外参数 NAME=VALUE，解锁前设置，可重复')
args = ap.parse_args()
if args.stick_at_target and not args.stick:
    ap.error('--stick-at-target 需要同时指定非零的 --stick')

# ---------------------------------------------------------------------------
# 四元数工具 (w, x, y, z)，Gazebo 世界系 ENU，机体系 FLU
# ---------------------------------------------------------------------------


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)



def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qrotvec(q):
    """四元数转旋转矢量 (rad)，取最短旋转"""
    if q[0] < 0:
        q = tuple(-c for c in q)
    s = math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    if s < 1e-9:
        return (0.0, 0.0, 0.0)
    ang = 2.0 * math.atan2(s, q[0])
    return tuple(ang * c / s for c in q[1:])


def q_pitch_up(deg):
    """机体系下抬头 deg 度。FLU 里绕 +Y（向左）转正角是低头，所以取负"""
    a = -math.radians(deg)
    return (math.cos(a / 2), 0.0, math.sin(a / 2), 0.0)


# ---------------------------------------------------------------------------
# MAVLink
# ---------------------------------------------------------------------------
m = mavutil.mavlink_connection(args.url)
if not m.wait_heartbeat(timeout=60):
    raise SystemExit('无心跳')
print('心跳 ok')

st = {'servo': [0] * 9, 'att': (0.0, 0.0, 0.0), 'alt': 0.0, 'ned': (0.0, 0.0, 0.0),
      'armed': False, 'mode': None, 'gps': 0, 'nv': {}, 'nv_t': {}, 'ack': {}}
texts = []
rc = {}
last_req = [0.0]


def pump(secs):
    t0 = time.time()
    while True:
        if time.time() - last_req[0] > 5:
            m.mav.request_data_stream_send(m.target_system, m.target_component,
                                           mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
            last_req[0] = time.time()
        if rc:
            ch = [0] * 18
            for k, v in rc.items():
                ch[k - 1] = v
            m.mav.rc_channels_override_send(m.target_system, m.target_component, *ch)
        while True:
            r = m.recv_match(blocking=False)
            if r is None:
                break
            if r.get_srcSystem() != m.target_system:
                continue
            t = r.get_type()
            if t == 'SERVO_OUTPUT_RAW':
                st['servo'] = [getattr(r, 'servo%d_raw' % i) for i in range(1, 10)]
            elif t == 'ATTITUDE':
                st['att'] = (math.degrees(r.roll), math.degrees(r.pitch), math.degrees(r.yaw))
            elif t == 'GLOBAL_POSITION_INT':
                st['alt'] = r.relative_alt / 1000.0
            elif t == 'LOCAL_POSITION_NED':
                st['ned'] = (r.x, r.y, r.z)
            elif t == 'GPS_RAW_INT':
                st['gps'] = r.fix_type
            elif t == 'HEARTBEAT' and r.get_srcComponent() == 1:
                st['armed'] = bool(r.base_mode & 128)
                st['mode'] = r.custom_mode
            elif t == 'NAMED_VALUE_FLOAT':
                n = (r.name if isinstance(r.name, str) else r.name.decode()).rstrip('\x00')
                st['nv'][n] = r.value
                st['nv_t'][n] = time.time()
            elif t == 'COMMAND_ACK':
                st['ack'][r.command] = r.result
            elif t == 'STATUSTEXT':
                texts.append(r.text)
        if time.time() - t0 >= secs:
            break
        time.sleep(0.02)



def release_rc_overrides():
    global rc
    try:
        m.mav.rc_channels_override_send(m.target_system, m.target_component, *([0] * 18))
        # MAVLink treats 0 as "ignore" on channels 9–18. Release the ones used by the test.
        extended = [ch for ch in rc if ch >= 9]
        if extended:
            release = [0] * 18
            for ch in extended:
                release[ch - 1] = 65534
            m.mav.rc_channels_override_send(m.target_system, m.target_component, *release)
    finally:
        rc = {}


def setp(n, v):
    m.mav.param_set_send(m.target_system, m.target_component, n.encode(), float(v),
                         mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    t0 = time.time()
    while time.time() - t0 < 5:
        r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
        if r is not None and r.param_id.rstrip('\x00') == n:
            return r.param_value
    return None


def setmode(mode):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, mode, 0, 0, 0, 0, 0)


tilt_cmd = {'target': 0.0, 'rate': args.rate}


def cmd_tilt(target, rate):
    """发变姿指令，返回 COMMAND_ACK 结果（0 为接受，None 为没收到）"""
    tilt_cmd['target'] = target
    tilt_cmd['rate'] = rate
    st['ack'].pop(CMD_TILT, None)
    m.mav.command_long_send(m.target_system, m.target_component, CMD_TILT, 0, 1, target, rate, 0, 0, 0, 0)
    t0 = time.time()
    while CMD_TILT not in st['ack'] and time.time() - t0 < 3:
        pump(0.05)
    return st['ack'].get(CMD_TILT)


def pit_off_est():
    """PitOff 只有 5 Hz，按指令速度外推到当前时刻，避免变姿过程中把遥测延迟算成姿态误差"""
    base = st['nv'].get('PitOff', 0.0)
    dt = time.time() - st['nv_t'].get('PitOff', time.time())
    tgt = tilt_cmd['target']
    step = tilt_cmd['rate'] * dt
    if abs(tgt - base) <= step:
        return tgt
    return base + math.copysign(step, tgt - base)


# ---------------------------------------------------------------------------
# Gazebo：真值和外力
# ---------------------------------------------------------------------------
rospy.init_node('m22_pitch_test', anonymous=True, disable_signals=True)
rospy.wait_for_service('/gazebo/get_link_state', timeout=30)
get_link = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState, persistent=True)
apply_wrench = rospy.ServiceProxy('/gazebo/apply_body_wrench', ApplyBodyWrench)


def gz_state():
    r = get_link(link_name=BASE_LINK, reference_frame='world')
    if not r.success:
        raise SystemExit('读不到 Gazebo 连杆 %s: %s' % (BASE_LINK, r.status_message))
    p = r.link_state.pose.position
    o = r.link_state.pose.orientation
    return (p.x, p.y, p.z), (o.w, o.x, o.y, o.z)


def push(fx, fy, secs):
    """在机体质心加世界系水平力，持续 secs 秒"""
    w = Wrench(force=Vector3(fx, fy, 0.0), torque=Vector3(0.0, 0.0, 0.0))
    apply_wrench(body_name=BASE_LINK, reference_frame='world', reference_point=Point(0, 0, 0),
                 wrench=w, start_time=rospy.Time(0), duration=rospy.Duration(secs))


# ---------------------------------------------------------------------------
# 采样和误差
# ---------------------------------------------------------------------------
rows = []
ref = {}
cur_force = [0.0, 0.0]
ABORT_ATT_DEG = 45.0
ABORT_DRIFT_M = 5.0
ABORT_DZ_M = 3.0


def sample(phase):
    pos, q = gz_state()
    off = pit_off_est()
    q_des = qmul(ref['q'], q_pitch_up(off))
    e = qrotvec(qmul(qconj(q_des), q))
    # 误差在期望机体系下，换成前右下约定：滚转右倾为正、抬头为正、机头右偏为正
    er, ep, ey = math.degrees(e[0]), -math.degrees(e[1]), -math.degrees(e[2])
    w, x, y, z = q
    gz_pitch = -math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    ned = st['ned']
    s = st['servo']
    row = {
        't': round(time.time() - ref['t0'], 3), 'phase': phase, 'pit_off': round(off, 3),
        'gz_x': pos[0], 'gz_y': pos[1], 'gz_z': pos[2],
        'drift_gz': math.hypot(pos[0] - ref['pos'][0], pos[1] - ref['pos'][1]),
        'dz': pos[2] - ref['pos'][2],
        'drift_ekf': math.hypot(ned[0] - ref['ned'][0], ned[1] - ref['ned'][1]),
        'err': math.sqrt(er * er + ep * ep + ey * ey), 'err_roll': er, 'err_pitch': ep, 'err_yaw': ey,
        'gz_pitch': gz_pitch, 'att_r': st['att'][0], 'att_p': st['att'][1], 'att_y': st['att'][2],
        'fx': cur_force[0], 'fy': cur_force[1],
    }
    for i in range(9):
        row['ch%d' % (i + 1)] = s[i]
    rows.append(row)
    if row['err'] > ABORT_ATT_DEG:
        return '姿态误差 %.1f 度超过 %.0f 度' % (row['err'], ABORT_ATT_DEG)
    if row['drift_gz'] > ABORT_DRIFT_M:
        return '水平漂移 %.2f m 超过 %.0f m' % (row['drift_gz'], ABORT_DRIFT_M)
    if abs(row['dz']) > ABORT_DZ_M:
        return '高度偏差 %.2f m 超过 %.0f m' % (row['dz'], ABORT_DZ_M)
    return None


def run_phase(phase, secs, until=None):
    """采样 secs 秒；until() 为真时提前结束。返回中止原因，正常结束返回 None"""
    t_end = time.time() + secs
    while time.time() < t_end:
        pump(0.05)
        why = sample(phase)
        if why:
            return why
        if until is not None and until():
            return None
    return None



FRONT_SAT_PWM = 1980   # 前臂电机接近满油门
REAR_SAT_DEV = 480     # 后桨离 1500 的偏差接近满量程


def summarize():
    order = []
    for r in rows:
        if r['phase'] not in order:
            order.append(r['phase'])
    out = []
    for ph in order:
        rs = [r for r in rows if r['phase'] == ph]
        n = len(rs)

        def mx(k):
            return max(abs(r[k]) for r in rs)

        def rms(k):
            return math.sqrt(sum(r[k] ** 2 for r in rs) / n)
        front = [max(r['ch1'], r['ch2'], r['ch3'], r['ch4']) for r in rs]
        rear = [abs(r['ch5'] - 1500) for r in rs]
        out.append({
            'phase': ph, 'n': n, 'secs': round(rs[-1]['t'] - rs[0]['t'], 1),
            'drift_gz_max': mx('drift_gz'), 'drift_gz_rms': rms('drift_gz'), 'drift_ekf_max': mx('drift_ekf'),
            'dz_max': mx('dz'), 'err_max': mx('err'), 'err_rms': rms('err'),
            'roll_max': mx('err_roll'), 'pitch_max': mx('err_pitch'), 'yaw_max': mx('err_yaw'),
            'front_pwm_max': max(front), 'front_sat_frac': sum(f >= FRONT_SAT_PWM for f in front) / n,
            'rear_dev_max': max(rear), 'rear_sat_frac': sum(d >= REAR_SAT_DEV for d in rear) / n,
        })
    return out


def print_summary(summary):
    print('%-10s %5s %8s %8s %7s %7s %7s %6s %6s %6s %6s %6s' % (
        '阶段', '时长s', '漂移max', '漂移rms', '高度max', '姿态max', '姿态rms',
        '滚转', '俯仰', '偏航', '前臂max', '后桨max'))
    for s in summary:
        print('%-10s %5.1f %8.3f %8.3f %7.3f %7.2f %7.2f %6.2f %6.2f %6.2f %6d %6d' % (
            s['phase'], s['secs'], s['drift_gz_max'], s['drift_gz_rms'], s['dz_max'], s['err_max'], s['err_rms'],
            s['roll_max'], s['pitch_max'], s['yaw_max'], s['front_pwm_max'], s['rear_dev_max']))


def save(summary, abort):
    apm = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

    def git(*a):
        return subprocess.run(['git', '-C', apm] + list(a), capture_output=True, text=True).stdout.strip()
    d = os.path.expanduser('~/m22_sitl_results/%s_%s' % (time.strftime('%Y%m%d_%H%M%S'), args.tag))
    os.makedirs(d, exist_ok=True)
    if rows:
        with open(os.path.join(d, 'samples.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    # 本次飞行的 dataflash 日志（SITL 的工作目录就是当前目录）
    logs = sorted(glob.glob('logs/*.BIN'), key=os.path.getmtime)
    if logs:
        shutil.copy(logs[-1], os.path.join(d, 'flight.BIN'))
    meta = {'args': vars(args), 'abort': abort, 'git_head': git('rev-parse', '--short', 'HEAD'),
            'git_branch': git('branch', '--show-current'), 'git_dirty': bool(git('status', '--porcelain', '-uno')),
            'texts': sorted(set(texts)), 'summary': summary, 'after': after}
    with open(os.path.join(d, 'summary.json'), 'w') as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    print('结果目录:', d)



# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
# 1. 参数（run.sh 每次用 -w 清空 eeprom，所以每次都要设）
for n, v in (('RC8_OPTION', 221), ('RC9_OPTION', 222), ('TTLT_PIT_MAX', 90)):
    print('%s -> %s' % (n, setp(n, v)))
for kv in args.param:
    n, v = kv.split('=', 1)
    print('%s -> %s' % (n, setp(n, float(v))))
rc = {1: 1500, 2: 1500, 3: 1000, 4: 1500, 8: 1500, 9: 1000}
pump(3)

# 1b. 地面磁干扰学习（TTLT_MAGC_RUN），等结束
if args.magcal:
    texts.clear()
    print('TTLT_MAGC_RUN -> %s' % setp('TTLT_MAGC_RUN', 1))
    tw = time.time()
    while time.time() - tw < 120:
        pump(1)
        if any(('MagCal: done' in x) or ('MagCal: failed' in x) for x in texts):
            break
    for x in texts:
        if 'MagCal' in x:
            print('  ', x)
    if not any('MagCal: done' in x for x in texts):
        raise SystemExit('地面磁干扰学习没有成功')
    for n in ('TTLT_MC1_A_X', 'TTLT_MC1_A_Y', 'TTLT_MC1_A_Z', 'TTLT_MC1_B_X', 'TTLT_MC1_B_Y', 'TTLT_MC1_B_Z'):
        m.mav.param_request_read_send(m.target_system, m.target_component, n.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < 3:
            r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
            if r is not None and r.param_id.rstrip('\x00') == n:
                print('   %s = %.1f' % (n, r.param_value))
                break
    if abs(args.magc_scale - 1.0) > 1e-3:
        # 模拟学到的干扰和真实不一致：把三个磁力计学到的系数（A~D）都乘一个比例
        for i in (1, 2, 3):
            for ab in 'ABCD':
                for ax in 'XYZ':
                    n = 'TTLT_MC%d_%s_%s' % (i, ab, ax)
                    m.mav.param_request_read_send(m.target_system, m.target_component, n.encode(), -1)
                    t0 = time.time()
                    while time.time() - t0 < 3:
                        r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
                        if r is not None and r.param_id.rstrip('\x00') == n:
                            setp(n, r.param_value * args.magc_scale)
                            break
        print('学到的系数乘了 %.2f' % args.magc_scale)

# 2. 解锁（EKF 和 GPS 就绪前会失败，反复尝试）
TW = time.time()
while time.time() - TW < 240:
    pump(2)
    if st['gps'] < 3:
        continue
    setmode(MODE_LOITER)
    pump(1)
    texts.clear()
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    pump(4)
    if st['armed']:
        print('%.0fs 解锁成功' % (time.time() - TW))
        break
    print('%.0fs 解锁失败 %s' % (time.time() - TW, sorted(set(x for x in texts if 'Arm' in x))))
    pump(6)
if not st['armed']:
    raise SystemExit('没有解锁成功')

# 3. 起飞
T0 = time.time()
rc[3] = 1650
while st['alt'] < args.alt and time.time() - T0 < 40:
    pump(0.2)
rc[3] = 1500
pump(6)
print('悬停 高度=%.2f m' % st['alt'])

if args.gyro_bias:
    b = math.radians(args.gyro_bias)
    for i in (1, 2):
        for ax in 'XYZ':
            setp('SIM_GYR%d_BIAS_%s' % (i, ax), b)
    print('陀螺零偏 %.2f deg/s 已加到 IMU1/IMU2 三轴' % args.gyro_bias)

if args.yaw_spin:
    # 等 EKF 空中航向和磁场对准完成（开始三轴磁融合）后再转，最多等 20 s
    tw = time.time()
    while not any('in-flight yaw alignment complete' in x for x in texts) and time.time() - tw < 20:
        pump(0.5)
    yprev = st['att'][2]
    turned = 0.0
    rc[4] = 1650
    ts = time.time()
    while abs(turned) < args.yaw_spin and time.time() - ts < 60:
        pump(0.05)
        y = st['att'][2]
        turned += (y - yprev + 180.0) % 360.0 - 180.0
        yprev = y
    rc[4] = 1500
    pump(8)
    print('航向转了 %.0f 度，用时 %.0f s' % (turned, time.time() - ts))

pos0, q0 = gz_state()
ref.update({'t0': time.time(), 'pos': pos0, 'q': q0, 'ned': st['ned']})


def disturb(tag):
    for axis, fx, fy in (('x', args.force, 0.0), ('y', 0.0, args.force)):
        push(fx, fy, args.force_time)
        cur_force[:] = [fx, fy]
        why = run_phase('f%s_%s' % (tag, axis), args.force_time)
        cur_force[:] = [0.0, 0.0]
        if why:
            return why
        why = run_phase('r%s_%s' % (tag, axis), 8.0)
        if why:
            return why
    return None


def stick_test(suffix=''):
    # AltHold 下打杆 1.5 s：先俯仰杆前推（PWM 减小），再滚转杆右打。AltHold 不刹车，
    # 每次回中后马上切回 Loiter 刹住，停 8 s。看 sp_on/sr_on 段的位移方向和高度
    for name, ch, d in (('sp', 2, -args.stick), ('sr', 1, args.stick)):
        setmode(MODE_ALTHOLD)
        pump(1)
        try:
            rc[ch] = 1500 + d
            why = run_phase('%s_on%s' % (name, suffix), 1.5)
        finally:
            rc[ch] = 1500
        setmode(MODE_LOITER)
        if why:
            return why
        why = run_phase('%s_off%s' % (name, suffix), 8.0)
        if why:
            return why
    return None


def tilt_to(phase, target):
    ack = cmd_tilt(target, args.rate)
    if ack != 0:
        return '变姿指令被拒绝 ACK=%s' % ack
    t_cmd = time.time()
    why = run_phase(phase, abs(target - st['nv'].get('PitOff', 0.0)) / args.rate + 10.0,
                    until=lambda: time.time() - t_cmd > 1.0 and abs(st['nv'].get('PitOff', 0.0) - target) < 0.05)
    if why is None and abs(st['nv'].get('PitOff', 0.0) - target) > 0.5:
        why = '变姿没有到位 PitOff=%.2f 目标=%.1f' % (st['nv'].get('PitOff', 0.0), target)
    return why


def sequence():
    tgt = args.target
    steps = [lambda: run_phase('hover0', args.hover)]
    if args.force:
        steps.append(lambda: disturb('0'))
    if args.stick:
        steps.append(stick_test)
    for c in range(1, args.cycles + 1):
        # 第 1 次往返的阶段名保持原样，和以前的结果可比；之后加 _2、_3 后缀
        sfx = '' if c == 1 else '_%d' % c
        steps.append(lambda sfx=sfx: tilt_to('up' + sfx, tgt))
        steps.append(lambda sfx=sfx: run_phase('hold%.0f%s' % (tgt, sfx), args.hold))
        if args.force and c == 1:
            steps.append(lambda: disturb('%.0f' % tgt))
        if args.stick_at_target:
            steps.append(lambda sfx=sfx: stick_test('_target' + sfx))
        steps.append(lambda sfx=sfx: tilt_to('down' + sfx, 0.0))
        steps.append(lambda sfx=sfx: run_phase('hover0_end' + sfx, 8.0))
    for s in steps:
        why = s()
        if why:
            return why
    return None


try:
    abort = None
    try:
        abort = sequence()
    except KeyboardInterrupt:
        abort = '手动中断'
    if abort:
        print('中止:', abort)
        cmd_tilt(0.0, 20.0)
        pump(5)

    # 4. 降落
    setmode(MODE_LAND)
    tl = time.time()
    while st['armed'] and time.time() - tl < 60:
        pump(0.5)
    if st['armed']:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0)
        pump(2)
finally:
    release_rc_overrides()
pump(1)

# 上锁后读回磁力计零偏（TTLT_MAGB_SAVE=1 时固件会在上锁时更新），以及固件发的 Tilt 消息
after = {}
for n in ('COMPASS_OFS_X', 'COMPASS_OFS_Y', 'COMPASS_OFS_Z'):
    m.mav.param_request_read_send(m.target_system, m.target_component, n.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < 3:
        r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if r is not None and r.param_id.rstrip('\x00') == n:
            after[n] = round(r.param_value, 1)
            break
print('上锁后', after)
for x in sorted(set(texts)):
    if 'Tilt' in x:
        print('  消息:', x)

summary = summarize()
print_summary(summary)
print('结果:', '中止 - ' + abort if abort else '完成')
save(summary, abort)
