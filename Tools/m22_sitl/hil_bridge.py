#!/usr/bin/env python3
"""
M22 半实物仿真桥接：Gazebo + SITL 照常闭环飞行，真实的关节电机和电调经 X25 跟着动。

  SITL --vcan0（瓴控，Gazebo 模拟电机照常回复）--> 本程序 --以太网组播 239.65.82.1--> X25 CAN2 --> 4 个瓴控关节电机
  SITL <-vcan1（DroneCAN 电调指令）--> 本程序 <--以太网组播 239.65.82.0--> X25 本机（AP_Periph）--> PWM/DShot
  （X25 的 CAN1 跑 DroneCAN，物理口接电源计。关节改回 CAN1 时用 --lk-bus 1，并改 X25 参数，见 README）

X25 刷 CUAV-X25-EVO-M22HIL 固件（AP_Periph），组播包格式和 ArduPilot SITL / AP_Networking_CAN 一样：
  uint16 magic 0x2934, uint16 crc(CCITT, 从 flags 开始), uint16 flags, uint32 id（含 EFF/RTR/ERR 位）, data

关节（跟随模式）：
  - 只转发 SITL 发出的 0xA4 位置指令（vcan0 上 d[1]==0 的 0xA4；Gazebo 模拟电机的回复 d[1] 是温度 30，不会混淆），
    其他瓴控命令一律不转发（不会把 0x19 写 Flash、0x95 设零、0x80/0x81 关机送到真电机）
  - 真电机上电后多圈角度不确定：本程序先读真电机的多圈角度（0x92），按 AP_LKJoint 同样的规则
    （臂角在 ±180° 内）定整圈，再把 SITL 的指令换成真电机的目标；整圈没定之前不发位置指令
  - 指令先按 --sign/--offset 换到真机方向和零位，再按 --lim 限幅，速度按 --max-speed 限幅
  - 真电机的回复不送回 SITL（仿真用的仍是 Gazebo 的模拟电机），只用来显示和写 CSV
电调：vcan1 和电调那一路组播双向原样转发（DroneCAN）。程序退出后 X25 收不到指令，200 ms 后电调停转。

用法（mech 容器，先建好 vcan0/vcan1，SITL 加载 gazebo-m22-hil.parm）：
  /usr/bin/python3 Tools/m22_sitl/hil_bridge.py --iface-ip 192.168.144.100 --x25-ip 192.168.144.25 --log hil.csv
  不接 X25 时看会发什么：加 --dry-run
"""
import argparse
import select
import socket
import struct
import time

MCAST_PORT = 57732
MCAST_MAGIC = 0x2934
MCAST_GROUP = "239.65.82.%d"
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_FRAME = struct.Struct("=IB3x8s")    # struct can_frame

LK_ID_BASE = 0x140
LK_POS_SPEED = 0xA4
LK_STATE1 = 0x9A
LK_STATE2 = 0x9C
LK_MULTI = 0x92
LK_ENABLE = 0x88
LK_REPLY_STATE2 = (LK_STATE2, 0xA1, 0xA2, 0xA3, LK_POS_SPEED, 0xA5, 0xA6, 0xA7, 0xA8)
STATE_OFF = 2
STATE_ON = 3


def crc16_ccitt(buf, crc=0xFFFF):
    for b in buf:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def mcast_pack(can_id, data):
    body = struct.pack("<HI", 0, can_id) + bytes(data)
    return struct.pack("<HH", MCAST_MAGIC, crc16_ccitt(body)) + body


def mcast_unpack(pkt):
    if len(pkt) < 10:
        return None
    magic, crc = struct.unpack_from("<HH", pkt, 0)
    if magic != MCAST_MAGIC or crc != crc16_ccitt(pkt[4:]):
        return None
    flags, can_id = struct.unpack_from("<HI", pkt, 4)
    if flags != 0:          # CAN FD 等不处理
        return None
    return can_id, pkt[10:]


def wrap_180(a):
    return (a + 180.0) % 360.0 - 180.0


def parse_map(text, conv):
    out = {}
    if text:
        for item in text.split(","):
            k, v = item.split(":")
            out[int(k)] = conv(v)
    return out


class Joint:
    def __init__(self, node, ratio, sign, offset, lim):
        self.node = node
        self.ratio = ratio
        self.sign = sign
        self.offset = offset
        self.lim = lim
        self.multi_deg = None       # 真电机输出端多圈角（度）
        self.turns = None           # 整圈修正，同 AP_LKJoint::update_turns
        self.real_deg = None        # 真电机臂角
        self.state = None
        self.err = 0
        self.temp = None
        self.iq = 0
        self.last_rx = 0.0
        self.cmd_sim_deg = None     # SITL 指令的臂角（仿真坐标）
        self.cmd_real_deg = None    # 发给真电机的臂角
        self.tx = 0
        self.held = 0               # 因整圈未定或电机未开而没转发的指令数
        self.resets = 0

    def update_turns(self):
        if self.turns is None:
            self.turns = int(round((self.multi_deg - wrap_180(self.multi_deg)) / 360.0))
        self.real_deg = self.multi_deg - 360.0 * self.turns
        if abs(self.real_deg) > 200.0:
            # 电机单独重启过，重新定整圈
            self.turns = int(round((self.multi_deg - wrap_180(self.multi_deg)) / 360.0))
            self.real_deg = self.multi_deg - 360.0 * self.turns
            self.resets += 1


class Bridge:
    def __init__(self, a):
        self.a = a
        self.joints = {}
        sign = parse_map(a.sign, float)
        offset = parse_map(a.offset, float)
        lim = parse_map(a.lim, float)
        for n in [int(x) for x in a.nodes.split(",")]:
            self.joints[n] = Joint(n, a.ratio, sign.get(n, 1.0), offset.get(n, 0.0), lim.get(n, 90.0))
        self.lk_can = self.open_can(a.lk_if) if not a.no_lk else None
        self.esc_can = self.open_can(a.esc_if) if not a.no_esc else None
        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
        self.tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        if a.iface_ip:
            self.tx_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(a.iface_ip))
            self.tx_sock.bind((a.iface_ip, 0))
        else:
            self.tx_sock.bind(("0.0.0.0", 0))
        self.tx_port = self.tx_sock.getsockname()[1]
        self.rx = {}
        self.lk_bus = a.lk_bus - 1          # 组播 239.65.82.N 的 N = X25 的 CAN 口号 - 1
        self.esc_bus = 1 - self.lk_bus
        for bus in ((self.lk_bus,) if not a.no_lk else ()) + ((self.esc_bus,) if not a.no_esc else ()):
            self.rx[bus] = self.open_mcast_rx(bus)
        self.esc_up = 0
        self.esc_down = 0
        self.log = None
        if a.log:
            self.log = open(a.log, "w")
            self.log.write("t,node,cmd_sim_deg,cmd_real_deg,real_deg,err_deg,temp,iq,state,err\n")
        self.t0 = time.time()
        self.last_log = {}

    @staticmethod
    def open_can(ifname):
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.bind((ifname,))
        s.setblocking(False)
        return s

    def open_mcast_rx(self, bus):
        group = MCAST_GROUP % bus
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((group, MCAST_PORT))
        iface = socket.inet_aton(self.a.iface_ip) if self.a.iface_ip else struct.pack("=I", socket.INADDR_ANY)
        s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(group) + iface)
        s.setblocking(False)
        return s

    def is_own(self, src):
        return src[1] == self.tx_port and (not self.a.iface_ip or src[0] == self.a.iface_ip)

    def send_mcast(self, bus, can_id, data):
        if self.a.dry_run:
            return
        self.tx_sock.sendto(mcast_pack(can_id, data), (MCAST_GROUP % bus, MCAST_PORT))

    def send_lk(self, node, data):
        self.send_mcast(self.lk_bus, LK_ID_BASE + node, data)

    # ---------------- 关节 ----------------
    def on_sim_lk(self, can_id, d):
        """vcan0 上的帧：只取 SITL 发的 0xA4 位置指令"""
        if can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG) or len(d) != 8:
            return
        node = can_id - LK_ID_BASE
        j = self.joints.get(node)
        if j is None or d[0] != LK_POS_SPEED or d[1] != 0:
            return
        spd_motor, tgt = struct.unpack_from("<Hi", d, 2)
        j.cmd_sim_deg = wrap_180(tgt * 0.01 / j.ratio)
        deg = j.sign * j.cmd_sim_deg + j.offset
        deg = max(-j.lim, min(j.lim, deg))
        j.cmd_real_deg = deg
        if j.turns is None or j.state != STATE_ON:
            j.held += 1
            return
        spd = min(spd_motor, int(self.a.max_speed * j.ratio))
        tgt_real = int(round((deg + 360.0 * j.turns) * j.ratio * 100.0))
        self.send_lk(node, struct.pack("<BBHi", LK_POS_SPEED, 0, max(1, spd), tgt_real))
        j.tx += 1

    def on_real_lk(self, can_id, d):
        """X25 转来的真电机回复"""
        if can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG) or len(d) != 8:
            return
        node = can_id - LK_ID_BASE
        j = self.joints.get(node)
        if j is None:
            return
        if d[0] == LK_POS_SPEED and d[1] == 0:
            return      # 自己发的指令被转回来（回复的 d[1] 是温度）
        j.last_rx = time.time()
        if d[0] in (LK_STATE1, 0x9B):
            j.temp = struct.unpack_from("<b", d, 1)[0]
            j.state = d[6] >> 4
            j.err = ((d[6] & 0x0F) << 8) | d[7]
        elif d[0] in LK_REPLY_STATE2:
            j.temp = struct.unpack_from("<b", d, 1)[0]
            j.iq = struct.unpack_from("<h", d, 2)[0]
            enc = struct.unpack_from("<H", d, 6)[0]
            if j.multi_deg is not None:
                enc_out = enc * 360.0 / 65536.0
                j.multi_deg += wrap_180(enc_out - (j.multi_deg % 360.0))
                j.update_turns()
            self.write_log(j)
        elif d[0] == LK_MULTI:
            raw = int.from_bytes(bytes(d[1:8]), "little", signed=True)
            j.multi_deg = raw * 0.01 / j.ratio
            j.update_turns()

    def poll_real(self, now):
        """周期查询真电机：多圈角 20 Hz，状态 5 Hz；电机 OFF 时发开启（1 Hz）"""
        for j in self.joints.values():
            if now - getattr(j, "q_multi", 0) >= 0.05:
                j.q_multi = now
                self.send_lk(j.node, bytes([LK_MULTI, 0, 0, 0, 0, 0, 0, 0]))
            if now - getattr(j, "q_state", 0) >= 0.2:
                j.q_state = now
                self.send_lk(j.node, bytes([LK_STATE1, 0, 0, 0, 0, 0, 0, 0]))
            if (not self.a.no_enable and j.state == STATE_OFF and
                    now - getattr(j, "q_enable", 0) >= 1.0):
                j.q_enable = now
                self.send_lk(j.node, bytes([LK_ENABLE, 0, 0, 0, 0, 0, 0, 0]))

    def write_log(self, j):
        if self.log is None or j.real_deg is None or j.cmd_real_deg is None:
            return
        t = time.time() - self.t0
        if t - self.last_log.get(j.node, -1) < 0.02:     # 每个关节 50 Hz
            return
        self.last_log[j.node] = t
        self.log.write("%.3f,%d,%.3f,%.3f,%.3f,%.3f,%s,%d,%s,%d\n" % (
            t, j.node, j.cmd_sim_deg, j.cmd_real_deg, j.real_deg, j.real_deg - j.cmd_real_deg,
            j.temp, j.iq, j.state, j.err))

    # ---------------- 主循环 ----------------
    def run(self):
        socks = [s for s in (self.lk_can, self.esc_can) if s is not None] + list(self.rx.values())
        last_print = 0.0
        while True:
            r, _, _ = select.select(socks, [], [], 0.01)
            for s in r:
                if s is self.lk_can or s is self.esc_can:
                    while True:
                        try:
                            raw = s.recv(16)
                        except BlockingIOError:
                            break
                        can_id, dlc, data = CAN_FRAME.unpack(raw)
                        data = data[:dlc]
                        if s is self.lk_can:
                            self.on_sim_lk(can_id, data)
                        else:
                            self.send_mcast(self.esc_bus, can_id, data)
                            self.esc_up += 1
                    continue
                bus = [b for b, rs in self.rx.items() if rs is s][0]
                while True:
                    try:
                        pkt, src = s.recvfrom(256)
                    except BlockingIOError:
                        break
                    if self.is_own(src):
                        continue
                    if self.a.x25_ip and src[0] != self.a.x25_ip:
                        continue
                    f = mcast_unpack(pkt)
                    if f is None:
                        continue
                    can_id, data = f
                    if bus == self.lk_bus:
                        self.on_real_lk(can_id, data)
                    elif self.esc_can is not None:
                        self.esc_can.send(CAN_FRAME.pack(can_id, len(data), bytes(data).ljust(8, b"\0")))
                        self.esc_down += 1
            now = time.time()
            if self.lk_can is not None:
                self.poll_real(now)
            if now - last_print >= 1.0:
                last_print = now
                self.print_status(now)

    def print_status(self, now):
        parts = []
        for j in self.joints.values():
            online = (now - j.last_rx) < 0.3
            if not online:
                parts.append("J%d 离线" % j.node)
                continue
            st = {STATE_ON: "ON", STATE_OFF: "OFF"}.get(j.state, str(j.state))
            cmd = "%.1f" % j.cmd_real_deg if j.cmd_real_deg is not None else "-"
            real = "%.1f" % j.real_deg if j.real_deg is not None else "-"
            parts.append("J%d %s 指令%s 实际%s %s°C 圈%s%s" % (
                j.node, st, cmd, real, j.temp, j.turns,
                (" 未转发%d" % j.held) if j.held and j.tx == 0 else ""))
        esc = "电调 上%d 下%d" % (self.esc_up, self.esc_down) if self.esc_can is not None else ""
        print("[%6.1fs] %s | %s%s" % (now - self.t0, " | ".join(parts), esc,
                                      " (dry-run，不发给 X25)" if self.a.dry_run else ""), flush=True)
        if self.log:
            self.log.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface-ip", default="", help="接 X25 的 mech 网口 IP（当前 enp3s0 为 192.168.144.100）")
    ap.add_argument("--x25-ip", default="", help="只接收这个地址发来的包（X25 默认 192.168.144.25）")
    ap.add_argument("--lk-if", default="vcan0")
    ap.add_argument("--lk-bus", type=int, choices=(1, 2), default=2,
                    help="关节电机接在 X25 的哪个 CAN 口（默认 2；电调指令走另一个口）")
    ap.add_argument("--esc-if", default="vcan1")
    ap.add_argument("--nodes", default="1,2,3,4", help="瓴控节点：1 右 pitch、2 左 pitch、3 右 roll、4 左 roll")
    ap.add_argument("--ratio", type=float, default=10.0, help="关节电机减速比（同 LKJ_RATIO）")
    ap.add_argument("--sign", default="", help="真机方向和仿真相反的节点，如 2:-1")
    ap.add_argument("--offset", default="", help="真机零位修正（度，加在臂角上），如 1:1.5,3:-0.8")
    ap.add_argument("--lim", default="1:100,2:100,3:60,4:60", help="真机臂角限幅（度）")
    ap.add_argument("--max-speed", type=float, default=360.0, help="真机臂角速度上限（度/秒）")
    ap.add_argument("--no-enable", action="store_true", help="真电机 OFF 时不自动发开启（0x88）")
    ap.add_argument("--no-lk", action="store_true", help="不转关节")
    ap.add_argument("--no-esc", action="store_true", help="不转电调")
    ap.add_argument("--dry-run", action="store_true", help="不往网络发，只显示")
    ap.add_argument("--log", default="", help="真电机跟踪数据写到这个 CSV")
    a = ap.parse_args()
    b = Bridge(a)
    print("桥接开始：关节 %s（X25 CAN%d），电调 %s，组播网口 %s，X25 %s" % (
        "关" if a.no_lk else a.lk_if, a.lk_bus, "关" if a.no_esc else a.esc_if,
        a.iface_ip or "默认", a.x25_ip or "任意"), flush=True)
    try:
        b.run()
    except KeyboardInterrupt:
        print("退出：不再转发，X25 的电调 200 ms 后停转")


if __name__ == "__main__":
    main()
