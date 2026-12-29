#!/usr/bin/env python3
"""Lightweight pure-Python VRPN (Motive ENU m) -> ArduPilot MAVLink2 bridge.

Reads vrpn_Tracker Pos_Quat and Velocity for a named rigid body over VRPN 07.x TCP,
converts ENU/FLU -> NED/FRD (matching vrpn_mavros + MAVROS conventions),
and streams VISION_POSITION_ESTIMATE + VISION_SPEED_ESTIMATE (+ SET_GPS_GLOBAL_ORIGIN)
to ArduPilot over dedicated Ethernet MAVLink2 UDP port (default 14552).
"""
import argparse
import json
import math
import os
import select
import signal
import socket
import struct
import sys
import time
import numpy as np
from pymavlink import mavutil

# Force MAVLink2
os.environ["MAVLINK20"] = "1"

T_NED_ENU = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]], dtype=np.float64)
T_FLU_FRD = np.array([[1.0, 0.0, 0.0],
                      [0.0, -1.0, 0.0],
                      [0.0, 0.0, -1.0]], dtype=np.float64)

COV21_NAN = [float("nan")] + [0.0] * 20
COV9_NAN  = [float("nan")] + [0.0] * 8

RUNNING = True

def _on_sig(signum, frame):
    global RUNNING
    RUNNING = False

signal.signal(signal.SIGTERM, _on_sig)
signal.signal(signal.SIGINT, _on_sig)

def vrpn_align8(n: int) -> int:
    return (n + 7) & ~7

def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        c = sock.recv(n - len(buf))
        if not c:
            raise EOFError("VRPN TCP closed")
        buf.extend(c)
    return bytes(buf)

def enu_flu_quat_to_ned_frd_pose(qx: float, qy: float, qz: float, qw: float):
    """Convert VRPN ENU/FLU quaternion to Scheme-A virtual-frame horizontal yaw (singularity-free at ±90 deg pitch).

    Under M22 Scheme A pitch morphing, R_nf = R_ned_virt @ Ry(theta_morph).
    Because body +Y (right wing / pitch axis) is invariant under Ry(theta_morph),
    extracting heading from column 1 (y_ned = R_nf[:, 1]) gives exact virtual-frame yaw
    with zero gimbal lock across theta_morph in [-180, +180] deg.
    We send (roll=0, pitch=0, yaw=yaw_virt) to VISION_POSITION_ESTIMATE so ArduPilot
    NavEKF3_core::writeExtNavData()'s internal quat.to_euler() also never hits gimbal lock.
    """
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if not math.isfinite(norm) or norm < 0.5:
        return None
    qx /= norm; qy /= norm; qz /= norm; qw /= norm
    xx, yy, zz = qx*qx, qy*qy, qz*qz
    xy, xz, yz = qx*qy, qx*qz, qy*qz
    wx, wy, wz = qw*qx, qw*qy, qw*qz
    R_ef = np.array([
        [1.0 - 2.0*(yy + zz), 2.0*(xy - wz),       2.0*(xz + wy)],
        [2.0*(xy + wz),       1.0 - 2.0*(xx + zz), 2.0*(yz - wx)],
        [2.0*(xz - wy),       2.0*(yz + wx),       1.0 - 2.0*(xx + yy)],
    ], dtype=np.float64)
    R_nf = T_NED_ENU @ R_ef @ T_FLU_FRD

    # Singularity-free virtual-frame yaw from body +Y axis (column 1)
    y_horiz = math.hypot(R_nf[0, 1], R_nf[1, 1])
    if y_horiz > 0.25:
        yaw = math.atan2(-R_nf[0, 1], R_nf[1, 1])
    else:
        # Only reachable if aircraft rolls ~90 deg onto wingtip
        yaw = math.atan2(R_nf[1, 0], R_nf[0, 0])

    # Unwrapped physical pitch (-180..+180 deg) around +Y and virtual roll for diagnostics
    cy, sy = math.cos(yaw), math.sin(yaw)
    x_fwd_horiz = R_nf[0, 0] * cy + R_nf[1, 0] * sy
    phys_pitch = math.atan2(-R_nf[2, 0], x_fwd_horiz)
    virt_roll  = math.atan2(R_nf[2, 1], y_horiz)

    if not (math.isfinite(yaw) and math.isfinite(phys_pitch) and math.isfinite(virt_roll)):
        return None
    return 0.0, 0.0, yaw, virt_roll, phys_pitch, R_nf


def rot_to_quat_wxyz(R: np.ndarray):
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    n = math.sqrt(sum(c * c for c in q))
    return [float(c / n) for c in q]

class VrpnClient:
    def __init__(self, host: str, port: int, tracker: str):
        self.host = host
        self.port = port
        self.tracker = tracker
        self.sock = None
        self.buf = bytearray()
        self.senders = {}
        self.types = {}
        self.tracker_sid = None
        self.pos_tid = None
        self.vel_tid = None
        self.last_rx = 0.0      # monotonic time of the last bytes received
        self.last_pose = 0.0    # monotonic time of the last pose of the tracker

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None
        self.buf.clear()
        self.senders.clear()
        self.types.clear()
        self.tracker_sid = None
        self.pos_tid = None
        self.vel_tid = None

    def connect(self):
        self.close()
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(1.5)
        s.connect((self.host, self.port))
        cookie = recv_exact(s, 24)
        if not cookie.startswith(b"vrpn:"):
            s.close()
            raise RuntimeError(f"Bad VRPN cookie: {cookie!r}")
        s.sendall(cookie)
        s.setblocking(False)
        self.sock = s
        self.last_rx = self.last_pose = time.monotonic()
        print(f"[VRPN] Connected {self.host}:{self.port} ({cookie[:16].decode('ascii','ignore')})", flush=True)

    def poll(self):
        """Non-blocking read & parse all pending VRPN messages. Returns (latest_pos, latest_vel)."""
        latest_pos = None
        latest_vel = None
        if self.sock is None:
            return None, None
        while True:
            try:
                chunk = self.sock.recv(65536)
            except BlockingIOError:
                break
            if not chunk:
                raise EOFError("VRPN peer disconnected")
            self.buf.extend(chunk)
            self.last_rx = time.monotonic()

        while len(self.buf) >= 24:
            tot = struct.unpack("!i", self.buf[:4])[0]
            if tot < 24 or tot > 1024 * 1024:
                raise RuntimeError(f"Corrupt VRPN packet length: {tot}")
            need = vrpn_align8(tot)
            if len(self.buf) < need:
                break
            raw = bytes(self.buf[:tot])
            del self.buf[:need]

            _, sec, usec, sid, tid, _seq = struct.unpack("!iiiiii", raw[:24])
            body = raw[24:]
            if tid == -1 and len(body) >= 4:
                slen = struct.unpack("!i", body[:4])[0]
                name = body[4:4+slen].rstrip(b"\x00").decode("ascii", "ignore")
                self.senders[sid] = name
                if name == self.tracker:
                    self.tracker_sid = sid
                    print(f"[VRPN] Found tracker '{name}' -> sid={sid}", flush=True)
            elif tid == -2 and len(body) >= 4:
                slen = struct.unpack("!i", body[:4])[0]
                name = body[4:4+slen].rstrip(b"\x00").decode("ascii", "ignore")
                self.types[sid] = name
                if "Pos_Quat" in name:
                    self.pos_tid = sid
                elif "Velocity" in name:
                    self.vel_tid = sid
            elif self.tracker_sid is not None and sid == self.tracker_sid:
                if tid == self.pos_tid and len(body) >= 64:
                    sensor, _ = struct.unpack("!ii", body[:8])
                    if sensor == 0:
                        vals = struct.unpack("!7d", body[8:64])
                        latest_pos = (sec + usec * 1e-6, vals[:3], vals[3:])
                        self.last_pose = time.monotonic()
                elif tid == self.vel_tid and len(body) >= 72:
                    sensor, _ = struct.unpack("!ii", body[:8])
                    if sensor == 0:
                        vals = struct.unpack("!8d", body[8:72])
                        latest_vel = (sec + usec * 1e-6, vals[:3])
        return latest_pos, latest_vel

    def dead_reason(self, silent_s, no_pose_s):
        """A half-open TCP connection gives no error, it only goes quiet. Return why to reconnect, or None."""
        now = time.monotonic()
        if now - self.last_rx > silent_s:
            return f"no data for {now - self.last_rx:.1f}s"
        if now - self.last_pose > no_pose_s:
            return f"no '{self.tracker}' pose for {now - self.last_pose:.1f}s"
        return None

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vrpn-host", default="192.168.3.167")
    ap.add_argument("--vrpn-port", type=int, default=3883)
    ap.add_argument("--tracker", default="m22")
    ap.add_argument("--mav-url", default="udpin:0.0.0.0:14552")
    ap.add_argument("--rate-hz", type=float, default=50.0)
    ap.add_argument("--silent-s", type=float, default=1.0, help="reconnect after this long without any VRPN data")
    ap.add_argument("--no-pose-s", type=float, default=5.0, help="reconnect after this long without a pose of the tracker")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--enable-vel", type=int, default=1)
    ap.add_argument("--origin-lat", type=int, default=312304000)
    ap.add_argument("--origin-lon", type=int, default=1214737000)
    ap.add_argument("--origin-alt", type=int, default=0)
    ap.add_argument("--status-file", default="/tmp/m22_vrpn_status.json")
    ap.add_argument("--frame-mode", choices=["virtual", "body"], default="virtual")
    args = ap.parse_args()
    cov_pose_body = [0.0] * 21
    cov_pose_body[0] = cov_pose_body[6] = cov_pose_body[11] = (0.02 * 0.02) / 3.0
    cov_pose_body[15] = cov_pose_body[18] = cov_pose_body[20] = (0.05 * 0.05) / 3.0
    cov_vel_body = [0.0] * 21
    cov_vel_body[0] = cov_vel_body[6] = cov_vel_body[11] = 0.05 * 0.05
    cov_vel_nan = [float("nan")] * 21
    fcu_frame_mode = None
    fcu_frame_rx_t = 0.0
    fcu_armed = False
    fcu_frame_armed_latched = False
    last_frm_warn = 0.0
    last_tx_usec = 0
    latest_R_nf = np.eye(3, dtype=np.float64)
    latest_vel_ned_vec = None
    latest_vel_rx_t = 0.0

    mav = mavutil.mavlink_connection(args.mav_url, source_system=253, source_component=197)
    # The FCU uses a new UDP source port after every reboot, and udpin sends to every address it has ever seen.
    # An old port can be in use by another FCU channel by then, so the FCU would get each pose several times
    # (seen 3x on 2026-12-23/24, together with a 400 -> 381 Hz main loop). Forget addresses silent for this long.
    mav.timeout = 3.0
    vrpn = VrpnClient(args.vrpn_host, args.vrpn_port, args.tracker)

    fcu_seen = False
    origin_ack = False
    last_origin_send = 0.0
    last_time_send = 0.0
    last_fcu_hb = 0.0
    last_boot_ms = None

    send_period = 1.0 / max(1.0, args.rate_hz)
    last_pos_send = 0.0
    last_vel_send = 0.0

    last_raw_pose = None
    frozen_since = None
    stale_dropped = False
    reset_counter = 0
    next_connect = 0.0
    connect_err = None
    reconnects = 0

    vrpn_pos_cnt = 0
    mav_pos_cnt = 0
    mav_vel_cnt = 0
    rate_t0 = time.monotonic()
    vrpn_hz = 0.0
    mav_pos_hz = 0.0
    mav_vel_hz = 0.0

    latest_enu = None
    latest_ned = None
    latest_euler_deg = None
    latest_vel_ned = None
    fcu_att_deg = None
    fcu_lpos = None
    fcu_ekf_flags = None
    last_status_write = 0.0

    print(f"[BRIDGE] Starting VRPN {args.vrpn_host}:{args.vrpn_port}/{args.tracker} -> MAVLink2 {args.mav_url} @ {args.rate_hz:.0f} Hz", flush=True)

    while RUNNING:
        now = time.monotonic()
        if vrpn.sock is None and now >= next_connect:
            try:
                vrpn.connect()
                connect_err = None
            except Exception as e:
                vrpn.close()
                if str(e) != connect_err:   # one line per cause, not one per second
                    connect_err = str(e)
                    print(f"[VRPN] Connect error: {e}; retrying every 1s...", flush=True)
                next_connect = time.monotonic() + 1.0
            now = time.monotonic()

        # Poll MAVLink socket non-blocking
        while True:
            msg = mav.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != 1:
                continue
            mt = msg.get_type()
            if mt == "HEARTBEAT" and msg.get_srcComponent() == 1:
                if not fcu_seen or (now - last_fcu_hb > 3.0):
                    origin_ack = False
                    fcu_frame_mode = None
                    fcu_frame_rx_t = 0.0
                    fcu_frame_armed_latched = False
                armed_now = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if not armed_now:
                    fcu_frame_armed_latched = False
                elif fcu_frame_mode == 1 and fcu_frame_rx_t > 0.0:
                    fcu_frame_armed_latched = True
                fcu_armed = armed_now
                fcu_seen = True
                last_fcu_hb = now
            elif mt == "GPS_GLOBAL_ORIGIN":
                origin_ack = True
            elif mt == "NAMED_VALUE_FLOAT" and msg.get_srcComponent() == 1:
                nm = msg.name.rstrip("\x00") if isinstance(msg.name, str) else msg.name.decode(errors="ignore").rstrip("\x00")
                if nm == "M22Frm" and math.isfinite(msg.value):
                    fcu_frame_mode = 1 if msg.value >= 0.5 else 0
                    fcu_frame_rx_t = now
                    if fcu_armed and fcu_frame_mode == 1:
                        fcu_frame_armed_latched = True
                    elif fcu_frame_mode == 0:
                        fcu_frame_armed_latched = False
            elif mt == "ATTITUDE":
                if last_boot_ms is not None and msg.time_boot_ms + 5000 < last_boot_ms:
                    origin_ack = False
                    fcu_frame_mode = None
                    fcu_frame_rx_t = 0.0
                    fcu_frame_armed_latched = False
                last_boot_ms = msg.time_boot_ms
                fcu_att_deg = (
                    round(math.degrees(msg.roll), 2),
                    round(math.degrees(msg.pitch), 2),
                    round(math.degrees(msg.yaw), 2),
                )
            elif mt == "LOCAL_POSITION_NED":
                fcu_lpos = (
                    round(msg.x, 4), round(msg.y, 4), round(msg.z, 4),
                    round(msg.vx, 3), round(msg.vy, 3), round(msg.vz, 3),
                )
            elif mt == "EKF_STATUS_REPORT":
                fcu_ekf_flags = {
                    "flags": int(msg.flags),
                    "vel_var": round(msg.velocity_variance, 4),
                    "pos_h_var": round(msg.pos_horiz_variance, 4),
                    "pos_v_var": round(msg.pos_vert_variance, 4),
                    "comp_var": round(msg.compass_variance, 4),
                }

        # Send EKF origin if FCU seen and not yet acked
        if fcu_seen and not origin_ack and (now - last_origin_send > 1.5):
            mav.mav.set_gps_global_origin_send(
                1, args.origin_lat, args.origin_lon, args.origin_alt, int(time.time() * 1e6)
            )
            last_origin_send = now

        # Poll VRPN socket with short select
        pos_pkt = vel_pkt = None
        if vrpn.sock is None:
            time.sleep(0.02)
        else:
            try:
                rlist, _, _ = select.select([vrpn.sock], [], [], 0.005)
                if rlist:
                    pos_pkt, vel_pkt = vrpn.poll()
                err = vrpn.dead_reason(args.silent_s, args.no_pose_s)
            except Exception as e:
                err = f"read error: {e}"
            if err is not None:
                print(f"[VRPN] {time.strftime('%F %T')} {err}; reconnecting...", flush=True)
                vrpn.close()
                stale_dropped = True
                latest_vel_ned_vec = None
                latest_vel_rx_t = 0.0
                reconnects += 1
                next_connect = time.monotonic() + 0.2
                pos_pkt = vel_pkt = None

        if pos_pkt is not None:
            vrpn_pos_cnt += 1
            _, (ex, ey, ez), (qx, qy, qz, qw) = pos_pkt
            raw_tuple = (ex, ey, ez, qx, qy, qz, qw)
            if all(math.isfinite(v) for v in raw_tuple):
                if last_raw_pose == raw_tuple:
                    if frozen_since is None:
                        frozen_since = now
                    is_frozen = (now - frozen_since) > 0.15
                else:
                    last_raw_pose = raw_tuple
                    frozen_since = None
                    is_frozen = False

                if is_frozen:
                    stale_dropped = True
                    latest_vel_ned_vec = None
                    latest_vel_rx_t = 0.0
                else:
                    pose = enu_flu_quat_to_ned_frd_pose(qx, qy, qz, qw)
                    if pose is not None:
                        roll, pitch, yaw, virt_roll, phys_pitch, R_nf = pose
                        latest_R_nf = R_nf
                        xn = ey * args.scale
                        yn = ex * args.scale
                        zn = -ez * args.scale
                        latest_enu = (round(ex, 4), round(ey, 4), round(ez, 4))
                        latest_ned = (round(xn, 4), round(yn, 4), round(zn, 4))
                        latest_euler_deg = (
                            round(math.degrees(virt_roll), 2),
                            round(math.degrees(phys_pitch), 2),
                            round(math.degrees(yaw), 2),
                        )
                        if stale_dropped:
                            reset_counter = (reset_counter + 1) & 0xFF
                            stale_dropped = False
                        want_body = (args.frame_mode == "body")
                        fcu_frm_fresh = (fcu_frame_mode is not None and (now - fcu_frame_rx_t) < 5.0)
                        body_confirmed = (fcu_frm_fresh and fcu_frame_mode == 1) or (fcu_armed and fcu_frame_armed_latched)
                        body_unconfirmed = want_body and (not body_confirmed)
                        virtual_mismatch = (not want_body) and fcu_frm_fresh and (fcu_frame_mode != 0)
                        if body_unconfirmed or virtual_mismatch:
                            if now - last_frm_warn >= 2.0:
                                last_frm_warn = now
                                print(f"[BRIDGE WARN] Frame gate blocked TX (fail-closed): bridge={args.frame_mode} fresh={fcu_frm_fresh} FCU M22Frm={fcu_frame_mode} armed_latch={fcu_frame_armed_latched}", flush=True)
                        elif fcu_seen and (now - last_pos_send >= send_period):
                            usec = max(last_tx_usec + 1, int(time.monotonic() * 1e6))
                            last_tx_usec = usec
                            if want_body:
                                q_wxyz = rot_to_quat_wxyz(R_nf)
                                vel_fresh = bool(args.enable_vel) and (latest_vel_ned_vec is not None) and ((now - latest_vel_rx_t) < 0.25)
                                if vel_fresh:
                                    v_frd = R_nf.T @ latest_vel_ned_vec
                                    vx_b, vy_b, vz_b = float(v_frd[0]), float(v_frd[1]), float(v_frd[2])
                                    cvel = cov_vel_body
                                else:
                                    vx_b = vy_b = vz_b = float("nan")
                                    cvel = cov_vel_nan
                                mav.mav.odometry_send(
                                    usec,
                                    mavutil.mavlink.MAV_FRAME_LOCAL_FRD,
                                    mavutil.mavlink.MAV_FRAME_BODY_FRD,
                                    xn, yn, zn, q_wxyz,
                                    vx_b, vy_b, vz_b,
                                    0.0, 0.0, 0.0,
                                    cov_pose_body, cvel,
                                    reset_counter, mavutil.mavlink.MAV_ESTIMATOR_TYPE_MOCAP, 98,
                                )
                            else:
                                mav.mav.vision_position_estimate_send(
                                    usec, xn, yn, zn, roll, pitch, yaw, COV21_NAN, reset_counter
                                )
                            last_pos_send = now
                            mav_pos_cnt += 1

        if args.enable_vel and vel_pkt is not None and not stale_dropped:
            _, (vx_e, vy_e, vz_e) = vel_pkt
            if all(math.isfinite(v) for v in (vx_e, vy_e, vz_e)):
                vx_n = vy_e * args.scale
                vy_n = vx_e * args.scale
                vz_n = -vz_e * args.scale
                latest_vel_ned = (round(vx_n, 4), round(vy_n, 4), round(vz_n, 4))
                latest_vel_ned_vec = np.array([vx_n, vy_n, vz_n], dtype=np.float64)
                latest_vel_rx_t = now
                if args.frame_mode != "body" and fcu_seen and (now - last_vel_send >= send_period):
                    usec = max(last_tx_usec + 1, int(time.monotonic() * 1e6))
                    last_tx_usec = usec
                    mav.mav.vision_speed_estimate_send(
                        usec, vx_n, vy_n, vz_n, COV9_NAN, reset_counter
                    )
                    last_vel_send = now
                    mav_vel_cnt += 1

        # Periodic Ethernet wall-clock time sync -> ArduPilot RTC (MAVLink SYSTEM_TIME)
        if fcu_seen and (now - last_time_send >= 2.0):
            unix_us = int(time.time() * 1e6)
            if unix_us > 1700000000_000000:
                mav.mav.system_time_send(unix_us, 0)
                last_time_send = now

        # Periodic rates & status JSON
        if now - rate_t0 >= 1.0:
            dt = now - rate_t0
            vrpn_hz = round(vrpn_pos_cnt / dt, 1)
            mav_pos_hz = round(mav_pos_cnt / dt, 1)
            mav_vel_hz = round(mav_vel_cnt / dt, 1)
            vrpn_pos_cnt = mav_pos_cnt = mav_vel_cnt = 0
            rate_t0 = now

        if now - last_status_write >= 0.5:
            st = {
                "ts": round(time.time(), 2),
                "vrpn_connected": vrpn.sock is not None,
                "tracker": args.tracker,
                "tracker_sid": vrpn.tracker_sid,
                "fcu_seen": fcu_seen,
                "origin_ack": origin_ack,
                "stale_dropped": stale_dropped,
                "reset_counter": reset_counter,
                "reconnects": reconnects,
                "mav_clients": len(getattr(mav, "clients", ())),
                "vrpn_hz": vrpn_hz,
                "mav_pos_hz": mav_pos_hz,
                "mav_vel_hz": mav_vel_hz,
                "mocap_enu_m": latest_enu,
                "mocap_ned_m": latest_ned,
                "mocap_euler_deg": latest_euler_deg,
                "mocap_vel_ned_mps": latest_vel_ned,
                "fcu_att_deg": fcu_att_deg,
                "fcu_lpos_ned": fcu_lpos,
                "fcu_ekf": fcu_ekf_flags,
            }
            tmp = args.status_file + ".tmp"
            with open(tmp, "w") as f:
                json.dump(st, f, indent=2)
            os.replace(tmp, args.status_file)
            last_status_write = now

    vrpn.close()
    mav.close()
    print("[BRIDGE] Clean exit.", flush=True)

if __name__ == "__main__":
    main()
