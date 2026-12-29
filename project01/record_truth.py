# -*- coding: utf-8 -*-
"""仿真观察工具。仅订阅 dart/state，只读记录在工程 var/truth 下。
用本工程的 .venv 运行，默认连接本机端口 18980。Ctrl+C 正常收尾。
"""
from __future__ import annotations

import json
import socket
from sensor_v2 import VERSION, MAGIC, LinkNotice, matches_version
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HOST, PORT = "127.0.0.1", 18980
TOPIC_STATE = "dart/state"
HERE = Path(__file__).resolve()


OUT = HERE.parents[1] / "var" / "truth"


def box_half_extents():
    """靶框碰撞盒半尺寸与朝向（model.xml 的 dart_target_collision_1，euler 0 -27.5 0）。"""
    size = np.array([0.07, 0.07, 0.01])
    a = np.radians(-27.5)
    rot = np.array([[np.cos(a), 0.0, np.sin(a)],
                    [0.0, 1.0, 0.0],
                    [-np.sin(a), 0.0, np.cos(a)]])
    return size, rot


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 0))
    sock.settimeout(0.2)
    server = (socket.gethostbyname(HOST), PORT)
    subscribe = json.dumps({"version": VERSION, "command": "subscribe",
                            "topics": [TOPIC_STATE], "fields": None}).encode()
    half, rot = box_half_extents()
    path = OUT / f"truth-{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.csv"
    notice = LinkNotice(server, time.monotonic())
    rows = 0
    last_resub = 0.0
    print(f"[Truth] 订阅 {TOPIC_STATE} -> {path}", flush=True)
    print("[Truth] 只读；Ctrl+C 结束", flush=True)
    with path.open("x", encoding="utf-8") as handle:
        handle.write("t,px,py,pz,vx,vy,vz,qw,qx,qy,qz,tx,ty,tz,dist_m,gap_mm\n")
        try:
            while True:
                now = time.monotonic()
                notice.waiting(now)
                if now - last_resub > 0.8:
                    try:
                        sock.sendto(subscribe, server)
                    except OSError:
                        # 仿真端还没起来（ICMP 端口不可达）——等下一轮再订阅
                        pass
                    last_resub = now
                try:
                    raw, sender = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                except (ConnectionResetError, OSError):
                    # Windows 上 UDP 会把上一次 sendto 的 ICMP 复位在 recvfrom 抛出
                    # （WinError 10054）。仿真端未启动/刚关闭时很常见，直接继续即可。
                    sock.close()
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    sock.bind(("", 0))
                    sock.settimeout(0.2)
                    last_resub = 0.0
                    continue
                if sender != server or raw[:4] in (MAGIC, b"RMIM"):
                    continue
                try:
                    packet = json.loads(raw.decode("utf-8"))
                except (ValueError, UnicodeError):
                    continue
                if not isinstance(packet, dict) or packet.get("topic") != TOPIC_STATE:
                    continue
                if not matches_version(packet):
                    if type(packet.get("version")) is int and packet["version"] == 1:
                        notice.incompatible()
                    continue
                notice.connected()
                data = packet.get("data") or {}
                try:
                    p = np.array(data["position_world_m"], dtype=float)
                    v = np.array(data["linear_velocity_world_mps"], dtype=float)
                    q = [float(x) for x in data["orientation_quaternion_wxyz"]]
                    target = np.array(data["target_position_world_m"], dtype=float)
                except (KeyError, TypeError, ValueError):
                    continue
                if p[0] < 0.5:          # 还没发射
                    continue
                dist = float(np.linalg.norm(p - target))
                local = rot.T @ (p - target)
                gap = float(np.linalg.norm(np.maximum(np.abs(local) - half, 0.0))) * 1000.0
                handle.write(f"{float(packet.get('time_s', 0.0)):.4f},"
                             f"{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},"
                             f"{v[0]:.4f},{v[1]:.4f},{v[2]:.4f},"
                             f"{q[0]:.7f},{q[1]:.7f},{q[2]:.7f},{q[3]:.7f},"
                             f"{target[0]:.4f},{target[1]:.4f},{target[2]:.4f},"
                             f"{dist:.4f},{gap:.2f}\n")
                handle.flush()
                rows += 1
                if rows % 30 == 0:
                    print(f"\r[Truth] {rows} 行  最近距离 {dist:.2f} m  脱靶 {gap:.0f} mm",
                          end="", flush=True)
        except KeyboardInterrupt:
            pass
    sock.close()
    print(f"\n[Truth] 共 {rows} 行 -> {path}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())