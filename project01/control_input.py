# -*- coding: utf-8 -*-
import argparse
from collections import OrderedDict
from dataclasses import dataclass
import json
import math
import socket
import threading
import sensor_v2 as v2
import time
import uuid

HOST = "127.0.0.1"
ACTIVE_PORT = 18981
PASSIVE_PORT = 18982
INPUT_POLL_INTERVAL_S = 0.010  # 后台接收线程约 100 Hz 检查数据
PROTOCOL_VERSION = 1
MAX_SESSIONS_PER_CHANNEL = 32
ZERO_FORCE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
FORCE_KEYS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")


@dataclass(frozen=True)
class ForceTorque:
    """飞行机体系的等效质心力与力矩；力单位 N，力矩单位 N·m。"""

    fx: float = 0.0
    fy: float = 0.0
    fz: float = 0.0
    mx: float = 0.0
    my: float = 0.0
    mz: float = 0.0

    def __post_init__(self):
        if not all(math.isfinite(float(value)) for value in self.as_tuple()):
            raise ValueError("接口力和力矩必须全部是有限数字")

    def as_tuple(self):
        return (self.fx, self.fy, self.fz, self.mx, self.my, self.mz)

    def __add__(self, other):
        if not isinstance(other, ForceTorque):
            return NotImplemented
        return ForceTorque(*(a + b for a, b in zip(self.as_tuple(), other.as_tuple())))


def encode_force_packet(channel, force, sequence, session_id):
    """编码主动/被动力输入数据包，保持现有 v1 协议格式。"""
    if channel not in ("active", "passive"):
        raise ValueError("channel 必须为 active/passive")
    force = tuple(float(value) for value in force)
    if len(force) != 6 or not all(math.isfinite(value) for value in force):
        raise ValueError("必须发送六个有限数值")
    message = {
        "version": PROTOCOL_VERSION,
        "channel": channel,
        "session": session_id,
        "sequence": int(sequence),
        "force": force,
        "sender_monotonic_s": time.monotonic(),
    }
    return json.dumps(message, separators=(",", ":")).encode("utf-8")


class ControlInputReceiver:
    """仿真端输入接收器，分别监听主动输入和被动输入 UDP 端口。

    两路输入各自保存最新的有效值；停止发送不会自动归零，多发布者按
    session/sequence 去重，最新收到的有效数据覆盖旧值。每路仅保留最近
    活跃的 MAX_SESSIONS_PER_CHANNEL 个有效会话记录。
    """

    def __init__(self, host=HOST, active_port=ACTIVE_PORT, passive_port=PASSIVE_PORT):
        self.host = host
        self.ports = {"active": int(active_port), "passive": int(passive_port)}
        self._inputs = {
            "active": {"force": ZERO_FORCE, "sequence_by_session": OrderedDict(), "frame_id": -1},
            "passive": {"force": ZERO_FORCE, "sequence_by_session": OrderedDict(), "frame_id": -1},
        }
        # Set at each headless episode boundary. Until the controller answers
        # the first frame of that episode, old UDP commands must not be applied.
        self._active_frame_floor = None
        self._expected_observation = None
        self._input_lock = threading.Lock()
        self._input_condition = threading.Condition(self._input_lock)
        self._stop = threading.Event()
        self._sockets = {}
        self._worker = None
        self._closed = False

        try:
            for channel, port in self.ports.items():
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._sockets[channel] = sock
                sock.bind((self.host, port))
                sock.setblocking(False)

            self._worker = threading.Thread(
                target=self._receive_loop,
                daemon=True,
                name="DartControlInputUDP100Hz",
            )
            self._worker.start()
        except Exception:
            self.close()
            raise

    def _receive_loop(self):
        next_poll = time.perf_counter()
        while not self._stop.is_set():
            self._drain_packets()
            next_poll += INPUT_POLL_INTERVAL_S
            remaining = next_poll - time.perf_counter()
            if remaining > 0:
                self._stop.wait(remaining)
            else:
                next_poll = time.perf_counter()

    def _drain_packets(self):
        for channel, sock in self._sockets.items():
            for _ in range(256):
                if self._stop.is_set():
                    return
                try:
                    raw, _address = sock.recvfrom(4096)
                except (BlockingIOError, OSError):
                    break

                try:
                    packet = json.loads(raw.decode("utf-8"))
                    if not isinstance(packet, dict):
                        continue
                    numbered = channel == "active" and "frame_id" in packet
                    if packet.get("version") != (v2.VERSION if numbered else PROTOCOL_VERSION):
                        continue
                    if packet.get("channel") != channel:
                        continue

                    values = tuple(float(value) for value in packet["force"])
                    if len(values) != 6 or not all(math.isfinite(value) for value in values):
                        continue
                    frame_id = int(packet["frame_id"]) if "frame_id" in packet else None
                    if frame_id is not None and frame_id < 0:
                        continue
                    session = packet["session"]
                    if not isinstance(session, str) or not session:
                        continue
                    sequence = int(packet["sequence"])
                    if sequence < 0:
                        continue

                    with self._input_condition:
                        if channel == "active":
                            if numbered:
                                if self._expected_observation != v2.observation(packet):
                                    continue
                            elif any(values):
                                continue
                        state = self._inputs[channel]
                        sequence_by_session = state["sequence_by_session"]
                        if sequence <= sequence_by_session.get(session, -1):
                            continue
                        sequence_by_session[session] = sequence
                        sequence_by_session.move_to_end(session)
                        if len(sequence_by_session) > MAX_SESSIONS_PER_CHANNEL:
                            sequence_by_session.popitem(last=False)

                        # Numbered replies must match the single pending measurement.
                        # Unnumbered zero clears the input but never completes a wait.
                        if numbered:
                            self._expected_observation = None
                        state["force"] = values
                        if frame_id is not None:
                            state["frame_id"] = frame_id
                            self._input_condition.notify_all()
                except (TypeError, KeyError, ValueError, OverflowError, UnicodeError):
                    continue

    def poll_inputs(self):
        """无等待读取两路最新输入，返回 (active, passive)，每路均为六维 tuple。"""
        with self._input_lock:
            return self._inputs["active"]["force"], self._inputs["passive"]["force"]

    def active_frame_id(self):
        with self._input_lock:
            return int(self._inputs["active"].get("frame_id", -1))

    def expect_frame(self, meta):
        key = v2.observation(meta)
        if key.episode_frame % 3:
            return
        with self._input_condition:
            self._expected_observation = key

    def wait_for_active_frame(self, frame_id, timeout=5.0):
        """等待主动通道返回当前请求的确切帧。"""
        frame_id = int(frame_id)
        deadline = time.monotonic() + max(0.0, float(timeout))
        with self._input_condition:
            while int(self._inputs["active"].get("frame_id", -1)) != frame_id or self._expected_observation is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0 or self._closed:
                    return False
                self._input_condition.wait(min(remaining, 0.1))
            return True

    def zero_active(self):
        """通信降级：清除主动通道力/力矩，保持当前帧号。"""
        with self._input_condition:
            self._expected_observation = None
            self._inputs["active"]["force"] = ZERO_FORCE

    def begin_episode(self, first_frame_id):
        """清零主动输入并拒绝本回合首帧之前的控制包。

        ``first_frame_id`` 使用仿真器进程内单调递增的图像帧号。
        新回合收到首帧控制前，主动输入保持零；迟到的旧帧和无帧号
        数据包不能覆盖该零值。会话序列号仍跨回合保留以继续去重。
        """
        first_frame_id = int(first_frame_id)
        if first_frame_id < 0:
            raise ValueError("first_frame_id 必须是非负整数")
        with self._input_condition:
            self._expected_observation = None
            self._active_frame_floor = first_frame_id
            state = self._inputs["active"]
            state["force"] = ZERO_FORCE
            state["frame_id"] = -1
            self._input_condition.notify_all()

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        if (self._worker is not None and self._worker.is_alive()
                and self._worker is not threading.current_thread()):
            self._worker.join(timeout=0.6)
        for sock in self._sockets.values():
            try:
                sock.close()
            except OSError:
                pass


def send_force_loop(channel, values, hz=30.0):
    """独立发送端示例：按指定频率持续发送六维输入，停止时不自动清零。"""
    if channel not in ("active", "passive"):
        raise ValueError("channel 必须为 active/passive")
    hz = float(hz)
    if not math.isfinite(hz) or hz <= 0:
        raise ValueError("发送频率必须是大于零的有限数值")

    port = ACTIVE_PORT if channel == "active" else PASSIVE_PORT
    session = uuid.uuid4().hex
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / hz
    next_send = time.perf_counter()
    sequence = 0
    print(f"[{channel}] 发送 {HOST}:{port}，频率 {hz:g} Hz，六维值 {tuple(values)}")
    print("停止发送不会自动清零；要归零请主动发送六维零值。Ctrl+C 停止。")
    try:
        while True:
            sequence += 1
            force = tuple(values)
            sock.sendto(
                encode_force_packet(channel, force, sequence, session),
                (HOST, port),
            )
            print("[" + ",".join(str(float(value)) for value in force) + "]", flush=True)
            next_send += period
            delay = next_send - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_send = time.perf_counter()
    except KeyboardInterrupt:
        print(f"\n[{channel}] 已停止发送；MuJoCo 保持上一次收到的有效值")
    finally:
        sock.close()


def parse_force_arguments(description):
    """命令行解析辅助函数：支持 --fx、--fy、--fz、--mx、--my、--mz。"""
    parser = argparse.ArgumentParser(description=description)
    for key in FORCE_KEYS:
        unit = "N" if key[0] == "F" else "N·m"
        parser.add_argument(
            "--" + key.lower(),
            type=float,
            default=0.0,
            help=f"{key} ({unit})，默认 0",
        )
    args = parser.parse_args()
    return tuple(getattr(args, key.lower()) for key in FORCE_KEYS)
