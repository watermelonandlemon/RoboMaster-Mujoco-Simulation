# -*- coding: utf-8 -*-
"""算法侧传感器链路；固定只订阅 dart/image 与 dart/imu。"""
import json, math, socket, struct, time, zlib, uuid
import sensor_v2 as v2

HOST = "127.0.0.1"
SENSOR_PORT = 18980
ACTIVE_PORT = 18981
PROTOCOL_VERSION = v2.VERSION
TOPIC_IMAGE = "dart/image"
TOPIC_IMU = "dart/imu"
IMAGE_HEADER = v2.HEADER
IMAGE_MAGIC = v2.MAGIC


class ForcePublisher:
    def __init__(self, host=HOST, channel="active", port=None):
        if channel not in ("active", "passive"):
            raise ValueError("channel must be active/passive")
        self.channel = channel
        self.port = (
            int(port) if port is not None else (ACTIVE_PORT if channel == "active" else 18982)
        )
        self.address = (socket.gethostbyname(host), self.port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sequence = 0
        self.session = uuid.uuid4().hex
        self._observation = None

    def bind_observation(self, event):
        self._observation = v2.observation(event)

    def send(self, force, frame_id=None):
        values = tuple(float(x) for x in force)
        if len(values) != 6 or not all(math.isfinite(x) for x in values):
            raise ValueError("active wrench must contain six finite values")
        self.sequence += 1
        packet = {
            "version": 1,
            "channel": self.channel,
            "session": self.session,
            "sequence": self.sequence,
            "force": values,
            "sender_monotonic_s": time.monotonic(),
        }
        if frame_id is not None:
            if self._observation is None or self._observation.frame_id != frame_id:
                raise ValueError("unbound reply")
            packet.update(self._observation._asdict())
            packet["version"] = v2.VERSION
        self.sock.sendto(json.dumps(packet, separators=(",", ":")).encode(), self.address)

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class SensorSubscriber:
    def __init__(self, host=HOST, port=SENSOR_PORT):
        self.topics = (TOPIC_IMAGE, TOPIC_IMU)
        self.server = (socket.gethostbyname(host), int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
            self.sock.bind(("", 0))
            self.sock.settimeout(0.05)
            self.closed = False
            self.notice = v2.LinkNotice(self.server, time.monotonic())
            self.last_subscribe = -math.inf
            self.frames = {}
            self._subscribe(True)
        except BaseException as exc:
            try:
                self.sock.close()
            except OSError as close_error:
                exc.add_note(f"closing subscriber socket failed: {close_error}")
            raise

    def _subscribe(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_subscribe < 0.8:
            return
        msg = {
            "version": v2.VERSION,
            "command": "subscribe",
            "topics": [TOPIC_IMAGE, TOPIC_IMU],
            "fields": None,
        }
        self.sock.sendto(json.dumps(msg, separators=(",", ":")).encode(), self.server)
        self.last_subscribe = now

    def recv(self, timeout=0.05):
        end = time.monotonic() + max(0, float(timeout))
        while not self.closed and time.monotonic() < end:
            self.notice.waiting(time.monotonic())
            self._subscribe()
            try:
                raw, addr = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            if addr != self.server:
                continue
            if raw.startswith(b"RMIM"):
                self.notice.incompatible()
                continue
            if raw.startswith(IMAGE_MAGIC):
                event = self._image_chunk(raw)
                if event is not None:
                    self.notice.connected()
                    return event
                continue
            try:
                p = json.loads(raw.decode("utf-8"))
            except (ValueError, UnicodeError):
                continue
            if not isinstance(p, dict) or p.get("topic") != TOPIC_IMU:
                continue
            if type(p.get("version")) is int and p["version"] == 1:
                self.notice.incompatible()
            if v2.matches_version(p):
                self.notice.connected()
                return p
        return None

    def _image_chunk(self, raw):
        return v2.assemble(self.frames, raw)

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.sock.sendto(
                json.dumps({"version": v2.VERSION, "command": "unsubscribe"}).encode(), self.server
            )
        except OSError:
            pass
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
