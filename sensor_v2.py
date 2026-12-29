"""Matched sensor protocol v2. One publisher per port, same host and boot."""
from typing import NamedTuple
import math
import struct
import time
import zlib

VERSION = 2
MAGIC = b"RMI2"
HEADER = struct.Struct("!4sIHHHHd16sQQI")


class Observation(NamedTuple):
    sensor_session: str
    sensor_generation: int
    episode_seq: int
    episode_frame: int
    frame_id: int
    time_s: float


def observation(p):
    if not isinstance(p, dict):
        raise ValueError("missing measurement")
    data = p.get("data", p)
    if not isinstance(data, dict):
        raise ValueError("bad identity fields")
    sid = data.get("sensor_session")
    if (type(sid) is not str or len(sid) != 32 or
            any(ch not in '0123456789abcdef' for ch in sid) or int(sid,16)==0):
        raise ValueError("bad sensor_session")
    gen, epoch, index = (data.get(n) for n in ("sensor_generation","episode_seq","episode_frame"))
    fid, stamp = p.get("frame_id"), p.get("time_s")
    for value in (gen, epoch):
        if type(value) is not int or not 0 < value < 2**64:
            raise ValueError("missing generation or episode")
    for value in (index, fid):
        if type(value) is not int or not 0 <= value < 2**32:
            raise ValueError("bad frame number")
    if type(stamp) not in (int,float) or not 0 <= stamp < math.inf:
        raise ValueError("invalid sample time")
    return Observation(sid, gen, epoch, index, fid, float(stamp))


class MeasurementClock:
    def __init__(self):
        self.current = None

    def inspect(self, packet):
        try:
            key = observation(packet)
        except (ValueError, OverflowError):
            return "invalid_identity"
        prior = self.current
        if prior is None:
            return "new_episode"
        if key.sensor_session != prior.sensor_session:
            if key.sensor_generation <= prior.sensor_generation:
                return "older_or_ambiguous_session"
            return "new_episode"
        if key.sensor_generation != prior.sensor_generation:
            return "generation_conflict"
        if key.episode_seq != prior.episode_seq:
            return "new_episode" if key.episode_seq > prior.episode_seq else "old_episode"
        if key == prior:
            return "duplicate_imu"
        advance = key.episode_frame - prior.episode_frame
        if (advance <= 0 or key.time_s <= prior.time_s or
                (prior.frame_id + advance) % (2**32) != key.frame_id):
            return "out_of_order"
        return "next"

    def commit(self, packet):
        self.current = observation(packet)

    def paired(self, image):
        if self.current is None:
            return False
        try:
            return self.current == observation(image)
        except (ValueError, OverflowError):
            return False


def fragment_header(key, index, count, w, h):
    return HEADER.pack(MAGIC,key.frame_id,index,count,w,h,key.time_s,
                       bytes.fromhex(key.sensor_session),key.sensor_generation,
                       key.episode_seq,key.episode_frame)


def assemble(frames, raw):
    if len(raw) <= HEADER.size:
        return None
    magic,fid,ix,n,w,h,t,sid,gen,seq,local = HEADER.unpack_from(raw)
    if (magic != MAGIC or not 0 <= ix < n <= 4096 or
            not 0 < w*h*3 <= 100_000_000 or len(raw) > HEADER.size + 12000):
        return None
    try:
        key = observation(dict(sensor_session=sid.hex(), sensor_generation=gen,
                               episode_seq=seq,episode_frame=local,frame_id=fid,time_s=t))
    except ValueError:
        return None
    now = time.monotonic()
    for k in list(frames):
        if now - frames[k]["created"] > .8:
            del frames[k]
    if key not in frames:
        if len(frames) >= 3:
            del frames[min(frames,key=lambda k:frames[k]["created"])]
        frames[key] = dict(created=now,shape=(n,w,h),parts={})
    entry = frames[key]
    parts = entry["parts"]
    part = raw[HEADER.size:]
    if entry["shape"] != (n,w,h) or (ix in parts and parts[ix] != part):
        del frames[key]
        return None
    parts[ix] = part
    if len(parts) != n:
        return None
    del frames[key]
    try:
        decoder = zlib.decompressobj()
        rgb = decoder.decompress(b"".join(parts[j] for j in range(n)), w*h*3+1)
    except zlib.error:
        return None
    if len(rgb)!=w*h*3 or not decoder.eof or decoder.unused_data:
        return None
    return dict(version=VERSION,topic="dart/image",width=w,height=h,
                image_rgb=rgb,**key._asdict())


def matches_version(message):
    return (isinstance(message, dict) and type(message.get("version")) is int
            and message["version"] == VERSION)


class LinkNotice:
    """One diagnostic per condition. Silence alone cannot identify an old peer."""
    def __init__(self, endpoint, since):
        self.endpoint = endpoint
        self.since = since
        self.notified = self.warned = False

    def waiting(self, now):
        if not self.notified and now - self.since >= 3.0:
            self.notified = True
            print(f"[V2_WAIT] {self.endpoint} 等待首条 V2 数据已达 3 秒。"
                  "请核对端口偏移、仿真运行状态及两端的 V2 协议版本。"
                  "如需回退，请同时切换两端。", flush=True)

    def connected(self):
        self.notified = True

    def incompatible(self):
        if not self.warned:
            self.notified = self.warned = True
            print(f"[V2_MISMATCH] {self.endpoint} 协议不匹配，已拒收旧格式。"
                  "请关闭旧进程，改用同一版本配套的仿真端和控制端。", flush=True)
