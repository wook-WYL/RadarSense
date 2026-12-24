import math
import struct
import threading
import time
from collections import deque

import serial

HEADER = bytes.fromhex("AA FF 03 00")


def decode(v):
    return (v & 0x7fff) if v & 0x8000 else -(v & 0x7fff)


# Plausibility limits for one LD2450 target.  Nominal sector is +-60 deg /
# 6 m; small margins keep edge detections while dropping decode artefacts
# (behind-radar points, impossible ranges/speeds) before tracking.
MAX_RANGE_M = 6.5
MAX_ANGLE_DEG = 65.0
MAX_SPEED_M_S = 10.0


def plausible(x_m, y_m, speed_m_s):
    if y_m < 0:
        return False
    if math.hypot(x_m, y_m) > MAX_RANGE_M:
        return False
    if abs(math.degrees(math.atan2(x_m, y_m))) > MAX_ANGLE_DEG:
        return False
    if abs(speed_m_s) > MAX_SPEED_M_S:
        return False
    return True


def parse(raw):
    targets = []
    rejected = 0
    for slot, values in enumerate(struct.iter_unpack("<4H", raw[4:28]), 1):
        if not any(values):
            continue
        x, y, speed = map(decode, values[:3])
        if not plausible(x/1000, y/1000, speed/100):
            rejected += 1
            continue
        targets.append(dict(slot=slot, valid=True, x_mm=x, y_mm=y,
                            x_m=x/1000, y_m=y/1000, speed_cm_s=speed,
                            speed_m_s=speed/100, resolution_mm=values[3],
                            distance_m=math.hypot(x, y)/1000,
                            angle_deg=math.degrees(math.atan2(x, y))))
    return dict(raw_frame=raw.hex(" ").upper(), targets=targets,
                target_count=len(targets), rejected_targets=rejected)


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.skipped = 0

    def feed(self, data):
        b = self.buf
        b.extend(data)
        while b:
            pos = b.find(HEADER)
            if pos < 0:
                # Keep only a possible split header.
                pos = len(b)
                for n in range(min(3, len(b)), 0, -1):
                    if b.endswith(HEADER[:n]):
                        pos -= n
                        break
            self.skipped += pos
            del b[:pos]
            if len(b) < 30:
                break
            if b[28:30] != b"\x55\xcc":
                self.skipped += 1
                del b[:1]
                continue
            raw = bytes(b[:30])
            del b[:30]
            yield parse(raw)


class Worker(threading.Thread):
    def __init__(self, cfg):
        super().__init__(daemon=True)
        self.cfg = cfg
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.times = deque(maxlen=60)
        self.info = dict(state="disconnected" if cfg["enabled"] else "disabled",
                         frames=0, error=None, timestamp_ns=None, failures=0)

    def received(self, stamp):
        self.times.append(time.monotonic())
        self.info.update(state="connected", timestamp_ns=stamp, error=None,
                         frames=self.info["frames"]+1)

    def status(self):
        with self.lock:
            t = self.times
            age = time.monotonic()-t[-1] if t else None
            fps = (len(t)-1)/(t[-1]-t[0]) if len(t)>1 and age<2 else 0
            result = dict(self.info, fps=round(fps, 2), age_s=age)
            if age is not None and age >= 2 and result["state"] == "connected":
                result.update(state="error", error="stale")
            return result

    def run(self):
        while self.cfg["enabled"] and not self.stop_event.is_set():
            try:
                self.acquire()
            except Exception as exc:
                with self.lock:
                    state = "disconnected" if isinstance(exc, OSError) else "error"
                    self.info.update(state=state, error=str(exc), failures=self.info["failures"]+1)
                    self.times.clear()
                self.stop_event.wait(1)


class Radar(Worker):
    def __init__(self, cfg, store):
        super().__init__(cfg)
        self.store = store
        self.latest = None
        self.info.update(radar_id=cfg["id"], bytes_received=0, skipped_bytes=0)

    def acquire(self):
        parser = Parser()
        base = self.info["skipped_bytes"]
        with serial.Serial(self.cfg["port"], self.cfg["baudrate"], timeout=.2,
                           exclusive=True) as port:
            last = time.monotonic()
            while not self.stop_event.is_set():
                data = port.read(max(1, min(4096, port.in_waiting)))
                frames = list(parser.feed(data))
                with self.lock:
                    self.info["bytes_received"] += len(data)
                    self.info["skipped_bytes"] = base + parser.skipped
                for frame in frames:
                    last = time.monotonic()
                    # Stamp at parse time (closest to serial arrival), not
                    # later under the storage lock.  Wall clock for records,
                    # monotonic for intervals/relative time.
                    frame.update(radar_id=self.cfg["id"], frame_id=self.info["frames"]+1,
                                 timestamp_ns=time.time_ns(),
                                 monotonic_ns=time.monotonic_ns())
                    self.store.receive(frame)
                    with self.lock:
                        self.latest = frame
                        self.received(frame["timestamp_ns"])
                if time.monotonic()-last > 2:
                    raise ValueError("no valid frame for 2s")
