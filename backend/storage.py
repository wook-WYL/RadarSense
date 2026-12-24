import csv
import io
import json
import threading
import time
from uuid import uuid4

from .geometry import project


def save(path, data):
    tmp = path.with_suffix(".part")
    tmp.write_text(json.dumps(data))
    tmp.replace(path)


def rows(path):
    with path.open() as f:
        for line in f:
            if line.endswith("\n"):  # Ignore a partial last write after power loss.
                yield json.loads(line)


def export(path):
    buf = io.StringIO()
    writer = csv.writer(buf)
    fields = ["radar_id", "frame_id", "timestamp_ns", "relative_time_ms",
              "raw_frame", "target_count"]
    writer.writerow(fields + ["targets"])
    yield buf.getvalue()
    for row in rows(path):
        buf.seek(0)
        buf.truncate()
        writer.writerow([row[k] for k in fields]+[json.dumps(row["targets"])])
        yield buf.getvalue()


class Store:
    def __init__(self, root, model=None):
        self.model = model or {"enabled": False}
        self.sessions = root/"sessions"
        self.captures = root/"captures"
        self.lock = threading.RLock()
        self.current = self.file = self.error = None
        self.origin = time.monotonic_ns()
        try:
            for path in self.sessions.glob("*/metadata.json"):
                meta = json.loads(path.read_text())
                if meta["state"] == "recording":
                    meta.update(state="interrupted", frames=sum(1 for _ in rows(path.parent/"frames.jsonl")))
                    save(path, meta)
        except (OSError, ValueError) as exc:
            self.error = str(exc)

    def status(self):
        with self.lock:
            return dict(recording=bool(self.current), session_id=self.current,
                        frames=self.meta["frames"] if self.current else 0, error=self.error)

    def event(self, kind, **fields):
        with (self.folder/"events.jsonl").open("a") as f:
            f.write(json.dumps(dict(type=kind, timestamp_ns=time.time_ns(), **fields))+"\n")

    def start(self):
        with self.lock:
            if self.current:
                raise ValueError("already recording")
            sid = uuid4().hex
            self.folder = self.sessions/sid
            self.folder.mkdir(parents=True)
            self.meta = dict(session_id=sid, state="recording", geometry=self.model,
                             start_ns=time.time_ns(), frames=0)
            try:
                self.file = (self.folder/"frames.jsonl").open("x", buffering=1)
                self.event("start")
                save(self.folder/"metadata.json", self.meta)
            except OSError as exc:
                self.error = str(exc)
                if self.file:
                    self.file.close()
                raise
            self.current = sid
            self.error = None
            return self.meta.copy()

    def stop(self):
        with self.lock:
            if not self.current:
                raise ValueError("no recording")
            self.current = None
            try:
                self.file.close()
                self.event("stop")
            except OSError as exc:
                self.error = str(exc)
            self.meta.update(end_ns=time.time_ns(), state="error" if self.error else "finished",
                             error=self.error)
            try:
                save(self.folder/"metadata.json", self.meta)
            except OSError as exc:
                self.error = str(exc)
                raise
            return self.meta.copy()

    def receive(self, frame):
        pose = self.model.get("radars", {}).get(frame.get("radar_id"))
        if pose:
            for target in frame["targets"]:
                target.update(project(target, pose))
        # Serialize writes across both readers.  Keep the arrival timestamp
        # stamped by the radar thread; only fill it in for legacy frames.
        with self.lock:
            if not frame.get("timestamp_ns"):
                frame["timestamp_ns"] = time.time_ns()
            mono = frame.get("monotonic_ns") or time.monotonic_ns()
            frame["relative_time_ms"] = (mono-self.origin)/1e6
            if self.current:
                try:
                    self.file.write(json.dumps(frame)+"\n")
                    self.meta["frames"] += 1
                except OSError as exc:
                    self.error = str(exc)
                    try:
                        self.stop()
                    except OSError:
                        pass

    def capture(self, image):
        stamp, jpeg, size = image
        cid = uuid4().hex
        with self.lock:
            self.captures.mkdir(parents=True, exist_ok=True)
            path = self.captures/(cid+".jpg")
            meta = dict(capture_id=cid, session_id=self.current, timestamp=stamp,
                        filename=path.name, resolution=size, trigger_type="manual")
            try:
                path.write_bytes(jpeg)
                save(path.with_suffix(".json"), meta)
                if self.current:
                    self.event("capture", capture_id=cid)
            except OSError:
                path.unlink(missing_ok=True)
                path.with_suffix(".json").unlink(missing_ok=True)
                raise
            return meta
