import threading
import time
import cv2
from .radar import Worker


class Camera(Worker):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.frame = None
        self.cache = None
        self.encoder = threading.Lock()

    def acquire(self):
        c = self.cfg
        cap = cv2.VideoCapture(c["device"], cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                raise OSError("camera unavailable")
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c["format"]))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["width"])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["height"])
            cap.set(cv2.CAP_PROP_FPS, c["fps"])
            cap.set(cv2.CAP_PROP_BUFFERSIZE, c["buffer_size"])
            while not self.stop_event.is_set():
                ok, frame = cap.read()
                if not ok:
                    raise OSError("camera read failed")
                with self.lock:
                    self.frame = frame
                    self.info["resolution"] = list(frame.shape[1::-1])
                    self.received(time.time_ns())
        finally:
            cap.release()
            with self.lock:
                self.frame = None

    def fresh(self):
        return self.frame is not None and self.times and time.monotonic()-self.times[-1] < 1

    def jpeg(self, previous=None):
        with self.encoder:
            with self.lock:
                if not self.fresh():
                    return None
                ts = self.info["timestamp_ns"]
                if ts == previous:
                    return None
                if self.cache and self.cache[0] == ts:
                    return self.cache
                frame = self.frame
                taken = self.times[-1]
            ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY,
                                                   self.cfg["jpeg_quality"]])
            if not ok:
                raise OSError("JPEG encoding failed")
            with self.lock:
                if not self.fresh() or time.monotonic()-taken >= 1:
                    return None
                self.cache = ts, data.tobytes(), list(frame.shape[1::-1])
                return self.cache
