"""화면용 카메라 · 포인트클라우드 최신값 보관 (ROS 다리 스레드가 넣고, 웹 요청이 꺼냄)."""
from __future__ import annotations

import threading
import time


class VisionFeed:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self._lock = threading.Lock()
        self.jpeg: bytes | None = None
        self.jpeg_t = None
        self.seq = 0
        self.cloud: str | None = None
        self.cloud_t = None

    def on_image(self, data: bytes) -> None:
        with self._lock:
            self.jpeg, self.jpeg_t = bytes(data), self.clock()
            self.seq += 1

    def on_cloud(self, text: str) -> None:
        with self._lock:
            self.cloud, self.cloud_t = text, self.clock()

    def latest(self):
        with self._lock:
            return self.seq, self.jpeg

    def status(self) -> dict:
        now = self.clock()
        age = lambda t: None if t is None else round(now - t, 2)  # noqa: E731
        return {"image": self.jpeg is not None, "image_age_s": age(self.jpeg_t),
                "cloud": self.cloud is not None, "cloud_age_s": age(self.cloud_t)}
