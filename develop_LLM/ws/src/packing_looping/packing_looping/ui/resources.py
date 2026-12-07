"""개발자 탭 '자원': CPU · 메모리 · GPU · 루프 노드 프로세스. 따로 스레드 1 s (화면 요청이 기다리지 않게).
psutil 이 없거나 nvidia-smi 가 없거나 늦으면 그 칸만 None.
"""
from __future__ import annotations

import subprocess
import threading
import time
from collections import deque

GPU_CMD = ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader,nounits"]


def parse_gpu(text: str) -> dict | None:
    """'37, 2100, 8192' → {util, mem_used_mb, mem_total_mb}. 이상하면 None."""
    try:
        u, used, total = (float(x) for x in text.strip().splitlines()[0].split(","))
    except (ValueError, IndexError):
        return None
    return {"util": u, "mem_used_mb": used, "mem_total_mb": total}


class Resources:
    def __init__(self, period_s: float = 1.0, keep_s: float = 120.0, node_match: str = "packing_looping"):
        self.period_s, self.keep_s, self.node_match = period_s, keep_s, node_match
        self._lock = threading.Lock()
        self._s: deque[dict] = deque()
        self._t: threading.Thread | None = None
        self._node_proc = None
        self._next_find = 0.0

    def start(self) -> None:
        if self._t is None:
            self._t = threading.Thread(target=self._loop, name="looping-resources", daemon=True)
            self._t.start()

    def _find_node(self, psutil):
        now = time.monotonic()
        if self._node_proc is not None and self._node_proc.is_running():
            return self._node_proc
        if now < self._next_find:
            return None
        self._next_find = now + 10.0
        for p in psutil.process_iter(["cmdline"]):
            cl = " ".join(p.info.get("cmdline") or [])
            if self.node_match in cl and "/node" in cl and "ui" not in cl.split("/")[-1]:
                self._node_proc = p
                p.cpu_percent(None)
                return p
        return None

    def sample(self) -> dict:
        d: dict = {"t": time.time(), "cpu": None, "mem": None, "node_cpu": None, "node_rss_mb": None, "gpu": None}
        try:
            import psutil
            d["cpu"] = psutil.cpu_percent(None)
            d["mem"] = psutil.virtual_memory().percent
            p = self._find_node(psutil)
            if p is not None:
                d["node_cpu"] = p.cpu_percent(None)
                d["node_rss_mb"] = p.memory_info().rss / 1e6
        except Exception:
            pass
        try:
            out = subprocess.run(GPU_CMD, capture_output=True, text=True, timeout=2.0)
            d["gpu"] = parse_gpu(out.stdout) if out.returncode == 0 else None
        except Exception:
            d["gpu"] = None
        return d

    def _loop(self) -> None:
        while True:
            d = self.sample()
            with self._lock:
                self._s.append(d)
                while self._s and d["t"] - self._s[0]["t"] > self.keep_s:
                    self._s.popleft()
            time.sleep(self.period_s)

    def series(self, since: float = 0.0) -> list[dict]:
        with self._lock:
            return [s for s in self._s if s["t"] > since]
