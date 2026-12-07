"""로봇 입출력 (ROS 없이 시험 가능한 부분, 설계 4장 RosWorld · motion_node).

SpeedlGuard  speedl 명령을 실물로 보내기 전 마지막 문지기
  - 속도 상한 (직선 크기 · 회전), 작업 공간 상자 · 바닥: 바깥으로 가는 성분만 0 (안으로는 됨)
  - 감시 watchdog_s: 새 명령이 끊기면 0 을 한 번 보낸다 (컨트롤러 speedl time 도 같은 값이라 이중 안전)
  - armed=False (dry_run): 아무것도 보내지 않는다. stop(): 0 을 보내고 resume() 까지 막는다
PoseBuffer   시각이 붙은 TCP posx 기록 → 찍은 순간 자세 (선형 보간, 짧은 외삽만)
RosRobot     pack_core.motion.skills.Robot 약속 (tcp · yaw · speedl · gripper_open · gripper_close)

단위: posx = [x, y, z (mm), A, B, C (deg, ZYZ)], 그리퍼가 아래를 볼 때 yaw = A − C.
speedl 6 축 = [vx, vy, vz (mm/s), wx, wy, wz (deg/s)] · acc = [직선 mm/s², 회전 deg/s²] (DSR speedl 과 같음).
"""
from __future__ import annotations

import bisect
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, Sequence

import numpy as np


@dataclass
class GuardConfig:
    v_max: float = 250.0                  # mm/s 직선 속도 상한 (구간 설정보다 커야 함, 최후 안전)
    w_max_deg: float = 60.0               # deg/s 손목 회전 상한
    box: tuple = (100.0, 900.0, -500.0, 500.0, 40.0, 700.0)   # x0, x1, y0, y1, z_min, z_max (BASE mm, TCP 기준)
    watchdog_s: float = 0.1
    acc: tuple = (400.0, 120.0)


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


class SpeedlGuard:
    def __init__(self, cfg: GuardConfig, send: Callable[[list, list, float], None],
                 now: Callable[[], float] = time.monotonic, armed: bool = False):
        self.cfg, self.send, self.now, self.armed = cfg, send, now, armed
        self.last = [0.0] * 6
        self.t_cmd = -1e9
        self.stale = True
        self.stopped = False
        self.n_sent = 0
        self._lock = threading.Lock()

    def clip(self, v6: list, tcp) -> list:
        c = self.cfg
        v = [float(x) for x in v6]
        n = math.hypot(math.hypot(v[0], v[1]), v[2])
        if n > c.v_max:
            v[:3] = [x * c.v_max / n for x in v[:3]]
        v[5] = max(-c.w_max_deg, min(c.w_max_deg, v[5]))
        v[3] = v[4] = 0.0                      # 그리퍼는 늘 아래를 본다 (기울이지 않음)
        if tcp is not None:
            x0, x1, y0, y1, z0, z1 = c.box
            for i, lo, hi in ((0, x0, x1), (1, y0, y1), (2, z0, z1)):
                p = float(tcp[i])
                if (p <= lo and v[i] < 0) or (p >= hi and v[i] > 0):
                    v[i] = 0.0
        return v

    def _send(self, v: list, t: float) -> None:
        if not self.armed:
            return
        self.send(v, list(self.cfg.acc), float(t))
        self.n_sent += 1

    def command(self, v4, t: float, tcp=None) -> list:
        """스킬 실행기의 (vx, vy, vz, wz[rad/s]) → 자르고 보냄. 보낸(보낼) 6 축을 돌려준다."""
        v6 = [float(v4[0]), float(v4[1]), float(v4[2]), 0.0, 0.0, math.degrees(float(v4[3]))]
        with self._lock:
            v = [0.0] * 6 if self.stopped else self.clip(v6, tcp)
            self.last, self.t_cmd, self.stale = v, self.now(), False
            self._send(v, t)
        return v

    def tick(self) -> None:
        """motion 스레드가 주기마다 부름: 명령이 watchdog_s 넘게 없으면 0 을 한 번 보낸다."""
        with self._lock:
            if not self.stale and self.now() - self.t_cmd > self.cfg.watchdog_s:
                self.stale = True
                self.last = [0.0] * 6
                self._send(self.last, self.cfg.watchdog_s)

    def stop(self) -> None:
        with self._lock:
            self.stopped, self.stale, self.last = True, True, [0.0] * 6
            self._send(self.last, self.cfg.watchdog_s)

    def resume(self) -> None:
        with self._lock:
            self.stopped = False


class PoseBuffer:
    """(시각, posx) 기록. 두산 get_current_posx 를 일정 주기로 읽어 넣는다 (FK 가 없어 posx 를 직접 씀)."""

    def __init__(self, keep_s: float = 3.0, max_extrap_s: float = 0.05):
        self.keep_s, self.max_extrap_s = keep_s, max_extrap_s
        self.t: list[float] = []
        self.p: list[list[float]] = []
        self._lock = threading.Lock()

    def add(self, t: float, posx: Sequence[float]) -> None:
        with self._lock:
            self.t.append(float(t))
            self.p.append([float(v) for v in posx[:6]])
            while self.t and self.t[-1] - self.t[0] > self.keep_s:
                self.t.pop(0)
                self.p.pop(0)

    def latest(self) -> Optional[list[float]]:
        with self._lock:
            return list(self.p[-1]) if self.p else None

    def latest_t(self) -> Optional[float]:
        with self._lock:
            return self.t[-1] if self.t else None

    def at(self, t: float) -> Optional[list[float]]:
        with self._lock:
            if not self.t:
                return None
            if len(self.t) == 1:
                return list(self.p[0]) if abs(t - self.t[0]) <= self.max_extrap_s else None
            if t < self.t[0] - self.max_extrap_s or t > self.t[-1] + self.max_extrap_s:
                return None
            i = min(max(bisect.bisect_left(self.t, t), 1), len(self.t) - 1)
            t0, t1, p0, p1 = self.t[i - 1], self.t[i], self.p[i - 1], self.p[i]
        u = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        out = [a + (b - a) * u for a, b in zip(p0[:3], p1[:3])]
        out += [_wrap(a + _wrap(b - a) * u) for a, b in zip(p0[3:], p1[3:])]
        return out


class RosRobot:
    """skills.Robot 약속을 실물(에뮬레이터)로. 그리퍼는 robot_control.gripper 의 open · grip · grip_detected 를 쓴다."""

    def __init__(self, poses: PoseBuffer, guard: SpeedlGuard, gripper, close_width_mm: float = 0.0,
                 force_n: float = 20.0):
        self.poses, self.guard, self.gripper = poses, guard, gripper
        self.close_width_mm, self.force_n = close_width_mm, force_n

    def posx(self) -> list[float]:
        p = self.poses.latest()
        if p is None:
            raise RuntimeError("TCP 자세를 아직 못 읽음 (두산 get_current_posx)")
        return p

    def tcp(self) -> np.ndarray:
        return np.asarray(self.posx()[:3], float)

    def yaw(self) -> float:
        p = self.posx()
        return math.radians(_wrap(p[3] - p[5]))

    def speedl(self, v, t: float) -> None:
        p = self.poses.latest()
        self.guard.command(list(np.asarray(v, float)), t, tcp=p[:3] if p else None)

    def gripper_open(self, width_mm: float) -> None:
        self.guard.command([0.0, 0.0, 0.0, 0.0], self.guard.cfg.watchdog_s)
        self.gripper.open(width_mm)

    def gripper_close(self) -> tuple[bool, float]:
        self.guard.command([0.0, 0.0, 0.0, 0.0], self.guard.cfg.watchdog_s)
        width = self.gripper.grip(self.close_width_mm, self.force_n)
        det = self.gripper.grip_detected() if hasattr(self.gripper, "grip_detected") else None
        w = float(width) if width is not None else 0.0
        return (bool(det) if det is not None else w > self.close_width_mm + 2.0), w
