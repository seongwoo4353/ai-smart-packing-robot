"""자가 측정용 가상 로봇: 정답 값(지연 · 감속 · joint_states 주기 · 깊이 잡음 · z_min · ℓ_cam · 고정 카메라 자리)을
숨겨 두고, pack_core.calib.routine 이 같은 함수(world_api.CalibWorld)만으로 그 값을 맞히는지 본다.

로봇 = TCP 한 점 (관절값 q = TCP xyz, fk = 그대로). 움직임 = 직선, 속도는 감속 곡선 min(v_set, √(2 a r)) 로 ±a 만큼씩.
명령은 지연 뒤에 먹고 (move: cmd_latency_s, stop: stop_latency_s), stop 은 a 로 감속해 선다.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from pack_core.world.camera import Intrinsics, look_down
from pack_core.world.residual import DepthNoise
from pack_core.world.scene import Scene

from .world import SimWorld

C270 = Intrinsics(fx=615.0, fy=615.0, cx=319.5, cy=239.5, width=640, height=480)


def k_matrix(intr: Intrinsics) -> np.ndarray:
    return np.array([[intr.fx, 0, intr.cx], [0, intr.fy, intr.cy], [0, 0, 1.0]])


def _rot(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


@dataclass(frozen=True)
class Truth:
    cmd_latency_s: float = 0.06
    stop_latency_s: float = 0.03
    accel: float = 800.0
    js_rate_hz: float = 100.0
    js_jitter_s: float = 0.002
    js_noise_mm: float = 0.01
    l_cam_mm: float = 80.0
    z_min_mm: float = 110.0
    noise: DepthNoise = DepthNoise(0.08, 640.0, 50.0, 1.0)
    fixed_xyz: tuple[float, float, float] = (480.0, 0.0, 935.0)      # 작업대(평면도) 위 약 0.9 m
    fixed_rpy: tuple[float, float, float] = (0.04, -0.03, 0.2)
    pixel_noise: float = 0.3
    marker_offset: tuple[float, float, float] = (0.0, 0.0, 30.0)


class CalibSimWorld:
    def __init__(self, truth: Truth = Truth(), start=(0.0, 0.0, 150.0), table_z: float = 0.0, seed: int = 0,
                 voice_stop_at_s: float | None = None, dt: float = 0.002):
        self.tr = truth
        self.table_z = table_z
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.dt = dt
        self.p = np.asarray(start, float)
        self.speed = 0.0
        self.dir = np.array([1.0, 0.0, 0.0])
        self.mode = "idle"
        self.target = self.p.copy()
        self.v_set = 0.0
        self.pending: list[tuple[float, str, object]] = []
        self.js: list[tuple[float, np.ndarray]] = []
        self.next_js = 0.0
        self.voice_stop_at = voice_stop_at_s
        self.cam_world = SimWorld(Scene(table_z, []), seed=seed, l_cam_mm=truth.l_cam_mm, z_min_mm=truth.z_min_mm,
                                  noise=truth.noise)
        pose = look_down(*truth.fixed_xyz)
        pose[:3, :3] = pose[:3, :3] @ _rot(*truth.fixed_rpy)
        self.fixed_pose_true = pose
        self.k_fixed = k_matrix(C270)
        self.commands: list[tuple[float, str]] = []
        self._publish()

    # ------------------------------------------------------------ 시간
    def now(self) -> float:
        return self.t

    def wait(self, seconds: float) -> None:
        end = self.t + max(seconds, 0.0)
        while end - self.t > 1e-9:
            self._step(min(self.dt, end - self.t))
        self.t = max(self.t, end)          # 부동소수 찌꺼기로 호출한 쪽 반복이 안 끝나는 일 막기

    def _publish(self) -> None:
        self.js.append((self.t, self.p + self.rng.normal(0, self.tr.js_noise_mm, 3)))
        base = max(self.next_js, self.t - 1.0 / self.tr.js_rate_hz)   # 예정 시각 기준 (스텝 양자화가 쌓이지 않게)
        self.next_js = base + max(1e-4, 1.0 / self.tr.js_rate_hz + self.rng.normal(0, self.tr.js_jitter_s))
        cut = self.t - 6.0
        if self.js[0][0] < cut:
            self.js = [x for x in self.js if x[0] >= cut]

    def _step(self, dt: float) -> None:
        self.t += dt
        for ev in [e for e in self.pending if e[0] <= self.t]:
            self.pending.remove(ev)
            _, kind, payload = ev
            if kind == "move":
                self.target, self.v_set = payload
                self.mode = "move"
            else:
                self.mode = "stopping"
        a = self.tr.accel
        if self.mode == "move":
            e = self.target - self.p
            r = float(np.linalg.norm(e))
            if r < 1e-6:
                self.mode, self.speed = "idle", 0.0
            else:
                self.dir = e / r
                desired = min(self.v_set, np.sqrt(2 * a * r))
                self.speed += float(np.clip(desired - self.speed, -a * dt, a * dt))
                self.p = self.p + self.dir * min(self.speed * dt, r)
        elif self.mode == "stopping":
            self.speed = max(0.0, self.speed - a * dt)
            self.p = self.p + self.dir * self.speed * dt
            if self.speed == 0.0:
                self.mode = "idle"
        if self.t >= self.next_js:
            self._publish()

    # ------------------------------------------------------------ world_api.CalibWorld
    def joint_states(self):
        return list(self.js)

    def fk(self, q) -> np.ndarray:
        return np.asarray(q, float)

    def tcp(self) -> np.ndarray:
        return self.js[-1][1].copy()

    def move_async(self, target_xyz, speed_mm_s: float) -> float:
        self.pending.append((self.t + self.tr.cmd_latency_s, "move", (np.asarray(target_xyz, float), float(speed_mm_s))))
        self.commands.append((self.t, "move"))
        return self.t

    def stop(self) -> float:
        self.pending = [e for e in self.pending if e[1] != "move"]
        self.pending.append((self.t + self.tr.stop_latency_s, "stop", None))
        self.commands.append((self.t, "stop"))
        return self.t

    def wrist_depth(self):
        d, pose = self.cam_world.wrist_depth(self.p)
        return d, pose, self.t

    def fixed_marker_pixel(self):
        x = np.append(self.p + np.asarray(self.tr.marker_offset), 1.0)
        c = np.linalg.inv(self.fixed_pose_true) @ x
        if c[2] <= 0:
            return None
        uv = (self.k_fixed @ (c[:3] / c[2]))[:2] + self.rng.normal(0, self.tr.pixel_noise, 2)
        if not (0 <= uv[0] < C270.width and 0 <= uv[1] < C270.height):
            return None
        return uv

    def stop_requested(self) -> bool:
        return self.voice_stop_at is not None and self.t >= self.voice_stop_at
