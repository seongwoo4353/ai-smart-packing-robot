"""가상 세계 (설계 S2): '진짜 장면'을 들고 가상 카메라 영상을 만들어 주고, 정해진 때에 고장을 넣는다.

로봇 코드(pack_core)는 진짜 장면을 모른다. 믿음(belief)만 들고, 이 세계가 주는 영상으로만 판단한다.
  손목 카메라 = TCP 위 l_cam(80 mm) 에서 아래를 봄 (D435i 를 단순화), z_min(110 mm) 보다 가까우면 깊이 0
  고정 카메라 = 작업대 위 1 m 에서 아래를 봄 (C270 을 단순화: 밝기 대신 높이 영상, 로봇은 그리지 않음 → 로봇 마스크 0)
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from pack_core.world.camera import Intrinsics, look_down
from pack_core.world.render import render_depth
from pack_core.world.residual import DepthNoise
from pack_core.world.scene import Obj, Scene

WRIST = Intrinsics(fx=160.0, fy=160.0, cx=79.5, cy=59.5, width=160, height=120)
FIXED = Intrinsics(fx=100.0, fy=100.0, cx=63.5, cy=47.5, width=128, height=96)
FIXED_POSE = look_down(0.0, 0.0, 1000.0)
ARM_EDGE_X = -700.0          # 사람 팔이 들어오는 작업대 끝 (고정 카메라 시야 밖까지)


@dataclass
class Fault:
    """kind: move · remove · add · hand_in · hand_out. add 는 obj 대신 add_obj. 발동 = TCP 높이가 at_height_mm 이하 또는 시각 at_time_s 이후."""
    kind: str
    obj: str = ""
    at_height_mm: float | None = None
    at_time_s: float | None = None
    dx: float = 0.0
    dy: float = 0.0
    dyaw: float = 0.0
    hand: Obj | None = None
    add_obj: Obj | None = None
    fired: bool = field(default=False, repr=False)


def _arm_for(hand: Obj) -> Obj:
    """손과 작업대 끝을 잇는 팔 (손보다 조금 낮게)."""
    x0 = hand.x - hand.dims[0] / 2
    length = x0 - ARM_EDGE_X
    return Obj("hand_arm", (length, 60.0, hand.dims[2] * 0.8), (x0 + ARM_EDGE_X) / 2, hand.y)


class SimWorld:
    def __init__(self, truth: Scene, faults=(), seed: int = 0, l_cam_mm: float = 80.0, z_min_mm: float = 110.0,
                 noise: DepthNoise = DepthNoise(subpixel=0.08, focal_px=640.0, baseline_mm=50.0, floor_mm=1.0)):
        self.truth = Scene(truth.table_z, list(truth.objects))
        self.faults = [replace(f, fired=False) for f in faults]   # 같은 Fault 를 여러 시행에 써도 따로 발동
        self.rng = np.random.default_rng(seed)
        self.l_cam = l_cam_mm
        self.z_min = z_min_mm
        self.noise = noise
        self.fired: list[str] = []
        self.fixed_background = self.fixed_image()
        b = np.zeros((FIXED.height, FIXED.width), bool)
        k = 6
        b[:k, :] = b[-k:, :] = b[:, :k] = b[:, -k:] = True
        self.fixed_band = b

    # -------------------------------------------------------------- 고장
    def step(self, t: float, tcp) -> None:
        for f in self.faults:
            if f.fired:
                continue
            due = (f.at_height_mm is not None and tcp[2] <= f.at_height_mm) or \
                  (f.at_time_s is not None and t >= f.at_time_s)
            if due:
                f.fired = True
                self._apply(f)
                self.fired.append(f"{t:.2f}s {f.kind} {f.obj}")

    def _apply(self, f: Fault) -> None:
        if f.kind == "move":
            self.truth = self.truth.with_obj(self.truth.get(f.obj).moved(f.dx, f.dy, f.dyaw))
        elif f.kind == "remove":
            self.truth = self.truth.without(f.obj)
        elif f.kind == "add":
            self.truth = self.truth.with_obj(f.add_obj)
        elif f.kind == "hand_in":
            self.truth = self.truth.with_obj(f.hand).with_obj(_arm_for(f.hand))
        elif f.kind == "hand_out":
            self.truth = self.truth.without("hand").without("hand_arm")
        else:
            raise ValueError(f.kind)

    # -------------------------------------------------------------- 카메라
    def wrist_pose(self, tcp) -> np.ndarray:
        return look_down(float(tcp[0]), float(tcp[1]), float(tcp[2]) + self.l_cam)

    def wrist_depth(self, tcp):
        """(깊이 mm, T_base_cam). 잡음 σ(z) 를 넣고 z_min 보다 가까운 곳은 0 (측정 안 됨)."""
        pose = self.wrist_pose(tcp)
        d, _ = render_depth(self.truth, WRIST, pose)
        d = d + self.rng.normal(0.0, 1.0, d.shape) * self.noise.sigma(d)
        d[d < self.z_min] = 0.0
        return d, pose

    def wrist_detect(self, tcp, min_px: int = 30, pos_sigma_mm: float = 2.0, yaw_sigma_rad: float = np.deg2rad(2.0)):
        """가상 검출기 (RF-DETR + 측정 자리): 손목 영상에 min_px 이상 보이는 물건마다 BASE Detection.
        손 · 팔은 검출하지 않는다 (모르는 물체). z_min 보다 가까워 깊이가 없는 픽셀은 못 봄.
        반환 (detections, 깊이 영상, T_base_cam)."""
        from pack_core.world.track import Detection
        pose = self.wrist_pose(tcp)
        d, lab = render_depth(self.truth, WRIST, pose)
        depth = d + self.rng.normal(0.0, 1.0, d.shape) * self.noise.sigma(d)
        depth[depth < self.z_min] = 0.0
        dets = []
        for k, ob in enumerate(self.truth.objects):
            if ob.id.startswith("hand"):
                continue
            if int(((lab == k) & (depth > 0)).sum()) < min_px:
                continue
            n = self.rng.normal(0.0, 1.0, 3)
            dets.append(Detection(ob.x + pos_sigma_mm * n[0], ob.y + pos_sigma_mm * n[1], ob.yaw + yaw_sigma_rad * n[2],
                                  ob.z, ob.id.split("#")[0], 0.95, tuple(ob.dims)))
        return dets, depth, pose

    def fixed_image(self) -> np.ndarray:
        """고정 카메라 높이 영상 (작업대 위 높이 mm). 실물에서는 C270 밝기 영상 자리."""
        d, _ = render_depth(self.truth, FIXED, FIXED_POSE)
        return FIXED_POSE[2, 3] - d

    # -------------------------------------------------------------- 판정 (진짜 장면을 보는 유일한 곳)
    def grasp_ok(self, tcp, yaw: float, obj_id: str, open_width_mm: float, tol_long_mm: float = 15.0,
                 tol_yaw_rad: float = np.deg2rad(10.0)) -> tuple[bool, str]:
        try:
            ob = self.truth.get(obj_id)
        except KeyError:
            return False, "missed"
        c, s = np.cos(ob.yaw), np.sin(ob.yaw)
        ex, ey = np.array([[c, s], [-s, c]]) @ (np.asarray(tcp[:2], float) - (ob.x, ob.y))
        dyaw = (yaw - ob.yaw + np.pi / 2) % np.pi - np.pi / 2
        clear = (open_width_mm - ob.dims[1]) / 2
        if abs(ey) > clear or abs(ex) > tol_long_mm or abs(dyaw) > tol_yaw_rad:
            return False, "missed"
        return True, "ok"
