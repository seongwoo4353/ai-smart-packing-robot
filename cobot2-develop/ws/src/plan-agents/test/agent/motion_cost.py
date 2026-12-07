"""로봇 움직임 비용: 같은 상자에 다 들어가는 여러 계획 중 '가장 작게 움직이는' 것을 고르기 위한 계산.

경로 모델 (선반 좌표계 mm, 제어 파트 동작 순서를 단순화)
  홈 → [물건마다] 집을 자리 위(이동 높이) → 내려가 잡기 → 올라옴
        → (밀어서 세우기 · 눕히기면) 멈춤턱 위 → 내려가 밀기 · 다시 잡기 → 올라옴
        → 놓을 자리 위 → 내려가 놓기 → 올라옴 → 다음 물건 … → 홈
  이동 높이 = 상자 벽 높이 + 쥔 물건 높이 + clearance (robot.yaml 규칙과 같은 생각)
  손목 회전 = 집을 때 물건 방향 ↔ 놓을 때 방향 차이 (평행 그리퍼라 180° 대칭 → 0~90°)

비용(초) = 이동 거리 / TCP 속도 + 손목 회전 / 회전 속도 + 잡기·놓기 횟수 × grip_s + 세우기 횟수 × tip_s
값은 모두 가정(설정 파일 motion_cost) → 순위 비교용이지 실제 시간 예측이 아니다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from core.bin_packing import Placement


@dataclass
class MotionCost:
    seconds: float
    path_mm: float
    wrist_deg: float
    n_tip: int
    per_step: list[dict] = field(default_factory=list)
    waypoints: list[list[float]] = field(default_factory=list)   # [x, y, z, step] (시각화용, step 0 = 홈)

    def as_dict(self, with_path: bool = False) -> dict:
        d = {"est_seconds": round(self.seconds, 1), "path_mm": round(self.path_mm), "wrist_deg": round(self.wrist_deg),
             "tips": self.n_tip, "per_step": self.per_step}
        if with_path:
            d["waypoints"] = self.waypoints
        return d


def _fold_parallel(deg: float) -> float:
    d = abs((deg + 180.0) % 360.0 - 180.0)
    return min(d, 180.0 - d)


class MotionModel:
    def __init__(self, cfg: dict, box_height_mm: float):
        ws = cfg.get("workspace", {})
        mc = cfg.get("motion_cost", {})
        self.home = [float(v) for v in ws.get("home_tcp_mm", [367.4, 3.1, 219.3])]
        self.box_origin = [float(v) for v in ws.get("box_origin_mm", [450.0, -300.0, 0.0])]
        self.box_yaw = math.radians(float(ws.get("box_yaw_deg", 0.0)))
        self.stopper = [float(v) for v in ws.get("stopper_mm", [400.0, -50.0])]
        self.clear = float(ws.get("clearance_mm", 30.0))
        self.box_h = box_height_mm
        self.v = float(mc.get("tcp_speed_mm_s", 150.0))
        self.w = float(mc.get("wrist_deg_s", 30.0))
        self.grip_s = float(mc.get("grip_s", 1.5))
        self.tip_s = float(mc.get("tip_s", 10.0))

    def box_to_shelf(self, x: float, y: float, z: float) -> list[float]:
        c, s = math.cos(self.box_yaw), math.sin(self.box_yaw)
        return [self.box_origin[0] + c * x - s * y, self.box_origin[1] + s * x + c * y, self.box_origin[2] + z]

    def segment(self, pl: Placement, picks: dict[str, dict]):
        """물건 하나: (집으러 가는 첫 점, 놓고 올라온 끝 점, 그 사이 이동 mm) → 경로 순서 최적화용."""
        c = self.cost([pl], picks)
        start, end = c.waypoints[1][:3], c.waypoints[-2][:3]
        inner = c.path_mm - math.dist(self.home, start) - math.dist(end, self.home)
        return start, end, inner

    def cost(self, placements: list[Placement], picks: dict[str, dict], n_fixed: int = 0) -> MotionCost:
        """placements 순서대로 집어 놓을 때의 비용. picks[instance_id] = {xy:[x,y], yaw_deg, height_mm}.
        n_fixed: 이미 놓인 물건 수 (부분 재계획 때, 이 물건들은 움직이지 않음)."""
        cur = list(self.home)
        wps: list[list[float]] = [[*cur, 0]]
        path = rot = 0.0
        n_tip = 0
        per = []

        def go(p, step):
            nonlocal cur, path
            path += math.dist(cur, p)
            cur = list(p)
            wps.append([round(v, 1) for v in p] + [step])

        for k, pl in enumerate(placements[n_fixed:], start=n_fixed + 1):
            it = pl.item
            pk = picks.get(it.instance_id) or {"xy": self.home[:2], "yaw_deg": 0.0, "height_mm": it.dims_mm[2]}
            h_hold = max(pl.size_mm[2], pk.get("height_mm", it.dims_mm[2]))
            transit = self.box_h + h_hold + self.clear          # 쥔 물건 아래가 상자 벽을 넘는 높이
            p0 = path
            # 집기
            grasp_z = pk.get("height_mm", it.dims_mm[2])
            go([pk["xy"][0], pk["xy"][1], transit], k)
            go([pk["xy"][0], pk["xy"][1], grasp_z], k)
            go([pk["xy"][0], pk["xy"][1], transit], k)
            # 밀어서 세우기 · 눕히기
            if pl.tipped:
                n_tip += 1
                go([self.stopper[0], self.stopper[1], transit], k)
                go([self.stopper[0], self.stopper[1], h_hold], k)
                go([self.stopper[0], self.stopper[1], transit], k)
            # 놓기
            cx, cy = pl.pos_mm[0] + pl.size_mm[0] / 2, pl.pos_mm[1] + pl.size_mm[1] / 2
            top = self.box_to_shelf(cx, cy, pl.pos_mm[2] + pl.size_mm[2])
            go([top[0], top[1], transit], k)
            go(top, k)
            go([top[0], top[1], transit], k)
            # 손목: 놓을 때 긴 변 방향 = 상자 yaw + (0° 또는 90°). 세운 물건은 다시 잡을 때 맞춘다고 보고 0
            place_yaw = math.degrees(self.box_yaw) + (pl.yaw_in_box_deg or 0.0)
            dr = 0.0 if pl.tipped else _fold_parallel(place_yaw - pk.get("yaw_deg", 0.0))
            rot += dr
            per.append({"step": k, "instance_id": it.instance_id, "path_mm": round(path - p0),
                        "wrist_deg": round(dr), "tipped": pl.tipped})
        go(self.home, len(placements) + 1)
        n_ops = len(placements) - n_fixed
        sec = path / self.v + rot / self.w + 2 * n_ops * self.grip_s + n_tip * self.tip_s
        return MotionCost(sec, path, rot, n_tip, per, wps)
