"""world:=real 연결부: 실물 손목 카메라 · 상품 · 상자 · 주문 → 지휘(Conductor) 입력.

catalog_from_seed  packing_planner 상품 시드(ProductInfo) → {검출 클래스 이름: Product}  (product_name = 검출 클래스 이름)
boxes_from_seed    mongo_seed.json boxes → [Box(box_id, (length, width, height))]
order_names        /order JSON → (order_id, {상품 이름: 수량})  product_id 도 이름도 받음 (packing_planner.order_json.parse_order)
RealObserver       카메라 콜백이 on_frame 으로 넣은 최신 영상 → 지휘가 observe() 로 꺼냄
                   새 영상 없음 · 찍은 순간 자세 없음 → None (지휘가 건너뜀). 한 영상은 한 번만 씀.
                   영상 시각 = 이 프로세스가 받은 시각 (time.monotonic). 카메라 지연은 S7 측정(Δt)으로 보정 예정.
"""
from __future__ import annotations

import json
import threading
import time
from typing import Callable, Optional

import numpy as np

from ..adapters import Product
from ..planning.bin_packing import Box

from .observe import t_base_cam, to_pack_detections


def catalog_from_seed(products: dict) -> dict[str, Product]:
    return {p.product_name: Product((float(p.length_mm), float(p.width_mm), float(p.height_mm)), float(p.weight_g),
                                    temperature=p.temperature, valuable=bool(p.is_valuable), fragility=float(p.fragility))
            for p in products.values()}


def boxes_from_seed(seed: dict) -> list[Box]:
    return [Box(str(b["box_id"]), (float(b["length"]), float(b["width"]), float(b["height"]))) for b in seed["boxes"]]


def box_frames_from_seed(seed: dict) -> dict[str, dict]:
    """상자 실측 꼭짓점 (mongo_seed boxes[].corners, TP 손끝으로 잰 바닥 꼭짓점) → {box_id: 자리}.
    자리 = origin (x · y 가 가장 작은 꼭짓점, 바닥 z = 꼭짓점 평균), yaw_deg (그 꼭짓점에서 긴 변 방향).
    계획(make_plan)은 상자가 BASE 축과 나란하다고 본다 → yaw 는 확인용 (큰 상자는 0.06°, 1호 −0.57°).
    꼭짓점이 없는 상자는 뺀다 (자리를 모르는 상자에 넣지 않음)."""
    import math
    out = {}
    for b in seed.get("boxes", []):
        cs = [(float(c["x"]), float(c["y"]), float(c["z"])) for c in b.get("corners", []) or []]
        if len(cs) != 4:
            continue
        o = min(cs, key=lambda c: c[0] + c[1])
        rest = sorted((c for c in cs if c is not o), key=lambda c: math.dist(c[:2], o[:2]))
        a, bb = rest[0], rest[1]                       # 가까운 두 꼭짓점 = 두 변 끝
        long_end = bb if math.dist(bb[:2], o[:2]) >= math.dist(a[:2], o[:2]) else a
        yaw = math.degrees(math.atan2(long_end[1] - o[1], long_end[0] - o[0]))
        out[str(b["box_id"])] = {"origin": (o[0], o[1], sum(c[2] for c in cs) / 4.0), "yaw_deg": yaw,
                                 "measured_mm": (math.dist(long_end[:2], o[:2]),
                                                 math.dist((a if long_end is bb else bb)[:2], o[:2]))}
    return out


def order_names(order_json: str, products: dict) -> tuple[str, dict[str, int]]:
    from ..seed.order_json import parse_order
    po = parse_order(json.loads(order_json))
    by_name = {p.product_name: p.product_name for p in products.values()}
    by_name.update({pid: p.product_name for pid, p in products.items()})
    out: dict[str, int] = {}
    for k, n in po.names.items():
        if k not in by_name:
            raise ValueError(f"모르는 상품: {k}")
        out[by_name[k]] = out.get(by_name[k], 0) + int(n)
    return po.order_id, out


class RealObserver:
    """카메라 콜백이 on_frame 으로 넣은 최신 짝(컬러 · 깊이) → 검출 스레드가 () 로 꺼내 Observation 을 만든다.
    칸이 하나뿐이라 밀린 프레임은 덮여 버려진다 (오래된 프레임을 쌓아 차례로 처리하지 않음).
    시각은 전부 monotonic: t_cap = 찍은 시각 (header.stamp 를 바꾼 것), 자세도 그 시각으로 보간한다."""

    def __init__(self, poses, detect: Callable[[np.ndarray], list], tcp_to_camera, vcfg, scfg,
                 dims_of: Optional[Callable[[str], Optional[tuple]]] = None, alias: Optional[dict] = None,
                 qcfg=None, clock: Callable[[], float] = time.monotonic):
        from .observe import FrameQualityConfig
        self.poses, self.detect, self.tcp_to_camera = poses, detect, np.asarray(tcp_to_camera, float)
        self.alias = dict(alias or {})
        self.vcfg, self.scfg, self.dims_of = vcfg, scfg, dims_of
        self.qcfg = qcfg or FrameQualityConfig()
        self.clock = clock
        self._frame = None
        self._used_id = None
        self._n = 0
        self.viz = None
        self.last = None                                 # 마지막 Observation (진단)
        self.notes: list[str] = []
        self._lock = threading.Lock()

    def on_frame(self, t_cap: float, bgr: np.ndarray, depth_mm: np.ndarray, ci, t_recv: Optional[float] = None,
                 dt_cd_s: Optional[float] = 0.0) -> None:
        with self._lock:
            self._n += 1
            self._frame = (self._n, float(t_cap), float(t_recv if t_recv is not None else t_cap), bgr, depth_mm, ci,
                           dt_cd_s)

    def __call__(self):
        from .observe import Observation, camera_motion, classify
        with self._lock:
            fr = self._frame
        if fr is None or fr[0] == self._used_id:
            return None
        fid, t, t_recv, bgr, depth, ci, dt_cd = fr
        self._used_id = fid
        posx = self.poses.at(t)
        ob = Observation(t_cap=t, t_recv=t_recv, frame_id=fid, dt_cd_s=dt_cd, posx=posx)
        lt = self.poses.latest_t()
        if posx is not None and lt is not None:
            ob.pose_t = (t, lt)
        q = self.qcfg
        v, w, _why = camera_motion(self.poses, t, self.tcp_to_camera, q.diff_h_s, q.max_pose_gap_s)
        ob.cam_v_mm_s, ob.cam_w_deg_s = v, w
        d = np.asarray(depth)
        ob.depth_valid = float(np.count_nonzero(d)) / max(1, d.size)
        raw = self.detect(bgr)
        self.viz = (t, bgr, depth, ci, posx, raw)        # 화면용 (자세를 몰라도 영상 · 검출은 보여 줌)
        classify(ob, q)
        if posx is not None:
            ob.T_base_cam = t_base_cam(posx, self.tcp_to_camera)
            ob.depth = np.asarray(depth, float)
            ob.z_add_mm = float(getattr(self.vcfg, "z_correction_mm", 0.0) or 0.0)   # 물건 인식과 같은 높이 보정
            if ob.quality != "bad" and raw:
                ob.dets, self.notes = to_pack_detections(raw, depth, ci, posx, self.vcfg, self.scfg, self.dims_of,
                                                          self.alias, excluded=ob.excluded_px)
            elif raw:
                ob.excluded_px = [tuple(float(v) for v in r.bbox) for r in raw]
            ex = set(ob.excluded_px)
            ob.excluded_named = [(self.alias.get(r.class_name, r.class_name), tuple(float(v) for v in r.bbox))
                                 for r in raw if tuple(float(v) for v in r.bbox) in ex]
        ob.t_proc = self.clock()
        self.last = ob
        return ob


class DsrKin:
    """ObserveMover 가 쓰는 두산 호출 (hw/robot.DoosanRobot). DSR_ROBOT2 는 한 노드로 spin 하므로 그리퍼 스레드와
    같은 잠금으로 한 번에 하나만 부른다. 정지(move_stop)는 새 컨텍스트로 보내 잠금 없이 (movejx 가 잠금을 쥐고 있음)."""

    def __init__(self, doosan, lock: threading.Lock):
        self.d, self.lock = doosan, lock

    def current_posj(self):
        with self.lock:
            return self.d.current_posj()

    def solution_space(self):
        with self.lock:
            return self.d.solution_space_or_none()

    def ikin(self, posx, sol):
        with self.lock:
            return self.d.ikin_posj(posx, sol)

    def fkin(self, posj):
        with self.lock:
            return self.d.fkin_posx(posj)

    def movejx(self, posx, vel, acc, sol) -> bool:
        with self.lock:
            return self.d.movejx_once(posx, vel, acc, sol)

    def movej(self, posj, vel, acc) -> bool:
        with self.lock:
            return self.d.movej_once(posj, vel, acc)

    def stop(self) -> None:
        self.d.stop()


def locked_functions(funcs: dict, lock: threading.Lock) -> dict:
    """그리퍼에 넘길 두산 함수들을 같은 잠금으로 감쌈 (상수는 그대로)."""
    def wrap(f):
        def g(*a, **k):
            with lock:
                return f(*a, **k)
        return g
    return {k: (wrap(v) if callable(v) else v) for k, v in funcs.items()}


def workspace_problem(gcfg):
    """GuardConfig → posx 의 작업 공간 문제 설명 (없으면 ""). xy 상자 · 도달 반경 · 천장 (TCP z)."""
    import math

    def f(p) -> str:
        x, y, z = float(p[0]), float(p[1]), float(p[2])
        x0, x1, y0, y1 = gcfg.box[:4]
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return f"xy ({x:.0f}, {y:.0f}) 가 상자 x {x0:.0f}~{x1:.0f} y {y0:.0f}~{y1:.0f} 밖"
        r = math.hypot(x, y)
        if gcfg.reach is not None and not gcfg.reach[0] <= r <= gcfg.reach[1]:
            return f"반경 {r:.0f} 가 {gcfg.reach[0]:.0f}~{gcfg.reach[1]:.0f} 밖"
        if gcfg.ceiling is not None and z > gcfg.ceiling(r):
            return f"TCP z {z:.0f} 가 그 반경의 천장 {gcfg.ceiling(r):.0f} 위"
        return ""
    return f


def observe_target(cs: dict, tcp_to_camera, table_z: float):
    """관찰 목표 posx 6개. camera_scan.observe_view {xy, tcp_z, wrist_deg} 가 있으면 카메라 광축이 xy 를 보도록 계산,
    없으면 observe_posx 전체 (위치 + 방향, 회전 버리지 않음). 둘 다 없으면 None."""
    from ..motion.observe_move import tcp_for_camera_view
    v = cs.get("observe_view")
    if v:
        return tcp_for_camera_view(v["xy"], float(v["tcp_z"]), float(v.get("wrist_deg", 180.0)), tcp_to_camera, table_z)
    return [float(x) for x in cs["observe_posx"]] if cs.get("observe_posx") else None
