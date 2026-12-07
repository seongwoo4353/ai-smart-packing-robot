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
from typing import Callable, Optional

import numpy as np

from pack_core.orchestrator.conductor import Product
from pack_core.planning.bin_packing import Box

from .observe import t_base_cam, to_pack_detections


def catalog_from_seed(products: dict) -> dict[str, Product]:
    return {p.product_name: Product((float(p.length_mm), float(p.width_mm), float(p.height_mm)), float(p.weight_g),
                                    temperature=p.temperature, valuable=bool(p.is_valuable), fragility=float(p.fragility))
            for p in products.values()}


def boxes_from_seed(seed: dict) -> list[Box]:
    return [Box(str(b["box_id"]), (float(b["length"]), float(b["width"]), float(b["height"]))) for b in seed["boxes"]]


def order_names(order_json: str, products: dict) -> tuple[str, dict[str, int]]:
    from packing_planner.order_json import parse_order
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
    def __init__(self, poses, detect: Callable[[np.ndarray], list], tcp_to_camera, vcfg, scfg,
                 dims_of: Optional[Callable[[str], Optional[tuple]]] = None):
        self.poses, self.detect, self.tcp_to_camera = poses, detect, np.asarray(tcp_to_camera, float)
        self.vcfg, self.scfg, self.dims_of = vcfg, scfg, dims_of
        self._frame = None
        self._used_t = None
        self.notes: list[str] = []
        self._lock = threading.Lock()

    def on_frame(self, t: float, bgr: np.ndarray, depth_mm: np.ndarray, ci) -> None:
        with self._lock:
            self._frame = (t, bgr, depth_mm, ci)

    def __call__(self):
        with self._lock:
            fr = self._frame
        if fr is None or fr[0] == self._used_t:
            return None
        t, bgr, depth, ci = fr
        self._used_t = t
        posx = self.poses.at(t)
        if posx is None:
            return None
        raw = self.detect(bgr)
        dets, self.notes = (to_pack_detections(raw, depth, ci, posx, self.vcfg, self.scfg, self.dims_of)
                            if raw else ([], []))
        return dets, np.asarray(depth, float), t_base_cam(posx, self.tcp_to_camera)
