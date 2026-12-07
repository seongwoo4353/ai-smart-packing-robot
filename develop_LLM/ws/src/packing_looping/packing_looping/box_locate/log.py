"""상자 이동 기록 (docs/2026-12-03-상자찾기-설계.md E): 상자 찾기 한 번 = 문서 하나 + 주문 끝 요약.

문서는 emit 으로 버스(Ev.BOX_EVENT)에 내보내고, 화면 서버가 MongoDB `LoopingBoxEvent` 에 쓴다 (제어와 무관).
"""
from __future__ import annotations

import math
import time
import uuid
from typing import Callable

from .frame import BoxPose, delta


def _p(p: BoxPose | None):
    return None if p is None else [round(p.x, 1), round(p.y, 1), round(math.degrees(p.yaw), 2)]


class BoxEventLog:
    def __init__(self, emit: Callable[[dict], None], clock_wall: Callable[[], float] = time.time):
        self.emit, self.clock_wall = emit, clock_wall
        self.start_order("")

    def start_order(self, order_id: str, run_id: str = "") -> None:
        self.order_id, self.run_id = order_id, run_id
        self.moves, self.total_mm, self.refixes, self.humans, self.not_found = 0, 0.0, 0, 0, 0
        self.first: BoxPose | None = None
        self.last: BoxPose | None = None

    def note_refix(self) -> None:
        self.refixes += 1

    def note_human(self) -> None:
        self.humans += 1

    def record(self, when: str, decision: str, from_pose: BoxPose, to_pose: BoxPose | None, measured: dict,
               items: dict, step: int, items_in_box: int, why: str) -> dict:
        d = delta(from_pose, to_pose) if to_pose is not None else (0.0, 0.0, 0.0, 0.0)
        if self.first is None:
            self.first = from_pose
        if decision == "follow":
            self.moves += 1
            self.total_mm += d[2]
            self.last = to_pose
        elif self.last is None:
            self.last = from_pose
        if decision == "not_found":
            self.not_found += 1
        doc = {"event_id": uuid.uuid4().hex, "wall_time": self.clock_wall(), "order_id": self.order_id,
               "run_id": self.run_id, "when": when, "step": int(step), "items_in_box": int(items_in_box),
               "from_pose": _p(from_pose), "to_pose": _p(to_pose), "delta": [round(v, 1) for v in d],
               "decision": decision, "measured": measured, "items": dict(items), "move_count": self.moves, "why": why}
        self.emit(doc)
        return doc

    def summary(self, end: str) -> dict:
        doc = {"event_id": uuid.uuid4().hex, "wall_time": self.clock_wall(), "order_id": self.order_id,
               "run_id": self.run_id, "when": "summary", "end": end, "moves": self.moves,
               "total_mm": round(self.total_mm, 1), "first_pose": _p(self.first), "last_pose": _p(self.last),
               "refixes": self.refixes, "human_calls": self.humans, "not_found": self.not_found}
        self.emit(doc)
        return doc


def attach(bus, clock: Callable[[], float]) -> BoxEventLog:
    """버스에 잇기: 문서는 Ev.BOX_EVENT 로, 주문 시작 · 다시 집기 · 사람 호출을 세고, 주문 끝(FINISHED)에 요약."""
    from ..contracts import Ev, Event
    lg = BoxEventLog(lambda doc: bus.publish(Ev.BOX_EVENT, Event(Ev.BOX_EVENT, clock(), lg.order_id, 0, doc)))
    bus.subscribe(Ev.ORDER, lambda ev: lg.start_order(ev.order_id or "", str((ev.data or {}).get("run_id", "") or "")))
    bus.subscribe(Ev.EXEC_STEP, lambda ev: getattr(ev.data, "refix", False) and lg.note_refix())

    def on_stage(ev) -> None:
        d = ev.data or {}
        if d.get("to") == "PAUSED" and d.get("from") != "PAUSED" and d.get("needs_human"):
            lg.note_human()
    bus.subscribe(Ev.STAGE, on_stage)
    bus.subscribe(Ev.FINISHED, lambda ev: lg.summary(str((ev.data or {}).get("stage", "")).lower()))
    return lg


def dump_locate(dump_dir: str, frames: list, views: list, points, pose0, inner, wall_top: float, thr: float,
                mode: str, found, order_id: str = "", now: float | None = None) -> str:
    """상자 찾기 원자료 → <dump_dir>/box_<시각>_<mode>.npz. 반환: 경로 (실패하면 "" — 제어는 계속).
    frames: 쓴 DepthFrame 들, views[i] = i 번째 프레임이 몇 번째 시점(1부터)인지. 깊이는 uint16 mm (보정 전 원본)."""
    import os
    import numpy as np
    try:
        d = os.path.expanduser(dump_dir)
        os.makedirs(d, exist_ok=True)
        t = time.localtime(now if now is not None else time.time())
        path = os.path.join(d, f"box_{time.strftime('%Y%m%d-%H%M%S', t)}_{mode}_{uuid.uuid4().hex[:4]}.npz")
        dep = [np.nan_to_num(np.asarray(f.depth_mm, float), nan=0.0).clip(0, 65535).astype(np.uint16) for f in frames]
        k = [[float(f.intr.fx), float(f.intr.fy), float(f.intr.cx), float(f.intr.cy)] for f in frames]
        sides = [int((found.sides or {}).get(s, 0)) for s in ("x0", "x1", "y0", "y1")]
        np.savez_compressed(
            path,
            depth=np.stack(dep) if dep else np.zeros((0, 0, 0), np.uint16),
            T_base_cam=np.array([np.asarray(f.T_base_cam, float) for f in frames]).reshape(-1, 4, 4),
            intr=np.array(k, float).reshape(-1, 4),
            z_add_mm=np.array([float(getattr(f, "z_add_mm", 0.0)) for f in frames], float),
            speed=np.array([float(f.speed) for f in frames], float),
            view=np.array(views, int),
            points=np.asarray(points, np.float32).reshape(-1, 3),
            pose0=np.array([pose0.x, pose0.y, math.degrees(pose0.yaw)], float),
            inner=np.array([float(inner[0]), float(inner[1])], float),
            wall_top=np.float64(wall_top), thr=np.float64(thr), mode=np.str_(mode), order_id=np.str_(order_id),
            result=np.str_(f"{found.status}: {found.why}"), sides=np.array(sides, int))
        return path
    except Exception:
        return ""
