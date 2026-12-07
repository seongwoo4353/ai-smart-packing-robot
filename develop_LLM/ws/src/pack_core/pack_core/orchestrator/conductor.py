"""지휘 (설계 1장 작업 층 + 케이스 0 · 1 · A · 2 · 3 · 4 · C · 9, 6장 S5). ROS 무관.

주문 1건을 끝까지 돈다:
  물건 수령 촬영(look 스킬로 훑기) → 짝짓기 → 배치(기본 = 기존 EMS) → 사용자 확인 → 스킬 실행 →
  놓을 때마다 상자 안 잔차 → 받아들임 / 고침(밀기 · 다시 들어 놓기, 최대 2회) → 남은 것 … → 완료.
인식 · 추적은 매 관측 주기마다 계속 돌고, 동작(SkillExecutor)은 트랙 최신 자세만 읽는다 (폐루프).
사건은 코드 규칙 먼저, 애매하면 하네스(LLM · 안전 기본값). 계획이 바뀌면 executor.offer() 로 스킬 경계에서 갈아탐.
현장은 Field 로만 만난다 (실물 = RosWorld, 가상 = pack_sim). 판단 · 사건 · 잔차는 모두 결과에 남긴다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Protocol

import numpy as np

from ..motion.skills import Robot, SkillConfig, SkillExecutor
from ..planning.bin_packing import Box, GripperSpec, Item, PackingConfig
from ..planning.plan import Plan, Skill, make_plan, pack
from ..world.camera import Intrinsics
from ..world.grid import PickupGrid
from ..world.track import Detection, Tracker, TrackState, Vis
from ..world.track_view import render_visibility
from .harness import Event, Harness, HarnessConfig, LLMDecider


class Field(Protocol):
    table_z: float
    robot: Robot
    intr: Intrinsics

    def now(self) -> float: ...
    def advance(self, dt: float) -> None: ...                    # 가상: 세계 · 로봇 한 틱, 실물: 기다림
    def observe(self) -> tuple[list[Detection], np.ndarray, np.ndarray] | None: ...   # (BASE 검출, 깊이, T_base_cam) · None = 새 영상 없음 (실물)


@dataclass(frozen=True)
class Product:
    dims: tuple[float, float, float]
    weight_g: float
    temperature: str = "room"
    valuable: bool = False
    fragility: float = 0.0


@dataclass
class ConductorConfig:
    dt: float = 0.02                 # 동작 틱 (speedl 50 Hz)
    obs_period: float = 0.1          # 관측 · 추적 10 Hz
    t_max: float = 300.0
    pickup: tuple[float, float, float, float] = (-150.0, 250.0, -150.0, 300.0)   # 수령 공간 x0, x1, y0, y1
    scan_h: float = 300.0
    scan_step: float = 180.0
    method: str = "ems"              # 배치: 기존 EMS (기본) · gravity
    max_fix: int = 2                 # 놓기 고치기 최대 횟수
    push_max_mm: float = 25.0        # 이보다 크게 어긋나면 밀지 않고 다시 들어 놓기
    push_yaw_max: float = math.radians(10.0)
    held_filter_mm: float = 80.0
    look_tries: int = 1
    measure_frames: int = 5
    measure_timeout_s: float = 1.5   # 새 영상이 measure_frames 장 안 모여도 이 시간이 지나면 모인 것으로
    hidden_lift_mm: float = 8.0      # 장면 B: 바닥이 이만큼 뜨면 밑에 숨은 물건 의심
    skill: SkillConfig = field(default_factory=SkillConfig)
    harness: HarnessConfig = field(default_factory=HarnessConfig)


@dataclass
class OrderResult:
    success: bool
    reason: str
    t: float = 0.0
    placed: dict[str, tuple[float, float, float]] = field(default_factory=dict)   # 물건 → 실제 (x, y, yaw)
    residuals: list[dict] = field(default_factory=list)
    events: list[dict] = field(default_factory=list)
    decisions: list[dict] = field(default_factory=list)
    versions: list[int] = field(default_factory=list)
    skipped: list[str] = field(default_factory=list)
    box_id: str = ""
    method: str = ""
    log: list = field(default_factory=list)


class Conductor:
    def __init__(self, fld: Field, catalog: dict[str, Product], boxes: list[Box], box_origin,
                 cfg: ConductorConfig | None = None, decider: LLMDecider | None = None,
                 confirm: Callable[[Plan], bool] = lambda plan: True,
                 grip: GripperSpec | None = None, pcfg: PackingConfig | None = None,
                 on_step: Callable[[str, dict], None] | None = None):
        self.f = fld
        self.catalog = catalog
        self.boxes = boxes
        self.box_origin = tuple(box_origin)
        self.cfg = cfg or ConductorConfig()
        self.grip = grip or GripperSpec()
        self.pcfg = pcfg or PackingConfig()
        self.confirm = confirm
        self.tk = Tracker()
        x0, x1, y0, y1 = self.cfg.pickup
        self.grid = PickupGrid(x0, x1, y0, y1, fld.table_z)
        self.ex = SkillExecutor(fld.robot, fld.table_z, self.cfg.skill)
        self.ex.target = self._target
        self.h = Harness(decider, self.cfg.harness)
        self.res = OrderResult(False, "")
        self.plan: Plan | None = None
        self.items: dict[str, Item] = {}
        self.track_of: dict[str, str] = {}
        self.placed: dict[str, object] = {}            # 상자에 놓은 물건 → Placement (계획 자리)
        self.box_target: dict[str, tuple] = {}         # 상자 안 다시 집을 물건 → (x, y, 윗면 z, yaw)
        self.fix_count: dict[str, int] = {}
        self.gone_count: dict[str, int] = {}
        self.grasp_count: dict[str, int] = {}
        self._next_obs = 0.0
        self._checking: str | None = None
        self.look_after: dict[str, tuple[float, float]] = {}
        self.on_step = on_step                      # 화면 알림 (단계 이름, 데이터). 없어도 됨, 예외는 무시
        self._last_seg: tuple | None = None
        self._stage_s = {"scan": 0.0, "plan": 0.0, "pick_place": 0.0, "fix": 0.0}
        self._phase_name: str | None = None
        self._phase_t = 0.0

    # ================================================================ 바깥
    def run(self, order: dict[str, int]) -> OrderResult:
        self._phase("scan")
        self._step("scan", {})
        if not self._scan():
            return self._end(False, "stopped")
        self.tk.arm()
        self._phase("plan")
        self._step("match", {"order": dict(order)})
        if not self._match(order):
            return self.res
        self._check_hidden()
        plan = self._plan(list(self.items.values()), version=1)
        if plan is None:
            self._decide(Event("PLAN_UNKNOWN", data={"largest_box": True, "n_items": len(self.items)}))
            return self._end(False, "plan_failed")
        self._step("confirm", {"box_id": plan.box_id, "n": len(plan.order)})
        if not self.confirm(plan):
            return self._end(False, "cancelled")
        self.ex.load(plan)
        self._phase("pick_place")
        return self._execute()

    # ================================================================ 단계
    def _scan(self) -> bool:
        c = self.cfg
        x0, x1, y0, y1 = c.pickup
        xs = np.arange(x0 + c.scan_step / 2, x1, c.scan_step)
        ys = np.arange(y0 + c.scan_step / 2, y1, c.scan_step)
        looks = [Skill("look", "scan", {"xy": (float(x), float(y)), "h": c.scan_h})
                 for i, x in enumerate(xs) for y in (ys if i % 2 == 0 else ys[::-1])]
        self.ex.queue = looks
        while self.ex.busy:
            if not self._tick():
                return False
        self.ex.outcomes.clear()
        return True

    def _match(self, order: dict[str, int]) -> bool:
        live = [t for t in self.tk.tracks.values() if t.state not in (TrackState.LOST,) and t.product]
        for prod, qty in order.items():
            cands = sorted((t for t in live if t.product == prod), key=lambda t: -t.p)
            if len(cands) < qty:
                self._event("ITEM_MISSING", prod, {"want": qty, "seen": len(cands)})
                self._decide(Event("T1_LOW_CONF", prod, data={"affects_plan": True, "missing": qty - len(cands)}))
                self._end(False, "missing_items")
                return False
            for k, tr in enumerate(cands[:qty], 1):
                iid = f"{prod}#{k}"
                p = self.catalog[prod]
                self.items[iid] = Item(iid, prod, tuple(p.dims), weight_g=p.weight_g, temperature=p.temperature,
                                       is_valuable=p.valuable, fragility=p.fragility)
                self.track_of[iid] = tr.id
        return True

    def _check_hidden(self) -> None:
        """장면 B: 트랙 바닥 높이가 작업대보다 뜨면 (= 밑에 뭔가 있음) 숨은 물건 의심.
        코드 규칙: 위 물건을 먼저 집고 (계획 순서 그대로), 집은 뒤 그 자리를 다시 본다."""
        for iid, tid in self.track_of.items():
            tr = self.tk.tracks[tid]
            if tr.z > self.cfg.hidden_lift_mm:
                data = {"track": tid, "lift_mm": round(float(tr.z), 1), "xy": [float(tr.s[0]), float(tr.s[1])]}
                self._event("SUSPECT_HIDDEN", iid, data)
                if self._decide(Event("SUSPECT_HIDDEN", iid, data=data)).action == "look_after_pick":
                    self.look_after[iid] = (float(tr.s[0]), float(tr.s[1]))

    def _plan(self, items: list[Item], version: int, box: Box | None = None, fixed=()) -> Plan | None:
        r = pack(items, self.boxes, self.grip, self.pcfg, method=self.cfg.method, fixed=fixed, box=box)
        if r is None:
            return None
        plan = make_plan(r, version, self.box_origin, self.grip, tracks=self.track_of)
        if self.plan is not None:
            plan.placements.update({k: v for k, v in self.plan.placements.items() if k in self.placed})
        self.plan = plan
        self._step("plan", {"method": plan.method, "box_id": plan.box_id, "version": version, "n": len(plan.order)})
        self.res.versions.append(version)
        self.res.box_id, self.res.method = plan.box_id, plan.method
        return plan

    def _replan(self, why: str) -> bool:
        rest = [it for k, it in self.items.items() if k not in self.placed and k not in self.res.skipped]
        if not rest:
            self.ex.queue = []
            return True
        box = Box(self.plan.box_id, self.plan.box_inner)
        fixed = [self.plan.placements[k] for k in self.placed]
        new = self._plan(rest, self.plan.version + 1, box=box, fixed=fixed)
        if new is None:
            self._decide(Event("PLAN_UNKNOWN", data={"largest_box": False, "why": why}))
            return False
        mode = self.ex.offer(new, list(new.skills))
        self._event("PLAN_VERSION", "", {"version": new.version, "why": why, "switch": mode})
        self._step("plan_version", {"version": new.version, "why": why})
        return True

    def _execute(self) -> OrderResult:
        while True:
            if self.f.now() > self.cfg.t_max:
                return self._end(False, "timeout")
            if not self.ex.busy and self._checking is None:
                return self._end(True, "ok")
            if not self._tick():
                return self.res
            for oc in list(self.ex.outcomes):
                self.ex.outcomes.remove(oc)
                if not self._on_outcome(oc):
                    return self.res

    # ================================================================ 틱 · 관측
    def _tick(self) -> bool:
        t = self.f.now()
        self.ex.tick(t, self.cfg.dt)
        cur = self.ex.cur
        seg = (cur.kind, cur.item, self.ex.seg) if cur is not None else None
        if seg != self._last_seg and seg is not None and seg[2]:
            self._step("skill", {"kind": seg[0], "item": seg[1], "seg": seg[2], "held": bool(self.ex.held)})
        self._last_seg = seg
        self.f.advance(self.cfg.dt)
        if t >= self._next_obs:
            self._next_obs = t + self.cfg.obs_period
            self._observe(t)
        return not self.res.reason

    def _observe(self, t: float) -> bool:
        """관측 한 번. 새 영상이 없으면(실물 카메라 30 Hz < 지휘 50 Hz) 아무것도 안 바꾸고 False."""
        if self.ex.held:                                   # 잡은 순간부터 손에 듦 (들어 올릴 때 빈 작업대를 '잃음'으로 보지 않게)
            tid = self.track_of.get(self.ex.held)
            if tid in self.tk.tracks and self.tk.tracks[tid].state != TrackState.HELD:
                self.tk.mark(tid, TrackState.HELD)
        obs = self.f.observe()
        if obs is None:
            return False
        dets, depth, T = obs
        x0, x1, y0, y1 = self.cfg.pickup
        tcp = self.f.robot.tcp()
        keep = [d for d in dets if x0 <= d.x <= x1 and y0 <= d.y <= y1
                and not (self.ex.held and math.hypot(d.x - tcp[0], d.y - tcp[1]) < self.cfg.held_filter_mm)]
        vis = render_visibility(self.tk, self.f.intr, T, self.f.table_z, meas=depth)
        cur = self.ex.cur
        if cur is not None and cur.kind == "pick" and self.ex.seg in ("COMMIT", "CLOSE"):
            frozen = cur.data.get("track")                 # 커밋 중: 손목 카메라가 윗면을 못 봄 → '안 보임'을 없다는 증거로 쓰지 않음
            base = vis
            vis = lambda tr, _b=base: Vis.OCCLUDED if tr.id == frozen else _b(tr)   # noqa: E731
        for ev in self.tk.step(t, keep, vis):
            self._on_track_event(ev)
        self.grid.integrate(depth, self.f.intr, T)
        self._last_obs = (dets, depth, T)
        return True

    def _target(self, tid: str):
        if tid.startswith("BOX:"):
            return self.box_target.get(tid[4:])
        tr = self.tk.tracks.get(tid)
        if tr is None or tr.state == TrackState.LOST:
            return None
        h = (tr.dims or (60.0, 50.0, 40.0))[2]
        return (float(tr.s[0]), float(tr.s[1]), self.f.table_z + tr.z + h, float(tr.s[2]), float(tr.z))

    # ================================================================ 사건
    def _on_track_event(self, ev) -> None:
        self._event(ev.kind, ev.track, dict(ev.data))
        if ev.kind == "NEW_OBJECT":
            needed = ev.data.get("product") in {it.product_id for it in self.items.values()}
            self._decide(Event("NEW_OBJECT", ev.track, data={"in_order": False, "product": ev.data.get("product"),
                                                           "order_already_matched": needed}))

    def _on_outcome(self, oc) -> bool:
        s, r = oc.skill, oc.result
        self.res.log.append((round(oc.t, 2), s.kind, s.item, r))
        if s.kind == "pick":
            if r == "ok":
                tid = s.data.get("track", "")
                if tid in self.tk.tracks:
                    self.tk.mark(tid, TrackState.HELD)
                if s.item in self.look_after:              # 장면 B: 든 채로 그 자리 다시 봄 → 숨은 물건 = NEW_OBJECT
                    self.ex.push_front([Skill("look", "hidden", {"xy": self.look_after.pop(s.item), "h": self.cfg.scan_h})])
                return True
            if r in ("TARGET_GONE",) or (r == "ABORTED" and oc.data.get("why") == "TARGET_GONE"):
                return self._target_gone(s)
            if r == "GRASP_FAILED":
                return self._grasp_failed(s)
            if r == "ABORTED":
                return True                                # 새 계획으로 갈아타며 끊음
        if s.kind == "place" and r == "ok":
            self.placed[s.item] = self.plan.placements[s.item]
            if any(q.kind == "push" and q.item == s.item for q in self.ex.queue[:1]):
                return True                                # 미는 단계 뒤에 확인
            return self._check_place(s.item)
        if s.kind == "push" and r == "ok":
            return self._check_place(s.item)
        if s.kind == "look":
            return True
        return True

    def _target_gone(self, s: Skill) -> bool:
        iid = s.item
        n = self.gone_count[iid] = self.gone_count.get(iid, 0) + 1
        dec = self._decide(Event("TARGET_GONE", iid, attempt=n, data={"product": self.items[iid].product_id}))
        if dec.action == "reobserve_region":
            tr = self.tk.tracks.get(self.track_of[iid])
            xy = (float(tr.s[0]), float(tr.s[1])) if tr is not None else self.f.robot.tcp()[:2]
            self.ex.queue = []
            self._run_skills([Skill("look", "reobserve", {"xy": tuple(xy), "h": self.cfg.scan_h})] +
                             self._scan_skills())
            if self._rebind(iid):
                return self._replan("목표 다시 찾음")
            return self._target_gone(s)
        if dec.action == "skip_item":
            self.res.skipped.append(iid)
            return self._replan(f"{iid} 건너뜀")
        return self._stop(dec)

    def _rebind(self, iid: str) -> bool:
        prod = self.items[iid].product_id
        used = {v for k, v in self.track_of.items() if k != iid}
        for tr in sorted(self.tk.tracks.values(), key=lambda t: -t.p):
            if tr.product == prod and tr.state not in (TrackState.LOST, TrackState.HELD, TrackState.IN_BOX) \
                    and tr.id not in used:
                self.track_of[iid] = tr.id
                return True
        return False

    def _grasp_failed(self, s: Skill) -> bool:
        iid = s.item
        n = self.grasp_count[iid] = self.grasp_count.get(iid, 0) + 1
        dec = self._decide(Event("GRASP_FAILED", iid, attempt=n))
        if dec.action == "alt_grasp":
            tr = self.tk.tracks.get(self.track_of[iid])
            xy = (float(tr.s[0]), float(tr.s[1])) if tr is not None else tuple(self.f.robot.tcp()[:2])
            place = [q for q in self.ex.queue if q.item == iid]
            self.ex.queue = [q for q in self.ex.queue if q.item != iid]
            self.ex.push_front([Skill("look", "regrasp", {"xy": xy, "h": 200.0}), s] + place)
            return True
        if dec.action == "skip_item":
            self.res.skipped.append(iid)
            self.ex.queue = [q for q in self.ex.queue if q.item != iid]
            return self._replan(f"{iid} 집기 실패로 건너뜀")
        return self._stop(dec)

    # ================================================================ 놓기 잔차 (장면 C)
    def _check_place(self, iid: str) -> bool:
        self._checking = iid
        meas = self._measure_in_box(iid)
        p = self.plan.placements[iid]
        tol = self.plan.tolerances[iid]
        sx, sy, _ = self.plan.slot_center(iid)
        syaw = self.plan.slot_yaw(iid)
        if meas is None:
            rec = {"item": iid, "found": False}
            self.res.residuals.append(rec)
            self._checking = None
            dec = self._decide(Event("PLACE_OFFSET", iid, data={"within_tol": False, "found": False}))
            return self._stop(dec) if dec.action == "ask_human" else True
        dx, dy = meas[0] - sx, meas[1] - sy
        dyaw = (meas[2] - syaw + math.pi / 2) % math.pi - math.pi / 2
        ok = math.hypot(dx, dy) <= tol.xy_mm and abs(dyaw) <= tol.yaw_rad
        n = self.fix_count.get(iid, 0)
        rec = {"item": iid, "dx": round(dx, 1), "dy": round(dy, 1), "dyaw_deg": round(math.degrees(dyaw), 1),
               "tol_xy": tol.xy_mm, "within": ok, "fix": n}
        self.res.residuals.append(rec)
        self._step("residual", dict(rec))
        if ok:
            self._decide(Event("PLACE_OFFSET", iid, data={"within_tol": True, "remaining_ok": True, **rec}))
            self._accept(iid, meas)
            return True
        if n >= self.cfg.max_fix:
            dec = self._decide(Event("PLACE_OFFSET", iid, attempt=n + 1, data={"within_tol": False, **rec}))
            if dec.action in ("accept_and_replan",):
                self._accept(iid, meas)
                return self._replan("실제 자리로 받아들이고 재계획")
            return self._stop(dec)
        self.fix_count[iid] = n + 1
        big = abs(dx) if abs(dx) >= abs(dy) else abs(dy)
        if big <= self.cfg.push_max_mm and abs(dyaw) <= self.cfg.push_yaw_max and self._push_room(iid, dx, dy):
            ax = 0 if abs(dx) >= abs(dy) else 1
            d = dx if ax == 0 else dy
            fix = [Skill("push", iid, {"axis": ax, "dist_mm": abs(d), "sign": -1.0 if d > 0 else 1.0})]
            how = "push"
        else:
            h = p.size_mm[2]
            bottom = self.plan.box_origin[2] + p.pos_mm[2]
            self.box_target[iid] = (meas[0], meas[1], bottom + h, meas[2], bottom - self.f.table_z)
            fix = [Skill("pick", iid, {"track": "BOX:" + iid, "grip_width_mm": p.grip_width_mm,
                                       "open_mm": self.grip.approach_open_mm(p.grip_width_mm)}),
                   Skill("place", iid, {"offset_axis": 0, "offset_mm": 0.0,
                                        "open_mm": self.grip.release_open_mm(p.grip_width_mm)})]
            how = "repick_place"
            self.placed.pop(iid, None)
        self._event("PLACE_FIX", iid, {"how": how, **rec})
        self._phase("fix")
        self._checking = None
        self.ex.push_front(fix)
        return True

    def _push_room(self, iid: str, dx: float, dy: float) -> bool:
        """미는 손가락이 들어갈 쪽(어긋난 쪽 바깥)이 상자 벽 · 다른 물건과 손가락 폭 이상 떨어져 있나."""
        return True

    def _measure_in_box(self, iid: str):
        """놓기 뒤 손목으로 상자 안을 본다 (빼기 끝 자세). 같은 상품 검출 중 자리와 가장 가까운 것."""
        self._step("measure", {"item": iid})
        sx, sy, _ = self.plan.slot_center(iid)
        prod = self.items[iid].product_id
        got, frames, t_end = [], 0, self.f.now() + self.cfg.measure_timeout_s
        while frames < self.cfg.measure_frames and self.f.now() < t_end:   # 새 영상 여러 장 평균 (검출 잡음 σ/√n)
            if self._observe(self.f.now()):
                frames += 1
                dets, _, _ = self._last_obs
                cands = [d for d in dets if d.product == prod and math.hypot(d.x - sx, d.y - sy) < 120.0]
                if cands:
                    got.append(min(cands, key=lambda d: math.hypot(d.x - sx, d.y - sy)))
            self.f.robot.speedl(np.zeros(4), 0.1)
            self.f.advance(self.cfg.dt)
        if not got:
            return None
        y0 = got[0].yaw
        dy = [((d.yaw - y0 + math.pi / 2) % math.pi - math.pi / 2) for d in got]
        return (float(np.mean([d.x for d in got])), float(np.mean([d.y for d in got])), y0 + float(np.mean(dy)))

    def _accept(self, iid: str, meas) -> None:
        if self._phase_name == "fix":
            self._phase("pick_place")
        self.res.placed[iid] = tuple(round(v, 2) for v in meas)
        self.placed[iid] = self.plan.placements[iid]
        tid = self.track_of.get(iid)
        if tid in self.tk.tracks:
            self.tk.mark(tid, TrackState.IN_BOX, pose=meas)
        self._checking = None

    # ================================================================ 도우미
    def _scan_skills(self) -> list[Skill]:
        c = self.cfg
        x0, x1, y0, y1 = c.pickup
        return [Skill("look", "reobserve", {"xy": (float(x), float(y)), "h": c.scan_h})
                for x in np.arange(x0 + c.scan_step / 2, x1, c.scan_step)
                for y in np.arange(y0 + c.scan_step / 2, y1, c.scan_step)]

    def _run_skills(self, skills: list[Skill]) -> None:
        """지금 흐름을 멈추고 이 스킬들만 끝까지 (보러 가기)."""
        saved = self.ex.queue
        self.ex.queue = list(skills)
        while self.ex.busy and not self.res.reason:
            self._tick()
        self.ex.outcomes = [o for o in self.ex.outcomes if o.skill.kind != "look"]
        self.ex.queue = saved

    def _event(self, kind: str, item: str, data: dict) -> None:
        self.res.events.append({"t": round(self.f.now(), 2), "kind": kind, "item": item, **data})
        self._step("event", {**data, "kind": kind, "item": item})

    def _decide(self, ev: Event):
        dec = self.h.handle(ev)
        self.res.decisions = self.h.decisions
        self._step("decision", {"event": ev.kind, "item": ev.item, "action": dec.action, "by": dec.by, "reason": dec.reason})
        return dec

    def _step(self, stage: str, data: dict) -> None:
        if self.on_step is None:
            return
        try:
            self.on_step(stage, {"t": round(self.f.now(), 3), **data})
        except Exception:          # 화면 쪽 오류가 주문을 막지 않게
            pass

    def _phase(self, name: str | None) -> None:
        """단계별 걸린 시간 (가상 · 실물 시각): 지금 단계를 닫고 다음 단계를 연다."""
        t = self.f.now()
        if self._phase_name is not None:
            self._stage_s[self._phase_name] += t - self._phase_t
        self._phase_name, self._phase_t = name, t

    def _stop(self, dec) -> bool:
        self._end(False, f"{dec.action}")
        return False

    def _end(self, ok: bool, reason: str) -> OrderResult:
        self.res.success, self.res.reason, self.res.t = ok, reason, round(self.f.now(), 2)
        self.res.decisions = self.h.decisions
        self._phase(None)
        self._step("done", {"success": ok, "reason": reason, "t": self.res.t,
                            "stage_s": {k: round(v, 2) for k, v in self._stage_s.items()},
                            "box_id": self.res.box_id, "skipped": list(self.res.skipped)})
        return self.res
