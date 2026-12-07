"""포트 실제 구현: 가져온 코드(world · planning · motion)를 ports.py 약속에 맞춰 감싼다. ROS 무관.

  TrackerPerception  world/track.Tracker        → PerceptionPort  (검출을 feed 로 받고, 트랙을 Scene 으로)
  PackingPlanner     planning/plan.pack·make_plan → PlannerPort   (EMS 배치 · 상자 고르기 · 부분 재계획)
  SkillMotion        motion/skills.SkillExecutor  → MotionPort    (pick → place → push, 게이트 속도 = executor.scale)
  TrackVerifier      트랙 상태로 놓임 확인 (임시: 상자 안 잔차 측정 world/residual · completion 연결 전)
                     + 집기 직후 확인: 잡은 폭이 계획의 잡는 폭과 맞는가

좌표: 전부 BASE mm. 트랙 xyz = (x, y, 바닥 높이 z), Scene.Track.yaw = rad.
"""
from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass, replace
from typing import Callable, Iterable

from .box_check import BoxCheckConfig, BoxFrame, Expect
from .box_locate.frame import BoxPose, rect_aabb, to_box, wrap_pi
from .contracts import Outcome, Plan, PlanStep, Scene, Track
from .gate import GateOut
from .motion.skills import SkillConfig, SkillExecutor
from .motion.vector import ShapedRobot, ShaperConfig, VelocityShaper
from .planning.bin_packing import Box, GripperSpec, Item, PackingConfig
from .planning.plan import Plan as PackPlan
from .planning.plan import Skill, make_plan, pack
from .world.track import Detection, Tracker, TrackState, Vis, VisFn


class PlanError(Exception):
    """계획을 못 세운 이유 (사람이 읽는 말). short = 작업대에서 모자란 상품 {상품: 개수} (못 찾음일 때만)."""

    def __init__(self, msg: str, short: dict | None = None):
        super().__init__(msg)
        self.short = dict(short or {})


class PlanFailWhy(str):
    """PLAN_FAILED 이유 글 + 모자란 상품 수 (글로 쓰는 곳은 그대로 str)."""
    short: dict = {}

    def __new__(cls, text: str, short: dict | None = None):
        o = super().__new__(cls, text)
        o.short = dict(short or {})
        return o


@dataclass(frozen=True)
class Product:
    """상품 정보 (pack_core Conductor.Product 와 같은 모양)."""
    dims: tuple[float, float, float]
    weight_g: float
    temperature: str = "room"
    valuable: bool = False
    fragility: float = 0.0


# ===================================================================== 인지
class TrackerPerception:
    """검출(이미 BASE) → Tracker → Scene. 카메라 · 렌더 쪽이 feed() 를 부른다 (실물 = ros/observe.py)."""

    def __init__(self, pickup: tuple[float, float, float, float], tracker: Tracker | None = None,
                 held_xy: Callable[[], "tuple[float, float] | None"] = lambda: None, held_filter_mm: float = 80.0):
        self.tk = tracker or Tracker()
        self.pickup = pickup                      # 추적할 수령 공간 x0, x1, y0, y1 (상자 안은 확인 쪽이 본다)
        self.held_xy, self.held_filter_mm = held_xy, held_filter_mm
        self.t: float | None = None
        self.n_feed = 0                           # 넣은 프레임 수 (보이는 물건 세기: 새 프레임이 충분히 쌓였나)
        self.events: list = []                    # Tracker 사건 (NEW_OBJECT · TARGET_MOVED · TRACK_LOST) 기록
        self.v_still = 15.0                       # 이보다 느릴 때 찍은 프레임 = 정지 프레임 (집기 전 확인) [튜닝]
        self.still_t: list[float] = []            # 최근 정지 프레임 시각 (집기 전 확인: 요청 뒤 몇 장 봤나)
        self.edges: list[dict] = []               # 가장자리 · 점수 낮음으로 뺀 검출의 대략 위치 {t, product, x, y}
        # 상자 확인 (box_check.py): 상자 구역 안 검출은 추적기에 넣지 않고 따로 모음. box_region 은 assemble 이 정함
        self.box_region: Callable[[], "tuple[float, float, float, float] | None"] = lambda: None
        self.box_frames: deque = deque(maxlen=64)
        self.depth_frames: deque = deque(maxlen=6)    # 상자 찾기용 정지 깊이 프레임 (box_locate.depth.DepthFrame)
        self.intr = None                          # 카메라 내부값 · 마지막 프레임 카메라 자세 (실물: feed_observation 이 넣음)
        self.last_view = None
        # 든 물건 근처라 추적기에서 뺀 검출 중 작업대 위(바닥 높이 낮음)인 것 — 집은 자리에 물건이 그대로 있나 (못 잡음) 확인용
        self.under_held: deque = deque(maxlen=256)   # (t, product, x, y, z)
        self.under_z_max = 15.0                   # 바닥이 작업대에서 이 안이면 '작업대 위' (든 물건은 손끝 높이라 큼) [튜닝]

    def feed(self, t: float, dets: Iterable[Detection], vis: VisFn = lambda tr: Vis.VISIBLE,
             cam_speed: float = 0.0) -> list:
        x0, x1, y0, y1 = self.pickup
        self.n_feed += 1
        held = self.held_xy()
        dets = list(dets)
        keep = [d for d in dets if x0 <= d.x <= x1 and y0 <= d.y <= y1
                and not (held is not None and math.hypot(d.x - held[0], d.y - held[1]) < self.held_filter_mm)]
        if held is not None:
            for d in dets:
                if (x0 <= d.x <= x1 and y0 <= d.y <= y1 and abs(d.z) <= self.under_z_max
                        and math.hypot(d.x - held[0], d.y - held[1]) < self.held_filter_mm):
                    self.under_held.append((t, d.product, float(d.x), float(d.y), float(d.z)))
        br = self.box_region()
        if br is not None:                        # 상자 안 검출 → 상자 확인용 (든 물건 근처는 뺌)
            bx0, bx1, by0, by1 = br
            inbox = tuple(d for d in dets if bx0 <= d.x <= bx1 and by0 <= d.y <= by1
                          and not (held is not None and math.hypot(d.x - held[0], d.y - held[1]) < self.held_filter_mm))
            self.box_frames.append(BoxFrame(t, float(cam_speed), inbox, self.last_view))
        ev = self.tk.step(t, keep, vis, cam_speed)
        self.t = t
        if cam_speed <= self.v_still:
            self.still_t.append(t)
            del self.still_t[:-64]
        self.events += ev
        return ev

    def left_behind(self, product: str, xy, window_s: float = 1.0, r_mm: float = 30.0, min_hits: int = 3) -> int:
        """들어 올린 직후: 집은 자리(xy) r_mm 안에 같은 물건이 작업대 위에 그대로 보인 프레임 수 (최근 window_s 초).
        min_hits 보다 적으면 0 (한두 장 오검출 무시). 손가락에 가려 못 보면 0 — 보조 확인일 뿐."""
        if self.t is None:
            return 0
        since = self.t - window_s
        ts = {t for t, p, x, y, _ in self.under_held
              if t >= since and p == product and math.hypot(x - xy[0], y - xy[1]) <= r_mm}
        return len(ts) if len(ts) >= min_hits else 0

    def _scene(self) -> Scene:
        trs = tuple(Track(tr.id, tr.product or "", (float(tr.s[0]), float(tr.s[1]), float(tr.z)),
                          float(tr.s[2]), float(tr.p), tr.t)
                    for tr in self.tk.tracks.values()
                    if tr.state not in (TrackState.LOST, TrackState.NEW))
        return Scene(self.t or 0.0, trs)

    def latest(self, now: float) -> Scene | None:
        return None if self.t is None else self._scene()

    def observe(self, now: float) -> Scene:
        """TODO: 실물 재관측은 look 스킬로 훑은 뒤 장면. 지금은 추적 최신값."""
        return self._scene()

    def new_order(self) -> None:
        """새 주문은 새로 (사용자 12-02): 지난 주문이 상자에 넣은 트랙 · 상자 안 프레임을 지운다.
        손에 든 것으로 기억하던 트랙은 잃음으로, 임시 자리 트랙은 다시 측정으로 갱신되게 푼다."""
        for tid in [t for t, tr in self.tk.tracks.items() if tr.state == TrackState.IN_BOX]:
            del self.tk.tracks[tid]
        for tid, tr in self.tk.tracks.items():
            if tr.state == TrackState.HELD:
                self.tk.mark(tid, TrackState.LOST)
            elif tr.state == TrackState.STASHED:
                self.tk.release(tid)
        self.box_frames.clear()

    # ---------------------------------------------------------------- 상자 확인
    def box_frames_since(self, since: float, v_still: float | None = None) -> list:
        """since 뒤 찍힌, 카메라가 느릴 때(정지) 프레임. 상자 안 검출이 0개인 프레임도 포함 ('안 보임' 증거)."""
        v = self.v_still if v_still is None else v_still
        return [f for f in self.box_frames if f.t >= since and f.speed <= v]

    def add_depth(self, f) -> None:
        """상자 찾기용 깊이 프레임 (정지일 때만, 최근 몇 장만)."""
        if f.speed <= self.v_still:
            self.depth_frames.append(f)

    def depth_frames_since(self, since: float) -> list:
        return [f for f in self.depth_frames if f.t >= since]

    def move_in_box(self, a: BoxPose, b: BoxPose) -> int:
        """상자가 a → b 로 움직임: 상자 안 트랙을 상자 좌표 그대로 옮김 (높이 그대로). 옮긴 수."""
        from .box_locate.frame import move_point
        n = 0
        for tid, tr in self.tk.tracks.items():
            if tr.state == TrackState.IN_BOX:
                self.tk.mark(tid, TrackState.IN_BOX, move_point(a, b, float(tr.s[0]), float(tr.s[1]), float(tr.s[2])),
                             tr.z)
                n += 1
        return n

    def box_expects(self, table_z: float) -> list:
        """믿는 자리 = IN_BOX 트랙. 트랙 z 는 놓은 자리 바닥(BASE 절대) → 작업대 기준으로 바꿈 (검출 z 와 같게)."""
        out = []
        for tid, tr in self.tk.tracks.items():
            if tr.state == TrackState.IN_BOX:
                out.append(Expect(tid, tr.product or "", float(tr.s[0]), float(tr.s[1]), float(tr.s[2]),
                                  float(tr.z) - table_z, tuple(tr.dims or (60.0, 50.0, 40.0))))
        return out

    def set_box_pose(self, tid: str, x: float, y: float, yaw: float) -> None:
        """확인으로 잰 실제 자리로 믿는 자리를 고침 (높이는 그대로). 재계획 잠금(_lock)이 이 값을 씀."""
        if tid in self.tk.tracks:
            tr = self.tk.tracks[tid]
            self.tk.mark(tid, TrackState.IN_BOX, (x, y, yaw), tr.z)

    def fresh(self, tid: str, since: float, table_z: float, v_still: float = 15.0):
        """집기 직전 확인: since 뒤에 찍힌, 카메라가 느릴 때(≤ v_still mm/s) 실제 검출로 갱신된 트랙만 목표로.
        예측만 된 값 · 그 전 관측 · 빠를 때 관측은 None (마지막 위치를 새 관측처럼 쓰지 않음)."""
        tr = self.tk.tracks.get(tid)
        if tr is None or tr.state in (TrackState.LOST,) or tr.t_meas < since or tr.meas_speed > v_still:
            return None
        return self.target(tid, table_z)

    def relocate(self, product: str, since: float, avoid, cfg) -> tuple[str, tuple[float, float, float]] | None:
        """다시 찾기: 같은 상품의 작업대 트랙 중 since 뒤 실제 검출 · 보임 · 존재 확률 ≥ p_min · 수령 구역 안 ·
        avoid(다른 계획 단계가 쓰는 트랙) 밖인 것. 여럿이면 가장 최근에 본 것. → (트랙 id, xyz) | None."""
        x0, x1, y0, y1 = self.pickup
        best = None
        for tid, tr in self.tk.tracks.items():
            if tid in avoid or tr.product != product or tr.state != TrackState.VISIBLE:
                continue
            if tr.p < cfg.p_min or tr.t_meas < since:
                continue
            if not (x0 <= tr.s[0] <= x1 and y0 <= tr.s[1] <= y1):
                continue
            if best is None or tr.t_meas > best[1].t_meas:
                best = (tid, tr)
        if best is None:
            return None
        tid, tr = best
        return tid, (float(tr.s[0]), float(tr.s[1]), float(tr.z))

    def still_frames_since(self, t: float) -> int:
        return sum(1 for x in self.still_t if x >= t)

    def note_edge(self, t: float, product: str, x: float, y: float, merge_mm: float = 50.0, keep_s: float = 15.0) -> None:
        """뺀 검출 위치 기록 (같은 상품 · merge_mm 안이면 갱신). keep_s 보다 오래된 것은 버림."""
        self.edges = [e for e in self.edges if t - e["t"] <= keep_s]
        for e in self.edges:
            if e["product"] == product and math.hypot(e["x"] - x, e["y"] - y) <= merge_mm:
                e.update(t=t, x=x, y=y)
                return
        self.edges.append({"t": t, "product": product, "x": x, "y": y})

    def edge_candidates(self, need: dict, since: float, conf_min: float = 0.6, margin_mm: float = 80.0,
                        near_track_mm: float = 60.0) -> list[tuple[str, float, float]]:
        """보러 갈 가장자리 후보: 주문에 필요한 수(need)보다 쓸 수 있는 트랙이 모자란 상품만, since 뒤에 본 것,
        수령 구역(+margin) 안, 이미 있는 같은 상품 트랙 근처(같은 물건)는 뺌. 최근 것부터."""
        usable: dict[str, list] = {}
        for tr in self.tk.tracks.values():
            if tr.product and tr.state not in (TrackState.LOST, TrackState.NEW, TrackState.HELD, TrackState.IN_BOX,
                                               TrackState.STASHED) and tr.p >= conf_min:
                usable.setdefault(tr.product, []).append(tr)
        x0, x1, y0, y1 = self.pickup
        out = []
        for e in sorted(self.edges, key=lambda e: -e["t"]):
            p = e["product"]
            if e["t"] < since or len(usable.get(p, [])) >= int(need.get(p, 0)):
                continue
            if not (x0 - margin_mm <= e["x"] <= x1 + margin_mm and y0 - margin_mm <= e["y"] <= y1 + margin_mm):
                continue
            if any(math.hypot(tr.s[0] - e["x"], tr.s[1] - e["y"]) <= near_track_mm for tr in usable.get(p, [])):
                continue
            out.append((p, e["x"], e["y"]))
        return out

    def last_seen_candidates(self, need: dict, conf_min: float = 0.6, margin_mm: float = 80.0,
                             near_track_mm: float = 60.0) -> list[tuple[str, float, float]]:
        """가장자리 검출이 없을 때 보러 갈 곳 (12-04 실물: 젤리를 한 번 보고 주문에 더했는데 그 뒤 놓쳐 '검출 없음' 으로
        바로 사람). 쓸 수 있는 트랙이 need 보다 모자란 상품의, 지금은 못 쓰는 작업대 트랙(잃음 · 시야 밖 · 가려짐 ·
        비어 보임 · 존재 확률 낮음)의 마지막 위치. 수령 구역(+margin) 안, 쓸 수 있는 같은 상품 트랙 근처는 뺌. 최근 것부터."""
        usable: dict[str, list] = {}
        for tr in self.tk.tracks.values():
            if tr.product and tr.state not in (TrackState.LOST, TrackState.NEW, TrackState.HELD, TrackState.IN_BOX,
                                               TrackState.STASHED) and tr.p >= conf_min:
                usable.setdefault(tr.product, []).append(tr)
        x0, x1, y0, y1 = self.pickup
        out = []
        for tr in sorted(self.tk.tracks.values(), key=lambda t: -t.t_meas):
            p = tr.product
            if not p or tr.state in (TrackState.HELD, TrackState.IN_BOX, TrackState.STASHED, TrackState.NEW):
                continue
            if any(u is tr for u in usable.get(p, [])) or len(usable.get(p, [])) >= int(need.get(p, 0)):
                continue
            x, y = float(tr.s[0]), float(tr.s[1])
            if not (x0 - margin_mm <= x <= x1 + margin_mm and y0 - margin_mm <= y <= y1 + margin_mm):
                continue
            if any(math.hypot(u.s[0] - x, u.s[1] - y) <= near_track_mm for u in usable.get(p, [])):
                continue
            out.append((p, x, y))
        return out

    def pick_status(self, tid: str, pick_xyz, since: float, frames_since: float, recheck: bool, cfg):
        """집기 전 확인 판정 → (상태, 이유, 볼 xy, 확인 위치 xyz | None). 상태: ok · wait · suspect.
        ok      since 뒤 느릴 때 실제 검출 + 보임 + 존재 확률 ≥ p_min + 작업 영역 안 + (처음이면) 위치 변화 ≤ 허용
        wait    아직 판단할 정지 프레임이 모자람 (frames_since 뒤 min_still_frames 장 미만)
        suspect 그 밖 (안 보임 · 판단 불가 · 오래됨 · 위치 바뀜 · 영역 밖). '없음'으로 단정하지 않는다.
        recheck=True (시점 이동 뒤): 위치 변화는 따지지 않고 새 위치를 받아들임 (멈춰서 다시 본 값)."""
        tr = self.tk.tracks.get(tid)
        xy = (float(tr.s[0]), float(tr.s[1])) if tr is not None else (float(pick_xyz[0]), float(pick_xyz[1]))
        if tr is not None and tr.state in (TrackState.HELD, TrackState.IN_BOX, TrackState.STASHED):
            return "suspect", f"트랙 상태 {tr.state.value} (작업대 물건 아님)", xy, None
        fresh = tr is not None and tr.state != TrackState.LOST and tr.t_meas >= since and tr.meas_speed <= self.v_still
        if fresh:
            x0, x1, y0, y1 = self.pickup
            bad = []
            if tr.state != TrackState.VISIBLE:
                bad.append(f"상태 {tr.state.value}")
            if tr.p < cfg.p_min:
                bad.append(f"존재 확률 {tr.p:.2f}")
            if not (x0 <= xy[0] <= x1 and y0 <= xy[1] <= y1):
                bad.append("작업 영역 밖")
            shift = math.dist(xy, (float(pick_xyz[0]), float(pick_xyz[1])))
            if not recheck and shift > cfg.shift_tol_mm:
                bad.append(f"위치 바뀜 {shift:.0f} mm")
            if not bad:
                age = (self.t or tr.t_meas) - tr.t_meas
                return "ok", f"{'다시 봐서' if recheck else '최근 관측으로'} 확인 ({age:.1f} s 전)", xy, \
                    (xy[0], xy[1], float(tr.z))
            return "suspect", ", ".join(bad), xy, None
        n = sum(1 for t in self.still_t if t >= frames_since)
        if n < cfg.min_still_frames:
            return "wait", f"정지 프레임 {n}/{cfg.min_still_frames}", xy, None
        if tr is None or tr.state == TrackState.LOST:
            return "suspect", "트랙 잃음 (안 보이거나 판단 불가)", xy, None
        return "suspect", f"최근 정지 관측 없음 (상태 {tr.state.value})", xy, None

    def target(self, tid: str, table_z: float):
        """SkillExecutor.target 약속: (x, y, 윗면 z, yaw, 바닥 높이, yaw 대칭 주기) · 잃으면 None.
        대칭 주기: 정사각 · 원통 바닥은 π/2 (90° 돌려 잡아도 같음), 아니면 π (그리퍼 180° 대칭)."""
        tr = self.tk.tracks.get(tid)
        if tr is None or tr.state == TrackState.LOST:
            return None
        h = (tr.dims or (60.0, 50.0, 40.0))[2]
        zb = float(tr.z) - table_z if tr.state == TrackState.IN_BOX else float(tr.z)   # 상자 안: 놓을 때 BASE 절대 바닥으로 표시함
        return (float(tr.s[0]), float(tr.s[1]), table_z + zb + h, float(tr.s[2]), zb, self.tk.period(tr))


# ===================================================================== 계획
class PackingPlanner:
    """EMS(기본) · gravity 배치. 계획한 상자 · 자리를 들고 있다가 재계획 때 잠금(fixed)으로 넘긴다."""

    def __init__(self, catalog: dict[str, Product], boxes: list[Box], box_origin,
                 grip: GripperSpec | None = None, pcfg: PackingConfig | None = None,
                 method: str = "ems", valid_mm: float = 40.0, conf_min: float = 0.6):
        self.catalog, self.boxes = catalog, boxes
        # 상자 자리: 하나 (모든 상자 같은 자리) 또는 {box_id: (x, y, 바닥 z)} (실물: 상자마다 실측 꼭짓점, 12-01)
        self.box_origins = {k: tuple(v) for k, v in box_origin.items()} if isinstance(box_origin, dict) else None
        self.box_origin = tuple(box_origin) if self.box_origins is None else next(iter(self.box_origins.values()))
        if self.box_origins is not None:                  # 자리를 모르는 상자는 고르지 않음
            self.boxes = [b for b in boxes if b.box_id in self.box_origins]
        self.box_yaws: dict[str, float] = {}              # 상자 찾기가 잰 yaw rad (없으면 0, 2026-12-03)
        self.grip, self.pcfg = grip or GripperSpec(), pcfg or PackingConfig()
        self.clearance_used: float | None = None    # 마지막 계획이 쓴 손가락 여유 (여유로 안 들어가 0 으로 물러났는지)
        self.wall_margin_mm = 0.0                   # 상자 벽 쪽 여유: 상자 안쪽을 사방 이만큼 줄여 계획 (물건끼리 간격과 따로, 12-04)
        self.method, self.valid_mm, self.conf_min = method, valid_mm, conf_min
        self.cur: PackPlan | None = None          # 받아들인 계획 (동작 쪽 slot_center · placements 가 씀). adopt 에서만 바뀜
        self._made: dict[tuple[str, int], PackPlan] = {}   # 계산은 끝났지만 아직 받아들이지 않은 것 (계획 스레드가 씀)
        self._mlock = threading.Lock()

    def _item(self, iid: str, product: str) -> Item:
        p = self.catalog[product]
        return Item(iid, product, p.dims, weight_g=p.weight_g, fragility=p.fragility,
                    temperature=p.temperature, is_valuable=p.valuable)

    def _match(self, remaining, fixed: list[PlanStep], scene: Scene) -> dict[str, str] | None:
        """물건 → 트랙 (같은 상품 · 안 쓴 트랙 · 신뢰도 높은 순)."""
        used = {s.track_id for s in fixed}
        out = {}
        for iid, product in remaining:
            cands = sorted((t for t in scene.tracks if t.product == product and t.id not in used
                            and t.conf >= self.conf_min), key=lambda t: -t.conf)
            if not cands:
                return None
            out[iid] = cands[0].id
            used.add(cands[0].id)
        return out

    def _missing(self, remaining, fixed: list[PlanStep], scene: Scene) -> PlanError:
        """작업대에서 못 찾은 물건 설명 (12-01 실물: '배치 없음' 만으로는 카메라가 물건을 못 본 것인지 알 수 없었음)."""
        need: dict[str, int] = {}
        for _, p in remaining:
            need[p] = need.get(p, 0) + 1
        used = {s.track_id for s in fixed}
        seen: dict[str, int] = {}
        for t in scene.tracks:
            if t.id not in used and t.conf >= self.conf_min:
                seen[t.product] = seen.get(t.product, 0) + 1
        short = {p: n - seen.get(p, 0) for p, n in need.items() if seen.get(p, 0) < n}
        vis = ", ".join(f"{p} {n}" for p, n in seen.items()) or "없음"
        text = ", ".join(f"{p} {n}개" for p, n in short.items())
        return PlanError(f"작업대에서 못 찾음: {text} (보이는 것: {vis}) — 카메라가 작업대를 보는지 확인", short)

    def plan(self, order_id, version, remaining, fixed, scene) -> Plan:
        """계획을 못 세우면 PlanError (이유가 화면 · 로그에 그대로 나감)."""
        unknown = sorted({p for _, p in remaining if p not in self.catalog})
        if unknown:
            raise PlanError(f"상품 정보 없음: {', '.join(unknown)}")
        track_of = self._match(remaining, fixed, scene)
        if track_of is None:
            raise self._missing(remaining, fixed, scene)
        items = [self._item(iid, p) for iid, p in remaining]
        locked = self._lock(fixed, scene)
        # 손가락 여유(robot.yaml gripper.finger_clearance_mm)를 두고 먼저 → 안 들어가면 여유 0 (붙여 놓고 밀기) (12-04)
        grips = [self.grip]
        if self.grip.finger_clearance_mm > 0:
            grips.append(replace(self.grip, finger_clearance_mm=0.0))
        m = max(0.0, float(self.wall_margin_mm))
        boxes = [self._shrink(b, m) for b in self.boxes]
        r, grip = None, self.grip
        for grip in grips:
            if self.cur is not None and fixed:
                box = self._shrink(Box(self.cur.box_id, self.cur.box_inner), m)
                r = pack(items, boxes, grip, self.pcfg, method=self.method, box=box,
                         fixed=[self._into_shrunk(pl, box, m) for _, pl in locked])
            else:
                r = pack(items, boxes, grip, self.pcfg, method=self.method)
            if r is not None:
                break
        if r is not None and m > 0:                       # 줄인 상자 좌표 → 원래 상자 좌표 (벽에서 m 띄움)
            r = replace(r, box=self._shrink(r.box, -m),
                        placements=[replace(q, pos_mm=(q.pos_mm[0] + m, q.pos_mm[1] + m, q.pos_mm[2]))
                                    for q in r.placements])
        if r is None:
            raise PlanError(f"상자에 다 안 들어감 (상자 {', '.join(b.box_id for b in self.boxes) or '없음'})")
        pp = make_plan(r, version, self.origin_of(r.box.box_id), grip, tracks=track_of,
                       box_yaw=self.box_yaws.get(r.box.box_id, 0.0))
        self.clearance_used = grip.finger_clearance_mm
        if grip is not self.grip:
            pp.trace.append(f"손가락 여유 {self.grip.finger_clearance_mm:.0f} mm 로는 안 들어감 → 여유 0 (붙여 놓고 밀기)")
        pp.placements.update({s.item_id: pl for s, pl in locked})
        with self._mlock:
            self._made[(order_id, version)] = pp
        tracks = {t.id: t for t in scene.tracks}
        steps = tuple(PlanStep(iid, track_of[iid], "pick_place", pp.slot_center(iid), tracks[track_of[iid]].xyz,
                               tuple(sk for sk in pp.skills if sk.item == iid), in_box=pp.slot_in_box(iid))
                      for iid in pp.order if iid in track_of)
        return Plan(order_id, version, pp.box_id, steps, tuple(s for s, _ in locked))

    @staticmethod
    def _shrink(b: Box, m: float) -> Box:
        """상자 안쪽 가로 · 세로를 사방 m 씩 줄임 (m < 0 이면 되돌림). 높이는 그대로."""
        if m == 0:
            return b
        x, y, z = b.inner_mm
        return replace(b, inner_mm=(x - 2 * m, y - 2 * m, z))

    @staticmethod
    def _into_shrunk(pl, box: Box, m: float):
        """놓인 물건 자리를 줄인 상자 좌표로 (벽 쪽 여유 안에 놓였으면 줄인 상자 안으로 자름)."""
        if m == 0:
            return pl
        W, D = box.inner_mm[0], box.inner_mm[1]
        x = min(max(pl.pos_mm[0] - m, 0.0), max(0.0, W - pl.size_mm[0]))
        y = min(max(pl.pos_mm[1] - m, 0.0), max(0.0, D - pl.size_mm[1]))
        return replace(pl, pos_mm=(x, y, pl.pos_mm[2]))

    def origin_of(self, box_id: str):
        return self.box_origins.get(box_id, self.box_origin) if self.box_origins is not None else self.box_origin

    def box_pose(self, box_id: str | None = None) -> BoxPose:
        """지금 상자 자세 (상자 → BASE). box_id 없으면 받아들인 계획의 상자."""
        bid = box_id or (self.cur.box_id if self.cur is not None else None)
        if self.cur is not None and bid == self.cur.box_id:
            o, yaw = self.cur.box_origin, self.cur.box_yaw
        else:
            o, yaw = self.origin_of(bid) if bid else self.box_origin, self.box_yaws.get(bid or "", 0.0)
        return BoxPose(float(o[0]), float(o[1]), float(yaw))

    def set_box_pose(self, pose: BoxPose, box_id: str | None = None) -> None:
        """상자 찾기가 잰 자세로 원점 xy · yaw 를 바꿈 (바닥 z 그대로). 받아들인 계획(cur)도 같은 객체에서 바꿈
        (동작 쪽이 planner.cur 를 들고 있음). 다음 계획도 새 자세를 씀."""
        bid = box_id or (self.cur.box_id if self.cur is not None else None)
        z = float(self.origin_of(bid)[2]) if bid else float(self.box_origin[2])
        o = (float(pose.x), float(pose.y), z)
        if self.box_origins is not None and bid in self.box_origins:
            self.box_origins[bid] = o
        else:
            self.box_origin = o
        if bid is not None:
            self.box_yaws[bid] = float(pose.yaw)
        if self.cur is not None and (bid is None or self.cur.box_id == bid):
            self.cur.box_origin, self.cur.box_yaw = o, float(pose.yaw)

    def adopt(self, plan: Plan) -> None:
        """지휘 스레드에서: 이 계획을 현재 배치로. 그보다 옛 계산 결과는 버림."""
        with self._mlock:
            pp = self._made.pop((plan.order_id, plan.version), None)
            self._made = {k: v for k, v in self._made.items() if k[0] == plan.order_id and k[1] > plan.version}
        if pp is not None:
            self.cur = pp

    def _lock(self, fixed: list[PlanStep], scene: Scene):
        """놓은 물건: 재관측 실제 위치로 자리를 옮겨 잠금 (설계 3장 '이미 놓은 물체 위치 변화')."""
        out = []
        for s in fixed:
            pl = self.cur.placements[s.item_id] if self.cur is not None else None
            tr = scene.get(s.track_id)
            if pl is None:
                continue
            if tr is not None:
                size = pl.size_mm
                W, D = self.cur.box_inner[0], self.cur.box_inner[1]
                bp = BoxPose(self.cur.box_origin[0], self.cur.box_origin[1], self.cur.box_yaw)
                xb, yb = to_box(bp, tr.xyz[0], tr.xyz[1])      # 상자 좌표로 (상자 yaw 반영, 2026-12-03)
                tol = self.pcfg.tolerance_mm
                # 잰 자리로 잠금. 벽 쪽 측정 오차로 상자 밖에 걸치면 '다 안 들어감'이 되므로 상자 안으로 자름.
                # (12-02 실물: 돌아간 만큼 칸을 넓혀 잠갔더니 220 mm 오레오가 6° 에 폭 75 mm 를 차지해 재계획 실패 → 넓히기 뺌.
                #  크게 돌아간 것은 상자 확인이 '크게 다름' 으로 다시 집어 놓음)
                px = min(max(xb - size[0] / 2, tol), max(tol, W - tol - size[0]))
                py = min(max(yb - size[1] / 2, tol), max(tol, D - tol - size[1]))
                pl = replace(pl, pos_mm=(px, py, pl.pos_mm[2]))
                yb_rad = wrap_pi(float(tr.yaw) - bp.yaw)          # 장면 트랙 yaw 는 rad (_scene: tr.s[2])
                s = replace(s, target=(tr.xyz[0], tr.xyz[1], s.target[2]),
                            in_box=(px + size[0] / 2, py + size[1] / 2, yb_rad))
            out.append((s, pl))
        return out

    def validate(self, plan: Plan, from_idx: int, scene: Scene) -> bool:
        for s in plan.steps[from_idx:]:
            tr = scene.get(s.track_id)
            if tr is None or tr.conf < self.conf_min or math.dist(tr.xyz[:2], s.pick_xyz[:2]) > self.valid_mm:
                return False                              # 크게 밀리면 추적이 새 트랙을 만들고 옛 트랙은 신뢰도가 떨어짐
        return True


# ===================================================================== 동작
class SkillMotion:
    """단계 하나 = 그 물건의 스킬들 (pick → place → [push]). 하나라도 ok 가 아니면 그 결과로 끝."""

    def __init__(self, robot, table_z: float, planner: PackingPlanner, perception: TrackerPerception,
                 cfg: SkillConfig | None = None, grip_poll_s: float = 0.2, release_open_mm: float = 100.0,
                 shaper: ShaperConfig | None = None):
        self.r, self.planner, self.perc = robot, planner, perception
        self.out = ShapedRobot(robot, VelocityShaper(shaper or ShaperConfig()))   # 변화율 제한 · 정지 감속
        self.ex = SkillExecutor(self.out, table_z, cfg)
        self.ex.target = lambda tid: perception.target(tid, table_z)
        self.ex.hover = self._hover                       # 내려놓기 직전 확인 (SkillConfig.hover_check 일 때만 불림)
        self.box_cfg = BoxCheckConfig()
        self.hover_last = ""                              # 마지막 내려놓기 직전 확인 결과 (기록 · 화면)
        from .box_locate.locator import BoxLocateConfig
        self.locate_cfg = BoxLocateConfig()               # 상자 찾기 (든 채 내려놓기 직전, docs/2026-12-03-상자찾기-설계.md D-3)
        self.safety: dict | None = None
        self.box_log = None                               # box_locate.log.BoxEventLog
        self.points_fn = None                             # 시험용 (기본 box_locate.depth.depth_points)
        self.box_suspect = False                          # 감시가 BOX_SUSPECT 를 냈음 (MotionWorker 가 켬, 확인에 쓰면 끔)
        self._hl: tuple = (None, None)                    # (since, 결과) 같은 확인 안에서는 한 번만 잼
        self.table_z = table_z
        self.look_ = None
        self.mover = None                          # 실물: ObserveMover (관찰 자세 movejx). 시뮬은 None
        self.view_pose = None                      # 실물: (xy, k) → 카메라가 xy 를 보는 TCP posx (k 번째 시점) | None
        self.home_pose = None                      # 실물: 작업대 전체 관찰 자세 posx (다시 찾기 2단) | None
        self.look_cancelled = False                # 마지막 관찰 이동 실패가 취소(정지 · 일시 정지 · 안전 정지)였나
        self.step_: PlanStep | None = None
        self.grip_poll_s, self.release_open_mm = grip_poll_s, release_open_mm
        self._grip_next = 0.0
        self._miles: list[tuple[str, dict]] = []

    BLIND_SEGS = ("DESCEND", "COMMIT", "CLOSE", "LIFT", "OPEN", "RETREAT")

    def camera_blind(self) -> bool:
        """집기 · 놓기에서 하강을 시작한 뒤 (손목 카메라가 너무 가까워 깊이 부족 · 못 봄). 동작 쪽 관측 나이 검사를 뺀다.
        감시(judge)도 이 구간은 카메라 판정을 하지 않고 로봇 자세 끊김 · 사람 입력 · 안전만 멈춘다."""
        cur = self.ex.cur
        return self.step_ is not None and cur is not None and cur.kind in ("pick", "place", "stash") \
            and self.ex.seg in self.BLIND_SEGS

    def milestones(self) -> list[tuple[str, dict]]:
        out, self._miles = self._miles, []
        return out

    def _expected_width(self, iid: str):
        """잡힐 수 있는 폭 후보: 계획의 잡는 폭 + 물건 바닥 두 변.
        스킬 실행기는 집을 때 물건 yaw 에만 맞추고 계획의 잡는 축(grip_axis_local)으로 돌지 않는다 → 어느 변이 잡힐지
        코드만으로 확정 못 함 [실물 확인 필요]. 그래서 '물건의 한 변과 맞는가'로 본다 (엉뚱한 물건 · 대각선 · 덜 잡음)."""
        pl = (self.planner.cur.placements if self.planner.cur is not None else {}).get(iid)
        if pl is None:
            return None
        cand = [float(pl.grip_width_mm), float(pl.item.dims_mm[0]), float(pl.item.dims_mm[1])]
        return sorted(set(round(c, 1) for c in cand if c > 0))

    def note_box_suspect(self) -> None:
        self.box_suspect = True

    def _hover_locate(self, item: str, since: float):
        """든 채 상자 찾기 → 'wait' (프레임 모자람) · 'go' (그대로 · 못 찾음 → 물건 판정) · ('shift' | 'bad', 이유).
        든 물건 바닥(+ 여유) 안의 점은 뺀다 (손에 든 물건이 벽보다 높게 보임)."""
        import numpy as np
        from .box_locate.depth import depth_points
        from .box_locate.frame import rect_aabb, to_box
        from .box_locate.locator import decide, footprints_box, locate, reach_check
        if self._hl[0] == since:
            return self._hl[1]
        c, p, cur = self.locate_cfg, self.perc, self.planner.cur
        fr = p.depth_frames_since(since)
        if len(fr) < c.min_frames:
            return "wait"
        pose0 = self.planner.box_pose()
        inner = (float(cur.box_inner[0]), float(cur.box_inner[1]))
        roi = rect_aabb(pose0, inner, c.max_follow_mm + 40.0)
        pf = self.points_fn or (lambda f, roi: depth_points(f, roi, min_depth_mm=c.min_depth_mm))
        pts = np.vstack([pf(f, roi) for f in fr[-c.min_frames:]] or [np.zeros((0, 3))])
        pl = cur.placements.get(item)
        if pl is not None and len(pts):
            tip = self.out.tcp()
            tb = to_box(pose0, float(tip[0]), float(tip[1]))
            hx, hy = pl.size_mm[0] / 2 + c.item_margin_mm, pl.size_mm[1] / 2 + c.item_margin_mm
            cs, sn = math.cos(pose0.yaw), math.sin(pose0.yaw)
            dx, dy = pts[:, 0] - pose0.x, pts[:, 1] - pose0.y
            bxs, bys = cs * dx + sn * dy, -sn * dx + cs * dy
            pts = pts[~((np.abs(bxs - tb[0]) <= hx) & (np.abs(bys - tb[1]) <= hy))]
        found = locate(pts, pose0, inner, float(cur.box_origin[2]) + float(cur.box_inner[2]),
                       footprints_box(p.box_expects(self.table_z), pose0), c)
        decision, dl = decide(pose0, found, c)
        why = found.why
        if decision == "follow":
            p.move_in_box(pose0, found.pose)
            self.planner.set_box_pose(found.pose)
            why = f"상자 이동 따라감 (Δ {dl[2]:.0f} mm · {dl[3]:.1f}°)"
            if self.safety:
                slots = [cur.slot_in_box(i)[:2] for i in cur.placements]
                r = reach_check(found.pose, slots, self.safety)
                if r:
                    decision, why = "out_of_reach", r
        elif decision == "too_far":
            why = f"상자가 크게 밀림 {dl[2]:.0f} mm · {dl[3]:.1f}°"
        suspect, self.box_suspect = self.box_suspect, False
        if decision == "follow":
            res = ("shift", why)
        elif decision in ("too_far", "tilted", "out_of_reach"):
            res = ("bad", why)
        elif decision == "not_found" and suspect:
            res = ("bad", f"상자 이동 의심인데 든 채 상자를 못 찾음 ({why})")
        else:
            res = "go"
        if self.box_log is not None:
            self.box_log.record(when="hover_check", decision=decision, from_pose=pose0,
                                to_pose=found.pose if decision != "not_found" else None,
                                measured={"size": list(found.size) if found.size else None, "sides": dict(found.sides)},
                                items={}, step=len(p.box_expects(self.table_z)),
                                items_in_box=len(p.box_expects(self.table_z)), why=why)
        self._hl = (since, res)
        return res

    def _hover(self, item: str, since: float, moved: bool):
        """내려놓기 직전 확인 (docs/2026-12-02-상자확인-설계.md 2단계). None = 아직 정지 프레임 모자람.
        든 물건(손끝 + 잡은 깊이, 놓을 yaw)이 가리거나 화면 밖인 물건은 판정에서 뺌. 놓을 자리 옆 물건이 전부 가려졌고
        아직 안 옮겼으면 ('view', 이유, 카메라가 그 자리를 보게 하는 손끝 xy)."""
        from .box_check import held_corners, judge, measure, occluded, view_xy
        p, c = self.perc, self.box_cfg
        if (self.locate_cfg.enabled and self.planner.cur is not None and hasattr(p, "depth_frames_since")):
            r = self._hover_locate(item, since)           # 상자 찾기 먼저 (든 채, 상자 찾기 설계 D-3)
            if r == "wait":
                return None
            if r != "go":
                return r
        frames_fn = getattr(p, "box_frames_since", None)
        if frames_fn is None or getattr(p, "intr", None) is None:
            return "ok", "카메라 없음 → 확인 건너뜀"
        expects = p.box_expects(self.table_z)
        if not expects:
            return "ok", "상자 안 물건 없음"
        frames = frames_fn(since, c.v_still)
        if len(frames) < c.min_frames:
            return None
        frames = frames[-max(c.min_frames, 5):]
        last = frames[-1]
        if last.T_base_cam is None:
            return "ok", "카메라 자세 없음 → 확인 건너뜀"
        tip = self.out.tcp()
        cur = self.planner.cur
        pl = cur.placements.get(item) if cur is not None else None
        dims = tuple(pl.size_mm) if pl is not None else (60.0, 50.0, 40.0)   # size_mm = 놓을 자세로 상자 축 크기 (이미 돌린 값)
        held = held_corners(tip, 0.0, dims, self.ex.held_gd)
        unknown = {e.tid for e in expects if occluded(p.intr, last.T_base_cam, e, self.table_z, held, c.occl_margin_px)}
        v = judge(expects, measure(expects, frames, c), unknown, c)
        self.hover_last = f"{v.status}: {v.why}"
        if cur is not None and item in cur.placements and not moved:
            sx, sy, _ = cur.slot_center(item)
            near = [e for e in expects if math.hypot(e.x - sx, e.y - sy) <= c.neighbor_mm + max(e.dims[:2]) / 2]
            if near and all(e.tid in unknown for e in near) and v.status in ("ok", "unseen"):
                vxy = view_xy(last.T_base_cam, self.table_z)
                if vxy is not None:
                    tx, ty = tip[0] + (sx - vxy[0]), tip[1] + (sy - vxy[1])
                    if math.hypot(tx - tip[0], ty - tip[1]) <= 150.0:     # 크게 옮기지는 않음
                        return "view", f"옆 물건 {len(near)}개가 든 물건에 가려짐 → 옆으로 옮겨 봄", (tx, ty)
        if v.status == "shift":
            for tid, it in v.items.items():
                if it.get("status") == "shift" and tid in v.meas:
                    m = v.meas[tid]
                    p.set_box_pose(tid, m[0], m[1], m[2])
            return "shift", v.why
        if v.status in ("bad", "unseen"):
            return "bad", v.why
        return "ok", v.why

    def release_held(self) -> None:
        """사람 확인 뒤: 그리퍼를 열고 들고 있음을 잊는다. 트랙은 측정으로 다시 갱신되게 푼다."""
        held = self.ex.held
        self.r.gripper_open(self.release_open_mm)
        self.ex.held = None
        self._forget(held)

    def _forget(self, iid) -> None:
        tid = self._track_of(iid)
        if tid in self.perc.tk.tracks and self.perc.tk.tracks[tid].state == TrackState.HELD:
            self.perc.tk.mark(tid, TrackState.LOST)      # 옛 자리를 믿지 않음 (3장 '물체를 놓침')

    def _track_of(self, iid):
        if iid is None:
            return None
        if self.step_ is not None and self.step_.item_id == iid:
            return self.step_.track_id
        cur = self.planner.cur
        sk = next((s for s in (cur.skills if cur is not None else []) if s.item == iid and s.kind == "pick"), None)
        return sk.data.get("track") if sk is not None else None

    def held_xy(self):
        return tuple(self.r.tcp()[:2]) if self.ex.held else None

    def start(self, step: PlanStep) -> None:
        skills = list(step.skills)
        if self.ex.held == step.item_id:                  # 멈추기 전에 이미 들고 있었음 → 집기 건너뜀
            skills = [s for s in skills if s.kind != "pick"]
            self._miles.append(("picked", {"width": None, "expected": None, "resumed": True}))
        self.cancel_look("단계 시작")
        pl = (self.planner.cur.placements if self.planner.cur is not None else {}).get(step.item_id)
        prep = getattr(self.r, "prepare_pick", None)
        if prep is not None and pl is not None and any(s.kind == "pick" for s in skills):
            prep(pl.item.product_id, pl.item.dims_mm)      # 실물: 쥐는 폭 · 힘 · 접근 벌림 (짧은 변)
        self.step_ = step
        self._desc_sent = False
        self.ex.outcomes.clear()
        self.ex.load(self.planner.cur, skills)
        self.ex.cur, self.ex.seg = None, ""

    def stop(self) -> None:
        """남은 스킬을 버림 (손에 든 물건은 그대로 기억). 속도는 idle() 이 0 까지 감속해 보낸다.
        집기 닫는 중(CLOSE)이었으면 그리퍼 닫기도 취소 (12-02 실물: 멈춘 뒤 옛 자리에서 닫힘)."""
        if self.ex.cur is not None and self.ex.cur.kind == "pick" and self.ex.seg == "CLOSE":
            cancel = getattr(self.r, "cancel_grip", None)
            if cancel is not None:
                cancel()
        self.ex.queue, self.ex.cur, self.ex.seg = [], None, ""
        self.step_ = None
        self.cancel_look("정지")

    # ---------------------------------------------------------------- 관찰 자세로 (주문 전, 단계 없을 때만)
    def go_look(self, xy, tip_z: float, done, speed: float = 0.5) -> None:
        """손끝을 (x, y, tip_z) 로. 끝나면 done(ok: bool, why). 단계가 시작되거나 정지 · 안전 정지면 취소(done False).
        주문 전 관찰 자세 (실물: 손목 카메라가 작업대를 봐야 첫 인식이 됨). REOBSERVE 중 이동은 팀 결정 전이라 안 씀."""
        if self.step_ is not None:
            return done(False, "단계 실행 중")
        self.cancel_look("새 관찰 이동")
        self.look_ = (done, speed)
        self.ex.outcomes.clear()
        self.ex.load(self.planner.cur, [Skill("look", "__look__", {"xy": tuple(xy), "h": tip_z - self.table_z})])
        self.ex.cur, self.ex.seg = None, ""

    rise_below_mm = 60.0          # 손끝이 작업대 + 이 값보다 낮으면 관찰 이동 전에 먼저 수직 상승 (observe_move clear_mm)

    def go_pose(self, posx, done) -> None:
        """관찰 자세 전체 (위치 + 방향 posx 6개) 로 movejx (실물, motion/observe_move.py). 손목 회전을 접지 않는다.
        그동안 speedl 은 guard 가 막는다. 끝나면 done(ok, why). 정지 · 취소 · 단계 시작이면 move_stop 후 done(False)."""
        if self.step_ is not None:
            return done(False, "단계 실행 중")
        if self.mover is None:
            return done(False, "관찰 이동기 없음 (movejx 경로가 없는 세계)")
        if float(self.out.tcp()[2]) < self.table_z + self.rise_below_mm:   # 12-02: 정지 뒤 작업대 바로 위에 갇힘
            def risen(ok, why):                                       #  → 먼저 그 자리에서 수직 상승 (speedl, 상한 검사)
                if ok:
                    self.go_pose(posx, done)
                else:
                    done(False, f"먼저 올라가기 실패: {why}")
            xy = tuple(float(v) for v in self.out.tcp()[:2])
            return self.go_look(xy, self.table_z + self.ex.cfg.safe_h, risen)
        self.cancel_look("새 관찰 이동")
        token = object()
        self.look_ = (done, None, token)

        def fin(ok, why):
            lk = getattr(self, "look_", None)
            if lk is not None and len(lk) > 2 and lk[2] is token:
                self.look_ = None
                done(ok, why)
        if not self.mover.start(list(posx), fin):
            self.look_ = None
            done(False, "이전 관찰 이동이 아직 끝나지 않음")

    def go_joint(self, posj, done) -> None:
        """화면 '홈으로': 관절 목표 movej. 손끝이 작업대 + rise_below_mm 아래면 먼저 수직 상승 (movej 는 경로 높이 검사가 없음).
        정지 · 취소면 done(False)."""
        if self.step_ is not None:
            return done(False, "단계 실행 중")
        if self.mover is None or not hasattr(self.mover, "start_joint"):
            return done(False, "관찰 이동기 없음 (movej 경로가 없는 세계)")
        if float(self.out.tcp()[2]) < self.table_z + self.rise_below_mm:
            def risen(ok, why):
                if ok:
                    self.go_joint(posj, done)
                else:
                    done(False, f"먼저 올라가기 실패: {why}")
            xy = tuple(float(v) for v in self.out.tcp()[:2])
            return self.go_look(xy, self.table_z + self.ex.cfg.safe_h, risen)
        self.cancel_look("새 관찰 이동")
        token = object()
        self.look_ = (done, None, token)

        def fin(ok, why):
            lk = getattr(self, "look_", None)
            if lk is not None and len(lk) > 2 and lk[2] is token:
                self.look_ = None
                done(ok, why)
        if not self.mover.start_joint(list(posj), fin):
            self.look_ = None
            done(False, "이전 이동이 아직 끝나지 않음")

    def look_at(self, xy, k: int, done) -> None:
        """집기 전 재확인: 카메라가 (x, y) 를 보도록 k 번째 시점으로 이동. 끝나면 done(ok, why).
        물체를 든 동안 · 단계 실행 중에는 움직이지 않음 (탐색 잠금). 실물은 ObserveMover (사전 검사 · 제어권 · 취소),
        시뮬은 look 스킬 한 시점만."""
        self.look_cancelled = False
        if self.ex.held:
            return done(False, "물체를 든 중 — 탐색 이동 안 함")
        if self.step_ is not None:
            return done(False, "단계 실행 중")
        if self.view_pose is not None:
            try:
                posx = self.view_pose(xy, k)
            except ValueError as e:
                return done(False, f"관찰 자세 계산 불가: {e}")
            if posx is None:
                return done(False, "다른 관찰 시점 없음")
            return self.go_pose(posx, done)
        if k > 0 or self.mover is not None:
            return done(False, "다른 관찰 시점 없음")
        self.go_look(xy, self.table_z + self.ex.cfg.look_h, done)

    def look_over(self, xy, max_slide_mm: float, done, wrists=(0.0,)) -> None:
        """상자 훑기 한 시점 (관찰 높이 그대로). 카메라가 xy 를 보는 자세를 J6 각도 wrists (관찰 손목에 더함) 로 차례로
        만들어 작업 공간 여유 안이면 그대로 간다 — 직전에 쓴 각도를 먼저 (J6 를 자주 돌리지 않게). 다 안 되면 첫 각도
        자세를 같은 높이로 로봇 쪽으로 max_slide_mm 까지 당김. 실물 이동기가 없으면 look_at 그대로."""
        vw = getattr(self, "view_pose_wrist", None)
        if (vw is None and self.view_pose is None) or self.mover is None \
                or getattr(self.mover, "workspace", None) is None:
            return self.look_at(xy, 0, done)
        self.look_cancelled = False
        if self.ex.held:
            return done(False, "물체를 든 중 — 탐색 이동 안 함")
        if self.step_ is not None:
            return done(False, "단계 실행 중")
        from .motion.observe_move import inside_with_margin, slide_inward
        ws = self.mover.workspace
        last = getattr(self, "_sweep_dw", None)
        order = ([last] if last in wrists else []) + [w for w in wrists if w != last]
        poses = []
        for dw in (order if vw is not None else [0.0]):
            try:
                posx = vw(xy, dw) if vw is not None else self.view_pose(xy, 0)
            except ValueError:
                continue
            if posx is None:
                continue
            if inside_with_margin(posx, ws):
                self._sweep_dw = dw
                return self.go_pose(posx, done)
            poses.append((dw, posx))
        if not poses:
            return done(False, "관찰 자세 계산 불가")
        best = None                                       # 당김이 가장 적은 각도 (같으면 order 앞: 직전 각도)
        for dw, posx in poses:
            p = slide_inward(posx, ws, max_slide_mm)
            if p is not None:
                d = math.hypot(p[0] - posx[0], p[1] - posx[1])
                if best is None or d < best[0] - 1e-6:
                    best = (d, dw, p)
        if best is None:
            return done(False, f"작업 공간 밖 (J6 {list(wrists)} · {max_slide_mm:.0f} mm 당겨도): {ws(poses[0][1])}")
        self._sweep_dw = best[1]
        self.go_pose(best[2], done)

    def gripper_busy(self) -> bool:
        """그리퍼 명령이 도는 중 (관찰 이동을 미룸: 정지 뒤 끝나는 닫기 · 다시 열기가 그 자리에서 끝나게)."""
        f = getattr(self.r, "gripper_busy", None)
        return bool(f()) if f is not None else False

    def look_home(self, done) -> None:
        """다시 찾기 2단: 작업대 전체가 보이는 관찰 자세로 (look_at 과 같은 잠금 · 단계 검사, 관찰 이동기 사전 검사)."""
        self.look_cancelled = False
        if self.ex.held:
            return done(False, "물체를 든 중 — 탐색 이동 안 함")
        if self.step_ is not None:
            return done(False, "단계 실행 중")
        if self.home_pose is None:
            return done(False, "관찰 자세 없음")
        self.go_pose(self.home_pose, done)

    def cancel_look(self, why: str) -> None:
        lk, self.look_ = getattr(self, "look_", None), None
        if lk is not None:
            self.look_cancelled = True                    # 받는 쪽(집기 전 확인)이 다른 시점으로 다시 가지 않게
            if len(lk) > 2 and self.mover is not None:   # movejx 관찰 이동: 제어기에 정지 요청
                self.mover.cancel(why)
            self.ex.queue, self.ex.cur, self.ex.seg = [], None, ""
            lk[0](False, why)

    def idle(self, now: float, dt: float) -> None:
        """단계가 없을 때 매 틱: 관찰 이동 중이면 그것만, 아니면 남은 속도를 a_stop 으로 줄여 0 을 실제로 보냄."""
        lk = getattr(self, "look_", None)
        if lk is None or len(lk) > 2:                     # movejx 중에는 speedl 을 내지 않음 (guard 도 막음)
            self.out.coast_to_zero(dt, 0.1)
            return
        self.ex.scale = lk[1]
        self.out.dt, self.out.stopping = dt, False
        self.ex.tick(now, dt)
        for oc in self.ex.outcomes:
            self.look_ = None
            lk[0](oc.result == "ok", oc.result)
        self.ex.outcomes.clear()

    def halt(self) -> None:
        """안전 정지: 감속 없이 바로 0."""
        self.stop()
        self.out.halt(0.1)

    def step(self, now: float, dt: float, gate: GateOut) -> Outcome | None:
        if self.step_ is None:
            return None
        self.ex.scale = gate.speed
        self.out.dt, self.out.stopping = dt, gate.speed <= 0.0
        held_before = self.ex.held
        self.ex.tick(now, dt)
        if not getattr(self, "_desc_sent", True) and self.ex.cur is not None and self.ex.cur.kind == "pick" \
                and self.ex.seg == "DESCEND":
            self._desc_sent = True                        # 하강 시작 → 감시가 '없음' 판정을 끔 (가까이서 못 봄)
            self._miles.append(("descending", {}))
        if held_before is not None and self.ex.held == held_before and now >= self._grip_next:
            self._grip_next = now + self.grip_poll_s      # 운반 중 그리퍼 잡힘 신호 (없으면 None → 판정 안 함)
            g = getattr(self.r, "grip_held", lambda: None)()
            if g is False:
                self.ex.held = None
                self._forget(held_before)
                self.r.gripper_open(self.release_open_mm)   # 걸쳐 남아 있으면 떨구고 다음 집기를 넓게 (사용자 12-02)
                return self._end(Outcome(self.step_, False, "DROPPED"))
        tid = self.step_.track_id                         # 잡은 순간부터 손에 듦 (들어 올릴 때 '잃음'으로 보지 않게)
        if self.ex.held == self.step_.item_id and tid in self.perc.tk.tracks \
                and self.perc.tk.tracks[tid].state != TrackState.HELD:
            self.perc.tk.mark(tid, TrackState.HELD)
        for oc in self.ex.outcomes:
            if oc.result != "ok":                         # 중단 사유 코드(TARGET_GONE · PRECHECK_*)가 있으면 그것을
                why = oc.data.get("why", "")
                code = why if oc.result == "ABORTED" and why.isupper() and " " not in why else oc.result
                return self._end(Outcome(self.step_, False, code))
            tid = oc.skill.data.get("track", self.step_.track_id)
            if oc.skill.kind == "pick" and tid in self.perc.tk.tracks:
                self.perc.tk.mark(tid, TrackState.HELD)
            if oc.skill.kind == "pick":                   # 집어 들어 올림 → 집기 직후 확인 (확인 작업자)
                self._miles.append(("picked", {"width": oc.data.get("width"),
                                               "expected": self._expected_width(self.step_.item_id)}))
        self.ex.outcomes.clear()
        if not self.ex.busy:
            tid = self.step_.track_id
            last = self.step_.skills[-1] if self.step_.skills else None
            if tid in self.perc.tk.tracks and getattr(last, "kind", "") == "stash":   # 복구: 작업대 원래 자리에 내려놓음
                sx, sy = last.data["xy"]                     # (상자 안이 아님 → 다시 측정으로 갱신되는 작업대 트랙)
                self.perc.tk.mark(tid, TrackState.VISIBLE, (float(sx), float(sy), float(last.data.get("yaw", 0.0))))
            elif tid in self.perc.tk.tracks:
                x, y, z = self.step_.target
                self.perc.tk.mark(tid, TrackState.IN_BOX, (x, y, self.planner.cur.slot_yaw(self.step_.item_id)), z)
            return self._end(Outcome(self.step_, True))
        return None

    def _end(self, oc: Outcome) -> Outcome:
        self.ex.queue, self.ex.cur, self.ex.seg = [], None, ""
        self.step_ = None
        return oc


# ===================================================================== 확인
class TrackVerifier:
    """임시: 상자 안 트랙이 놓을 자리 tol 안인가. TODO: world/residual · completion 으로 상자 안 깊이 확인."""

    def __init__(self, tol_mm: float = 15.0, grasp_tol_mm: float = 15.0):   # 잡은 폭 허용 (실물: 읽은 폭이 물건보다 ~10 mm 넓게 나옴 → 8 로 줄이면 정상도 실패) [튜닝]
        self.tol, self.grasp_tol = tol_mm, grasp_tol_mm

    def verify(self, step: PlanStep, scene: Scene) -> bool:
        tr = scene.get(step.track_id)
        return tr is not None and math.dist(tr.xyz[:2], step.target[:2]) <= self.tol

    def verify_grasp(self, step: PlanStep, width, expected, scene: Scene) -> tuple[bool, str]:
        """잡힘 비트는 스킬이 이미 봄 (아니면 GRASP_FAILED). 여기서는 폭: 엉뚱한 물건 · 비스듬히 · 덜 잡음.
        폭을 못 읽는 그리퍼(디지털 출력)는 확인을 건너뛴다. TODO: 손목 카메라로 집은 자리가 비었는지 (TCP 가 떠난 뒤)."""
        if not width or not expected:
            return True, "폭 정보 없음 → 폭 확인 건너뜀"
        cand = [float(e) for e in (expected if isinstance(expected, (list, tuple)) else [expected])]
        near = min(cand, key=lambda e: abs(float(width) - e))
        d = abs(float(width) - near)
        txt = "/".join(f"{e:.0f}" for e in cand)
        if d > self.grasp_tol:
            return False, f"잡은 폭 {width:.0f} mm, 예상 {txt} mm (가장 가까운 것과 차이 {d:.0f} > {self.grasp_tol:.0f})"
        return True, f"잡은 폭 {width:.0f} mm (예상 {txt})"


# ===================================================================== 조립
def assemble(robot, catalog: dict[str, Product], boxes: list[Box], box_origin,
             pickup: tuple[float, float, float, float], table_z: float = 0.0, cfg=None, decider=None,
             method: str = "ems", clock=None, bus=None, runner=None, recover_complete=None, recover_runner=None):
    """가져온 실제 부품으로 System 조립. 현장(로봇 적분 · 카메라 feed)은 호출 쪽이 system.hooks 에 넣는다."""
    from .system import System, SystemConfig
    perc = TrackerPerception(pickup)
    planner = PackingPlanner(catalog, boxes, box_origin, method=method)

    def box_region(m: float = 20.0):                       # 상자 확인: 지금 계획 상자 안쪽 + 여유 (축 나란한 상자)
        cur = planner.cur
        if cur is None:
            return None
        o, (w, d, _) = cur.box_origin, cur.box_inner
        return rect_aabb(BoxPose(o[0], o[1], cur.box_yaw), (w, d), m)
    perc.box_region = box_region
    motion = SkillMotion(robot, table_z, planner, perc)
    perc.held_xy = motion.held_xy
    sysm = System(perc, planner, motion, TrackVerifier(), cfg or SystemConfig(), decider, clock, bus, runner,
                  recover_complete=recover_complete, recover_runner=recover_runner)
    sysm.conductor.volume_of = lambda p: (lambda d: d[0] * d[1] * d[2])(catalog[p].dims)   # 계획 실패 복구: 큰 물건부터 보류
    return sysm, perc, planner, motion
