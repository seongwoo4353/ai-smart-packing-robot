"""가짜 구현 (시험 · 골격 확인용). 실제 모듈이 아님.

FakeWorld 하나를 인지 · 동작 · 확인이 함께 본다. 시나리오는 시험에서 world 를 직접 건드려 만든다
(물건 밀기, 관측 끊기, 집기 실패 예약 등).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from .contracts import Outcome, Plan, PlanStep, Scene, Track
from .gate import GateOut


@dataclass
class FakeWorld:
    tracks: dict[str, Track] = field(default_factory=dict)
    blackout: bool = False            # True 면 감시용 최신 장면 없음
    person_near: bool = False

    def add(self, tid: str, product: str, xyz, conf: float = 1.0) -> None:
        self.tracks[tid] = Track(tid, product, tuple(map(float, xyz)), conf=conf)

    def move(self, tid: str, dx: float = 0.0, dy: float = 0.0, conf: float | None = None) -> None:
        tr = self.tracks[tid]
        x, y, z = tr.xyz
        self.tracks[tid] = replace(tr, xyz=(x + dx, y + dy, z), conf=tr.conf if conf is None else conf)

    def scene(self, now: float) -> Scene:
        return Scene(now, tuple(replace(tr, t=now) for tr in self.tracks.values()), self.person_near)


class FakePerception:
    def __init__(self, world: FakeWorld):
        self.w = world

    def latest(self, now: float) -> Scene | None:
        return None if self.w.blackout else self.w.scene(now)

    def observe(self, now: float) -> Scene:
        return self.w.scene(now)


class FakePlanner:
    """상품이 같은 안 쓴 트랙을 골라 상자 안에 한 줄로 놓는다. 검증: 남은 대상이 그대로 있나."""

    def __init__(self, box_xy=(500.0, 0.0), pitch=70.0, valid_mm=40.0):
        self.box_xy, self.pitch, self.valid_mm = box_xy, pitch, valid_mm

    def plan(self, order_id, version, remaining, fixed, scene) -> Plan | None:
        used = {s.track_id for s in fixed}
        locked = []
        for s in fixed:                         # 잠근 물건: 재관측한 실제 위치를 새 기준으로
            tr = scene.get(s.track_id)
            locked.append(replace(s, target=tr.xyz) if tr is not None else s)
        steps = []
        for k, (iid, product) in enumerate(remaining):
            tr = next((t for t in scene.tracks if t.product == product and t.id not in used), None)
            if tr is None:
                return None
            used.add(tr.id)
            slot = len(fixed) + k
            target = (self.box_xy[0] + self.pitch * slot, self.box_xy[1], 0.0)
            steps.append(PlanStep(iid, tr.id, "pick_place", target, tr.xyz))
        return Plan(order_id, version, "BOX-A", tuple(steps), tuple(locked))

    def validate(self, plan: Plan, from_idx: int, scene: Scene) -> bool:
        for s in plan.steps[from_idx:]:
            tr = scene.get(s.track_id)
            if tr is None or math.dist(tr.xyz, s.pick_xyz) > self.valid_mm:
                return False
        return True


class FakeMotion:
    """단계 하나 = duration 초 (속도 1.0 기준). 끝나면 world 에서 물건을 target 으로 옮긴다."""

    def __init__(self, world: FakeWorld, duration: float = 1.0):
        self.w, self.duration = world, duration
        self.cur: PlanStep | None = None
        self.progress = 0.0
        self.fail_once: set[str] = set()       # item_id: 다음 시도 한 번 GRASP_FAILED
        self.speeds: list[float] = []          # 받은 속도 상한 기록 (시험용)
        self.bad_grasp_once: set[str] = set()  # item_id: 다음 집기 한 번 폭이 계획과 다름 (집기 직후 확인 실패)
        self.drop_once: set[str] = set()       # item_id: 다음 운반 중 한 번 놓침 (그리퍼 신호 → DROPPED)
        self.held: str | None = None
        self.released: list[str] = []          # release_held 기록
        self._miles: list = []

    def start(self, step: PlanStep) -> None:
        self.cur, self.progress = step, 0.0
        if self.held == step.item_id:
            self.progress = 0.4
            self._miles.append(("picked", {"width": None, "expected": None, "resumed": True}))

    def stop(self) -> None:
        self.cur, self.progress = None, 0.0

    def milestones(self):
        out, self._miles = self._miles, []
        return out

    def release_held(self) -> None:
        if self.held is not None:
            self.released.append(self.held)
        self.held = None

    def step(self, now: float, dt: float, gate: GateOut) -> Outcome | None:
        if self.cur is None:
            return None
        self.speeds.append(gate.speed)
        before = self.progress
        self.progress += dt * gate.speed / self.duration
        if before < 0.4 <= self.progress and self.cur.item_id not in self.fail_once:   # 집어 듦
            self.held = self.cur.item_id
            bad = self.cur.item_id in self.bad_grasp_once
            self.bad_grasp_once.discard(self.cur.item_id)
            self._miles.append(("picked", {"width": 20.0 if bad else 50.0, "expected": 50.0}))
        if self.held == self.cur.item_id and self.cur.item_id in self.drop_once and self.progress >= 0.6:
            self.drop_once.discard(self.cur.item_id)
            s, self.cur, self.held = self.cur, None, None
            return Outcome(s, False, "DROPPED")
        if self.progress < 1.0 - 1e-9:
            return None
        s, self.cur = self.cur, None
        self.held = None
        if s.item_id in self.fail_once:
            self.fail_once.discard(s.item_id)
            return Outcome(s, False, "GRASP_FAILED")
        tr = self.w.tracks[s.track_id]
        self.w.tracks[s.track_id] = replace(tr, xyz=s.target)
        return Outcome(s, True)


class FakeVerifier:
    def __init__(self, tol_mm: float = 15.0):
        self.tol = tol_mm
        self.bad_once: set[str] = set()

    def verify(self, step: PlanStep, scene: Scene) -> bool:
        if step.item_id in self.bad_once:
            self.bad_once.discard(step.item_id)
            return False
        tr = scene.get(step.track_id)
        return tr is not None and math.dist(tr.xyz, step.target) <= self.tol

    def verify_grasp(self, step: PlanStep, width, expected, scene: Scene) -> tuple[bool, str]:
        if not width or not expected:
            return True, "폭 정보 없음"
        ok = abs(width - expected) <= self.tol
        return ok, f"폭 {width:.0f} (예상 {expected:.0f})"


# ===================================================================== 운동학 가상 현장 (가져온 실제 부품 시험용)
class KinSim:
    """speedl 을 그대로 적분하는 로봇 + 작업대 물건. 그리퍼는 TCP 아래 물건을 잡는다.

    tick(now, dt): 로봇 · 든 물건 움직임 → obs_period 마다 수령 공간 검출을 perception.feed 로.
    """

    def __init__(self, objects: dict[str, tuple[str, tuple, tuple]], obs_period: float = 0.1,
                 tcp=(0.0, 0.0, 250.0)):
        import numpy as np
        self.np = np
        self.p, self.y, self.v = np.array(tcp, float), 0.0, np.zeros(4)
        self.obj = {k: {"product": prod, "dims": tuple(map(float, dims)), "xy": list(map(float, xy)), "z": 0.0}
                    for k, (prod, dims, xy) in objects.items()}
        self.held: str | None = None
        self.fail_once: set[str] = set()          # 상품 이름: 다음 집기 한 번 실패
        self.bad_width: dict[str, float] = {}     # 상품 이름: 다음 집기 한 번 이 폭으로 잡힘 (비스듬히 · 덜 잡음)
        self.grip_sensor = True                   # False: 그리퍼가 잡힘 신호를 못 줌 (grip_held → None)
        self.obs_period, self._next = obs_period, 0.0
        self.perception = None
        self.speeds: list[float] = []

    # Robot 약속 (motion/skills.Robot)
    def tcp(self):
        return self.p.copy()

    def yaw(self):
        return self.y

    def speedl(self, v, t):
        self.v = self.np.asarray(v, float)

    def gripper_open(self, width_mm):
        if self.held is not None:
            o = self.obj[self.held]
            o["xy"], o["z"] = [float(self.p[0]), float(self.p[1])], 0.0
            self.held = None

    def gripper_close(self):
        near = [k for k, o in self.obj.items() if math.hypot(o["xy"][0] - self.p[0], o["xy"][1] - self.p[1]) < 25.0
                and self.p[2] < o["dims"][2] + 5.0]
        if not near:
            return False, 0.0
        k = near[0]
        if self.obj[k]["product"] in self.fail_once:
            self.fail_once.discard(self.obj[k]["product"])
            return False, 0.0
        self.held = k
        return True, self.bad_width.pop(self.obj[k]["product"], self.obj[k]["dims"][1])

    def grip_held(self):
        """운반 중 잡힘 신호 (실물 RG2 grip_detected 와 같은 뜻)."""
        return (self.held is not None) if self.grip_sensor else None

    def drop(self) -> str | None:
        """든 물건을 지금 TCP 아래 작업대로 떨어뜨림 (그리퍼는 닫힌 채)."""
        k = self.held
        if k is not None:
            self.obj[k]["xy"], self.obj[k]["z"] = [float(self.p[0]), float(self.p[1])], 0.0
            self.held = None
        return k

    def push(self, k: str, dx: float = 0.0, dy: float = 0.0) -> None:
        self.obj[k]["xy"][0] += dx
        self.obj[k]["xy"][1] += dy

    def detections(self):
        from .world.track import Detection
        return [Detection(o["xy"][0], o["xy"][1], 0.0, o["z"], o["product"], 1.0, o["dims"])
                for k, o in self.obj.items() if k != self.held]

    def tick(self, now: float, dt: float) -> None:
        self.speeds.append(float(self.np.linalg.norm(self.v[:3])))
        self.p += self.v[:3] * dt
        self.y += self.v[3] * dt
        if self.held is not None:
            self.obj[self.held]["xy"] = [float(self.p[0]), float(self.p[1])]
        if self.perception is not None and now + 1e-9 >= self._next:
            self._next = now + self.obs_period
            self.perception.feed(now, self.detections())
