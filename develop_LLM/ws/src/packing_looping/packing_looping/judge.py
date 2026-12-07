"""상황판단 (설계 3 · 5장). 순수 계산: 장면 + 작업 맥락 → Verdict.

원칙: 불확실하면 정상으로 보지 않는다. 관측 공백 · 낮은 신뢰도 · 대상 안 보임 = 일시 정지.
히스테리시스: 더 심각한 판정은 즉시, 덜 심각한 판정으로는 hold_s 동안 계속 그렇게 나와야 내려간다
  → 경계값 근처에서 SLOW ↔ CONTINUE 가 번갈아 나오는 이벤트 폭주를 막는다.
사람 안전 정지는 여기서 만들지 않는다 (독립 경로). person_near 는 시야 참고값이라 일시 정지만 낸다.

수치는 전부 미정 (7장 '주기 · 속도 기준'): 실측 뒤 정한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .contracts import SEVERITY, Mode, PlanStep, Scene, Stage, Verdict


@dataclass(frozen=True)
class JudgeConfig:
    stale_s: float = 0.5          # 이보다 오래된 장면 = 관측 공백
    conf_min: float = 0.6         # 대상 추정 신뢰도 하한
    slow_shift_mm: float = 10.0   # 대상이 이만큼 움직이면 저속 + 목표 보정
    pause_shift_mm: float = 40.0  # 이 이상이면 일시 정지 · 재관측
    placed_shift_mm: float = 15.0 # 놓은 물건이 이만큼 밀리면 일시 정지
    slow_speed: float = 0.3       # SLOW 속도 상한 비율
    hold_s: float = 0.5           # 판정을 낮추려면 이만큼 유지돼야 함
    pose_stale_s: float = 1.0     # 내려가는 중 로봇 자세가 이보다 오래되면 멈춤 [튜닝]
    lost_p_min: float = 0.5       # 잡으러 가는 중 대상 존재 확률이 이보다 낮으면 '없음' 후보 [튜닝]
    lost_hold_s: float = 1.0      # '없음' 후보가 이만큼 이어져야 TARGET_LOST (순간 흔들림 무시) [튜닝]
    rigid_tol_mm: float = 10.0    # 놓은 물건들이 한 강체 이동으로 맞으면 '상자 통째 이동 의심' (상자 찾기) [튜닝]


@dataclass(frozen=True)
class JudgeCtx:
    """감시 루프가 이벤트로 모아 둔 작업 맥락."""
    stage: Stage = Stage.READY
    step: PlanStep | None = None                         # 지금 실행 중인 단계
    held: bool = False                                   # 대상을 손에 듦 (동작의 PICKED 보고로 채움)
    placed: tuple[PlanStep, ...] = ()                    # 확인 끝난 물건 (track_id · target)
    known: frozenset[str] = field(default_factory=frozenset)   # 계획 때 알던 트랙 id (빈 집합 = 검사 안 함)
    descending: bool = False                             # 하강 시작 (손목 카메라가 가까이서 못 봄 → '없음' 판정 안 함)
    pose_age: float | None = None                        # 로봇 자세 나이 s (모르면 None → 판정 안 함)
    box_pose: object = None                              # 마지막으로 잰 상자 자세 (box_locate.frame.BoxPose) — 상자 좌표 비교


WATCH = (Stage.EXECUTE, Stage.VERIFY)                   # 대상 · 놓은 물건을 감시하는 단계


def _dist(a, b) -> float:
    return math.dist(a, b)


def assess(scene: Scene | None, now: float, ctx: JudgeCtx, cfg: JudgeConfig) -> Verdict:
    """히스테리시스 없는 한 번 판정 (규칙 순서 = 우선순위)."""
    if ctx.descending and ctx.stage in WATCH:              # 12-02 결정 '나': 내려간 뒤에는 사람 입력 · 자세 끊김만 멈춤
        if ctx.pose_age is not None and ctx.pose_age > cfg.pose_stale_s:   # (사람 입력 · 안전은 게이트가 따로 멈춤)
            return Verdict(Mode.PAUSE_AND_OBSERVE, f"로봇 자세 끊김 ({ctx.pose_age:.1f} s)")
        return Verdict(Mode.CONTINUE, "내려가는 중 (카메라 판정 안 함)")
    if scene is None or now - scene.t > cfg.stale_s:
        return Verdict(Mode.PAUSE_AND_OBSERVE, "관측 공백")
    if ctx.stage not in WATCH:
        return Verdict(Mode.CONTINUE, "감시 대상 단계 아님")
    if scene.person_near:
        return Verdict(Mode.PAUSE_AND_OBSERVE, "사람 근접(시야 참고값)")

    if ctx.step is not None and any(getattr(sk, "kind", "") == "stash" for sk in ctx.step.skills):
        # 복구: 원래 자리에 내려놓는 중 (docs/2026-12-03-LLM복구-설계.md) — 내려놓은 물건이 작업대에 보이는 것은 정상
        return Verdict(Mode.CONTINUE, "복구: 원래 자리에 내려놓는 중")
    v = _placed_check(scene, ctx, cfg)                    # 3장 '이미 놓은 물체 위치 변화' (상자 좌표, 2026-12-03)
    if v is not None:
        return v

    step = ctx.step
    if ctx.held and step is not None and ctx.known:       # 3장 '물체를 놓침' (그리퍼 신호가 없을 때의 보조 판정)
        held_tr = scene.get(step.track_id)
        prod = held_tr.product if held_tr is not None else step.item_id.split("#")[0]
        same = [tr.id for tr in scene.tracks if tr.id not in ctx.known and tr.product == prod]
        if same:                                          # 들고 있는 것과 같은 물건이 작업대에 새로 보임
            return Verdict(Mode.PAUSE_AND_OBSERVE, f"{step.item_id} 운반 중 놓침 의심 (작업대에 {same[0]})",
                           step.item_id, code="DROP_SUSPECT")

    refix = step is not None and getattr(step, "refix", False)   # 상자 안 다시 집는 중: 새 물체로 끊지 않음 (놓은 뒤 판정)
    if ctx.known and not ctx.held and not refix:          # 3장 '새 물체 발견' (분류는 재관측 뒤 계획이)
        new = [tr.id for tr in scene.tracks if tr.id not in ctx.known]   # 들고 있는 동안은 탐색 잠금 → 놓은 뒤 판정
        if new:
            return Verdict(Mode.PAUSE_AND_OBSERVE, f"새 물체 {new[0]}")

    if step is None or ctx.held:
        return Verdict(Mode.CONTINUE, "정상")
    tr = scene.get(step.track_id)                         # 3장 '잡으러 가는 중 물체 위치 변화'
    if not ctx.descending:                                # 잡으러 가는 중 '없음' → 다시 찾기 (Judge 가 lost_hold_s 이어질 때만)
        if tr is None:
            return Verdict(Mode.PAUSE_AND_OBSERVE, f"{step.item_id} 없음 (트랙 없음)", step.item_id, code="TARGET_LOST")
        if tr.conf < cfg.lost_p_min:
            return Verdict(Mode.PAUSE_AND_OBSERVE, f"{step.item_id} 없음 (존재 확률 {tr.conf:.2f})", step.item_id,
                           code="TARGET_LOST")
    if tr is None:                                        # 하강 중: 안 보여도 동작(DESCEND)이 마지막 목표로 감
        return Verdict(Mode.CONTINUE, "하강 중 (판정 안 함)")
    shift = _dist(tr.xyz, step.pick_xyz)
    if shift > cfg.pause_shift_mm:
        return Verdict(Mode.PAUSE_AND_OBSERVE, f"{step.item_id} 크게 이동 {shift:.0f}mm", step.item_id)
    if shift > cfg.slow_shift_mm:
        return Verdict(Mode.SLOW, f"{step.item_id} 이동 {shift:.0f}mm → 목표 보정", step.item_id, cfg.slow_speed)
    return Verdict(Mode.CONTINUE, "정상")


def _placed_ref(p: PlanStep, box_pose) -> tuple[float, float]:
    """놓은 물건 기준 자리 BASE xy: 상자 좌표 믿는 자리 + 마지막 상자 자세, 없으면 놓은 목표."""
    if box_pose is not None and p.in_box is not None:
        from .box_locate.frame import to_base
        return to_base(box_pose, p.in_box[0], p.in_box[1])
    return float(p.target[0]), float(p.target[1])


def _rigid_residual(src: list, dst: list) -> tuple[float, float]:
    """2D 강체 맞춤 (Kabsch) → (잔차 최대 mm, 평균 이동 mm)."""
    import numpy as np
    a, b = np.asarray(src, float), np.asarray(dst, float)
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    r = (u @ vt).T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = (u @ vt).T
    fit = (a - ca) @ r.T + cb
    return float(np.max(np.linalg.norm(fit - b, axis=1))), float(np.mean(np.linalg.norm(b - a, axis=1)))


def _placed_check(scene: Scene, ctx: JudgeCtx, cfg: JudgeConfig) -> Verdict | None:
    """놓은 물건이 기준 자리에서 placed_shift_mm 넘게 벗어남 → BOX_SUSPECT (판정 · 처리는 상자 확인이 함).
    이유: 보이는 것 2개 이상이 한 강체 이동이면 '상자 통째 이동 의심', 아니면 '상자 안 물건 이동', 1개면 '상자 확인 필요'."""
    seen, moved = [], []
    for p in ctx.placed:
        if ctx.step is not None and p.item_id == ctx.step.item_id:
            continue                                      # 지금 다시 집어 놓는 물건 (상자 확인 '크게 다름')
        tr = scene.get(p.track_id)
        if tr is None:
            continue
        ref = _placed_ref(p, ctx.box_pose)
        d = math.dist(tr.xyz[:2], ref)
        seen.append((p, ref, (float(tr.xyz[0]), float(tr.xyz[1]))))
        if d > cfg.placed_shift_mm:
            moved.append((p, d))
    if not moved:
        return None
    p0, d0 = max(moved, key=lambda m: m[1])
    if len(seen) >= 2:
        res, mean = _rigid_residual([s[1] for s in seen], [s[2] for s in seen])
        if res <= cfg.rigid_tol_mm:
            why = f"상자 통째 이동 의심 ({mean:.0f} mm, 물건 {len(seen)}개)"
        else:
            why = f"상자 안 물건 이동 ({p0.item_id} {d0:.0f} mm)"
    else:
        why = f"상자 확인 필요 ({p0.item_id} {d0:.0f} mm)"
    return Verdict(Mode.REPLAN, why, p0.item_id, code="BOX_SUSPECT")


class Judge:
    """assess + 히스테리시스."""

    def __init__(self, cfg: JudgeConfig = JudgeConfig()):
        self.cfg = cfg
        self.cur = Verdict(Mode.CONTINUE, "시작")
        self._lower: Verdict | None = None
        self._lower_since = 0.0
        self._lost_since: float | None = None

    def reset(self) -> None:
        self.cur, self._lower = Verdict(Mode.CONTINUE, "초기화"), None
        self._lost_since = None

    def step(self, scene: Scene | None, now: float, ctx: JudgeCtx) -> Verdict:
        raw = assess(scene, now, ctx, self.cfg)
        if raw.code == "TARGET_LOST":                     # 순간 흔들림 무시: lost_hold_s 이어져야 판정
            if self._lost_since is None:
                self._lost_since = now
            if now - self._lost_since < self.cfg.lost_hold_s:
                raw = Verdict(Mode.CONTINUE, f"{raw.item_id} 잠시 안 보임", raw.item_id)
        else:
            self._lost_since = None
        if SEVERITY[raw.mode] >= SEVERITY[self.cur.mode]:
            self.cur, self._lower = raw, None             # 같거나 더 심각: 즉시 (사유 · 속도도 갱신)
            return self.cur
        if self._lower is None or self._lower.mode != raw.mode:
            self._lower, self._lower_since = raw, now
        if now - self._lower_since >= self.cfg.hold_s:
            self.cur, self._lower = raw, None
        return self.cur
