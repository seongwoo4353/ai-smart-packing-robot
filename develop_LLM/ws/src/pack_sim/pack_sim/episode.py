"""물건 하나 집기 폐루프 (설계 3장 타임라인 · 예외 사다리 L0 ~ L4).

  mode="open"   : 처음 믿음대로만 내려감 (지금 시스템과 같은 개루프)
  mode="closed" : 접근 중 손목 깊이 잔차(L0) → 변위 추정(L1) → 하네스(L4), 커밋 뒤엔 고정 카메라로 변화 감시
  gate_enabled  : B 스위치. 켜면 원인(사람 · 접촉 위험 · 사건)이 있을 때만 closed_hz, 없으면 구간 끝에서만 1번.
                  끄면 fixed_hz 로 계속.
커밋 거리: 손목 카메라가 '물건 윗면'을 못 보게 되는 TCP 접근 거리
  d_c = z_min − ℓ_cam + m_c + (윗면 − 파지 높이)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np
from scipy import ndimage

from pack_core.motion.approach import ApproachConfig, ApproachController
from pack_core.orchestrator.harness import Event, Harness, HarnessConfig, LLMDecider
from pack_core.world.displacement import estimate_blob, residual_drop
from pack_core.world.gate import Gate, GateConfig, human_presence, sweep_hits
from pack_core.world.render import render_depth
from pack_core.world.residual import DepthNoise, ResidualConfig, analyze
from pack_core.world.scene import Scene

from .world import FIXED, FIXED_POSE, WRIST, SimWorld

DOWN = np.array([0.0, 0.0, -1.0])


@dataclass
class EpisodeConfig:
    mode: str = "closed"
    gate_enabled: bool = True
    dt: float = 0.01
    t_max: float = 15.0
    start_above_top_mm: float = 200.0
    grasp_depth_mm: float = 20.0
    open_width_mm: float = 72.0
    commit_margin_mm: float = 10.0
    precheck_mm: float = 15.0          # 커밋 이만큼 전에 '구간 끝' 확인
    max_target_updates: int = 3
    human_theta_mm: float = 3.0        # 고정 카메라 테두리 평균 높이 차이
    commit_change_mm: float = 5.0
    commit_change_ratio: float = 0.2
    closed_hz: float = 15.0
    fixed_hz: float = 10.0
    hold_s: float = 2.0
    residual: ResidualConfig = field(default_factory=ResidualConfig)
    noise: DepthNoise = field(default_factory=lambda: DepthNoise(0.08, 640.0, 50.0, 1.0))
    decider: LLMDecider | None = None
    harness: HarnessConfig = field(default_factory=HarnessConfig)
    trace: Callable[[str, float, dict], None] | None = None   # 흐름도 노드 id · 가상 시각 · 값 (UI 용)
    on_decision: Callable[[dict], None] | None = None     # 하네스 판단 하나마다 (UI LLM 지휘 화면용)


@dataclass
class Result:
    success: bool
    reason: str
    t: float = 0.0
    frames: int = 0                 # 손목 깊이 잔차 계산 횟수
    fixed_frames: int = 0           # 커밋 중 고정 카메라 비교 횟수
    target_updates: int = 0
    yolo_calls: int = 0
    wait_s: float = 0.0
    decisions: list = field(default_factory=list)
    log: list = field(default_factory=list)


def _target_region(belief: Scene, obj_id: str, grow_px: int = 3) -> np.ndarray:
    _, lab = render_depth(belief, FIXED, FIXED_POSE)
    return ndimage.binary_dilation(lab == belief.index(obj_id), iterations=grow_px)


def run_pick(world: SimWorld, belief: Scene, obj_id: str, cfg: EpisodeConfig) -> Result:
    res = Result(False, "")
    harness = Harness(cfg.decider, cfg.harness, on_decision=cfg.on_decision)
    gate = Gate(GateConfig(enabled=cfg.gate_enabled, closed_hz=cfg.closed_hz, fixed_hz=cfg.fixed_hz,
                           hold_s=cfg.hold_s))
    belief = Scene(belief.table_z, list(belief.objects))

    def goal():
        ob = belief.get(obj_id)
        top = belief.table_z + ob.z + ob.dims[2]
        return np.array([ob.x, ob.y, top - cfg.grasp_depth_mm]), top, ob.yaw

    p_g, top, _ = goal()
    d_c = world.z_min - world.l_cam + cfg.commit_margin_mm + cfg.grasp_depth_mm
    ctrl = ApproachController(ApproachConfig(d_commit=d_c))
    p = np.array([p_g[0], p_g[1], top + cfg.start_above_top_mm])

    t, last_perc = 0.0, -np.inf
    need_check = True               # 구간 시작에 1번
    prechecked = False
    waiting = False
    gone_attempt = 0
    commit_ref = None
    region = None

    def tr(node: str, **data) -> None:
        if cfg.trace is not None:
            cfg.trace(node, t, data)

    def finish(ok: bool, reason: str) -> Result:
        res.success, res.reason, res.t = ok, reason, t
        res.decisions = harness.decisions
        res.log += world.fired
        return res

    tr("start", z=round(float(p[2]), 1))
    while t < cfg.t_max:
        world.step(t, p)
        d_rem = float(DOWN @ (p_g - p))
        in_commit = ctrl.committed

        # ------------------------------------------------ 폐루프: 원인 감시 → 언제 볼지
        if cfg.mode == "closed":
            human, _ = human_presence(world.fixed_image(), world.fixed_background, world.fixed_band,
                                      np.zeros_like(world.fixed_band), cfg.human_theta_mm)
            contact = sweep_hits(belief.get(obj_id), belief.objects, cfg.open_width_mm)
            st = gate.update(t, human=human, contact=contact, event=False, in_commit=in_commit)
            if not prechecked and d_rem <= d_c + cfg.precheck_mm:
                need_check = True
            due = need_check or (st.rate_hz is not None and t - last_perc >= 1.0 / st.rate_hz)
            look = dict(mode=st.mode, rate_hz=st.rate_hz, why=st.reason, d_mm=round(d_rem, 1))

            if in_commit:
                # 손목 카메라는 못 봄 → 고정 카메라로 목표 자리만 비교
                if due and t - last_perc >= 1.0 / (st.rate_hz or cfg.closed_hz):
                    last_perc = t
                    tr("rate", **look)
                    tr("q_lastcm", **look)
                    tr("fixed_watch", **look)
                    tr("q_changed", **look)
                    res.fixed_frames += 1
                    img = world.fixed_image()
                    if commit_ref is None:
                        commit_ref, region = img, _target_region(belief, obj_id)
                    else:
                        changed = np.abs(img - commit_ref)[region] > cfg.commit_change_mm
                        if changed.mean() > cfg.commit_change_ratio:
                            gate.update(t, False, False, event=True)
                            tr("stop_commit", changed=round(float(changed.mean()), 2))
                            return finish(False, "changed_during_commit")
            elif due:
                last_perc = t
                need_check = False
                res.frames += 1
                for n in ("rate", "q_lastcm", "q_turn", "wrist"):
                    tr(n, **look)
                meas, cam = world.wrist_depth(p)
                rep = analyze(meas, belief, WRIST, cam, cfg.noise, cfg.residual)
                st_obj = rep.objects[obj_id].status
                tr("q_intrusion", status=st_obj, blobs=len(rep.intrusions), **look)
                event = False

                if rep.intrusions:
                    event = True
                    dec = harness.handle(Event("INTRUSION", obj_id, data={
                        "waited_s": round(res.wait_s, 2),
                        "blobs": [{"xy_mm": [round(b.x), round(b.y)], "h_mm": round(b.z_top)} for b in rep.intrusions]}))
                    tr("ev_hand", action=dec.action, by=dec.by, waited_s=round(res.wait_s, 2))
                    if dec.action in ("wait", "wait_more"):
                        waiting = True
                    else:
                        return finish(False, "intrusion")
                else:
                    waiting = False

                if not waiting:
                    tr("q_same", status=st_obj, **look)
                if not waiting and st_obj in ("moved", "gone"):
                    event = True
                    tr("measure", status=st_obj)
                    disp = estimate_blob(meas, belief, obj_id, WRIST, cam, cfg.residual)   # L1 먼저 (YOLO 없음)
                    tr("q_found", found=bool(disp.ok))
                    if disp.ok:
                        drop = residual_drop(meas, belief, obj_id, disp, WRIST, cam, cfg.noise, cfg.residual)
                        dec = harness.handle(Event("TARGET_MOVED", obj_id, data={
                            "shift_mm": round(float(np.hypot(disp.dx, disp.dy)), 1),
                            "dyaw_deg": round(float(np.rad2deg(disp.dyaw)), 1),
                            "residual_drop": round(drop, 2)}))
                        tr("ev_moved", action=dec.action, by=dec.by, shift_mm=round(float(np.hypot(disp.dx, disp.dy)), 1),
                           residual_drop=round(drop, 2))
                        if dec.action == "update_target" and res.target_updates < cfg.max_target_updates:
                            belief = belief.with_obj(belief.get(obj_id).moved(disp.dx, disp.dy, disp.dyaw))
                            res.target_updates += 1
                            p_g, top, _ = goal()
                            need_check, prechecked = True, False
                        else:
                            return finish(False, "target_moved_far")
                    else:
                        gone_attempt += 1
                        dec = harness.handle(Event("TARGET_GONE", obj_id, attempt=gone_attempt))
                        tr("ev_gone", action=dec.action, by=dec.by, attempt=gone_attempt)
                        if dec.action == "reobserve_region":
                            res.yolo_calls += 1          # L2 자리 (가상에선 같은 손목 영상으로 다시 확인)
                            need_check = True
                        elif dec.action == "skip_item":
                            return finish(False, "skipped")
                        else:
                            return finish(False, "target_gone")
                elif not waiting and not need_check and d_rem <= d_c + cfg.precheck_mm:
                    prechecked = True             # 구간 끝 확인 통과 → 커밋해도 됨
                if event:
                    gate.update(t, False, False, event=True)

        # ------------------------------------------------ 움직임
        if waiting:
            res.wait_s += cfg.dt
        elif cfg.mode == "closed" and not prechecked and d_rem <= d_c + cfg.precheck_mm and not ctrl.committed:
            pass                                    # 구간 끝 확인 전에는 커밋 거리로 들어가지 않음
        else:
            cmd = ctrl.step(p, p_g, DOWN)
            if cmd.phase == "ARRIVED":
                tr("q_arrived", d_mm=round(cmd.d, 1))
                ok, why = world.grasp_ok(p, belief.get(obj_id).yaw, obj_id, cfg.open_width_mm)
                tr("grasp", ok=ok, reason=why)
                return finish(ok, why)
            tr("approach", phase=cmd.phase, d_mm=round(cmd.d, 1), v=round(float(np.linalg.norm(cmd.v)), 1),
               side_mm=round(cmd.e_perp, 1), z=round(float(p[2]), 1))
            p = p + cmd.v * cfg.dt
        t += cfg.dt
    return finish(False, "timeout")
